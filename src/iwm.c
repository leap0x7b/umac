/*
 * Apple IWM (Integrated Woz Machine) floppy controller emulation.
 *
 * The controller is presented at the Macintosh Plus's IWM window.  Disk
 * media are sector images (400K single-sided / 800K double-sided) which
 * are converted to the Macintosh 6-and-2 GCR byte stream on insertion.
 * The IWM data register presents that byte stream to the ROM's .Sony
 * driver, and captures the stream written by it.
 *
 * This is a functional, byte-oriented model of the IWM.  It deliberately
 * leaves the analogue bit-cell/flux timing to the drive: the driver only
 * observes the GCR bytes, sync groups and address marks.
 *
 * Copyright 2026 Leap
 *
 * Permission is hereby granted, free of charge, to any person
 * obtaining a copy of this software and associated documentation files
 * (the "Software"), to deal in the Software without restriction,
 * including without limitation the rights to use, copy, modify, merge,
 * publish, distribute, sublicense, and/or sell copies of the Software,
 * and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS
 * BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
 * ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "iwm.h"
#include "machw.h"
#include "m68k.h"

#ifdef DEBUG
#define IWMD(...)       fprintf(stderr, __VA_ARGS__)
#else
#define IWMD(...)       do {} while (0)
#endif

#define IWM_TRACKS              80
#define IWM_MAX_SIDES           2
#define IWM_MAX_TRACK_BYTES     16384

#define IWM_CPU_CLOCK           8000000
#define IWM_MOTOR_TIMER         (1u << 23)
#define IWM_MOTOR_SPINUP        (IWM_CPU_CLOCK / 1000 * 400)
#define IWM_STEP_TIME           (IWM_CPU_CLOCK / 1000 * 2)

#define IWM_BLOCK_SIZE          512
#define IWM_SECTOR_TAG_SIZE     12
#define IWM_SECTOR_DATA_SIZE    512
#define IWM_SECTOR_SIZE         (IWM_SECTOR_TAG_SIZE + IWM_SECTOR_DATA_SIZE)

/* Drive register addresses, as selected by CA2..CA0 + SEL. */
enum {
        IWM_REG_DIRTN = 0x0,
        IWM_REG_CISTN = 0x1,
        IWM_REG_STEP = 0x2,
        IWM_REG_WRTPRT = 0x3,
        IWM_REG_MOTORON = 0x4,
        IWM_REG_TKO = 0x5,
        IWM_REG_SWITCHED = 0x6,
        IWM_REG_TACH = 0x7,
        IWM_REG_RDDATA0 = 0x8,
        IWM_REG_RDDATA1 = 0x9,
        IWM_REG_SUPERDRIVE = 0xa,
        IWM_REG_MFM = 0xb,
        IWM_REG_SIDES = 0xc,
        IWM_REG_READY = 0xd,
        IWM_REG_INSTALLED = 0xe,
        IWM_REG_PRESENTHD = 0xf
};

/* Drive write register addresses. */
enum {
        IWM_WR_TRACKUP = 0x0,
        IWM_WR_TRACKSTEP = 0x2,
        IWM_WR_MOTORON = 0x4,
        IWM_WR_TRACKDN = 0x8,
        IWM_WR_CLRSWITCHED = 0x9,
        IWM_WR_MFMMODE = 0xb,
        IWM_WR_MOTOROFF = 0xc,
        IWM_WR_EJECT = 0xe
};

struct iwm_drive {
        int             present;
        int             inserted;
        int             write_protect;
        int             motor;
        int             switched;
        int             stepdir_down;
        int             track;
        int             side_count;
        int             pos;

        uint64_t        not_ready_until;
        uint64_t        stepping_until;

        const uint8_t   *data;
        unsigned int    size;
        void            *op_ctx;
        disc_op_read    op_read;
        disc_op_write   op_write;

        uint8_t         *tracks[IWM_MAX_SIDES][IWM_TRACKS];
        int             track_len[IWM_MAX_SIDES][IWM_TRACKS];

        /* Capture buffer for the GCR stream written by the driver. */
        uint8_t         wr_buf[IWM_MAX_TRACK_BYTES];
        int             wr_len;
        int             wr_pending_track;
        int             wr_pending_side;
        int             wr_pending_sector;
};

static struct {
        int             q6, q7;
        int             enable;
        int             drive_sel;
        int             mode;
        int             phases;
        int             lstrb;
        int             side;
        uint64_t        enable_hold_until;
        uint64_t        cycles;
        int             last_run;

        struct iwm_drive drives[DISC_NUM_DRIVES];
} iwm;

static struct iwm_drive *selected_drive(void);
static uint8_t *build_track(const struct iwm_drive *d, int track, int side,
                            int *out_len);
static int side_for_drive(const struct iwm_drive *d);
static void iwm_scan_writes(struct iwm_drive *d);
static void iwm_sync(void);

/* 6-and-2 GCR encoding table (6 bits -> disk byte). */
static const uint8_t gcr_encode_table[64] = {
        0x96, 0x97, 0x9a, 0x9b, 0x9d, 0x9e, 0x9f, 0xa6,
        0xa7, 0xab, 0xac, 0xad, 0xae, 0xaf, 0xb2, 0xb3,
        0xb4, 0xb5, 0xb6, 0xb7, 0xb9, 0xba, 0xbb, 0xbc,
        0xbd, 0xbe, 0xbf, 0xcb, 0xcd, 0xce, 0xcf, 0xd3,
        0xd6, 0xd7, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde,
        0xdf, 0xe5, 0xe6, 0xe7, 0xe9, 0xea, 0xeb, 0xec,
        0xed, 0xee, 0xef, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6,
        0xf7, 0xf9, 0xfa, 0xfb, 0xfc, 0xfd, 0xfe, 0xff
};

static uint8_t gcr_decode_table[256];
static int gcr_decode_table_ready;

static int gcr_decode(uint8_t b)
{
        int v = gcr_decode_table[b];

        return (v < 64) ? v : -1;
}

static const uint8_t auto_sync_group[6] = { 0xff, 0x3f, 0xcf, 0xf3, 0xfc, 0xff };
static const uint8_t address_mark[3] = { 0xd5, 0xaa, 0x96 };
static const uint8_t data_mark[3] = { 0xd5, 0xaa, 0xad };
static const uint8_t bit_slip[4] = { 0xde, 0xaa, 0xff, 0xff };

static const int sectors_per_track[5] = { 12, 11, 10, 9, 8 };
static const uint8_t *sector_interleave[5] = {
        (const uint8_t[]){ 0, 6, 1, 7, 2, 8, 3, 9, 4, 10, 5, 11 },
        (const uint8_t[]){ 0, 6, 1, 7, 2, 8, 3, 9, 4, 10, 5 },
        (const uint8_t[]){ 0, 5, 1, 6, 2, 7, 3, 8, 4, 9 },
        (const uint8_t[]){ 0, 5, 1, 6, 2, 7, 3, 8, 4 },
        (const uint8_t[]){ 0, 4, 1, 5, 2, 6, 3, 7 }
};

static int iwm_read_media(const struct iwm_drive *d, void *buf,
                          unsigned int offset, unsigned int len)
{
        if (d->data) {
                memcpy(buf, d->data + offset, len);
                return 0;
        }
        if (d->op_read)
                return d->op_read(d->op_ctx, buf, offset, len);
        return -1;
}

static int iwm_write_media(const struct iwm_drive *d, const void *buf,
                           unsigned int offset, unsigned int len)
{
        if (d->write_protect)
                return -1;
        if (d->data) {
                memcpy((void *)(d->data + offset), buf, len);
                return 0;
        }
        if (d->op_write)
                return d->op_write(d->op_ctx, (uint8_t *)buf, offset, len);
        return -1;
}

static int track_sector_base(int track, int side, int side_count)
{
        int base = 0;
        int group;

        for (int t = 0; t < track; t++) {
                group = t / 16;
                base += sectors_per_track[group] * side_count;
        }
        group = track / 16;
        return base + side * sectors_per_track[group];
}

/*
 * Encode the 524-byte logical sector (12 tags + 512 data) into the
 * Macintosh 6-and-2 GCR representation.  Returns the number of bytes.
 */
static int encode_sector_data(const uint8_t *data, uint8_t *out)
{
        uint8_t b1[176], b2[176], b3[176];
        uint32_t c1 = 0, c2 = 0, c3 = 0;
        int in = 0;
        int j;
        int o = 0;

        memset(b1, 0, sizeof(b1));
        memset(b2, 0, sizeof(b2));
        memset(b3, 0, sizeof(b3));

        for (j = 0; ; j++) {
                uint8_t val;

                c1 = (c1 & 0xff) << 1;
                if (c1 & 0x100)
                        c1++;
                val = data[in++];
                c3 += val;
                if (c1 & 0x100) {
                        c3++;
                        c1 &= 0xff;
                }
                b1[j] = val ^ (uint8_t)c1;

                val = data[in++];
                c2 += val;
                if (c3 > 0xffu) {
                        c2++;
                        c3 &= 0xff;
                }
                b2[j] = val ^ (uint8_t)c3;

                if (in >= IWM_SECTOR_SIZE)
                        break;

                val = data[in++];
                c1 += val;
                if (c2 > 0xffu) {
                        c1++;
                        c2 &= 0xff;
                }
                b3[j] = val ^ (uint8_t)c2;
        }

        b3[174] = 0;

        for (int i = 0; i <= 174; i++) {
                uint8_t w1 = b1[i] & 0x3f;
                uint8_t w2 = b2[i] & 0x3f;
                uint8_t w3 = b3[i] & 0x3f;
                uint8_t w4 = ((b1[i] & 0xc0) >> 2) |
                             ((b2[i] & 0xc0) >> 4) |
                             ((b3[i] & 0xc0) >> 6);

                out[o++] = gcr_encode_table[w4];
                out[o++] = gcr_encode_table[w1];
                out[o++] = gcr_encode_table[w2];
                if (i != 174)
                        out[o++] = gcr_encode_table[w3];
        }

        out[o++] = gcr_encode_table[((c1 & 0xc0) >> 6) |
                                    ((c2 & 0xc0) >> 4) |
                                    ((c3 & 0xc0) >> 2)];
        out[o++] = gcr_encode_table[c3 & 0x3f];
        out[o++] = gcr_encode_table[c2 & 0x3f];
        out[o++] = gcr_encode_table[c1 & 0x3f];
        return o;
}

/*
 * Inverse of encode_sector_data(): turn the 703 on-disk bytes of a data
 * field into the 12 tag bytes plus 512 data bytes.  Returns 0 if all
 * bytes and the 6-and-2 checksum are valid.
 */
static int decode_sector_data(const uint8_t *enc, uint8_t *out)
{
        uint32_t c1 = 0, c2 = 0, c3 = 0;
        int in = 0;
        int o = 0;

        if (!gcr_decode_table_ready)
                return -1;

        for (int j = 0; j <= 174; j++) {
                int w4 = gcr_decode(enc[o++]);
                int w1 = gcr_decode(enc[o++]);
                int w2 = gcr_decode(enc[o++]);
                int w3 = 0;
                uint8_t b1, b2, b3;
                uint8_t v1, v2;

                if (w4 < 0 || w1 < 0 || w2 < 0)
                        return -1;
                if (j != 174) {
                        w3 = gcr_decode(enc[o++]);
                        if (w3 < 0)
                                return -1;
                }

                /* encode_sector_data() packs b1's high bits in
                 * w4[5:4], b2's in w4[3:2] and b3's in w4[1:0]. */
                b1 = (uint8_t)(((w4 & 0x30) << 2) | w1);
                b2 = (uint8_t)(((w4 & 0x0c) << 4) | w2);
                b3 = (uint8_t)(((w4 & 0x03) << 6) | w3);

                c1 = (c1 & 0xff) << 1;
                if (c1 & 0x100)
                        c1++;
                v1 = b1 ^ (uint8_t)c1;
                out[in++] = v1;
                c3 += v1;
                if (c1 & 0x100) {
                        c3++;
                        c1 &= 0xff;
                }

                v2 = b2 ^ (uint8_t)c3;
                out[in++] = v2;
                c2 += v2;
                if (c3 > 0xffu) {
                        c2++;
                        c3 &= 0xff;
                }

                if (j == 174)
                        break;

                {
                        uint8_t v3 = b3 ^ (uint8_t)c2;

                        out[in++] = v3;
                        c1 += v3;
                        if (c2 > 0xffu) {
                                c1++;
                                c2 &= 0xff;
                        }
                }
        }

        if (in != IWM_SECTOR_SIZE)
                return -1;

        {
                int c4 = gcr_decode(enc[o++]);
                int cc3 = gcr_decode(enc[o++]);
                int cc2 = gcr_decode(enc[o++]);
                int cc1 = gcr_decode(enc[o++]);

                if (c4 < 0 || cc3 < 0 || cc2 < 0 || cc1 < 0)
                        return -1;

                if (c4 != (int)(((c1 & 0xc0) >> 6) | ((c2 & 0xc0) >> 4) |
                                ((c3 & 0xc0) >> 2)))
                        return -1;
                if ((int)(c3 & 0x3f) != cc3 || (int)(c2 & 0x3f) != cc2 ||
                    (int)(c1 & 0x3f) != cc1)
                        return -1;
        }

        return 0;
}

/*
 * Look for a complete address/data field in the bytes the driver has
 * written.  A successful data field is decoded and committed to the
 * backing image; the encoded track is then rebuilt so subsequent reads
 * see the new contents.
 */
static void iwm_scan_writes(struct iwm_drive *d)
{
        int pos = 0;

        while (d->wr_len - pos >= 3) {
                if (!memcmp(&d->wr_buf[pos], address_mark, 3)) {
                        int track, sector, hthigh, format, checksum;

                        if (d->wr_len - pos < 8)
                                break;
                        track = gcr_decode(d->wr_buf[pos + 3]);
                        sector = gcr_decode(d->wr_buf[pos + 4]);
                        hthigh = gcr_decode(d->wr_buf[pos + 5]);
                        format = gcr_decode(d->wr_buf[pos + 6]);
                        checksum = gcr_decode(d->wr_buf[pos + 7]);
                        if (track >= 0 && sector >= 0 && hthigh >= 0 &&
                            format >= 0 && checksum >= 0 &&
                            ((track ^ sector ^ hthigh ^ format) & 0x3f) ==
                            checksum) {
                                d->wr_pending_track =
                                        track | ((hthigh & 1) << 6);
                                d->wr_pending_side = (hthigh >> 5) & 1;
                                d->wr_pending_sector = sector;
                        }
                        pos += 8;
                        continue;
                }

                if (!memcmp(&d->wr_buf[pos], data_mark, 3)) {
                        const int need = 3 + 1 + 703 + 4;
                        uint8_t sector_data[IWM_SECTOR_SIZE];
                        int sector, track, side, seq;
                        int len;
                        uint8_t *p;

                        if (d->wr_len - pos < need)
                                break;

                        sector = gcr_decode(d->wr_buf[pos + 3]);
                        if (sector < 0 ||
                            decode_sector_data(&d->wr_buf[pos + 4],
                                               sector_data) < 0) {
                                pos += need;
                                continue;
                        }

                        track = (d->wr_pending_track >= 0) ?
                                d->wr_pending_track : d->track;
                        side = (d->wr_pending_side >= 0) ?
                                d->wr_pending_side : side_for_drive(d);
                        if (side >= d->side_count)
                                side = 0;
                        if (track < 0 || track >= IWM_TRACKS) {
                                pos += need;
                                continue;
                        }

                        seq = track_sector_base(track, side,
                                                d->side_count) + sector;
                        if (seq >= 0 &&
                            (unsigned)(seq + 1) * IWM_BLOCK_SIZE <= d->size) {
                                iwm_write_media(d,
                                                sector_data +
                                                IWM_SECTOR_TAG_SIZE,
                                                seq * IWM_BLOCK_SIZE,
                                                IWM_BLOCK_SIZE);
                                p = build_track(d, track, side, &len);
                                if (p) {
                                        free(d->tracks[side][track]);
                                        d->tracks[side][track] = p;
                                        d->track_len[side][track] = len;
                                }
                                d->pos = 0;
                        }

                        d->wr_pending_track = -1;
                        d->wr_pending_side = -1;
                        d->wr_pending_sector = -1;
                        pos += need;
                        continue;
                }

                pos++;
        }

        if (pos > 0) {
                memmove(d->wr_buf, &d->wr_buf[pos], d->wr_len - pos);
                d->wr_len -= pos;
        }
}

static int append_bytes(uint8_t *buf, int pos, const void *src, int len)
{
        memcpy(buf + pos, src, len);
        return pos + len;
}

static int append_encoded(uint8_t *buf, int pos, uint8_t v)
{
        buf[pos++] = gcr_encode_table[v & 0x3f];
        return pos;
}

static uint8_t *build_track(const struct iwm_drive *d, int track, int side,
                            int *out_len)
{
        uint8_t *buf, sector[IWM_SECTOR_SIZE];
        uint8_t encoded[IWM_SECTOR_SIZE * 2];
        int pos = 0;
        int group = track / 16;
        int spt = sectors_per_track[group];
        int base = track_sector_base(track, side, d->side_count);
        int format = d->side_count == 1 ? 0x02 : 0x22;

        if (group > 4)
                return NULL;
        buf = malloc(IWM_MAX_TRACK_BYTES);
        if (!buf)
                return NULL;

        for (int si = 0; si < spt; si++) {
                int tsector = sector_interleave[group][si];
                int seq = base + tsector;
                uint8_t checksum;
                int enc_len;
                uint8_t hthigh = (uint8_t)((side << 5) |
                                            ((track >> 6) & 1));

                if (seq < 0 || (seq + 1) * IWM_BLOCK_SIZE > (int)d->size) {
                        free(buf);
                        return NULL;
                }
                memset(sector, 0, sizeof(sector));
                if (iwm_read_media(d, sector + IWM_SECTOR_TAG_SIZE,
                                   seq * IWM_BLOCK_SIZE,
                                   IWM_BLOCK_SIZE) < 0) {
                        free(buf);
                        return NULL;
                }

                checksum = (uint8_t)((track & 0x3f) ^ tsector ^ hthigh ^
                                     format);

                /* Address field. */
                for (int i = 0; i < 6; i++)
                        pos = append_bytes(buf, pos, auto_sync_group,
                                           sizeof(auto_sync_group));
                pos = append_bytes(buf, pos, address_mark,
                                   sizeof(address_mark));
                pos = append_encoded(buf, pos, track & 0x3f);
                pos = append_encoded(buf, pos, tsector);
                pos = append_encoded(buf, pos, hthigh);
                pos = append_encoded(buf, pos, format);
                pos = append_encoded(buf, pos, checksum);
                pos = append_bytes(buf, pos, bit_slip, sizeof(bit_slip));

                /* Data field. */
                pos = append_bytes(buf, pos, auto_sync_group,
                                   sizeof(auto_sync_group));
                pos = append_bytes(buf, pos, data_mark, sizeof(data_mark));
                pos = append_encoded(buf, pos, tsector);
                enc_len = encode_sector_data(sector, encoded);
                pos = append_bytes(buf, pos, encoded, enc_len);
                pos = append_bytes(buf, pos, bit_slip, sizeof(bit_slip));

                if (pos > IWM_MAX_TRACK_BYTES) {
                        free(buf);
                        return NULL;
                }
        }

        *out_len = pos;
        return buf;
}

static void free_tracks(struct iwm_drive *d)
{
        for (int side = 0; side < IWM_MAX_SIDES; side++) {
                for (int track = 0; track < IWM_TRACKS; track++) {
                        free(d->tracks[side][track]);
                        d->tracks[side][track] = NULL;
                        d->track_len[side][track] = 0;
                }
        }
}

static int build_all_tracks(struct iwm_drive *d)
{
        for (int track = 0; track < IWM_TRACKS; track++) {
                for (int side = 0; side < d->side_count; side++) {
                        int len = 0;
                        uint8_t *p = build_track(d, track, side, &len);
                        if (!p)
                                return -1;
                        d->tracks[side][track] = p;
                        d->track_len[side][track] = len;
                }
        }
        return 0;
}

static int side_for_drive(const struct iwm_drive *d)
{
        if (d->side_count <= 1)
                return 0;
        return iwm.side & 1;
}

static int drive_reg_from_phases(void)
{
        int ca0 = !!(iwm.phases & 1);
        int ca1 = !!(iwm.phases & 2);
        int ca2 = !!(iwm.phases & 4);
        int sel = iwm.side & 1;

        return (ca2 << 3) | (ca1 << 2) | (ca0 << 1) | sel;
}

static int iwm_active(void)
{
        if (iwm.enable)
                return 1;
        if (iwm.mode & 0x04)
                return 0;
        return iwm.cycles < iwm.enable_hold_until;
}

static struct iwm_drive *selected_drive(void)
{
        int n = iwm.drive_sel ? 1 : 0;
        if (n >= DISC_NUM_DRIVES)
                return NULL;
        return &iwm.drives[n];
}

static void drive_flush(struct iwm_drive *d)
{
        /* Raw-image writeback is handled as the driver writes sectors. */
        (void)d;
}

static int drive_read_reg(struct iwm_drive *d, int reg)
{
        int tach;

        switch (reg) {
        case IWM_REG_DIRTN:
                return d->stepdir_down;
        case IWM_REG_CISTN:
                return !d->inserted;
        case IWM_REG_STEP:
                return iwm.cycles >= d->stepping_until;
        case IWM_REG_WRTPRT:
                return !d->write_protect;
        case IWM_REG_MOTORON:
                return !(d->motor && d->inserted);
        case IWM_REG_TKO:
                return d->track != 0;
        case IWM_REG_SWITCHED:
                return d->switched;
        case IWM_REG_TACH:
                tach = 394;
                switch (d->track / 16) {
                case 1: tach = 429; break;
                case 2: tach = 472; break;
                case 3: tach = 525; break;
                case 4: tach = 590; break;
                default: break;
                }
                if (!d->motor || !d->inserted)
                        return 0;
                tach = (IWM_CPU_CLOCK * 60) / (tach * 120);
                return (int)((iwm.cycles / (tach ? tach : 1)) & 1);
        case IWM_REG_RDDATA0:
                return 0;
        case IWM_REG_RDDATA1:
                /* High when idle identifies a GCR Sony drive. */
                return d->motor ? 0 : 1;
        case IWM_REG_SUPERDRIVE:
                return 0;
        case IWM_REG_MFM:
                return 0;
        case IWM_REG_SIDES:
                return d->side_count > 1;
        case IWM_REG_READY:
                return iwm.cycles < d->not_ready_until;
        case IWM_REG_INSTALLED:
                return !d->present;
        case IWM_REG_PRESENTHD:
                return 1;
        default:
                return 1;
        }
}

static void drive_write_reg(struct iwm_drive *d, int reg)
{
        switch (reg) {
        case IWM_WR_TRACKUP:
                d->stepdir_down = 0;
                break;
        case IWM_WR_TRACKDN:
                d->stepdir_down = 1;
                break;
        case IWM_WR_TRACKSTEP:
                if (d->stepdir_down) {
                        if (d->track > 0)
                                d->track--;
                } else {
                        if (d->track < IWM_TRACKS - 1)
                                d->track++;
                }
                d->pos = 0;
                d->stepping_until = iwm.cycles + IWM_STEP_TIME;
                break;
        case IWM_WR_MOTORON:
                if (!d->motor) {
                        d->motor = 1;
                        d->pos = 0;
                        d->not_ready_until = iwm.cycles + IWM_MOTOR_SPINUP;
                }
                break;
        case IWM_WR_MOTOROFF:
                d->motor = 0;
                drive_flush(d);
                break;
        case IWM_WR_CLRSWITCHED:
                d->switched = 0;
                break;
        case IWM_WR_EJECT:
                if (d->inserted) {
                        drive_flush(d);
                        d->inserted = 0;
                        d->switched = 1;
                        d->motor = 0;
                        d->write_protect = 0;
                        d->wr_len = 0;
                        free_tracks(d);
                }
                break;
        case IWM_WR_MFMMODE:
        default:
                break;
        }
}

/*
 * The control register is addressed by register numbers 8-15:
 *   8/9   = ENABLE
 *   10/11 = drive select
 *   12/13 = Q6
 *   14/15 = Q7
 * For a read, an access also sets/clears the selected bit, exactly like
 * the hardware's write-only control latch.
 */
static void iwm_control(int reg)
{
        if (reg < 8) {
                int bit = reg >> 1;
                int old_lstrb = iwm.lstrb;

                if (reg & 1)
                        iwm.phases |= 1 << bit;
                else
                        iwm.phases &= ~(1 << bit);
                iwm.lstrb = !!(iwm.phases & 0x08);
                if (iwm.lstrb && !old_lstrb && iwm_active()) {
                        struct iwm_drive *d = selected_drive();
                        if (d && d->inserted)
                                drive_write_reg(d, drive_reg_from_phases());
                }
                return;
        }

        switch (reg >> 1) {
        case 4: /* ENABLE */
                if (reg & 1) {
                        iwm.enable = 1;
                } else {
                        if (iwm.enable) {
                                if (!(iwm.mode & 0x04))
                                        iwm.enable_hold_until =
                                                iwm.cycles +
                                                ((iwm.mode & 0x01) ?
                                                 (IWM_CPU_CLOCK / 2000) :
                                                 IWM_MOTOR_TIMER);
                        }
                        iwm.enable = 0;
                }
                break;
        case 5: /* drive select */
                if (iwm.drive_sel != !!(reg & 1)) {
                        iwm.drive_sel = !!(reg & 1);
                        for (int i = 0; i < DISC_NUM_DRIVES; i++)
                                if (iwm.drives[i].inserted)
                                        iwm.drives[i].pos = 0;
                }
                break;
        case 6: /* Q6 */
                iwm.q6 = !!(reg & 1);
                break;
        case 7: /* Q7 */
                if (reg & 1) {
                        /* Entering write mode: start a fresh capture. */
                        if (!iwm.q7) {
                                struct iwm_drive *d = selected_drive();

                                if (d) {
                                        d->wr_len = 0;
                                        d->wr_pending_track = -1;
                                        d->wr_pending_side = -1;
                                        d->wr_pending_sector = -1;
                                }
                        }
                } else if (iwm.q7) {
                        struct iwm_drive *d = selected_drive();

                        if (d)
                                iwm_scan_writes(d);
                }
                iwm.q7 = !!(reg & 1);
                break;
        default:
                break;
        }
}

void iwm_init(const disc_descr_t discs[DISC_NUM_DRIVES])
{
        memset(&iwm, 0, sizeof(iwm));
        iwm.mode = 0;
        iwm.last_run = 0;

        memset(gcr_decode_table, 0xff, sizeof(gcr_decode_table));
        for (int i = 0; i < 64; i++)
                gcr_decode_table[gcr_encode_table[i]] = (uint8_t)i;
        gcr_decode_table_ready = 1;
        iwm.drive_sel = 0;
        iwm.side = 0;

        for (int i = 0; i < DISC_NUM_DRIVES; i++) {
                struct iwm_drive *d = &iwm.drives[i];
                d->present = (i == 0);
                d->inserted = 0;
                d->track = 0;
                d->side_count = 1;
                d->pos = 0;
                if (discs && discs[i].size) {
                        if (iwm_disk_insert(i, &discs[i]) < 0)
                                IWMD("IWM: failed to insert drive %d\n", i);
                }
        }
}

void iwm_reset(void)
{
        int drive_sel = iwm.drive_sel;
        int side = iwm.side;

        iwm.last_run = m68k_cycles_run();
        iwm.q6 = iwm.q7 = 0;
        iwm.enable = 0;
        iwm.mode = 0;
        iwm.phases = 0;
        iwm.lstrb = 0;
        iwm.enable_hold_until = 0;
        iwm.drive_sel = drive_sel;
        iwm.side = side;

        for (int i = 0; i < DISC_NUM_DRIVES; i++) {
                iwm.drives[i].wr_len = 0;
                iwm.drives[i].wr_pending_track = -1;
                iwm.drives[i].wr_pending_side = -1;
                iwm.drives[i].wr_pending_sector = -1;
        }
}

void iwm_set_side(int side)
{
        side = !!side;
        if (iwm.side != side) {
                iwm.side = side;
                for (int i = 0; i < DISC_NUM_DRIVES; i++) {
                        if (iwm.drives[i].inserted &&
                            iwm.drives[i].side_count > 1)
                                iwm.drives[i].pos = 0;
                }
        }
}

static int iwm_read_track_byte(struct iwm_drive *d, int advance)
{
        int side = side_for_drive(d);
        uint8_t v;

        if (!d->inserted)
                return 0xff;
        if (side >= d->side_count)
                side = 0;
        if (!d->tracks[side][d->track] ||
            !d->track_len[side][d->track])
                return 0xff;

        v = d->tracks[side][d->track][d->pos];
        if (advance)
                d->pos = (d->pos + 1) % d->track_len[side][d->track];
        return v;
}

uint8_t iwm_read(unsigned int address)
{
        int reg, old_q6, old_q7, stream_read;
        struct iwm_drive *d;
        int active;

        iwm_sync();
        reg = (address >> 9) & 0xf;
        d = selected_drive();
        old_q6 = iwm.q6;
        old_q7 = iwm.q7;

        iwm_control(reg);
        active = iwm_active();

        /*
         * The ROM selects the data register with a Q6-low access at
         * $DFF9FF (register 12).  Phase-register probing in
         * Sony_AdrDisk also happens to read the data register, as does
         * the Q6-off access in Sony_ReadDriveReg; on real hardware
         * those merely sample the current byte and do not move the
         * rotating stream.  Only a data read at register 12 which
         * leaves Q6/Q7 unchanged advances to the next byte.
         */
        stream_read = (reg == 12) && (old_q6 == 0) && (old_q7 == 0) &&
                      (iwm.q6 == 0) && (iwm.q7 == 0);

        switch (iwm.q6 | (iwm.q7 << 1)) {
        case 0: /* data register */
                if (!active || !d || !d->inserted)
                        return 0xff;
                return iwm_read_track_byte(d, stream_read);

        case 1: /* status register, sense in bit 7 */
                {
                        uint8_t sense = 1;
                        int v = iwm.mode & 0x1f;

                        if (active)
                                v |= 0x20;
                        if (d && d->present)
                                sense = drive_read_reg(d,
                                                       drive_reg_from_phases());
                        else
                                sense = 1;
                        return (uint8_t)(v | (sense ? 0x80 : 0));
                }

        case 2: /* handshake */
                return 0xbf;

        default: /* mode register is write-only */
                return 0xff;
        }
}

void iwm_write(unsigned int address, uint8_t data)
{
        struct iwm_drive *d;
        int reg, active;

        iwm_sync();
        reg = (address >> 9) & 0xf;
        d = selected_drive();

        iwm_control(reg);
        active = iwm_active();

        /* Only Q6=Q7=1 is a write register. */
        if (!(iwm.q6 && iwm.q7))
                return;

        if (active && d && d->inserted) {
                if (d->wr_len < (int)sizeof(d->wr_buf))
                        d->wr_buf[d->wr_len++] = data;
                iwm_scan_writes(d);
        } else if (!active) {
                iwm.mode = data;
        }
}

/*
 * Advance the drive/controller timebase to the current point within the
 * current CPU timeslice.  The ROM polls drive registers (STEP, READY,
 * TACH) in tight loops which can run for many milliseconds without
 * returning to the main loop, so time must move at each I/O access.
 */
static void iwm_sync(void)
{
        int run = m68k_cycles_run();

        if (run > iwm.last_run) {
                iwm.cycles += (uint64_t)(run - iwm.last_run);
                iwm.last_run = run;
        }
}

void iwm_tick(int cpu_cycles)
{
        int run = m68k_cycles_run();

        (void)cpu_cycles;
        if (run > iwm.last_run)
                iwm.cycles += (uint64_t)(run - iwm.last_run);
        iwm.last_run = 0;
}

int iwm_disk_insert(int drive, const disc_descr_t *disc)
{
        struct iwm_drive *d;

        if (drive < 0 || drive >= DISC_NUM_DRIVES || !disc)
                return -1;
        if (!disc->base && !disc->op_read && !disc->op_write)
                return -1;
        if (disc->size != 400 * 1024 && disc->size != 800 * 1024)
                return -1;

        d = &iwm.drives[drive];
        free_tracks(d);
        memset(d, 0, sizeof(*d));
        d->present = 1;
        d->inserted = 1;
        d->write_protect = disc->read_only;
        d->data = disc->base;
        d->size = disc->size;
        d->op_ctx = disc->op_ctx;
        d->op_read = disc->op_read;
        d->op_write = disc->op_write;
        d->side_count = (disc->size == 800 * 1024) ? 2 : 1;
        d->switched = 1;
        d->track = 0;
        d->pos = 0;
        d->wr_len = 0;
        d->wr_pending_track = -1;
        d->wr_pending_side = -1;
        d->wr_pending_sector = -1;

        if (build_all_tracks(d) < 0) {
                free_tracks(d);
                d->inserted = 0;
                return -1;
        }
        return 0;
}

int iwm_disk_eject(int drive)
{
        struct iwm_drive *d;

        if (drive < 0 || drive >= DISC_NUM_DRIVES)
                return -1;
        d = &iwm.drives[drive];
        if (!d->inserted)
                return -1;
        drive_flush(d);
        free_tracks(d);
        d->inserted = 0;
        d->data = NULL;
        d->size = 0;
        d->op_ctx = NULL;
        d->op_read = NULL;
        d->op_write = NULL;
        d->switched = 1;
        d->motor = 0;
        return 0;
}
