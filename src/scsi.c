/* umac SCSI emulation
 *
 * NCR 5380 initiator and simple SCSI disk targets, sufficient for the
 * Macintosh Plus SCSI Manager and Mac OS block drivers.
 *
 * The controller models the register interface used by the Mac's
 * pseudo-DMA code: the CPU polls DRQ in the Bus and Status Register and
 * moves bytes through the DACK window at SCSI_BASE + 0x200.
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

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "scsi.h"

#ifdef DEBUG
#define SDBG(...)       printf(__VA_ARGS__)
#else
#define SDBG(...)       do {} while(0)
#endif

#define SCSI_BLOCK_SIZE         512
#define SCSI_CD_BLOCK_SIZE      2048

/* SCSI phases */
enum scsi_phase {
        SCSI_FREE = 0,
        SCSI_ARBITRATION,
        SCSI_SELECTION,
        SCSI_COMMAND,
        SCSI_DATA_IN,
        SCSI_DATA_OUT,
        SCSI_STATUS,
        SCSI_MESSAGE_IN
};

/* NCR 5380 Mode Register */
#define MR_ARBITRATE    0x01
#define MR_DMA          0x02
#define MR_MONITOR_BSY  0x04
#define MR_EOP_INT      0x08
#define MR_PARITY_INT   0x10
#define MR_PARITY_CHECK 0x20
#define MR_TARGET       0x40
#define MR_BLOCK_DMA    0x80

/* NCR 5380 Initiator Command Register */
#define ICR_DBUS        0x01
#define ICR_ATN         0x02
#define ICR_SEL         0x04
#define ICR_BSY         0x08
#define ICR_ACK         0x10
#define ICR_LA          0x20
#define ICR_AIP         0x40
#define ICR_RST         0x80

/* NCR 5380 Bus and Status Register */
#define BSR_ACK         0x01
#define BSR_ATN         0x02
#define BSR_BUSY_ERR    0x04
#define BSR_PHASE_MATCH 0x08
#define BSR_IRQ         0x10
#define BSR_PARITY_ERR  0x20
#define BSR_DRQ         0x40
#define BSR_DMA_END     0x80

/* Target Command Register */
#define TCR_IO          0x01
#define TCR_CD          0x02
#define TCR_MSG         0x04
#define TCR_REQ         0x08

#define SCSI_STATUS_GOOD        0
#define SCSI_STATUS_CHECK       2

#define SCSI_KEY_NOT_READY      0x02
#define SCSI_KEY_MEDIUM_ERROR   0x03
#define SCSI_KEY_ILLEGAL        0x05

#define SCSI_ASC_MEDIUM_NOT_PRESENT 0x3a00
#define SCSI_ASC_LBA_OUT_OF_RANGE   0x2100
#define SCSI_ASC_INVALID_COMMAND    0x2000
#define SCSI_ASC_WRITE_PROTECTED    0x2700

struct scsi_target {
        int             attached;
        disc_descr_t    media;
        uint8_t         device_type;    /* 0 = disk, 5 = CD-ROM */
        uint32_t        block_size;
        uint8_t         sense_key;
        uint8_t         sense_asc;
        uint8_t         sense_ascq;
};

static struct {
        int             phase;
        uint8_t         mr, icr, tcr, odr, cdr, selen;
        int             req;
        int             irq;
        int             dma_armed;
        int             last_byte_ready;
        int             sel_id;
        int             sel_atn;

        uint8_t         cmdbuf[16];
        int             cmdpos, cmdlen;

        uint8_t         *inbuf;
        size_t          inlen, inpos;
        uint8_t         *outbuf;
        size_t          outlen, outpos;
        uint8_t         status;

        struct scsi_target targets[SCSI_NUM_IDS];
} scsi;

static int scsi_popcount(uint8_t v)
{
        int n = 0;
        while (v) {
                n += v & 1;
                v >>= 1;
        }
        return n;
}

static void scsi_free_buffers(void)
{
        free(scsi.inbuf);
        free(scsi.outbuf);
        scsi.inbuf = scsi.outbuf = NULL;
        scsi.inlen = scsi.inpos = 0;
        scsi.outlen = scsi.outpos = 0;
}

static int scsi_phase_bits(void)
{
        switch (scsi.phase) {
        case SCSI_DATA_IN:
                return TCR_IO;
        case SCSI_DATA_OUT:
                return 0;
        case SCSI_COMMAND:
                return TCR_CD;
        case SCSI_STATUS:
                return TCR_CD | TCR_IO;
        case SCSI_MESSAGE_IN:
                return TCR_CD | TCR_IO | TCR_MSG;
        default:
                return 0;
        }
}

static int scsi_phase_match(void)
{
        return scsi_phase_bits() == (scsi.tcr & 7);
}

static int scsi_get_drq(void)
{
        return (scsi.mr & MR_DMA) &&
               (scsi.req || scsi.last_byte_ready) &&
               (scsi_phase_match() || !(scsi.tcr & TCR_IO));
}

static void scsi_set_irq(int state)
{
        scsi.irq = !!state;
}

static void scsi_assert_req(void)
{
        scsi.req = 1;
}

static void scsi_deassert_req(void)
{
        scsi.req = 0;
}

static void scsi_set_phase(int phase)
{
        int old_match = scsi_phase_match();

        scsi.phase = phase;
        scsi.req = 0;
        scsi.last_byte_ready = 0;

        switch (phase) {
        case SCSI_FREE:
                scsi_free_buffers();
                break;
        case SCSI_COMMAND:
                scsi_free_buffers();
                scsi.cmdpos = scsi.cmdlen = 0;
                scsi_assert_req();
                break;
        case SCSI_DATA_IN:
                if (!scsi.inbuf || scsi.inpos >= scsi.inlen) {
                        scsi_set_phase(SCSI_STATUS);
                        return;
                }
                scsi.cdr = scsi.inbuf[scsi.inpos++];
                scsi_assert_req();
                break;
        case SCSI_DATA_OUT:
                scsi_assert_req();
                break;
        case SCSI_STATUS:
                scsi.cdr = scsi.status;
                scsi_assert_req();
                break;
        case SCSI_MESSAGE_IN:
                scsi.cdr = 0;
                scsi_assert_req();
                break;
        default:
                break;
        }

        if (scsi.dma_armed && (scsi.mr & MR_DMA) &&
            old_match && !scsi_phase_match()) {
                scsi_set_irq(1);
                scsi.dma_armed = 0;
        }
}

static int scsi_cmd_len(uint8_t op)
{
        /* SCSI CDB length is encoded in the top three bits (command
         * group).  Groups 1 and 2 are 10-byte commands; group 5 is
         * 12-byte; group 4 is 16-byte.  Everything else the Mac uses
         * (and all vendor-specific commands) is 6-byte.
         */
        switch (op >> 5) {
        case 1:
        case 2:
                return 10;
        case 4:
                return 16;
        case 5:
                return 12;
        default:
                return 6;
        }
}

static uint32_t scsi_be32(const uint8_t *p)
{
        return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
               ((uint32_t)p[2] << 8) | p[3];
}

static void scsi_set_sense(struct scsi_target *t, uint8_t key, uint16_t asc)
{
        t->sense_key = key;
        t->sense_asc = asc >> 8;
        t->sense_ascq = asc & 0xff;
}

static int scsi_target_blocks(struct scsi_target *t)
{
        if (!t->media.base && !t->media.size && !t->media.op_read &&
            !t->media.op_write)
                return 0;
        if (!t->block_size)
                return 0;
        return (int)(t->media.size / t->block_size);
}

static int scsi_read_blocks(struct scsi_target *t, uint32_t lba,
                            uint32_t count)
{
        size_t len, off;

        if (!t->media.base && !t->media.size && !t->media.op_read) {
                scsi_set_sense(t, SCSI_KEY_NOT_READY,
                               SCSI_ASC_MEDIUM_NOT_PRESENT);
                return -1;
        }
        if (lba > (uint32_t)scsi_target_blocks(t) ||
            (count && (uint64_t)lba + count > (uint64_t)scsi_target_blocks(t))) {
                scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                               SCSI_ASC_LBA_OUT_OF_RANGE);
                return -1;
        }

        /* A zero-length READ(10) completes immediately with GOOD. */
        if (!count) {
                scsi.inlen = scsi.inpos = 0;
                return 0;
        }

        off = (size_t)lba * t->block_size;
        len = (size_t)count * t->block_size;
        scsi.inbuf = malloc(len);
        if (!scsi.inbuf)
                return -1;

        if (t->media.base) {
                memcpy(scsi.inbuf, t->media.base + off, len);
        } else if (t->media.op_read) {
                if (t->media.op_read(t->media.op_ctx, scsi.inbuf, off,
                                     len) < 0) {
                        free(scsi.inbuf);
                        scsi.inbuf = NULL;
                        scsi_set_sense(t, SCSI_KEY_MEDIUM_ERROR, 0x1100);
                        return -1;
                }
        } else {
                memset(scsi.inbuf, 0, len);
        }

        scsi.inlen = len;
        scsi.inpos = 0;
        return 0;
}

static int scsi_write_blocks(struct scsi_target *t, uint32_t lba,
                             const uint8_t *data, size_t len)
{
        size_t off;

        if (t->media.read_only || t->device_type == 5) {
                scsi_set_sense(t, 0x07, SCSI_ASC_WRITE_PROTECTED);
                return -1;
        }
        if (!t->media.base && !t->media.op_write) {
                scsi_set_sense(t, SCSI_KEY_ILLEGAL, SCSI_ASC_INVALID_COMMAND);
                return -1;
        }
        if ((uint64_t)lba * t->block_size + len > t->media.size) {
                scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                               SCSI_ASC_LBA_OUT_OF_RANGE);
                return -1;
        }

        off = (size_t)lba * t->block_size;
        if (t->media.base) {
                memcpy(t->media.base + off, data, len);
        } else if (t->media.op_write(t->media.op_ctx, (uint8_t *)data, off,
                                     len) < 0) {
                scsi_set_sense(t, SCSI_KEY_MEDIUM_ERROR, 0x0c00);
                return -1;
        }
        return 0;
}

static void scsi_mode_sense_page(uint8_t page, uint32_t block_size,
                                 int cdrom, uint8_t *buf, int *len)
{
        int n = 0;

        switch (page) {
        case 0x01:      /* read/write error recovery */
                n = 10;
                buf[0] = 0xc0;
                buf[1] = 8;
                break;
        case 0x02:      /* disconnect/reconnect */
                n = 14;
                break;
        case 0x03:      /* format device */
                n = 22;
                buf[12] = block_size >> 8;
                buf[13] = block_size & 0xff;
                break;
        case 0x04:      /* rigid disk geometry */
                n = 24;
                break;
        case 0x0e:      /* CD audio control */
                if (!cdrom)
                        break;
                n = 14;
                buf[0] = 0x06;  /* IMMED, SOTC */
                buf[7] = 0x01;  /* channel 1 connected */
                buf[8] = 0xff;  /* channel 1 volume */
                buf[9] = 0x02;
                buf[10] = 0xff;
                buf[11] = 0x04;
                buf[12] = 0xff;
                buf[13] = 0x08;
                break;
        case 0x30:      /* Apple vendor page, needed by HD SC Setup */
                n = 20;
                memcpy(buf, "APPLE COMPUTER, INC.", 20);
                break;
        default:
                break;
        }
        *len = n;
}

static uint8_t *scsi_mode_sense(uint8_t page, int dbd, int ten,
                                 size_t alloc, uint32_t block_size,
                                 int cdrom, size_t *outlen)
{
        uint8_t data[256];
        int n = 0;

        if (ten) {
                n = 8;
        } else {
                n = 4;
        }

        if (!dbd) {
                int base = ten ? 8 : 4;

                data[base + 0] = 0;             /* density */
                data[base + 1] = 0;             /* number of blocks, high */
                data[base + 2] = 0;
                data[base + 3] = 0;
                data[base + 4] = 0;             /* reserved */
                data[base + 5] = block_size >> 8;
                data[base + 6] = block_size & 0xff;
                data[base + 7] = 0;
                n = base + 8;
        }

        if (page == 0x3f) {
                static const uint8_t pages[] = { 0x01, 0x02, 0x03, 0x04,
                                                 0x0e, 0x30 };
                for (unsigned i = 0; i < sizeof(pages); i++) {
                        uint8_t p[64];
                        int plen = 0;

                        scsi_mode_sense_page(pages[i], block_size, cdrom,
                                             p, &plen);
                        if (!plen)
                                continue;
                        data[n++] = pages[i];
                        data[n++] = (uint8_t)plen;
                        memcpy(data + n, p, plen);
                        n += plen;
                }
        } else {
                uint8_t p[64];
                int plen = 0;

                scsi_mode_sense_page(page, block_size, cdrom, p, &plen);
                if (!plen) {
                        return NULL;
                }
                data[n++] = page;
                data[n++] = (uint8_t)plen;
                memcpy(data + n, p, plen);
                n += plen;
        }

        if (ten) {
                uint16_t mdlen = n - 2;
                data[0] = mdlen >> 8;
                data[1] = mdlen & 0xff;
                data[2] = 0;
                data[3] = 0;
                data[4] = 0;
                data[5] = 0;
                data[6] = dbd ? 0 : 0;
                data[7] = dbd ? 0 : 8;
        } else {
                data[0] = n - 1;
                data[1] = 0;
                data[2] = 0;
                data[3] = dbd ? 0 : 8;
        }

        if (alloc < (size_t)n)
                n = (int)alloc;

        *outlen = n;
        uint8_t *p = malloc(n);
        if (p)
                memcpy(p, data, n);
        return p;
}

static void scsi_status(int status)
{
        scsi.status = status;
        scsi_set_phase(SCSI_STATUS);
}

static void scsi_return_data(uint8_t *data, size_t len, size_t alloc)
{
        if (!alloc) {
                free(data);
                scsi_status(SCSI_STATUS_GOOD);
                return;
        }
        if (!data) {
                scsi_status(SCSI_STATUS_CHECK);
                return;
        }
        if (alloc < len)
                len = alloc;
        scsi.inbuf = data;
        scsi.inlen = len;
        scsi.inpos = 0;
        scsi_set_phase(SCSI_DATA_IN);
}

static uint32_t scsi_msf_raw(uint32_t lba)
{
        return ((lba / (75 * 60)) << 16) | (((lba / 75) % 60) << 8) |
               (lba % 75);
}

static uint32_t scsi_msf(uint32_t lba)
{
        return scsi_msf_raw(lba + 150);
}

static uint8_t scsi_bcd(uint8_t v)
{
        return (uint8_t)(((v / 10) << 4) | (v % 10));
}

static uint8_t scsi_unbcd(uint8_t v)
{
        return (uint8_t)(((v >> 4) * 10) + (v & 0xf));
}

static void scsi_put_be32(uint8_t *p, uint32_t v)
{
        p[0] = v >> 24;
        p[1] = v >> 16;
        p[2] = v >> 8;
        p[3] = v;
}

static void scsi_execute(const uint8_t *outdata, size_t outlen)
{
        struct scsi_target *t = &scsi.targets[scsi.sel_id];
        const uint8_t *cmd = scsi.cmdbuf;
        uint32_t lba, count;
        int ten = 0;

        if (!t->attached) {
                scsi_status(SCSI_STATUS_CHECK);
                return;
        }

        /* Drop any data left behind by an aborted command. */
        free(scsi.inbuf);
        scsi.inbuf = NULL;
        scsi.inlen = scsi.inpos = 0;
        scsi.status = SCSI_STATUS_GOOD;

        switch (cmd[0]) {
        case 0x00:      /* TEST UNIT READY */
        case 0x01:      /* REZERO UNIT */
        case 0x1b:      /* START/STOP UNIT */
        case 0x1e:      /* PREVENT/ALLOW MEDIA REMOVAL */
        case 0x35:      /* SYNCHRONIZE CACHE(10) */
        case 0x2f:      /* VERIFY(10) */
                scsi_status(SCSI_STATUS_GOOD);
                return;

        case 0x03: {    /* REQUEST SENSE */
                uint8_t sense[18];
                size_t alloc = cmd[4];

                memset(sense, 0, sizeof(sense));
                sense[0] = 0x70;
                sense[2] = t->sense_key & 0x0f;
                sense[7] = 10;
                sense[12] = t->sense_asc;
                sense[13] = t->sense_ascq;
                t->sense_key = 0;
                t->sense_asc = t->sense_ascq = 0;

                if (alloc < sizeof(sense))
                        scsi.inlen = alloc;
                else
                        scsi.inlen = sizeof(sense);
                scsi.inbuf = malloc(scsi.inlen);
                if (scsi.inbuf)
                        memcpy(scsi.inbuf, sense, scsi.inlen);
                scsi.inpos = 0;
                scsi_set_phase(SCSI_DATA_IN);
                return;
        }

        case 0x04:      /* FORMAT UNIT */
                scsi_status(SCSI_STATUS_GOOD);
                return;

        case 0x08:      /* READ(6) */
                lba = ((uint32_t)(cmd[1] & 0x1f) << 16) |
                      ((uint32_t)cmd[2] << 8) | cmd[3];
                count = cmd[4] ? cmd[4] : 256;
                if (scsi_read_blocks(t, lba, count) < 0)
                        scsi_status(SCSI_STATUS_CHECK);
                else
                        scsi_set_phase(SCSI_DATA_IN);
                return;

        case 0x0a:      /* WRITE(6) */
                lba = ((uint32_t)(cmd[1] & 0x1f) << 16) |
                      ((uint32_t)cmd[2] << 8) | cmd[3];
                count = cmd[4] ? cmd[4] : 256;
                if (!outdata) {
                        scsi.outlen = (size_t)count * t->block_size;
                        scsi.outpos = 0;
                        scsi.outbuf = malloc(scsi.outlen);
                        if (!scsi.outbuf) {
                                scsi_status(SCSI_STATUS_CHECK);
                                return;
                        }
                        scsi_set_phase(SCSI_DATA_OUT);
                        return;
                }
                if (scsi_write_blocks(t, lba, outdata, outlen) < 0)
                        scsi_status(SCSI_STATUS_CHECK);
                else
                        scsi_status(SCSI_STATUS_GOOD);
                return;

        case 0x0b:      /* SEEK(6) */
                lba = ((uint32_t)(cmd[1] & 0x1f) << 16) |
                      ((uint32_t)cmd[2] << 8) | cmd[3];
                if (lba >= (uint32_t)scsi_target_blocks(t)) {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_LBA_OUT_OF_RANGE);
                        scsi_status(SCSI_STATUS_CHECK);
                } else {
                        scsi_status(SCSI_STATUS_GOOD);
                }
                return;

        case 0x12: {    /* INQUIRY */
                uint8_t inquiry[54];
                size_t alloc = cmd[4];
                size_t len;

                memset(inquiry, 0, sizeof(inquiry));
                if (t->device_type == 5) {
                        /* Identify as an AppleCD/Sony CDU-8002 so the
                         * Apple CD-ROM driver uses the Apple command
                         * set rather than probing PC-style features. */
                        inquiry[0] = 0x05;      /* CD-ROM */
                        inquiry[1] = 0x80;      /* removable */
                        inquiry[2] = 0x01;      /* SCSI-1 */
                        inquiry[3] = 0x01;
                        inquiry[4] = 0x31;
                        memcpy(inquiry + 8, "SONY    ", 8);
                        memcpy(inquiry + 16, "CD-ROM CDU-8002 ", 16);
                        memcpy(inquiry + 32, "1.8g", 4);
                        inquiry[39] = 0xd0;
                        inquiry[40] = 0x90;
                        inquiry[41] = 0x27;
                        inquiry[42] = 0x3e;
                        inquiry[43] = 0x01;
                        inquiry[44] = 0x04;
                        inquiry[45] = 0x91;
                        inquiry[47] = 0x18;
                        inquiry[48] = 0x06;
                        inquiry[49] = 0xf0;
                        inquiry[50] = 0xfe;
                        len = sizeof(inquiry);
                } else {
                        inquiry[0] = 0x00;      /* direct-access disk */
                        inquiry[2] = 0x02;      /* SCSI-2 */
                        inquiry[3] = 0x02;
                        inquiry[4] = 31;
                        memcpy(inquiry + 8, "umac    ", 8);
                        memcpy(inquiry + 16, "SCSI DISK       ", 16);
                        memcpy(inquiry + 32, "1.0 ", 4);
                        len = 36;
                }
                if (alloc < len)
                        len = alloc;
                scsi.inbuf = malloc(len ? len : 1);
                if (scsi.inbuf)
                        memcpy(scsi.inbuf, inquiry, len);
                scsi.inlen = len;
                scsi.inpos = 0;
                scsi_set_phase(SCSI_DATA_IN);
                return;
        }

        case 0x15:      /* MODE SELECT(6) */
                if (!outdata) {
                        if (!cmd[4]) {
                                scsi_status(SCSI_STATUS_GOOD);
                                return;
                        }
                        scsi.outlen = cmd[4];
                        scsi.outpos = 0;
                        scsi.outbuf = malloc(scsi.outlen);
                        if (!scsi.outbuf) {
                                scsi_status(SCSI_STATUS_CHECK);
                                return;
                        }
                        scsi_set_phase(SCSI_DATA_OUT);
                        return;
                }
                (void)outlen;
                scsi_status(SCSI_STATUS_GOOD);
                return;

        case 0x55:      /* MODE SELECT(10) */
                if (!outdata) {
                        uint16_t plen = ((uint16_t)cmd[7] << 8) | cmd[8];
                        if (!plen) {
                                scsi_status(SCSI_STATUS_GOOD);
                                return;
                        }
                        scsi.outlen = plen;
                        scsi.outpos = 0;
                        scsi.outbuf = malloc(scsi.outlen);
                        if (!scsi.outbuf) {
                                scsi_status(SCSI_STATUS_CHECK);
                                return;
                        }
                        scsi_set_phase(SCSI_DATA_OUT);
                        return;
                }
                (void)outlen;
                scsi_status(SCSI_STATUS_GOOD);
                return;

        case 0x1a: {    /* MODE SENSE(6) */
                int dbd = !!(cmd[1] & 0x08);
                uint8_t *p = scsi_mode_sense(cmd[2] & 0x3f, dbd, 0,
                                              cmd[4], t->block_size,
                                              t->device_type == 5,
                                              &scsi.inlen);
                if (!p) {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_INVALID_COMMAND);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }
                scsi.inbuf = p;
                scsi.inpos = 0;
                scsi_set_phase(SCSI_DATA_IN);
                return;
        }

        case 0x25: {    /* READ CAPACITY(10) */
                uint8_t cap[8];
                uint32_t blocks = scsi_target_blocks(t);

                if (!blocks) {
                        scsi_set_sense(t, SCSI_KEY_NOT_READY,
                                       SCSI_ASC_MEDIUM_NOT_PRESENT);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }
                cap[0] = (blocks - 1) >> 24;
                cap[1] = (blocks - 1) >> 16;
                cap[2] = (blocks - 1) >> 8;
                cap[3] = (blocks - 1) & 0xff;
                cap[4] = 0;
                cap[5] = 0;
                cap[6] = t->block_size >> 8;
                cap[7] = t->block_size & 0xff;
                scsi.inbuf = malloc(sizeof(cap));
                if (scsi.inbuf)
                        memcpy(scsi.inbuf, cap, sizeof(cap));
                scsi.inlen = sizeof(cap);
                scsi.inpos = 0;
                scsi_set_phase(SCSI_DATA_IN);
                return;
        }

        case 0x28:      /* READ(10) */
                ten = 1;
                lba = scsi_be32(cmd + 2);
                count = ((uint32_t)cmd[7] << 8) | cmd[8];
                if (scsi_read_blocks(t, lba, count) < 0)
                        scsi_status(SCSI_STATUS_CHECK);
                else
                        scsi_set_phase(SCSI_DATA_IN);
                return;

        case 0xa8:      /* READ(12) */
                lba = scsi_be32(cmd + 2);
                count = scsi_be32(cmd + 6);
                if (scsi_read_blocks(t, lba, count) < 0)
                        scsi_status(SCSI_STATUS_CHECK);
                else
                        scsi_set_phase(SCSI_DATA_IN);
                return;

        case 0xbe: {    /* READ CD */
                uint32_t flags = cmd[9];

                lba = scsi_be32(cmd + 2);
                count = ((uint32_t)cmd[6] << 16) |
                        ((uint32_t)cmd[7] << 8) | cmd[8];
                if (!count) {
                        scsi_status(SCSI_STATUS_GOOD);
                        return;
                }
                /* Bit 4 requests 2048 bytes of user data per sector.
                 * That is exactly what a data ISO image contains. */
                if (!(flags & 0x10)) {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_INVALID_COMMAND);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }
                if (scsi_read_blocks(t, lba, count) < 0)
                        scsi_status(SCSI_STATUS_CHECK);
                else
                        scsi_set_phase(SCSI_DATA_IN);
                return;
        }

        case 0x2a:      /* WRITE(10) */
                lba = scsi_be32(cmd + 2);
                count = ((uint32_t)cmd[7] << 8) | cmd[8];
                if (!outdata) {
                        if (!count) {
                                scsi_status(SCSI_STATUS_GOOD);
                                return;
                        }
                        scsi.outlen = (size_t)count * t->block_size;
                        scsi.outpos = 0;
                        scsi.outbuf = malloc(scsi.outlen);
                        if (!scsi.outbuf) {
                                scsi_status(SCSI_STATUS_CHECK);
                                return;
                        }
                        scsi_set_phase(SCSI_DATA_OUT);
                        return;
                }
                if (scsi_write_blocks(t, lba, outdata, outlen) < 0)
                        scsi_status(SCSI_STATUS_CHECK);
                else
                        scsi_status(SCSI_STATUS_GOOD);
                return;

        case 0x2b:      /* SEEK(10) */
                if (scsi_be32(cmd + 2) >=
                    (uint32_t)scsi_target_blocks(t)) {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_LBA_OUT_OF_RANGE);
                        scsi_status(SCSI_STATUS_CHECK);
                } else {
                        scsi_status(SCSI_STATUS_GOOD);
                }
                return;

        case 0x3c: {    /* READ BUFFER(10) */
                uint8_t buf[4] = {0, 0, 0, 0};
                scsi.inbuf = malloc(sizeof(buf));
                if (scsi.inbuf)
                        memcpy(scsi.inbuf, buf, sizeof(buf));
                scsi.inlen = sizeof(buf);
                scsi.inpos = 0;
                scsi_set_phase(SCSI_DATA_IN);
                return;
        }

        case 0x5a: {    /* MODE SENSE(10) */
                int dbd = !!(cmd[1] & 0x08);
                uint16_t alloc = ((uint16_t)cmd[7] << 8) | cmd[8];
                uint8_t *p = scsi_mode_sense(cmd[2] & 0x3f, dbd, 1,
                                              alloc, t->block_size,
                                              t->device_type == 5,
                                              &scsi.inlen);
                if (!p) {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_INVALID_COMMAND);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }
                scsi.inbuf = p;
                scsi.inpos = 0;
                scsi_set_phase(SCSI_DATA_IN);
                return;
        }

        case 0x43: {    /* READ TOC/PMA/ATIP */
                uint8_t toc[64];
                int n = 0;
                int blocks = scsi_target_blocks(t);
                int msf = !!(cmd[1] & 0x02);
                int format = cmd[2] & 0x0f;
                int start = cmd[6];
                size_t alloc = ((size_t)cmd[7] << 8) | cmd[8];
                uint8_t *p;

                if (t->device_type != 5) {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_INVALID_COMMAND);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }
                if (!blocks) {
                        scsi_set_sense(t, SCSI_KEY_NOT_READY,
                                       SCSI_ASC_MEDIUM_NOT_PRESENT);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }

                memset(toc, 0, sizeof(toc));
                if (format == 0) {
                        int tracks;

                        if (start == 0 || start == 1)
                                tracks = 2;     /* track 1 + lead-out */
                        else if (start == 0xaa)
                                tracks = 1;     /* lead-out only */
                        else
                                tracks = 0;

                        toc[0] = (2 + tracks * 8) >> 8;
                        toc[1] = (2 + tracks * 8) & 0xff;
                        toc[2] = 1;             /* first track */
                        toc[3] = 1;             /* last track */
                        n = 4;
                        for (int i = 0; i < tracks; i++) {
                                int track = (i == tracks - 1 &&
                                             tracks == 2) ? 0xaa : 1;
                                uint32_t lba = (track == 0xaa) ? blocks : 0;
                                uint32_t addr = msf ? scsi_msf(lba) : lba;

                                toc[n++] = 0;
                                toc[n++] = 0x14; /* ADR=1, data track */
                                toc[n++] = track;
                                toc[n++] = 0;
                                scsi_put_be32(&toc[n], addr);
                                n += 4;
                        }
                } else if (format == 1) {
                        uint32_t addr = msf ? scsi_msf(0) : 0;

                        toc[0] = 0;
                        toc[1] = 10;
                        toc[2] = 1;             /* first session */
                        toc[3] = 1;             /* last session */
                        toc[4] = 0;
                        toc[5] = 0x14;
                        toc[6] = 1;
                        toc[7] = 0;
                        scsi_put_be32(&toc[8], addr);
                        n = 12;
                } else {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_INVALID_COMMAND);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }

                p = malloc(n);
                if (p)
                        memcpy(p, toc, n);
                scsi_return_data(p, n, alloc);
                return;
        }

        case 0x42: {    /* READ SUB-CHANNEL */
                uint8_t sub[16];
                size_t alloc = ((size_t)cmd[7] << 8) | cmd[8];
                uint8_t *p;

                memset(sub, 0, sizeof(sub));
                sub[1] = 0x15;  /* no audio status */
                sub[2] = 0;
                sub[3] = 12;
                sub[4] = 0x01;  /* current position format */
                sub[5] = 0x14;  /* ADR=1, data track */
                sub[6] = 1;     /* track 1 */
                sub[7] = 1;     /* index 1 */
                p = malloc(sizeof(sub));
                if (p)
                        memcpy(p, sub, sizeof(sub));
                scsi_return_data(p, sizeof(sub), alloc);
                return;
        }

        case 0xc0:      /* Apple EJECT */
                scsi_status(SCSI_STATUS_GOOD);
                return;

        case 0xc1: {    /* Apple READ TOC */
                uint8_t toc[64];
                size_t alloc = ((size_t)cmd[7] << 8) | cmd[8];
                int n = 0;
                int blocks = scsi_target_blocks(t);
                uint8_t operation = cmd[9] & 0xc0;
                uint8_t *p;

                if (t->device_type != 5) {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_INVALID_COMMAND);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }
                if (!blocks) {
                        scsi_set_sense(t, SCSI_KEY_NOT_READY,
                                       SCSI_ASC_MEDIUM_NOT_PRESENT);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }

                memset(toc, 0, sizeof(toc));
                if (operation == 0x00) {
                        toc[0] = 1;             /* first track */
                        toc[1] = scsi_bcd(1);   /* last track */
                        n = 4;
                } else if (operation == 0x40) {
                        uint32_t m = scsi_msf_raw(blocks);
                        toc[0] = scsi_bcd((m >> 16) & 0xff);
                        toc[1] = scsi_bcd((m >> 8) & 0xff);
                        toc[2] = scsi_bcd(m & 0xff);
                        n = 4;
                } else if (operation == 0x80) {
                        int start = scsi_unbcd(cmd[5]) - 1;
                        int count = (int)(alloc / 4);

                        for (int i = 0; i < count; i++) {
                                int track = start + i;
                                uint32_t lba = (track < 1) ? 0 : blocks;
                                uint32_t m = scsi_msf_raw(lba);

                                toc[n++] = 0x14; /* ADR=1, data track */
                                toc[n++] = scsi_bcd((m >> 16) & 0xff);
                                toc[n++] = scsi_bcd((m >> 8) & 0xff);
                                toc[n++] = scsi_bcd(m & 0xff);
                        }
                } else {
                        scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                                       SCSI_ASC_INVALID_COMMAND);
                        scsi_status(SCSI_STATUS_CHECK);
                        return;
                }

                p = malloc(n);
                if (p)
                        memcpy(p, toc, n);
                scsi_return_data(p, n, alloc);
                return;
        }

        case 0xc2: {    /* Apple READ Q SUBCODE */
                uint8_t q[9];
                size_t alloc = ((size_t)cmd[7] << 8) | cmd[8];
                uint8_t *p;

                memset(q, 0, sizeof(q));
                q[1] = scsi_bcd(1);     /* track */
                q[2] = 1;               /* index */
                p = malloc(sizeof(q));
                if (p)
                        memcpy(p, q, sizeof(q));
                scsi_return_data(p, sizeof(q), alloc);
                return;
        }

        case 0xc3: {    /* Apple READ HEADER */
                uint8_t hdr[4];
                size_t alloc = ((size_t)cmd[7] << 8) | cmd[8];
                uint32_t m = scsi_msf(0);
                uint8_t *p;

                hdr[0] = scsi_bcd((m >> 16) & 0xff);
                hdr[1] = scsi_bcd((m >> 8) & 0xff);
                hdr[2] = scsi_bcd(m & 0xff);
                hdr[3] = 1;             /* mode 1 */
                p = malloc(sizeof(hdr));
                if (p)
                        memcpy(p, hdr, sizeof(hdr));
                scsi_return_data(p, sizeof(hdr), alloc);
                return;
        }

        case 0xcc: {    /* Apple AUDIO STATUS */
                uint8_t st[8];
                size_t alloc = cmd[8];
                uint8_t *p;

                memset(st, 0, sizeof(st));
                p = malloc(sizeof(st));
                if (p)
                        memcpy(p, st, sizeof(st));
                scsi_return_data(p, sizeof(st), alloc);
                return;
        }

        case 0xc8:      /* Apple audio search/play/pause/stop/scan/control */
        case 0xc9:
        case 0xca:
        case 0xcb:
        case 0xcd:
        case 0xce:
                scsi_status(SCSI_STATUS_GOOD);
                return;

        default:
                (void)ten;
                SDBG("[SCSI: unhandled command %02x target %d]\n",
                     cmd[0], scsi.sel_id);
                scsi_set_sense(t, SCSI_KEY_ILLEGAL,
                               SCSI_ASC_INVALID_COMMAND);
                scsi_status(SCSI_STATUS_CHECK);
                return;
        }
}

static void scsi_try_selection(void)
{
        uint8_t bits = scsi.odr & 0x7f;
        int id;

        if (scsi.phase != SCSI_FREE && scsi.phase != SCSI_SELECTION)
                return;
        if (scsi.mr & MR_ARBITRATE)
                return;
        if (!(scsi.icr & ICR_SEL))
                return;
        if (scsi_popcount(bits) != 1)
                return;

        for (id = 0; id < 8; id++) {
                if (bits & (1 << id))
                        break;
        }
        if (id >= 8 || !scsi.targets[id].attached) {
                scsi_set_phase(SCSI_FREE);
                return;
        }

        scsi.sel_id = id;
        scsi.sel_atn = !!(scsi.icr & ICR_ATN);
        if (scsi.selen == scsi.odr)
                scsi_set_irq(1);
        scsi_set_phase(SCSI_COMMAND);
}

static void scsi_assert_ack(void)
{
        if (scsi.phase == SCSI_COMMAND || scsi.phase == SCSI_DATA_IN ||
            scsi.phase == SCSI_DATA_OUT || scsi.phase == SCSI_STATUS ||
            scsi.phase == SCSI_MESSAGE_IN)
                scsi_deassert_req();
}

static void scsi_deassert_ack(void)
{
        switch (scsi.phase) {
        case SCSI_COMMAND:
                if (scsi.cmdpos < (int)sizeof(scsi.cmdbuf))
                        scsi.cmdbuf[scsi.cmdpos++] = scsi.odr;
                if (scsi.cmdpos == 1) {
                        scsi.cmdlen = scsi_cmd_len(scsi.odr);
                        if (scsi.targets[scsi.sel_id].device_type == 5 &&
                            (scsi.odr & 0xf0) == 0xc0)
                                scsi.cmdlen = 10;
                }
                if (scsi.cmdpos >= scsi.cmdlen) {
                        scsi_execute(NULL, 0);
                } else {
                        scsi_assert_req();
                }
                break;

        case SCSI_DATA_IN:
                if (scsi.inpos < scsi.inlen) {
                        scsi.cdr = scsi.inbuf[scsi.inpos++];
                        /* Pseudo-DMA transfers are performed in 512-byte
                         * chunks.  At each chunk boundary the chip has
                         * already latched and ACKed the last byte, and the
                         * driver reads it from the input data register. */
                        if ((scsi.mr & MR_DMA) &&
                            ((scsi.inpos % SCSI_BLOCK_SIZE) == 0 ||
                             scsi.inpos == scsi.inlen)) {
                                scsi.last_byte_ready = 1;
                                scsi.req = 0;
                        } else {
                                scsi_assert_req();
                        }
                } else {
                        scsi_set_phase(SCSI_STATUS);
                }
                break;

        case SCSI_DATA_OUT:
                if (scsi.outpos < scsi.outlen) {
                        scsi.outbuf[scsi.outpos++] = scsi.odr;
                        if (scsi.outpos >= scsi.outlen) {
                                uint8_t *out = scsi.outbuf;
                                size_t len = scsi.outlen;

                                scsi.outbuf = NULL;
                                scsi.outlen = 0;
                                scsi_execute(out, len);
                                free(out);
                        } else {
                                scsi_assert_req();
                        }
                } else {
                        scsi_set_phase(SCSI_STATUS);
                }
                break;

        case SCSI_STATUS:
                scsi_set_phase(SCSI_MESSAGE_IN);
                break;

        case SCSI_MESSAGE_IN:
                scsi_set_phase(SCSI_FREE);
                break;

        default:
                break;
        }
}

static uint8_t scsi_take_dma_last_byte(void)
{
        uint8_t data = scsi.cdr;

        scsi.last_byte_ready = 0;
        if (scsi.inpos < scsi.inlen) {
                scsi.cdr = scsi.inbuf[scsi.inpos++];
                scsi.req = 1;
        } else {
                scsi_set_phase(SCSI_STATUS);
        }
        return data;
}

static uint8_t scsi_reg_read(int reg)
{
        uint8_t data = 0;

        switch (reg) {
        case 0:
                data = (scsi.phase == SCSI_ARBITRATION) ? 0 : scsi.cdr;
                break;
        case 1:
                data = scsi.icr;
                if (scsi.phase == SCSI_ARBITRATION)
                        data |= ICR_AIP;
                break;
        case 2:
                data = scsi.mr;
                break;
        case 3:
                data = scsi.tcr & 0x0f;
                break;
        case 4:
                data = 0;
                if (scsi.phase != SCSI_FREE)
                        data |= 0x40;   /* BSY */
                if (scsi.req && !scsi.last_byte_ready)
                        data |= 0x20;
                if (scsi.phase == SCSI_MESSAGE_IN)
                        data |= 0x10;
                if (scsi.phase == SCSI_COMMAND || scsi.phase == SCSI_STATUS ||
                    scsi.phase == SCSI_MESSAGE_IN)
                        data |= 0x08;   /* C/D */
                if (scsi.phase == SCSI_DATA_IN || scsi.phase == SCSI_STATUS ||
                    scsi.phase == SCSI_MESSAGE_IN)
                        data |= 0x04;   /* I/O */
                if (scsi.icr & ICR_SEL)
                        data |= 0x02;
                break;
        case 5:
                data = (scsi.icr & ICR_ACK ? BSR_ACK : 0) |
                       (scsi.icr & ICR_ATN ? BSR_ATN : 0) |
                       (scsi.irq ? BSR_IRQ : 0) |
                       (scsi_phase_match() ? BSR_PHASE_MATCH : 0) |
                       (scsi_get_drq() ? BSR_DRQ : 0);
                if ((scsi.mr & MR_DMA) &&
                    scsi.phase != SCSI_DATA_IN &&
                    scsi.phase != SCSI_DATA_OUT)
                        data |= BSR_DMA_END;
                break;
        case 6:
                if (scsi.last_byte_ready)
                        data = scsi_take_dma_last_byte();
                else
                        data = scsi.cdr;
                break;
        case 7:
                scsi_set_irq(0);
                break;
        }
        return data;
}

static void scsi_controller_reset(void)
{
        scsi_free_buffers();
        scsi.phase = SCSI_FREE;
        scsi.mr = scsi.icr = scsi.tcr = scsi.odr = scsi.cdr = scsi.selen = 0;
        scsi.req = scsi.irq = scsi.dma_armed = 0;
        scsi.last_byte_ready = 0;
        scsi.sel_id = scsi.sel_atn = 0;
        scsi.cmdpos = scsi.cmdlen = 0;
        scsi.status = 0;
}

static void scsi_reg_write(int reg, uint8_t data)
{
        switch (reg) {
        case 0:
                scsi.odr = data;
                scsi_try_selection();
                break;

        case 1: {
                uint8_t old = scsi.icr;

                scsi.icr = data;
                if (data & ICR_RST) {
                        if (!(old & ICR_RST)) {
                                scsi_controller_reset();
                                scsi_set_irq(1);
                        }
                        break;
                }
                if ((data & ICR_SEL) && !(old & ICR_SEL) &&
                    scsi.phase == SCSI_ARBITRATION) {
                        scsi_set_phase(SCSI_SELECTION);
                }
                if ((data & ICR_ACK) && !(old & ICR_ACK))
                        scsi_assert_ack();
                else if (!(data & ICR_ACK) && (old & ICR_ACK))
                        scsi_deassert_ack();
                scsi_try_selection();
                break;
        }

        case 2: {
                uint8_t old = scsi.mr;

                scsi.mr = data;
                if (data & MR_ARBITRATE) {
                        if (!(old & MR_ARBITRATE) ||
                            scsi.phase != SCSI_ARBITRATION)
                                scsi_set_phase(SCSI_ARBITRATION);
                } else {
                        /* Leaving arbitration returns the bus to free so
                         * that the Mac ROM's manual SELECT sequence (which
                         * clears MR after setting SEL/ODR) can proceed. */
                        if ((old & MR_ARBITRATE) &&
                            scsi.phase == SCSI_ARBITRATION)
                                scsi_set_phase(SCSI_FREE);
                        if (!(data & MR_DMA))
                                scsi.dma_armed = 0;
                        scsi_try_selection();
                }
                break;
        }

        case 3:
                scsi.tcr = data & 0x0f;
                break;

        case 4:
                scsi.selen = data;
                break;

        case 5:
        case 6:
        case 7:
                if (scsi.mr & MR_DMA) {
                        scsi.dma_armed = 1;
                        if (scsi.phase == SCSI_DATA_IN &&
                            scsi.inpos >= scsi.inlen) {
                                scsi.last_byte_ready = 1;
                                scsi.req = 0;
                        }
                }
                break;
        }
}

static uint8_t scsi_dma_read(void)
{
        uint8_t data = scsi.cdr;

        if (scsi.last_byte_ready)
                return scsi_take_dma_last_byte();
        if ((scsi.mr & MR_DMA) && scsi_phase_match())
                scsi_deassert_ack();
        return data;
}

static void scsi_dma_write(uint8_t data)
{
        scsi.odr = data;
        if (scsi.dma_armed &&
            (scsi.phase == SCSI_DATA_OUT || scsi.phase == SCSI_COMMAND))
                scsi_deassert_ack();
}

void scsi_init(void)
{
        memset(&scsi, 0, sizeof(scsi));
        scsi.phase = SCSI_FREE;
}

void scsi_reset(void)
{
        scsi_controller_reset();
        for (int i = 0; i < SCSI_NUM_IDS; i++) {
                scsi.targets[i].sense_key = 0;
                scsi.targets[i].sense_asc = 0;
                scsi.targets[i].sense_ascq = 0;
        }
}

uint8_t scsi_read(unsigned int offset)
{
        int reg = (offset >> 4) & 7;

        if (offset & 0x200)
                return scsi_dma_read();
        return scsi_reg_read(reg);
}

void scsi_write(unsigned int offset, uint8_t data)
{
        int reg = (offset >> 4) & 7;

        if (offset & 0x200) {
                scsi_dma_write(data);
                return;
        }
        scsi_reg_write(reg, data);
}

static int scsi_attach_common(int id, const disc_descr_t *disc,
                              uint8_t device_type, uint32_t block_size)
{
        if (id < 0 || id >= SCSI_NUM_IDS - 1 || !disc)
                return -1;
        if (scsi.targets[id].attached)
                return -1;
        if (!disc->base && !disc->size && !disc->op_read && !disc->op_write)
                return -1;
        scsi.targets[id].media = *disc;
        if (device_type == 5)
                scsi.targets[id].media.read_only = 1;
        scsi.targets[id].device_type = device_type;
        scsi.targets[id].block_size = block_size;
        scsi.targets[id].attached = 1;
        scsi.targets[id].sense_key = 0;
        scsi.targets[id].sense_asc = 0;
        scsi.targets[id].sense_ascq = 0;
        return 0;
}

int scsi_attach(int id, const disc_descr_t *disc)
{
        return scsi_attach_common(id, disc, 0, SCSI_BLOCK_SIZE);
}

int scsi_attach_cdrom(int id, const disc_descr_t *disc)
{
        return scsi_attach_common(id, disc, 5, SCSI_CD_BLOCK_SIZE);
}

int scsi_detach(int id)
{
        if (id < 0 || id >= SCSI_NUM_IDS - 1)
                return -1;
        if (!scsi.targets[id].attached)
                return -1;
        memset(&scsi.targets[id], 0, sizeof(scsi.targets[id]));
        return 0;
}

int scsi_is_attached(int id)
{
        if (id < 0 || id >= SCSI_NUM_IDS - 1)
                return 0;
        return scsi.targets[id].attached;
}
