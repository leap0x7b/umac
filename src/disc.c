/* umac disc emulation
 *
 * Contains a PV wrapper around a cut-down version of Basilisk II's
 * sony.cpp disc driver, with copyright/licence as shown inline below.
 *
 * Remaining (top) code is Copyright 2024 Matt Evans.
 *
 */

#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include <stdlib.h>

#include "disc.h"
#include "iwm.h"
#include "m68k.h"
#include "machw.h"

#ifdef DEBUG
#define DDBG(...)       printf(__VA_ARGS__)
#else
#define DDBG(...)       do {} while(0)
#endif

#define DERR(...)       fprintf(stderr, __VA_ARGS__)

extern void umac_disc_ejected(void);

// B2 decls:
static int16_t SonyOpen(uint32_t pb, uint32_t dce, uint32_t status);
static int16_t SonyPrime(uint32_t pb, uint32_t dce);
static int16_t SonyControl(uint32_t pb, uint32_t dce);
static int16_t SonyStatus(uint32_t pb, uint32_t dce);

static void    SonyInit(disc_descr_t discs[DISC_NUM_DRIVES]);

void    disc_init(disc_descr_t discs[DISC_NUM_DRIVES])
{
        SonyInit(discs);
}

/* This is the entrypoint redirected from the PV .Sony replacement driver.
 * Largely re-uses code from Basilisk!
 */
int     disc_pv_hook(uint8_t opcode)
{
        uint32_t a0 = m68k_get_reg(NULL, M68K_REG_A0);
        uint32_t a1 = m68k_get_reg(NULL, M68K_REG_A1);
        uint32_t a2 = m68k_get_reg(NULL, M68K_REG_A2);
        uint32_t d0 = 0;

        switch(opcode) {
        case 0: // Open
                DDBG("[Disc: OPEN]\n");
                d0 = SonyOpen(ADR24(a0), ADR24(a1), ADR24(a2));
                break;
        case 1: // Prime
                DDBG("[Disc: PRIME]\n");
                d0 = SonyPrime(ADR24(a0), ADR24(a1));
                break;
        case 2: // Control
                DDBG("[Disc: CONTROL]\n");
                d0 = SonyControl(ADR24(a0), ADR24(a1));
                break;
        case 3: // Status
                DDBG("[Disc: STATUS]\n");
                d0 = SonyStatus(ADR24(a0), ADR24(a1));
                break;

        default:
                DERR("[Disc PV op %02x unhandled!]\n", opcode);
                return -1;
        };

        // Return val:
        m68k_set_reg(M68K_REG_D0, d0);
        return 0;
}

////////////////////////////////////////////////////////////////////////////////
// Basilisk II code follows

#define WriteMacInt32(addr, val)        RAM_WR32(addr, val)
#define WriteMacInt16(addr, val)        RAM_WR16(addr, val)
#define WriteMacInt8(addr, val)         RAM_WR8(addr, val)
#define ReadMacInt32(addr)              RAM_RD32(addr)
#define ReadMacInt16(addr)              RAM_RD16(addr)
#define ReadMacInt8(addr)               RAM_RD8(addr)

#define Mac2HostAddr(addr)              (ram_get_base() + ADR24(addr))

// These access host pointers, in BE/unaligned:
#define WriteBEInt32(addr, val)         WRITE_LONG(((uint8_t *)(addr)), 0, val)
#define WriteBEInt16(addr, val)         WRITE_WORD(((uint8_t *)(addr)), 0, val)
#define WriteBEInt8(addr, val)          WRITE_BYTE(((uint8_t *)(addr)), 0, val)

/*
 *  sony.cpp - Replacement .Sony driver (floppy drives)
 *
 *  Basilisk II (C) 1997-2008 Christian Bauer
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

/*
 *  SEE ALSO
 *    Inside Macintosh: Devices, chapter 1 "Device Manager"
 *    Technote DV 05: "Drive Queue Elements"
 *    Technote DV 07: "Forcing Floppy Disk Size to be Either 400K or 800K"
 *    Technote DV 17: "Sony Driver: What Your Sony Drives For You"
 *    Technote DV 23: "Driver Education"
 *    Technote FL 24: "Don't Look at ioPosOffset for Devices"
 */

#include "b2_macos_util.h"

#define SONY_STATUS_SIZE        30      /* Keep in sync with sonydrv.S */
#define SONY_ICON_SIZE          258

/* Floppy drive/media icon, from Basilisk II (GPLv2). */
static const uint8_t sony_floppy_icon[SONY_ICON_SIZE] = {
        0x7f, 0xff, 0xff, 0xf8, 0x81, 0x00, 0x01, 0x04, 0x81, 0x00, 0x71, 0x02, 0x81, 0x00, 0x89, 0x01,
        0x81, 0x00, 0x89, 0x01, 0x81, 0x00, 0x89, 0x01, 0x81, 0x00, 0x89, 0x01, 0x81, 0x00, 0x89, 0x01,
        0x81, 0x00, 0x71, 0x01, 0x81, 0x00, 0x01, 0x01, 0x80, 0xff, 0xfe, 0x01, 0x80, 0x00, 0x00, 0x01,
        0x80, 0x00, 0x00, 0x01, 0x80, 0x00, 0x00, 0x01, 0x80, 0x00, 0x00, 0x01, 0x80, 0x00, 0x00, 0x01,
        0x80, 0x00, 0x00, 0x01, 0x80, 0x00, 0x00, 0x01, 0x87, 0xff, 0xff, 0xe1, 0x88, 0x00, 0x00, 0x11,
        0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11,
        0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11,
        0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11, 0x88, 0x00, 0x00, 0x11, 0x7f, 0xff, 0xff, 0xfe,
        0x7f, 0xff, 0xff, 0xf8, 0xff, 0xff, 0xff, 0xfc, 0xff, 0xff, 0xff, 0xfe, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x7f, 0xff, 0xff, 0xfe,
        0x00, 0x00
};

static uint32_t sony_drive_icon_addr;
static uint32_t sony_disk_icon_addr;


// Struct for each drive
typedef struct sony_drive_info {
	int num;			// Drive number
	uint8_t *data;          // If non-zero, direct mapping of block data
        unsigned int size;
	int disk_present;	// Flag: media is inserted
	int to_be_mounted;	// Flag: drive must be mounted in accRun
	uint32_t mount_at_tick;	// Earliest Ticks value for a mount event
	int read_only;		// Flag: force write protection
	uint32_t status;	// Mac address of drive status record
	void *op_ctx;
	disc_op_read op_read;   // Callback for read (when data == 0)
	disc_op_write op_write; //  ''    ''    write  ''
} sony_drinfo_t;

// List of drives handled by this driver
static sony_drinfo_t drives[DISC_NUM_DRIVES];

/*
 *  Get reference to drive info or drives.end() if not found
 */

static sony_drinfo_t *get_drive_info(int num)
{
        for (int i = 0; i < DISC_NUM_DRIVES; i++) {
                if (drives[i].num == num)
                        return &drives[i];
        }
        return 0;
}

/*
 *  Initialization
 */

static int sony_media_present(const sony_drinfo_t *info)
{
        return info->data != NULL || info->size != 0 ||
               info->op_read != NULL || info->op_write != NULL;
}

void SonyInit(disc_descr_t discs[DISC_NUM_DRIVES])
{
        for (int i = 0; i < DISC_NUM_DRIVES; i++) {
                drives[i].num = 0;
                drives[i].read_only = discs[i].read_only;
                drives[i].data = discs[i].base;
                drives[i].size = discs[i].size;
                drives[i].op_ctx = discs[i].op_ctx;
                drives[i].op_read = discs[i].op_read;
                drives[i].op_write = discs[i].op_write;
                drives[i].disk_present = sony_media_present(&drives[i]);
                drives[i].to_be_mounted = 0;
                drives[i].mount_at_tick = 0;
        }
}

int disc_get_num_drives(void)
{
        return DISC_NUM_DRIVES;
}

int disc_is_inserted(int drive)
{
        if (drive < 0 || drive >= DISC_NUM_DRIVES)
                return 0;
        return drives[drive].disk_present;
}

int disc_insert(int drive, const disc_descr_t *disc)
{
        sony_drinfo_t *info;

        if (drive < 0 || drive >= DISC_NUM_DRIVES || !disc)
                return -1;
        info = &drives[drive];
        if (info->disk_present)
                return -1;

        info->data = disc->base;
        info->size = disc->size;
        info->read_only = disc->read_only;
        info->op_ctx = disc->op_ctx;
        info->op_read = disc->op_read;
        info->op_write = disc->op_write;
        info->disk_present = sony_media_present(info);
        if (!info->disk_present) {
                info->data = NULL;
                info->size = 0;
                return -1;
        }

        /* The Sony driver's accRun notices this and posts a disk event. */
        info->to_be_mounted = 1;
        info->mount_at_tick = ReadMacInt32(0x16a);
        iwm_disk_insert(drive, disc);

        if (info->status) {
                WriteMacInt8(info->status + dsWriteProt,
                             info->read_only ? 0xff : 0);
        }
        return 0;
}

int disc_eject(int drive)
{
        sony_drinfo_t *info;

        if (drive < 0 || drive >= DISC_NUM_DRIVES)
                return -1;
        info = &drives[drive];

        info->disk_present = 0;
        info->to_be_mounted = 0;
        info->data = NULL;
        info->size = 0;
        info->op_ctx = NULL;
        info->op_read = NULL;
        info->op_write = NULL;
        iwm_disk_eject(drive);

        if (info->status) {
                WriteMacInt8(info->status + dsDiskInPlace, 0);
                WriteMacInt8(info->status + dsWriteProt, 0);
        }
        return 0;
}

/*
 *  Set error code in DskErr
 */

static int16_t set_dsk_err(int16_t err)
{
	DDBG("set_dsk_err(%d)\n", err);
	WriteMacInt16(0x142, err);
	return err;
}

/*
 *  Find first free drive number, starting at num
 */

static int is_drive_number_free(int num)
{
        uint32_t e = ReadMacInt32(0x308 + qHead);
        while (e) {
                uint32_t d = e - dsQLink;
                if ((int)ReadMacInt16(d + dsQDrive) == num)
                        return 0;
                e = ReadMacInt32(e + qLink);
        }
        return 1;
}

int FindFreeDriveNumber(int num)
{
        while (!is_drive_number_free(num))
                num++;
        return num;
}

const int SonyRefNum = -5;                              // RefNum of driver

/*
 *  Driver Open() routine
 */
int16_t SonyOpen(uint32_t pb, uint32_t dce, uint32_t status)
{
	DDBG("SonyOpen\n");

	// Set up DCE
	WriteMacInt32(dce + dCtlPosition, 0);
	WriteMacInt16(dce + dCtlQHdr + qFlags, (ReadMacInt16(dce + dCtlQHdr + qFlags) & 0xff00) | 3);	// Version number, must be >=3 or System 8 will replace us

	// Set up fake SonyVars
	WriteMacInt32(0x134, 0xdeadbeef);

	// Clear DskErr
	set_dsk_err(0);

	// Install drives
        for (int i = 0; i < DISC_NUM_DRIVES; i++) {
                sony_drinfo_t *info = &drives[i];

                info->num = i + 1;      // 1 = internal, 2 = external
                info->to_be_mounted = 0;
                info->status = status + (i * SONY_STATUS_SIZE);
                DDBG(" Drv %d Sts at %08x\n", info->num, info->status);

                // Set up drive status
                // ME: do 800K, double sided (see IM)
                WriteMacInt16(info->status + dsQType, sony);
                WriteMacInt8(info->status + dsInstalled, 1);
                WriteMacInt8(info->status + dsSides, 0xff); // 2 sides
                WriteMacInt8(info->status + dsTwoSideFmt, 0xff); //
                //WriteMacInt8(info->status + dsNewIntf, 0xff);
                WriteMacInt8(info->status + dsMFMDrive, 0);	// 0 = 400/800K GCR drive)
                WriteMacInt8(info->status + dsMFMDisk, 0);
                //WriteMacInt8(info->status + dsTwoMegFmt, 0xff);	// 1.44MB (0 = 720K)

                if (info->disk_present) {
                        WriteMacInt8(info->status + dsDiskInPlace, 1);	// Inserted removable disk
                        WriteMacInt8(info->status + dsWriteProt, info->read_only ? 0xff : 0);
                        info->to_be_mounted = (i > 0);
                        if (info->to_be_mounted)
                                info->mount_at_tick =
                                        ReadMacInt32(0x16a) + 120;
                        DDBG(" disk inserted\n");
                } else {
                        WriteMacInt8(info->status + dsDiskInPlace, 0);	// No disk
                        WriteMacInt8(info->status + dsWriteProt, 0);
                        DDBG(" no disk inserted\n");
                }
        }

        // Icons live after the drive status records in the same block.
        uint32_t icon_base = status +
                             (DISC_NUM_DRIVES * SONY_STATUS_SIZE);
        uint8_t *icon_host = Mac2HostAddr(icon_base);

        memcpy(icon_host, sony_floppy_icon, SONY_ICON_SIZE);
        memcpy(icon_host + SONY_ICON_SIZE, sony_floppy_icon,
               SONY_ICON_SIZE);
        sony_drive_icon_addr = icon_base;
        sony_disk_icon_addr = icon_base + SONY_ICON_SIZE;

        // Original code added drive queue entries here (invoked trap
        // to AddDrive), but our driver does this after this PV call
        // returns, one entry per drive status record.
        (void)pb;

        return noErr;
}


/*
 *  Driver Prime() routine
 */

int16_t SonyPrime(uint32_t pb, uint32_t dce)
{
        DDBG("Disc: PRIME %08x %08x\n", pb, dce);
	WriteMacInt32(pb + ioActCount, 0);

	// Drive valid and disk inserted?
        sony_drinfo_t *info = get_drive_info(ReadMacInt16(pb + ioVRefNum));
        DDBG("- info %p (ref %d)\n", (void *)info, ReadMacInt16(pb + ioVRefNum));
	if (!info)
		return set_dsk_err(nsDrvErr);
	if (!ReadMacInt8(info->status + dsDiskInPlace))
		return set_dsk_err(offLinErr);
	WriteMacInt8(info->status + dsDiskInPlace, 2);	// Disk accessed

	// Get parameters
	void *buffer = Mac2HostAddr(ReadMacInt32(pb + ioBuffer)); // FIXME
	size_t length = ReadMacInt32(pb + ioReqCount);
	uint32_t position = ReadMacInt32(dce + dCtlPosition);
	if ((length & 0x1ff) || (position & 0x1ff)) {
                DDBG("- Bad param: length 0x%lx, pos 0x%x\n", length, position);
		return set_dsk_err(paramErr);
        }
        if ((position + length) > info->size) {
                DDBG("- Off end: length 0x%lx, pos 0x%x\n", length, position);
		return set_dsk_err(paramErr);
        }

	size_t actual = 0;
	if ((ReadMacInt16(pb + ioTrap) & 0xff) == aRdCmd) {
                DDBG("DISC: READ %ld from +0x%x\n", length, position);
                if (info->data) {
                        DDBG(" (Read buffer: %p)\n", (void *)&info->data[position]);
                        memcpy(buffer, &info->data[position], length);
                } else {
                        if (info->op_read) {
                                DDBG(" (read op into buffer)\n");
                                int r = info->op_read(info->op_ctx, buffer, position, length);
                                if (r < 0)
                                        return set_dsk_err(paramErr);
                        } else {
                                DERR("No disc read strategy!\n");
                                return set_dsk_err(offLinErr);
                        }
                }

		// Clear TagBuf
		WriteMacInt32(0x2fc, 0);
		WriteMacInt32(0x300, 0);
		WriteMacInt32(0x304, 0);
	} else {
                DDBG("DISC: WRITE %ld to +0x%x\n", length, position);

		// Write
		if (info->read_only)
			return set_dsk_err(wPrErr);

                DDBG("DISC: WRITE %ld to +0x%x\n", length, position);
                if (info->data) {
                        DDBG(" (Write buffer: %p)\n", (void *)&info->data[position]);
                        memcpy(&info->data[position], buffer, length);
                } else {
                        if (info->op_write) {
                                DDBG(" (write op into buffer)\n");
                                int r = info->op_write(info->op_ctx, buffer, position, length);
                                if (r < 0)
                                        return set_dsk_err(paramErr);
                        } else {
                                DERR("No disc write strategy!\n");
                                return set_dsk_err(offLinErr);
                        }
                }
        }

	// Update ParamBlock and DCE
	WriteMacInt32(pb + ioActCount, actual);
	WriteMacInt32(dce + dCtlPosition, ReadMacInt32(dce + dCtlPosition) + actual);
	return set_dsk_err(noErr);
}


/*
 *  Driver Control() routine
 */

int16_t SonyControl(uint32_t pb, uint32_t dce)
{
	uint16_t code = ReadMacInt16(pb + csCode);
	DDBG("SonyControl %d\n", code);

	// General codes
	switch (code) {
		case 1:		// KillIO (not supported)
			return set_dsk_err(-1);

		case 9:		// Track cache control (ignore, assume that host OS does the caching)
			return set_dsk_err(noErr);

                case 65: {	// Periodic action (accRun)
                        for (int i = 0; i < DISC_NUM_DRIVES; i++) {
                                sony_drinfo_t *info = &drives[i];

                                if (!info->disk_present || !info->to_be_mounted)
                                        continue;
                                if ((uint32_t)ReadMacInt32(0x16a) <
                                    info->mount_at_tick)
                                        continue;

                                info->to_be_mounted = 0;
                                WriteMacInt8(info->status + dsDiskInPlace, 1);
                                WriteMacInt8(info->status + dsWriteProt,
                                             info->read_only ? 0xff : 0);
                                DDBG(" mount drive %d\n", info->num);
                                set_dsk_err(noErr);
                                return info->num;
                        }
			return set_dsk_err(-1);
                }
	}

	// Drive valid?
	sony_drinfo_t *info = get_drive_info(ReadMacInt16(pb + ioVRefNum));
	if (!info)
		return set_dsk_err(nsDrvErr);

	// Drive-specific codes
	int16_t err = noErr;
	switch (code) {
		case 5:			// Verify disk
			if (ReadMacInt8(info->status + dsDiskInPlace) <= 0) {
				err = offLinErr;
			}
			break;

		case 6:			// Format disk
			if (info->read_only) {
				err = wPrErr;
/*			} else if (ReadMacInt8(info->status + dsDiskInPlace) > 0) {
				if (!SysFormat(info->fh))
					err = writErr;
*/
			} else
				err = offLinErr;
			break;

		case 7:			// Eject
			if (ReadMacInt8(info->status + dsDiskInPlace) > 0) {
                                DERR("DISC: EJECT\n");
//				SysEject(info->fh);

                                /* Actually remove the media from the
                                 * drive.  The drive itself stays installed,
                                 * but reports "no disk" from now on.
                                 */
                                info->disk_present = 0;
                                info->to_be_mounted = 0;
                                info->data = NULL;
                                info->size = 0;
                                info->op_ctx = NULL;
                                info->op_read = NULL;
                                info->op_write = NULL;

                                WriteMacInt8(info->status + dsDiskInPlace, 0);
                                WriteMacInt8(info->status + dsWriteProt, 0);

                                umac_disc_ejected();
			}
			break;

		case 8:			// Set tag buffer (ignore, not supported)
			break;
		case 21:		// Get drive icon
			if (sony_drive_icon_addr)
				WriteMacInt32(pb + csParam, sony_drive_icon_addr);
			else
				err = controlErr;
			break;

		case 22:		// Get disk icon
			if (sony_disk_icon_addr)
				WriteMacInt32(pb + csParam, sony_disk_icon_addr);
			else
				err = controlErr;
			break;

		case 23:		// Get drive info
			if (info->num == 1) {
				WriteMacInt32(pb + csParam, 0x0004);	// Internal SuperDrive
			} else {
				WriteMacInt32(pb + csParam, 0x0104);	// External SuperDrive
			}
			break;

		case 0x4350:	// Enable/disable retries ('CP')
			// Host-side image I/O is already reliable; accept the request.
			break;

		case 0x4744:	// Get raw track data ('GD')
			// Sector-mapped images don't have flux-level track data.
			err = controlErr;
			break;

		case 0x5343:	// Format and write to disk ('SC') in one pass
			if (ReadMacInt8(info->status + dsDiskInPlace) <= 0) {
				err = offLinErr;
			} else if (info->read_only) {
				err = wPrErr;
			} else if (info->size) {
				// The disk is already formatted; write the complete
				// sector image in one operation.
				uint8_t *data = Mac2HostAddr(
					ReadMacInt32(pb + csParam + 2));

				if (info->data) {
					memcpy(info->data, data, info->size);
				} else if (info->op_write) {
					if (info->op_write(info->op_ctx, data, 0,
							   info->size) < 0)
						err = writErr;
				} else {
					err = offLinErr;
				}
			} else {
				err = offLinErr;
			}
			break;
		default:
			DERR("WARNING: Unknown SonyControl(%d)\n", code);
			err = controlErr;
			break;
	}
        (void)dce;

	return set_dsk_err(err);
}


/*
 *  Driver Status() routine
 */

int16_t SonyStatus(uint32_t pb, uint32_t dce)
{
	uint16_t code = ReadMacInt16(pb + csCode);
	DDBG("SonyStatus %d\n", code);

	// Drive valid?
        sony_drinfo_t *info = get_drive_info(ReadMacInt16(pb + ioVRefNum));
	if (!info)
		return set_dsk_err(nsDrvErr);

	int16_t err = noErr;
	switch (code) {
		case 6:			// Return list of supported disk formats
			if (ReadMacInt16(pb + csParam) > 0) {	// At least one entry requested?
				uint32_t adr = ReadMacInt32(pb + csParam + 2);
				WriteMacInt16(pb + csParam, 1);		// 1 format supported
				WriteMacInt32(adr, 2880);			// 2880 sectors
				WriteMacInt32(adr + 4, 0xd2120050);	// DD, 2 heads, 18 secs/track, 80 tracks

				// Upper byte of format flags:
				//  bit #7: number of tracks, sectors, and heads is valid
				//  bit #6: current disk has this format
				//  bit #5: <unused>
				//  bit #4: double density
				//  bits #3..#0: number of heads
			} else {
				err = paramErr;
			}
			break;

		case 8:			// Get drive status
                        memcpy(pb + csParam + ram_get_base(), ram_get_base() + info->status, 22);
			break;

		case 10:		// Get disk type and MFM info
                        DERR("**** FIXME status op 10\n");
                        // Hack!
			WriteMacInt32(pb + csParam, 0xfe);
                        //ReadMacInt32(info->status + dsMFMDrive) & 0xffffff00 | 0xfe);	// 0xfe = SWIM2 controller
			break;
		case 0x4350:	// Measure disk speed at a given track ('CP')
			// The host image has no rotational timing to measure.
			break;

		case 0x4456:	// Duplicator (DiskCopy) version supported ('DV')
			WriteMacInt16(pb + csParam, 0x0410);	// Version 4.1+
			break;

		case 0x5250:	// Get floppy info record ('RP')
			// Not meaningful for sector-mapped images; report that
			// the call is unsupported rather than returning garbage.
			err = statusErr;
			break;
		case 0x5343:	// Get address header format byte ('SC')
			WriteMacInt8(pb + csParam, 0x02);	// 500 kbit/s (HD) MFM
			break;

		default:
			DERR("WARNING: Unknown SonyStatus(%d)\n", code);
			err = statusErr;
			break;
	}
        (void)dce;

	return set_dsk_err(err);
}
