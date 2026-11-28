/*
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

#ifndef SCSI_H
#define SCSI_H

#include <stdint.h>

#include "disc.h"

#define SCSI_BASE       0x580000        /* Mac Plus NCR5380 window */
#define SCSI_NUM_IDS    8

void    scsi_init(void);
void    scsi_reset(void);

/* CPU-visible NCR5380 register/DACK window (offset from SCSI_BASE). */
uint8_t scsi_read(unsigned int offset);
void    scsi_write(unsigned int offset, uint8_t data);

/* Attach or detach a block device at SCSI ID 0..6.  The descriptor is
 * copied, so the media buffer/callbacks must remain valid while attached.
 */
int     scsi_attach(int id, const disc_descr_t *disc);
/* Attach a CD-ROM; reads use 2048-byte logical blocks and writes are
 * rejected as write-protected. */
int     scsi_attach_cdrom(int id, const disc_descr_t *disc);
int     scsi_detach(int id);
int     scsi_is_attached(int id);

#endif
