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

#ifndef IWM_H
#define IWM_H

#include <stdint.h>

#include "disc.h"

/* Apple IWM floppy controller, as used on the Macintosh Plus.
 *
 * Registers are decoded from the low four bits of the address, with the
 * IWM base at 0xDFE1FF.  The CPU-visible window is 0xDFE1FF-0xE001FE.
 */
void    iwm_init(const disc_descr_t discs[DISC_NUM_DRIVES]);
void    iwm_reset(void);

uint8_t iwm_read(unsigned int offset);
void    iwm_write(unsigned int offset, uint8_t data);
void    iwm_tick(int cpu_cycles);

/* VIA port A bit 5 is the head/side select input to the drive. */
void    iwm_set_side(int side);

/* Media change notifications from the generic disc layer. */
int     iwm_disk_insert(int drive, const disc_descr_t *disc);
int     iwm_disk_eject(int drive);

#endif
