/*
 * Copyright 2024 Matt Evans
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

#ifndef VIA_H
#define VIA_H

#include <stdint.h>

/* Callbacks for various VIA events: */
struct via_cb {
        /* Port output pin values (including pull-ups on input pins). */
        void (*ra_change)(uint8_t val);
        void (*rb_change)(uint8_t val);
        /* Port input pin values. */
        uint8_t (*ra_in)(void);
        uint8_t (*rb_in)(void);
        /* A byte has been shifted out of the shift register. */
        void (*sr_tx)(uint8_t val);
        /* IRQ output changed. */
        void (*irq_set)(int status);
        /* Optional control-line / handshake outputs. */
        void (*ca2_out)(int state);
        void (*cb1_out)(int state);
        void (*cb2_out)(int state);
};

void    via_init(struct via_cb *cb);
void    via_reset(void);
void    via_write(unsigned int address, uint8_t data);
uint8_t via_read(unsigned int address);

/* Advance by CPU cycles.  The VIA E clock is CPU/10 on the Mac. */
void    via_tick(int cpu_cycles);
/* Limit a CPU cycle quantum so a counter event is not overshot. */
int     via_limit_cycles(int cpu_cycles);

/* Trigger an event on CA1 or CA2 (legacy helper: 1 = CA2, 2 = CA1). */
void    via_caX_event(int ca);
void    via_pulse_ca1(void);
void    via_pulse_ca2(void);
void    via_pulse_cb1(void);
void    via_pulse_cb2(void);

/* Drive control/pin inputs.  State is the logic level (1 = high). */
void    via_set_ca1(int state);
void    via_set_ca2(int state);
void    via_set_cb1(int state);
void    via_set_cb2(int state);
void    via_set_pb6(int state);

/* Deliver a byte to the shift register (keyboard response). */
void    via_sr_rx(uint8_t val);

int     via_get_irq(void);

#endif
