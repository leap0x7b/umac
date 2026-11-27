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

#ifndef SCC_H
#define SCC_H

#include <stdint.h>

/* Callbacks for various SCC events: */
struct scc_cb {
        void (*irq_set)(int status);
        /* A byte was transmitted on a channel (0 = A, 1 = B). */
        void (*tx)(int channel, uint8_t data);
        /* Modem control outputs. */
        void (*rts)(int channel, int state);
        void (*dtr)(int channel, int state);
};

void    scc_init(struct scc_cb *cb);
void    scc_reset(void);
void    scc_write(unsigned int address, uint8_t data);
uint8_t scc_read(unsigned int address);

/* Replace the transmit callback after init (e.g. when a host serial
 * bridge is enabled). */
void    scc_set_tx_callback(void (*tx)(int channel, uint8_t data));

/* Number of bytes the channel's receive FIFO can accept right now. */
int     scc_rx_free(int channel);

/* Advance by CPU cycles (the SCC RTxC clock is derived internally). */
void    scc_tick(int cpu_cycles);

/* Set a new state for the DCD pins (1 = carrier detected / pin asserted). */
void    scc_set_dcd(int a, int b);
/* Set a new state for the CTS pins (1 = clear to send). */
void    scc_set_cts(int a, int b);
/* Set one channel's CTS pin without changing the other. */
void    scc_set_cts_line(int channel, int state);
/* Deliver a received byte to a channel (0 = A, 1 = B). */
void    scc_rx(int channel, uint8_t data);
/* Deliver a received byte together with RR1 error/status bits. */
void    scc_rx_status(int channel, uint8_t data, uint8_t status);
/* Check if the SCC master interrupt is enabled. */
int     scc_get_mie(void);
/* Interrupt acknowledge; returns the vector in RR2 (or -1). */
int     scc_irq_ack(void);

#endif
