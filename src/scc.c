/* umac SCC emulation
 *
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

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "scc.h"

#ifdef DEBUG
#define SDBG(...)       printf(__VA_ARGS__)
#else
#define SDBG(...)       do {} while(0)
#endif

#define SCC_CHANNEL_A   0
#define SCC_CHANNEL_B   1

/* RR0 bits */
#define SCC_RR0_RX_AVAIL        0x01
#define SCC_RR0_ZERO_COUNT      0x02
#define SCC_RR0_TX_EMPTY        0x04
#define SCC_RR0_DCD             0x08
#define SCC_RR0_SYNC_HUNT       0x10
#define SCC_RR0_CTS             0x20
#define SCC_RR0_TX_UNDERRUN     0x40
#define SCC_RR0_BREAK_ABORT     0x80

/* RR1 bits */
#define SCC_RR1_ALL_SENT        0x01
#define SCC_RR1_RESIDUE         0x06
#define SCC_RR1_PARITY_ERROR    0x10
#define SCC_RR1_RX_OVERRUN      0x20
#define SCC_RR1_CRC_FRAMING     0x40
#define SCC_RR1_EOF             0x80

/* WR1 bits */
#define SCC_WR1_EXT_IE          0x01
#define SCC_WR1_TX_IE           0x02
#define SCC_WR1_PARITY_SPECIAL  0x04
#define SCC_WR1_RX_INT_MASK     0x18
#define SCC_WR1_RX_INT_FIRST    0x08
#define SCC_WR1_RX_INT_ALL      0x10
#define SCC_WR1_RX_INT_SPECIAL  0x18

/* WR3 bits */
#define SCC_WR3_RX_ENABLE       0x01
#define SCC_WR3_ADDR_SEARCH     0x04
#define SCC_WR3_RX_CRC          0x08
#define SCC_WR3_ENTER_HUNT      0x10
#define SCC_WR3_AUTO_ENABLES    0x20

/* WR5 bits */
#define SCC_WR5_TX_CRC          0x01
#define SCC_WR5_RTS             0x02
#define SCC_WR5_SDLC_CRC16      0x04
#define SCC_WR5_TX_ENABLE       0x08
#define SCC_WR5_SEND_BREAK      0x10
#define SCC_WR5_DTR             0x80

/* WR9 bits */
#define SCC_WR9_VIS             0x01
#define SCC_WR9_NV              0x02
#define SCC_WR9_DLC             0x04
#define SCC_WR9_MIE             0x08
#define SCC_WR9_SHSL            0x10

/* WR14 bits */
#define SCC_WR14_BRG_ENABLE     0x01
#define SCC_WR14_BRG_SOURCE     0x02
#define SCC_WR14_AUTO_ECHO      0x08
#define SCC_WR14_LOCAL_LOOPBACK 0x10

/* WR15 bits */
#define SCC_WR15_ZERO_COUNT     0x02
#define SCC_WR15_DCD            0x08
#define SCC_WR15_SYNC_HUNT      0x10
#define SCC_WR15_CTS            0x20
#define SCC_WR15_TX_UNDERRUN    0x40
#define SCC_WR15_BREAK_ABORT    0x80

/* Interrupt sources, as used for vector modification. */
#define SCC_INT_TX              0
#define SCC_INT_EXT             1
#define SCC_INT_RX              2
#define SCC_INT_SPECIAL         3

/* Interrupt state indices, ordered by priority. */
#define SCC_INT_A_EXT           0
#define SCC_INT_A_TX            1
#define SCC_INT_A_RX            2
#define SCC_INT_B_EXT           3
#define SCC_INT_B_TX            4
#define SCC_INT_B_RX            5

#define SCC_RX_FIFO_SIZE        8
#define SCC_TX_FIFO_SIZE        1

/* SCC RTxC is 3.672MHz on the compact Macs, the CPU is 7.8336MHz. */
#define SCC_CLOCK_HZ            3672000u
#define SCC_CPU_CLOCK_HZ        7833600u

struct scc_channel {
        uint8_t wr[16];
        uint8_t rr10;

        uint8_t rx_data[SCC_RX_FIFO_SIZE + 1];
        uint8_t rx_error[SCC_RX_FIFO_SIZE + 1];
        int     rx_head, rx_tail, rx_count;

        uint8_t tx_data[SCC_TX_FIFO_SIZE];
        int     tx_head, tx_tail, tx_count;

        uint8_t rx_int_mode;
        uint8_t first_char;
        uint8_t tx_int_disarm;

        uint8_t dcd, cts;
        uint8_t hunt;
        uint8_t sdlc;
        uint8_t loopback;
        uint8_t auto_echo;
        uint8_t tx_enable;
        uint8_t rx_enable;
        uint8_t send_break;

        uint8_t tx_underrun;
        uint8_t break_abort;
        uint8_t zero_count;

        uint8_t extint_latch;
        uint8_t extint_states;

        uint8_t dtr, rts;

        uint16_t brg_constant;
        uint32_t brg_counter;
        uint32_t tx_frame_bytes;
};

struct scc {
        struct scc_channel ch[2];
        struct scc_cb cb;

        uint8_t reg_ptr;        /* shared WR0 register pointer */
        uint8_t wr9;            /* shared master interrupt control */
        uint8_t wr2;            /* shared interrupt vector */

        uint8_t int_state[6];
        uint8_t int_source[6];
        int     irq;

        uint64_t clock_accum;
};

static struct scc scc;

static void scc_check_irq(void);
static void scc_trigger_interrupt(int ch, int type);
static void scc_clear_interrupt(int ch, int type);
static uint8_t scc_rr0_raw(struct scc_channel *c);
static void scc_update_extint(int ch);
static void scc_reset_channel(int ch);

static int scc_int_index(int ch, int type)
{
        int base;

        switch (type) {
        case SCC_INT_EXT:
                base = SCC_INT_A_EXT;
                break;
        case SCC_INT_TX:
                base = SCC_INT_A_TX;
                break;
        case SCC_INT_RX:
        case SCC_INT_SPECIAL:
        default:
                base = SCC_INT_A_RX;
                break;
        }
        return base + (ch ? 3 : 0);
}

static void scc_check_irq(void)
{
        int irq = 0;

        if (scc.wr9 & SCC_WR9_MIE) {
                for (int i = 0; i < 6; i++) {
                        if (scc.int_state[i]) {
                                irq = 1;
                                break;
                        }
                }
        }

        if (irq != scc.irq) {
                scc.irq = irq;
                if (scc.cb.irq_set)
                        scc.cb.irq_set(irq);
        }
}

static uint8_t scc_rr0_raw(struct scc_channel *c)
{
        uint8_t v = 0;

        if (c->rx_count)
                v |= SCC_RR0_RX_AVAIL;
        if (c->zero_count)
                v |= SCC_RR0_ZERO_COUNT;
        if (!c->tx_count)
                v |= SCC_RR0_TX_EMPTY;
        if (c->dcd)
                v |= SCC_RR0_DCD;
        if (c->hunt)
                v |= SCC_RR0_SYNC_HUNT;
        if (c->cts)
                v |= SCC_RR0_CTS;
        if (c->tx_underrun)
                v |= SCC_RR0_TX_UNDERRUN;
        if (c->break_abort)
                v |= SCC_RR0_BREAK_ABORT;

        return v;
}

static uint8_t scc_rr0(struct scc_channel *c)
{
        uint8_t v = scc_rr0_raw(c);

        if (c->extint_latch) {
                uint8_t mask = c->wr[15] & 0xfa;
                v = (uint8_t)((v & ~mask) | (c->extint_states & mask));
        }
        return v;
}

static uint8_t scc_rr1(struct scc_channel *c)
{
        uint8_t v = SCC_RR1_ALL_SENT | SCC_RR1_RESIDUE;

        if (c->rx_count)
                v |= c->rx_error[c->rx_head] & 0xf0;
        return v;
}

static uint8_t scc_modify_vector(struct scc *s, uint8_t vec, int ch, uint8_t src)
{
        src &= 3;
        if (ch == SCC_CHANNEL_A)
                src |= 4;

        if (s->wr9 & SCC_WR9_SHSL) {
                /* V4-V6 carry the status, with the bit order reversed. */
                uint8_t v = (uint8_t)(((src & 4) >> 2) |
                                      (src & 2) |
                                      ((src & 1) << 2));
                return (uint8_t)((vec & 0x8f) | (v << 4));
        } else {
                return (uint8_t)((vec & 0xf1) | (src << 1));
        }
}

static int scc_highest_pending(void)
{
        static const int priority[6] = {
                SCC_INT_A_RX, SCC_INT_A_TX, SCC_INT_A_EXT,
                SCC_INT_B_RX, SCC_INT_B_TX, SCC_INT_B_EXT
        };

        for (int i = 0; i < 6; i++) {
                if (scc.int_state[priority[i]])
                        return priority[i];
        }
        return -1;
}

static uint8_t scc_rr2(int ch)
{
        uint8_t vec = scc.wr2;

        if (ch == SCC_CHANNEL_B) {
                int ip = scc_highest_pending();
                int src_ch = SCC_CHANNEL_B;
                uint8_t src = SCC_INT_SPECIAL;

                if (ip >= 0) {
                        src_ch = (ip <= SCC_INT_A_RX) ?
                                 SCC_CHANNEL_A : SCC_CHANNEL_B;
                        src = scc.int_source[ip];
                }
                vec = scc_modify_vector(&scc, vec, src_ch, src);
        }
        return vec;
}

static uint8_t scc_rr3(int ch)
{
        uint8_t v = 0;

        if (ch != SCC_CHANNEL_A)
                return 0;

        for (int i = 0; i < 6; i++) {
                if (scc.int_state[i])
                        v |= (uint8_t)(1 << i);
        }
        return v;
}

static void scc_trigger_interrupt(int ch, int type)
{
        int index = scc_int_index(ch, type);
        struct scc_channel *c = &scc.ch[ch];

        /* A source only has its IP set while its interrupt enable is set. */
        switch (type) {
        case SCC_INT_TX:
                if (!(c->wr[1] & SCC_WR1_TX_IE))
                        return;
                break;
        case SCC_INT_EXT:
                if (!(c->wr[1] & SCC_WR1_EXT_IE))
                        return;
                break;
        case SCC_INT_RX:
        case SCC_INT_SPECIAL:
                if (!c->rx_int_mode)
                        return;
                break;
        default:
                return;
        }

        scc.int_state[index] = 1;
        scc.int_source[index] = (uint8_t)type;
        scc_check_irq();
}

static void scc_clear_interrupt(int ch, int type)
{
        int index = scc_int_index(ch, type);

        scc.int_state[index] = 0;
        scc_check_irq();
}

static int scc_special_condition(struct scc_channel *c, uint8_t status)
{
        uint8_t special = SCC_RR1_CRC_FRAMING | SCC_RR1_RX_OVERRUN;
        if (c->wr[1] & SCC_WR1_PARITY_SPECIAL)
                special |= SCC_RR1_PARITY_ERROR;
        return (status & special) != 0;
}

static int scc_rx_holds_special(struct scc_channel *c)
{
        return (c->rx_int_mode == (SCC_WR1_RX_INT_FIRST >> 3)) ||
               (c->rx_int_mode == (SCC_WR1_RX_INT_SPECIAL >> 3));
}

static void scc_check_rx_interrupt(int ch)
{
        struct scc_channel *c = &scc.ch[ch];

        if (!c->rx_count)
                return;

        switch (c->rx_int_mode) {
        case SCC_WR1_RX_INT_FIRST >> 3:
                if (c->first_char) {
                        scc_trigger_interrupt(ch, SCC_INT_RX);
                        c->first_char = 0;
                }
                break;
        case SCC_WR1_RX_INT_ALL >> 3:
                if (scc_special_condition(c, c->rx_error[c->rx_head]))
                        scc_trigger_interrupt(ch, SCC_INT_SPECIAL);
                else
                        scc_trigger_interrupt(ch, SCC_INT_RX);
                break;
        case SCC_WR1_RX_INT_SPECIAL >> 3:
                if (scc_special_condition(c, c->rx_error[c->rx_head]))
                        scc_trigger_interrupt(ch, SCC_INT_SPECIAL);
                break;
        default:
                break;
        }
}

static void scc_receive_byte(int ch, uint8_t data, uint8_t status)
{
        struct scc_channel *c = &scc.ch[ch];

        if (!c->rx_enable)
                return;

        /* Auto Enables gates the receiver on DCD. */
        if ((c->wr[3] & SCC_WR3_AUTO_ENABLES) &&
            !c->dcd && !c->loopback)
                return;

        if (c->rx_count >= SCC_RX_FIFO_SIZE) {
                int newest = c->rx_tail ? (c->rx_tail - 1) : SCC_RX_FIFO_SIZE;
                c->rx_error[newest] |= SCC_RR1_RX_OVERRUN;
                scc_trigger_interrupt(ch, SCC_INT_SPECIAL);
                return;
        }

        c->rx_data[c->rx_tail] = data;
        c->rx_error[c->rx_tail] = status;
        c->rx_tail = (c->rx_tail + 1) % (SCC_RX_FIFO_SIZE + 1);
        c->rx_count++;

        if (c->hunt && c->sdlc)
                c->hunt = 0;

        scc_check_rx_interrupt(ch);
}

static uint8_t scc_data_read(int ch)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t data = 0;

        if (c->rx_count) {
                uint8_t status = c->rx_error[c->rx_head];

                data = c->rx_data[c->rx_head];
                c->first_char = 0;

                /* In the first-character/special-only modes an errored
                 * character locks the FIFO until an Error Reset command.
                 */
                if (scc_special_condition(c, status) &&
                    scc_rx_holds_special(c)) {
                        scc_trigger_interrupt(ch, SCC_INT_SPECIAL);
                        return data;
                }

                c->rx_head = (c->rx_head + 1) % (SCC_RX_FIFO_SIZE + 1);
                c->rx_count--;

                if (!c->rx_count) {
                        scc.int_state[scc_int_index(ch, SCC_INT_RX)] = 0;
                        scc_check_irq();
                } else if (c->rx_int_mode == (SCC_WR1_RX_INT_ALL >> 3)) {
                        scc_check_rx_interrupt(ch);
                }
        } else {
                SDBG("[SCC: data read from empty FIFO (ch %d)]\n", ch);
        }

        return data;
}

static void scc_transmit_byte(int ch)
{
        struct scc_channel *c = &scc.ch[ch];

        while (c->tx_count) {
                uint8_t data = c->tx_data[c->tx_head];

                c->tx_head = (c->tx_head + 1) % SCC_TX_FIFO_SIZE;
                c->tx_count--;

                if (scc.cb.tx)
                        scc.cb.tx(ch, data);
                if (c->loopback)
                        scc_receive_byte(ch, data, 0);
        }

        if (!c->tx_int_disarm && (c->wr[1] & SCC_WR1_TX_IE))
                scc_trigger_interrupt(ch, SCC_INT_TX);
}

static void scc_data_write(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];

        if (!c->tx_enable)
                return;
        if (c->send_break)
                return;

        if (c->tx_count >= SCC_TX_FIFO_SIZE) {
                SDBG("[SCC: TX FIFO full (ch %d)]\n", ch);
                return;
        }

        c->tx_data[c->tx_tail] = data;
        c->tx_tail = (c->tx_tail + 1) % SCC_TX_FIFO_SIZE;
        c->tx_count++;
        c->tx_int_disarm = 0;
        if (c->sdlc)
                c->tx_frame_bytes++;

        scc_transmit_byte(ch);
}

static void scc_ext_changed(int ch, uint8_t changed)
{
        struct scc_channel *c = &scc.ch[ch];

        if (!(c->wr[1] & SCC_WR1_EXT_IE))
                return;
        if (!(changed & (c->wr[15] & 0xfa)))
                return;
        if (c->extint_latch)
                return;

        c->extint_latch = 1;
        c->extint_states = scc_rr0_raw(c);
        scc_trigger_interrupt(ch, SCC_INT_EXT);
}

static void scc_update_extint(int ch)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t current = scc_rr0_raw(c);
        uint8_t changed = (uint8_t)((c->extint_states ^ current) &
                                    (c->wr[15] & 0xfa));

        if (changed) {
                /* Another external condition is still pending. */
                c->extint_states = current;
        } else {
                c->extint_latch = 0;
                c->zero_count = 0;
                scc_clear_interrupt(ch, SCC_INT_EXT);
        }
}

static void scc_wr0(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];
        int command = (data >> 3) & 7;

        c->wr[0] = data;

        /* Register pointer bits are shared by both channels. */
        scc.reg_ptr = data & 7;
        switch (command) {
        case 0:
                break;
        case 1:
                scc.reg_ptr |= 8;
                break;
        case 2:
                scc_update_extint(ch);
                break;
        case 3:
                /* Send Abort (SDLC). */
                c->break_abort = 1;
                c->tx_frame_bytes = 0;
                scc_ext_changed(ch, SCC_RR0_BREAK_ABORT);
                break;
        case 4:
                c->first_char = 1;
                break;
        case 5:
                c->tx_int_disarm = 1;
                scc_clear_interrupt(ch, SCC_INT_TX);
                break;
        case 6:
                if (c->rx_count) {
                        if (scc_special_condition(c, c->rx_error[c->rx_head]) &&
                            scc_rx_holds_special(c)) {
                                c->rx_error[c->rx_head] = 0;
                                c->rx_head = (c->rx_head + 1) %
                                             (SCC_RX_FIFO_SIZE + 1);
                                c->rx_count--;
                        } else {
                                c->rx_error[c->rx_head] = 0;
                        }
                }
                c->break_abort = 0;
                scc_clear_interrupt(ch, SCC_INT_RX);
                scc_check_rx_interrupt(ch);
                break;
        case 7: {
                /* Reset Highest IUS.  The Mac uses autovectoring and
                 * does not set an in-service bit, but clearing the
                 * highest pending source is the useful equivalent here.
                 */
                int ip = scc_highest_pending();
                if (ip >= 0) {
                        scc.int_state[ip] = 0;
                        scc_check_irq();
                }
                break;
        }
        }

        switch (data & 0xc0) {
        case 0x00:
                break;
        case 0x40:
                /* Reset RX CRC. */
                break;
        case 0x80:
                /* Reset TX CRC; a new frame starts. */
                c->tx_frame_bytes = 0;
                break;
        case 0xc0:
                /* Reset TX Underrun/EOM latch. */
                if (c->sdlc && c->tx_frame_bytes) {
                        c->tx_underrun = 1;
                        c->tx_frame_bytes = 0;
                        scc_ext_changed(ch, SCC_RR0_TX_UNDERRUN);
                } else {
                        c->tx_underrun = 0;
                }
                break;
        }
}

static void scc_wr1(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t old_mode = c->rx_int_mode;
        uint8_t new_mode = (data >> 3) & 3;

        c->wr[1] = data;
        c->rx_int_mode = new_mode;

        if (new_mode == (SCC_WR1_RX_INT_FIRST >> 3) &&
            old_mode != new_mode)
                c->first_char = 1;

        if (!(data & SCC_WR1_EXT_IE))
                scc_clear_interrupt(ch, SCC_INT_EXT);
        else if (c->extint_latch)
                scc_trigger_interrupt(ch, SCC_INT_EXT);

        if (!(data & SCC_WR1_TX_IE))
                scc_clear_interrupt(ch, SCC_INT_TX);

        if (!new_mode)
                scc_clear_interrupt(ch, SCC_INT_RX);
        else
                scc_check_rx_interrupt(ch);
}

static void scc_wr3(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t old_hunt = c->hunt;
        uint8_t was_enabled = c->rx_enable;

        c->wr[3] = data;
        c->rx_enable = (data & SCC_WR3_RX_ENABLE) != 0;

        if ((data & SCC_WR3_ENTER_HUNT) || !c->rx_enable) {
                c->hunt = 1;
                if (!old_hunt)
                        scc_ext_changed(ch, SCC_RR0_SYNC_HUNT);
        }

        if (c->rx_enable && !was_enabled)
                scc_check_rx_interrupt(ch);
}

static void scc_wr4(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t sdlc = ((data & 0x3c) == 0x20);

        c->wr[4] = data;
        if (sdlc != c->sdlc) {
                c->sdlc = sdlc;
                if (sdlc) {
                        c->hunt = 1;
                        c->tx_frame_bytes = 0;
                } else {
                        c->hunt = 0;
                }
        }
}

static void scc_wr5(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t old = c->wr[5];

        c->wr[5] = data;
        c->tx_enable = (data & SCC_WR5_TX_ENABLE) != 0;
        c->send_break = (data & SCC_WR5_SEND_BREAK) != 0;

        if (!(old & SCC_WR5_SEND_BREAK) && c->send_break) {
                /* The transmit data output is held low while Send Break is
                 * set.  It does not set the received Break/Abort latch.
                 */
        }

        c->rts = (data & SCC_WR5_RTS) != 0;
        c->dtr = (data & SCC_WR5_DTR) != 0;
        if (scc.cb.rts)
                scc.cb.rts(ch, c->rts);
        if (scc.cb.dtr)
                scc.cb.dtr(ch, c->dtr);

        if (c->tx_enable && c->tx_count)
                scc_transmit_byte(ch);
}

static void scc_wr7(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];

        c->wr[7] = data;
}

static void scc_wr9(uint8_t data)
{
        uint8_t command = (data >> 6) & 3;

        switch (command) {
        case 0:
                break;
        case 1:
                /* Channel B reset; channel A keeps its state. */
                scc_reset_channel(SCC_CHANNEL_B);
                break;
        case 2:
                /* Channel A reset; channel B keeps its state. */
                scc_reset_channel(SCC_CHANNEL_A);
                break;
        case 3:
                /* Hardware reset. */
                scc_reset_channel(SCC_CHANNEL_A);
                scc_reset_channel(SCC_CHANNEL_B);
                scc.reg_ptr = 0;
                break;
        default:
                break;
        }

        /* The MIE/DLC/SHSL bits in the reset command itself are the
         * values that remain programmed after the reset.
         */
        scc.wr9 = data;
        scc_check_irq();
}

static void scc_wr10(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];

        c->wr[10] = data;
        c->loopback = (data & 0x10) != 0;
        c->auto_echo = (data & 0x08) != 0;
}

static void scc_wr11(int ch, uint8_t data)
{
        scc.ch[ch].wr[11] = data;
}

static void scc_wr12(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];

        c->wr[12] = data;
        c->brg_constant = (uint16_t)((c->wr[13] << 8) | c->wr[12]);
}

static void scc_wr13(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];

        c->wr[13] = data;
        c->brg_constant = (uint16_t)((c->wr[13] << 8) | c->wr[12]);
}

static void scc_wr14(int ch, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t was_enabled = (c->wr[14] & SCC_WR14_BRG_ENABLE) != 0;

        c->wr[14] = data;

        if (!was_enabled && (data & SCC_WR14_BRG_ENABLE))
                c->brg_counter = 0;
        else if (was_enabled && !(data & SCC_WR14_BRG_ENABLE))
                c->brg_counter = 0;

        c->loopback = (data & SCC_WR14_LOCAL_LOOPBACK) != 0;
        c->auto_echo = (data & SCC_WR14_AUTO_ECHO) != 0;
        c->dtr = (c->wr[5] & SCC_WR5_DTR) != 0;
        if (scc.cb.dtr)
                scc.cb.dtr(ch, c->dtr);
}

static void scc_wr15(int ch, uint8_t data)
{
        scc.ch[ch].wr[15] = data;
}

static void scc_write_reg(int ch, int reg, uint8_t data)
{
        struct scc_channel *c = &scc.ch[ch];

        switch (reg) {
        case 0:
                scc_wr0(ch, data);
                break;
        case 1:
                scc_wr1(ch, data);
                break;
        case 2:
                scc.wr2 = data;
                break;
        case 3:
                scc_wr3(ch, data);
                break;
        case 4:
                scc_wr4(ch, data);
                break;
        case 5:
                scc_wr5(ch, data);
                break;
        case 6:
                c->wr[6] = data;
                break;
        case 7:
                scc_wr7(ch, data);
                break;
        case 8:
                scc_data_write(ch, data);
                break;
        case 9:
                scc_wr9(data);
                break;
        case 10:
                scc_wr10(ch, data);
                break;
        case 11:
                scc_wr11(ch, data);
                break;
        case 12:
                scc_wr12(ch, data);
                break;
        case 13:
                scc_wr13(ch, data);
                break;
        case 14:
                scc_wr14(ch, data);
                break;
        case 15:
                scc_wr15(ch, data);
                break;
        default:
                SDBG("[SCC: unhandled WR%d%c = %02x]\n", reg,
                     ch ? 'B' : 'A', data);
                break;
        }
}

static uint8_t scc_read_reg(int ch, int reg)
{
        struct scc_channel *c = &scc.ch[ch];

        switch (reg) {
        case 0:
                return scc_rr0(c);
        case 1:
                return scc_rr1(c);
        case 2:
                return scc_rr2(ch);
        case 3:
                return scc_rr3(ch);
        case 4:
                return (c->wr[15] & 0x04) && (c->wr[7] & 0x40) ?
                       c->wr[4] : scc_rr0(c);
        case 5:
                return (c->wr[15] & 0x04) && (c->wr[7] & 0x40) ?
                       c->wr[5] : scc_rr1(c);
        case 6:
                return scc_rr2(ch);
        case 7:
                return scc_rr3(ch);
        case 8:
                return scc_data_read(ch);
        case 9:
                return c->wr[13];
        case 10:
                return c->rr10;
        case 11:
                return c->wr[15] & 0xfa;
        case 12:
                return c->wr[12];
        case 13:
                return c->wr[13];
        case 14:
                return c->rr10;
        case 15:
                return c->wr[15] & 0xfa;
        default:
                SDBG("[SCC: unhandled RR%d%c\n", reg, ch ? 'B' : 'A');
                return 0;
        }
}

static uint8_t scc_control_read(int ch)
{
        int reg = scc.reg_ptr & 0xf;

        scc.reg_ptr = 0;
        return scc_read_reg(ch, reg);
}

static void scc_control_write(int ch, uint8_t data)
{
        int reg = scc.reg_ptr & 0xf;

        scc.reg_ptr = 0;
        scc_write_reg(ch, reg, data);
}

void scc_write(unsigned int address, uint8_t data)
{
        unsigned int r = (address >> 1) & 3;
        int ch = (r & 1) ? SCC_CHANNEL_A : SCC_CHANNEL_B;
        int data_reg = (r & 2) != 0;

        SDBG("[SCC: WR %02x %s %c]\n", data,
             data_reg ? "data" : "ctrl", ch ? 'A' : 'B');

        if (data_reg)
                scc_data_write(ch, data);
        else
                scc_control_write(ch, data);
}

uint8_t scc_read(unsigned int address)
{
        unsigned int r = (address >> 1) & 3;
        int ch = (r & 1) ? SCC_CHANNEL_A : SCC_CHANNEL_B;
        int data_reg = (r & 2) != 0;
        uint8_t data;

        if (data_reg)
                data = scc_data_read(ch);
        else
                data = scc_control_read(ch);

        SDBG("[SCC: RD %02x %s %c]\n", data,
             data_reg ? "data" : "ctrl", ch ? 'A' : 'B');
        return data;
}

static void scc_reset_channel(int ch)
{
        struct scc_channel *c = &scc.ch[ch];
        uint8_t dcd = c->dcd;
        uint8_t cts = c->cts;

        memset(c->wr, 0, sizeof(c->wr));
        c->wr[4] = 0x04;
        c->wr[7] = 0x20;
        c->wr[11] = 0x08;
        c->wr[14] = 0x20;
        c->wr[15] = 0xf8;

        c->rr10 = 0;
        c->rx_head = c->rx_tail = c->rx_count = 0;
        c->tx_head = c->tx_tail = c->tx_count = 0;
        c->rx_int_mode = 0;
        c->first_char = 0;
        c->tx_int_disarm = 0;
        c->dcd = dcd;
        c->cts = cts;
        c->hunt = 0;
        c->sdlc = 0;
        c->loopback = 0;
        c->auto_echo = 0;
        c->tx_enable = 0;
        c->rx_enable = 0;
        c->send_break = 0;
        c->tx_underrun = 1;
        c->break_abort = 0;
        c->zero_count = 0;
        c->extint_latch = 0;
        c->dtr = 0;
        c->rts = 0;
        c->brg_constant = 0;
        c->brg_counter = 0;
        c->tx_frame_bytes = 0;
        c->extint_states = scc_rr0_raw(c);

        for (int i = 0; i < 3; i++)
                scc.int_state[SCC_INT_A_EXT + i + (ch ? 3 : 0)] = 0;
}

void scc_reset(void)
{
        for (int ch = 0; ch < 2; ch++)
                scc_reset_channel(ch);

        scc.reg_ptr = 0;
        scc.wr9 = 0;
        scc.wr2 = 0;
        memset(scc.int_state, 0, sizeof(scc.int_state));
        memset(scc.int_source, 0, sizeof(scc.int_source));
        scc.irq = 0;
        scc.clock_accum = 0;

        if (scc.cb.irq_set)
                scc.cb.irq_set(0);
}

void scc_init(struct scc_cb *cb)
{
        memset(&scc, 0, sizeof(scc));
        if (cb)
                scc.cb = *cb;
        scc_reset();
}

void scc_set_tx_callback(void (*tx)(int channel, uint8_t data))
{
        scc.cb.tx = tx;
}

int scc_rx_free(int channel)
{
        int ch = channel ? SCC_CHANNEL_B : SCC_CHANNEL_A;
        struct scc_channel *c = &scc.ch[ch];

        if (!c->rx_enable)
                return 0;
        if ((c->wr[3] & SCC_WR3_AUTO_ENABLES) &&
            !c->dcd && !c->loopback)
                return 0;
        return SCC_RX_FIFO_SIZE - c->rx_count;
}

void scc_set_dcd(int a, int b)
{
        int vals[2] = { a != 0, b != 0 };

        for (int ch = 0; ch < 2; ch++) {
                struct scc_channel *c = &scc.ch[ch];
                if (!!c->dcd == vals[ch])
                        continue;
                c->dcd = (uint8_t)vals[ch];
                scc_ext_changed(ch, SCC_RR0_DCD);
        }
}

void scc_set_cts_line(int channel, int state)
{
        int ch = channel ? SCC_CHANNEL_B : SCC_CHANNEL_A;
        struct scc_channel *c = &scc.ch[ch];

        state = !!state;
        if (!!c->cts == state)
                return;
        c->cts = (uint8_t)state;
        scc_ext_changed(ch, SCC_RR0_CTS);
}

void scc_set_cts(int a, int b)
{
        scc_set_cts_line(SCC_CHANNEL_A, a);
        scc_set_cts_line(SCC_CHANNEL_B, b);
}

void scc_rx_status(int channel, uint8_t data, uint8_t status)
{
        int ch = channel ? SCC_CHANNEL_B : SCC_CHANNEL_A;

        scc_receive_byte(ch, data, status);
}

void scc_rx(int channel, uint8_t data)
{
        scc_rx_status(channel, data, 0);
}

int scc_get_mie(void)
{
        return (scc.wr9 & SCC_WR9_MIE) != 0;
}

int scc_irq_ack(void)
{
        int ip = scc_highest_pending();

        if (ip < 0 || !(scc.wr9 & SCC_WR9_MIE))
                return -1;
        return scc_rr2(SCC_CHANNEL_B);
}

void scc_tick(int cpu_cycles)
{
        uint32_t clocks;

        if (cpu_cycles <= 0)
                return;

        scc.clock_accum += (uint64_t)(uint32_t)cpu_cycles * SCC_CLOCK_HZ;
        clocks = (uint32_t)(scc.clock_accum / SCC_CPU_CLOCK_HZ);
        scc.clock_accum %= SCC_CPU_CLOCK_HZ;

        for (int ch = 0; ch < 2; ch++) {
                struct scc_channel *c = &scc.ch[ch];
                uint32_t period;
                uint32_t periods;

                if (!(c->wr[14] & SCC_WR14_BRG_ENABLE))
                        continue;

                period = (uint32_t)c->brg_constant + 2;
                c->brg_counter += clocks;
                periods = c->brg_counter / period;
                c->brg_counter %= period;

                if (periods) {
                        c->zero_count = 1;
                        if (c->wr[15] & SCC_WR15_ZERO_COUNT)
                                scc_ext_changed(ch, SCC_RR0_ZERO_COUNT);
                }
        }
}
