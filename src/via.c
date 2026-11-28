/* umac VIA emulation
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

#include "via.h"
#include "m68k.h"

#ifdef DEBUG
#define VDBG(...)       printf(__VA_ARGS__)
#else
#define VDBG(...)       do {} while(0)
#endif

#define VIA_RB          0
#define VIA_RA          1
#define VIA_DDRB        2
#define VIA_DDRA        3
#define VIA_T1CL        4
#define VIA_T1CH        5
#define VIA_T1LL        6
#define VIA_T1LH        7
#define VIA_T2CL        8
#define VIA_T2CH        9
#define VIA_SR          10
#define VIA_ACR         11
#define VIA_PCR         12
#define VIA_IFR         13
#define VIA_IER         14
#define VIA_RA_ALT      15

/* Interrupt flag bits */
#define VIA_IRQ_CA2     0x01
#define VIA_IRQ_CA1     0x02
#define VIA_IRQ_SR      0x04
#define VIA_IRQ_CB2     0x08
#define VIA_IRQ_CB1     0x10
#define VIA_IRQ_T2      0x20
#define VIA_IRQ_T1      0x40

#define VIA_CPU_CLOCK_DIV       10

/* PCR helpers */
#define CA1_POSITIVE(c)         ((c) & 0x01)
#define CB1_POSITIVE(c)         ((c) & 0x10)
#define CA2_INPUT(c)            (!((c) & 0x08))
#define CA2_AUTO_HS(c)          (((c) & 0x0c) == 0x08)
#define CA2_PULSE_OUTPUT(c)     (((c) & 0x0e) == 0x0a)
#define CA2_FIX_OUTPUT(c)       (((c) & 0x0c) == 0x0c)
#define CA2_OUTPUT_LEVEL(c)     (((c) & 0x02) >> 1)
#define CA2_LOW_TO_HIGH(c)      (((c) & 0x0c) == 0x04)
#define CA2_HIGH_TO_LOW(c)      (((c) & 0x0c) == 0x00)
#define CB2_INPUT(c)            (!((c) & 0x80))
#define CB2_AUTO_HS(c)          (((c) & 0xc0) == 0x80)
#define CB2_PULSE_OUTPUT(c)     (((c) & 0xe0) == 0xa0)
#define CB2_FIX_OUTPUT(c)       (((c) & 0xc0) == 0xc0)
#define CB2_OUTPUT_LEVEL(c)     (((c) & 0x20) >> 5)
#define CB2_LOW_TO_HIGH(c)      (((c) & 0xc0) == 0x40)
#define CB2_HIGH_TO_LOW(c)      (((c) & 0xc0) == 0x00)

/* ACR shift register modes */
#define SR_MODE()               ((acr >> 2) & 7)
#define SR_DISABLED()           (SR_MODE() == 0)
#define SR_SHIFT_IN()           (!(acr & 0x10))
#define SR_EXT_CLOCK()          ((SR_MODE() == 3) || (SR_MODE() == 7))
#define SR_T2_CLOCK()           ((SR_MODE() == 1) || (SR_MODE() == 4) || (SR_MODE() == 5))
#define SR_O2_CLOCK()           ((SR_MODE() == 2) || (SR_MODE() == 6))

static struct via_cb via_callbacks;

static uint8_t  ora, orb;
static uint8_t  ddra, ddrb;
static uint8_t  t1ll, t1lh;
static uint8_t  t2ll;
static uint8_t  sr;
static uint8_t  acr, pcr;
static uint8_t  ifr, ier;

static uint16_t t1_latch, t1_counter;
static uint16_t t2_latch, t2_counter;
static uint32_t t1_remaining, t2_remaining;
static uint8_t  t1_active, t1_reload;
static uint8_t  t2_active;
static uint8_t  t1_pb7;

static uint8_t  latch_a, latch_b;
static uint8_t  last_pa, last_pb;
static int      irq_status;

static uint8_t  ca1_line, ca2_line, cb1_line, cb2_line;
static uint8_t  pb6_line;
static uint8_t  out_ca2, out_cb1, out_cb2;
static uint32_t ca2_pulse_remaining, cb2_pulse_remaining;

/* Shift register state. */
static uint8_t  sr_counter;
static uint8_t  sr_done;
static uint32_t sr_remaining;

/* The Mac keyboard has no real CB1 clock, so a shift-out command is
 * acknowledged directly.  sr_tx_pending is released when software
 * acknowledges the SR interrupt.
 */
static int      sr_tx_pending = -1;
static uint8_t  sr_tx_ack_pending;

/* CPU-to-VIA clock accumulator. */
static uint32_t via_clock_accum;
static int      via_last_run;

static void     via_assess_irq(void);
static void     via_emit_pa(void);
static void     via_emit_pb(void);
static uint8_t  via_input_pa(void);
static uint8_t  via_input_pb(void);
static void     via_handshake_a(void);
static void     via_handshake_b(void);
static void     via_tick_clocks(uint32_t clocks);
static void     via_sync(void);

////////////////////////////////////////////////////////////////////////////////

static uint8_t via_read_rega(int handshake)
{
        uint8_t data;

        if (acr & 0x01)
                data = latch_a;
        else
                data = via_input_pa();

        if (handshake) {
                ifr &= ~VIA_IRQ_CA1;
                /* The CA2 flag is only cleared by a port A access when CA2
                 * is not in independent-interrupt mode.
                 */
                if (!((pcr & 0x0a) == 0x02))
                        ifr &= ~VIA_IRQ_CA2;
                via_handshake_a();
        }
        return data;
}

static uint8_t via_read_regb(void)
{
        uint8_t data;

        if (acr & 0x02)
                data = latch_b;
        else
                data = via_input_pb();

        ifr &= ~VIA_IRQ_CB1;
        if (!((pcr & 0xa0) == 0x20))
                ifr &= ~VIA_IRQ_CB2;

        if (out_cb2 && (CB2_PULSE_OUTPUT(pcr) || CB2_AUTO_HS(pcr))) {
                out_cb2 = 0;
                if (via_callbacks.cb2_out)
                        via_callbacks.cb2_out(out_cb2);
                if (CB2_PULSE_OUTPUT(pcr))
                        cb2_pulse_remaining = 1;
        }
        return data;
}

uint8_t via_read(unsigned int address)
{
        unsigned int r;

        via_sync();
        r = (address >> 9) & 0xf;
        uint8_t data = 0;

        switch (r) {
        case VIA_RA:
                data = via_read_rega(1);
                break;
        case VIA_RA_ALT:
                data = via_read_rega(0);
                break;
        case VIA_RB:
                data = via_read_regb();
                break;
        case VIA_DDRA:
                data = ddra;
                break;
        case VIA_DDRB:
                data = ddrb;
                break;
        case VIA_T1CL:
                ifr &= ~VIA_IRQ_T1;
                data = t1_counter & 0xff;
                break;
        case VIA_T1CH:
                data = t1_counter >> 8;
                break;
        case VIA_T1LL:
                data = t1ll;
                break;
        case VIA_T1LH:
                data = t1lh;
                break;
        case VIA_T2CL:
                ifr &= ~VIA_IRQ_T2;
                data = t2_counter & 0xff;
                break;
        case VIA_T2CH:
                data = t2_counter >> 8;
                break;
        case VIA_SR:
                ifr &= ~VIA_IRQ_SR;
                /* Reading SR restarts the shift counter. */
                sr_counter = 8;
                sr_done = 0;
                data = sr;
                if (SR_O2_CLOCK() || SR_T2_CLOCK())
                        sr_remaining = SR_O2_CLOCK() ? 2 : (t2ll + 2);
                break;
        case VIA_ACR:
                data = acr;
                break;
        case VIA_PCR:
                data = pcr;
                break;
        case VIA_IFR:
                data = ifr & 0x7f;
                if (ifr & ier & 0x7f)
                        data |= 0x80;
                break;
        case VIA_IER:
                data = ier | 0x80;
                break;
        default:
                VDBG("[VIA: unhandled RD reg %u]\n", r);
                break;
        }

        via_assess_irq();
        return data;
}

static void via_shift_out_bit(void)
{
        uint8_t old_sr = sr;

        /* Data is shifted out on the falling edge of CB1. */
        if (cb1_line)
                return;

        if (via_callbacks.cb2_out)
                via_callbacks.cb2_out((sr >> 7) & 1);
        sr = (uint8_t)((sr << 1) | ((old_sr >> 7) & 1));
        sr_counter = (uint8_t)((sr_counter - 1) & 7);
        VDBG("[VIA: shift out %02x -> %02x, %u left]\n", old_sr, sr,
             sr_counter);

        if (sr_counter == 0 &&
            (SR_MODE() == 5 || SR_MODE() == 6 || SR_MODE() == 7)) {
                sr_done = 1;
                ifr |= VIA_IRQ_SR;
                sr_remaining = 0;
        }
}

static void via_shift_in_bit(void)
{
        /* Data is sampled on the rising edge of CB1. */
        if (!cb1_line)
                return;

        sr = (uint8_t)((sr << 1) | (cb2_line & 1));
        sr_counter = (uint8_t)((sr_counter - 1) & 7);
        if (sr_counter == 0 && !SR_DISABLED()) {
                sr_done = 1;
                ifr |= VIA_IRQ_SR;
                sr_remaining = 0;
        }
}

static void via_shift_write(uint8_t data)
{
        ifr &= ~VIA_IRQ_SR;
        sr = data;
        sr_counter = 8;
        sr_done = SR_DISABLED();
        sr_remaining = 0;
        sr_tx_ack_pending = 0;
        sr_tx_pending = -1;

        switch (SR_MODE()) {
        case 0:
                break;
        case 6:
                /* The Mac uses phi2 shift-out of zeroes to pull KbdData low.
                 * It does not want the completion interrupt in this mode.
                 */
                if (via_callbacks.sr_tx) {
                        sr = 0;
                        break;
                }
                sr_remaining = 2;
                break;
        case 7:
                /* With a Mac keyboard attached there is no external CB1
                 * clock.  Acknowledge the byte immediately and let the
                 * keyboard model supply the response after software has
                 * acknowledged the interrupt.
                 */
                if (via_callbacks.sr_tx) {
                        sr_tx_pending = data;
                        sr_tx_ack_pending = 1;
                        ifr |= VIA_IRQ_SR;
                }
                break;
        case 1:
        case 2:
        case 4:
        case 5:
                sr_remaining = SR_T2_CLOCK() ? (t2ll + 2) : 2;
                break;
        default:
                break;
        }
}

static void via_sr_done(void)
{
        if (sr_tx_ack_pending) {
                uint8_t data = (uint8_t)sr_tx_pending;
                sr_tx_ack_pending = 0;
                sr_tx_pending = -1;
                if (via_callbacks.sr_tx)
                        via_callbacks.sr_tx(data);
        }
}

void via_sr_rx(uint8_t val)
{
        /* External shift-in clock mode, as used by the Mac keyboard. */
        if ((acr & 0x1c) == 0x0c) {
                sr = val;
                ifr |= VIA_IRQ_SR;
                sr_counter = 0;
                sr_done = 1;
                VDBG("[VIA: sr_rx %02x]\n", val);
                via_assess_irq();
        } else {
                VDBG("[VIA: sr_rx %02x ignored (ACR %02x)]\n", val, acr);
        }
}

static void via_t1_timeout(void)
{
        if (acr & 0x80) {
                t1_pb7 ^= 1;
                via_emit_pb();
        }

        ifr |= VIA_IRQ_T1;

        if (acr & 0x40) {
                /* Free-running: hold at $ffff for one cycle, then reload. */
                t1_counter = 0xffff;
                t1_reload = 1;
                t1_remaining = 1;
        } else {
                t1_counter = 0xffff;
                t1_active = 0;
                t1_remaining = 0;
        }
}

static void via_t2_timeout(void)
{
        t2_counter = 0xffff;
        t2_active = 0;
        t2_remaining = 0;
        ifr |= VIA_IRQ_T2;
}

static void via_t1_advance(uint32_t cycles)
{
        if (t1_reload && cycles) {
                t1_reload = 0;
                t1_counter = t1_latch;
                t1_remaining = (uint32_t)t1_latch + 2;
                cycles--;
        }

        while (cycles) {
                if (!t1_active) {
                        t1_counter = (uint16_t)(t1_counter - cycles);
                        break;
                }

                if (cycles < t1_remaining) {
                        t1_counter = (uint16_t)(t1_counter - cycles);
                        t1_remaining -= cycles;
                        break;
                }

                cycles -= t1_remaining;
                via_t1_timeout();

                if (t1_reload) {
                        /* Consume the reload cycle if it is included. */
                        if (cycles) {
                                t1_reload = 0;
                                t1_counter = t1_latch;
                                t1_remaining = (uint32_t)t1_latch + 2;
                                cycles--;
                        } else {
                                break;
                        }
                } else {
                        break;
                }
        }
}

static void via_t2_advance(uint32_t cycles)
{
        if (acr & 0x20)
                return;

        while (cycles) {
                if (!t2_active) {
                        t2_counter = (uint16_t)(t2_counter - cycles);
                        break;
                }

                if (cycles < t2_remaining) {
                        t2_counter = (uint16_t)(t2_counter - cycles);
                        t2_remaining -= cycles;
                        break;
                }

                cycles -= t2_remaining;
                via_t2_timeout();
                break;
        }
}

static void via_shift_advance(uint32_t cycles)
{
        if (!sr_remaining || sr_done)
                return;

        if (cycles < sr_remaining) {
                sr_remaining -= cycles;
                return;
        }

        cycles -= sr_remaining;

        if (SR_SHIFT_IN()) {
                via_shift_in_bit();
        } else {
                /* The internal clock toggles CB1.  The shift occurs on the
                 * active edge; model one complete bit per period.
                 */
                cb1_line ^= 1;
                if (via_callbacks.cb1_out)
                        via_callbacks.cb1_out(cb1_line);
                via_shift_out_bit();
        }

        if (!sr_done) {
                sr_remaining = SR_T2_CLOCK() ? (t2ll + 2) : 2;
        } else if (sr_remaining) {
                /* Mode 4 keeps shifting but never interrupts. */
                sr_remaining = SR_T2_CLOCK() ? (t2ll + 2) : 2;
        }
        (void)cycles;
}

static void via_emit_pa(void)
{
        uint8_t pins = (uint8_t)((ora & ddra) | ~ddra);

        if (pins != last_pa || via_callbacks.ra_change == NULL) {
                last_pa = pins;
                if (via_callbacks.ra_change)
                        via_callbacks.ra_change(pins);
        }
}

static void via_emit_pb(void)
{
        uint8_t pins = (uint8_t)((orb & ddrb) | ~ddrb);

        if (acr & 0x80)
                pins = (uint8_t)((pins & 0x7f) | (t1_pb7 << 7));

        if (pins != last_pb || via_callbacks.rb_change == NULL) {
                last_pb = pins;
                if (via_callbacks.rb_change)
                        via_callbacks.rb_change(pins);
        }
}

static uint8_t via_input_pa(void)
{
        uint8_t in = via_callbacks.ra_in ? via_callbacks.ra_in() : 0xff;
        return (uint8_t)((in & ~ddra) | (ora & ddra));
}

static uint8_t via_input_pb(void)
{
        uint8_t in = via_callbacks.rb_in ? via_callbacks.rb_in() : 0xff;
        uint8_t v = (uint8_t)((in & ~ddrb) | (orb & ddrb));

        if (acr & 0x80)
                v = (uint8_t)((v & 0x7f) | (t1_pb7 << 7));
        return v;
}

static void via_assess_irq(void)
{
        int irq = (ifr & ier & 0x7f) != 0;

        if (irq != irq_status) {
                irq_status = irq;
                if (via_callbacks.irq_set)
                        via_callbacks.irq_set(irq);
        }
}

static void via_handshake_a(void)
{
        if (out_ca2 && (CA2_PULSE_OUTPUT(pcr) || CA2_AUTO_HS(pcr))) {
                out_ca2 = 0;
                if (via_callbacks.ca2_out)
                        via_callbacks.ca2_out(out_ca2);
                if (CA2_PULSE_OUTPUT(pcr))
                        ca2_pulse_remaining = 1;
        }
}

static void via_handshake_b(void)
{
        if (out_cb2 && (CB2_PULSE_OUTPUT(pcr) || CB2_AUTO_HS(pcr))) {
                out_cb2 = 0;
                if (via_callbacks.cb2_out)
                        via_callbacks.cb2_out(out_cb2);
                if (CB2_PULSE_OUTPUT(pcr))
                        cb2_pulse_remaining = 1;
        }
}

void via_set_ca1(int state)
{
        state = !!state;
        if (state == ca1_line)
                return;
        ca1_line = state;

        if ((state && CA1_POSITIVE(pcr)) || (!state && !CA1_POSITIVE(pcr))) {
                if (acr & 0x01)
                        latch_a = via_input_pa();
                ifr |= VIA_IRQ_CA1;

                if (!out_ca2 && CA2_AUTO_HS(pcr)) {
                        out_ca2 = 1;
                        if (via_callbacks.ca2_out)
                                via_callbacks.ca2_out(out_ca2);
                }
                via_assess_irq();
        }
}

void via_set_ca2(int state)
{
        state = !!state;
        if (state == ca2_line)
                return;
        ca2_line = state;

        if (CA2_INPUT(pcr)) {
                if ((state && CA2_LOW_TO_HIGH(pcr)) ||
                    (!state && CA2_HIGH_TO_LOW(pcr))) {
                        ifr |= VIA_IRQ_CA2;
                        via_assess_irq();
                }
        }
}

void via_set_cb1(int state)
{
        state = !!state;
        if (state == cb1_line)
                return;
        cb1_line = state;

        /* Shift register external clocking is independent of PCR. */
        if (SR_MODE() == 7) {
                via_shift_out_bit();
        } else if (SR_MODE() == 3) {
                via_shift_in_bit();
        }

        if ((state && CB1_POSITIVE(pcr)) || (!state && !CB1_POSITIVE(pcr))) {
                if (acr & 0x02)
                        latch_b = via_input_pb();
                ifr |= VIA_IRQ_CB1;

                if (!out_cb2 && CB2_AUTO_HS(pcr)) {
                        out_cb2 = 1;
                        if (via_callbacks.cb2_out)
                                via_callbacks.cb2_out(out_cb2);
                }
        }
        via_assess_irq();
}

void via_set_cb2(int state)
{
        state = !!state;
        if (state == cb2_line)
                return;
        cb2_line = state;

        if (CB2_INPUT(pcr)) {
                if ((state && CB2_LOW_TO_HIGH(pcr)) ||
                    (!state && CB2_HIGH_TO_LOW(pcr))) {
                        ifr |= VIA_IRQ_CB2;
                        via_assess_irq();
                }
        }
}

void via_set_pb6(int state)
{
        state = !!state;
        if (state == pb6_line)
                return;
        pb6_line = state;

        /* Timer 2 counts high-to-low transitions on PB6. */
        if (!state && (acr & 0x20) && t2_active) {
                if (t2_counter == 0) {
                        t2_counter = 0xffff;
                        t2_active = 0;
                        ifr |= VIA_IRQ_T2;
                } else {
                        t2_counter--;
                }
                via_assess_irq();
        }
}

static void via_update_port_a(uint8_t data, int handshake)
{
        ora = data;
        via_emit_pa();
        if (handshake) {
                ifr &= ~VIA_IRQ_CA1;
                if (!((pcr & 0x0a) == 0x02))
                        ifr &= ~VIA_IRQ_CA2;
                via_handshake_a();
        }
}

static void via_update_port_b(uint8_t data)
{
        orb = data;
        via_emit_pb();
        ifr &= ~VIA_IRQ_CB1;
        if (!((pcr & 0xa0) == 0x20))
                ifr &= ~VIA_IRQ_CB2;
        via_handshake_b();
}

void via_write(unsigned int address, uint8_t data)
{
        unsigned int r;

        via_sync();
        r = (address >> 9) & 0xf;

        switch (r) {
        case VIA_RA:
                via_update_port_a(data, 1);
                break;
        case VIA_RA_ALT:
                via_update_port_a(data, 0);
                break;
        case VIA_RB:
                via_update_port_b(data);
                break;
        case VIA_DDRA:
                ddra = data;
                via_emit_pa();
                break;
        case VIA_DDRB:
                ddrb = data;
                via_emit_pb();
                break;
        case VIA_T1CL:
        case VIA_T1LL:
                t1ll = data;
                break;
        case VIA_T1CH:
                t1lh = data;
                t1_latch = (uint16_t)((t1lh << 8) | t1ll);
                t1_counter = t1_latch;
                t1_active = 1;
                t1_reload = 0;
                t1_remaining = (uint32_t)t1_latch + 2;
                t1_pb7 = (acr & 0x80) ? 0 : 1;
                ifr &= ~VIA_IRQ_T1;
                via_emit_pb();
                break;
        case VIA_T1LH:
                t1lh = data;
                ifr &= ~VIA_IRQ_T1;
                break;
        case VIA_T2CL:
                t2ll = data;
                break;
        case VIA_T2CH:
                t2_latch = (uint16_t)((data << 8) | t2ll);
                t2_counter = t2_latch;
                t2_active = 1;
                t2_remaining = (acr & 0x20) ? 0 : ((uint32_t)t2_latch + 2);
                ifr &= ~VIA_IRQ_T2;
                break;
        case VIA_SR:
                via_shift_write(data);
                break;
        case VIA_ACR: {
                uint8_t old_acr = acr;

                if (!(old_acr & 0x01) && (data & 0x01))
                        latch_a = via_input_pa();
                if (!(old_acr & 0x02) && (data & 0x02))
                        latch_b = via_input_pb();

                acr = data;
                if (((old_acr >> 2) & 7) != SR_MODE()) {
                        sr_counter = 8;
                        sr_done = SR_DISABLED();
                        sr_remaining = 0;
                        sr_tx_ack_pending = 0;
                        sr_tx_pending = -1;
                }
                via_emit_pb();
        } break;
        case VIA_PCR:
                pcr = data;
                if (CA2_FIX_OUTPUT(pcr)) {
                        out_ca2 = CA2_OUTPUT_LEVEL(pcr);
                        if (via_callbacks.ca2_out)
                                via_callbacks.ca2_out(out_ca2);
                }
                if (CB2_FIX_OUTPUT(pcr)) {
                        out_cb2 = CB2_OUTPUT_LEVEL(pcr);
                        if (via_callbacks.cb2_out)
                                via_callbacks.cb2_out(out_cb2);
                }
                break;
        case VIA_IFR: {
                uint8_t acked = ifr & data;

                ifr &= ~(data & 0x7f);
                if (acked & VIA_IRQ_SR)
                        via_sr_done();
        } break;
        case VIA_IER:
                if (data & 0x80)
                        ier |= data & 0x7f;
                else
                        ier &= ~(data & 0x7f);
                break;
        default:
                VDBG("[VIA: unhandled WR %02x reg %u]\n", data, r);
                break;
        }

        via_assess_irq();
}

static void via_tick_clocks(uint32_t clocks)
{
        via_t1_advance(clocks);
        via_t2_advance(clocks);
        via_shift_advance(clocks);

        if (ca2_pulse_remaining) {
                if (ca2_pulse_remaining <= clocks) {
                        ca2_pulse_remaining = 0;
                        out_ca2 = 1;
                        if (via_callbacks.ca2_out)
                                via_callbacks.ca2_out(out_ca2);
                } else {
                        ca2_pulse_remaining -= clocks;
                }
        }
        if (cb2_pulse_remaining) {
                if (cb2_pulse_remaining <= clocks) {
                        cb2_pulse_remaining = 0;
                        out_cb2 = 1;
                        if (via_callbacks.cb2_out)
                                via_callbacks.cb2_out(out_cb2);
                } else {
                        cb2_pulse_remaining -= clocks;
                }
        }

        via_assess_irq();
}

static void via_advance_cpu_cycles(uint32_t cpu_cycles)
{
        uint32_t total;

        if (!cpu_cycles)
                return;

        total = via_clock_accum + cpu_cycles;
        via_clock_accum = total % VIA_CPU_CLOCK_DIV;
        via_tick_clocks(total / VIA_CPU_CLOCK_DIV);
}

/* Advance the VIA to the current point within the current CPU timeslice,
 * so software polling a timer sees it count down without returning to
 * the main loop. */
static void via_sync(void)
{
        int run = m68k_cycles_run();

        if (run > via_last_run) {
                via_advance_cpu_cycles((uint32_t)(run - via_last_run));
                via_last_run = run;
        }
}

void via_tick(int cpu_cycles)
{
        int run = m68k_cycles_run();

        (void)cpu_cycles;
        if (run > via_last_run)
                via_advance_cpu_cycles((uint32_t)(run - via_last_run));
        via_last_run = 0;
}

int via_limit_cycles(int cpu_cycles)
{
        uint64_t limit = (cpu_cycles > 0) ? (uint64_t)cpu_cycles : 0;
        uint64_t remaining;

        if (t1_active || t1_reload) {
                remaining = (uint64_t)t1_remaining * VIA_CPU_CLOCK_DIV;
                if (remaining <= via_clock_accum)
                        return 1;
                remaining -= via_clock_accum;
                if (remaining < limit)
                        limit = remaining;
        }
        if (t2_active && t2_remaining && !(acr & 0x20)) {
                remaining = (uint64_t)t2_remaining * VIA_CPU_CLOCK_DIV;
                if (remaining <= via_clock_accum)
                        return 1;
                remaining -= via_clock_accum;
                if (remaining < limit)
                        limit = remaining;
        }
        if (sr_remaining) {
                remaining = (uint64_t)sr_remaining * VIA_CPU_CLOCK_DIV;
                if (remaining <= via_clock_accum)
                        return 1;
                remaining -= via_clock_accum;
                if (remaining < limit)
                        limit = remaining;
        }
        if (ca2_pulse_remaining) {
                remaining = (uint64_t)ca2_pulse_remaining * VIA_CPU_CLOCK_DIV;
                if (remaining <= via_clock_accum)
                        return 1;
                remaining -= via_clock_accum;
                if (remaining < limit)
                        limit = remaining;
        }
        if (cb2_pulse_remaining) {
                remaining = (uint64_t)cb2_pulse_remaining * VIA_CPU_CLOCK_DIV;
                if (remaining <= via_clock_accum)
                        return 1;
                remaining -= via_clock_accum;
                if (remaining < limit)
                        limit = remaining;
        }

        if (!limit)
                limit = 1;
        return (int)limit;
}

void via_caX_event(int ca)
{
        if (ca == 1)
                via_pulse_ca2();
        else if (ca == 2)
                via_pulse_ca1();
}

void via_pulse_ca1(void)
{
        int old = ca1_line;
        via_set_ca1(!old);
        via_set_ca1(old);
}

void via_pulse_ca2(void)
{
        int old = ca2_line;
        via_set_ca2(!old);
        via_set_ca2(old);
}

void via_pulse_cb1(void)
{
        int old = cb1_line;
        via_set_cb1(!old);
        via_set_cb1(old);
}

void via_pulse_cb2(void)
{
        int old = cb2_line;
        via_set_cb2(!old);
        via_set_cb2(old);
}

void via_reset(void)
{
        ora = orb = 0;
        ddra = ddrb = 0;
        t1ll = t1lh = 0;
        t2ll = 0;
        sr = 0;
        acr = pcr = 0;
        ifr = ier = 0;

        t1_latch = t1_counter = 0;
        t2_latch = t2_counter = 0;
        t1_remaining = t2_remaining = 0;
        t1_active = t1_reload = t2_active = 0;
        t1_pb7 = 1;

        latch_a = latch_b = 0;
        last_pa = last_pb = 0xff;

        ca1_line = ca2_line = cb1_line = cb2_line = 1;
        pb6_line = 1;
        out_ca2 = out_cb1 = out_cb2 = 1;
        ca2_pulse_remaining = cb2_pulse_remaining = 0;

        sr_counter = 8;
        sr_done = 1;
        sr_remaining = 0;
        sr_tx_pending = -1;
        sr_tx_ack_pending = 0;

        via_clock_accum = 0;
        via_last_run = m68k_cycles_run();
        irq_status = 0;

        via_emit_pa();
        via_emit_pb();
}

void via_init(struct via_cb *cb)
{
        if (cb)
                via_callbacks = *cb;
        else {
                struct via_cb empty = {0};
                via_callbacks = empty;
        }
        via_reset();
}

int via_get_irq(void)
{
        return irq_status;
}
