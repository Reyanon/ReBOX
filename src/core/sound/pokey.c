/*  Atari C012294 POKEY, ported to C from MAME src/devices/sound/pokey.cpp (BSD-3-Clause,
    copyright-holders: Brad Oliver, Eric Smith, Juergen Buchmueller).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "pokey.h"
#include "../rbx.h"

#include <stddef.h>
#include <string.h>

#define POKEY_DEFAULT_GAIN (32767 / 11 / 4)

#define CHAN1 0
#define CHAN2 1
#define CHAN3 2
#define CHAN4 3

// AUDCx
#define NOTPOLY5    0x80
#define POLY4       0x40
#define PURE        0x20
#define VOLUME_ONLY 0x10
#define VOLUME_MASK 0x0f

// AUDCTL
#define POLY9       0x80
#define CH1_HICLK   0x40
#define CH3_HICLK   0x20
#define CH12_JOINED 0x10
#define CH34_JOINED 0x08
#define CH1_FILTER  0x04
#define CH2_FILTER  0x02
#define CLK_15KHZ   0x01

// IRQEN / IRQST
#define IRQ_BREAK   0x80
#define IRQ_KEYBD   0x40
#define IRQ_SERIN   0x20
#define IRQ_SEROR   0x10
#define IRQ_SEROC   0x08
#define IRQ_TIMR4   0x04
#define IRQ_TIMR2   0x02
#define IRQ_TIMR1   0x01

// SKSTAT
#define SK_FRAME    0x80
#define SK_KBERR    0x40
#define SK_OVERRUN  0x20
#define SK_SERIN    0x10
#define SK_SHIFT    0x08
#define SK_KEYBD    0x04
#define SK_BUSY     0x02

// SKCTL
#define SK_BREAK    0x80
#define SK_OCLK     0x60
#define SK_ICLK     0x30
#define SK_ASYNC    0x10
#define SK_TWOTONE  0x08
#define SK_PADDLE   0x04
#define SK_RESET    0x03
#define SK_KEYSCAN  0x02
#define SK_DEBOUNCE 0x01

#define DIV_64  28
#define DIV_15  114

#define CLK_1   0
#define CLK_28  1
#define CLK_114 2

// registers
enum { AUDF1_C, AUDC1_C, AUDF2_C, AUDC2_C, AUDF3_C, AUDC3_C, AUDF4_C, AUDC4_C,
       AUDCTL_C, STIMER_C, SKREST_C, POTGO_C, SEROUT_C = 0x0d, IRQEN_C, SKCTL_C };
enum { POT0_C, POT7_C = 7, ALLPOT_C, KBCODE_C, RANDOM_C, SERIN_C = 0x0d, IRQST_C, SKSTAT_C };

#define P17_LEN 0x1ffff
#define NEVER   0xffffffffu

static const uint8_t s_intmask[4] = { IRQ_TIMR1, IRQ_TIMR2, 0, IRQ_TIMR4 };

// ---- the polynomial tables (shared, built once; the same contents every time) ----
static uint8_t s_poly4[0x0f];
static uint8_t s_poly5[0x1f];
static uint16_t s_poly9[0x1ff];
// The 17-bit polynomial as one bit stream: B[i] = bit 7 of MAME's m_poly17[i]. The register is a shift
// register (bits 16..8 and 6..0 shift right, bit 7 takes the feedback), so with the period 0x1ffff:
// bit 0 of m_poly17[i] = B[i - 7] and (m_poly17[i] >> 8) & 0xff = B[i - 16 .. i - 9] (bit 0 first).
static uint8_t s_p17bits[(P17_LEN + 7) / 8];
static int s_built;

static void poly_init_4_5(uint8_t *poly, int size)
{
	const uint32_t mask = (1u << size) - 1;
	uint32_t lfsr = 0;
	const int xorbit = size - 1;
	for (uint32_t i = 0; i < mask; i++) {
		lfsr = (lfsr << 1) | (~((lfsr >> 2) ^ (lfsr >> xorbit)) & 1);
		poly[i] = (uint8_t)(lfsr & mask);
	}
}

static void build_tables(void)
{
	if (s_built)
		return;
	poly_init_4_5(s_poly4, 4);
	poly_init_4_5(s_poly5, 5);
	uint32_t lfsr = 0x1ff;
	for (uint32_t i = 0; i < 0x1ff; i++) {
		const uint32_t in = (lfsr & 1) ^ ((lfsr >> 5) & 1);
		lfsr = (lfsr >> 1) | (in << 8);
		s_poly9[i] = (uint16_t)lfsr;
	}
	memset(s_p17bits, 0, sizeof(s_p17bits));
	lfsr = P17_LEN;
	for (uint32_t i = 0; i < P17_LEN; i++) {
		const uint32_t in8 = ((lfsr >> 8) ^ (lfsr >> 13)) & 1;
		const uint32_t in = lfsr & 1;
		lfsr >>= 1;
		lfsr = (lfsr & 0xff7f) | (in8 << 7);
		lfsr |= in << 16;
		if (lfsr & 0x80)
			s_p17bits[i >> 3] |= (uint8_t)(1u << (i & 7));
	}
	s_built = 1;
}

static inline uint32_t p17_bit(uint32_t idx) { return (s_p17bits[idx >> 3] >> (idx & 7)) & 1; }

// bit 0 of m_poly17[i]
static inline uint32_t poly17_bit0(uint32_t i)
{
	uint32_t idx = i + P17_LEN - 7;
	if (idx >= P17_LEN)
		idx -= P17_LEN;
	return p17_bit(idx);
}

// (m_poly17[i] >> 8) & 0xff
static uint32_t poly17_rand(uint32_t i)
{
	uint32_t idx = i + P17_LEN - 16;
	if (idx >= P17_LEN)
		idx -= P17_LEN;
	uint32_t v = 0;
	for (int j = 0; j < 8; j++) {
		v |= p17_bit(idx) << j;
		if (++idx == P17_LEN)
			idx = 0;
	}
	return v;
}

// ---- interrupts ----
static void irq_w(pokey_t *p, int state)
{
	p->irq_line = (uint8_t)state;
	if (p->irq_cb)
		p->irq_cb(p->irq_ctx, state);
}

// (sync_set_irqst: MAME defers it to a scheduler sync at the current time; applied at once here)
static void sync_set_irqst(pokey_t *p, uint8_t param)
{
	if (p->IRQEN & param) {
		p->IRQST |= param;
		irq_w(p, 1);
	}
}

// (the timer callbacks, all adjusted to attotime::zero in MAME: run at once; SOD / OCLK are not connected)
static void serout_ready_irq(pokey_t *p)
{
	p->IRQST &= (uint8_t)~IRQ_SEROC;
	if (p->IRQEN & IRQ_SEROR) {
		p->IRQST |= IRQ_SEROR;
		irq_w(p, 1);
	}
}

static void serout_complete_irq(pokey_t *p)
{
	p->IRQST |= IRQ_SEROC;
	if (p->IRQEN & IRQ_SEROC)
		irq_w(p, 1);
}

static void serin_ready_irq(pokey_t *p)
{
	if (!(p->serin_shift & (1 << 9)))
		p->SKSTAT |= SK_FRAME;
	p->SERIN = (uint8_t)((p->serin_shift >> 1) & 0xff);
	if (p->IRQST & IRQ_SERIN)
		p->SKSTAT |= SK_OVERRUN;
	else if (p->IRQEN & IRQ_SERIN) {
		p->IRQST |= IRQ_SERIN;
		irq_w(p, 1);
	}
}

// ---- channels ----
static inline void reset_channel(pokey_t *p, int ch)
{
	p->counter[ch] = p->AUDF[ch] ^ 0xff;
	p->borrow_cnt[ch] = 0;
}

static inline void inc_chan(pokey_t *p, int ch, int cycles)
{
	p->counter[ch] = (p->counter[ch] + 1) & 0xff;
	if (p->counter[ch] == 0 && p->borrow_cnt[ch] == 0) {
		p->borrow_cnt[ch] = cycles;
		if (p->IRQEN & s_intmask[ch])
			sync_set_irqst(p, s_intmask[ch]);
	}
}

static inline int check_borrow(pokey_t *p, int ch)
{
	if (p->borrow_cnt[ch] > 0) {
		p->borrow_cnt[ch]--;
		return p->borrow_cnt[ch] == 0;
	}
	return 0;
}

static inline void process_channel(pokey_t *p, int ch)
{
	if ((p->AUDC[ch] & NOTPOLY5) || (s_poly5[p->p5] & 1)) {
		if (p->AUDC[ch] & PURE)
			p->output[ch] ^= 1;
		else if (p->AUDC[ch] & POLY4)
			p->output[ch] = s_poly4[p->p4] & 1;
		else if (p->AUDCTL & POLY9)
			p->output[ch] = s_poly9[p->p9] & 1;
		else
			p->output[ch] = (uint8_t)poly17_bit0(p->p17);
		p->old_raw_inval = 1;
	}
}

static void process_serin(pokey_t *p)
{
	if (p->SKSTAT & SK_BUSY) {
		p->serin_shift >>= 1;
		if (!(p->SKSTAT & SK_SERIN))
			p->serin_shift |= 1 << 9;
		if (p->serin_shift & 1) {
			p->SKSTAT &= (uint8_t)~SK_BUSY;
			serin_ready_irq(p);
		}
	} else if (p->SKSTAT & SK_SERIN) {
		p->serin_shift = 1 << 9;
		p->SKSTAT |= SK_BUSY;
	}
}

static void process_serout(pokey_t *p)
{
	if (p->serout_shift == 1) {
		if (p->serout_full) {
			p->serout_shift = (uint16_t)((p->SEROUT << 1) | (1 << 9));
			p->serout_full = 0;
			serout_ready_irq(p);
		} else
			serout_complete_irq(p);
	} else
		p->serout_shift >>= 1;   // (serout_transmit_bit only drives SOD / OCLK)
}

static void pokey_potgo(pokey_t *p)
{
	p->ALLPOT = 0x00;
	p->pot_counter = 0;
	for (int pot = 0; pot < 8; pot++) {
		p->POTx[pot] = 228;
		if (p->pot_set & (1 << pot)) {
			int r = p->pot_in[pot];
			if (r >= 228)
				r = 228;
			if (r == 0)
				p->ALLPOT |= (uint8_t)(1 << pot);
			p->POTx[pot] = (uint8_t)r;
		}
	}
}

// step_pot after the counter moved (the ALLPOT bits only ever get set, so k steps at once give the same)
static inline void pot_latch(pokey_t *p)
{
	uint8_t upd = 0;
	for (int pot = 0; pot < 8; pot++)
		if (p->POTx[pot] < p->pot_counter || p->pot_counter == 228)
			upd |= (uint8_t)(1 << pot);
	p->ALLPOT |= upd;   // (sync_pot)
}

static inline int async_reset_on(const pokey_t *p)
{
	return (p->SKCTL & SK_ASYNC) && !(p->SKSTAT & (SK_BUSY | SK_SERIN));
}

static void update_level(pokey_t *p)
{
	int32_t out = 0;
	for (int i = 0; i < 4; i++)
		out += (int32_t)((p->out_raw >> (4 * i)) & 0x0f);
	out *= POKEY_DEFAULT_GAIN;
	p->level = out > 0x7fff ? 0x7fff : out;
}

// ---- MAME step_one_clock ----
static void step_one_clock(pokey_t *p)
{
	int toggle_iclk = 0;
	int toggle_oclk = 0;

	if (p->SKCTL & SK_RESET) {
		if (++p->p4 == 0x0000f)
			p->p4 = 0;
		if (++p->p5 == 0x0001f)
			p->p5 = 0;
		if (++p->p9 == 0x001ff)
			p->p9 = 0;
		if (++p->p17 == 0x1ffff)
			p->p17 = 0;

		int clock_triggered[3] = { 1, 0, 0 };
		if (++p->clock_cnt[CLK_28] >= DIV_64) {
			p->clock_cnt[CLK_28] = 0;
			clock_triggered[CLK_28] = 1;
		}
		if (++p->clock_cnt[CLK_114] >= DIV_15) {
			p->clock_cnt[CLK_114] = 0;
			clock_triggered[CLK_114] = 1;
		}

		if ((p->AUDCTL & CH1_HICLK) && clock_triggered[CLK_1])
			inc_chan(p, CHAN1, (p->AUDCTL & CH12_JOINED) ? 7 : 4);

		const int base_clock = (p->AUDCTL & CLK_15KHZ) ? CLK_114 : CLK_28;

		if (!(p->AUDCTL & CH1_HICLK) && clock_triggered[base_clock])
			inc_chan(p, CHAN1, 1);

		const int async_reset = async_reset_on(p);
		if (async_reset)
			p->ser_iclk = 1;

		if ((p->AUDCTL & CH3_HICLK) && clock_triggered[CLK_1] && !async_reset)
			inc_chan(p, CHAN3, (p->AUDCTL & CH34_JOINED) ? 7 : 4);

		if (!(p->AUDCTL & CH3_HICLK) && clock_triggered[base_clock] && !async_reset)
			inc_chan(p, CHAN3, 1);

		if (clock_triggered[base_clock]) {
			if (!(p->AUDCTL & CH12_JOINED)) {
				if (p->counter[CHAN2] == 0xff && (p->SKCTL & SK_OCLK) == 0x60)
					toggle_oclk = 1;
				inc_chan(p, CHAN2, 1);
			}
			if (!(p->AUDCTL & CH34_JOINED) && !async_reset) {
				if (p->counter[CHAN4] == 0xff) {
					if ((p->SKCTL & SK_ICLK) != 0)
						toggle_iclk = 1;
					if ((p->SKCTL & SK_OCLK) && (p->SKCTL & SK_OCLK) != 0x60)
						toggle_oclk = 1;
				}
				inc_chan(p, CHAN4, 1);
			}
		}

		if ((clock_triggered[CLK_114] || (p->SKCTL & SK_PADDLE)) && p->pot_counter < 228) {
			p->pot_counter++;
			pot_latch(p);
		}

		// (step_keyboard without a keyboard callback: only the scan counter runs)
		if (clock_triggered[CLK_114] && (p->SKCTL & SK_KEYSCAN)) {
			if (++p->kbd_cnt > 63)
				p->kbd_cnt = 0;
		}
	}

	if (check_borrow(p, CHAN3)) {
		if (p->AUDCTL & CH34_JOINED) {
			if (p->counter[CHAN4] == 0xff) {
				if ((p->SKCTL & SK_ICLK) != 0)
					toggle_iclk = 1;
				if ((p->SKCTL & SK_OCLK) != 0 && (p->SKCTL & SK_OCLK) != 0x60)
					toggle_oclk = 1;
			}
			inc_chan(p, CHAN4, 1);
		} else
			reset_channel(p, CHAN3);

		process_channel(p, CHAN3);
		if (p->AUDCTL & CH1_FILTER)
			p->filter_sample[CHAN1] = p->output[CHAN1];
		else
			p->filter_sample[CHAN1] = 1;
		p->old_raw_inval = 1;
	}

	if (check_borrow(p, CHAN4)) {
		if (p->AUDCTL & CH34_JOINED)
			reset_channel(p, CHAN3);
		reset_channel(p, CHAN4);
		process_channel(p, CHAN4);
		if (p->AUDCTL & CH2_FILTER)
			p->filter_sample[CHAN2] = p->output[CHAN2];
		else
			p->filter_sample[CHAN2] = 1;
		p->old_raw_inval = 1;
	}

	if ((p->SKCTL & SK_TWOTONE) && p->borrow_cnt[CHAN2] == 1) {
		reset_channel(p, CHAN1);
		p->old_raw_inval = 1;
		p->sod_twotone = !p->sod_twotone;
	}

	if (check_borrow(p, CHAN1)) {
		if (p->AUDCTL & CH12_JOINED) {
			if (p->counter[CHAN2] == 0xff && (p->SKCTL & SK_OCLK) == 0x60)
				toggle_oclk = 1;
			inc_chan(p, CHAN2, 1);
		} else {
			reset_channel(p, CHAN1);
			if ((p->SKCTL & SK_TWOTONE) &&
			    ((p->IRQST & IRQ_SEROC) ? !(p->SKCTL & SK_BREAK) : (p->serout_shift & 1))) {
				reset_channel(p, CHAN2);
				p->old_raw_inval = 1;
				p->sod_twotone = !p->sod_twotone;
			}
		}
		process_channel(p, CHAN1);
	}

	if (check_borrow(p, CHAN2)) {
		if (p->AUDCTL & CH12_JOINED)
			reset_channel(p, CHAN1);
		reset_channel(p, CHAN2);
		process_channel(p, CHAN2);
	}

	if (p->old_raw_inval) {
		uint32_t sum = 0;
		for (int ch = 0; ch < 4; ch++)
			sum |= ((p->output[ch] ^ p->filter_sample[ch]) || (p->AUDC[ch] & VOLUME_ONLY)) ?
			       ((uint32_t)(p->AUDC[ch] & VOLUME_MASK) << (ch * 4)) : 0;
		p->old_raw_inval = 0;
		if (sum != p->out_raw) {
			p->out_raw = sum;
			update_level(p);
		}
	}

	if (toggle_iclk) {
		p->ser_iclk = !p->ser_iclk;
		if (!p->ser_iclk)
			process_serin(p);
	}

	if (toggle_oclk && (p->serout_full || !(p->IRQST & IRQ_SEROC))) {
		p->ser_oclk = !p->ser_oclk;
		if (p->ser_oclk)
			process_serout(p);
	}
}

// ---- the skipping engine ----
// Clocks until the next clock that has to run step_one_clock: a borrow firing, a counter wrapping to 0
// (arming a borrow, raising a timer IRQ or toggling a serial clock), a pending output update or the fast
// paddle scan. The clocks before it only move counters; fast_forward does that arithmetically.
static uint32_t next_event(const pokey_t *p)
{
#ifdef POKEY_REFERENCE
	(void)p;
	return 1;
#else
	if (p->old_raw_inval)
		return 1;
	uint32_t k = NEVER;
	for (int ch = 0; ch < 4; ch++)
		if (p->borrow_cnt[ch] > 0 && (uint32_t)p->borrow_cnt[ch] < k)
			k = (uint32_t)p->borrow_cnt[ch];
	if (p->SKCTL & SK_RESET) {
		if ((p->SKCTL & SK_PADDLE) && p->pot_counter < 228)
			return 1;
		const int base = (p->AUDCTL & CLK_15KHZ) ? CLK_114 : CLK_28;
		const uint32_t div = base == CLK_114 ? DIV_15 : DIV_64;
		const uint32_t first = div - (uint32_t)p->clock_cnt[base];   // clocks to the next base tick
		const int async_reset = async_reset_on(p);
		uint32_t w;
		// counter c wraps to 0 on its (256 - c)-th increment. A channel on the 1.79 MHz clock whose wrap only arms its
		// borrow (no timer IRQ) is not stepped there: the borrow fires B - 1 clocks later (B 4, 7 joined), and
		// fast_forward arms it
		if (p->AUDCTL & CH1_HICLK) {
			w = 256u - (uint32_t)p->counter[CHAN1];
			if (!p->borrow_cnt[CHAN1] && !(p->IRQEN & IRQ_TIMR1))
				w += (p->AUDCTL & CH12_JOINED) ? 6u : 3u;
		} else
			w = first + (255u - (uint32_t)p->counter[CHAN1]) * div;
		if (w < k)
			k = w;
		if (!async_reset) {
			if (p->AUDCTL & CH3_HICLK) {
				w = 256u - (uint32_t)p->counter[CHAN3];
				if (!p->borrow_cnt[CHAN3])   // (channel 3 has no timer IRQ)
					w += (p->AUDCTL & CH34_JOINED) ? 6u : 3u;
			} else
				w = first + (255u - (uint32_t)p->counter[CHAN3]) * div;
			if (w < k)
				k = w;
		}
		if (!(p->AUDCTL & CH12_JOINED)) {
			w = first + (255u - (uint32_t)p->counter[CHAN2]) * div;
			if (w < k)
				k = w;
		}
		if (!(p->AUDCTL & CH34_JOINED) && !async_reset) {
			w = first + (255u - (uint32_t)p->counter[CHAN4]) * div;
			if (w < k)
				k = w;
		}
	}
	return k;
#endif
}

// (v + n) mod m for v < m; the division only for a long n (the clocks between events are mostly a few: the
// Cortex-A9 has no divide instruction)
static inline uint32_t add_mod(uint32_t v, uint32_t n, uint32_t m)
{
	if (n >= m)
		n %= m;
	v += n;
	return v >= m ? v - m : v;
}

// c + n prescaler clocks of the period div: the ticks, c left at the rest
static inline uint32_t prescale(int32_t *c, uint32_t n, uint32_t div)
{
	uint32_t v = (uint32_t)*c + n, t = 0;
	if (v >= div) {
		if (v < 2 * div) {
			v -= div;
			t = 1;
		} else {
			t = v / div;
			v -= t * div;
		}
	}
	*c = (int32_t)v;
	return t;
}

// n clocks without an event (n < the clocks next_event gave)
static void fast_forward(pokey_t *p, uint32_t n)
{
	int32_t arm1 = 0, arm3 = 0;   // (a 1.79 MHz channel that wrapped in these clocks: its borrow left, next_event's fold)
	if (p->SKCTL & SK_RESET) {
		if ((p->AUDCTL & CH1_HICLK) && !p->borrow_cnt[CHAN1] && n >= 256u - (uint32_t)p->counter[CHAN1])
			arm1 = ((p->AUDCTL & CH12_JOINED) ? 6 : 3) - (int32_t)(n - (256u - (uint32_t)p->counter[CHAN1]));
		if ((p->AUDCTL & CH3_HICLK) && !p->borrow_cnt[CHAN3] && !async_reset_on(p) &&
		    n >= 256u - (uint32_t)p->counter[CHAN3])
			arm3 = ((p->AUDCTL & CH34_JOINED) ? 6 : 3) - (int32_t)(n - (256u - (uint32_t)p->counter[CHAN3]));
		p->p4 = add_mod(p->p4, n, 0x0f);
		p->p5 = add_mod(p->p5, n, 0x1f);
		p->p9 = add_mod(p->p9, n, 0x1ff);
		p->p17 = add_mod(p->p17, n, P17_LEN);
		const uint32_t t28 = prescale(&p->clock_cnt[CLK_28], n, DIV_64);
		const uint32_t t114 = prescale(&p->clock_cnt[CLK_114], n, DIV_15);
		const uint32_t b = (p->AUDCTL & CLK_15KHZ) ? t114 : t28;

		p->counter[CHAN1] = (int32_t)(((uint32_t)p->counter[CHAN1] + ((p->AUDCTL & CH1_HICLK) ? n : b)) & 0xff);
		const int async_reset = async_reset_on(p);
		if (async_reset)
			p->ser_iclk = 1;
		else
			p->counter[CHAN3] = (int32_t)(((uint32_t)p->counter[CHAN3] + ((p->AUDCTL & CH3_HICLK) ? n : b)) & 0xff);
		if (!(p->AUDCTL & CH12_JOINED))
			p->counter[CHAN2] = (int32_t)(((uint32_t)p->counter[CHAN2] + b) & 0xff);
		if (!(p->AUDCTL & CH34_JOINED) && !async_reset)
			p->counter[CHAN4] = (int32_t)(((uint32_t)p->counter[CHAN4] + b) & 0xff);

		if (t114) {
			if (p->pot_counter < 228) {
				const uint32_t room = 228u - p->pot_counter;
				p->pot_counter = (uint8_t)(p->pot_counter + (t114 < room ? t114 : room));
				pot_latch(p);
			}
			if (p->SKCTL & SK_KEYSCAN)
				p->kbd_cnt = (uint8_t)((p->kbd_cnt + t114) & 63);
		}
	}
	for (int ch = 0; ch < 4; ch++)
		if (p->borrow_cnt[ch] > 0)
			p->borrow_cnt[ch] -= (int32_t)n;
	if (arm1)
		p->borrow_cnt[CHAN1] = arm1;
	if (arm3)
		p->borrow_cnt[CHAN3] = arm3;
}

// ---- the silent loop ----
// A chip left counting with every volume at 0 (Atari System 1's games park it so: AUDCTL 0x78, AUDF 0, a borrow
// every few clocks) has a constant output, and while nothing but its counters runs, its channels' counters and
// borrows go round a cycle. Once two event clocks show the same counters and borrows, whole cycles are skipped:
// only the polynomial indices, the prescalers and the keyboard scan move (arithmetically). Exact, as the channels'
// outputs (which follow the polynomials) and the filter samples are made right by the cycles run after the skip:
// QUIET_TAIL (2 x 31) cycles, the poly5 gate's period twice, and the skipped number a multiple of it, so a
// PURE channel's toggles come out even (see pokey_advance).
#define QUIET_TAIL 62

static int quiet_loop(const pokey_t *p)
{
	if (!(p->SKCTL & SK_RESET) || (p->SKCTL & (SK_OCLK | SK_ICLK | SK_TWOTONE)) || p->pot_counter < 228 ||
	    (p->IRQEN & (IRQ_TIMR1 | IRQ_TIMR2 | IRQ_TIMR4)))
		return 0;
	for (int ch = 0; ch < 4; ch++)
		if (p->AUDC[ch] & VOLUME_MASK)
			return 0;
	return 1;
}

// what decides the events to come in a silent loop: the counters, the borrows, the base prescaler if a channel
// counts with it
static void quiet_shape(const pokey_t *p, int32_t *sh)
{
	for (int ch = 0; ch < 4; ch++) {
		sh[ch] = p->counter[ch];
		sh[4 + ch] = p->borrow_cnt[ch];
	}
	const uint8_t a = p->AUDCTL;
	const int base = (a & CLK_15KHZ) ? CLK_114 : CLK_28;
	sh[8] = (a & (CH1_HICLK | CH3_HICLK | CH12_JOINED | CH34_JOINED)) == (CH1_HICLK | CH3_HICLK | CH12_JOINED | CH34_JOINED)
	            ? -1 : p->clock_cnt[base];
}

// c clocks of whole cycles skipped: the output constant
static void quiet_skip(pokey_t *p, uint32_t c, int16_t *out, int *pn, int max)
{
	p->p4 = add_mod(p->p4, c, 0x0f);
	p->p5 = add_mod(p->p5, c, 0x1f);
	p->p9 = add_mod(p->p9, c, 0x1ff);
	p->p17 = add_mod(p->p17, c, P17_LEN);
	(void)prescale(&p->clock_cnt[CLK_28], c, DIV_64);
	const uint32_t t114 = prescale(&p->clock_cnt[CLK_114], c, DIV_15);
	if (p->SKCTL & SK_KEYSCAN)
		p->kbd_cnt = (uint8_t)((p->kbd_cnt + t114) & 63);
	const uint32_t lv = (uint32_t)p->level;
	int n = *pn;
	const uint32_t s = POKEY_DIVIDER - p->sub;
	if (c >= s) {
		p->acc += lv * s;
		if (n < max)
			out[n++] = (int16_t)(p->acc / POKEY_DIVIDER);
		c -= s;
		for (uint32_t k = c / POKEY_DIVIDER; k; k--)
			if (n < max)
				out[n++] = (int16_t)lv;
		c %= POKEY_DIVIDER;
		p->sub = 0;
		p->acc = 0;
	}
	p->acc += lv * c;
	p->sub += c;
	*pn = n;
}

static int advance_events(pokey_t *p, uint32_t clocks, int16_t *out, int max)
{
	int n = 0;
	uint32_t lag = 0;   // quiet clocks not yet applied to the counters
	// the silent loop's search: 1 no snapshot yet, 2 a snapshot taken (at qleft clocks left), 0 off
#ifdef POKEY_REFERENCE
	int qs = 0;
#else
	int qs = quiet_loop(p);
#endif
	int32_t qsnap[9];
	uint32_t qleft = 0, qev = 0;
	while (clocks) {
		const uint32_t s = POKEY_DIVIDER - p->sub;
		const uint32_t k = p->ev;
		int stepped = 0;
		if (k <= s && k <= clocks) {
			const uint32_t q = k - 1;
			p->acc += (uint32_t)p->level * q;
			lag += q;
			if (lag) {
				fast_forward(p, lag);
				lag = 0;
			}
			const int inval = p->old_raw_inval;
			step_one_clock(p);
			p->acc += (uint32_t)p->level;
			p->sub += k;
			clocks -= k;
			p->ev = next_event(p);
			stepped = 1 + (k == 1 && inval);
		} else {
			const uint32_t m = s < clocks ? s : clocks;
			p->acc += (uint32_t)p->level * m;
			lag += m;
			p->ev -= m;
			p->sub += m;
			clocks -= m;
		}
		if (p->sub == POKEY_DIVIDER) {
			if (n < max)
				out[n++] = (int16_t)(p->acc / POKEY_DIVIDER);
			p->sub = 0;
			p->acc = 0;
		}
		if (qs && stepped) {   // (just after an event clock: nothing lagging)
			int32_t sh[9];
			quiet_shape(p, sh);
			if (p->out_raw)
				qs = 1;
			else if (stepped == 2 && qs == 1)
				;   // (a clock stepped only for a write's output update: no event's shape, it would not be met again)
			else if (qs == 1 || ++qev > 1024) {
				memcpy(qsnap, sh, sizeof(qsnap));
				qleft = clocks;
				qev = 0;
				qs = 2;
			} else if (!memcmp(qsnap, sh, sizeof(qsnap))) {
				// a cycle of per clocks: skip whole ones (a multiple of QUIET_TAIL), QUIET_TAIL of them still run
				const uint32_t per = qleft - clocks, q = clocks / per;
				if (q >= 2 * QUIET_TAIL) {
					const uint32_t c = (q - QUIET_TAIL) / QUIET_TAIL * QUIET_TAIL * per;
					quiet_skip(p, c, out, &n, max);
					clocks -= c;
				}
				qs = 0;
			}
		}
	}
	if (lag)
		fast_forward(p, lag);
	return n;
}

// ---- the channel engine ----
// With the serial clocks, two-tone, the async reset and the timer IRQs off, a call only counts:
// no register changes in it, and between two of its borrows a channel's counter just runs on its clock, so the clock
// of its next borrow is known. The engine keeps per channel the counter and borrow at an anchor clock and the clock of
// its next borrow, and runs only those clocks, in step_one_clock's channel order. The polynomial indices, prescalers,
// pots and keyboard scan, and the counters, are worked out at the end. A joined pair's high channel only counts the
// low channel's borrows, so its counter is kept as it goes (its borrow fires in the clock it is armed).
typedef struct {
	uint32_t f[4];    // clock of the channel's next borrow (NEVER: only through its low channel)
	uint32_t ta[4];   // anchor clock: the counter ca and borrow ba at its end
	int32_t ca[4], ba[4];
	uint8_t hi[4];    // counts every clock
	uint8_t k[4];     // the borrow armed at a wrap
	uint8_t gate[4];  // NOTPOLY5
	uint8_t kind[4];  // 0 pure, 1 poly4, 2 poly9, 3 poly17
	uint8_t joined[4];
	uint8_t st[4];     // reset since the call began
	uint8_t stale;     // after a skip: bits 0-3 the outputs, 4-5 the filter samples of channels 1-2
	uint32_t div, ph0, p4, p5, p9, p17;
} ceng_t;

static int chan_engine_ok(const pokey_t *p)
{
	if (!(p->SKCTL & SK_RESET) || (p->SKCTL & (SK_OCLK | SK_ICLK | SK_ASYNC | SK_TWOTONE)) ||
	    (p->IRQEN & (IRQ_TIMR1 | IRQ_TIMR2 | IRQ_TIMR4)))
		return 0;
	if (((p->AUDCTL & CH12_JOINED) && p->borrow_cnt[CHAN2]) || ((p->AUDCTL & CH34_JOINED) && p->borrow_cnt[CHAN4]))
		return 0;
	return 1;
}

// (constant divisors: no divide call)
static inline uint32_t div_base(uint32_t x, uint32_t div) { return div == DIV_64 ? x / DIV_64 : x / DIV_15; }

// the clock of the next borrow from the anchor
static inline uint32_t ce_next(const ceng_t *e, int ch)
{
	const uint32_t ta = e->ta[ch];
	if (e->ba[ch] > 0)
		return ta + (uint32_t)e->ba[ch];
	if (e->hi[ch])
		return ta + 256u - (uint32_t)e->ca[ch] + e->k[ch] - 1u;
	const uint32_t x = e->ph0 + ta;
	return ta + e->div - (x - div_base(x, e->div) * e->div) + (255u - (uint32_t)e->ca[ch]) * e->div;
}

// the counter at the end of clock t
static inline uint32_t ce_count(const ceng_t *e, int ch, uint32_t t)
{
	const uint32_t inc = e->hi[ch] ? t - e->ta[ch]
	                               : div_base(e->ph0 + t, e->div) - div_base(e->ph0 + e->ta[ch], e->div);
	return ((uint32_t)e->ca[ch] + inc) & 0xff;
}

// process_channel at clock t (a channel that sets its output is no longer stale)
static inline int ce_process(pokey_t *p, ceng_t *e, int ch, uint32_t t)
{
	if (!e->gate[ch] && !(s_poly5[(e->p5 + t) % 0x1f] & 1))
		return 0;
	switch (e->kind[ch]) {
	case 0: p->output[ch] ^= 1; break;
	case 1: p->output[ch] = s_poly4[(e->p4 + t) % 0x0f] & 1; break;
	case 2: p->output[ch] = s_poly9[(e->p9 + t) % 0x1ff] & 1; break;
	default: p->output[ch] = (uint8_t)poly17_bit0((e->p17 + t) % P17_LEN); break;
	}
	e->stale &= (uint8_t)~(1u << ch);
	return 1;
}

// the filter sample of channel 1 (at a channel 3 borrow) or 2 (at a channel 4 borrow)
static inline void ce_filter(pokey_t *p, ceng_t *e, int ch)
{
	const int on = p->AUDCTL & (ch == CHAN1 ? CH1_FILTER : CH2_FILTER);
	p->filter_sample[ch] = on ? p->output[ch] : 1;
	if (!on || !(e->stale & (1u << ch)))
		e->stale &= (uint8_t)~(0x10u << ch);
}

// a borrow of channel ch (not a joined high channel) at clock t; 1 if the output has to be updated
static int ce_fire(pokey_t *p, ceng_t *e, int ch, uint32_t t)
{
	int iv;
	if (e->joined[ch]) {
		const int hc = ch + 1;
		const uint32_t c = ce_count(e, ch, t);
		p->counter[hc] = (p->counter[hc] + 1) & 0xff;
		iv = ce_process(p, e, ch, t);
		if (ch == CHAN3) {
			ce_filter(p, e, CHAN1);
			iv = 1;
		}
		if (p->counter[hc] == 0) {   // the high channel wraps: its borrow fires now, both reset
			e->ca[ch] = p->AUDF[ch] ^ 0xff;
			p->counter[hc] = p->AUDF[hc] ^ 0xff;
			e->st[ch] = 1;
			iv |= ce_process(p, e, hc, t);
			if (hc == CHAN4) {
				ce_filter(p, e, CHAN2);
				iv = 1;
			}
		} else
			e->ca[ch] = (int32_t)c;
	} else {
		e->ca[ch] = p->AUDF[ch] ^ 0xff;
		e->st[ch] = 1;
		iv = ce_process(p, e, ch, t);
		if (ch == CHAN3) {
			ce_filter(p, e, CHAN1);
			iv = 1;
		} else if (ch == CHAN4) {
			ce_filter(p, e, CHAN2);
			iv = 1;
		}
	}
	e->ta[ch] = t;
	e->ba[ch] = 0;
	e->f[ch] = ce_next(e, ch);
	return iv;
}

static uint64_t gcd64(uint64_t a, uint64_t b)
{
	while (b) {
		const uint64_t r = a % b;
		a = b;
		b = r;
	}
	return a;
}

// clocks after which every channel is back where it was, once each has been reset since the call began (0: over lim)
static uint32_t ce_cycle(const pokey_t *p, const ceng_t *e, uint32_t lim)
{
	uint64_t l = 1;
	for (int ch = 0; ch < 4; ch += 1 + e->joined[ch]) {
		uint64_t per;
		if (e->joined[ch])
			per = e->hi[ch] ? p->AUDF[ch] + 7u + 256u * p->AUDF[ch + 1]
			                : (p->AUDF[ch] + 1u + 256u * p->AUDF[ch + 1]) * (uint64_t)e->div;
		else
			per = e->hi[ch] ? p->AUDF[ch] + 4u : (p->AUDF[ch] + 1u) * (uint64_t)e->div;
		l = l / gcd64(l, per) * per;
		if (l > lim)
			return 0;
	}
	return (uint32_t)l;
}

static inline uint32_t raw_sum(const pokey_t *p)
{
	uint32_t sum = 0;
	for (int ch = 0; ch < 4; ch++)
		if ((p->output[ch] ^ p->filter_sample[ch]) || (p->AUDC[ch] & VOLUME_ONLY))
			sum |= (uint32_t)(p->AUDC[ch] & VOLUME_MASK) << (ch * 4);
	return sum;
}

// c clocks at the level lv into the output samples
static int emit(pokey_t *p, uint32_t c, uint32_t lv, int16_t *out, int n, int max)
{
	const uint32_t s = POKEY_DIVIDER - p->sub;
	if (c < s) {
		p->acc += lv * c;
		p->sub += c;
		return n;
	}
	p->acc += lv * s;
	if (n < max)
		out[n++] = (int16_t)(p->acc / POKEY_DIVIDER);
	c -= s;
	for (; c >= POKEY_DIVIDER; c -= POKEY_DIVIDER)
		if (n < max)
			out[n++] = (int16_t)lv;
	p->acc = lv * c;
	p->sub = c;
	return n;
}

static int advance_channels(pokey_t *p, uint32_t clocks, int16_t *out, int max)
{
	ceng_t e;
	const uint8_t a = p->AUDCTL;
	const int base = (a & CLK_15KHZ) ? CLK_114 : CLK_28;
	e.div = base == CLK_114 ? DIV_15 : DIV_64;
	e.ph0 = (uint32_t)p->clock_cnt[base];
	e.p4 = p->p4;
	e.p5 = p->p5;
	e.p9 = p->p9;
	e.p17 = p->p17;
	e.hi[CHAN1] = (a & CH1_HICLK) != 0;
	e.hi[CHAN3] = (a & CH3_HICLK) != 0;
	e.hi[CHAN2] = e.hi[CHAN4] = 0;
	e.joined[CHAN1] = (a & CH12_JOINED) != 0;
	e.joined[CHAN3] = (a & CH34_JOINED) != 0;
	e.joined[CHAN2] = e.joined[CHAN4] = 0;
	e.k[CHAN1] = e.hi[CHAN1] ? (e.joined[CHAN1] ? 7 : 4) : 1;
	e.k[CHAN3] = e.hi[CHAN3] ? (e.joined[CHAN3] ? 7 : 4) : 1;
	e.k[CHAN2] = e.k[CHAN4] = 1;
	for (int ch = 0; ch < 4; ch++) {
		const uint8_t c = p->AUDC[ch];
		e.gate[ch] = (c & NOTPOLY5) != 0;
		e.kind[ch] = (c & PURE) ? 0 : (c & POLY4) ? 1 : (a & POLY9) ? 2 : 3;
		e.ta[ch] = 0;
		e.ca[ch] = p->counter[ch];
		e.ba[ch] = p->borrow_cnt[ch];
		const int high = (ch == CHAN2 && e.joined[CHAN1]) || (ch == CHAN4 && e.joined[CHAN3]);
		e.f[ch] = high ? NEVER : ce_next(&e, ch);
	}

	e.st[0] = e.st[1] = e.st[2] = e.st[3] = 0;
	e.stale = 0;

	int n = 0;
	uint32_t tl = 0, lv = (uint32_t)p->level;
	uint32_t upd = p->old_raw_inval ? 1 : NEVER;   // (a write's output update)
	// every volume 0: the output stays 0 and once every channel has been reset the borrows go round a cycle, so whole
	// cycles are skipped (a multiple of 62 when a channel is pure: poly5's period twice, an even number of toggles).
	// The outputs and filter samples left from before the skip are stale until the channel next sets its output (the
	// filter: a borrow of channel 3 / 4 after that); if one is still stale at the end, the call runs again unskipped.
	int quiet = 1;
	for (int ch = 0; ch < 4; ch++)
		if (p->AUDC[ch] & VOLUME_MASK)
			quiet = 0;
	pokey_t qp;
	ceng_t qe;
	int qn = 0;
	uint32_t qtl = 0;
	for (;;) {
		uint32_t tn = upd;
		for (int ch = 0; ch < 4; ch++)
			if (e.f[ch] < tn)
				tn = e.f[ch];
		if (tn > clocks) {
			if (!e.stale)
				break;
			*p = qp;   // (not settled: again from the skip, without it)
			e = qe;
			n = qn;
			tl = qtl;
			lv = (uint32_t)p->level;
			continue;
		}
		int iv = tn == upd;
		upd = NEVER;
		if (e.f[CHAN3] == tn)
			iv |= ce_fire(p, &e, CHAN3, tn);
		if (e.f[CHAN4] == tn)
			iv |= ce_fire(p, &e, CHAN4, tn);
		if (e.f[CHAN1] == tn)
			iv |= ce_fire(p, &e, CHAN1, tn);
		if (e.f[CHAN2] == tn)
			iv |= ce_fire(p, &e, CHAN2, tn);
		if (iv) {
			const uint32_t sum = raw_sum(p);
			if (sum != p->out_raw) {
				p->out_raw = sum;
				update_level(p);
				n = emit(p, tn - 1 - tl, lv, out, n, max);
				tl = tn - 1;
				lv = (uint32_t)p->level;
			}
		}
		if (quiet && e.st[CHAN1] && e.st[CHAN3] && (e.joined[CHAN1] || e.st[CHAN2]) && (e.joined[CHAN3] || e.st[CHAN4])) {
			quiet = 0;
			const uint32_t rem = clocks - tn, l = p->out_raw ? 0 : ce_cycle(p, &e, rem / 8);
			if (l) {
				uint64_t m = l;
				for (int ch = 0; ch < 4; ch++)
					if (e.kind[ch] == 0)
						m = (uint64_t)l * 62;
				if ((uint64_t)m + 4u * l <= rem) {
					const uint32_t s = (uint32_t)((rem - 4u * l) / m * m);
					qp = *p;
					qe = e;
					qn = n;
					qtl = tl;
					for (int ch = 0; ch < 4; ch++)
						if (e.f[ch] != NEVER) {
							e.f[ch] += s;
							e.ta[ch] += s;
						}
					e.stale = 0x30;
					for (int ch = 0; ch < 4; ch++)
						if (e.kind[ch])
							e.stale |= (uint8_t)(1u << ch);
				}
			}
		}
	}
	n = emit(p, clocks - tl, lv, out, n, max);
	p->old_raw_inval = 0;

	// the counters and borrows at the end
	for (int ch = 0; ch < 4; ch++) {
		if (e.f[ch] == NEVER)
			continue;   // (a joined high channel: kept as it went, no borrow)
		const uint32_t el = clocks - e.ta[ch];
		int32_t b = 0;
		if (e.ba[ch] > 0)
			b = e.ba[ch] - (int32_t)el;
		else if (e.hi[ch]) {
			const uint32_t w = 256u - (uint32_t)e.ca[ch];
			if (el >= w)
				b = (int32_t)(e.k[ch] - 1u - (el - w));
		}
		p->counter[ch] = (int32_t)ce_count(&e, ch, clocks);
		p->borrow_cnt[ch] = b;
	}
	p->p4 = add_mod(p->p4, clocks, 0x0f);
	p->p5 = add_mod(p->p5, clocks, 0x1f);
	p->p9 = add_mod(p->p9, clocks, 0x1ff);
	p->p17 = add_mod(p->p17, clocks, P17_LEN);
	(void)prescale(&p->clock_cnt[CLK_28], clocks, DIV_64);
	const uint32_t t114 = prescale(&p->clock_cnt[CLK_114], clocks, DIV_15);
	const uint32_t pt = (p->SKCTL & SK_PADDLE) ? clocks : t114;   // (the fast scan: every clock)
	if (pt && p->pot_counter < 228) {
		const uint32_t room = 228u - p->pot_counter;
		p->pot_counter = (uint8_t)(p->pot_counter + (pt < room ? pt : room));
		pot_latch(p);
	}
	if (t114 && (p->SKCTL & SK_KEYSCAN))
		p->kbd_cnt = (uint8_t)((p->kbd_cnt + t114) & 63);
	p->ev = next_event(p);
	return n;
}

#ifdef POKEY_CHECK
#include <stdio.h>
#include <stdlib.h>
#endif

int pokey_advance(pokey_t *p, uint32_t clocks, int16_t *out, int max)
{
#ifndef POKEY_REFERENCE
	if (clocks && clocks >= p->ev && chan_engine_ok(p)) {
#ifdef POKEY_CHECK
		pokey_t ref = *p;
		int16_t *rbuf = max > 0 ? malloc(sizeof(int16_t) * (size_t)max) : NULL;
		const int rn = advance_events(&ref, clocks, rbuf, max);
		const pokey_t before = *p;
		const int n = advance_channels(p, clocks, out, max);
		if (rn != n || (n > 0 && memcmp(rbuf, out, sizeof(int16_t) * (size_t)n)) ||
		    memcmp(&ref, p, offsetof(pokey_t, ev))) {
			fprintf(stderr, "POKEY_CHECK mismatch: clocks %u n %d/%d AUDCTL %02x SKCTL %02x\n", clocks, n, rn,
			        before.AUDCTL, before.SKCTL);
			for (int ch = 0; ch < 4; ch++)
				fprintf(stderr, " ch%d before c %d b %d AUDF %02x AUDC %02x | ref c %d b %d o %d f %d | new c %d b %d o %d f %d\n",
				        ch, before.counter[ch], before.borrow_cnt[ch], before.AUDF[ch], before.AUDC[ch],
				        ref.counter[ch], ref.borrow_cnt[ch], ref.output[ch], ref.filter_sample[ch],
				        p->counter[ch], p->borrow_cnt[ch], p->output[ch], p->filter_sample[ch]);
			fprintf(stderr, " ref out_raw %x sub %u acc %u p17 %u cc %d %d | new out_raw %x sub %u acc %u p17 %u cc %d %d\n",
			        ref.out_raw, ref.sub, ref.acc, ref.p17, ref.clock_cnt[1], ref.clock_cnt[2],
			        p->out_raw, p->sub, p->acc, p->p17, p->clock_cnt[1], p->clock_cnt[2]);
			abort();
		}
		free(rbuf);
		return n;
#else
		return advance_channels(p, clocks, out, max);
#endif
	}
#endif
	return advance_events(p, clocks, out, max);
}

void pokey_render(pokey_t *p, int16_t *out, int n)
{
	if (n <= 0)
		return;
	pokey_advance(p, (POKEY_DIVIDER - p->sub) + (uint32_t)(n - 1) * POKEY_DIVIDER, out, n);
}

uint32_t pokey_rate(const pokey_t *p) { return p->clock / POKEY_DIVIDER; }

// ---- init / reset ----
void pokey_init(pokey_t *p, uint32_t clock)
{
	build_tables();
	memset(p, 0, sizeof(*p));
	p->clock = clock;
	// (device_start)
	for (int i = 0; i < 4; i++)
		p->AUDC[i] = 0xb0;
	p->KBCODE = 0x09;
	p->SKCTL = 0;
	p->SKSTAT = 0;
	p->IRQST = IRQ_SEROC;
	p->IRQEN = 0;
	p->AUDCTL = 0;
	p->p4 = p->p5 = p->p9 = p->p17 = 0;
	p->ALLPOT = 0x00;
	p->pot_counter = 0;
	p->kbd_cnt = 0;
	p->out_raw = 0;
	p->old_raw_inval = 1;
	p->kbd_state = 0;
	p->serin_shift = 1;
	p->serout_shift = 1;
	p->serout_full = 0;
	p->ser_iclk = 1;
	p->ser_oclk = 0;
	p->sod_twotone = 0;
	p->level = 0;
	pokey_reset(p);
}

void pokey_reset(pokey_t *p)
{
	pokey_potgo(p);   // (device_reset)
	p->ev = next_event(p);
}

void pokey_set_pot(pokey_t *p, int n, uint8_t value)
{
	if (n < 0 || n > 7)
		return;
	p->pot_set |= (uint8_t)(1 << n);
	p->pot_in[n] = value;
}

void pokey_set_irq_cb(pokey_t *p, void (*cb)(void *ctx, int state), void *ctx)
{
	p->irq_cb = cb;
	p->irq_ctx = ctx;
}

void pokey_sid_w(pokey_t *p, int state)
{
	if (state)
		p->SKSTAT &= (uint8_t)~SK_SERIN;
	else
		p->SKSTAT |= SK_SERIN;
	p->ev = next_event(p);
}

// ---- registers ----
uint8_t pokey_read(pokey_t *p, uint8_t offset)
{
	int data;
	switch (offset & 15) {
	case 0: case 1: case 2: case 3: case 4: case 5: case 6: case 7: {
		const int pot = offset & 7;
		data = (p->ALLPOT & (1 << pot)) ? p->POTx[pot] : p->pot_counter;
		break;
	}
	case ALLPOT_C:
		if (p->allpot_r)   // (MAME: the allpot_r callback when set)
			data = p->allpot_r(p->allpot_ctx);
		else
			data = (p->SKCTL & SK_RESET) == 0 ? p->ALLPOT : p->ALLPOT ^ 0xff;
		break;
	case KBCODE_C:
		data = p->KBCODE;
		break;
	case RANDOM_C:
		if (p->AUDCTL & POLY9)
			data = s_poly9[p->p9] & 0xff;
		else
			data = (int)poly17_rand(p->p17);
		break;
	case SERIN_C:
		data = p->SERIN;
		break;
	case IRQST_C:
		data = p->IRQST ^ 0xff;
		break;
	case SKSTAT_C:
		data = p->SKSTAT ^ 0xff;
		break;
	default:
		data = 0xff;
		break;
	}
	return (uint8_t)data;
}

static void write_internal(pokey_t *p, uint8_t offset, uint8_t data)
{
	switch (offset & 15) {
	case AUDF1_C: p->AUDF[CHAN1] = data; break;
	case AUDC1_C: p->AUDC[CHAN1] = data; p->old_raw_inval = 1; break;
	case AUDF2_C: p->AUDF[CHAN2] = data; break;
	case AUDC2_C: p->AUDC[CHAN2] = data; p->old_raw_inval = 1; break;
	case AUDF3_C: p->AUDF[CHAN3] = data; break;
	case AUDC3_C: p->AUDC[CHAN3] = data; p->old_raw_inval = 1; break;
	case AUDF4_C: p->AUDF[CHAN4] = data; break;
	case AUDC4_C: p->AUDC[CHAN4] = data; p->old_raw_inval = 1; break;

	case AUDCTL_C:
		if (data == p->AUDCTL)
			return;
		p->AUDCTL = data;
		p->old_raw_inval = 1;
		break;

	case STIMER_C:
		for (int i = 0; i < 4; i++) {
			reset_channel(p, i);
			p->output[i] = 0;
			p->filter_sample[i] = (uint8_t)(i < 2 ? 1 : 0);
		}
		p->old_raw_inval = 1;
		break;

	case SKREST_C:
		p->SKSTAT &= (uint8_t)~(SK_FRAME | SK_OVERRUN | SK_KBERR);
		break;

	case POTGO_C:
		if (p->SKCTL & SK_RESET)
			pokey_potgo(p);
		break;

	case SEROUT_C:
		p->SEROUT = data;
		if (p->SKCTL & SK_RESET)
			p->serout_full = 1;
		break;

	case IRQEN_C:
		if (p->IRQST & ~data)
			p->IRQST &= (uint8_t)(IRQ_SEROC | data);
		p->IRQEN = data;
		if (p->IRQEN & p->IRQST & IRQ_SEROC)
			irq_w(p, 1);
		else if (!(p->IRQEN & p->IRQST))
			irq_w(p, 0);
		break;

	case SKCTL_C: {
		if (data == p->SKCTL)
			return;
		p->SKCTL = data;
		int serout_complete = 0;
		if (!(data & SK_RESET)) {
			write_internal(p, IRQEN_C, 0);
			write_internal(p, SKREST_C, 0);
			p->p9 = 0;
			p->p17 = 0;
			p->p4 = 0;
			p->p5 = 0;
			p->clock_cnt[0] = 0;
			p->clock_cnt[1] = 0;
			p->clock_cnt[2] = 0;
			p->serin_shift = 1;
			p->serout_shift = 1;
			p->serout_full = 0;
			p->SKSTAT &= (uint8_t)~SK_BUSY;
			serout_complete = 1;   // (m_serout_complete_timer->adjust(attotime::zero))
		}
		if (!(data & SK_KEYSCAN)) {
			p->SKSTAT &= (uint8_t)~SK_KEYBD;
			p->kbd_cnt = 0;
			p->kbd_state = 0;
		}
		if ((data & SK_ICLK) == 0)
			p->ser_iclk = 1;
		if ((data & SK_OCLK) == 0)
			p->ser_oclk = 0;
		if ((data & SK_ASYNC) && !(p->SKSTAT & SK_BUSY)) {
			reset_channel(p, CHAN3);
			reset_channel(p, CHAN4);
		}
		p->old_raw_inval = 1;
		if (serout_complete)
			serout_complete_irq(p);
		break;
	}
	}
}

void pokey_write(pokey_t *p, uint8_t offset, uint8_t data)
{
	// (MAME: a scheduler sync at the current time, then write_internal)
	write_internal(p, offset, data);
	p->ev = next_event(p);
}

int pokey_state(pokey_t *p, void *ctx, int load, const char *tag)
{
	const int rc = rbx_state_io(ctx, tag, p, (uint32_t)offsetof(pokey_t, state_end));
	if (load && !rc)
		p->ev = next_event(p);
	return rc;
}
