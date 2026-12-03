/*  Exidy's 6502 hardware (Side Trak, Targ, Spectar and its bootlegs, Mouse Trap, Venture, Teeter Torture, Pepper II,
    Hard Hat, Fax). Ported from MAME 0.289 src/mame/exidy/exidy.cpp (BSD-3-Clause, copyright-holders: Aaron Giles)
    and src/mame/shared/exidysound.cpp (BSD-3-Clause, copyright-holders: Aaron Giles), with the parts of
    src/devices/machine/mos6530.cpp (the 6532 RIOT; BSD-3-Clause, copyright-holders: Curt Coder), machine/pit8253.cpp
    (BSD-3-Clause, copyright-holders: Brad Oliver, Aaron Giles), sound/hc55516.cpp (the MC3417; BSD-3-Clause,
    copyright-holders: Aaron Giles, Jonathan Gevaryahu) and sound/flt_biquad.cpp (BSD-3-Clause, copyright-holders:
    Derrick Renaud, Couriersud, Jonathan Gevaryahu) the sound board uses.
    A 6502 at 705 kHz: a 32 x 32 character screen (RAM or PROM characters, 1 or 2 bpp), two 16x16 motion objects, an
    8-colour palette from three latches, the vblank IRQ and the collision IRQs (motion object 1 against the characters
    and motion object 2) latched at their beam positions. Sound: Side Trak / Targ / Spectar: a 1-bit DAC, a tone
    generator and four sample channels (MAME's sample set samples/targ.zip, used when present); the others: a sound
    board with a 6502, a 6532 RIOT, a 6821 PIA (wired to the main board's), an 8253 (three square waves) and a 6840
    (three noise / tone channels); Mouse Trap adds a Z80 feeding an MC3417 CVSD.
    This file is part of ReBOX. GPL-2.0-or-later.

    Timing as MAME's: the frame starts at vblank (MAME's screen does), the main CPU at 705562 Hz against the 5.6445 MHz
    pixel clock, the collisions at MAME's time_until_pos. The two 6502s (and the CVSD Z80) are interleaved a line at a
    time, finer than MAME's timeslices: Teeter Torture's attract play drifts from MAME's after ~20 s.
    Not done: the coin counters / LEDs; the 8253's modes are counted per clock (0, 2, 3, the others as 3).
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/pia6821.h"
#include "../../sound/samples.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define CPU_HZ 705562                 // 11.289 MHz / 16 (MAME's clock, whole Hz)
#define PIX_HZ 5644500                // 11.289 MHz / 2
#define LINES 280
#define LINE_PIX 336
#define FPS_MHZ 59997                 // 5.6445 MHz / (336 x 280)
#define SND_CLOCK 894886              // 3.579545 MHz / 4: the sound 6502, the 6532, the 6840
#define PIT_CLOCK 1789773             // 3.579545 MHz / 2: the 8253 and the stream
#define OUT_DIV 40                    // the 1.79 MHz stream averaged by 40: 44744 Hz
#define OUT_RATE (PIT_CLOCK / OUT_DIV)
#define BASE_VOLUME (32767 / 6)
#define CVSD_Z80_CLOCK 1789773
#define CVSD_RATE 15470.0             // 1 / (0.693 x (2.4k + 2 x 20k) x 2200p)

enum { M_SIDETRAC, M_TARG, M_SPECTAR, M_RALLYS, M_PHANTOMA, M_MTRAP, M_VENTURE, M_TEETERT, M_PEPPER2, M_FAX, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "sidetrac:sidetrac", "targ:targ", "spectar:spectar", "rallys:spectar",
	"phantoma:spectar", "mtrap", "venture", "teetert", "pepper2", "fax" };
static int s_m;
static int s_board;                   // the sound board (venture and up)
static uint8_t s_col_mask, s_col_invert, s_2bpp;
static uint8_t *s_rom, *s_gfx, *s_srom, *s_crom, *s_sprom;
static uint32_t s_rom_size, s_gfx_size, s_srom_size, s_crom_size;
static int s_port_dsw, s_port_in0, s_port_int, s_port_in2, s_port_in3, s_port_in4, s_port_dial;
static uint8_t s_spr[64][256];        // the 16x16 1 bpp motion objects (0 / 1)
static int s_nspr;
static m6502_t s_main, s_snd;
static z80 s_cz;
static pia6821_t s_mpia, s_spia;
static int16_t *s_samp[5];
static uint32_t s_samp_len[5];
static int32_t *s_mix;
static int s_mix_n;
#define MIX_CAP 4096
static uint8_t s_fixed_col[3];
static int s_has_fixed_col;

// the 6840 channels (exidy_sound_device)
typedef struct { uint8_t cr, state, leftovers; uint16_t timer; uint32_t clocks; uint16_t counter; } sh6840_t;
// the 8253 counters (counted a clock at a time)
typedef struct { uint8_t ctrl, rw_lsb, mode, wlatch, wmsb, out, loaded, armed; uint16_t count, value; } pitc_t;

static struct ex_state {
	uint8_t ram[0x800], vram[0x400], cram[0x1000];
	uint8_t s1x, s1y, s2x, s2y, spriteno, sprite_enable, color[3];
	uint8_t int_condition, fax_bank;
	int64_t nmi_k;                    // (Teeter Torture: the NMIs made, at k / 600 s)
	int64_t lines;                    // (the lines since power on at this frame's start, vblank)
	int main_irq, line;
	uint8_t last_dial, dial, tone_vol;
	// collisions: the next frame's events (beam position, mask)
	int ncol;
	struct { int64_t t; uint8_t mask, pending; } col[128];   // (t: the main CPU's clock it fires at)
	// Side Trak / Targ / Spectar sound
	uint8_t port1_last, port2_last, tone_freq, tone_active, tone_pointer, dac;
	struct { int idx; uint32_t pos; uint8_t loop, playing; } ch[3];
	uint32_t tone_pos, tone_frac;     // (channel 3: the 32-sample wave, 16.16)
	uint32_t tone_step;
	// the sound board
	uint8_t sram[0x80];
	uint8_t pa_out, pa_ddr, pb_out, pb_ddr, pa_in, pb_in, pa7, pa7_dir, ie_timer, irq_timer, ie_edge, irq_edge;
	uint8_t timershift, timer_spinning;
	int64_t timer_end, timeout;
	sh6840_t sh[3];
	int16_t sh_vol[3];
	uint8_t sh_msb, sh_lsb, sfxctrl, lfsr_oldxor;
	uint32_t lfsr[4];
	uint32_t sh_clock_count;
	pitc_t pit[3];
	uint8_t pit_out;
	int64_t stream_tick;              // the stream's 1.79 MHz ticks made (sound CPU cycles x 2)
	int32_t acc;
	int acc_n;
	int snd_irq_pia, snd_irq_riot;
	// Mouse Trap's CVSD
	uint8_t cvsd_data, cvsd_clk, cvsd_bit, cvsd_last_clk, cz_reset;
	uint8_t cvsd_shift;
	double cvsd_syl, cvsd_int, cvsd_next, cvsd_curr;
	uint32_t cvsd_samples;
	double cvsd_phase;
	double bq[2][3];                  // the two biquad filters' w0 w1 w2
	uint64_t frac_m, frac_s, frac_z;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x400], cram[0x1000];
	uint8_t s1x, s1y, s2x, s2y, spriteno, sprite_enable, color[3];
} *s_snap;
static uint8_t *s_bg;                 // the background for the collisions (256 x 256 pens)
static uint8_t *s_rbg;                // the background render draws

// ---- the biquad filters (opamp_mfb_lowpass_setup(10k, 3.9k, 18k, 20n, 2.2n), at OUT_RATE) ----
static double s_bqc[5];   // b0 b1 b2 a1 a2

static void bq_setup(void)
{
	const double r1 = 10e3, r2 = 3.9e3, r3 = 18e3, c1 = 20e-9, c2 = 2.2e-9;
	const double gain = -r3 / r1;
	const double fc = 1.0 / (2 * M_PI * sqrt(r2 * r3 * c1 * c2));
	const double q = sqrt(r2 * r3 * c1 * c2) / ((r3 * c2) + (r2 * c2) + ((r2 * c2) * -gain));
	const double K = tan(M_PI * fc / OUT_RATE), K2 = K * K, KQ = K / q;
	const double normal = 1.0 / (1.0 + KQ + K2);
	s_bqc[0] = K2 * normal * gain;
	s_bqc[1] = 2.0 * K2 * normal * gain;
	s_bqc[2] = K2 * normal * gain;
	s_bqc[3] = 2.0 * (K2 - 1.0) * normal;
	s_bqc[4] = (1.0 - KQ + K2) * normal;
}
static double bq_step(double *w, double in)
{
	w[2] = w[1];
	w[1] = w[0];
	w[0] = -s_bqc[3] * w[1] - s_bqc[4] * w[2] + in;
	return s_bqc[0] * w[0] + s_bqc[1] * w[1] + s_bqc[2] * w[2];
}

// ---- the 6840 (exidy_sound_device) ----
static void sh6840_apply_clock(sh6840_t *t, int clocks)
{
	if (t->cr & 0x04) {   // dual 8-bit
		uint8_t lo = (uint8_t)t->counter, hi = (uint8_t)(t->counter >> 8);
		while (clocks > lo) {
			clocks -= lo + 1;
			lo = (uint8_t)t->timer;
			if (!hi--) {
				t->state = 0;
				lo = (uint8_t)t->timer;
				hi = (uint8_t)(t->timer >> 8);
			} else if (!hi) {
				t->state = 1;
				t->clocks++;
			}
		}
		lo = (uint8_t)(lo - clocks);
		t->counter = (uint16_t)(hi << 8 | lo);
	} else {
		while (clocks > t->counter) {
			clocks -= t->counter + 1;
			t->state ^= 1;
			t->clocks += t->state;
			t->counter = t->timer;
		}
		t->counter = (uint16_t)(t->counter - clocks);
	}
}

static int sh6840_noise(int clocks)
{
	int n = 0;
	for (int i = 0; i < clocks; i++) {
		const uint32_t newxor = (b.lfsr[3] ^ b.lfsr[2]) >> 31;
		b.lfsr[3] = b.lfsr[3] << 1 | b.lfsr[2] >> 31;
		b.lfsr[2] = b.lfsr[2] << 1 | b.lfsr[1] >> 31;
		b.lfsr[1] = b.lfsr[1] << 1 | b.lfsr[0] >> 31;
		b.lfsr[0] = b.lfsr[0] << 1 | (newxor ^ b.lfsr_oldxor);
		b.lfsr_oldxor = (uint8_t)newxor;
		if ((b.lfsr[2] & 0x03) == 0x01)
			n++;
	}
	return n;
}

// ---- the 8253, a clock at a time ----
static void pit_clock(pitc_t *c)
{
	if (!c->armed)
		return;
	if (c->loaded) {   // (the count goes in on the next clock)
		c->value = c->count;
		c->loaded = 0;
		if (c->mode == 0)
			c->out = 0;
		return;
	}
	const uint32_t n = c->count ? c->count : 0x10000;
	switch (c->mode) {
	case 0:
		if (c->value == 1 && !c->out)
			c->out = 1;
		c->value--;
		break;
	case 2:
		if (c->value <= 1) { c->value = (uint16_t)n; c->out = 1; }
		else { c->value--; if (c->value == 1) c->out = 0; }
		break;
	default: {   // 3: square wave (two counts a clock, the output turned at 0)
		uint32_t v = c->value ? c->value : 0x10000;
		const uint32_t step = (v == n && (n & 1)) ? (c->out ? 1 : 3) : 2;
		if (v <= step) {
			c->out ^= 1;
			c->value = (uint16_t)n;
		} else
			c->value = (uint16_t)(v - step);
		break;
	}
	}
}

static void pit_write(int offset, uint8_t data)
{
	if (offset == 3) {
		const int ch = data >> 6;
		if (ch == 3)
			return;
		pitc_t *c = &b.pit[ch];
		if (!(data & 0x30))
			return;   // (counter latch: no /RD on this board)
		c->ctrl = data;
		c->rw_lsb = (data >> 4) & 3;
		c->mode = (data >> 1) & 7;
		if (c->mode > 5) c->mode &= 3;
		c->wmsb = 0;
		c->armed = 0;
		c->out = c->mode == 0 ? 0 : 1;
		return;
	}
	pitc_t *c = &b.pit[offset];
	switch (c->rw_lsb) {
	case 1: c->count = data; break;
	case 2: c->count = (uint16_t)(data << 8); break;
	default:
		if (!c->wmsb) { c->wlatch = data; c->wmsb = 1; return; }
		c->count = (uint16_t)(data << 8 | c->wlatch);
		c->wmsb = 0;
		break;
	}
	c->loaded = 1;
	c->armed = 1;
}

// ---- the sound board stream: run to the sound CPU's time ----
static void cvsd_tick_out(void);
static void stream_to(int64_t tick)
{
	if (!s_board)
		return;
	while (b.stream_tick < tick) {
		b.stream_tick++;
		int32_t sample = 0;
		const int noisy = ((b.sh[0].cr & b.sh[1].cr & b.sh[2].cr & 0x02) == 0);
		b.sh_clock_count += 1u << 23;   // (6840 clocks per sample: 0.5 in 8.24)
		const int clocks = (int)(b.sh_clock_count >> 24);
		b.sh_clock_count &= (1u << 24) - 1;
		if (!(b.sh[0].cr & 0x01)) {
			int nc = 0;
			if (noisy && !(b.sfxctrl & 0x01))
				nc = sh6840_noise(clocks);
			sh6840_t *t = &b.sh[0];
			const uint32_t c0 = t->clocks;
			sh6840_apply_clock(t, (t->cr & 0x02) ? clocks : nc);
			if (t->state && !(b.sfxctrl & 0x02) && (t->cr & 0x80))
				sample += b.sh_vol[0];
			if (noisy && (b.sfxctrl & 0x01))
				nc = sh6840_noise((int)(t->clocks - c0));
			t = &b.sh[1];
			sh6840_apply_clock(t, (t->cr & 0x02) ? clocks : nc);
			if (t->state && (t->cr & 0x80))
				sample += b.sh_vol[1];
			t = &b.sh[2];
			int c2 = (t->cr & 0x02) ? clocks : nc;
			if (t->cr & 0x01) {
				c2 += t->leftovers;
				t->leftovers = (uint8_t)(c2 % 8);
				c2 /= 8;
			}
			sh6840_apply_clock(t, c2);
			if (t->state && (t->cr & 0x80))
				sample += b.sh_vol[2];
		}
		for (int i = 0; i < 3; i++) {   // (generate_music_sample)
			pit_clock(&b.pit[i]);
			if (b.pit[i].armed && b.pit[i].out)
				sample += BASE_VOLUME;
		}
		b.acc += sample;
		if (++b.acc_n == OUT_DIV) {
			int32_t v = b.acc / OUT_DIV / 2;   // (0.50 to the speaker)
			b.acc = 0;
			b.acc_n = 0;
			if (s_m == M_MTRAP) {
				cvsd_tick_out();
				const double f = bq_step(b.bq[1], bq_step(b.bq[0], b.cvsd_curr * 0.3086));
				v += (int32_t)(f * 32768.0);
			}
			if (s_mix_n < MIX_CAP)
				s_mix[s_mix_n++] = v;
		}
	}
}
static void stream_sync(void) { stream_to(s_snd.cycles * 2); }

// ---- the MC3417 (Mouse Trap) ----
#define CVSD_FMIN 0.0416
#define CVSD_FMAX 1.0954
static double s_cv_charge, s_cv_decay, s_cv_leak;
static void cvsd_process(int bit)
{
	b.cvsd_shift = (uint8_t)(b.cvsd_shift << 1 | (bit ? 1 : 0));
	if (!bit) b.cvsd_int += b.cvsd_syl;
	else b.cvsd_int -= b.cvsd_syl;
	b.cvsd_int *= s_cv_leak;
	if ((b.cvsd_shift & 7) == 0 || (b.cvsd_shift & 7) == 7) {
		b.cvsd_syl = CVSD_FMAX - (CVSD_FMAX - b.cvsd_syl) * s_cv_charge;
		if (b.cvsd_syl > CVSD_FMAX) b.cvsd_syl = CVSD_FMAX;
	} else {
		b.cvsd_syl *= s_cv_decay;
		if (b.cvsd_syl < CVSD_FMIN) b.cvsd_syl = CVSD_FMIN;
	}
	b.cvsd_next = b.cvsd_int * (10000.0 / 32768.0);
	b.cvsd_samples = 0;
}
static void cvsd_clock_w(int state)
{
	if (state != b.cvsd_last_clk && !state)   // (the falling edge)
		cvsd_process(b.cvsd_bit);
	if (state != b.cvsd_last_clk)
		b.cvsd_samples = 0;
	b.cvsd_last_clk = (uint8_t)state;
}
static void cvsd_tick_out(void)   // an output sample: the interpolated value; silence after 1/32 s without a clock
{
	b.cvsd_samples += 4;   // (MAME counts its 192 kHz samples)
	if (b.cvsd_samples > 192000 / 32) {
		b.cvsd_samples = 192000;
		b.cvsd_next = 0;
	}
	b.cvsd_curr = b.cvsd_next;
}

// ---- the 6532 RIOT ----
static void riot_update_irq(void)
{
	b.snd_irq_riot = (b.ie_timer && b.irq_timer) || (b.ie_edge && b.irq_edge);
	m6502_set_irq(&s_snd, b.snd_irq_riot || b.snd_irq_pia);
}
static void riot_timer_check(void)   // the timer's expiry (timer_end) up to now
{
	const int64_t now = s_snd.cycles;
	while (b.timer_end <= now) {
		if (!b.timer_spinning) {
			b.timeout = b.timer_end;
			b.irq_timer = 1;
			riot_update_irq();
		}
		b.timer_spinning = 1;
		b.timer_end += 256;
	}
}
static void riot_timer_start(uint8_t data)
{
	b.timer_spinning = 0;
	b.timer_end = s_snd.cycles + 1 + ((int64_t)data << b.timershift);
}
static uint8_t riot_get_timer(void)
{
	riot_timer_check();
	const int shift = b.timer_spinning ? 0 : b.timershift;
	return (uint8_t)((b.timer_end - s_snd.cycles) >> shift);
}
static void cvsd_data_w(uint8_t data);
static void riot_update_pa(void)
{
	const uint8_t data = (uint8_t)((b.pa_out & b.pa_ddr) | (b.pa_ddr ^ 0xff));
	if (s_m == M_MTRAP)
		cvsd_data_w(data);
}
static void riot_edge(void)
{
	const uint8_t data = (uint8_t)((b.pa_out & b.pa_ddr) | (b.pa_in & ~b.pa_ddr));
	const int state = (data >> 7) & 1;
	if ((b.pa7 ^ state) && !(b.pa7_dir ^ state) && !b.irq_edge) {
		b.irq_edge = 1;
		riot_update_irq();
	}
	b.pa7 = (uint8_t)state;
}
static uint8_t riot_io_r(int o)
{
	switch (o & 0x1f) {
	case 0x00: case 0x08: case 0x10: case 0x18: return (uint8_t)((b.pa_out & b.pa_ddr) | (b.pa_in & ~b.pa_ddr));
	case 0x01: case 0x09: case 0x11: case 0x19: return b.pa_ddr;
	case 0x02: case 0x0a: case 0x12: case 0x1a: return (uint8_t)((b.pb_out & b.pb_ddr) | (b.pb_in & ~b.pb_ddr));
	case 0x03: case 0x0b: case 0x13: case 0x1b: return b.pb_ddr;
	}
	if (o & 1) {   // irq_r (0x05 mirror 0x1a)
		const uint8_t d = (uint8_t)((b.irq_timer ? 0x80 : 0) | (b.irq_edge ? 0x40 : 0));
		if (b.irq_edge) {
			b.irq_edge = 0;
			riot_update_irq();
		}
		return d;
	}
	{   // timer_r (0x04 / 0x0c mirror 0x12)
		const int ie = (o >> 3) & 1;
		const uint8_t d = riot_get_timer();
		if (b.timeout < s_snd.cycles - 0) {   // (not the very clock the IRQ was raised)
			b.irq_timer = 0;
			if (b.timer_spinning)
				riot_timer_start(d);
		}
		b.ie_timer = (uint8_t)ie;
		riot_update_irq();
		return d;
	}
}
static void riot_io_w(int o, uint8_t v)
{
	if (!(o & 4)) {
		switch (o & 3) {
		case 0: b.pa_out = v; riot_update_pa(); riot_edge(); break;
		case 1: b.pa_ddr = v; riot_update_pa(); riot_edge(); break;
		case 2: b.pb_out = v; break;
		case 3: b.pb_ddr = v; break;
		}
		return;
	}
	if (o & 0x10) {   // timer_w (0x14-0x17 off, 0x1c-0x1f on)
		static const uint8_t ts[4] = { 0, 3, 6, 10 };
		riot_timer_check();
		b.timershift = ts[o & 3];
		riot_timer_start(v);
		b.irq_timer = 0;
		b.ie_timer = (uint8_t)((o >> 3) & 1);
		riot_update_irq();
	} else {          // edge_w (0x04-0x07 mirror 0x08)
		b.pa7_dir = o & 1;
		b.ie_edge = (o >> 1) & 1;
		riot_update_irq();
	}
}

// ---- the sound board CPU ----
static uint8_t snd_r(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (a < 0x0800) return b.sram[a & 0x7f];
	if (a < 0x1000) { riot_timer_check(); return riot_io_r(a & 0x1f); }
	if (a < 0x1800) return pia6821_read(&s_spia, a & 3);
	if (a < 0x2800) return 0;
	if (a < 0x3000) {   // sh6840_r
		stream_sync();
		const int o = a & 7;
		if (o == 2 || o == 4 || o == 6) {
			const sh6840_t *t = &b.sh[(o >> 1) - 1];
			b.sh_lsb = (uint8_t)t->counter;
			return (uint8_t)(t->counter >> 8);
		}
		return o == 0 || o == 1 ? 0 : b.sh_lsb;
	}
	if (a >= 0x5800) return s_srom[a];
	return 0;
}
static void snd_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	a &= 0x7fff;
	if (a < 0x0800) { b.sram[a & 0x7f] = v; return; }
	if (a < 0x1000) { riot_timer_check(); riot_io_w(a & 0x1f, v); return; }
	if (a < 0x1800) { pia6821_write(&s_spia, a & 3, v); return; }
	if (a < 0x2000) { stream_sync(); pit_write(a & 3, v); return; }
	if (a < 0x2800) return;   // (filter_w: logged in MAME)
	if (a < 0x3000) {         // sh6840_w
		stream_sync();
		const int o = a & 7;
		switch (o) {
		case 0:
			if (b.sh[1].cr & 0x01) b.sh[0].cr = v;
			else b.sh[2].cr = v;
			break;
		case 1: b.sh[1].cr = v; break;
		case 2: case 4: case 6: b.sh_msb = v; break;
		default: {
			const int ch = (o - 3) / 2;
			b.sh[ch].timer = (uint16_t)(b.sh_msb << 8 | v);
			if (!(b.sh[ch].cr & 0x10))
				b.sh[ch].counter = b.sh[ch].timer;
			break;
		}
		}
		return;
	}
	if (a < 0x3800) {   // sfxctrl_w
		stream_sync();
		const int o = a & 3;
		if (!o) b.sfxctrl = v;
		else b.sh_vol[o - 1] = (int16_t)(((v & 7) * BASE_VOLUME) / 7);
	}
}

// the PIAs, wired to each other (main PA -> sound PB, main PB -> sound PA, CA2 -> CB1, CB2 -> CA1)
static void mpia_pa(void *c, uint8_t d) { (void)c; pia6821_portb_w(&s_spia, d); }
static void mpia_pb(void *c, uint8_t d) { (void)c; pia6821_porta_w(&s_spia, d); }
static void mpia_ca2(void *c, int s) { (void)c; pia6821_cb1_w(&s_spia, s); }
static void mpia_cb2(void *c, int s) { (void)c; pia6821_ca1_w(&s_spia, s); }
static void spia_pa(void *c, uint8_t d) { (void)c; pia6821_portb_w(&s_mpia, d); }
static void spia_pb(void *c, uint8_t d) { (void)c; pia6821_porta_w(&s_mpia, d); }
static void spia_ca2(void *c, int s) { (void)c; pia6821_cb1_w(&s_mpia, s); }
static void spia_cb2(void *c, int s) { (void)c; pia6821_ca1_w(&s_mpia, s); }
static void spia_irqa(void *c, int s) { (void)c; b.snd_irq_pia = s; m6502_set_irq(&s_snd, b.snd_irq_riot || b.snd_irq_pia); }

// ---- Mouse Trap's CVSD Z80 ----
static uint8_t cz_r(void *u, uint16_t a) { (void)u; return s_crom[a & 0x3fff]; }
static void cz_w(void *u, uint16_t a, uint8_t v) { (void)u; (void)a; (void)v; }
static uint8_t cz_in(z80 *z, uint8_t p);
static void cz_out(z80 *z, uint8_t p, uint8_t v);
static void cz_setup(void)   // (a reset: the registers, the clock count kept)
{
	const unsigned long cyc = s_cz.cyc;
	z80_init(&s_cz);
	s_cz.cyc = cyc;
	s_cz.read_byte = cz_r;
	s_cz.write_byte = cz_w;
	s_cz.port_in = cz_in;
	s_cz.port_out = cz_out;
	s_cz.userdata = NULL;
}
static void cvsd_data_w(uint8_t data)
{
	b.cvsd_data = data;
	const int reset = !(data & 0x10);
	if (reset && !b.cz_reset)
		cz_setup();
	b.cz_reset = (uint8_t)reset;
}
static uint8_t cz_in(z80 *z, uint8_t p)
{
	(void)z;
	uint8_t r = 0xff;
	if (!(p & 0x80)) {
		const uint8_t d = b.cvsd_data;   // bitswap(d, 3, 0, 2, 1)
		r = (uint8_t)((r & 0xf0) | ((d >> 3) & 1) << 3 | (d & 1) << 2 | ((d >> 2) & 1) << 1 | ((d >> 1) & 1));
	}
	if (!(p & 0x40))
		r = (uint8_t)((r & 0x7f) | b.cvsd_clk << 7);
	return r;
}
static void cz_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (!(p & 0x10)) { stream_sync(); b.cvsd_bit = v & 1; }
	if (!(p & 0x20)) b.pb_in = (uint8_t)((b.pb_in & ~1) | (v & 1));
}

// ---- the main CPU ----
static void teetert_input(void)   // teetert_input_r: a step of the dial a read (0x40 moved, 0x04 the direction)
{
	int r = 0;
	if (b.dial != b.last_dial) {
		r = 0x40;
		if (((b.dial - b.last_dial) & 0xff) < 0x80) { r |= 0x04; b.last_dial++; }
		else b.last_dial--;
	}
	rbx_port_custom(s_port_in0, 0x44, (uint32_t)r);
}

static void latch_condition(int collision)
{
	collision ^= s_col_invert;
	rbx_port_custom(s_port_int, 0x80, b.line >= 256 ? 0x80 : 0);   // (the vblank line)
	if (s_m != M_SIDETRAC) {   // the coin bits (intsource_coins_r, spectar_coins_r, rallys_coin1_r)
		const uint32_t dsw = rbx_port_read(s_port_dsw), in0 = rbx_port_read(s_port_in0);
		if (s_m == M_RALLYS || s_m == M_PHANTOMA)
			rbx_port_custom(s_port_int, 0x40, (in0 & 0x80) ? 0x40 : 0);
		else if (s_m == M_TARG || s_m == M_SPECTAR)
			rbx_port_custom(s_port_int, 0x60, (in0 & 0x80 ? 0 : 0x40) | (dsw & 1 ? 0 : 0x20));
		else
			rbx_port_custom(s_port_int, 0x60, (in0 & 0x80 ? 0 : 0x40) | (dsw & 1 ? 0x20 : 0));
	}
	uint8_t v = (uint8_t)rbx_port_read(s_port_int);
	b.int_condition = (uint8_t)((v & ~0x1c) | (collision & s_col_mask));
}

static uint8_t main_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x0400 || (s_m == M_FAX && a < 0x0800)) return b.ram[a];
	if (s_m >= M_MTRAP) {
		if (a >= 0x8000) return s_rom[a];
	} else {
		if (a >= 0x0800 && a < 0x4000) return s_rom[a];
		if (s_m == M_PHANTOMA && a >= 0xf800) return s_rom[a];
		if (a >= 0xff00) return s_rom[0x3f00 + (a & 0xff)];
	}
	if (s_m == M_FAX) {
		if (a == 0x1a00) return (uint8_t)rbx_port_read(s_port_in4);
		if (a == 0x1c00) return (uint8_t)rbx_port_read(s_port_in3);
		if (a >= 0x2000 && a < 0x4000) {
			const uint32_t o = 0x10000u + (uint32_t)(b.fax_bank & 0x1f) * 0x2000u + (a - 0x2000);
			return o < s_rom_size ? s_rom[o] : 0xff;
		}
	}
	if (a >= 0x4000 && a < 0x4800) return b.vram[a & 0x3ff];
	if (a >= 0x4800 && a < 0x5000) {
		if (s_m == M_SIDETRAC) return s_rom[a];
		if (s_m >= M_PEPPER2) return 0;
		return b.cram[a - 0x4800];
	}
	if (s_m >= M_PEPPER2 && a >= 0x6000 && a < 0x7000) return b.cram[a - 0x6000];
	if (a >= 0x5100 && a < 0x5200) {
		switch (a & 3) {
		case 0: return (uint8_t)rbx_port_read(s_port_dsw);
		case 1:
			if (s_m == M_TEETERT)
				teetert_input();
			return (uint8_t)rbx_port_read(s_port_in0);
		case 3:   // (exidy_interrupt_r)
			b.main_irq = 0;
			m6502_set_irq(&s_main, 0);
			return b.int_condition;
		}
		return 0;
	}
	if (s_board && a >= 0x5200 && a < 0x5210) return pia6821_read(&s_mpia, a & 3);
	if (a == 0x5213) return (uint8_t)rbx_port_read(s_port_in2);
	return 0;
}

static void tone_adjust(uint8_t freq);
static void spectar_audio_1_w(uint8_t data);

static void main_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x0400 || (s_m == M_FAX && a < 0x0800)) { b.ram[a] = v; return; }
	if (a >= 0x4000 && a < 0x4800) { b.vram[a & 0x3ff] = v; return; }
	if (a >= 0x4800 && a < 0x5000) {
		if (s_m != M_SIDETRAC && s_m < M_PEPPER2) b.cram[a - 0x4800] = v;
		return;
	}
	if (s_m >= M_PEPPER2 && a >= 0x6000 && a < 0x7000) { b.cram[a - 0x6000] = v; return; }
	if (s_m == M_FAX && a == 0x2000) { b.fax_bank = v & 0x1f; return; }
	if (s_m == M_RALLYS || s_m == M_PHANTOMA) {
		if (a == 0x5000) { b.s1x = v; return; }
		if (a == 0x5001) { b.s1y = v; return; }
		if (a == 0x5300) { b.s2x = v; return; }
		if (a == 0x5301) { b.s2y = v; return; }
	} else if (a >= 0x5000 && a < 0x5100) {
		switch ((a >> 6) & 3) {
		case 0: b.s1x = v; break;
		case 1: b.s1y = v; break;
		case 2: b.s2x = v; break;
		default: b.s2y = v; break;
		}
		return;
	}
	if (a >= 0x5100 && a < 0x5200) {
		if ((a & 3) == 0) b.spriteno = v;
		else if ((a & 3) == 1) b.sprite_enable = v;
		return;
	}
	if (s_board && a >= 0x5200 && a < 0x5210) {
		stream_to((int64_t)s_snd.cycles * 2);
		pia6821_write(&s_mpia, a & 3, v);
		return;
	}
	if (!s_board && (a == 0x5200 || a == 0x5201)) {
		if (a == 0x5200) {
			if (s_m == M_TARG && (b.port1_last & 0x80) && !(v & 0x80))
				b.tone_pointer = 0;
			spectar_audio_1_w(v);
		} else if (s_m == M_TARG) {
			if ((v & 1) && !(b.port2_last & 1)) {
				b.tone_pointer = (b.tone_pointer + 1) & 0x0f;
				if (s_sprom)
					tone_adjust(s_sprom[((v & 0x02) << 3) | b.tone_pointer]);
			}
			b.port2_last = v;
		} else
			tone_adjust(v);
		return;
	}
	if (a >= 0x5210 && a <= 0x5212) { b.color[a - 0x5210] = v; return; }
}

// ---- Side Trak / Targ / Spectar sound ----
static const int16_t s_sine[32] = {
	0x0f0f, 0x0f0f, 0x0f0f, 0x0606, 0x0606, 0x0909, 0x0909, 0x0606,
	0x0606, 0x0909, 0x0606, 0x0d0d, 0x0f0f, 0x0f0f, 0x0d0d, 0x0000,
	-0x191a, -0x2122, -0x1e1f, -0x191a, -0x1314, -0x191a, -0x1819, -0x1819,
	-0x1819, -0x1314, -0x1314, -0x1314, -0x1819, -0x1e1f, -0x1e1f, -0x1819
};
static int s_max_freq;

static void tone_adjust(uint8_t freq)
{
	b.tone_freq = freq;
	if (freq == 0xff || freq == 0x00)
		b.tone_vol = 0;
	else {   // (set_frequency(max_freq / (0xff - freq)): samples a second of the 32-sample wave)
		b.tone_step = (uint32_t)((double)s_max_freq / (0xff - freq) * 65536.0 / OUT_RATE);
		b.tone_vol = b.tone_active;
	}
}
static void samp_start(int ch, int idx, int loop)
{
	if (!s_samp[idx])
		return;
	b.ch[ch].idx = idx;
	b.ch[ch].pos = 0;
	b.ch[ch].loop = (uint8_t)loop;
	b.ch[ch].playing = 1;
}
#define RISING(d, bit) (((d) & (bit)) && !(b.port1_last & (bit)))
#define FALLING(d, bit) (!((d) & (bit)) && (b.port1_last & (bit)))
static void spectar_audio_1_w(uint8_t data)
{
	if ((b.port1_last ^ data) & 1)
		b.dac = data & 1;
	if (FALLING(data, 0x02) && !b.ch[0].playing)
		samp_start(0, 1, 0);
	if (RISING(data, 0x02))
		samp_start(0, 1, 0);
	if (RISING(data, 0x20))
		samp_start(1, (data & 0x40) ? 0 : 2, 0);
	if (data & 0x10)
		b.ch[2].playing = 0;
	else if ((data & 0x08) != (b.port1_last & 0x08))
		samp_start(2, (data & 0x08) ? 3 : 4, 1);
	if (FALLING(data, 0x80)) {
		b.tone_active = 0;
		tone_adjust(b.tone_freq);
	}
	if (RISING(data, 0x80))
		b.tone_active = 1;
	b.port1_last = data;
}

static void targ_sound_line(int n)
{
	for (int i = 0; i < n && s_mix_n < MIX_CAP; i++) {
		int32_t s = b.dac ? (int32_t)(32767 * 0.99) : 0;
		int32_t sm = 0;
		for (int c = 0; c < 3; c++)
			if (b.ch[c].playing) {
				const int idx = b.ch[c].idx;
				sm += s_samp[idx][b.ch[c].pos];
				if (++b.ch[c].pos >= s_samp_len[idx]) {
					if (b.ch[c].loop) b.ch[c].pos = 0;
					else b.ch[c].playing = 0;
				}
			}
		if (b.tone_vol)
			sm += s_sine[(b.tone_pos >> 16) & 31];
		b.tone_pos += b.tone_step;
		s += sm / 4;   // (the samples at 0.25)
		s_mix[s_mix_n++] = s;
	}
}

// ---- video ----
static void decode_sprites(void)
{
	s_nspr = (int)(s_gfx_size / 32);
	if (s_nspr > 64) s_nspr = 64;
	for (int t = 0; t < s_nspr; t++)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				const uint8_t byte = s_gfx[t * 32 + (x >> 3) * 16 + y];
				s_spr[t][y * 16 + x] = (byte >> (7 - (x & 7))) & 1;
			}
}
static inline const uint8_t *spr_tile(int code) { return s_spr[s_nspr ? code % s_nspr : 0]; }

static void draw_background(const uint8_t *vram, const uint8_t *cram, uint8_t *bg)
{
	for (int offs = 0; offs < 0x400; offs++) {
		const uint8_t code = vram[offs];
		const int y0 = (offs >> 5) << 3, x0 = (offs & 31) << 3;
		int p1, p2 = 0;
		if (s_2bpp) { p1 = 4 + ((code >> 6) & 2); p2 = 5 + ((code >> 6) & 2); }
		else p1 = 4 + ((code >> 6) & 3);
		for (int cy = 0; cy < 8; cy++) {
			uint8_t *d = bg + (y0 + cy) * 256 + x0;
			if (s_2bpp) {
				uint8_t d1 = cram[(code << 3) | cy], d2 = cram[0x800 | (code << 3) | cy];
				for (int i = 0; i < 8; i++, d1 <<= 1, d2 <<= 1)
					d[i] = (d1 & 0x80) ? (uint8_t)((d2 & 0x80) ? p2 : p1) : 0;
			} else {
				uint8_t d1 = cram[(code << 3) | cy];
				for (int i = 0; i < 8; i++, d1 <<= 1)
					d[i] = (d1 & 0x80) ? (uint8_t)p1 : 0;
			}
		}
	}
}

static int sprite1_enabled(uint8_t en) { return !(en & 0x80) || (en & 0x10) || s_col_mask == 0; }

static void ex_render(void)
{
	const uint8_t *c = s_snap->color;
	static const int which[8] = { 0, 7, 0, 6, 4, 3, 2, 1 };
	for (int i = 0; i < 8; i++) {
		const int w = which[i];
		rbx_video.palette[i] = (uint32_t)(((c[2] >> w) & 1) ? 0xff0000 : 0) | (((c[1] >> w) & 1) ? 0xff00 : 0) |
		                       (((c[0] >> w) & 1) ? 0xff : 0);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	uint8_t *bg = s_rbg;
	const uint8_t *cram = s_m == M_SIDETRAC ? s_rom + 0x4800 : s_snap->cram;
	draw_background(s_snap->vram, cram, bg);
	for (int y = 0; y < 256; y++)
		for (int x = 0; x < 256; x++)
			bm[y * pitch + x] = bg[y * 256 + x];
	const uint8_t en = s_snap->sprite_enable;
	for (int k = 0; k < 2; k++) {   // sprite 2, then sprite 1
		int sx, sy, code, pen;
		if (!k) {
			code = ((s_snap->spriteno >> 4) & 0x0f) + 32 + 16 * ((en & 0x40) != 0);
			sx = 236 - s_snap->s2x - 4;
			sy = 244 - s_snap->s2y - 4;
			pen = 3;
		} else {
			if (!sprite1_enabled(en))
				continue;
			code = (s_snap->spriteno & 0x0f) + 16 * ((en & 0x20) != 0);
			sx = 236 - s_snap->s1x - 4;
			sy = 244 - s_snap->s1y - 4;
			if (sy < 0) sy = 0;
			pen = 1;
		}
		const uint8_t *t = spr_tile(code);
		for (int yy = 0; yy < 16; yy++) {
			const int y = sy + yy;
			if (y < 0 || y > 255) continue;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx;
				if (x >= 0 && x <= 255 && t[yy * 16 + xx])
					bm[y * pitch + x] = (uint16_t)pen;
			}
		}
	}
}

// check_collision (at vblank start, vb: its clock): the events from this frame's picture, timed as MAME's
// time_until_pos(x, y) (the x as the line, the y as the position in it; measured from vblank, 24 lines before line 0)
static int64_t s_vb;   // (vblank start, in pixels since power on)
// the main CPU's clock at a time in pixels (the first clock at or after it, as MAME's CPU reaches a timer)
static inline int64_t pix_clk(int64_t px) { return (px * CPU_HZ + PIX_HZ - 1) / PIX_HZ; }
static void col_add(int vpos, int hpos, uint8_t mask)
{
	vpos += LINES - 256;
	vpos %= LINES;   // (C's remainder, as MAME's)
	const int64_t frame = (int64_t)LINES * LINE_PIX;
	int64_t target = (int64_t)vpos * LINE_PIX + hpos;
	if (target <= 0)   // (the screen update is at vblank start: within half a pixel of it, the next frame)
		target += frame;
	while (target <= 0)
		target += frame;
	b.col[b.ncol].t = pix_clk(s_vb + target);
	b.col[b.ncol].mask = mask;
	b.col[b.ncol].pending = 1;
	b.ncol++;
}
static void check_collision(void)
{
	b.ncol = 0;
	if (!s_col_mask)
		return;
	const uint8_t en = b.sprite_enable;
	const int set1 = (en & 0x20) != 0, set2 = (en & 0x40) != 0;
	const int s1 = sprite1_enabled(en);
	const int o1x = 236 - b.s1x - 4, o1y = 244 - b.s1y - 4, o2x = 236 - b.s2x - 4, o2y = 244 - b.s2y - 4;
	const uint8_t *t1 = spr_tile((b.spriteno & 0x0f) + 16 * set1);
	const uint8_t *t2 = spr_tile(((b.spriteno >> 4) & 0x0f) + 32 + 16 * set2);
	draw_background(b.vram, s_m == M_SIDETRAC ? s_rom + 0x4800 : b.cram, s_bg);
	for (int sy = 0; sy < 16; sy++)
		for (int sx = 0; sx < 16; sx++) {
			if (s1 && t1[sy * 16 + sx]) {
				uint8_t m = 0;
				const int bx = o1x + sx, by = o1y + sy;
				if (bx >= 0 && bx < 256 && by >= 0 && by < 256 && s_bg[by * 256 + bx])
					m |= 0x04;
				const int cx = sx - (o2x - o1x), cy = sy - (o2y - o1y);   // (sprite 2 clipped to sprite 1's square)
				if (cx >= 0 && cx < 16 && cy >= 0 && cy < 16 && t2[cy * 16 + cx])
					m |= 0x10;
				if ((m & s_col_mask) && b.ncol < 128)
					col_add(o1x + sx, o1y + sy, m);
			}
			if (t2[sy * 16 + sx]) {
				const int bx = o2x + sx, by = o2y + sy;
				if (bx >= 0 && bx < 256 && by >= 0 && by < 256 && s_bg[by * 256 + bx] && (s_col_mask & 0x08) && b.ncol < 128)
					col_add(o2x + sx, o2y + sy, 0x08);
			}
		}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	s_snap->s1x = b.s1x; s_snap->s1y = b.s1y; s_snap->s2x = b.s2x; s_snap->s2y = b.s2y;
	s_snap->spriteno = b.spriteno;
	s_snap->sprite_enable = b.sprite_enable;
	memcpy(s_snap->color, b.color, 3);
	rbx_video_frame_done();
}

// ---- frame ----
static void run_main_to(int64_t t)
{
	if (s_main.cycles < t)
		m6502_run_until(&s_main, t);
}

static void run_sound(int cyc)
{
	if (!s_board)
		return;
	const int64_t end = s_snd.cycles + cyc;
	while (s_snd.cycles < end) {
		riot_timer_check();
		int64_t stop = end;
		if (b.timer_end < stop && b.timer_end > s_snd.cycles)
			stop = b.timer_end;
		m6502_run_until(&s_snd, stop);
	}
	riot_timer_check();
	if (s_m == M_MTRAP) {   // the CVSD Z80 and its clock (a timer at 2 x 15470 Hz toggling it)
		const int zc = rbx_line_cycles(&b.frac_z, CVSD_Z80_CLOCK, FPS_MHZ, LINES);
		const int64_t t0 = (int64_t)s_cz.cyc;
		for (int k = 0; k < 4; k++) {
			const unsigned long zend = (unsigned long)(t0 + (int64_t)zc * (k + 1) / 4);
			b.cvsd_phase += CVSD_RATE * 2.0 / FPS_MHZ * 1000.0 / LINES / 4;
			while (b.cvsd_phase >= 1.0) {
				b.cvsd_phase -= 1.0;
				b.cvsd_clk ^= 1;
				cvsd_clock_w(b.cvsd_clk);
			}
			if (b.cz_reset)
				s_cz.cyc = zend;
			else {
				int line = 0;
				z80_run(&s_cz, zend, &line, 0);
			}
		}
	}
	stream_sync();
}

static void ex_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	if (s_m == M_TEETERT)   // (the DIAL port, PORT_REVERSE)
		b.dial = (uint8_t)(b.dial - rbx_dial(1, 6, 1));
	// a frame from vblank start to the next (MAME's screen starts there: its first vblank is a frame after power on),
	// lines 256-279 then 0-255, at MAME's clocks
	for (int i = 0; i < LINES; i++) {
		b.line = (i + 256) % LINES;
		const int64_t lend = pix_clk((b.lines + i + 1) * LINE_PIX);
		for (;;) {   // (nmi_line_pulse at 600 Hz, from 1/600 s)
			if (s_m != M_TEETERT)
				break;
			const int64_t t = ((b.nmi_k + 1) * CPU_HZ + 599) / 600;
			if (t >= lend)
				break;
			run_main_to(t);
			m6502_set_nmi(&s_main, 1);
			m6502_set_nmi(&s_main, 0);
			b.nmi_k++;
		}
		// the collision IRQs of this line, at their positions
		for (;;) {
			int next = -1;
			for (int i = 0; i < b.ncol; i++)
				if (b.col[i].pending && b.col[i].t < lend && (next < 0 || b.col[i].t < b.col[next].t))
					next = i;
			if (next < 0)
				break;
			run_main_to(b.col[next].t);
			latch_condition(b.col[next].mask);
			b.main_irq = 1;
			m6502_set_irq(&s_main, 1);
			b.col[next].pending = 0;
		}
		run_main_to(lend);
		run_sound(rbx_line_cycles(&b.frac_s, SND_CLOCK, FPS_MHZ, LINES));
		if (!s_board)
			targ_sound_line(rbx_line_cycles(&b.frac_z, OUT_RATE, FPS_MHZ, LINES));
	}
	b.lines += LINES;
	// vblank: the screen update (the picture, check_collision), then exidy_vblank_interrupt
	b.line = 256;
	vblank_capture();
	s_vb = b.lines * LINE_PIX;
	check_collision();
	latch_condition(0);
	b.int_condition &= ~0x80;
	b.main_irq = 1;
	m6502_set_irq(&s_main, 1);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void ex_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	if (s_has_fixed_col)
		memcpy(b.color, s_fixed_col, 3);
	m6502_init(&s_main, M6502_NMOS);
	s_main.read = main_r;
	s_main.write = main_w;
	s_main.ctx = NULL;
	m6502_reset(&s_main);
	if (s_board) {
		m6502_init(&s_snd, M6502_NMOS);
		s_snd.read = snd_r;
		s_snd.write = snd_w;
		s_snd.ctx = NULL;
		m6502_reset(&s_snd);
		pia6821_config(&s_mpia);
		s_mpia.out_a_cb = mpia_pa; s_mpia.out_b_cb = mpia_pb; s_mpia.ca2_cb = mpia_ca2; s_mpia.cb2_cb = mpia_cb2;
		pia6821_config(&s_spia);
		s_spia.out_a_cb = spia_pa; s_spia.out_b_cb = spia_pb; s_spia.ca2_cb = spia_ca2; s_spia.cb2_cb = spia_cb2;
		s_spia.irqa_cb = spia_irqa;
		pia6821_reset(&s_mpia);
		pia6821_reset(&s_spia);
		// the RIOT (device_start / device_reset), the 6840's LFSR
		b.pa_in = b.pb_in = 0xff;
		b.pa7 = 1;
		b.timershift = 10;
		b.timer_end = 256 << 10;
		for (int i = 0; i < 4; i++)
			b.lfsr[i] = 0xffffffff;
		if (s_m == M_MTRAP) {
			s_cz.cyc = 0;
			cz_setup();
			b.cz_reset = 1;
			b.cvsd_syl = 0;
		}
		riot_update_pa();
	} else   // (init_tonegen: the wave looping at max_freq, volume 0)
		b.tone_step = (uint32_t)((double)s_max_freq * 65536.0 / OUT_RATE);
	s_mix_n = 0;
}

static int ex_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

static void ex_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 5; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_mix); s_mix = NULL;
	free(s_snap); s_snap = NULL;
	free(s_bg); s_bg = NULL;
	free(s_rbg); s_rbg = NULL;
}

static int ex_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	s_board = s_m >= M_MTRAP;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx1", &s_gfx_size);
	if (!s_rom || s_rom_size < 0x10000 || !s_gfx) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	switch (s_m) {   // exidy_video_config(collision mask, invert, 2 bpp)
	case M_MTRAP: s_col_mask = 0x14; s_col_invert = 0x00; s_2bpp = 0; break;
	case M_VENTURE: s_col_mask = 0x04; s_col_invert = 0x04; s_2bpp = 0; break;
	case M_TEETERT: s_col_mask = 0x0c; s_col_invert = 0x0c; s_2bpp = 0; break;
	case M_PEPPER2: s_col_mask = 0x14; s_col_invert = 0x04; s_2bpp = 1; break;
	case M_FAX: s_col_mask = 0x04; s_col_invert = 0x04; s_2bpp = 1; break;
	default: s_col_mask = 0x00; s_col_invert = 0x00; s_2bpp = 0; break;
	}
	s_has_fixed_col = 1;
	switch (s_m) {
	case M_SIDETRAC: s_fixed_col[2] = 0xf8; s_fixed_col[1] = 0xdc; s_fixed_col[0] = 0xb8; break;
	case M_TARG: s_fixed_col[2] = 0x54; s_fixed_col[1] = 0xee; s_fixed_col[0] = 0x6b; break;
	case M_SPECTAR: case M_RALLYS: case M_PHANTOMA:
		s_fixed_col[2] = 0xda; s_fixed_col[1] = 0xee; s_fixed_col[0] = 0x61; break;
	default: s_has_fixed_col = 0; break;
	}
	decode_sprites();
	s_mix = calloc(MIX_CAP, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_bg = calloc(1, 256 * 256);
	s_rbg = calloc(1, 256 * 256);
	if (!s_mix || !s_snap || !s_bg || !s_rbg)
		goto oom;
	if (s_board) {
		s_srom = rbx_region("soundbd:audiocpu", &s_srom_size);
		if (!s_srom || s_srom_size < 0x8000)
			goto missing;
		if (s_m == M_MTRAP) {
			s_crom = rbx_region("soundbd:cvsdcpu", &s_crom_size);
			if (!s_crom || s_crom_size < 0x4000)
				goto missing;
			s_cv_charge = pow(exp(-1.0), 1.0 / (0.004 * 16000.0));
			s_cv_decay = pow(exp(-1.0), 1.0 / (0.004 * 16000.0));
			s_cv_leak = pow(exp(-1.0), 1.0 / (0.001 * 16000.0));
			bq_setup();
		}
	} else {
		uint32_t ps = 0;
		s_sprom = s_m == M_TARG ? rbx_region_opt("targ", &ps) : NULL;
		s_max_freq = s_m == M_TARG ? 125000 : 525000;
		static const char *const names[5] = { "expl", "shot", "sexpl", "spslow", "spfast" };
		rbx_zip *z = rbx_samples_open("targ");
		for (int i = 0; i < 5; i++)
			s_samp[i] = rbx_sample_load(z, names[i], OUT_RATE, &s_samp_len[i]);
		if (z)
			rbx_zip_close(z);
	}
	s_port_dsw = rbx_port_find("DSW");
	s_port_in0 = rbx_port_find("IN0");
	s_port_int = rbx_port_find("INTSOURCE");
	s_port_in2 = rbx_port_find("IN2");
	s_port_in3 = rbx_port_find("IN3");
	s_port_in4 = rbx_port_find("IN4");
	s_port_dial = rbx_port_find("DIAL");
	if (rbx_audio_setup(OUT_RATE) || rbx_video_setup(256, 256, 8))
		goto oom;
	ex_reset();
	return 0;
missing:
	rbx_fail("%s: ROM regions missing", g->set);
	ex_exit();
	return -1;
oom:
	rbx_fail("%s: out of memory", g->set);
	ex_exit();
	return -1;
}

static int ex_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "ex", &b, (uint32_t)offsetof(struct ex_state, state_end));
	m6502_t c = s_main;
	rc |= rbx_state_io(ctx, "main", &c, (uint32_t)offsetof(m6502_t, rpage));
	if (!rc && load)
		memcpy(&s_main, &c, offsetof(m6502_t, rpage));
	if (s_board) {
		c = s_snd;
		rc |= rbx_state_io(ctx, "snd", &c, (uint32_t)offsetof(m6502_t, rpage));
		if (!rc && load)
			memcpy(&s_snd, &c, offsetof(m6502_t, rpage));
		rc |= rbx_state_io(ctx, "mpia", &s_mpia, PIA6821_STATE_SIZE);
		rc |= rbx_state_io(ctx, "spia", &s_spia, PIA6821_STATE_SIZE);
		if (s_m == M_MTRAP) {
			z80 z = s_cz;
			rc |= rbx_state_io(ctx, "cz", &z, sizeof(z));
			if (!rc && load) {
				z.read_byte = cz_r; z.write_byte = cz_w; z.port_in = cz_in; z.port_out = cz_out; z.userdata = NULL;
				s_cz = z;
			}
		}
	}
	return rc ? -1 : 0;
}

static int ex_save(void *ctx) { return ex_state(ctx, 0); }
static int ex_load(void *ctx) { return ex_state(ctx, 1); }

const rbx_driver rbx_drv_exidy = { "Exidy 6502", ex_init, ex_exit, ex_reset, ex_frame, ex_save, ex_load, ex_supported,
                                   ex_render, NULL };
