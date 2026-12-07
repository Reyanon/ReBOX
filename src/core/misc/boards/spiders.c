/*  Sigma Spiders / Spinner.
    Ported from MAME 0.289 src/mame/sigma/spiders.cpp (BSD-3-Clause, copyright-holders: K.Wilkins), spiders_a.cpp
    (BSD-3-Clause, copyright-holders: Derrick Renaud, Hans Andersson), and the parts of MAME's discrete sound
    (src/devices/sound/disc_*.hxx, BSD-3-Clause, copyright-holders: K.Wilkins, Couriersud, Derrick Renaud, Frank
    Palazzolo), 74123.cpp (BSD-3-Clause, Couriersud) and emu/screen.cpp's VBLANK timing (BSD-3-Clause, Aaron Giles)
    this board uses.
    An MC6809 (2.8 MHz / 4), four 6821 PIAs, an MC6845 (700 kHz character clock) over three 16 KB bit planes, a
    74123 one-shot on the CRTC's display enable feeding PIA 2 CA1 (the FIRQ), a graphics ROM read through PIA 2.
    Sound: an M6802 (3 MHz / 4) behind PIA 4 driving the discrete circuit (web tone counter, noise, the 555 fire,
    explosion, super web and X sounds), here node by node as MAME computes it at 48 kHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6800/m6800.h"
#include "../../cpu/m6809/m6809.h"
#include "../../machine/pia6821.h"
#include "../../video/mc6845.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 700000           // the 6809's E clock = the CRTC's character clock
#define SND_RATE 48000
#define T16 16                  // event times in 1/16 cycles
#define PULSE_74123 1109        // (TTL74123_GROUNDED) 0.45 R C, 22k 0.01u: 99 us = 69.3 cycles
#define RETRIG_74123 25         // (no retrigger closer than C x 220 = 2.2 us)
#define PIA1_PERIOD (CPU_HZ / 25)
#define VIS_W 256
#define VIS_H 224

static uint8_t *s_mrom, *s_arom, *s_gfx;
static uint32_t s_gfx_size;
static int s_port[6];
static m6809_t s_main;
static m6800_t s_audio;

typedef struct {
	double cap, out;
	int ff;
} n555_t;

static struct spiders_state {
	uint8_t ram[0xc000], aram[0x80], nvram[8];
	pia6821_t pia[4];
	mc6845_t crtc;
	uint8_t flip, gfx_mode, gfx_latch, gfx_data;
	uint16_t gfx_addr;
	uint8_t irq[5];               // (the main IRQ's inputs: PIA 1 A/B, PIA 2 B, PIA 3 A/B)
	uint8_t de, ttl_a, q, line_running;
	int64_t next_line, de_off, q_start, q_end, next_pia1;   // (ticks)
	int64_t frame_period, vblank_period, vblank_start, next_vblank, last_vblank;
	int64_t snd_pos;
	// the discrete circuit
	uint8_t web_data, web_mod, fire_en, exp_en, swexp_en, sw_en, x_en;
	int note_c1, note_c2, sq_ff;
	uint32_t lfsr;
	double note_left, lfsr_left, noise, sq_left, sh_last, sh_out;
	double dac40, n42, dac60, rc51, rc63;
	n555_t f44, f61, f70, f72, f73;
	uint8_t state_end;
} *b;   // (calloc: ADR-040)

static struct {
	uint8_t ram[0xc000];
	uint8_t flip, valid, hdisp, max_ras;
	uint16_t start;
	int vis_w, vis_h;
} *s_snap;

static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0; }

// ---- the discrete sound (spiders_discrete) ----
#define DT (1.0 / SND_RATE)
#define V_TTL 3.4
#define CD4066 2.75
typedef struct {
	double r1, r2, c;
	int use_cv, out_cap;
	double t_charge, t_discharge, exp_charge, exp_discharge;
} c555_t;
static c555_t s_c44, s_c61, s_c70, s_c72, s_c73;
static double s_web_step[16], s_exp40, s_exp42, s_exp60, s_exp_rc5, s_web_t, s_lfsr_t, s_sq_on, s_sq_off;

static void c555_init(c555_t *c, double r1, double r2, double cap, int use_cv, int out_cap)
{
	c->r1 = r1;
	c->r2 = r2;
	c->c = cap;
	c->use_cv = use_cv;
	c->out_cap = out_cap;
	c->t_charge = (r1 + r2) * cap;
	c->t_discharge = r2 * cap;
	c->exp_charge = 1.0 - exp(-DT / c->t_charge);
	c->exp_discharge = c->t_discharge > 0 ? 1.0 - exp(-DT / c->t_discharge) : 0;
}

// dsd_555_astbl (5 V, DEFAULT_555_VALUES: charge to 5 V, output high 3.8 V)
static double n555_step(n555_t *n, const c555_t *c, int run, double cv)
{
	if (!run) {
		n->out = 0;
		n->ff = 1;
		n->cap = 0;
		return 0;
	}
	int count_f = 0, count_r = 0, ff = n->ff, update_exp = 0;
	double v_cap = n->cap, v_next = 0, dt = DT, threshold = 5.0 * 2.0 / 3.0, trigger = 5.0 / 3.0;
	if (c->use_cv) {
		if (cv < .25)
			return n->out;
		threshold = cv;
		trigger = cv / 2.0;
		if (v_cap >= threshold) {
			ff = 0;
			count_f++;
		} else if (v_cap <= trigger) {
			ff = 1;
			count_r++;
		}
	}
	do {
		if (ff) {
			const double e = update_exp ? 1.0 - exp(-dt / c->t_charge) : c->exp_charge;
			v_next = v_cap + (5.0 - v_cap) * e;
			dt = 0;
			if (v_next >= threshold) {
				dt = c->t_charge * log(1.0 / (1.0 - ((v_next - threshold) / (5.0 - v_cap))));
				v_next = threshold;
				ff = 0;
				count_f++;
				update_exp = 1;
			}
		} else {
			if (c->r2 != 0) {
				const double e = update_exp ? 1.0 - exp(-dt / c->t_discharge) : c->exp_discharge;
				v_next = v_cap - v_cap * e;
				dt = 0;
			} else
				v_next = trigger;
			if (v_next <= trigger) {
				if (v_next < trigger)
					dt = c->t_discharge * log(1.0 / (1.0 - ((trigger - v_next) / v_cap)));
				v_next = trigger;
				ff = 1;
				count_r++;
				update_exp = 1;
			}
		}
		v_cap = v_next;
	} while (dt);
	n->cap = v_cap;
	double out;
	if (c->out_cap)
		out = v_cap;
	else if (count_f + count_r >= 2)
		out = n->ff ? 0 : 3.8;
	else
		out = ff * 3.8;
	n->ff = ff;
	n->out = out;
	return out;
}

static void disc_init_consts(void)
{
	// the web DAC: 68k 47k 33k 33k from TTL, no bias, no ground, no filter
	static const double rw[4] = { 68000, 47000, 33000, 33000 };
	double g = 0;
	for (int i = 0; i < 4; i++)
		g += 1.0 / rw[i];
	for (int v = 0; v < 16; v++) {
		double s = 0;
		for (int i = 0; i < 4; i++)
			if ((v >> i) & 1)
				s += V_TTL / g / rw[i];
		s_web_step[v] = s;
	}
	s_web_t = 21.0 / 6000000.0;
	s_lfsr_t = 1.0 / 6000.0;
	s_sq_on = s_sq_off = 0.5 / 3750.0;
	s_exp40 = 1.0 - exp(-DT / (2500.0 * 100e-9));                                  // (r_total 2.5k, 100n)
	s_exp60 = 1.0 - exp(-DT / (1.0 / (1.0 / 10000 + 1.0 / 1527.7777777777778 + 1.0 / 10000) * 0.01e-6));
	s_exp42 = 1.0 - exp(-DT / (2200.0 * 47e-6));
	s_exp_rc5 = 1.0 - exp(-DT / (1e6 * 0.47e-6));
	c555_init(&s_c44, 10000, 22000, 100e-9, 1, 0);
	c555_init(&s_c61, 10000, 22000, 22e-9, 1, 0);
	c555_init(&s_c70, 330000, 0, 1e-6, 0, 1);
	c555_init(&s_c72, 100000, 330000, 0.01e-6, 1, 1);
	c555_init(&s_c73, 100000, 470000, 47e-9, 1, 1);
}

static void disc_reset(void)
{
	// LFSR reset: 0, then the first F0 (bit 4 XOR NOT bit 16 = 1) into bit 17; output NOT bit 16
	b->lfsr = 1u << 17;
	b->noise = 1;
	b->sq_ff = 1;
	b->sq_left = 0;
	while (b->sq_left <= 0) {
		b->sq_ff ^= 1;
		b->sq_left += b->sq_ff ? s_sq_on : s_sq_off;
	}
	b->sh_last = -1;
	b->f44.ff = b->f61.ff = b->f70.ff = b->f72.ff = b->f73.ff = 1;
}

static inline double rc_disc5(double *v, double in)   // dst_rcdisc5 (enabled)
{
	double u = in - 0.7;
	if (u < 0)
		u = 0;
	double diff = u - *v;
	if (diff < 0)
		diff *= s_exp_rc5;
	*v += diff;
	return *v;
}

static int32_t disc_step(void)
{
	// web: DISCRETE_NOTE (6 MHz / 21, data .. 255, 0 .. 15) & the mod bits, through the DAC
	{
		const double cycles = (b->note_left + DT) / s_web_t;
		const int inc = (int)cycles;
		b->note_left = (cycles - inc) * s_web_t;
		if (b->web_data != 255)
			for (int i = 0; i < inc; i++)
				if (++b->note_c1 > 255) {
					b->note_c1 = b->web_data;
					if (++b->note_c2 > 15)
						b->note_c2 = 0;
				}
	}
	const double n22 = s_web_step[b->note_c2 & b->web_mod & 15];
	// noise: the 17-bit LFSR at 6 kHz, sampled on the 3.75 kHz square's rising edge
	{
		const double cycles = (b->lfsr_left + DT) / s_lfsr_t;
		const int inc = (int)cycles;
		b->lfsr_left = (cycles - inc) * s_lfsr_t;
		if (inc > 0) {
			uint32_t r = b->lfsr;
			for (int i = 0; i < inc; i++) {
				const uint32_t fb = (r >> 17) & 1;
				r = ((r << 1) & ((1u << 17) - 1)) | fb;
				const uint32_t f0 = (((r >> 4) & 1) ^ (((r >> 16) & 1) ^ 1)) & 1;
				r |= f0 << 17;
			}
			b->lfsr = r;
			b->noise = ((r >> 16) & 1) ? 0 : 1;
		}
	}
	b->sq_left -= DT;
	while (b->sq_left <= 0) {
		b->sq_ff ^= 1;
		b->sq_left += b->sq_ff ? s_sq_on : s_sq_off;
	}
	const double sq = b->sq_ff ? 0.5 : -0.5;
	if (sq > b->sh_last)
		b->sh_out = b->noise;
	b->sh_last = sq;
	const double n32 = b->sh_out;
	// fire
	{
		const double v = n32 >= 1 ? 3.35 : 2.5, d = v - b->dac40;
		if (fabs(d) < 0.000001)
			b->dac40 = v;
		else
			b->dac40 += d * s_exp40;
	}
	b->n42 += (V_TTL * b->fire_en - b->n42) * s_exp42;
	const double n43 = b->dac40 - b->n42 * 2.5 / 24.5;
	const double n44 = n555_step(&b->f44, &s_c44, 1, n43);
	const double n46 = n44 > CD4066 ? (V_TTL - 0.7) * b->fire_en : 0;
	// explosion
	const double n51 = rc_disc5(&b->rc51, V_TTL * b->exp_en);
	const double n53 = V_TTL * n32 > CD4066 ? n51 : 0;
	// super web explosion
	{
		const double v = n32 >= 1 ? 4.227750491159136 : 3.829867674858224, d = v - b->dac60;
		if (fabs(d) < 0.000001)
			b->dac60 = v;
		else
			b->dac60 += d * s_exp60;
	}
	const double n61 = n555_step(&b->f61, &s_c61, 1, b->dac60);
	const double n63 = rc_disc5(&b->rc63, V_TTL * b->swexp_en);
	const double n64 = n61 > CD4066 ? n63 : 0;
	// super web and X (n71 = (57 / 47 = 1) x n70)
	const double n70 = n555_step(&b->f70, &s_c70, 1, -1);
	const double n72 = n555_step(&b->f72, &s_c72, b->sw_en, n70);
	const double n73 = n555_step(&b->f73, &s_c73, b->x_en, n70);
	const double out = (n22 + n46 + n53 + n64 + n72 + n73) * 10000.0;
	return out > 32767 ? 32767 : out < -32768 ? -32768 : (int32_t)out;
}

static void snd_update(int64_t main_cycles)   // the samples up to the given main CPU time
{
	const int64_t target = main_cycles * 12 / 175;   // (48000 / 700000)
	while (b->snd_pos < target) {
		rbx_audio_put(disc_step());
		b->snd_pos++;
	}
}

static void sync_audio(int64_t main_cycles) { m6800_run_until(&s_audio, main_cycles * 15 / 14); }

// ---- the PIAs ----
static void main_irq_update(void)
{
	int s = 0;
	for (int i = 0; i < 5; i++)
		s |= b->irq[i];
	m6809_set_irq(&s_main, s);
}
static void irq_pia1(void *ctx, int s) { (void)ctx; b->irq[0] = (uint8_t)s; main_irq_update(); }
static void irq_pia1b(void *ctx, int s) { (void)ctx; b->irq[1] = (uint8_t)s; main_irq_update(); }
static void irq_pia2b(void *ctx, int s) { (void)ctx; b->irq[2] = (uint8_t)s; main_irq_update(); }
static void irq_pia3(void *ctx, int s) { (void)ctx; b->irq[3] = (uint8_t)s; main_irq_update(); }
static void irq_pia3b(void *ctx, int s) { (void)ctx; b->irq[4] = (uint8_t)s; main_irq_update(); }
static void pia2_irqa(void *ctx, int state) { (void)ctx; m6809_set_firq(&s_main, state); }
static void pia4_irqa(void *ctx, int state) { (void)ctx; m6800_set_irq(&s_audio, state); }
static uint8_t in0_r(void *ctx) { (void)ctx; return port(0); }
static uint8_t in1_r(void *ctx) { (void)ctx; return port(1); }

static uint8_t gfx_rom_r(void *ctx)
{
	(void)ctx;
	if (b->gfx_mode) {
		const uint8_t r = b->gfx_addr < s_gfx_size ? s_gfx[b->gfx_addr] : 0;
		b->gfx_addr++;
		return r;
	}
	const int shift = b->gfx_latch << 2;
	b->gfx_addr = (uint16_t)((b->gfx_addr & ~(0x0f << shift)) | (b->gfx_data << shift));
	return 0;
}
static void gfx_rom_intf_w(void *ctx, uint8_t data)
{
	(void)ctx;
	b->gfx_mode = (data >> 7) & 1;
	b->gfx_latch = (data >> 4) & 3;
	b->gfx_data = ~data & 0x0f;
}
static void flip_w(void *ctx, int state) { (void)ctx; b->flip = (uint8_t)state; }

static void audio_ctrl_w(void *ctx, uint8_t data)
{
	(void)ctx;
	sync_audio(s_main.cycles);
	snd_update(s_main.cycles);
	b->fire_en = (data >> 4) & 1;
	b->exp_en = (data >> 3) & 1;
	b->swexp_en = (data >> 2) & 1;
	b->sw_en = (data >> 1) & 1;
	b->x_en = data & 1;
}
static void audio_command_w(void *ctx, uint8_t data)
{
	(void)ctx;
	sync_audio(s_main.cycles);
	pia6821_porta_w(&b->pia[3], data & 0xf8);
	pia6821_ca1_w(&b->pia[3], (data >> 7) & 1);
}
static void audio_a_w(void *ctx, uint8_t data)
{
	(void)ctx;
	snd_update(s_audio.cycles * 14 / 15);
	b->web_mod = (uint8_t)(1 + (data & 4) * 8 + (data & 2) * 4 + (data & 1) * 2);
}
static void audio_b_w(void *ctx, uint8_t data)
{
	(void)ctx;
	snd_update(s_audio.cycles * 14 / 15);
	b->web_data = data;
}

static void pia_setup(void)
{
	for (int i = 0; i < 4; i++)
		pia6821_config(&b->pia[i]);
	pia6821_t *p = &b->pia[0];
	p->in_a_cb = in0_r;
	p->in_b_cb = in1_r;
	p->irqa_cb = irq_pia1;
	p->irqb_cb = irq_pia1b;
	p = &b->pia[1];
	p->in_a_cb = gfx_rom_r;
	p->out_b_cb = gfx_rom_intf_w;
	p->cb2_cb = flip_w;
	p->irqa_cb = pia2_irqa;
	p->irqb_cb = irq_pia2b;
	p = &b->pia[2];
	p->out_a_cb = audio_ctrl_w;
	p->out_b_cb = audio_command_w;
	p->irqa_cb = irq_pia3;
	p->irqb_cb = irq_pia3b;
	p = &b->pia[3];
	p->out_a_cb = audio_a_w;
	p->out_b_cb = audio_b_w;
	p->irqa_cb = pia4_irqa;
}
// ---- the screen, the CRTC, the 74123 ----
static void screen_configure(int64_t now)
{
	const mc6845_t *c = &b->crtc;
	const int64_t line = (int64_t)(c->htotal + 1) * T16, lines = mc6845_vtotal_lines(c);
	const int vis_h = c->vdisp * mc6845_char_height(c);
	b->frame_period = line * lines;
	b->vblank_period = line * (lines - vis_h);
	if (now - b->vblank_start >= b->frame_period)
		b->next_vblank = now;
	else
		b->next_vblank = b->vblank_start + b->frame_period;
}

static void ttl_a_w(int state, int64_t t)
{
	if (!state && b->ttl_a) {   // (B and CLEAR high: a falling A starts / retriggers the pulse)
		if (b->q) {
			if (t - b->q_start >= RETRIG_74123) {
				b->q_start = t;
				b->q_end = t + PULSE_74123;
			}
		} else {
			b->q = 1;
			b->q_start = t;
			b->q_end = t + PULSE_74123;
			pia6821_ca1_w(&b->pia[1], 1);
		}
	}
	b->ttl_a = (uint8_t)state;
}

static void set_de(int s, int64_t t)
{
	if (s != b->de) {
		b->de = (uint8_t)s;
		ttl_a_w(s, t);
	}
}

static void crtc_line(int64_t t)
{
	mc6845_t *c = &b->crtc;
	const int was = c->line_enable;
	mc6845_line(c);
	if (c->line_enable && !was) {   // (a frame's start: screen().reset_origin())
		b->vblank_start = t - b->vblank_period;
		b->next_vblank = b->vblank_start + b->frame_period;
		if (b->next_vblank <= t)
			b->next_vblank += b->frame_period;
	}
	b->de_off = c->line_enable ? t + (int64_t)c->hdisp * T16 : INT64_MAX;
	b->next_line = t + (int64_t)(c->htotal + 1) * T16;
	set_de(c->line_enable, t);
}

static void crtc_w(uint16_t a, uint8_t v)
{
	if (!(a & 1)) {
		mc6845_address_w(&b->crtc, v);
		return;
	}
	const mc6845_t o = b->crtc;
	mc6845_register_w(&b->crtc, v);
	const mc6845_t *c = &b->crtc;
	const int64_t now = s_main.cycles * T16;
	if (c->valid) {
		if (!o.valid || o.htotal != c->htotal || o.hdisp != c->hdisp || o.vtotal != c->vtotal || o.vadj != c->vadj ||
		    o.vdisp != c->vdisp || o.max_ras != c->max_ras || o.hsync_pos != c->hsync_pos ||
		    o.sync_width != c->sync_width || o.vsync_pos != c->vsync_pos)
			screen_configure(now);
		if (!b->line_running) {
			b->line_running = 1;
			b->next_line = now + (int64_t)(c->htotal + 1) * T16;
		}
	}
	s_main.stop = 1;
}

// ---- the picture ----
static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->ram, b->ram, sizeof(s_snap->ram));
	s_snap->flip = b->flip;
	s_snap->valid = b->crtc.valid;
	s_snap->hdisp = b->crtc.hdisp;
	s_snap->max_ras = b->crtc.max_ras;
	s_snap->start = b->crtc.start_addr;
	s_snap->vis_w = b->crtc.hdisp * 8;
	s_snap->vis_h = b->crtc.vdisp * mc6845_char_height(&b->crtc);
	rbx_video_frame_done();
}

static void sp_render(void)
{
	for (int i = 0; i < 8; i++)   // (RGB_3BIT)
		rbx_video.palette[i] = (uint32_t)((i & 1 ? 0xff0000 : 0) | (i & 2 ? 0x00ff00 : 0) | (i & 4 ? 0x0000ff : 0));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int ch = s_snap->max_ras + 1, vis_h = s_snap->valid ? s_snap->vis_h : 0;
	int vis_w = s_snap->vis_w;
	if (vis_w > VIS_W)
		vis_w = VIS_W;
	const uint16_t fx = s_snap->flip ? 0x3fff : 0;
	uint16_t ma = s_snap->start;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		if (y >= vis_h) {
			memset(d, 0, sizeof(uint16_t) * VIS_W);
			continue;
		}
		const int ra = y % ch;
		uint16_t m = ma;
		int x = 0;
		for (int cx = 0; cx < s_snap->hdisp && x < vis_w; cx++, m++) {
			const uint16_t offs = (uint16_t)((((m << 3) & 0x3f00) | ((ra << 5) & 0x00e0) | (m & 0x001f)) ^ fx);
			uint8_t d1 = s_snap->ram[offs], d2 = s_snap->ram[0x4000 | offs], d3 = s_snap->ram[0x8000 | offs];
			for (int i = 0; i < 8 && x < vis_w; i++, x++) {
				if (s_snap->flip) {
					d[x] = (uint16_t)(((d3 & 0x80) >> 5) | ((d2 & 0x80) >> 6) | ((d1 & 0x80) >> 7));
					d1 <<= 1;
					d2 <<= 1;
					d3 <<= 1;
				} else {
					d[x] = (uint16_t)(((d3 & 1) << 2) | ((d2 & 1) << 1) | (d1 & 1));
					d1 >>= 1;
					d2 >>= 1;
					d3 >>= 1;
				}
			}
		}
		for (; x < VIS_W; x++)
			d[x] = 0;
		if (ra == ch - 1)
			ma = (uint16_t)((ma + s_snap->hdisp) & 0x3fff);
	}
}

// ---- the CPUs ----
static inline int pia_alt(int o) { return ((o << 1) & 2) | ((o >> 1) & 1); }

static uint8_t main_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0xc000)
		return b->ram[a];
	if (a >= 0xc100)
		return s_mrom[a];
	if (a == 0xc001)
		return mc6845_register_r(&b->crtc);
	if (a >= 0xc020 && a < 0xc028)
		return b->nvram[a & 7];
	if (a >= 0xc044 && a < 0xc048)
		return pia6821_read(&b->pia[0], a & 3);
	if (a >= 0xc048 && a < 0xc04c)
		return pia6821_read(&b->pia[1], pia_alt(a & 3));
	if (a >= 0xc050 && a < 0xc054)
		return pia6821_read(&b->pia[2], a & 3);
	if (a == 0xc060)
		return port(2);
	if (a == 0xc080)
		return port(3);
	if (a == 0xc0a0)
		return port(4);
	return 0;
}

static void main_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0xc000)
		b->ram[a] = v;
	else if (a == 0xc000 || a == 0xc001)
		crtc_w(a, v);
	else if (a >= 0xc020 && a < 0xc028)
		b->nvram[a & 7] = v;
	else if (a >= 0xc044 && a < 0xc048)
		pia6821_write(&b->pia[0], a & 3, v);
	else if (a >= 0xc048 && a < 0xc04c)
		pia6821_write(&b->pia[1], pia_alt(a & 3), v);
	else if (a >= 0xc050 && a < 0xc054)
		pia6821_write(&b->pia[2], a & 3, v);
}

static uint8_t audio_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x80)
		return b->aram[a];
	if (a < 0x84)
		return pia6821_read(&b->pia[3], a & 3);
	if (a >= 0xf800)
		return s_arom[a];
	return 0;
}

static void audio_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x80)
		b->aram[a] = v;
	else if (a < 0x84)
		pia6821_write(&b->pia[3], a & 3, v);
}

static void map_cpus(void)
{
	m6809_init(&s_main);
	s_main.read = main_read;
	s_main.write = main_write;
	for (int i = 0; i < 0xc0; i++) {
		s_main.rpage[i] = b->ram + i * 256;
		s_main.wpage[i] = b->ram + i * 256;
	}
	for (int i = 0xc1; i < 0x100; i++)
		s_main.rpage[i] = s_mrom + i * 256;
	m6800_init(&s_audio);
	s_audio.read = audio_read;
	s_audio.write = audio_write;
	for (int i = 0xf8; i < 0x100; i++)
		s_audio.rpage[i] = s_arom + i * 256;
}

static void update_pia_1(void)
{
	const uint8_t in0 = port(0);
	pia6821_ca1_w(&b->pia[0], (in0 >> 1) & 1);
	pia6821_ca2_w(&b->pia[0], in0 & 1);
	pia6821_cb1_w(&b->pia[0], port(5) != 0);
}

// ---- the frame: up to the next VBLANK ----
static void sp_frame(void)
{
	for (;;) {
		int64_t next = b->next_vblank;
		if (b->line_running && b->next_line < next) next = b->next_line;
		if (b->de_off < next) next = b->de_off;
		if (b->q && b->q_end < next) next = b->q_end;
		if (b->next_pia1 < next) next = b->next_pia1;
		const int64_t target = (next + T16 - 1) / T16;
		while (s_main.cycles < target) {
			m6809_run_until(&s_main, target);
			sync_audio(s_main.cycles);
			if (s_main.stop)
				break;
		}
		// the events due by now, in time order
		const int64_t now = s_main.cycles * T16;
		for (;;) {
			int64_t t = INT64_MAX;
			int e = -1;
			if (b->q && b->q_end <= now && b->q_end < t) { t = b->q_end; e = 0; }
			if (b->line_running && b->next_line <= now && b->next_line < t) { t = b->next_line; e = 1; }
			if (b->de_off <= now && b->de_off < t) { t = b->de_off; e = 2; }
			if (b->next_pia1 <= now && b->next_pia1 < t) { t = b->next_pia1; e = 3; }
			if (b->next_vblank <= now && b->next_vblank < t) { t = b->next_vblank; e = 4; }
			if (e < 0)
				break;
			switch (e) {
			case 0:
				b->q = 0;
				pia6821_ca1_w(&b->pia[1], 0);
				break;
			case 1:
				crtc_line(t);
				break;
			case 2:
				b->de_off = INT64_MAX;
				set_de(0, t);
				break;
			case 3:
				b->next_pia1 = t + (int64_t)PIA1_PERIOD * T16;
				update_pia_1();
				break;
			case 4: {
				capture();
				const int64_t len = t - b->last_vblank;
				b->last_vblank = t;
				b->vblank_start = t;
				b->next_vblank = t + b->frame_period;
				snd_update(t / T16);
				rbx_audio.frame_mhz = len > 0 ? (uint32_t)((uint64_t)CPU_HZ * 1000 * T16 / (uint64_t)len) : 60000;
				return;
			}
			}
		}
	}
}

static void sp_reset(void)
{
	rbx_video_wait_idle();
	memset(b, 0, offsetof(struct spiders_state, pia));
	memset(&b->crtc, 0, offsetof(struct spiders_state, state_end) - offsetof(struct spiders_state, crtc));
	pia_setup();
	for (int i = 0; i < 4; i++)
		pia6821_reset(&b->pia[i]);
	pia6821_ca1_w(&b->pia[1], 0);   // (the 74123 reset: Q low)
	// (the discrete device resets after the PIAs: its inputs back to 0 after the PIAs' reset wrote port A 0xff)
	b->web_data = b->web_mod = b->fire_en = b->exp_en = b->swexp_en = b->sw_en = b->x_en = 0;
	mc6845_reset(&b->crtc);
	disc_reset();
	b->ttl_a = 1;
	b->de_off = INT64_MAX;
	b->next_pia1 = (int64_t)PIA1_PERIOD * T16;
	// (the screen as configured: 360 x 276 at 5.6 MHz, VBLANK from line 224; the first VBLANK one frame in)
	b->frame_period = 45LL * 276 * T16;
	b->vblank_period = 45LL * (276 - 224) * T16;
	b->vblank_start = 0;
	b->next_vblank = b->frame_period;
	map_cpus();
	m6809_reset(&s_main);
	m6800_reset(&s_audio);
}

static int sp_supported(const char *machine) { return !strcmp(machine, "spiders"); }

static void sp_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	free(b);
	s_snap = NULL;
	b = NULL;
}

static int sp_init(const rbx_game *g)
{
	uint32_t ms = 0, as = 0;
	s_mrom = rbx_region("maincpu", &ms);
	s_arom = rbx_region("audiocpu", &as);
	s_gfx = rbx_region("gfx1", &s_gfx_size);
	if (!s_mrom || ms < 0x10000 || !s_arom || as < 0x10000 || !s_gfx) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	b = calloc(1, sizeof(*b));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!b || !s_snap || rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 8)) {
		rbx_fail("%s: out of memory", g->set);
		sp_exit();
		return -1;
	}
	disc_init_consts();
	static const char *const names[6] = { "IN0", "IN1", "DSW1", "DSW2", "DSW3", "XHATCH" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(names[i]);
	sp_reset();
	return 0;
}

static int sp_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "main", &s_main, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "audio", &s_audio, M6800_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ram", b->ram, (uint32_t)offsetof(struct spiders_state, pia));
	for (int i = 0; i < 4; i++)
		rc |= rbx_state_io(ctx, "pia", &b->pia[i], PIA6821_STATE_SIZE);
	rc |= rbx_state_io(ctx, "st", &b->crtc,
	                   (uint32_t)(offsetof(struct spiders_state, state_end) - offsetof(struct spiders_state, crtc)));
	return rc ? -1 : 0;
}

static int sp_save(void *ctx) { return sp_state(ctx, 0); }
static int sp_load(void *ctx) { return sp_state(ctx, 1); }

const rbx_driver rbx_drv_spiders = { "Sigma Spiders", sp_init, sp_exit, sp_reset, sp_frame, sp_save, sp_load,
                                     sp_supported, sp_render, NULL };
