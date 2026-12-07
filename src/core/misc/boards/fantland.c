/*  Electronic Devices / International Games x86 sprite boards: Fantasy Land, Galaxy Gunners, Born To Fight, Wheels
    Runner. Ported from MAME 0.289 src/mame/edevices/fantland.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    Main CPU: V30 at 8 MHz (fantland), 8088 at 8 MHz (galaxygn), V20 at 8 MHz (borntofi) or 6 MHz (wheelrun); the
    vblank pulses its NMI when enabled (bit 3 of a register). Sound CPU (NMI on a sound latch write): an 8088 at 8 MHz
    with a periodic 8 kHz IRQ feeding a YM2151 (4 MHz) and an 8-bit DAC (fantland); a V20 at 7.9955 MHz with the
    YM2151's (3 MHz) IRQ (galaxygn); an 8088 at 6.144 MHz driving four MSM5205 (8 kHz) by their VCK (borntofi); a Z80 at
    3.5 MHz with a YM3526 (IRQ) and two SN76489A (wheelrun). Video: 0x400 sprites of 16x16 6bpp tiles (no tilemaps),
    their positions from two offset tables, 256 colours xRGB 555. 60 Hz (borntofi 54 Hz), 352x256 (wheelrun 256x224).
    The CPUs run in slices of a frame (the sound CPU after the main one); the sound chips are brought to the sound
    CPU's time on its writes.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/nec/nec.h"
#include "../../cpu/i86/i86.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/msm5205.h"
#include "../../sound/sn76496.h"
#include "../../video/gfxlayout.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SLICES 256

enum { M_FANTLAND, M_GALAXYGN, M_BORNTOFI, M_WHEELRUN };
enum { C_NEC, C_I86, C_Z80 };

typedef struct {
	int kind;
	nec_t *nec;
	i86_t *i86;
	z80 *z;
	uint32_t clock;
	int slice_n, in_run;   // (i86: the running slice's length)
} xcpu;

static int s_m;
static xcpu s_main, s_snd;
static nec_t *s_nec[2];
static i86_t *s_i86[2];
static z80 s_z;
static uint8_t *s_rom, *s_srom, *s_adpcm;
static uint32_t s_rom_size, s_srom_size, s_adpcm_size;
static rbx_gfx s_gfx;
static int s_vis_w, s_vis_h;
static uint32_t s_frame_mhz;
static msm5205_t s_msm[4];
static sn76496_t s_sn[2];
static int32_t *s_mix;
static int s_mix_cap, s_mix_n;
static uint32_t s_rate;
static int s_port[16];

static struct fl_state {
	uint8_t ram[0x8000];
	uint8_t pal[0x1000];
	uint8_t spr[0x3000];
	uint8_t spr2[0x10000];
	uint8_t sram[0x2000];   // (the sound CPU's RAM: 0x2000 fantland / galaxygn, 0x400 borntofi, 0x800 wheelrun)
	uint8_t nmi_enable, latch, dac;
	int32_t z80_irq;
	uint32_t frame;
	int64_t main_cyc, snd_cyc;     // the CPUs' cycles at the frame's start
	int64_t main_t, snd_t;         // and their targets in this frame
	uint64_t main_frac, snd_frac;
	uint64_t snd_clk_done;         // the sound chips' clocks made in this frame (YM / MSM / SN input clocks)
	uint64_t chip_frac;
	uint32_t next_tick;            // (fantland: the 8 kHz IRQ, in sound CPU cycles from the frame's start)
	uint64_t tick_frac;
	// borntofi
	int32_t old_x[2], old_y[2], old_f[2];
	uint8_t input_ret[2];
	int32_t adpcm_playing[4], adpcm_addr[2][4], adpcm_nibble[4];
} *t;

static struct { uint8_t pal[0x200], spr[0x2800], spr2[0x10000]; } *s_snap;

// ---- the CPUs ----
static int64_t xcpu_now(const xcpu *c)
{
	switch (c->kind) {
	case C_NEC: return nec_now(c->nec);
	case C_I86: return c->i86->total + (c->in_run ? (int64_t)(c->slice_n - c->i86->icount - c->i86->stolen) : 0);
	default: return (int64_t)c->z->cyc;
	}
}

static void xcpu_run_until(xcpu *c, int64_t end, int *z80_line)
{
	switch (c->kind) {
	case C_NEC:
		nec_run_until(c->nec, end);
		break;
	case C_I86:
		while (c->i86->total < end) {
			const int64_t n = end - c->i86->total;
			c->slice_n = n > 0x40000000 ? 0x40000000 : (int)n;
			c->in_run = 1;
			i86_execute(c->i86, c->slice_n);
			c->in_run = 0;
		}
		break;
	default:
		if ((int64_t)c->z->cyc < end)
			z80_run(c->z, (unsigned long)end, z80_line, 0);
		break;
	}
}

static void xcpu_nmi_pulse(xcpu *c)
{
	switch (c->kind) {
	case C_NEC:
		nec_set_input(c->nec, NEC_LINE_NMI, 1);
		nec_set_input(c->nec, NEC_LINE_NMI, 0);
		break;
	case C_I86:
		i86_set_nmi(c->i86, 1);
		i86_set_nmi(c->i86, 0);
		break;
	default:
		z80_gen_nmi(c->z);
		break;
	}
}

static void xcpu_irq(xcpu *c, int state)
{
	if (c->kind == C_NEC)
		nec_set_input(c->nec, NEC_LINE_IRQ, state);
	else if (c->kind == C_I86)
		i86_set_irq(c->i86, state);
}

static void xcpu_reset(xcpu *c)
{
	if (c->kind == C_NEC)
		nec_reset(c->nec);
	else if (c->kind == C_I86)
		i86_reset(c->i86);
	else {
		z80_init(c->z);
		c->z->cyc = 0;
	}
}

// ---- sound ----
static void ym_irq(int state)
{
	if (s_m == M_GALAXYGN)
		xcpu_irq(&s_snd, state);
	else
		t->z80_irq = (uint8_t)state;
}

static void adpcm_stop(int v)
{
	msm5205_reset_w(&s_msm[v], 1);
	t->adpcm_playing[v] = 0;
}

static void adpcm_int(int v)   // (borntofi adpcm_int<Voice>)
{
	if (!t->adpcm_playing[v])
		return;
	const int len = (int)s_adpcm_size * 2;
	const int start = t->adpcm_addr[0][v] + t->adpcm_nibble[v];
	const int stop = t->adpcm_addr[1][v];
	if (start >= len) {
		adpcm_stop(v);
		return;
	}
	if (start >= stop)
		adpcm_stop(v);
	else {
		msm5205_data_w(&s_msm[v], (uint8_t)(s_adpcm[start / 2] >> ((start & 1) * 4)));
		t->adpcm_nibble[v]++;
	}
}
static void vck0(void) { adpcm_int(0); }
static void vck1(void) { adpcm_int(1); }
static void vck2(void) { adpcm_int(2); }
static void vck3(void) { adpcm_int(3); }

static uint32_t chip_clock(void)
{
	switch (s_m) {
	case M_FANTLAND: return 4000000;
	case M_GALAXYGN: return 3000000;
	case M_BORNTOFI: return 384000;
	default: return 3500000;
	}
}

// the sound chips up to `clk` of their input clocks in this frame
static void chips_to(uint64_t clk)
{
	if (clk <= t->snd_clk_done)
		return;
	uint32_t n = (uint32_t)(clk - t->snd_clk_done);
	switch (s_m) {
	case M_FANTLAND: {
		const int k0 = s_mix_n;
		s_mix_n += rbx_ym_advance(0, n, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		const int32_t d = ((int32_t)t->dac - 128) * 64;   // (DAC_8BIT_R2R: -1 + 2 * code / 256, 0.25)
		for (int i = k0; i < s_mix_n; i++)
			s_mix[i] += d;
		break;
	}
	case M_GALAXYGN:
		s_mix_n += rbx_ym_advance(0, n, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		break;
	case M_BORNTOFI: {
		// one sample a period of 48 clocks: the four voices (msm3 routed twice, msm4 not at all, as MAME's config)
		uint32_t done = (uint32_t)t->snd_clk_done;
		while (n) {
			const uint32_t to_edge = 48 - done % 48;
			const uint32_t step = n < to_edge ? n : to_edge;
			for (int v = 0; v < 4; v++)
				msm5205_advance(&s_msm[v], step);
			done += step;
			n -= step;
			if (done % 48 == 0 && s_mix_n < s_mix_cap)
				s_mix[s_mix_n++] = msm5205_output(&s_msm[0]) + msm5205_output(&s_msm[1]) + msm5205_output(&s_msm[2]) * 2;
		}
		break;
	}
	default: {
		const int k0 = s_mix_n;
		s_mix_n += rbx_ym_advance(0, n, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		const int m = s_mix_n - k0;
		sn76496_render(&s_sn[0], n, s_mix + k0, m);
		sn76496_render(&s_sn[1], n, s_mix + k0, m);
		break;
	}
	}
	t->snd_clk_done = clk;
}

static void chips_to_snd_now(void)
{
	const int64_t c = xcpu_now(&s_snd) - t->snd_cyc;
	chips_to((uint64_t)(c > 0 ? c : 0) * chip_clock() / s_snd.clock);
}

// ---- the main CPU's memory ----
// s_port: fantland a3000, a3002; galaxygn P1, P2, DSW1, DSW2; wheelrun 53000-53003, WHEEL0, WHEEL1; borntofi below
enum { B_GUN1, B_GUN2, B_TRK1, B_TRK2, B_JOY1, B_JOY2, B_DSW, B_CTRL, B_GY1, B_GX1, B_GY2, B_GX2, B_TY1, B_TX1, B_TY2,
       B_TX2 };
static uint8_t port8(int p, int hi) { return s_port[p] >= 0 ? (uint8_t)(rbx_port_read(s_port[p]) >> (hi ? 8 : 0)) : 0xff; }

static uint8_t borntofi_inputs_r(int offset)
{
	switch (port8(B_CTRL, 0) & 3) {
	case 3: case 1: return port8(offset ? B_GUN2 : B_GUN1, 0);   // (lightgun buttons)
	case 2: return port8(offset ? B_JOY2 : B_JOY1, 0);
	}
	int x = (int)port8(offset ? B_TX2 : B_TX1, 0);
	int y = (int)port8(offset ? B_TY2 : B_TY1, 0);
	const int f = (int)t->frame;
	t->input_ret[offset] = (uint8_t)((t->input_ret[offset] & 0x14) | (port8(offset ? B_TRK2 : B_TRK1, 0) & 0xc3));
	x = (x & 0x7f) - (x & 0x80);
	y = (y & 0x7f) - (y & 0x80);
	uint8_t r = t->input_ret[offset];
	if (t->old_x[offset] > 0) {
		r = (uint8_t)((r ^ 0x04) | ((r & 0x04) << 1));
		t->old_x[offset]--;
	} else if (t->old_x[offset] < 0) {
		r = (uint8_t)((r ^ 0x04) | (((~r) & 0x04) << 1));
		t->old_x[offset]++;
	}
	if (t->old_y[offset] > 0) {
		r = (uint8_t)((r ^ 0x10) | ((r & 0x10) << 1));
		t->old_y[offset]--;
	} else if (t->old_y[offset] < 0) {
		r = (uint8_t)((r ^ 0x10) | (((~r) & 0x10) << 1));
		t->old_y[offset]++;
	}
	t->input_ret[offset] = r;
	if (f - t->old_f[offset] > 0) {
		t->old_x[offset] = x;
		t->old_y[offset] = y;
		t->old_f[offset] = f;
	}
	return r;
}

static uint8_t main_r8(uint32_t a)
{
	a &= 0xfffff;
	if (s_m == M_FANTLAND)
		return a >= 0xa3000 && a <= 0xa3003 ? port8((int)(a >> 1 & 1), (int)(a & 1)) : 0;
	if (a >= 0x53000 && a <= 0x53003) {
		if (s_m != M_BORNTOFI)
			return port8((int)(a & 3), 0);
		if (a < 0x53002)
			return borntofi_inputs_r((int)(a & 1));
		return port8(a == 0x53002 ? B_DSW : B_CTRL, 0);
	}
	if (s_m == M_BORNTOFI && a >= 0x57000 && a <= 0x57003)   // (P1-GUN.Y, P1-GUN.X, P2-GUN.Y, P2-GUN.X)
		return port8(B_GY1 + (int)(a & 3), 0);
	return 0;
}

static void soundlatch_w(uint8_t v)
{
	t->latch = v;
	xcpu_nmi_pulse(&s_snd);
}

static void main_w8(uint32_t a, uint8_t v)
{
	a &= 0xfffff;
	const uint32_t io = s_m == M_FANTLAND ? 0xa3000 : 0x53000;
	if (a == io)
		t->nmi_enable = v;
	else if (a == io + 2)
		soundlatch_w(v);
}

static uint16_t main_nec_r16(uint32_t a) { return (uint16_t)(main_r8(a) | main_r8(a + 1) << 8); }
static void main_nec_w16(uint32_t a, uint16_t v)
{
	main_w8(a, (uint8_t)v);
	main_w8(a + 1, (uint8_t)(v >> 8));
}
static uint8_t main_i86_r(void *ctx, uint32_t a) { (void)ctx; return main_r8(a); }
static void main_i86_w(void *ctx, uint32_t a, uint8_t v) { (void)ctx; main_w8(a, v); }

// ---- the sound CPU's memory and ports ----
static uint8_t snd_r8(uint32_t a)
{
	a &= 0xfffff;
	if (s_m == M_BORNTOFI && a == 0x04000)
		return t->latch;
	return 0;
}

static void snd_w8(uint32_t a, uint8_t v)
{
	a &= 0xfffff;
	if (s_m == M_BORNTOFI && a >= 0x04000 && a <= 0x0401f) {   // (msm5205_w)
		chips_to_snd_now();
		const int voice = (int)((a - 0x04000) / 8), reg = (int)((a - 0x04000) % 8);
		if (reg == 0) {
			if (v == 0x00)
				adpcm_stop(voice);
			else if (v == 0x03) {   // (adpcm_start)
				msm5205_reset_w(&s_msm[voice], 0);
				t->adpcm_playing[voice] = 1;
				t->adpcm_nibble[voice] = 0;
			}
		} else {
			const int shift = (reg - 1) * 4, mask = ~(0xf << shift);
			t->adpcm_addr[0][voice] = (t->adpcm_addr[0][voice] & mask) | (((v & 0xf0) >> 4) << shift);
			t->adpcm_addr[1][voice] = (t->adpcm_addr[1][voice] & mask) | ((v & 0x0f) << shift);
		}
	}
}

static uint8_t snd_in8(uint32_t p)
{
	p &= 0xffff;
	if (p == 0x80)
		return t->latch;
	if (p == 0x100 || p == 0x101) {
		chips_to_snd_now();
		return rbx_ym_read(0, p & 1);
	}
	return 0;
}

static void snd_out8(uint32_t p, uint8_t v)
{
	p &= 0xffff;
	if (p == 0x100 || p == 0x101) {
		chips_to_snd_now();
		rbx_ym_write(0, p & 1, v);
	} else if (p == 0x180 && s_m == M_FANTLAND) {
		chips_to_snd_now();
		t->dac = v;
	}
}

static uint16_t snd_nec_r16(uint32_t a) { return (uint16_t)(snd_r8(a) | snd_r8(a + 1) << 8); }
static void snd_nec_w16(uint32_t a, uint16_t v)
{
	snd_w8(a, (uint8_t)v);
	snd_w8(a + 1, (uint8_t)(v >> 8));
}
static uint16_t snd_nec_in16(uint32_t p) { return (uint16_t)(snd_in8(p) | snd_in8(p + 1) << 8); }
static void snd_nec_out16(uint32_t p, uint16_t v)
{
	snd_out8(p, (uint8_t)v);
	snd_out8(p + 1, (uint8_t)(v >> 8));
}
static uint8_t snd_i86_r(void *ctx, uint32_t a) { (void)ctx; return snd_r8(a); }
static void snd_i86_w(void *ctx, uint32_t a, uint8_t v) { (void)ctx; snd_w8(a, v); }
static uint8_t snd_i86_in(void *ctx, uint16_t p) { (void)ctx; return snd_in8(p); }
static void snd_i86_out(void *ctx, uint16_t p, uint8_t v) { (void)ctx; snd_out8(p, v); }

static int snd_irq_ack_nec(void) { return 0x80 / 4; }   // (audio_vector_r)
static int snd_irq_ack_i86(void *ctx)
{
	(void)ctx;
	if (s_m == M_FANTLAND)   // (the periodic IRQ: HOLD_LINE)
		i86_set_irq(s_i86[1], 0);
	return 0x80 / 4;
}

// wheelrun's Z80
static uint8_t z_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_srom_size ? s_srom[a] : 0xff;
	if (a < 0x8800)
		return t->sram[a & 0x7ff];
	if (a == 0xa000 || a == 0xa001) {
		chips_to_snd_now();
		return rbx_ym_read(0, a & 1);
	}
	if (a == 0xd000)
		return t->latch;
	return 0xff;
}
static void z_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		t->sram[a & 0x7ff] = v;
	else if (a == 0xa000 || a == 0xa001) {
		chips_to_snd_now();
		rbx_ym_write(0, a & 1, v);
	} else if (a == 0xb000 || a == 0xc000) {
		chips_to_snd_now();
		sn76496_write(&s_sn[a == 0xc000], v);
	}
}

// ---- video ----
static void fl_render(void)
{
	for (int i = 0; i < 256; i++) {   // (xRGB_555, little-endian words)
		const unsigned c = (unsigned)(s_snap->pal[2 * i] | s_snap->pal[2 * i + 1] << 8);
		const unsigned r = (c >> 10) & 31, g = (c >> 5) & 31, b = c & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, W = s_vis_w, H = s_vis_h;
	for (int y = 0; y < H; y++)
		memset(bm + y * pitch, 0, (size_t)W * 2);
	const uint8_t *ram = s_snap->spr, *indx = s_snap->spr + 0x2000, *offs = s_snap->spr + 0x2400;
	const uint8_t *ram2 = s_snap->spr2;
	const int special = H < 0x100;
	for (int i = 0; i < 0x400; i++, ram += 8) {
		const int attr = ram[1];
		int x = ram[0], y = ram[4];
		uint32_t code = (uint32_t)(ram[3] + (ram[2] << 8));
		const int color = attr & 3;
		int flipy = (attr >> 4) & 1, flipx = (attr >> 5) & 1;
		y += (attr & 0x40) << 2;
		x += (attr & 0x80) << 1;
		int idx = indx[i] * 4, xoffs, yoffs;
		if (offs[idx + 2] & 0x80) {
			idx = (((offs[idx + 2] << 8) + offs[idx + 3]) & 0x3fff) * 4;
			yoffs = ram2[idx] + (ram2[idx + 1] << 8);
			xoffs = ram2[idx + 2] + (ram2[idx + 3] << 8);
			code += (uint32_t)((yoffs & 0x3e00) >> 9);
			flipy ^= (yoffs >> 14) & 1;
			flipx ^= (yoffs >> 15) & 1;
		} else {
			yoffs = ((offs[idx + 3] & 1) << 8) + offs[idx + 1];
			xoffs = ((offs[idx + 2] & 1) << 8) + offs[idx];
		}
		yoffs = (yoffs & 0xff) - (yoffs & 0x100);
		xoffs &= 0x1ff;
		if (xoffs >= 0x180)
			xoffs -= 0x200;
		y += yoffs;
		x += xoffs;
		if (special && y > 0)
			y &= 0xff;
		y = (y & 0xff) - (y & 0x100);
		x &= 0x1ff;
		if (x >= 0x180)
			x -= 0x200;
		// (transpen pen 0: a tile row at a time)
		code = code < s_gfx.count ? code : code % s_gfx.count;
		if (!s_gfx.used[code] || x <= -16 || x >= W || y <= -16 || y >= H)
			continue;
		const uint8_t *src = s_gfx.pix + (size_t)code * 256;
		const uint16_t cb = (uint16_t)(color * 64);
		const int x0 = x < 0 ? -x : 0, x1 = x + 16 > W ? W - x : 16;
		for (int r = 0; r < 16; r++) {
			const int yy = y + r;
			if (yy < 0 || yy >= H)
				continue;
			const uint8_t *s = src + (flipy ? 15 - r : r) * 16;
			uint16_t *d = bm + yy * pitch + x;
			if (flipx) {
				for (int k = x0; k < x1; k++)
					if (s[15 - k])
						d[k] = (uint16_t)(cb + s[15 - k]);
			} else {
				for (int k = x0; k < x1; k++)
					if (s[k])
						d[k] = (uint16_t)(cb + s[k]);
			}
		}
	}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t->pal, sizeof(s_snap->pal));
	memcpy(s_snap->spr, t->spr, sizeof(s_snap->spr));
	memcpy(s_snap->spr2, t->spr2, sizeof(s_snap->spr2));
	rbx_video_frame_done();
}

// ---- frame ----
static void read_controls(void)
{
	if (s_m != M_WHEELRUN)
		return;
	for (int p = 0; p < 2; p++) {   // (wheelrun_wheel_r)
		int delta = (int)port8(4 + p, 0);
		delta = (delta & 0x7f) - (delta & 0x80) + 4;
		delta = delta > 7 ? 7 : delta < 1 ? 1 : delta;
		if (s_port[p] >= 0)
			rbx_port_custom(s_port[p], 0x70, (uint32_t)delta << 4);
	}
}

static void fl_frame(void)
{
	read_controls();
	rbx_audio.frame_mhz = s_frame_mhz;
	const int64_t mf = rbx_line_cycles(&t->main_frac, s_main.clock, s_frame_mhz, 1);
	const int64_t sf = rbx_line_cycles(&t->snd_frac, s_snd.clock, s_frame_mhz, 1);
	t->snd_clk_done = 0;
	s_mix_n = 0;
	for (int i = 0; i < SLICES; i++) {
		const int64_t me = t->main_cyc + mf * (i + 1) / SLICES, se = t->snd_cyc + sf * (i + 1) / SLICES;
		xcpu_run_until(&s_main, me, NULL);
		if (s_m == M_FANTLAND) {   // (the periodic 8 kHz IRQ, HOLD_LINE)
			while (t->snd_cyc + t->next_tick <= se) {
				xcpu_run_until(&s_snd, t->snd_cyc + t->next_tick, NULL);
				i86_set_irq(s_i86[1], 1);
				t->tick_frac += (uint64_t)s_snd.clock;
				t->next_tick += (uint32_t)(t->tick_frac / 8000);
				t->tick_frac %= 8000;
			}
		}
		xcpu_run_until(&s_snd, se, &t->z80_irq);
		chips_to((uint64_t)(se - t->snd_cyc) * chip_clock() / s_snd.clock);
	}
	t->main_cyc += mf;
	t->snd_cyc += sf;
	if (s_m == M_FANTLAND)
		t->next_tick -= (uint32_t)sf;
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	// vblank (no blanking time): the picture, the NMI when enabled
	capture();
	if (t->nmi_enable & 8)
		xcpu_nmi_pulse(&s_main);
	t->frame++;
}

// ---- init / exit ----
static void map_cpu(xcpu *c, uint32_t start, uint32_t end, const uint8_t *r, uint8_t *w)   // (end exclusive)
{
	if (c->kind == C_NEC)
		nec_map(c->nec, start, end, r, w);
	else if (c->kind == C_I86)
		for (uint32_t a = start; a < end; a += 0x1000) {
			c->i86->rpage[a >> 12] = r ? r + (a - start) : NULL;
			c->i86->wpage[a >> 12] = w ? w + (a - start) : NULL;
		}
}

static void setup_maps(void)
{
	xcpu *m = &s_main, *s = &s_snd;
	map_cpu(m, 0x00000, 0x08000, t->ram, t->ram);
	if (s_m == M_FANTLAND) {
		map_cpu(m, 0x08000, 0x40000, s_rom + 0x08000, NULL);
		map_cpu(m, 0x40000, 0x80000, s_rom, NULL);
		map_cpu(m, 0xa2000, 0xa3000, t->pal, t->pal);
		map_cpu(m, 0xa4000, 0xa7000, t->spr, t->spr);
		map_cpu(m, 0xc0000, 0xd0000, t->spr2, t->spr2);
		map_cpu(m, 0xe0000, 0x100000, s_rom + 0xe0000, NULL);
	} else {
		if (s_m == M_WHEELRUN)
			map_cpu(m, 0x30000, 0x40000, s_rom + 0x30000, NULL);
		else
			map_cpu(m, 0x10000, 0x30000, s_rom + 0x10000, NULL);
		map_cpu(m, 0x52000, 0x53000, t->pal, t->pal);
		map_cpu(m, 0x54000, 0x57000, t->spr, t->spr);
		map_cpu(m, 0x60000, 0x70000, t->spr2, t->spr2);
		map_cpu(m, 0x70000, 0x80000, s_rom + 0x70000, NULL);
		map_cpu(m, 0xf0000, 0x100000, s_rom + 0x70000, NULL);
	}
	if (s_m == M_FANTLAND || s_m == M_GALAXYGN) {
		map_cpu(s, 0x00000, 0x02000, t->sram, t->sram);
		if (s_m == M_FANTLAND)
			map_cpu(s, 0x80000, 0xa0000, s_srom + 0x80000, NULL);
		map_cpu(s, 0xc0000, 0x100000, s_srom + 0xc0000, NULL);
	} else if (s_m == M_BORNTOFI) {
		map_cpu(s, 0x00000, 0x01000, t->sram, t->sram);
		map_cpu(s, 0x08000, 0x10000, s_srom + 0x08000, NULL);
		map_cpu(s, 0xf8000, 0x100000, s_srom + 0x08000, NULL);
	}
}

static void fl_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, sizeof(*t));
	if (s_m != M_BORNTOFI)
		rbx_ym_reset(0);
	for (int v = 0; v < 4; v++) {
		msm5205_reset(&s_msm[v]);
		t->adpcm_playing[v] = 1;
		adpcm_stop(v);
	}
	sn76496_reset(&s_sn[0]);
	sn76496_reset(&s_sn[1]);
	setup_maps();
	xcpu_reset(&s_main);
	xcpu_reset(&s_snd);
	if (s_m == M_WHEELRUN) {
		s_z.read_byte = z_rd;
		s_z.write_byte = z_wr;
	}
	t->main_cyc = xcpu_now(&s_main);
	t->snd_cyc = xcpu_now(&s_snd);
	t->next_tick = s_snd.clock / 8000;
	t->tick_frac = s_snd.clock % 8000;
}

static void fl_exit(void)
{
	rbx_video_wait_idle();
	if (s_m != M_BORNTOFI)
		rbx_ym_exit(0);
	rbx_gfx_free(&s_gfx);
	for (int i = 0; i < 2; i++) {
		free(s_nec[i]);
		free(s_i86[i]);
		s_nec[i] = NULL;
		s_i86[i] = NULL;
	}
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int find_machine(const char *m)
{
	if (!strcmp(m, "fantland")) return M_FANTLAND;
	if (!strcmp(m, "galaxygn")) return M_GALAXYGN;
	if (!strcmp(m, "borntofi")) return M_BORNTOFI;
	if (!strcmp(m, "wheelrun")) return M_WHEELRUN;
	return -1;
}
static int fl_supported(const char *m) { return find_machine(m) >= 0; }

static int setup_cpu(xcpu *c, int idx, int kind, uint32_t clock, int chip)
{
	memset(c, 0, sizeof(*c));
	c->kind = kind;
	c->clock = clock;
	if (kind == C_NEC) {
		s_nec[idx] = (nec_t *)calloc(1, sizeof(nec_t));
		if (!s_nec[idx])
			return -1;
		c->nec = s_nec[idx];
		nec_init(c->nec, chip, NULL);
	} else if (kind == C_I86) {
		s_i86[idx] = (i86_t *)calloc(1, sizeof(i86_t));
		if (!s_i86[idx])
			return -1;
		c->i86 = s_i86[idx];
		i86_init(c->i86);
	} else {
		c->z = &s_z;
		memset(&s_z, 0, sizeof(s_z));
		z80_init(&s_z);
	}
	return 0;
}

static int fl_init(const rbx_game *g)
{
	s_m = find_machine(g->machine);
	uint32_t gs = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	const uint8_t *gfx = rbx_region("gfx1", &gs);
	s_adpcm = s_m == M_BORNTOFI ? rbx_region("adpcm", &s_adpcm_size) : NULL;
	if (s_m < 0 || !s_rom || !s_srom || !gfx || (s_m == M_BORNTOFI && !s_adpcm) ||
	    s_rom_size < (s_m == M_FANTLAND ? 0x100000u : 0x80000u) ||
	    s_srom_size < (s_m == M_WHEELRUN || s_m == M_BORNTOFI ? 0x10000u : 0x100000u)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_vis_w = s_m == M_WHEELRUN ? 256 : 352;
	s_vis_h = s_m == M_WHEELRUN ? 224 : 256;
	s_frame_mhz = s_m == M_BORNTOFI ? 54000 : 60000;
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	int rc = !t || !s_snap;
	switch (s_m) {
	case M_FANTLAND:
		rc |= setup_cpu(&s_main, 0, C_NEC, 8000000, NEC_V30) | setup_cpu(&s_snd, 1, C_I86, 8000000, 0);
		break;
	case M_GALAXYGN:
		rc |= setup_cpu(&s_main, 0, C_I86, 8000000, 0) | setup_cpu(&s_snd, 1, C_NEC, 7995500, NEC_V20);
		break;
	case M_BORNTOFI:
		rc |= setup_cpu(&s_main, 0, C_NEC, 8000000, NEC_V20) | setup_cpu(&s_snd, 1, C_I86, 18432000 / 3, 0);
		break;
	default:
		rc |= setup_cpu(&s_main, 0, C_NEC, 6000000, NEC_V20) | setup_cpu(&s_snd, 1, C_Z80, 3500000, 0);
		break;
	}
	// sprites: 16x16x6 (layout16x16x6: six bits a pixel, packed)
	static const uint32_t planes[6] = { 0, 1, 2, 3, 4, 5 };
	uint32_t xo[16], yo[16];
	for (int i = 0; i < 16; i++) {
		xo[i] = (uint32_t)((i / 4) * 24 + (3 - i % 4) * 6);
		yo[i] = (uint32_t)i * 96;
	}
	const rbx_gfx_layout l = { 16, 16, 6, planes, xo, yo, 16 * 16 * 6 };
	rc = rc || rbx_gfx_decode(&s_gfx, &l, gfx, gs);
	if (!rc) {
		if (s_m == M_BORNTOFI)
			s_rate = 384000 / 48;
		else {
			rbx_ym_config yc;
			memset(&yc, 0, sizeof(yc));
			yc.irq = ym_irq;
			if (s_m == M_WHEELRUN) {
				yc.type = RBX_YM3526;
				yc.clock = 3500000;
				yc.gain[0] = 256;
			} else {
				yc.type = RBX_YM2151;
				yc.clock = chip_clock();
				yc.gain[0] = yc.gain[1] = s_m == M_FANTLAND ? 90 : 256;   // (0.35 / 1.0 each side, one speaker)
			}
			rc = rbx_ym_init(0, &yc);
			s_rate = rc ? 0 : rbx_ym_rate(0);
		}
	}
	if (!rc && s_m == M_WHEELRUN)
		for (int i = 0; i < 2; i++)   // (0.75 each; 3.5 MHz / 8 / 9: the YM3526's rate)
			sn76496_init(&s_sn[i], 3500000, SN76489A_CONFIG, 192, 9, 0);
	if (!rc && s_m == M_BORNTOFI) {
		static void (*const vck[4])(void) = { vck0, vck1, vck2, vck3 };
		for (int v = 0; v < 4; v++)
			msm5205_init(&s_msm[v], 384000, MSM5205_S48_4B, vck[v]);
	}
	s_mix_cap = (int)(s_rate / 50) + 256;
	if (!rc) {
		s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		rc = !s_mix || rbx_audio_setup(s_rate) || rbx_video_setup(s_vis_w, s_vis_h, 256);
	}
	if (rc) {
		rbx_fail("%s: out of memory", g->set);
		fl_exit();
		return -1;
	}
	static const char *const tags[4][16] = {
		{ "a3000", "a3002" },
		{ "P1", "P2", "DSW1", "DSW2" },
		{ "P1_GUN", "P2_GUN", "P1_TRACK", "P2_TRACK", "P1_JOY", "P2_JOY", "DSW", "Controls", "P1-GUN.Y", "P1-GUN.X",
		  "P2-GUN.Y", "P2-GUN.X", "P1-TRK.Y", "P1-TRK.X", "P2-TRK.Y", "P2-TRK.X" },
		{ "53000", "53001", "53002", "53003", "WHEEL0", "WHEEL1" },
	};
	static const int order[4] = { M_FANTLAND, M_GALAXYGN, M_BORNTOFI, M_WHEELRUN };
	for (int k = 0; k < 4; k++)
		if (order[k] == s_m)
			for (int i = 0; i < 16; i++)
				s_port[i] = tags[k][i] ? rbx_port_find(tags[k][i]) : -1;
	setup_maps();
	if (s_main.kind == C_NEC) {
		s_main.nec->read8 = main_r8;
		s_main.nec->read16 = main_nec_r16;
		s_main.nec->write8 = main_w8;
		s_main.nec->write16 = main_nec_w16;
	} else {
		s_main.i86->read = main_i86_r;
		s_main.i86->write = main_i86_w;
	}
	if (s_snd.kind == C_NEC) {
		s_snd.nec->read8 = snd_r8;
		s_snd.nec->read16 = snd_nec_r16;
		s_snd.nec->write8 = snd_w8;
		s_snd.nec->write16 = snd_nec_w16;
		s_snd.nec->in8 = snd_in8;
		s_snd.nec->in16 = snd_nec_in16;
		s_snd.nec->out8 = snd_out8;
		s_snd.nec->out16 = snd_nec_out16;
		s_snd.nec->irq_ack = snd_irq_ack_nec;
	} else if (s_snd.kind == C_I86) {
		s_snd.i86->read = snd_i86_r;
		s_snd.i86->write = snd_i86_w;
		s_snd.i86->in = snd_i86_in;
		s_snd.i86->out = snd_i86_out;
		s_snd.i86->irq_ack = snd_irq_ack_i86;
	}
	fl_reset();
	return 0;
}

static int fl_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	xcpu *c[2] = { &s_main, &s_snd };
	for (int i = 0; i < 2; i++) {
		char tag[8];
		snprintf(tag, sizeof(tag), "cpu%d", i);
		if (c[i]->kind == C_NEC)
			rc |= rbx_state_io(ctx, tag, c[i]->nec, NEC_STATE_SIZE);
		else if (c[i]->kind == C_I86)
			rc |= rbx_state_io(ctx, tag, c[i]->i86, I86_STATE_SIZE);
		else {
			z80 z = s_z;
			rc |= rbx_state_io(ctx, tag, &z, sizeof(z));
			if (!rc && load) {
				z.read_byte = s_z.read_byte;
				z.write_byte = s_z.write_byte;
				z.port_in = s_z.port_in;
				z.port_out = s_z.port_out;
				z.userdata = s_z.userdata;
				z.read_map = s_z.read_map;
				z.op_rom = s_z.op_rom;
				s_z = z;
			}
		}
	}
	rc |= rbx_state_io(ctx, "fl", t, sizeof(*t));
	if (s_m == M_BORNTOFI)
		rc |= rbx_state_io(ctx, "msm", s_msm, sizeof(s_msm));
	else
		rc |= rbx_ym_state(0, ctx, load);
	if (s_m == M_WHEELRUN)
		for (int i = 0; i < 2; i++)
			rc |= rbx_state_io(ctx, i ? "sn1" : "sn0", &s_sn[i], (uint32_t)SN76496_STATE_END);
	if (rc)
		return -1;
	if (load) {
		for (int i = 0; i < 2; i++)
			if (c[i]->kind == C_NEC)
				nec_after_load(c[i]->nec);
		if (s_m == M_BORNTOFI) {
			static void (*const vck[4])(void) = { vck0, vck1, vck2, vck3 };
			for (int v = 0; v < 4; v++)
				s_msm[v].vck = vck[v];
		}
	}
	return 0;
}
static int fl_save(void *ctx) { return fl_state(ctx, 0); }
static int fl_load(void *ctx) { return fl_state(ctx, 1); }

const rbx_driver rbx_drv_fantland = { "Electronic Devices Fantasy Land", fl_init, fl_exit, fl_reset, fl_frame, fl_save,
                                      fl_load, fl_supported, fl_render, NULL };
