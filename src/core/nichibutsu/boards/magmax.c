/*  Nichibutsu Mag Max hardware. Ported from MAME 0.289 src/mame/nichibutsu/magmax.cpp (BSD-3-Clause,
    copyright-holders: Takahiro Nogi; additional tweaking by Jarek Burczynski).
    A 68000 at 8 MHz (IRQ 1 asserted at vblank, cleared by a write); the background is made line by line from the
    "user1" scroll / control ROMs and two PROMs (the road surface bends with the scroll ROM, the lower half has
    priority over the sprites where its pens are 0xc-0xf), 64 16x16 sprites through a lookup PROM (indirect colour
    0x1f transparent), a 32x32 text layer of 8x8 tiles. Sound: a Z80 at 2.5 MHz (IRQ while the sound latch is
    pending), three AY-3-8910 at 1.25 MHz whose nine channels go to four op-amp low passes; AY 0 port A halves the
    gain of each. Screen: 60 Hz, 256 x 256, 256x224 visible.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define VBLANK_LINE 240
#define CPU_CLOCK 8000000
#define Z80_CLOCK 2500000
#define AY_CLOCK 1250000
#define AY_DIV 5                         // (native samples, clock / 8, averaged into one: 31250 Hz)
#define SND_RATE (AY_CLOCK / 8 / AY_DIV)
#define NPENS 0x210

typedef struct { float b0, b1, b2, a1, a2, w1, w2; } biquad;

// ---- configuration ----
static uint8_t *s_rom, *s_zrom, *s_user1, *s_user2, *s_prom;
static uint32_t s_rom_size, s_zrom_size, s_user1_size;
static rbx_gfx s_gch, s_gspr;
static uint32_t s_pal[NPENS + 0x20];
static uint8_t s_sprtrans[16 * 16];   // (the sprite pens whose indirect colour is 0x1f)
static uint32_t s_prom_tab[256];
static int s_port[4];
static uint16_t s_cover[4];
static z80 s_snd;
static const uint8_t *s_zmap[256];
static ay8910_t s_ay[3];
static float *s_mix;
static int s_mix_n, s_mix_cap;

// ---- state ----
static struct {
	uint16_t ram[0x1000 / 2];
	uint16_t vram[0x800 / 2];
	uint16_t spr[0x200 / 2];
	uint16_t vreg, scroll_x, scroll_y;
	uint8_t zram[0x800];
	uint8_t latch, pending, ls74_clr, ls74_q, gain_control;
	int irq_line;
	float out_gain[4];
	uint64_t cpu_frac, z_frac, ay_frac;
	int cpu_debt;
	unsigned long z_end;
	int32_t acc[4];
	int acc_n;
	biquad filt[4];
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint16_t vram[0x400], spr[0x100];
	uint16_t vreg, scroll_x, scroll_y;
	uint16_t over[VIS_H][256];   // (render scratch: the background over the sprites, 0 = none)
} *s_snap;

// ---- sound ----
static void biquad_set(biquad *f, double b0, double b1, double b2, double a1, double a2)
{
	f->b0 = (float)b0;
	f->b1 = (float)b1;
	f->b2 = (float)b2;
	f->a1 = (float)a1;
	f->a2 = (float)a2;
}
static void biquad_sk_lowpass(biquad *f, double r1, double r2, double c1, double c2, double rate)
{	// flt_biquad opamp_sk_lowpass_setup with unity gain (r3 open, r4 shorted)
	const double fc = 1.0 / (2 * M_PI * sqrt(r1 * r2 * c1 * c2));
	const double q = sqrt(r1 * r2 * c1 * c2) / (c2 * (r1 + r2));
	const double k = tan(M_PI * fc / rate), norm = 1.0 / (1.0 + k / q + k * k);
	biquad_set(f, k * k * norm, 2 * k * k * norm, k * k * norm, 2.0 * (k * k - 1.0) * norm, (1.0 - k / q + k * k) * norm);
}
static void biquad_mfb_lowpass1(biquad *f, double r1, double r3, double c2, double rate)
{	// opamp_mfb_lowpass_setup with r2 = c1 = 0: LOWPASS1P, gain -r3 / r1
	const double fc = 1.0 / (2 * M_PI * r3 * c2), gain = -r3 / r1;
	const double a = exp(-2.0 * M_PI * fc / rate);
	biquad_set(f, (1.0 - a) * gain, 0, 0, -a, 0);
}
static inline float biquad_step(biquad *f, float x)
{	// (MAME's direct form II)
	const float w0 = -f->a1 * f->w1 - f->a2 * f->w2 + x;
	const float y = f->b0 * w0 + f->b1 * f->w1 + f->b2 * f->w2;
	f->w2 = f->w1;
	f->w1 = w0;
	return y;
}

static void porta_w(void *u, uint8_t data)   // ay8910_porta_0_w: the post amplifiers' gains
{
	(void)u;
	if (t->gain_control == (data & 0x0f))
		return;
	t->gain_control = data & 0x0f;
	static const double mix_r[4] = { 1000.0, 2200.0, 10000.0, 10000.0 };
	for (int i = 0; i < 4; i++)
		t->out_gain[i] = (float)((-1.0 * (((t->gain_control & (1 << i)) ? 10000.0 : 5000.0) / mix_r[i])) / 16.545454);
}
static void portb_w(void *u, uint8_t data)   // ay8910_portb_0_w: the LS74's CLR
{
	(void)u;
	t->ls74_clr = data & 1;
	t->ls74_q &= t->ls74_clr;
}

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	a &= 0x7fff;
	if (a < 0x4000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0x6000) {   // (acknowledge_r)
		t->pending = 0;
		return 0xff;
	}
	return t->zram[a & 0x7ff];
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	a &= 0x7fff;
	if (a >= 0x4000 && a < 0x6000)
		t->pending = 0;
	else if (a >= 0x6000)
		t->zram[a & 0x7ff] = v;
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 6) return (uint8_t)((t->latch << 1) | t->ls74_q);
	return 0xff;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port < 6) ay8910_write(&s_ay[port >> 1], port & 1, v);
}

static void sound_line(void)
{
	const int cs = rbx_line_cycles(&t->z_frac, Z80_CLOCK, FRAME_MHZ, LINES);
	t->z_end += (unsigned long)cs;
	t->irq_line = t->pending;
	while ((long)(s_snd.cyc - t->z_end) < 0) {
		z80_run(&s_snd, t->z_end, &t->irq_line, 0);
		t->irq_line = t->pending;
	}
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
	static int16_t ch[3][3 * 64];
	int n = 64;
	for (int i = 0; i < 3; i++) {
		const int k = ay8910_render_ch(&s_ay[i], clocks, ch[i], 64);
		if (k < n)
			n = k;
	}
	for (int k = 0; k < n; k++) {
		const int16_t *a0 = ch[0] + 3 * k, *a1 = ch[1] + 3 * k, *a2 = ch[2] + 3 * k;
		t->acc[0] += a0[0];
		t->acc[1] += a0[1] + a0[2] + a1[0] + a1[1];
		t->acc[2] += a1[2] + a2[0];
		t->acc[3] += a2[1] + a2[2];
		if (++t->acc_n < AY_DIV)
			continue;
		float y = 0;
		for (int i = 0; i < 4; i++) {
			y += biquad_step(&t->filt[i], (float)t->acc[i] * (1.0f / AY_DIV)) * t->out_gain[i];
			t->acc[i] = 0;
		}
		t->acc_n = 0;
		if (s_mix_n < s_mix_cap)
			s_mix[s_mix_n++] = y;
	}
}

// ---- 68000 bus ----
static uint16_t m_read16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0x30000 && a < 0x30008) {
		const int i = (int)((a - 0x30000) >> 1);
		return (uint16_t)(rbx_port_read(s_port[i]) & s_cover[i]);
	}
	return 0;
}
static uint8_t m_read8(uint32_t a)
{
	const uint16_t v = m_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void m_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	switch (a) {
	case 0x30010: t->vreg = (uint16_t)((t->vreg & ~mask) | (v & mask)); break;
	case 0x30012: t->scroll_x = (uint16_t)((t->scroll_x & ~mask) | (v & mask)); break;
	case 0x30014: t->scroll_y = (uint16_t)((t->scroll_y & ~mask) | (v & mask)); break;
	case 0x3001c:
		if (mask & 0xff) {
			t->latch = (uint8_t)v;
			t->pending = 1;
		}
		break;
	case 0x3001e: m68k_bus_set_line(1, 0); break;   // cpu_irq_ack_w
	default: break;
	}
}
static void m_write16(uint32_t a, uint16_t v) { m_write16m(a, v, 0xffff); }
static void m_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	m_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static void make_palette(void)
{
	uint32_t rgb[256];
	for (int i = 0; i < 256; i++) {
		const uint32_t r = (s_prom[i] & 15) * 17, g = (s_prom[i + 0x100] & 15) * 17, b = (s_prom[i + 0x200] & 15) * 17;
		rgb[i] = r << 16 | g << 8 | b;
	}
	const uint8_t *lut = s_prom + 0x300;
	for (int i = 0; i < 0x10; i++)
		s_pal[i] = rgb[i];
	for (int i = 0; i < 0x100; i++) {
		const int e = (lut[i] & 0x0f) | 0x10;
		s_pal[0x10 + i] = rgb[e];
		s_sprtrans[i] = e == 0x1f;
	}
	for (int i = 0; i < 0x100 + 0x20; i++)   // (the background; past the palette's end as its colours again)
		s_pal[0x110 + i] = rgb[i & 0xff];
}

// one 256 x 256 screen line y (0-255) of the target, as MAME's screen bitmap (only the visible rows exist)
static inline uint16_t *line_of(int y) { return rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch; }

static void draw_gfx(const rbx_gfx *g, uint32_t code, int w, uint16_t base, int flipx, int flipy, int sx, int sy,
                     const uint8_t *trans, int tpen)
{
	const uint8_t *src = g->pix + rbx_wrap(code, g->count) * (uint32_t)(w * w);
	for (int y = 0; y < w; y++) {
		const int dy = sy + y;
		if (dy < VIS_Y0 || dy >= VIS_Y0 + VIS_H)
			continue;
		const uint8_t *row = src + (flipy ? w - 1 - y : y) * w;
		uint16_t *d = line_of(dy);
		for (int x = 0; x < w; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx >= VIS_W)
				continue;
			const uint8_t c = row[flipx ? w - 1 - x : x];
			if (trans ? trans[c] : c == tpen)
				continue;
			d[dx] = (uint16_t)(base + c);
		}
	}
}

static void mm_render(void)
{
	uint16_t (*over)[256] = s_snap->over;
	memcpy(rbx_video.palette, s_pal, sizeof(uint32_t) * (NPENS + 0x20));
	const uint16_t vreg = s_snap->vreg;
	const int flip = (vreg & 0x04) != 0;
	const int bg_on = !(vreg & 0x40);
	if (!bg_on) {
		for (int y = 0; y < VIS_H; y++)
			memset(rbx_video.bitmap + y * rbx_video.pitch, 0, VIS_W * sizeof(uint16_t));
	} else {
		const uint32_t scroll_h = s_snap->scroll_x & 0x3fff, scroll_v = s_snap->scroll_y & 0xff;
		memset(s_snap->over, 0, sizeof(s_snap->over));
		for (int v = VIS_Y0; v < VIS_Y0 + VIS_H; v++) {
			const uint32_t vv = scroll_v + (uint32_t)v;
			const uint32_t map_v_scr_100 = vv & 0x100;
			uint32_t rom18d_addr = (vv & 0xf8) + (map_v_scr_100 << 5);
			uint32_t rom15f_addr = ((vv & 0x07) << 2) + (map_v_scr_100 << 5);
			const uint32_t map_v_scr_1fe_6 = (vv & 0x1fe) << 6;
			const uint32_t pen_base = 0x110 + 0x20 + (map_v_scr_100 >> 1);
			uint16_t *d = line_of(flip ? 255 - v : v);
			uint16_t *o = over[v - VIS_Y0];
			for (int h = 0; h < 0x100; h++) {
				uint32_t ls283 = scroll_h + (uint32_t)h;
				if (!map_v_scr_100) {
					if (h & 0x80)
						ls283 = ls283 + (s_user1[map_v_scr_1fe_6 + (uint32_t)(h ^ 0xff)] ^ 0xffu);
					else
						ls283 = ls283 + s_user1[map_v_scr_1fe_6 + (uint32_t)h] + 0xff01u;
				}
				const uint32_t prom_data = s_prom_tab[(ls283 >> 6) & 0xff];
				rom18d_addr &= 0x20f8;
				rom18d_addr += (prom_data & 0x1f00) + ((ls283 & 0x38) >> 3);
				rom15f_addr &= 0x201c;
				rom15f_addr += ((uint32_t)s_user1[0x4000 + rom18d_addr] << 5) + ((ls283 & 0x6) >> 1);
				rom15f_addr += (prom_data & 0x4000);
				const uint32_t graph_color = prom_data & 0x0070;
				uint32_t graph_data = s_user1[0x8000 + rom15f_addr];
				if (ls283 & 1)
					graph_data >>= 4;
				graph_data &= 0x0f;
				const uint16_t pen = (uint16_t)(pen_base + graph_color + graph_data);
				d[flip ? 255 - h : h] = pen;
				if (map_v_scr_100 && (graph_data & 0x0c) == 0x0c)
					o[h] = pen;
			}
		}
	}
	// the sprites
	const uint16_t *spr = s_snap->spr;
	for (int offs = 0; offs < 0x100; offs += 4) {
		int sy = spr[offs] & 0xff;
		if (!sy)
			continue;
		int code = spr[offs + 1] & 0xff;
		const int attr = spr[offs + 2] & 0xff;
		const int color = (attr & 0xf0) >> 4;
		int flipx = attr & 0x04, flipy = attr & 0x08;
		int sx = (spr[offs + 3] & 0xff) - 0x80 + 0x100 * (attr & 0x01);
		sy = 239 - sy;
		if (flip) {
			sx = 255 - 16 - sx;
			sy = 239 - sy;
			flipx = !flipx;
			flipy = !flipy;
		}
		if (code & 0x80)
			code += (vreg & 0x30) * 0x8;
		draw_gfx(&s_gspr, (uint32_t)code, 16, (uint16_t)(0x10 + color * 16), flipx, flipy, sx, sy, s_sprtrans + color * 16, 0);
	}
	if (bg_on) {   // copybitmap_trans (pen 0 transparent), flipped with the screen
		for (int v = VIS_Y0; v < VIS_Y0 + VIS_H; v++) {
			const uint16_t *o = over[v - VIS_Y0];
			uint16_t *d = line_of(flip ? 255 - v : v);
			for (int h = 0; h < 256; h++)
				if (o[h])
					d[flip ? 255 - h : h] = o[h];
		}
	}
	// the text layer
	for (int offs = 32 * 32 - 1; offs >= 0; offs--) {
		const int code = s_snap->vram[offs] & 0xff;
		if (!code)
			continue;
		int sx = offs % 32, sy = offs / 32;
		if (flip) {
			sx = 31 - sx;
			sy = 31 - sy;
		}
		draw_gfx(&s_gch, (uint32_t)code, 8, 0, flip, flip, 8 * sx, 8 * sy, NULL, 0x0f);
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->vram, sizeof(s_snap->vram));
	memcpy(s_snap->spr, t->spr, sizeof(s_snap->spr));
	s_snap->vreg = t->vreg;
	s_snap->scroll_x = t->scroll_x;
	s_snap->scroll_y = t->scroll_y;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(void)
{
	z80_init(&s_snd);
	s_snd.read_byte = snd_read;
	s_snd.write_byte = snd_write;
	s_snd.port_in = snd_in;
	s_snd.port_out = snd_out;
	s_snd.read_map = s_zmap;
	s_snd.int_data = 0xff;
}

static void mm_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	for (int i = 0; i < 4; i++)
		t->out_gain[i] = 1.0f;
	biquad_sk_lowpass(&t->filt[0], 10000, 10000, 22e-9, 10e-9, SND_RATE);    // R22, R23, C16, C19
	biquad_sk_lowpass(&t->filt[1], 4700, 4700, 10e-9, 4.7e-9, SND_RATE);     // R26, R27, C18, C14
	biquad_mfb_lowpass1(&t->filt[2], 33000, 150000, 330e-12, SND_RATE);      // R24, R28, C22
	biquad_mfb_lowpass1(&t->filt[3], 33000, 150000, 330e-12, SND_RATE);      // R25, R31, C23
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z_setup();
	for (int i = 0; i < 3; i++)
		ay8910_reset(&s_ay[i]);
	s_mix_n = 0;
}

static void mm_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gch);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int decode_gfx(void)
{
	uint32_t cs, ss;
	const uint8_t *cr = rbx_region("chars", &cs), *sr = rbx_region("sprites", &ss);
	if (!cr || !sr || ss < 0x10000)
		return -1;
	static const uint32_t pl[4] = { 0, 1, 2, 3 };
	static uint32_t x8[8], y8[8], xs[16], ys[16];
	for (int i = 0; i < 8; i++) {   // gfx_8x8x4_packed_lsb
		x8[i] = (uint32_t)((i ^ 1) * 4);
		y8[i] = (uint32_t)i * 32;
	}
	for (int i = 0; i < 16; i++) {   // spritelayout: { 4, 0, 4+H, 0+H, 12, 8, 12+H, 8+H, ... }, H = 512*64*8
		xs[i] = (uint32_t)((i >> 2) * 8 + ((i & 1) ? 0 : 4)) + ((i & 2) ? 512u * 64 * 8 : 0);
		ys[i] = (uint32_t)i * 32;
	}
	const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 8 * 32 }, ls = { 16, 16, 4, pl, xs, ys, 64 * 8 };
	if (rbx_gfx_decode(&s_gch, &l8, cr, cs) || rbx_gfx_decode(&s_gspr, &ls, sr, 0x8000))
		return -2;
	return 0;
}

static int mm_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!t || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		mm_exit();
		return -1;
	}
	uint32_t u2s, ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_user1 = rbx_region("user1", &s_user1_size);
	s_user2 = rbx_region("user2", &u2s);
	s_prom = rbx_region("proms", &ps);
	if (!s_rom || s_rom_size < 0x14000 || !s_zrom || !s_user1 || s_user1_size < 0x10000 || !s_user2 || u2s < 0x200 ||
	    !s_prom || ps < 0x400) {
		rbx_fail("%s: ROM regions missing", g->set);
		mm_exit();
		return -1;
	}
	const int rc = decode_gfx();
	if (rc) {
		rbx_fail(rc == -1 ? "%s: ROM regions missing" : "%s: out of memory (graphics)", g->set);
		mm_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	for (int i = 0; i < 256; i++) {
		const uint32_t v = ((uint32_t)s_user2[i] << 4) + s_user2[i + 0x100];
		s_prom_tab[i] = ((v & 0x1f) << 8) | ((v & 0x10) << 10) | ((v & 0xe0) >> 1);
	}
	make_palette();
	for (int i = 0; i < 3; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 256, 1, 0);
	s_ay[0].port_a_write = porta_w;
	s_ay[0].port_b_write = portb_w;
	s_mix_cap = SND_RATE / 50 + 256;
	s_mix = (float *)calloc((size_t)s_mix_cap, sizeof(float));
	if (!s_mix || rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS + 0x20)) {
		rbx_fail("%s: out of memory", g->set);
		mm_exit();
		return -1;
	}
	memset(s_zmap, 0, sizeof(s_zmap));
	for (uint32_t p = 0; p < 0x40 && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	static const char *const names[4] = { "P1", "P2", "SYSTEM", "DSW" };
	for (int i = 0; i < 4; i++) {
		s_port[i] = rbx_port_find(names[i]);
		s_cover[i] = 0;
		for (int k = 0; g->ports[k].tag; k++)
			if (!strcmp(g->ports[k].tag, names[i]))
				for (int f = g->ports[k].first; f < g->ports[k].first + g->ports[k].count; f++)
					s_cover[i] |= (uint16_t)g->fields[f].mask;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	m68k_bus_map(0, 0x13fff, s_rom, 0x14000, 1, 0);
	m68k_bus_map(0x18000, 0x18fff, t->ram, 0x1000, 1, 1);
	m68k_bus_map(0x20000, 0x207ff, t->vram, 0x800, 1, 1);
	m68k_bus_map(0x28000, 0x281ff, t->spr, 0x200, 1, 1);
	m68k_bus.read8 = m_read8;
	m68k_bus.read16 = m_read16;
	m68k_bus.write8 = m_write8;
	m68k_bus.write16 = m_write16;
	mm_reset();
	return 0;
}

static void mm_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			vblank_capture();
			m68k_bus_set_line(1, 1);   // irq1_line_assert
		}
		if (line == 64 || line == 192)   // sound_timer (V6 rising)
			t->ls74_q = t->ls74_clr;
		const int cs = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		const int want = cs - t->cpu_debt;
		if (want > 0)
			t->cpu_debt = m68k_execute(want) - want;
		else
			t->cpu_debt = -want;
		sound_line();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put((int32_t)s_mix[i]);
	s_mix_n = 0;
}

static int mm_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "magmax", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	rc |= rbx_state_io(ctx, "mm_m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "mm_irq", irq, sizeof(irq));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	z80 c = s_snd;
	rc |= rbx_state_io(ctx, "mm_snd", &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = snd_read;
		c.write_byte = snd_write;
		c.port_in = snd_in;
		c.port_out = snd_out;
		c.userdata = NULL;
		c.read_map = s_zmap;
		c.op_rom = NULL;
		s_snd = c;
	}
	rc |= rbx_state_io(ctx, "mm_ay0", &s_ay[0], (uint32_t)AY8910_STATE_END);
	rc |= rbx_state_io(ctx, "mm_ay1", &s_ay[1], (uint32_t)AY8910_STATE_END);
	rc |= rbx_state_io(ctx, "mm_ay2", &s_ay[2], (uint32_t)AY8910_STATE_END);
	return rc ? -1 : 0;
}

static int mm_save(void *ctx) { return mm_state(ctx, 0); }
static int mm_load(void *ctx) { return mm_state(ctx, 1); }
static int mm_supported(const char *machine) { return !strcmp(machine, "magmax"); }

const rbx_driver rbx_drv_magmax = { "Nichibutsu Mag Max", mm_init, mm_exit, mm_reset, mm_frame, mm_save, mm_load,
                                    mm_supported, mm_render, NULL };
