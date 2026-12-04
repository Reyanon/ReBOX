/*  Nichibutsu Terra Cresta hardware. Ported from MAME src/mame/nichibutsu/terracre.cpp (BSD-3-Clause,
    copyright-holders: Carlos A. Lozano), with the NB1412M2 protection of nb1412m2.cpp (machine/nb1412m2.c).
    Terra Cresta, Soldier Girl Amazon / Sei Senshi Amatelass, Kid no Hore Hore Daisakusen and its bootlegs: a 68000 at
    8 MHz (IRQ 1 at vblank, held until taken); a 1024x512 background of 16x16 tiles, a 512x256 text layer of 8x8 tiles,
    64 16x16 sprites (buffered at vblank) coloured through PROM lookup tables. Sound: a Z80 at 4 MHz (interrupt at
    7812.5 Hz), a YM3526 (Terra Cresta YM2203 set: a YM2203 on a daughterboard) and two 8-bit DACs behind their
    Sallen-Key low passes. Screen: 60 Hz, 256 x 256, 256x224 visible.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../machine/nb1412m2.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define VBLANK_LINE 240
#define CPU_CLOCK 8000000
#define Z80_CLOCK 4000000
#define SND_IRQ_CYCLES 512   // (16 MHz / 4 / 512 at 4 MHz)
#define NPENS (16 + 256 + 4096)
#define BLACK_PEN NPENS

enum { M_TERRACRE, M_TERRACREN, M_AMAZON, M_AMAZON_BASE, M_HOREKIDB2 };

typedef struct { float b0, b1, b2, a1, a2, x1, x2, y1, y2; } biquad;

// ---- configuration ----
static int s_m, s_prot, s_ym2203, s_spr_horekid;
static uint32_t s_base, s_io_base, s_fg_base;
static uint8_t *s_rom, *s_zrom, *s_prom, *s_palbank, *s_protrom;
static uint32_t s_rom_size, s_zrom_size, s_prom_size, s_palbank_size, s_protrom_size;
static rbx_gfx s_gfg, s_gbg, s_gspr;
static uint32_t s_pal[NPENS + 1];
static int s_port[4];
static uint16_t s_cover[4];   // (the bits the port's fields cover: MAME reads the others as 0)
static z80 s_snd;
static const uint8_t *s_zmap[256];
static float *s_mix;
static int s_mix_n, s_mix_cap;

// ---- state ----
static struct {
	uint16_t ram[0x2000 / 2];   // sprite RAM + work RAM (terracre 0x20000-0x21fff, amazon 0x40000-0x40fff)
	uint16_t ram2[0x1000 / 2];  // terracre 0x23000-0x23fff
	uint16_t bg[0x1000 / 2];    // the background (write only)
	uint16_t fg[0x1000 / 2];    // the text layer
	uint16_t sprbuf[0x200 / 2];
	uint8_t zram[0x1000];
	uint16_t xscroll, yscroll;
	uint8_t flip, latch, dac[2];
	int snd_irq;
	nb1412m2_t prot;
	uint64_t cpu_frac, z_frac, ym_frac, prot_frac;
	int cpu_debt;
	unsigned long z_end, snd_next_irq;
	biquad filt[5];   // YM (FM), DAC 1, DAC 2, SSG C low pass
	uint8_t state_end;
} *t;

static struct {
	uint16_t bg[0x800], fg[0x400], spr[0x100];
	uint16_t xscroll, yscroll;
	uint8_t flip;
} *s_snap;

// ---- sound ----
static void biquad_sk_lowpass(biquad *f, double r1, double r2, double c1, double c2, double rate)
{	// flt_biquad opamp_sk_lowpass_setup with unity gain (r3 open, r4 shorted): MAME's bilinear form
	const double fc = 1.0 / (2 * M_PI * sqrt(r1 * r2 * c1 * c2));
	const double q = sqrt(r1 * r2 * c1 * c2) / (c2 * (r1 + r2));
	const double k = tan(M_PI * fc / rate), norm = 1.0 / (1.0 + k / q + k * k);
	f->b0 = (float)(k * k * norm);
	f->b1 = 2.0f * f->b0;
	f->b2 = f->b0;
	f->a1 = (float)(2.0 * (k * k - 1.0) * norm);
	f->a2 = (float)((1.0 - k / q + k * k) * norm);
	f->x1 = f->x2 = f->y1 = f->y2 = 0;
}
static inline float biquad_step(biquad *f, float x)
{
	const float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
	f->x2 = f->x1;
	f->x1 = x;
	f->y2 = f->y1;
	f->y1 = y;
	return y;
}

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0xd000) return t->zram[a - 0xc000];
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xd000) t->zram[a - 0xc000] = v;
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 4) {   // soundlatch_clear_r
		t->latch = 0;
		return 0;
	}
	if (port == 6) return t->latch;
	return 0;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port <= 1) rbx_ym_write(0, port, v);
	else if (port == 2 || port == 3) t->dac[port - 2] = v;
}

static void sound_line(void)
{
	const int cs = rbx_line_cycles(&t->z_frac, Z80_CLOCK, FRAME_MHZ, LINES);
	t->z_end += (unsigned long)cs;   // (an absolute target: no drift from the overshoot)
	while ((long)(s_snd.cyc - t->z_end) < 0) {   // (the periodic interrupt every 512 cycles, held until taken)
		if ((long)(s_snd.cyc - t->snd_next_irq) >= 0) {
			t->snd_irq = 1;
			t->snd_next_irq += SND_IRQ_CYCLES;
		}
		const unsigned long stop = (long)(t->snd_next_irq - t->z_end) < 0 ? t->snd_next_irq : t->z_end;
		z80_run(&s_snd, stop, &t->snd_irq, 1);
	}
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ym_frac, Z80_CLOCK, FRAME_MHZ, LINES);
	// DACs: 8-bit R2R, full range (0x80 the middle)
	const float d1 = (float)((int)t->dac[0] - 0x80) * 256.0f, d2 = (float)((int)t->dac[1] - 0x80) * 256.0f;
	int n;
	if (s_ym2203) {
		static int32_t raw[4 * 64];
		n = rbx_ym_advance_outputs(0, clocks, raw, 64);
		if (s_mix_n + n > s_mix_cap)
			n = s_mix_cap - s_mix_n;
		for (int i = 0; i < n; i++) {
			const int32_t *o = raw + 4 * i;
			// FM 0.2415 through its low pass; SSG A + B 0.0222 x 1.333 into a gain of -150k / 33k; SSG C 0.0337 x 1.333
			// through its low pass into a gain of -10k / 4.7k; the DACs 0.2196 and 0.4830 through theirs
			float y = biquad_step(&t->filt[0], (float)o[0] * 0.241517f);
			y += (float)(o[1] + o[2]) * (0.022219f * 1.333f) * -(150.0f / 33.0f);
			y += biquad_step(&t->filt[3], (float)o[3] * (0.033666f * 1.333f)) * -(10.0f / 4.7f);
			y += biquad_step(&t->filt[1], d1 * 0.219561f) + biquad_step(&t->filt[2], d2 * 0.483035f);
			s_mix[s_mix_n + i] = y;
		}
	} else {
		static int32_t tmp[64];
		memset(tmp, 0, sizeof(tmp));   // (rbx_ym_advance adds to it)
		n = rbx_ym_advance(0, clocks, tmp, 64);
		if (s_mix_n + n > s_mix_cap)
			n = s_mix_cap - s_mix_n;
		for (int i = 0; i < n; i++)   // YM 0.2558, DAC 1 0.2326, DAC 2 0.5116, each through its low pass
			s_mix[s_mix_n + i] = biquad_step(&t->filt[0], (float)tmp[i] * 0.2558f) + biquad_step(&t->filt[1], d1 * 0.2326f) +
			                     biquad_step(&t->filt[2], d2 * 0.5116f);
	}
	s_mix_n += n;
}

// ---- 68000 bus ----
static uint16_t m_read16(uint32_t a)
{
	a &= 0xfffffe;
	const uint32_t pb = s_base + 0x4000;   // the input ports
	if (a >= pb && a < pb + 8) {
		int i = (int)((a - pb) >> 1);
		if (s_m == M_HOREKIDB2)   // (this bootleg reads the inputs in the reverse order)
			i = 3 - i;
		return (uint16_t)(rbx_port_read(s_port[i]) & s_cover[i]);
	}
	if (s_prot && a == 0x70000)
		return nb1412m2_data_r(&t->prot, s_protrom, s_protrom_size);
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
	if (a >= s_base + 0x2000 && a < s_base + 0x3000) {   // background_w (the CPU cannot read it back)
		uint16_t *p = &t->bg[(a - s_base - 0x2000) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (s_prot && (a == 0x70000 || a == 0x70002)) {
		if (mask & 0xff) {
			if (a == 0x70000)
				nb1412m2_data_w(&t->prot, (uint8_t)v);
			else
				nb1412m2_command_w(&t->prot, (uint8_t)v);
		}
		return;
	}
	if (a < s_io_base || a >= s_io_base + 0x10)
		return;
	switch (a - s_io_base) {
	case 0x0:   // flipscreen_w (and the coin counters)
		if (mask & 0xff)
			t->flip = (v & 4) != 0;
		break;
	case 0x2: t->xscroll = (uint16_t)((t->xscroll & ~mask) | (v & mask)); break;
	case 0x4: t->yscroll = (uint16_t)((t->yscroll & ~mask) | (v & mask)); break;
	case 0xc: t->latch = (uint8_t)(((v & 0x7f) << 1) | 1); break;   // sound_w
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
	for (int i = 0; i < 0x10; i++)   // characters: colours 0-15
		s_pal[i] = rgb[i];
	for (int i = 0; i < 0x100; i++)  // background tiles: colours 0xc0-0xff in four banks
		s_pal[0x10 + i] = rgb[0xc0 | (i & 0x0f) | ((i >> ((i & 0x08) ? 2 : 0)) & 0x30)];
	for (int i = 0; i < 0x1000; i++) {   // sprites: 0x80-0xbf through the lookup PROM, bank by the code
		const int i_swapped = ((i & 0x0f) << 8) | ((i & 0xff0) >> 4);
		s_pal[0x110 + i_swapped] = rgb[0x80 | ((i << ((i & 0x80) ? 2 : 4)) & 0x30) | (lut[i >> 4] & 0x0f)];
	}
	s_pal[BLACK_PEN] = 0;
}

static void draw_bg(void)
{
	const uint32_t sx = s_snap->xscroll, sy = s_snap->yscroll;
	for (int vy = 0; vy < VIS_H; vy++) {
		const uint32_t ty = ((uint32_t)(vy + VIS_Y0) + sy) & 511, row = ty >> 4, py = ty & 15;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		int vx = 0;
		while (vx < VIS_W) {
			const uint32_t tx = ((uint32_t)vx + sx) & 1023;
			int n = 16 - (int)(tx & 15);
			if (n > VIS_W - vx)
				n = VIS_W - vx;
			const uint16_t data = s_snap->bg[(tx >> 4) * 32 + row];   // TILEMAP_SCAN_COLS 64 x 32
			const uint8_t *src = s_gbg.pix + rbx_wrap(data & 0x3ffu, s_gbg.count) * 256 + py * 16 + (tx & 15);
			const uint16_t base = (uint16_t)(0x10 + 16 * ((data >> 11) & 15));
			for (int i = 0; i < n; i++)
				d[vx + i] = (uint16_t)(base + src[i]);
			vx += n;
		}
	}
}

static void draw_fg(void)
{
	for (int vy = 0; vy < VIS_H; vy++) {
		const int ty = vy + VIS_Y0;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		for (int col = 0; col < 32; col++) {
			const uint16_t data = s_snap->fg[col * 32 + (ty >> 3)];
			const uint8_t *src = s_gfg.pix + rbx_wrap(data & 0xffu, s_gfg.count) * 64 + (ty & 7) * 8;
			for (int i = 0; i < 8; i++)
				if (src[i] != 15)
					d[col * 8 + i] = src[i];
		}
	}
}

static void draw_sprites(void)
{
	const uint16_t *src = s_snap->spr;
	const int tpen = s_spr_horekid ? 15 : 0;
	for (int i = 0; i < 0x200; i += 8, src += 4) {
		int tile = src[1] & 0xff;
		const int attrs = src[2];
		const int flipx = (attrs & 0x04) != 0, flipy = (attrs & 0x08) != 0;
		int color = (attrs & 0xf0) >> 4;
		const int sx = (src[3] & 0xff) - 0x80 + 256 * (attrs & 1);
		const int sy = 240 - (src[0] & 0xff) - VIS_Y0;
		if (s_spr_horekid) {
			if (attrs & 0x02) tile |= 0x200;
			if (attrs & 0x10) tile |= 0x100;
			int bank = (tile & 0xfc) >> 1;
			if (tile & 0x200) bank |= 0x80;
			if (tile & 0x100) bank |= 0x01;
			color &= 0xe;
			color += 16 * (s_palbank[bank] & 0xf);
		} else {
			if (attrs & 0x02) tile |= 0x100;
			color += 16 * (s_palbank[(tile >> 1) & 0xff] & 0x0f);
		}
		const int x0 = sx < 0 ? -sx : 0, x1 = sx + 16 > VIS_W ? VIS_W - sx : 16;
		const int y0 = sy < 0 ? -sy : 0, y1 = sy + 16 > VIS_H ? VIS_H - sy : 16;
		if (x0 >= x1 || y0 >= y1)
			continue;
		const uint8_t *g = s_gspr.pix + rbx_wrap((uint32_t)tile, s_gspr.count) * 256;
		const uint16_t base = (uint16_t)(0x110 + 16 * (color & 0xff));
		for (int y = y0; y < y1; y++) {
			const uint8_t *row = g + (flipy ? 15 - y : y) * 16;
			uint16_t *d = rbx_video.bitmap + (sy + y) * rbx_video.pitch + sx;
			for (int x = x0; x < x1; x++) {
				const uint8_t c = row[flipx ? 15 - x : x];
				if (c != tpen)
					d[x] = (uint16_t)(base + c);
			}
		}
	}
}

static void flip_bitmap(void)
{
	for (int y = 0; y < VIS_H / 2; y++) {
		uint16_t *a = rbx_video.bitmap + y * rbx_video.pitch, *b = rbx_video.bitmap + (VIS_H - 1 - y) * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t v = a[x];
			a[x] = b[VIS_W - 1 - x];
			b[VIS_W - 1 - x] = v;
		}
	}
}

static void tc_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	if (s_snap->xscroll & 0x2000) {
		for (int y = 0; y < VIS_H; y++) {
			uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
			for (int x = 0; x < VIS_W; x++)
				d[x] = BLACK_PEN;
		}
	} else
		draw_bg();
	draw_sprites();
	if (!(s_snap->xscroll & 0x1000))
		draw_fg();
	if (s_snap->flip)   // (flip_screen: the whole 256 x 256 screen turned, the visible area is centred)
		flip_bitmap();
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bg, t->bg, sizeof(s_snap->bg));
	memcpy(s_snap->fg, t->fg, sizeof(s_snap->fg));
	memcpy(s_snap->spr, t->sprbuf, sizeof(s_snap->spr));
	s_snap->xscroll = t->xscroll;
	s_snap->yscroll = t->yscroll;
	s_snap->flip = t->flip;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void set_filters(void)
{
	const double rate = rbx_ym_rate(0);
	biquad_sk_lowpass(&t->filt[0], 4700, 4700, 3.3e-9, 1.0e-9, rate);   // R10, R11, C11, C12
	biquad_sk_lowpass(&t->filt[1], 22000, 22000, 10e-9, 4.7e-9, rate);  // R17, R18, C19, C17
	biquad_sk_lowpass(&t->filt[2], 22000, 22000, 10e-9, 4.7e-9, rate);  // R16, R15, C18, C21
	biquad_sk_lowpass(&t->filt[3], 10000, 10000, 22e-9, 10e-9, rate);   // YR3, YR5, YC3, YC6 (YM2203 SSG C)
}

static void tc_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->dac[0] = t->dac[1] = 0x80;
	set_filters();
	nb1412m2_reset(&t->prot);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_snd);
	s_snd.read_byte = snd_read;
	s_snd.write_byte = snd_write;
	s_snd.port_in = snd_in;
	s_snd.port_out = snd_out;
	s_snd.read_map = s_zmap;
	s_snd.int_data = 0xff;
	t->snd_next_irq = SND_IRQ_CYCLES;
	rbx_ym_reset(0);
	s_mix_n = 0;
}

static void tc_exit(void);

static int decode_gfx(const rbx_game *g)
{
	uint32_t fs, bs, ss;
	const uint8_t *fr = rbx_region("fgtiles", &fs), *br = rbx_region("bgtiles", &bs), *sr = rbx_region("sprites", &ss);
	if (!fr || !br || !sr)
		return -1;
	static const uint32_t pl[4] = { 0, 1, 2, 3 };
	static uint32_t x8[8], y8[8], x16[16], y16[16], xs[16], ys[16];
	for (int i = 0; i < 8; i++) {   // gfx_8x8x4_packed_lsb
		x8[i] = (uint32_t)((i ^ 1) * 4);
		y8[i] = (uint32_t)i * 32;
	}
	for (int i = 0; i < 16; i++) {   // gfx_16x16x4_packed_lsb, sprite_layout (RGN_FRAC(1, 2) halves)
		x16[i] = (uint32_t)((i ^ 1) * 4);
		y16[i] = (uint32_t)i * 64;
		xs[i] = (uint32_t)(((i >> 2) * 8) + ((i & 1) ? 0 : 4)) + ((i & 2) ? ss / 2 * 8 : 0);
		ys[i] = (uint32_t)i * 32;
	}
	const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 8 * 32 }, l16 = { 16, 16, 4, pl, x16, y16, 16 * 64 };
	const rbx_gfx_layout ls = { 16, 16, 4, pl, xs, ys, 32 * 16 };
	if (rbx_gfx_decode(&s_gfg, &l8, fr, fs) || rbx_gfx_decode(&s_gbg, &l16, br, bs) || rbx_gfx_decode(&s_gspr, &ls, sr, ss / 2)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		return -2;
	}
	return 0;
}

static int tc_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_m = !strcmp(g->machine, "ym2203") ? M_TERRACREN : !strcmp(g->machine, "amazon_1412m2") ? M_AMAZON :
	      !strcmp(g->machine, "amazon_base") ? M_AMAZON_BASE : !strcmp(g->machine, "horekidb2") ? M_HOREKIDB2 : M_TERRACRE;
	s_ym2203 = s_m == M_TERRACREN;
	s_prot = s_m == M_AMAZON;
	const int tc_map = s_m == M_TERRACRE || s_m == M_TERRACREN;
	s_base = tc_map ? 0x20000 : 0x40000;
	s_io_base = s_base + 0x6000;
	s_fg_base = tc_map ? 0x28000 : 0x50000;

	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_prom = rbx_region("proms", &s_prom_size);
	s_palbank = rbx_region("palbank_prom", &s_palbank_size);
	s_protrom = s_prot ? rbx_region("prot_chip", &s_protrom_size) : NULL;
	if (!s_rom || s_rom_size < 0x20000 || !s_zrom || !s_prom || s_prom_size < 0x400 || !s_palbank || s_palbank_size < 0x100 ||
	    (s_prot && !s_protrom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	const int rc = decode_gfx(g);
	if (rc) {
		if (rc == -1)
			rbx_fail("%s: ROM regions missing", g->set);
		tc_exit();
		return -1;
	}
	s_spr_horekid = s_gspr.count > 0x200;   // (Hore Hore Kid: pen 15 transparent, the other bank formula)
	make_palette();
	s_snap = calloc(1, sizeof(*s_snap));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = s_ym2203 ? RBX_YM2203 : RBX_YM3526;
	yc.clock = Z80_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 256;   // (the board mixes the raw outputs)
	if (!s_snap || rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		tc_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (float *)calloc((size_t)s_mix_cap, sizeof(float));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, NPENS + 1)) {
		rbx_fail("%s: out of memory", g->set);
		tc_exit();
		return -1;
	}
	memset(s_zmap, 0, sizeof(s_zmap));
	for (uint32_t p = 0; p < 0xc0 && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (uint32_t p = 0xc0; p < 0xd0; p++)
		s_zmap[p] = t->zram + (p * 256 - 0xc000);
	static const char *const n_tc[4] = { "P1", "P2", "SYSTEM", "DSW" };
	static const char *const n_am[4] = { "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 4; i++) {
		const char *n = tc_map ? n_tc[i] : n_am[i];
		s_port[i] = rbx_port_find(n);
		s_cover[i] = 0;
		for (int k = 0; g->ports[k].tag; k++)
			if (!strcmp(g->ports[k].tag, n))
				for (int f = g->ports[k].first; f < g->ports[k].first + g->ports[k].count; f++)
					s_cover[i] |= (uint16_t)g->fields[f].mask;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	m68k_bus_map(0, 0x1ffff, s_rom, 0x20000, 1, 0);
	if (tc_map) {
		m68k_bus_map(0x20000, 0x21fff, t->ram, 0x2000, 1, 1);
		m68k_bus_map(0x23000, 0x23fff, t->ram2, 0x1000, 1, 1);
		m68k_bus_map(0x28000, 0x287ff, t->fg, 0x800, 1, 1);
	} else {
		m68k_bus_map(0x40000, 0x40fff, t->ram, 0x1000, 1, 1);
		m68k_bus_map(0x50000, 0x50fff, t->fg, 0x1000, 1, 1);
	}
	m68k_bus.read8 = m_read8;
	m68k_bus.read16 = m_read16;
	m68k_bus.write8 = m_write8;
	m68k_bus.write16 = m_write16;
	tc_reset();
	return 0;
}

static void tc_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static void tc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			vblank_capture();   // (the screen is drawn before the vblank callbacks: the sprites of the last copy)
			memcpy(t->sprbuf, t->ram, sizeof(t->sprbuf));   // (buffered sprite RAM, vblank_copy_rising)
			m68k_bus_hold_irq(1);   // irq1_line_hold
		}
		const int cs = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		const int want = cs - t->cpu_debt;
		if (want > 0)
			t->cpu_debt = m68k_execute(want) - want;
		else
			t->cpu_debt = -want;
		if (s_prot)
			nb1412m2_advance(&t->prot, (uint32_t)rbx_line_cycles(&t->prot_frac, Z80_CLOCK, FRAME_MHZ, LINES));
		sound_line();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put((int32_t)s_mix[i]);
	s_mix_n = 0;
}

static int tc_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "tc", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	rc |= rbx_state_io(ctx, "tc_m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "tc_irq", irq, sizeof(irq));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	z80 c = s_snd;
	rc |= rbx_state_io(ctx, "tc_snd", &c, sizeof(c));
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
	rc |= rbx_ym_state(0, ctx, load);
	return rc ? -1 : 0;
}

static int tc_save(void *ctx) { return tc_state(ctx, 0); }
static int tc_load(void *ctx) { return tc_state(ctx, 1); }
static int tc_supported(const char *machine)
{
	return !strcmp(machine, "ym3526") || !strcmp(machine, "ym2203") || !strcmp(machine, "amazon_1412m2") ||
	       !strcmp(machine, "amazon_base") || !strcmp(machine, "horekidb2");
}

const rbx_driver rbx_drv_terracre = { "Nichibutsu Terra Cresta", tc_init, tc_exit, tc_reset, tc_frame, tc_save, tc_load,
                                      tc_supported, tc_render, NULL };
