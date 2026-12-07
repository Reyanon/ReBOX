/*  Orca's Espial hardware (Espial, Net Wars). Ported from MAME 0.289 src/mame/orca/espial.cpp (BSD-3-Clause,
    copyright-holders: Brad Oliver).
    Two Z80s at 3 MHz: the main one (IRQ at every vblank, an NMI there too once enabled), the sound one with an
    AY-3-8910 at 1.5 MHz (IRQ while the main CPU's command is pending, an NMI 4 or 32 times a frame chosen through the
    AY's port A). Video: one 32x32 (Net Wars 32x64) tilemap of 8x8 2 bpp tiles with a scroll a column, sixteen 16x16
    (or 16x32) 2 bpp sprites, a 256-colour PROM palette. 256 x 224 at 59 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CLOCK 3000000
#define AY_CLOCK 1500000
#define FPS_MHZ 59000
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224

static int s_netwars;
static const uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_gchr, s_gspr;
static uint32_t s_pens[256];
static int s_port[4];   // IN0 DSW1 IN1 IN2
static ay8910_t s_ay;
static z80 s_main, s_sub;
static int32_t s_mix[2048];
static int s_mix_n;

static struct espial_state {
	uint8_t ram[0x800], sram[0x400];
	uint8_t vram[0x800], attr[0x800], color[0x800];   // (Espial: the first 0x400 of each)
	uint8_t spr0[0x20], spr1[0x20], spr2[0x10], scroll[0x20];
	uint8_t latch0, latch1, latch0_pending, main_nmi_en, snd_nmi_en, snd_nmi_freq, flip;
	uint8_t snd_nmi_period;   // (lines between sound NMIs, 0 = never)
	int main_irq, snd_irq;
	uint32_t snd_nmi_lines;
	uint64_t frac_m, frac_s, ay_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x800], attr[0x800], color[0x800];
	uint8_t spr0[0x20], spr1[0x20], spr2[0x10], scroll[0x20], flip;
} *s_snap;

// ---- the main CPU ----
static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (a < (s_netwars ? 0x4000 : 0x5000) || (!s_netwars && a >= 0xc000 && a < 0xd000))
		return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x5800 && a < 0x6000)
		return b.ram[a - 0x5800];
	switch (a) {
	case 0x6081: return (uint8_t)rbx_port_read(s_port[0]);
	case 0x6082: return (uint8_t)rbx_port_read(s_port[1]);
	case 0x6083: return (uint8_t)rbx_port_read(s_port[2]);
	case 0x6084: return (uint8_t)rbx_port_read(s_port[3]);
	case 0x6090: return b.latch1;
	}
	if (s_netwars) {   // (the sprite and scroll RAMs over the first bytes of the tile RAMs)
		if (a >= 0x8000 && a < 0x8020) return b.spr0[a - 0x8000];
		if (a >= 0x8000 && a < 0x8800) return b.vram[a - 0x8000];
		if (a >= 0x8800 && a < 0x8810) return b.spr2[a - 0x8800];
		if (a >= 0x8800 && a < 0x9000) return b.attr[a - 0x8800];
		if (a >= 0x9000 && a < 0x9020) return b.spr1[a - 0x9000];
		if (a >= 0x9020 && a < 0x9040) return b.scroll[a - 0x9020];
		if (a >= 0x9000 && a < 0x9800) return b.color[a - 0x9000];
		return 0;
	}
	if (a >= 0x8000 && a < 0x8020) return b.spr0[a - 0x8000];
	if (a >= 0x8400 && a < 0x8800) return b.vram[a - 0x8400];
	if (a >= 0x8c00 && a < 0x9000) return b.attr[a - 0x8c00];
	if (a >= 0x9000 && a < 0x9020) return b.spr1[a - 0x9000];
	if (a >= 0x9020 && a < 0x9040) return b.scroll[a - 0x9020];
	if (a >= 0x9400 && a < 0x9800) return b.color[a - 0x9400];
	return 0;   // (0x8020-0x803f: read-only RAM never written; the rest unmapped)
}
static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x5800 && a < 0x6000) { b.ram[a - 0x5800] = v; return; }
	switch (a) {
	case 0x6090: b.latch0 = v; b.latch0_pending = 1; return;
	case 0x7100: b.main_nmi_en = 1; return;   // (MAME stores ~(data & 1) in a byte: never 0)
	case 0x7200: b.flip = v ? 1 : 0; return;
	}
	if (s_netwars) {
		if (a >= 0x8000 && a < 0x8020) b.spr0[a - 0x8000] = v;
		else if (a >= 0x8000 && a < 0x8800) b.vram[a - 0x8000] = v;
		else if (a >= 0x8800 && a < 0x8810) b.spr2[a - 0x8800] = v;
		else if (a >= 0x8800 && a < 0x9000) b.attr[a - 0x8800] = v;
		else if (a >= 0x9000 && a < 0x9020) b.spr1[a - 0x9000] = v;
		else if (a >= 0x9020 && a < 0x9040) b.scroll[a - 0x9020] = v;
		else if (a >= 0x9000 && a < 0x9800) b.color[a - 0x9000] = v;
		return;
	}
	if (a >= 0x8000 && a < 0x8020) b.spr0[a - 0x8000] = v;
	else if (a >= 0x8400 && a < 0x8800) b.vram[a - 0x8400] = v;
	else if (a >= 0x8800 && a < 0x8810) b.spr2[a - 0x8800] = v;
	else if (a >= 0x8c00 && a < 0x9000) b.attr[a - 0x8c00] = v;
	else if (a >= 0x9000 && a < 0x9020) b.spr1[a - 0x9000] = v;
	else if (a >= 0x9020 && a < 0x9040) b.scroll[a - 0x9020] = v;
	else if (a >= 0x9400 && a < 0x9800) b.color[a - 0x9400] = v;
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return a < s_srom_size ? s_srom[a] : 0;
	if (a < 0x2400)
		return b.sram[a - 0x2000];
	if (a == 0x6000) {
		b.latch0_pending = 0;
		return b.latch0;
	}
	return 0;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x2400)
		b.sram[a - 0x2000] = v;
	else if (a == 0x4000)
		b.snd_nmi_en = v & 1;
	else if (a == 0x6000)
		b.latch1 = v;
}
static void snd_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 1)
		ay8910_write(&s_ay, p & 1, v);
}
static void ay_porta_w(void *u, uint8_t v)   // (the sound NMI's rate: off, 4 (0xfe) or 32 (0xf8) a frame)
{
	(void)u;
	if (v == b.snd_nmi_freq)
		return;
	b.snd_nmi_freq = v;
	if (v == 0 || v == 0xfe || v == 0xf8) {   // (other values: the timer left as it was)
		b.snd_nmi_period = v == 0 ? 0 : v == 0xfe ? LINES / 4 : LINES / 32;
		b.snd_nmi_lines = 0;
	}
}

// ---- video ----
static void es_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s_snap->flip;
	const int hmask = s_netwars ? 511 : 255;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = VIS_Y0 + y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			// (MAME's flipped tilemap: the column index and the scroll mirrored, as effective_colscroll)
			const int lx = flip ? 255 - x : x;
			const int s = s_snap->scroll[lx >> 3];
			const int ly = flip ? hmask - ((sy + 256 - (hmask + 1) - s) & hmask) : (sy + s) & hmask;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t at = s_snap->attr[ti];
			const uint32_t code = s_snap->vram[ti] | (at & 3u) << 8;
			const int fx = (at >> 2) & 1, fy = (at >> 3) & 1;
			const int px = fx ? 7 - (lx & 7) : lx & 7, py = fy ? 7 - (ly & 7) : ly & 7;
			const uint8_t p = s_gchr.pix[rbx_wrap(code, s_gchr.count) * 64 + py * 8 + px];
			d[x] = (uint16_t)((s_snap->color[ti] & 0x3f) * 4 + p);
		}
	}
	for (int offs = 0; offs < 16; offs++) {   // (in this order for the priorities)
		const int sx = s_snap->spr0[offs + 16];
		int sy = s_snap->spr1[offs];
		const uint32_t code = s_snap->spr0[offs] >> 1;
		const int color = s_snap->spr1[offs + 16] & 0x3f;
		int flipx = (s_snap->spr2[offs] & 4) != 0, flipy = (s_snap->spr2[offs] & 8) != 0;
		if (flip) {
			flipx = !flipx;
			flipy = !flipy;
		} else
			sy = 240 - sy;
		const int dbl = s_snap->spr0[offs] & 1;
		for (int part = 0; part < (dbl ? 2 : 1); part++) {
			// (double height: code at sy - 16 and code + 1 at sy; flipped, code at sy + 16 and code + 1 at sy)
			const uint32_t c = dbl ? code + (uint32_t)part : code;
			const int py0 = dbl && !part ? (flip ? sy + 16 : sy - 16) : sy;
			const uint8_t *t = s_gspr.pix + rbx_wrap(c, s_gspr.count) * 256;
			for (int yy = 0; yy < 16; yy++) {
				const int yv = py0 + yy - VIS_Y0;
				if (yv < 0 || yv >= VIS_H)
					continue;
				const uint8_t *row = t + (flipy ? 15 - yy : yy) * 16;
				for (int xx = 0; xx < 16; xx++) {
					const int xv = sx + xx;
					const uint8_t p = row[flipx ? 15 - xx : xx];
					if (p && xv < 256)
						bm[yv * pitch + xv] = (uint16_t)(color * 4 + p);
				}
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->attr, b.attr, sizeof(b.attr));
	memcpy(s_snap->color, b.color, sizeof(b.color));
	memcpy(s_snap->spr0, b.spr0, sizeof(b.spr0));
	memcpy(s_snap->spr1, b.spr1, sizeof(b.spr1));
	memcpy(s_snap->spr2, b.spr2, sizeof(b.spr2));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void es_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 240) {
			vblank_capture();
			if (b.main_nmi_en)
				z80_gen_nmi(&s_main);
			b.main_irq = 1;
		}
		if (b.snd_nmi_period && ++b.snd_nmi_lines >= b.snd_nmi_period) {
			b.snd_nmi_lines = 0;
			if (b.snd_nmi_en)
				z80_gen_nmi(&s_sub);
		}
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&b.frac_m, CLOCK, FPS_MHZ, LINES), &b.main_irq, 1);
		b.snd_irq = b.latch0_pending;
		z80_run(&s_sub, s_sub.cyc + (unsigned long)rbx_line_cycles(&b.frac_s, CLOCK, FPS_MHZ, LINES), &b.snd_irq, 0);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FPS_MHZ, LINES);
		s_mix_n += ay8910_render(&s_ay, ac, s_mix + s_mix_n, 2048 - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_hooks(void)
{
	s_main.read_byte = main_r;
	s_main.write_byte = main_w;
	s_main.port_in = no_in;
	s_main.port_out = no_out;
	s_sub.read_byte = snd_r;
	s_sub.write_byte = snd_w;
	s_sub.port_in = no_in;
	s_sub.port_out = snd_out;
}

static void es_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_main);
	z80_init(&s_sub);
	s_main.int_data = s_sub.int_data = 0xff;
	cpu_hooks();
	ay8910_reset(&s_ay);
	s_mix_n = 0;
}

static int es_supported(const char *machine) { return !strcmp(machine, "espial") || !strcmp(machine, "netwars"); }

static void es_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchr);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
}

static int es_init(const rbx_game *g)
{
	s_netwars = !strcmp(g->machine, "netwars");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	uint32_t ts = 0, ss = 0, ps = 0;
	const uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss), *prom = rbx_region("proms", &ps);
	if (!s_rom || !s_srom || !tiles || !ts || !spr || ss < 0x40 || !prom || ps < 0x200) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 256; i++) {   // (MAME espial_state::palette)
		const uint8_t c0 = prom[i], c1 = prom[i + 256];
		const int r = 0x21 * (c0 & 1) + 0x47 * ((c0 >> 1) & 1) + 0x97 * ((c0 >> 2) & 1);
		const int gg = 0x21 * ((c0 >> 3) & 1) + 0x47 * (c1 & 1) + 0x97 * ((c1 >> 1) & 1);
		const int bl = 0x47 * ((c1 >> 2) & 1) + 0x97 * ((c1 >> 3) & 1);
		s_pens[i] = (uint32_t)(r << 16 | gg << 8 | bl);
	}
	{
		static const uint32_t pc[2] = { 0, 4 };
		static const uint32_t cx[8] = { 0, 1, 2, 3, 64, 65, 66, 67 }, cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sx[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 };
		static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
		const uint32_t psp[2] = { 0, ss / 2 * 8 };
		const rbx_gfx_layout lc = { 8, 8, 2, pc, cx, cy, 128 }, ls = { 16, 16, 2, psp, sx, sy, 256 };
		if (rbx_gfx_decode(&s_gchr, &lc, tiles, ts) || rbx_gfx_decode(&s_gspr, &ls, spr, ss / 2)) {
			rbx_fail("%s: out of memory", g->set);
			es_exit();
			return -1;
		}
	}
	static const char *const tags[4] = { "IN0", "DSW1", "IN1", "IN2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(tags[i]);
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 128, 4, 0);   // (0.50)
	s_ay.port_a_write = ay_porta_w;
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(256, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		es_exit();
		return -1;
	}
	es_reset();
	return 0;
}

static int es_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "espial", &b, (uint32_t)offsetof(struct espial_state, state_end));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		s_main = m;
		s_sub = s;
		cpu_hooks();
	}
	return rc ? -1 : 0;
}

static int es_save(void *ctx) { return es_state(ctx, 0); }
static int es_load(void *ctx) { return es_state(ctx, 1); }

const rbx_driver rbx_drv_espial = { "Orca Espial", es_init, es_exit, es_reset, es_frame, es_save, es_load,
                                    es_supported, es_render, NULL };
