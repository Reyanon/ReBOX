/*  Zilec's Blue Print hardware (Blue Print, Saturn, Grasspin). Ported from MAME 0.289 src/mame/jaleco/blueprnt.cpp
    (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    Two Z80s: the main one at 3.5 MHz (IRQ at vblank), the sound one at 1.25 MHz (IRQ 240 times a second, an NMI with
    each command) with two AY-3-8910s (1.25 MHz: the command latch on port B, the DIP switch copy the main CPU reads
    written to port A; 625 kHz: the DIP switches on ports A and B). Video: one 32x32 column-ordered tilemap of 8x8
    2 bpp tiles with a scroll a column and two priorities around 8x16 3 bpp sprites; no colour PROMs (the tile colour
    code holds the RGB bits). 256 x 224 at 59.19 Hz (5 MHz pixel clock, 320 x 264).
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

#define MAIN_HZ 3500000
#define SND_HZ 1250000
#define AY1_HZ 1250000
#define AY2_HZ 625000
#define FPS_MHZ 59186   // (5 MHz / 320 / 264)
#define LINES 264
#define VIS_Y0 16
#define VIS_H 224
#define SND_IRQ_MHZ 240000

static int s_grasspin;
static const uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_gchr, s_gspr;
static uint32_t s_pens[520];
static int s_port[4];   // P1 P2 DILSW1 DILSW2
static ay8910_t s_ay1, s_ay2;
static z80 s_main, s_sub;
static int32_t s_mix[2048], s_mix2[2048];   // (the two AYs' samples, summed as far as both have come)
static int s_mix_n, s_mix2_n;

static struct blueprnt_state {
	uint8_t ram[0x800], sram[0x400], vram[0x400], color[0x400], scroll[0x100], spr[0x100];
	uint8_t latch, dipsw, gfx_bank, flip;
	int main_irq, snd_irq;
	uint32_t snd_irq_acc;
	uint64_t frac_m, frac_s, frac_a1, frac_a2;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x400], color[0x400], scroll[0x100], spr[0x100], gfx_bank, flip;
} *s_snap;

// ---- the main CPU ----
static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x8800)
		return b.ram[a - 0x8000];
	if (a >= 0x9000 && a < 0x9800)
		return b.vram[a & 0x3ff];
	if (a >= 0xa000 && a < 0xa100)
		return b.scroll[a & 0xff];
	if (a >= 0xb000 && a < 0xb100)
		return b.spr[a & 0xff];
	if (a >= 0xf000 && a < 0xf800)
		return b.color[a & 0x3ff];
	switch (a) {
	case 0xc000: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xc001: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xc003: return s_grasspin ? (uint8_t)((b.dipsw & 0x7f) | 0x80) : b.dipsw;
	}
	return 0;
}
static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800) b.ram[a - 0x8000] = v;
	else if (a >= 0x9000 && a < 0x9800) b.vram[a & 0x3ff] = v;
	else if (a >= 0xa000 && a < 0xa100) b.scroll[a & 0xff] = v;
	else if (a >= 0xb000 && a < 0xb100) b.spr[a & 0xff] = v;
	else if (a >= 0xf000 && a < 0xf800) b.color[a & 0x3ff] = v;
	else if (a == 0xd000) {   // (the command, with an NMI to the sound CPU)
		b.latch = v;
		z80_gen_nmi(&s_sub);
	} else if (a == 0xe000) {
		b.flip = (~v & 2) ? 1 : 0;
		b.gfx_bank = (v >> 2) & 1;
	}
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) {   // (0x0000-0x0fff and 0x2000-0x2fff, each mirrored once above)
		const uint32_t o = (a & 0x2000) | (a & 0x0fff);
		return o < s_srom_size ? s_srom[o] : 0;
	}
	if (a < 0x4400)
		return b.sram[a - 0x4000];
	if (a == 0x6002)
		return ay8910_data_r(&s_ay1);
	if (a == 0x8002)
		return ay8910_data_r(&s_ay2);
	return 0;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4400)
		b.sram[a - 0x4000] = v;
	else if (a == 0x6000 || a == 0x6001)
		ay8910_write(&s_ay1, a & 1, v);
	else if (a == 0x8000 || a == 0x8001)
		ay8910_write(&s_ay2, a & 1, v);
}
static uint8_t ay1_b_r(void *u) { (void)u; return b.latch; }
static void ay1_a_w(void *u, uint8_t v) { (void)u; b.dipsw = v; }
static uint8_t ay2_a_r(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[2]); }
static uint8_t ay2_b_r(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[3]); }

// ---- video ----
// the tile pixel at screen (x, y): its pen (0 = clear) and in *hi its priority (MAME's category, colour bit 7)
static inline uint16_t tile_pixel(int x, int y, int *hi)
{
	const int flip = s_snap->flip;
	// (MAME's flipped tilemap: the column and the scroll mirrored, tilemap.cpp effective_colscroll)
	const int lx = flip ? 255 - x : x, c = lx >> 3;
	const int ly = flip ? 255 - ((y - s_snap->scroll[(32 - c) & 0xff]) & 255) : (y + s_snap->scroll[(30 - c) & 0xff]) & 255;
	const int ti = (31 - c) * 32 + (ly >> 3);   // (TILEMAP_SCAN_COLS_FLIP_X)
	const uint8_t attr = s_snap->color[ti];
	// the upper bank bit comes from the tile read before (the one before in the other direction when flipped)
	const int bank = s_snap->color[(ti + (flip ? 32 : -32)) & 0x3ff] & 0x40;
	const uint32_t code = s_snap->vram[ti] + (bank ? s_snap->gfx_bank * 0x100u : 0);
	const uint8_t p = s_gchr.pix[rbx_wrap(code, s_gchr.count) * 64 + (ly & 7) * 8 + (lx & 7)];
	*hi = attr >> 7;
	return p ? (uint16_t)((attr & 0x7f) * 4 + p) : 0;
}

static void bp_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			int hi;
			const uint16_t pen = tile_pixel(x, VIS_Y0 + y, &hi);
			d[x] = hi ? 0 : pen;   // (pen 0: black)
		}
	}
	int flipy = 0;
	for (int offs = 0; offs < 0x100; offs += 4) {
		const uint8_t *r = s_snap->spr + offs;
		int sx = r[3], sy = 240 - r[0];
		int flipx = (r[2] & 0x40) != 0;
		if (flip) {
			sx = 248 - sx;
			sy = 240 - sy;
			flipx = !flipx;
			flipy = !flipy;
		}
		// (slightly misplaced, regardless of the flip)
		const int x0 = 2 + sx, y0 = sy - 1 - VIS_Y0;
		const uint8_t *t = s_gspr.pix + rbx_wrap(r[1], s_gspr.count) * 128;
		for (int yy = 0; yy < 16; yy++) {
			const int yv = y0 + yy;
			if (yv < 0 || yv >= VIS_H)
				continue;
			const uint8_t *row = t + (flipy ? 15 - yy : yy) * 8;
			for (int xx = 0; xx < 8; xx++) {
				const int xv = x0 + xx;
				const uint8_t p = row[flipx ? 7 - xx : xx];
				if (p && xv >= 0 && xv < 256)
					bm[yv * pitch + xv] = (uint16_t)(0x200 + p);
			}
		}
		flipy = (r[2] & 0x80) != 0;   // (the flip y bit applies to the next sprite)
	}
	for (int y = 0; y < VIS_H; y++) {   // the high-priority tiles over the sprites
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			int hi;
			const uint16_t pen = tile_pixel(x, VIS_Y0 + y, &hi);
			if (hi && pen)
				d[x] = pen;
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->color, b.color, sizeof(b.color));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	s_snap->gfx_bank = b.gfx_bank;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void bp_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 240) {
			vblank_capture();
			b.main_irq = 1;
		}
		b.snd_irq_acc += SND_IRQ_MHZ;   // (a 240 Hz timer, free of the frame)
		if (b.snd_irq_acc >= (uint32_t)FPS_MHZ * LINES) {
			b.snd_irq_acc -= (uint32_t)FPS_MHZ * LINES;
			b.snd_irq = 1;
		}
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&b.frac_m, MAIN_HZ, FPS_MHZ, LINES), &b.main_irq, 1);
		z80_run(&s_sub, s_sub.cyc + (unsigned long)rbx_line_cycles(&b.frac_s, SND_HZ, FPS_MHZ, LINES), &b.snd_irq, 1);
		const uint32_t c1 = (uint32_t)rbx_line_cycles(&b.frac_a1, AY1_HZ, FPS_MHZ, LINES);
		const uint32_t c2 = (uint32_t)rbx_line_cycles(&b.frac_a2, AY2_HZ, FPS_MHZ, LINES);
		s_mix_n += ay8910_render(&s_ay1, c1, s_mix + s_mix_n, 2048 - s_mix_n);
		s_mix2_n += ay8910_render(&s_ay2, c2, s_mix2 + s_mix2_n, 2048 - s_mix2_n);
	}
	const int n = s_mix_n < s_mix2_n ? s_mix_n : s_mix2_n;
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i] + s_mix2[i]);
	// (a sample one chip made ahead of the other waits for the next frame)
	memmove(s_mix, s_mix + n, sizeof(int32_t) * (size_t)(s_mix_n - n));
	memmove(s_mix2, s_mix2 + n, sizeof(int32_t) * (size_t)(s_mix2_n - n));
	s_mix_n -= n;
	s_mix2_n -= n;
	memset(s_mix + s_mix_n, 0, sizeof(int32_t) * (size_t)(2048 - s_mix_n));
	memset(s_mix2 + s_mix2_n, 0, sizeof(int32_t) * (size_t)(2048 - s_mix2_n));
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
	s_sub.port_out = no_out;   // (port 0x02: an NMI mask maybe, unconnected in MAME)
}

static void ay_hooks(void)
{
	s_ay1.port_b_read = ay1_b_r;
	s_ay1.port_a_write = ay1_a_w;
	s_ay2.port_a_read = ay2_a_r;
	s_ay2.port_b_read = ay2_b_r;
}

static void bp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_main);
	z80_init(&s_sub);
	s_main.int_data = s_sub.int_data = 0xff;
	cpu_hooks();
	ay8910_reset(&s_ay1);
	ay8910_reset(&s_ay2);
	memset(s_mix, 0, sizeof(s_mix));
	memset(s_mix2, 0, sizeof(s_mix2));
	s_mix_n = s_mix2_n = 0;
}

static int bp_supported(const char *machine) { return !strcmp(machine, "blueprnt") || !strcmp(machine, "grasspin"); }

static void bp_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchr);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
}

static int bp_init(const rbx_game *g)
{
	s_grasspin = !strcmp(g->machine, "grasspin");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	uint32_t cs = 0, ss = 0;
	const uint8_t *chr = rbx_region("gfx1", &cs), *spr = rbx_region("gfx2", &ss);
	if (!s_rom || !s_srom || !chr || cs < 0x10 || !spr || ss < 0x30) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 520; i++) {   // (MAME blueprnt_state::palette)
		uint8_t pen;
		if (i < 0x200)   // tiles: pixel bit 0 = colour bits 0-2, bit 1 = bits 3-5 (both: OR), colour bit 6 = intensity
			pen = (uint8_t)(((i & 0x100) >> 5) | ((i & 2) ? (i & 0xe0) >> 5 : 0) | ((i & 1) ? (i & 0x1c) >> 2 : 0));
		else
			pen = (uint8_t)(i - 0x200);
		const int lv = (pen & 8) ? 0xbf : 0xff;
		const int r = (pen & 1) * lv, gg = ((pen >> 2) & 1) * lv, bl = ((pen >> 1) & 1) * lv;
		s_pens[i] = (uint32_t)(r << 16 | gg << 8 | bl);
	}
	{
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
		static const uint32_t y16[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120 };
		const uint32_t pc[2] = { cs / 2 * 8, 0 }, psp[3] = { ss / 3 * 2 * 8, ss / 3 * 8, 0 };
		const rbx_gfx_layout lc = { 8, 8, 2, pc, x8, y16, 64 }, ls = { 8, 16, 3, psp, x8, y16, 128 };
		if (rbx_gfx_decode(&s_gchr, &lc, chr, cs / 2) || rbx_gfx_decode(&s_gspr, &ls, spr, ss / 3)) {
			rbx_fail("%s: out of memory", g->set);
			bp_exit();
			return -1;
		}
	}
	static const char *const tags[4] = { "P1", "P2", "DILSW1", "DILSW2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(tags[i]);
	// (the same output rate: 1.25 MHz / 8 / 4 = 625 kHz / 8 / 2)
	ay8910_init(&s_ay1, AY8910_TYPE_AY8910, AY1_HZ, AY8910_LEGACY_OUTPUT, 64, 4, 0);   // (0.25)
	ay8910_init(&s_ay2, AY8910_TYPE_AY8910, AY2_HZ, AY8910_LEGACY_OUTPUT, 64, 2, 0);
	ay_hooks();
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay1)) || rbx_video_setup(256, VIS_H, 520)) {
		rbx_fail("%s: out of memory", g->set);
		bp_exit();
		return -1;
	}
	bp_reset();
	return 0;
}

static int bp_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "blueprnt", &b, (uint32_t)offsetof(struct blueprnt_state, state_end));
	rc |= rbx_state_io(ctx, "ay1", &s_ay1, ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay2", &s_ay2, ay8910_state_size());
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		s_main = m;
		s_sub = s;
		cpu_hooks();
		ay_hooks();
	}
	return rc ? -1 : 0;
}

static int bp_save(void *ctx) { return bp_state(ctx, 0); }
static int bp_load(void *ctx) { return bp_state(ctx, 1); }

const rbx_driver rbx_drv_blueprnt = { "Jaleco Blue Print", bp_init, bp_exit, bp_reset, bp_frame, bp_save, bp_load,
                                      bp_supported, bp_render, NULL };
