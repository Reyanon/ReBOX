/*  Orca Funky Bee hardware: Funky Bee (and its bootleg), Sky Lancer (and the Esco licence).
    Ported from MAME 0.289 src/mame/orca/funkybee.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari).
    One Z80 at 3.072 MHz (the vblank IRQ, HOLD), an AY-3-8912 at 1.5 MHz (port A: the DIPs). The screen: a 32 x 32
    tilemap of 2 bpp 8 x 8 tiles scrolled horizontally, 16 sprites of 8 x 32, two columns of 32 tiles (the side
    panels) drawn over everything; a LS259 latch selects the graphics bank and the flip. 32 colours from a PROM,
    236 x 224 of 256 x 256 at 60 Hz, drawn once a frame at the vblank (MAME's screen update).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3072000u
#define AY_HZ 1500000u
#define FRAME_CYC (CPU_HZ / 60)
#define LINES 256
#define AY_FRAME (AY_HZ / 60)
#define AY_DIV 4
#define VIS_X0 12
#define VIS_W 236
#define VIS_H 224

static uint8_t *s_rom, *s_prom;
static uint32_t s_rom_size;
static uint8_t *s_mem;                    // ram (0x800), videoram (0x2000), colorram (0x2000) (calloc)
static uint8_t *s_snap;                   // videoram + colorram at the vblank (calloc)
static uint8_t *s_chr, *s_spr;            // decoded pixels: 2 banks x 512 tiles x 64, 2 banks x 128 sprites x 256 (calloc)
static int s_port[4];
static uint8_t s_in0_mask, s_dsw_mask;    // (the bits with a field: MAME reads the others 0)
static z80 s_cpu;
static ay8910_t s_ay;
static int32_t s_mix[1024];

#define RAM (s_mem)
#define VRAM (s_mem + 0x800)
#define CRAM (s_mem + 0x2800)
#define MEM_SIZE 0x4800

static struct funkybee_state {
	uint8_t latch;                        // LS259 outputs (bit 0 flip, 5 graphics bank)
	uint8_t scrollx;                      // (as MAME's tilemap scroll: negated when written flipped)
	uint8_t snap_latch, snap_scroll;
	int irq;
	unsigned long t;
	uint8_t state_end;
} b;

// MAME gfx_layout decode, 2 planes { 0, 4 }, x { 0, 1, 2, 3, 64 + 0 .. 3 }, rows of 8 bits (sprites: 4 groups of 8
// rows 16 bytes apart)
static void decode(const uint8_t *src, uint8_t *dst, int count, int h, int bytes)
{
	static const int xo[8] = { 0, 1, 2, 3, 64, 65, 66, 67 };
	for (int c = 0; c < count; c++)
		for (int y = 0; y < h; y++) {
			const int yo = ((y >> 3) * 16 + (y & 7)) * 8;
			for (int x = 0; x < 8; x++) {
				int v = 0;
				for (int p = 0; p < 2; p++) {
					const int bit = c * bytes * 8 + p * 4 + xo[x] + yo;
					v = (v << 1) | ((src[bit >> 3] >> (7 - (bit & 7))) & 1);
				}
				dst[(c * h + y) * 8 + x] = (uint8_t)v;
			}
		}
}

static void put_tile(uint16_t *bm, int pitch, const uint8_t *g, int h, int pen, int flipx, int flipy, int sx, int sy)
{
	for (int y = 0; y < h; y++) {
		const int dy = sy + y;
		if (dy < 0 || dy >= VIS_H)
			continue;
		const uint8_t *r = g + (flipy ? h - 1 - y : y) * 8;
		for (int x = 0; x < 8; x++) {
			const int dx = sx + x - VIS_X0;
			if (dx < 0 || dx >= VIS_W)
				continue;
			const uint8_t p = r[flipx ? 7 - x : x];
			if (p)
				bm[dy * pitch + dx] = (uint16_t)(pen + p);
		}
	}
}

static void fb_render(void)
{
	for (int i = 0; i < 32; i++) {
		const uint8_t c = s_prom[i];
		const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
		const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
		const int bl = 0x47 * ((c >> 6) & 1) + 0x97 * ((c >> 7) & 1);
		rbx_video.palette[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	const uint8_t *vr = s_snap, *cr = s_snap + 0x2000;
	const int flip = b.snap_latch & 1, bank = (b.snap_latch >> 5) & 1;
	const uint8_t *chr = s_chr + bank * 512 * 64, *spr = s_spr + bank * 128 * 256;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	// the tilemap (MAME tilemap_t::draw, flipped about the visible area's centre when the screen is)
	const int s = b.snap_scroll;
	for (int y = 0; y < VIS_H; y++) {
		const int ty = flip ? 255 - ((y + 32) & 255) : y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int sx = x + VIS_X0;
			const int tx = flip ? 255 - ((sx - 4 - s) & 255) : (sx + s) & 255;
			const int idx = (ty >> 3) * 256 + (tx >> 3);
			const int code = vr[idx] + ((cr[idx] & 0x80) << 1);
			d[x] = (uint16_t)((cr[idx] & 3) * 4 + chr[(code * 8 + (ty & 7)) * 8 + (tx & 7)]);
		}
	}
	// the sprites
	for (int offs = 0x0f; offs >= 0; offs--) {
		const int o2 = offs + 0x1e00;
		const int attr = vr[o2];
		const int code = ((attr >> 2) | ((attr & 2) << 5)) & 127;
		const int color = cr[o2 + 0x10] & 3;
		int sy = 224 - cr[o2];
		int flipx = 0;
		if (flip) {
			sy += 32;
			flipx = 1;
		}
		put_tile(bm, pitch, spr + code * 256, 32, 16 + color * 4, flipx, attr & 1, vr[o2 + 0x10], sy);
	}
	// the two columns
	for (int offs = 0x1f; offs >= 0; offs--) {
		const int sy = flip ? 248 - offs * 8 : offs * 8;
		put_tile(bm, pitch, chr + vr[0x1c00 + offs] * 64, 8, (cr[0x1f10] & 3) * 4, flip, flip,
		         flip ? vr[0x1f1f] : vr[0x1f10], sy);
		put_tile(bm, pitch, chr + vr[0x1d00 + offs] * 64, 8, (cr[0x1f11] & 3) * 4, flip, flip,
		         flip ? vr[0x1f1e] : vr[0x1f11], sy);
	}
}

static uint8_t port_r(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0; }

static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x5000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x8000 && a < 0x8800)
		return RAM[a & 0x7ff];
	if (a >= 0xa000 && a < 0xc000)
		return VRAM[a & 0x1fff];
	if (a >= 0xc000 && a < 0xe000)
		return CRAM[a & 0x1fff];
	switch (a) {
	case 0xf800: return port_r(0) & s_in0_mask;
	case 0xf801: return port_r(1) & 0x1f;
	case 0xf802: return port_r(2) & 0x1f;
	}
	return 0xff;
}
static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		RAM[a & 0x7ff] = v;
	else if (a >= 0xa000 && a < 0xc000)
		VRAM[a & 0x1fff] = v;
	else if (a >= 0xc000 && a < 0xe000)
		CRAM[a & 0x1fff] = v;
	else if (a == 0xe000)
		b.scrollx = (b.latch & 1) ? (uint8_t)-v : v;
	else if (a >= 0xe800 && a <= 0xe807) {
		const int bit = a & 7;
		b.latch = (uint8_t)((b.latch & ~(1 << bit)) | ((v & 1) << bit));
	}
}
static uint8_t io_in(z80 *z, uint8_t p)
{
	(void)z;
	return p == 0x02 ? ay8910_data_r(&s_ay) : 0xff;
}
static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 1)
		ay8910_write(&s_ay, p, v);
}
static uint8_t ay_pa(void *u) { (void)u; return port_r(3) & s_dsw_mask; }

static void fb_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	for (int l = 0; l < LINES; l++) {
		const unsigned long end = b.t + FRAME_CYC / LINES;
		z80_run(&s_cpu, end, &b.irq, 1);
		b.t = end;
		const uint32_t clocks = (uint32_t)((l + 1) * AY_FRAME / LINES - l * AY_FRAME / LINES);
		const int n = ay8910_render(&s_ay, clocks, s_mix, 1024);
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);   // (ay8910_render adds to the buffer)
	}
	rbx_video_wait_idle();
	memcpy(s_snap, VRAM, 0x4000);
	b.snap_latch = b.latch;
	b.snap_scroll = b.scrollx;
	rbx_video_frame_done();
	b.irq = 1;   // (irq0_line_hold)
}

static void cpu_setup(void)
{
	s_cpu.read_byte = mem_r;
	s_cpu.write_byte = mem_w;
	s_cpu.port_in = io_in;
	s_cpu.port_out = io_out;
	s_cpu.userdata = NULL;
	s_cpu.op_rom = NULL;
	s_cpu.read_map = NULL;
}

static void fb_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_mem, 0, MEM_SIZE);
	memset(s_snap, 0, 0x4000);
	z80_init(&s_cpu);
	cpu_setup();
	s_cpu.int_data = 0xff;
	b.t = s_cpu.cyc;
	ay8910_reset(&s_ay);
}

static int fb_supported(const char *machine) { return !strcmp(machine, "funkybee"); }

static void fb_exit(void)
{
	rbx_video_wait_idle();
	free(s_mem);
	free(s_snap);
	free(s_chr);
	free(s_spr);
	s_mem = s_snap = s_chr = s_spr = NULL;
}

static int fb_init(const rbx_game *g)
{
	uint32_t n1 = 0, n2 = 0, np = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *g1 = rbx_region("gfxbank1", &n1), *g2 = rbx_region("gfxbank2", &n2);
	s_prom = rbx_region("proms", &np);
	if (!s_rom || !g1 || !g2 || n1 < 0x2000 || n2 < 0x2000 || !s_prom || np < 32) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const char *const tags[4] = { "IN0", "IN1", "IN2", "DSW" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(tags[i]);
	s_in0_mask = 0x3b;
	s_dsw_mask = !strcmp(g->set, "skylancr") ? 0xbf : 0xff;   // (Sky Lancer: no field at DSW bit 6)
	s_mem = calloc(1, MEM_SIZE);
	s_snap = calloc(1, 0x4000);
	s_chr = calloc(2 * 512 * 64, 1);
	s_spr = calloc(2 * 128 * 256, 1);
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 128, AY_DIV, 0);   // (route 0.50)
	s_ay.port_a_read = ay_pa;
	if (!s_mem || !s_snap || !s_chr || !s_spr || rbx_audio_setup(ay8910_rate(&s_ay)) ||
	    rbx_video_setup(VIS_W, VIS_H, 32)) {
		rbx_fail("%s: out of memory", g->set);
		fb_exit();
		return -1;
	}
	decode(g1, s_chr, 512, 8, 16);
	decode(g2, s_chr + 512 * 64, 512, 8, 16);
	decode(g1, s_spr, 128, 32, 64);
	decode(g2, s_spr + 128 * 256, 128, 32, 64);
	fb_reset();
	return 0;
}

static int fb_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "funkybee", &b, (uint32_t)offsetof(struct funkybee_state, state_end));
	rc |= rbx_state_io(ctx, "mem", s_mem, MEM_SIZE);
	rc |= rbx_state_io(ctx, "snap", s_snap, 0x4000);
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	z80 c = s_cpu;
	rc |= rbx_state_io(ctx, "cpu", &c, sizeof(c));
	if (!rc && load) {
		s_cpu = c;
		cpu_setup();
	}
	return rc ? -1 : 0;
}

static int fb_save(void *ctx) { return fb_state_io(ctx, 0); }
static int fb_load(void *ctx) { return fb_state_io(ctx, 1); }

const rbx_driver rbx_drv_funkybee = { "Orca Funky Bee", fb_init, fb_exit, fb_reset, fb_frame, fb_save, fb_load,
                                      fb_supported, fb_render, NULL };
