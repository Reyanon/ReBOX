/*  Fuuki FG-2 boards (Go Go! Mile Smile, Gyakuten!! Puzzle Bancho). Ported from MAME src/mame/fuuki/fuukifg2.cpp,
    fuukitmap.cpp, fuukispr.cpp (BSD-3-Clause, copyright-holders: Luca Elia, Paul Priest).
    A 68000 at 16 MHz; three tilemaps (16x16x4, 16x16x8, 8x8x4 double-buffered; their order from a register), zooming
    sprites of 16x16x4 tiles with 4 priorities against the layers, xRGB_555 palette of 8192; IRQ 1 at line 248, 3 at
    the vblank, 5 at a programmed line (the raster effects: the screen drawn up to that line with the registers of then,
    MAME's update_partial). A Z80 at 6 MHz with a YM2203, a YM3812 (its IRQ) and an OKI M6295 (banked).
    320x240 of 256 lines at 60 Hz. (Flip screen not done.)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/okim6295.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 16000000
#define Z80_CLOCK 6000000
#define YM_CLOCK 3580000
#define VIS_W 320
#define VIS_H 240
#define LINES 256
#define FRAME_MHZ 60000

static uint8_t *s_rom, *s_zrom, *s_spr, *s_t[3], *s_okirom;
static uint32_t s_rom_size, s_zrom_size, s_spr_size, s_t_size[3], s_oki_size, s_nt[3], s_nspr;
static int s_port_sys, s_port_p1p2, s_port_dsw;

static struct fg2_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];          // 0x400000-0x40ffff
	uint16_t vram[4][0x1000];      // 0x500000-0x507fff (layers 0, 1; layer 2's two buffers)
	uint16_t spr[0x1000];          // 0x600000-0x601fff (mirror 0x608000)
	uint16_t pal[0x2000];          // 0x700000-0x703fff
	uint16_t vregs[0x10], unknown[2], priority;
	uint8_t zram[0x2000];
	uint8_t latch, zbank, okibank;
	int32_t oki_cur;
	uint32_t oki_frac, ym0_frac;
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static z80 s_z80;
static const uint8_t *s_zmap[256];
static int s_ym_irq;
static okim6295_t s_oki;
static int32_t *s_mix, *s_mix0, *s_okib, *s_ym0;   // (the YMs' samples made on the worker, taken at the frame's end)
static int s_lk[LINES], s_lk0[LINES], s_n0, s_ym0_cap;   // (the YM2203's rate: 6 times the YM3812's)
static int s_mix_n, s_mix_cap;

// the raster effects (MAME: update_partial at the level 5 IRQ): the screen in segments of lines, each with the
// registers of the time it was due and a copy of the tile RAM (a new copy only when it changed); drawn at the render
#define MAX_VCOPY 16
typedef struct {
	int16_t y0, y1;
	uint16_t vregs[0x10], priority;
	uint8_t vr;                    // its tile RAM copy
} fg2_seg;
typedef struct {
	fg2_seg seg[VIS_H];
	int nseg, ncopy;
	uint16_t vram[MAX_VCOPY][4][0x1000];
} fg2_frame_t;
static fg2_frame_t *s_fr[2];        // [0] the frame being run, [1] the one drawn (swapped at the vblank)
static int s_next_line;
static struct {
	uint16_t spr[0x1000];
	uint16_t pal[0x2000];
} *s_snap;
static uint8_t s_pri[VIS_W * VIS_H];

// ---- graphics ----
// layout_16x16x8 (planes { 0..3, 16..19 }, x { STEP4(0,4), STEP4(32,4), STEP4(64,4), STEP4(96,4) }, rows of 128 bits)
// to one byte a pixel, 256 a tile
static void decode_16x16x8(uint8_t *g, uint32_t size)
{
	static const int planes[8] = { 0, 1, 2, 3, 16, 17, 18, 19 };
	uint8_t o[256];
	for (uint32_t t = 0; t + 256 <= size; t += 256) {
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				const int base = y * 128 + (x >> 2) * 32 + (x & 3) * 4;
				uint8_t v = 0;
				for (int p = 0; p < 8; p++) {
					const int bit = base + planes[p];
					if (g[t + (uint32_t)(bit >> 3)] & (0x80 >> (bit & 7)))
						v |= (uint8_t)(0x80 >> p);
				}
				o[y * 16 + x] = v;
			}
		memcpy(g + t, o, 256);
	}
}

// ---- the 68000 ----
static void partial(int upto);
static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a == 0x800000) return (uint16_t)rbx_port_read(s_port_sys);
	if (a == 0x810000) return (uint16_t)rbx_port_read(s_port_p1p2);
	if (a == 0x880000) return (uint16_t)rbx_port_read(s_port_dsw);
	if (a >= 0x8c0000 && a <= 0x8c001f) return b.vregs[(a - 0x8c0000) >> 1];
	if (a >= 0x8d0000 && a <= 0x8d0003) return b.unknown[(a - 0x8d0000) >> 1];
	if (a == 0x8e0000) return b.priority;
	return 0xffff;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a & ~1u);
	return (uint8_t)((a & 1) ? w : w >> 8);
}
static void main_w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
#define COMBINE(x) ((x) = (uint16_t)((v & mask) | ((x) & ~mask)))
	if (a >= 0x8c0000 && a <= 0x8c001f) COMBINE(b.vregs[(a - 0x8c0000) >> 1]);
	else if (a >= 0x8d0000 && a <= 0x8d0003) COMBINE(b.unknown[(a - 0x8d0000) >> 1]);
	else if (a == 0x8e0000) COMBINE(b.priority);
	else if (a == 0x8a0000 && (mask & 0xff)) {   // sound_command_w: the latch, the Z80's NMI
		b.latch = (uint8_t)v;
		z80_gen_nmi(&s_z80);
	}
#undef COMBINE
}
static void main_w16(uint32_t a, uint16_t v) { main_w16m(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	main_w16m(a & ~1u, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
}

// ---- the Z80 ----
static void z_bank(void)
{
	for (int p = 0x80; p < 0x100; p++) {
		const uint32_t o = 0x8000 + (uint32_t)b.zbank * 0x8000 + (uint32_t)(p - 0x80) * 256;
		s_zmap[p] = o + 256 <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	return p ? p[a & 0xff] : 0xff;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x6000 && a < 0x8000)
		b.zram[a - 0x6000] = v;
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x11: return b.latch;
	case 0x50: case 0x51: return rbx_ym_read(1, port & 1);
	case 0x60: return oki_read(&s_oki);
	}
	return 0xff;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x00:   // sound_rombank_w
		if (v <= 2) {
			b.zbank = v;
			z_bank();
		}
		break;
	case 0x20:   // oki_banking_w: 256 KB banks
		b.okibank = (uint8_t)((v & 6) >> 1);
		s_oki.bank = (uint32_t)b.okibank * 0x40000;
		break;
	case 0x40: case 0x41: rbx_ym_write(0, port & 1, v); break;
	case 0x50: case 0x51: rbx_ym_write(1, port & 1, v); break;
	case 0x61: oki_write(&s_oki, v); break;
	}
}
static void ym_irq(int state) { s_ym_irq = state; }
static void z_start(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = s_zmap;
}
static void z_map(void)
{
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x60 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (int p = 0x60; p < 0x80; p++)
		s_zmap[p] = b.zram + (p - 0x60) * 256;
	z_bank();
}

// ---- the layers (fuukitmap_device::prepare / draw_layer), one line ----
static void layer_line(const fg2_seg *sg, const uint16_t (*vr)[0x1000], int l, int y, uint16_t sx, uint16_t sy, uint8_t pri,
                       uint16_t *d, uint8_t *pp)
{
	if (!s_nt[l])
		return;
	const uint16_t *vram = vr[l < 2 ? l : 2 | ((sg->vregs[0x1e / 2] & 0x40) >> 6)];
	if (l < 2) {   // 16x16, 64 x 32 tiles
		const int ty = (y + sy) & 511;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & 1023;
			int n = 16 - (tx & 15);
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t idx = (uint32_t)(ty >> 4) * 64 + (uint32_t)(tx >> 4);
			const uint16_t attr = vram[idx * 2 + 1];
			const uint32_t code = rbx_wrap(vram[idx * 2], s_nt[l]);
			const int py = (attr & 0x80) ? 15 - (ty & 15) : (ty & 15);
			const int fx = (attr & 0x40) != 0;
			const uint16_t base = (uint16_t)((l == 0 ? 0 : 0x400) + (attr & 0x3f) * 16);
			for (int k = 0, px0 = tx & 15; k < n; k++, px0++) {
				const int px = fx ? 15 - px0 : px0;
				uint8_t pen;
				if (l == 0) {
					const uint8_t v = s_t[0][code * 128 + (uint32_t)py * 8 + (uint32_t)(px >> 1)];
					pen = (px & 1) ? (v & 15) : (v >> 4);
					if (pen == 0x0f)
						continue;
				} else {
					pen = s_t[1][code * 256 + (uint32_t)py * 16 + (uint32_t)px];
					if (pen == 0xff)
						continue;
				}
				d[x + k] = (uint16_t)((base + pen) & 0x1fff);
				pp[x + k] |= pri;
			}
			x += n;
		}
	} else {   // 8x8, 64 x 32 tiles
		const int ty = (y + sy) & 255;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & 511;
			int n = 8 - (tx & 7);
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t idx = (uint32_t)(ty >> 3) * 64 + (uint32_t)(tx >> 3);
			const uint16_t attr = vram[idx * 2 + 1];
			const uint32_t code = rbx_wrap(vram[idx * 2], s_nt[2]);
			const int py = (attr & 0x80) ? 7 - (ty & 7) : (ty & 7);
			const int fx = (attr & 0x40) != 0;
			const uint16_t base = (uint16_t)(0xc00 + (attr & 0x3f) * 16);
			for (int k = 0, px0 = tx & 7; k < n; k++, px0++) {
				const int px = fx ? 7 - px0 : px0;
				const uint8_t v = s_t[2][code * 32 + (uint32_t)py * 4 + (uint32_t)(px >> 1)];
				const uint8_t pen = (px & 1) ? (v & 15) : (v >> 4);
				if (pen == 0x0f)
					continue;
				d[x + k] = (uint16_t)(base + pen);
				pp[x + k] |= pri;
			}
			x += n;
		}
	}
}

// the screen's lines up to upto (inclusive): a segment with the registers and tiles of now (MAME: update_partial)
static void partial(int upto)
{
	if (upto >= VIS_H)
		upto = VIS_H - 1;
	if (upto < s_next_line)
		return;
	fg2_frame_t *f = s_fr[0];
	fg2_seg *sg = &f->seg[f->nseg++];
	sg->y0 = (int16_t)s_next_line;
	sg->y1 = (int16_t)upto;
	memcpy(sg->vregs, b.vregs, sizeof(sg->vregs));
	sg->priority = b.priority;
	if (!f->ncopy || memcmp(f->vram[f->ncopy - 1], b.vram, sizeof(b.vram))) {
		if (f->ncopy == MAX_VCOPY)   // (the last copy rewritten: earlier segments see the new tiles; not seen yet)
			f->ncopy--;
		memcpy(f->vram[f->ncopy++], b.vram, sizeof(b.vram));
	}
	sg->vr = (uint8_t)(f->ncopy - 1);
	s_next_line = upto + 1;
}

// one line of the three layers (fuukitmap_device::prepare / draw_layer) from its segment
static void layers_line(const fg2_frame_t *f, const fg2_seg *sg, int y, uint16_t *d, uint8_t *pp)
{
	static const uint8_t pri_table[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const int pt = (sg->priority & 0x0f) < 6 ? (sg->priority & 0x0f) : 0;
	const int front = pri_table[pt][0], middle = pri_table[pt][1], back = pri_table[pt][2];
	const uint16_t *vr = sg->vregs;
	const uint16_t sy_off = (uint16_t)(vr[0xc / 2] - 0x1f3), sx_off = (uint16_t)(vr[0xe / 2] - 0x3f6);
	uint16_t sx[3], sy[3];
	sy[0] = (uint16_t)(vr[0] + sy_off);
	sx[0] = (uint16_t)(vr[1] + sx_off);
	sy[1] = (uint16_t)(vr[2] + sy_off);
	sx[1] = (uint16_t)(vr[3] + sx_off);
	sy[2] = vr[4];
	sx[2] = (uint16_t)(vr[5] + 0x10);
	const uint16_t (*vram)[0x1000] = f->vram[sg->vr];
	for (int x = 0; x < VIS_W; x++)
		d[x] = 0x800 * 4 - 1;
	memset(pp, 0, VIS_W);
	layer_line(sg, vram, back, y, sx[back], sy[back], 1, d, pp);
	layer_line(sg, vram, middle, y, sx[middle], sy[middle], 2, d, pp);
	layer_line(sg, vram, front, y, sx[front], sy[front], 4, d, pp);
}

// ---- the sprites (fuukispr_device::draw_sprites, with colpri_cb) ----
// gfx prio_transpen / prio_zoom_transpen: pmask (with bit 31) against the priority bitmap, which becomes 0x1f
static void spr_tile(uint32_t code, uint32_t colour, int flipx, int flipy, int sx, int sy, uint32_t scalex, uint32_t scaley,
                     uint32_t pmask, int y0, int y1, int zoom)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint8_t *g = s_spr + rbx_wrap(code, s_nspr) * 128;
	pmask |= 1u << 31;
	int dw = 16, dh = 16, dx = 1 << 16, dy = 1 << 16;
	if (zoom) {
		dw = (int)((scalex * 16 + 0x8000) >> 16);
		dh = (int)((scaley * 16 + 0x8000) >> 16);
		if (dw < 1 || dh < 1)
			return;
		dx = (16 << 16) / dw;
		dy = (16 << 16) / dh;
	}
	int xbase = 0, yidx = 0;
	if (flipx) {
		xbase = (dw - 1) * dx;
		dx = -dx;
	}
	if (flipy) {
		yidx = (dh - 1) * dy;
		dy = -dy;
	}
	int ex = sx + dw, ey = sy + dh;
	if (sx < 0) {
		xbase += -sx * dx;
		sx = 0;
	}
	if (sy < y0) {
		yidx += (y0 - sy) * dy;
		sy = y0;
	}
	if (ex > VIS_W)
		ex = VIS_W;
	if (ey > y1)
		ey = y1;
	for (int y = sy; y < ey; y++, yidx += dy) {
		const uint8_t *row = g + (yidx >> 16) * 8;
		uint16_t *d = bm + y * pitch;
		uint8_t *pp = s_pri + y * VIS_W;
		int xidx = xbase;
		for (int x = sx; x < ex; x++, xidx += dx) {
			const int px = xidx >> 16;
			const uint8_t v = row[px >> 1];
			const uint8_t pen = (px & 1) ? (v & 15) : (v >> 4);
			if (pen != 15) {
				if (!((pmask >> (pp[x] & 0x1f)) & 1))
					d[x] = (uint16_t)(0x800 + colour * 16 + pen);
				pp[x] = 0x1f;
			}
		}
	}
}

static void draw_sprites(int y0, int y1)
{
	const uint16_t *sp = s_snap->spr;
	for (int offs = 0x1000 - 4; offs >= 0; offs -= 4) {
		const uint16_t data0 = sp[offs + 0];
		if ((data0 >> 10) & 1)
			continue;
		const uint16_t data1 = sp[offs + 1], attr = sp[offs + 2];
		uint32_t code = sp[offs + 3];
		const int flipx = (data0 >> 11) & 1, flipy = (data1 >> 11) & 1;
		const int xnum = ((data0 >> 12) & 0xf) + 1, ynum = ((data1 >> 12) & 0xf) + 1;
		const int xzoom = 16 * 8 - (8 * ((attr >> 12) & 0xf)) / 2;
		const int yzoom = 16 * 8 - (8 * ((attr >> 8) & 0xf)) / 2;
		uint32_t pmask;
		switch ((attr >> 6) & 3) {
		case 3: pmask = 0xf0 | 0xcc | 0xaa; break;   // behind all layers
		case 2: pmask = 0xf0 | 0xcc; break;          // behind fg + middle layer
		case 1: pmask = 0xf0; break;                 // behind fg layer
		default: pmask = 0; break;
		}
		const uint32_t colour = attr & 0x3f;
		const int sx = (data0 & 0x1ff) - (data0 & 0x200), sy = (data1 & 0x1ff) - (data1 & 0x200);
		const int zoom = !(xzoom == 16 * 8 && yzoom == 16 * 8);
		const uint32_t scalex = (uint32_t)((0x10000 / 0x10 / 8) * (xzoom + 8)), scaley = (uint32_t)((0x10000 / 0x10 / 8) * (yzoom + 8));
		const int xs = flipx ? xnum - 1 : 0, xe = flipx ? -1 : xnum, xi = flipx ? -1 : 1;
		const int ys = flipy ? ynum - 1 : 0, ye = flipy ? -1 : ynum, yi = flipy ? -1 : 1;
		for (int y = ys; y != ye; y += yi)
			for (int x = xs; x != xe; x += xi) {
				const int px = zoom ? sx + (x * xzoom) / 8 : sx + x * 16;
				const int py = zoom ? sy + (y * yzoom) / 8 : sy + y * 16;
				if (py < y1 && py + 17 > y0)
					spr_tile(code, colour, flipx, flipy, px, py, scalex, scaley, pmask, y0, y1, zoom);
				code++;
			}
	}
}

#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const fg2_frame_t *f = s_fr[1];
	int k = 0;
	for (int y = y0; y < y1; y++) {
		while (k < f->nseg && f->seg[k].y1 < y)
			k++;
		if (k < f->nseg)
			layers_line(f, &f->seg[k], y, bm + y * pitch, s_pri + y * VIS_W);
	}
	draw_sprites(y0, y1);
}

static void fg2_render(void)
{
	for (int i = 0; i < 0x2000; i++) {   // xRGB_555
		const uint16_t c = s_snap->pal[i];
		const int r = (c >> 10) & 31, g = (c >> 5) & 31, bb = c & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bb << 3 | bb >> 2));
	}
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= BANDS)
			break;
		run_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int fg2_render_help(int helper)
{
	const int one = helper & 0x100;
	helper &= 0xff;
	if (helper < 1 || helper > 2 || !__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		for (;;) {
			const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
			if (bnd >= BANDS)
				break;
			run_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

// the vblank: the screen's last lines, the copy for the render, IRQ 3
static void vblank(void)
{
	partial(VIS_H - 1);
	s_next_line = 0;
	rbx_video_wait_idle();
	fg2_frame_t *t = s_fr[1];   // (the render's frame becomes the next one run)
	s_fr[1] = s_fr[0];
	s_fr[0] = t;
	t->nseg = t->ncopy = 0;
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	rbx_video_frame_done();
	m68k_bus_hold_irq(3);
}

static void fg2_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint32_t rate = rbx_ym_rate(1), rate0 = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H)
			vblank();
		if (line == 248)
			m68k_bus_hold_irq(1);
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		// the raster IRQ at the line's end, the screen drawn up to it first (screen time_until_pos takes the line modulo
		// the height: gogomile's 0xfffe is line 254)
		if (line == b.vregs[0x1c / 2] % LINES) {
			partial(line);
			m68k_bus_hold_irq(5);
		}
		const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		// (the YMs on the worker: their sample counts of the line now, the samples at the frame's end)
		int k = rbx_ym_advance(1, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		int k0 = rbx_ym_advance(0, clocks, s_ym0 + s_n0, s_ym0_cap - s_n0);
		if (k > s_mix_cap - s_mix_n) k = s_mix_cap - s_mix_n;
		if (k0 > s_ym0_cap - s_n0) k0 = s_ym0_cap - s_n0;
		s_lk[line] = k;
		s_lk0[line] = k0;
		for (int i = 0; i < k; i++) {   // the OKI held to the YM3812's samples (its commands come in the line)
			b.oki_frac += s_oki.rate;
			while (b.oki_frac >= rate) {
				b.oki_frac -= rate;
				b.oki_cur = oki_sample(&s_oki);
			}
			s_okib[s_mix_n + i] = b.oki_cur;
		}
		s_mix_n += k;
		s_n0 += k0;
	}
	rbx_ym_async_take(1, s_mix, s_mix_n);
	rbx_ym_async_take(0, s_ym0, s_n0);
	// the YM2203 at its own rate held to the YM3812's samples, line by line as they were made
	for (int line = 0, o = 0, o0 = 0; line < LINES; line++) {
		int j = o0;
		const int j_end = o0 + s_lk0[line];
		for (int i = 0; i < s_lk[line]; i++) {
			b.ym0_frac += rate0;
			while (b.ym0_frac >= rate && j < j_end) {
				b.ym0_frac -= rate;
				s_mix0[0] = s_ym0[j++];
			}
			s_mix[o + i] += s_mix0[0] + s_okib[o + i];
		}
		o += s_lk[line];
		o0 = j_end;
	}
	memset(s_ym0, 0, sizeof(int32_t) * (size_t)s_n0);
	s_n0 = 0;
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void fg2_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	s_ym_irq = 0;
	s_next_line = 0;
	s_fr[0]->nseg = s_fr[0]->ncopy = s_fr[1]->nseg = s_fr[1]->ncopy = 0;
	s_mix0[0] = 0;
	s_n0 = 0;
	z_map();
	z_start();
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	oki_reset(&s_oki);
	s_oki.bank = 0;
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void fg2_exit(void)
{
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix);
	s_mix = NULL;
	free(s_mix0);
	s_mix0 = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_ym0);
	s_ym0 = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_fr[0]);
	free(s_fr[1]);
	s_fr[0] = s_fr[1] = NULL;
	free(s_bp);   // (last: the render thread and the saves are done with it)
	s_bp = NULL;
}

static int fg2_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct fg2_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_spr = rbx_region("fuukispr", &s_spr_size);
	s_t[0] = rbx_region("tiles_l0", &s_t_size[0]);
	s_t[1] = rbx_region("tiles_l1", &s_t_size[1]);
	s_t[2] = rbx_region("tiles_l2", &s_t_size[2]);
	s_okirom = rbx_region("oki", &s_oki_size);
	if (!s_rom || !s_zrom || !s_spr || !s_t[0] || !s_t[1] || !s_t[2] || !s_okirom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_nt[0] = s_t_size[0] / 128;
	s_nt[1] = s_t_size[1] / 256;
	s_nt[2] = s_t_size[2] / 32;
	s_nspr = s_spr_size / 128;
	decode_16x16x8(s_t[1], s_t_size[1]);
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&b, 0, sizeof(b));
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	m68k_bus_map(0, 0x0fffff, s_rom, s_rom_size < 0x100000 ? s_rom_size : 0x100000, 1, 0);
	m68k_bus_map(0x400000, 0x40ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x500000, 0x507fff, b.vram, sizeof(b.vram), 1, 1);
	m68k_bus_map(0x600000, 0x601fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x608000, 0x609fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x700000, 0x703fff, b.pal, sizeof(b.pal), 1, 1);
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_p1p2 = rbx_port_find("P1_P2");
	s_port_dsw = rbx_port_find("DSW");
	s_snap = calloc(1, sizeof(*s_snap));
	s_fr[0] = (fg2_frame_t *)calloc(1, sizeof(fg2_frame_t));
	s_fr[1] = (fg2_frame_t *)calloc(1, sizeof(fg2_frame_t));
	s_mix0 = (int32_t *)calloc(1, sizeof(int32_t));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 38;   // (0.15)
	rbx_ym_config yc2;
	memset(&yc2, 0, sizeof(yc2));
	yc2.type = RBX_YM3812;
	yc2.clock = YM_CLOCK;
	yc2.gain[0] = 77;   // (0.30)
	yc2.irq = ym_irq;
	if (!s_snap || !s_fr[0] || !s_fr[1] || !s_mix0 || rbx_ym_init(0, &yc) || rbx_ym_init(1, &yc2) ||
	    rbx_ym_set_async(0, 1) || rbx_ym_set_async(1, 1)) {
		rbx_fail("%s: out of memory", g->set);
		fg2_exit();
		return -1;
	}
	oki_init(&s_oki, 1000000, 1, s_okirom, s_oki_size, 218);   // (1 MHz, pin 7 high, 0.85)
	s_mix_cap = (int)(rbx_ym_rate(1) / 50) + 256;
	s_ym0_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_ym0 = (int32_t *)calloc((size_t)s_ym0_cap, sizeof(int32_t));
	if (!s_mix || !s_okib || !s_ym0 || rbx_audio_setup(rbx_ym_rate(1)) || rbx_video_setup(VIS_W, VIS_H, 0x2000)) {
		rbx_fail("%s: out of memory", g->set);
		fg2_exit();
		return -1;
	}
	fg2_reset();
	return 0;
}

static int fg2_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	z80 z = s_z80;
	int32_t ymirq = s_ym_irq;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "fg2", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "ymirq", &ymirq, sizeof(ymirq));
	rc |= rbx_state_io(ctx, "oki", &s_oki.v, sizeof(s_oki.v));
	rc |= rbx_state_io(ctx, "okicmd", &s_oki.command, sizeof(s_oki.command));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		s_z80 = z;
		s_ym_irq = ymirq;
		s_oki.bank = (uint32_t)b.okibank * 0x40000;
		z_map();
		s_next_line = 0;
		s_fr[0]->nseg = s_fr[0]->ncopy = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int fg2_save(void *ctx) { return fg2_state(ctx, 0); }
static int fg2_load(void *ctx) { return fg2_state(ctx, 1); }
static int fg2_supported(const char *machine) { return !strcmp(machine, "fuuki16"); }

const rbx_driver rbx_drv_fuukifg2 = { "Fuuki FG-2", fg2_init, fg2_exit, fg2_reset, fg2_frame, fg2_save, fg2_load,
                                      fg2_supported, fg2_render, fg2_render_help };
