/*  Fuuki sprite hardware (FG-2, FG-3). Ported from MAME src/mame/fuuki/fuukispr.cpp, fuukifg2.cpp, fuukifg3.cpp
    (BSD-3-Clause, copyright-holders: Luca Elia, David Haywood, Paul Priest).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "fuukispr.h"

#include <string.h>

// layout_16x16x8: planes { 0..3, 16..19 }, x { STEP4(0,4), STEP4(32,4), STEP4(64,4), STEP4(96,4) }, rows of 128 bits.
// Pixel k of a 32-bit group: its high nibble is nibble k of the group's first two bytes, its low one of the last two
void fuuki_decode_16x16x8(uint8_t *g, uint32_t size)
{
	uint8_t o[256];
	for (uint32_t t = 0; t + 256 <= size; t += 256) {
		const uint8_t *s = g + t;
		for (int i = 0; i < 64; i++, s += 4) {   // (64 groups of 4 pixels)
			uint8_t *d = o + i * 4;
			d[0] = (uint8_t)((s[0] & 0xf0) | (s[2] >> 4));
			d[1] = (uint8_t)((s[0] << 4) | (s[2] & 0x0f));
			d[2] = (uint8_t)((s[1] & 0xf0) | (s[3] >> 4));
			d[3] = (uint8_t)((s[1] << 4) | (s[3] & 0x0f));
		}
		memcpy(g + t, o, 256);
	}
}

static inline uint32_t wrap(uint32_t v, uint32_t n) { return v < n ? v : n ? v % n : 0; }

// gfx prio_transpen / prio_zoom_transpen: pmask (with bit 31) against the priority map, which becomes 0x1f
static void spr_tile(const fuukispr_t *c, uint16_t *bm, int pitch, uint8_t *pri, int w, uint32_t code, uint32_t colour,
                     int flipx, int flipy, int sx, int sy, uint32_t scalex, uint32_t scaley, uint32_t pmask, int y0, int y1,
                     int zoom)
{
	const uint8_t *g = c->gfx + wrap(code, c->ntiles) * 128;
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
	if (ex > w)
		ex = w;
	if (ey > y1)
		ey = y1;
	const uint16_t base = (uint16_t)(c->colbase + colour * 16);
	for (int y = sy; y < ey; y++, yidx += dy) {
		const uint8_t *row = g + (yidx >> 16) * 8;
		uint16_t *d = bm + y * pitch;
		uint8_t *pp = pri + y * w;
		int xidx = xbase;
		for (int x = sx; x < ex; x++, xidx += dx) {
			const int px = xidx >> 16;
			const uint8_t v = row[px >> 1];
			const uint8_t pen = (px & 1) ? (v & 15) : (v >> 4);
			if (pen != 15) {
				if (!((pmask >> (pp[x] & 0x1f)) & 1))
					d[x] = (uint16_t)(base + pen);
				pp[x] = 0x1f;
			}
		}
	}
}

void fuukispr_draw(const fuukispr_t *c, const uint16_t *sp, uint16_t *bm, int pitch, uint8_t *pri, int w, int y0, int y1)
{
	for (int offs = 0x1000 - 4; offs >= 0; offs -= 4) {
		const uint16_t data0 = sp[offs + 0];
		if ((data0 >> 10) & 1)
			continue;
		const uint16_t data1 = sp[offs + 1], attr = sp[offs + 2];
		uint32_t code = sp[offs + 3];
		if (c->banked) {   // spr_tile_cb
			const uint32_t bank = (code & 0xc000) >> 14;
			const uint32_t looked = ((c->tilebank & 0xffff0000) >> (16 + bank * 4)) & 0xf;
			code = (code & 0x3fff) + looked * 0x4000;
		}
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
				if (py < y1 && py + 17 > y0 && px < w && px + 17 > 0)
					spr_tile(c, bm, pitch, pri, w, code, colour, flipx, flipy, px, py, scalex, scaley, pmask, y0, y1, zoom);
				code++;
			}
	}
}
