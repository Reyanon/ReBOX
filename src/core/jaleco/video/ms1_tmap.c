/*  Jaleco Mega System 1 tilemap chip (ms1_tmap.h). Ported from MAME 0.289 src/mame/jaleco/ms1_tmap.cpp
    (BSD-3-Clause, copyright-holders: Luca Elia, AJR): the layer is 8 pages of 8x8 tiles or 32 pages of 16x16 tiles
    (each 256 x 256), arranged by the scroll flag's size bits; MAME's scan_8x8 / scan_16x16 mappers and its tilemap
    scroll and flip drawn a line at a time, a tile (its 8 pixels of the line) at a time.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "ms1_tmap.h"
#include "../../rbx.h"

static inline int wrap(int v, int n) { return v < 0 ? n - (-v) % n : v % n; }

// one line of a layer: where its tiles are (MAME tilemap: effective scroll (dx = dy = 0) with the flip around the
// visible area's centre, 256 x 256)
typedef struct {
	int small, W, rbase, rodd, fy, cshift, px0, flip;
} tline;

static void line_setup(const ms1_tmap_t *t, int scrollx, int scrolly, int flag, int flip, int y, tline *l)
{
	const int small = (flag >> 4) & 1, sz = flag & 3;
	// pixel sizes (MAME m_tilemap[small][sz])
	static const int w16[4] = { 4096, 2048, 1024, 512 }, h16[4] = { 512, 1024, 2048, 4096 };
	static const int w8[4] = { 2048, 1024, 1024, 512 }, h8[4] = { 256, 512, 512, 1024 };
	const int W = small ? w8[sz] : w16[sz], H = small ? h8[sz] : h16[sz];
	const int ncols = W / 8;
	const int yv = wrap(!flip ? -scrolly : 256 - H - (0 - scrolly), H);
	const int py = wrap(y - yv, H);
	const int ly = flip ? H - 1 - py : py;
	const int xv = wrap(!flip ? -scrollx : 256 - W - (0 - scrollx), W);
	const int row = ly >> 3;
	l->small = small;
	l->W = W;
	l->fy = ly & 7;
	l->cshift = 16 - t->color_bits;
	l->flip = flip;
	l->px0 = (0 - xv) & (W - 1);   // (the layer's pixel at screen x 0, before the flip)
	if (small) {   // scan_8x8: idx = col * 32 + rbase
		l->rbase = (row / 32) * 1024 * (ncols / 32) + (row % 32);
		l->rodd = 0;
	} else {       // scan_16x16: ((col / 2) * 16 + rbase) words, tile code * 4 + rodd + (col & 1) * 2
		l->rbase = ((row / 2) / 16) * 256 * (ncols / 32) + ((row / 2) % 16);
		l->rodd = row & 1;
	}
}

// the tile of column col on the line: its 8 pixels (pixel k in bits 31 - 4k .. 28 - 4k) and its pen base
static inline uint32_t tile_px(const ms1_tmap_t *t, const uint16_t *ram, const tline *l, int col, uint16_t *pb)
{
	uint32_t tile;
	uint16_t code;
	if (l->small) {
		code = ram[(col * 32 + l->rbase) & 0x1fff];
		tile = (uint32_t)(code & 0xfff) * t->f8;
	} else {
		code = ram[((col >> 1) * 16 + l->rbase) & 0x1fff];
		tile = (uint32_t)(code & 0xfff) * 4 + (uint32_t)(l->rodd + (col & 1) * 2);
	}
	*pb = (uint16_t)(t->colorbase + (code >> l->cshift) * 16);
	const uint8_t *p = t->gfx + rbx_wrap(tile, t->n) * 32 + l->fy * 4;
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

// the line a tile at a time: OPAQUE 0 = every pixel (transparent ones 0x8000 | pen), 1 = the opaque ones only
static inline void line_tiles(const ms1_tmap_t *t, const uint16_t *ram, const tline *l, uint16_t *d, int opaque)
{
	const int W = l->W;
	int px = l->px0;
	for (int x = 0; x < 256;) {
		int cnt, fx, col;
		if (!l->flip) {   // (pixels fx .. 7 of the tile, left to right)
			col = px >> 3;
			fx = px & 7;
			cnt = 8 - fx;
		} else {          // (pixels fx .. 0 of the mirrored column)
			const int lx = W - 1 - px;
			col = lx >> 3;
			fx = lx & 7;
			cnt = fx + 1;
		}
		if (cnt > 256 - x)
			cnt = 256 - x;
		uint16_t b;
		uint32_t w = tile_px(t, ram, l, col, &b);
		uint16_t *o = d + x;
		x += cnt;
		px = (px + cnt) & (W - 1);
		if (opaque && w == 0xffffffffu)
			continue;
		if (!l->flip) {
			w <<= 4 * fx;
			for (int k = 0; k < cnt; k++, w <<= 4) {
				const int pix = (int)(w >> 28);
				if (!opaque)
					o[k] = pix == 15 ? (uint16_t)(0x8000 | (b + 15)) : (uint16_t)(b + pix);
				else if (pix != 15)
					o[k] = (uint16_t)(b + pix);
			}
		} else {
			w >>= 28 - 4 * fx;
			for (int k = 0; k < cnt; k++, w >>= 4) {
				const int pix = (int)(w & 15);
				if (!opaque)
					o[k] = pix == 15 ? (uint16_t)(0x8000 | (b + 15)) : (uint16_t)(b + pix);
				else if (pix != 15)
					o[k] = (uint16_t)(b + pix);
			}
		}
	}
}

void ms1_tmap_line(const ms1_tmap_t *t, const uint16_t *ram, int scrollx, int scrolly, int flag, int flip, int y,
                   uint16_t *d)
{
	if (!t->n) {
		for (int x = 0; x < 256; x++)
			d[x] = 0xffff;
		return;
	}
	tline l;
	line_setup(t, scrollx, scrolly, flag, flip, y, &l);
	line_tiles(t, ram, &l, d, 0);
}

void ms1_tmap_draw(const ms1_tmap_t *t, const uint16_t *ram, int scrollx, int scrolly, int flag, int flip, int y,
                   uint16_t *d)
{
	if (!t->n)
		return;
	tline l;
	line_setup(t, scrollx, scrolly, flag, flip, y, &l);
	line_tiles(t, ram, &l, d, 1);
}
