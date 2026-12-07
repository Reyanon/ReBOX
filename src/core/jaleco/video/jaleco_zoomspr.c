/*  Jaleco zoomable sprite generator (jaleco_zoomspr.h). Ported from MAME 0.289 src/mame/jaleco/jaleco_zoomspr.cpp
    (BSD-3-Clause, copyright-holders: Luca Elia); the tile scaling is MAME's drawgfxzoom_core (src/emu/drawgfxt.ipp,
    BSD-3-Clause, copyright-holders: Nicola Salmoria, Aaron Giles).
    Sprites are made of up to 16 x 16 tiles of 16x16, zoomed; pen 15 is transparent, pen 0 may shadow (the palette's
    shadow half).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "jaleco_zoomspr.h"
#include "../../rbx.h"

#include <string.h>

// one tile, its scaled size and steps given (dx, dy: the source step a destination pixel, 16.16, before the flips)
static void tile_draw(const jzspr_t *z, const jzspr_dest *d, uint32_t code, uint16_t cb, int flipx, int flipy, int destx,
                      int desty, uint32_t dstwidth, uint32_t dstheight, int32_t dx, int32_t dy, int shadow)
{
	int32_t destendx = destx + (int32_t)dstwidth - 1;
	if (destx > 255 || destendx < 0)
		return;
	int32_t destendy = desty + (int32_t)dstheight - 1;
	if (desty > d->clip_y1 || destendy < d->clip_y0)
		return;
	int32_t srcx = 0;
	if (destx < 0) {
		srcx = (0 - destx) * dx;
		destx = 0;
	}
	if (destendx > 255)
		destendx = 255;
	int32_t srcy = 0;
	if (desty < d->clip_y0) {
		srcy = (d->clip_y0 - desty) * dy;
		desty = d->clip_y0;
	}
	if (destendy > d->clip_y1)
		destendy = d->clip_y1;
	if (flipx) {
		srcx = (int32_t)(dstwidth - 1) * dx - srcx;
		dx = -dx;
	}
	if (flipy) {
		srcy = (int32_t)(dstheight - 1) * dy - srcy;
		dy = -dy;
	}
	const uint8_t *g = z->gfx + rbx_wrap(code, z->n) * 128;
	const uint16_t sh = z->shadow_add;
	const int n = destendx - destx + 1;
	uint8_t pens[16];
	int lastrow = -1;
	uint16_t *dst = d->bmp + (desty - d->clip_y0) * d->pitch + destx;
	for (int32_t y = desty; y <= destendy; y++, dst += d->pitch) {
		const int r = srcy >> 16;
		srcy += dy;
		if (r != lastrow) {
			lastrow = r;
			const uint8_t *row = g + r * 8;
			uint32_t w0, w1;
			memcpy(&w0, row, 4);
			memcpy(&w1, row + 4, 4);
			if ((w0 & w1) == 0xffffffffu) {   // (all 16 pixels pen 15)
				pens[0] = 0xff;
				continue;
			}
			for (int i = 0; i < 8; i++) {
				pens[i * 2] = row[i] >> 4;
				pens[i * 2 + 1] = row[i] & 15;
			}
		} else if (pens[0] == 0xff)
			continue;
		int32_t cx = srcx;
		if (shadow) {
			for (int x = 0; x < n; x++, cx += dx) {
				const int pen = pens[cx >> 16];
				if (pen == 15)
					continue;
				if (pen == 0) {
					if (dst[x] < sh)
						dst[x] = (uint16_t)(dst[x] + sh);
				} else
					dst[x] = (uint16_t)(cb + pen);
			}
		} else {
			for (int x = 0; x < n; x++, cx += dx) {
				const int pen = pens[cx >> 16];
				if (pen != 15)
					dst[x] = (uint16_t)(cb + pen);
			}
		}
	}
}

static inline void tile_dims(uint32_t scalex, uint32_t scaley, uint32_t *w, uint32_t *h, int32_t *dx, int32_t *dy)
{
	*w = (scalex * 16 + 0x8000) >> 16;
	*h = (scaley * 16 + 0x8000) >> 16;
	*dx = *w ? (int32_t)((16u << 16) / *w) : 0;
	*dy = *h ? (int32_t)((16u << 16) / *h) : 0;
}

void jzspr_tile(const jzspr_t *z, const jzspr_dest *d, uint32_t code, uint32_t color, int flipx, int flipy, int destx,
                int desty, uint32_t scalex, uint32_t scaley, int shadow)
{
	if (!z->n)
		return;
	uint32_t w, h;
	int32_t dx, dy;
	tile_dims(scalex, scaley, &w, &h, &dx, &dy);
	if (w < 1 || h < 1)
		return;
	tile_draw(z, d, code, (uint16_t)(z->colorbase + 16 * (color % z->colors)), flipx, flipy, destx, desty, w, h, dx, dy,
	          shadow);
}

static inline int shrink16(int fact) { return ((16 << 16) * (fact & 0x01ff)) >> 7; }
static inline int sext(int v, int bits) { return (v ^ (1 << (bits - 1))) - (1 << (bits - 1)); }

void jzspr_parse(const jzspr_t *z, const uint16_t *source, uint32_t words, jzspr_list *l)
{
	const uint16_t *const finish = source + words;
	l->n = 0;
	for (; source < finish && l->n < JZSPR_MAX; source += 8) {
		const uint16_t size = source[0];
		if ((size >> 12) & 1)
			continue;
		const uint16_t attr = source[7];
		int xzoom, yzoom, sx, sy, flipx, flipy;
		if (z->bigrun) {
			yzoom = (source[1] >> 8) & 0xff;
			xzoom = source[1] & 0xff;
			sx = source[2];
			sy = source[3];
			flipx = (sx >> 12) & 1;
			flipy = (sy >> 12) & 1;
			sx = sext(sx & 0x1ff, 9);
			sy = sext(sy & 0x1ff, 9);
		} else {
			xzoom = source[1];
			yzoom = source[2];
			flipx = (xzoom >> 12) & 1;
			flipy = (yzoom >> 12) & 1;
			sx = sext(source[3] & 0x7ff, 11);
			sy = sext(source[4] & 0x7ff, 11);
		}
		const int xdim = shrink16(xzoom), ydim = shrink16(yzoom);
		if ((xdim >> 16) == 0 || (ydim >> 16) == 0)
			continue;
		jzspr_ent *e = &l->e[l->n];
		const int xnum = (size & 0x0f) + 1, ynum = ((size & 0xf0) >> 4) + 1;
		sx *= 65536;
		sy *= 65536;
		if (!z->bigrun)
			sy -= ydim * ynum;   // (the position of the last line given)
		int xscale = xdim >> 4, yscale = ydim >> 4;
		if (xscale & 0xffff) xscale += (1 << 16) >> 4;
		if (yscale & 0xffff) yscale += (1 << 16) >> 4;
		tile_dims((uint32_t)xscale, (uint32_t)yscale, &e->w, &e->h, &e->dx, &e->dy);
		if (e->w < 1 || e->h < 1)
			continue;
		e->sx = sx;
		e->sy = sy;
		e->xdim = xdim;
		e->ydim = ydim;
		e->xnum = (uint8_t)xnum;
		e->ynum = (uint8_t)ynum;
		e->flipx = (uint8_t)flipx;
		e->flipy = (uint8_t)flipy;
		e->pri = (uint8_t)((attr & 0x700) >> 8);
		e->shadow = (uint8_t)((attr >> 12) & 1);
		e->code = source[6];
		e->cb = (uint16_t)(z->colorbase + 16 * ((attr & 0x007fu) % z->colors));
		// (the lines its tiles may cover)
		e->ymin = sy >> 16;
		e->ymax = ((sy + (ynum - 1) * ydim) >> 16) + (int)e->h - 1;
		l->n++;
	}
}

void jzspr_draw_list(const jzspr_t *z, const jzspr_dest *d, const jzspr_list *l, int priority1, int priority2)
{
	if (!z->n)
		return;
	// (high sprites: those whose colour code has bit 7, which the 7-bit code never has)
	if ((priority1 >= 16) | (priority2 >= 16))
		return;
	priority1 &= 0xf;
	priority2 &= 0xf;
	const int min_priority = priority1 < priority2 ? priority1 : priority2;
	const int max_priority = priority1 < priority2 ? priority2 : priority1;
	for (int i = 0; i < l->n; i++) {
		const jzspr_ent *e = &l->e[i];
		if (e->pri < min_priority || e->pri > max_priority || e->ymin > d->clip_y1 || e->ymax < d->clip_y0)
			continue;
		const int xnum = e->xnum, ynum = e->ynum;
		const int xstart = e->flipx ? xnum - 1 : 0, xend = e->flipx ? -1 : xnum, xinc = e->flipx ? -1 : 1;
		const int ystart = e->flipy ? ynum - 1 : 0, yend = e->flipy ? -1 : ynum, yinc = e->flipy ? -1 : 1;
		uint32_t code = e->code;
		for (int y = ystart; y != yend; y += yinc) {
			const int ty = (e->sy + y * e->ydim) >> 16;
			if (ty > d->clip_y1 || ty + (int)e->h - 1 < d->clip_y0) {
				code += (uint32_t)xnum;
				continue;
			}
			for (int x = xstart; x != xend; x += xinc)
				tile_draw(z, d, code++, e->cb, e->flipx, e->flipy, (e->sx + x * e->xdim) >> 16, ty, e->w, e->h, e->dx,
				          e->dy, e->shadow);
		}
	}
}

void jzspr_draw(const jzspr_t *z, const jzspr_dest *d, int priority1, int priority2, const uint16_t *source, uint32_t words)
{
	static jzspr_list l;   // (one drawing thread: the boards that draw in bands parse once and use jzspr_draw_list)
	for (uint32_t o = 0; o < words; o += JZSPR_MAX * 8) {   // (in the RAM's order)
		const uint32_t n = words - o < JZSPR_MAX * 8 ? words - o : JZSPR_MAX * 8;
		jzspr_parse(z, source + o, n, &l);
		jzspr_draw_list(z, d, &l, priority1, priority2);
	}
}
