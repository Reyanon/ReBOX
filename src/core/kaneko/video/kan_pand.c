/*  Kaneko PANDORA sprite generator. Ported from MAME 0.289 src/mame/kaneko/kan_pand.cpp (BSD-3-Clause,
    copyright-holders: David Haywood).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "kan_pand.h"
#include "../../rbx.h"

#include <stdlib.h>
#include <string.h>

int kan_pand_init(kan_pand *p, const rbx_gfx *gfx, int color_base, int xoffset, int yoffset)
{
	free(p->bm);
	memset(p, 0, sizeof(*p));
	p->bm = (uint16_t *)calloc(2 * 256 * 256, sizeof(uint16_t));
	p->gfx = gfx;
	p->color_base = color_base;
	p->xoffset = xoffset;
	p->yoffset = yoffset;
	return p->bm ? 0 : -1;
}

void kan_pand_exit(kan_pand *p)
{
	free(p->bm);
	p->bm = NULL;
}

void kan_pand_reset(kan_pand *p)
{
	memset(&p->st, 0, sizeof(p->st));   // (MAME device_start: bg_pen 0, flip off; device_reset: RAM 0, clear on)
	p->st.clear_bitmap = 1;
	memset(p->bm, 0, sizeof(uint16_t) * 2 * 256 * 256);
}

static inline int sext9(int v)
{
	v &= 0x1ff;
	return (v & 0x100) ? v - 0x200 : v;
}

static void draw(kan_pand *p, uint16_t *bm)
{
	const uint8_t *s = p->st.spriteram;
	const uint32_t count = p->gfx->count;
	int x = 0, y = 0;
	for (int offs = 0; offs < 0x1000; offs += 8) {
		int dx = s[offs + 4], dy = s[offs + 5];
		const uint8_t col = s[offs + 3], attr = s[offs + 7];
		int fx = (attr >> 7) & 1, fy = (attr >> 6) & 1;
		const uint32_t tile = ((attr & 0x3fu) << 8) + s[offs + 6];
		if (col & 1) dx |= 0x100;
		if (col & 2) dy |= 0x100;
		if (col & 4) {
			x += dx;
			y += dy;
		} else {
			x = dx;
			y = dy;
		}
		int sx = x, sy = y;
		if (p->st.flip) {
			sx = 240 - sx;
			sy = 240 - sy;
			fx = !fx;
			fy = !fy;
		}
		sx = sext9(sx + p->xoffset);
		sy = sext9(sy + p->yoffset);
		if (!count || sx <= -16 || sx > 255 || sy <= -16 || sy > 255)
			continue;
		const uint8_t *src = p->gfx->pix + (size_t)(tile % count) * 256;   // (MAME gfx element wrap)
		const uint16_t base = (uint16_t)(p->color_base + (col >> 4) * 16);
		for (int yy = 0; yy < 16; yy++) {
			const int py = sy + yy;
			if (py < 0 || py > 255)
				continue;
			const uint8_t *row = src + (fy ? 15 - yy : yy) * 16;
			uint16_t *d = bm + py * 256;
			for (int xx = 0; xx < 16; xx++) {
				const int px = sx + xx;
				if (px < 0 || px > 255)
					continue;
				const uint8_t c = row[fx ? 15 - xx : xx];
				if (c)
					d[px] = (uint16_t)(base + c);
			}
		}
	}
}

void kan_pand_eof(kan_pand *p)
{
	p->st.buffer ^= 1;
	uint16_t *bm = p->bm + (uint32_t)p->st.buffer * 256 * 256;
	if (p->st.clear_bitmap)
		for (int i = 0; i < 256 * 256; i++)
			bm[i] = p->st.bg_pen;
	draw(p, bm);
}

int kan_pand_state_io(kan_pand *p, void *ctx)
{
	int rc = rbx_state_io(ctx, "pand", &p->st, sizeof(p->st));
	rc |= rbx_state_io(ctx, "pand_bm", p->bm, (uint32_t)(sizeof(uint16_t) * 2 * 256 * 256));
	return rc;
}
