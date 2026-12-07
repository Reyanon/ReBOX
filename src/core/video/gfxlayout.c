/*  MAME gfx_layout decoding and prio_transpen (gfxlayout.h).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "gfxlayout.h"

#include <stdlib.h>
#include <string.h>

// (ADR-521) the byte-aligned layouts: every plane's 8 pixels of a row in one ROM byte, most significant bit first
// (planes, rows and the character step on byte boundaries, x in runs of 8 consecutive bits). A byte's bits spread
// to the 8 pixels by a table, a plane at a time: the same pixels as the bit loop below, which tested each pixel's
// bit of each plane with 64-bit sums (lordgun's 21 MB of tiles and sprites: 10 s of the Vita's driver init)
static int byte_aligned(const rbx_gfx_layout *l)
{
	if (l->width % 8 || l->planes > 8 || l->charincrement % 8)
		return 0;
	for (int p = 0; p < l->planes; p++)
		if (l->planeoffs[p] % 8)
			return 0;
	for (int y = 0; y < l->height; y++)
		if (l->yoffs[y] % 8)
			return 0;
	for (int x = 0; x < l->width; x++)
		if (l->xoffs[x] != l->xoffs[x & ~7] + (uint32_t)(x & 7) || l->xoffs[x & ~7] % 8)
			return 0;
	return 1;
}
static void decode_bytes(rbx_gfx *g, const rbx_gfx_layout *l, const uint8_t *rom, uint32_t n)
{
	// (32-bit halves, as the Vita's ARM shifts them in one instruction: lo = pixels 0-3 from bits 7-4, hi = pixels 4-7
	// from bits 3-0; byte i of each the pixel's bit, in memory order)
	uint32_t lo[256], hi[256];
	for (int b = 0; b < 256; b++) {
		uint8_t px[8];
		for (int i = 0; i < 8; i++)
			px[i] = (uint8_t)((b >> (7 - i)) & 1);
		memcpy(&lo[b], px, 4);
		memcpy(&hi[b], px + 4, 4);
	}
	const int w = l->width, h = l->height, np = l->planes, groups = w / 8;
	const size_t px = (size_t)w * h;
	uint32_t po[8];   // (the planes' byte offsets, the most significant plane first)
	for (int p = 0; p < np; p++)
		po[p] = l->planeoffs[p] >> 3;
	for (uint32_t c = 0; c < n; c++) {
		uint8_t *d = g->pix + (size_t)c * px;
		const uint64_t base = (uint64_t)c * l->charincrement;
		uint32_t any = 0;
		for (int y = 0; y < h; y++)
			for (int k = 0; k < groups; k++, d += 8) {
				const uint8_t *s = rom + ((base + l->yoffs[y] + l->xoffs[k * 8]) >> 3);
				uint32_t a = 0, b = 0;
				for (int p = 0; p < np; p++) {
					const uint8_t v = s[po[p]];
					a = a << 1 | lo[v];
					b = b << 1 | hi[v];
				}
				memcpy(d, &a, 4);
				memcpy(d + 4, &b, 4);
				any |= a | b;
			}
		g->used[c] = any != 0;
	}
}

int rbx_gfx_decode(rbx_gfx *g, const rbx_gfx_layout *l, const uint8_t *rom, uint32_t size)
{
	memset(g, 0, sizeof(*g));
	uint32_t n = (uint32_t)(((uint64_t)size * 8) / l->charincrement);
	if (!n)
		return -1;
	size_t px = (size_t)l->width * l->height;
	g->pix = (uint8_t *)malloc((size_t)n * px + n);
	if (!g->pix)
		return -1;
	g->used = g->pix + (size_t)n * px;
	g->count = n;
	g->width = l->width;
	g->height = l->height;
	if (byte_aligned(l)) {
		decode_bytes(g, l, rom, n);
		return 0;
	}
	for (uint32_t c = 0; c < n; c++) {
		uint8_t *d = g->pix + (size_t)c * px, any = 0;
		uint64_t base = (uint64_t)c * l->charincrement;
		for (int y = 0; y < l->height; y++)
			for (int x = 0; x < l->width; x++) {
				uint8_t v = 0;
				for (int p = 0; p < l->planes; p++) {
					uint64_t b = base + l->planeoffs[p] + l->yoffs[y] + l->xoffs[x];
					if (rom[b >> 3] & (0x80 >> (b & 7)))
						v |= (uint8_t)(1 << (l->planes - 1 - p));
				}
				d[y * l->width + x] = v;
				any |= v;
			}
		g->used[c] = any != 0;
	}
	return 0;
}

void rbx_gfx_free(rbx_gfx *g)
{
	free(g->pix);
	memset(g, 0, sizeof(*g));
}

void rbx_gfx_prio_transpen(const rbx_gfx *g, uint32_t code, uint16_t color_base, int flipx, int flipy, int sx, int sy,
                           uint16_t *bm, uint8_t *pri, int pitch, int bw, int bh, uint32_t pmask)
{
	code %= g->count;
	if (!g->used[code])
		return;
	pmask |= 1u << 31;   // (MAME: the high bit of the mask is implicitly on: a pixel a sprite drew keeps the later ones out)
	const int w = g->width, h = g->height;
	int x0 = sx < 0 ? -sx : 0, x1 = sx + w > bw ? bw - sx : w;
	int y0 = sy < 0 ? -sy : 0, y1 = sy + h > bh ? bh - sy : h;
	if (x0 >= x1 || y0 >= y1)
		return;
	const uint8_t *t = g->pix + (size_t)code * w * h;
	for (int y = y0; y < y1; y++) {
		const uint8_t *row = t + (flipy ? h - 1 - y : y) * w;
		uint16_t *d = bm + (sy + y) * pitch + sx;
		uint8_t *p = pri + (sy + y) * pitch + sx;
		for (int x = x0; x < x1; x++) {
			uint8_t pen = row[flipx ? w - 1 - x : x];
			if (pen) {
				if (!((1u << (p[x] & 0x1f)) & pmask))
					d[x] = (uint16_t)(color_base + pen);
				p[x] = 31;
			}
		}
	}
}
