/*  Vector display (vector.h): the point list of MAME's vector_device (src/devices/video/vector.cpp, BSD-3-Clause,
    copyright-holders: Brad Oliver, Aaron Giles, Bernd Wiebelt, Allard van der Bas) drawn into an RGB555 bitmap.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "vector.h"

#include <stdlib.h>
#include <string.h>

void rbx_vector_palette(uint32_t *palette)
{
	for (int i = 0; i < 32768; i++) {
		const int r = (i >> 10) & 31, g = (i >> 5) & 31, b = i & 31;
		palette[i] = (uint32_t)(((r << 3) | (r >> 2)) << 16 | ((g << 3) | (g >> 2)) << 8 | ((b << 3) | (b >> 2)));
	}
}

// a + b per 5-bit channel, saturated
static inline uint16_t add555(uint16_t a, uint16_t b)
{
	uint32_t r = (a & 0x7c00u) + (b & 0x7c00u);
	uint32_t g = (a & 0x03e0u) + (b & 0x03e0u);
	uint32_t bl = (a & 0x001fu) + (b & 0x001fu);
	if (r > 0x7c00u) r = 0x7c00u;
	if (g > 0x03e0u) g = 0x03e0u;
	if (bl > 0x001fu) bl = 0x001fu;
	return (uint16_t)(r | g | bl);
}

// Liang-Barsky: the part of (x0,y0)-(x1,y1) within [0, w) x [0, h) (pixel units); 0 = none
static int clip_line(double *x0, double *y0, double *x1, double *y1, double w, double h)
{
	double t0 = 0.0, t1 = 1.0;
	const double dx = *x1 - *x0, dy = *y1 - *y0;
	const double p[4] = { -dx, dx, -dy, dy };
	const double q[4] = { *x0, w - *x0, *y0, h - *y0 };
	for (int i = 0; i < 4; i++) {
		if (p[i] == 0.0) {
			if (q[i] < 0.0)
				return 0;
			continue;
		}
		const double r = q[i] / p[i];
		if (p[i] < 0.0) {
			if (r > t1) return 0;
			if (r > t0) t0 = r;
		} else {
			if (r < t0) return 0;
			if (r < t1) t1 = r;
		}
	}
	const double ax = *x0 + t0 * dx, ay = *y0 + t0 * dy;
	const double bx = *x0 + t1 * dx, by = *y0 + t1 * dy;
	*x0 = ax; *y0 = ay; *x1 = bx; *y1 = by;
	return 1;
}

static void draw_line(uint16_t *bm, int pitch, int bw, int bh, double fx0, double fy0, double fx1, double fy1, uint16_t c)
{
	if (!clip_line(&fx0, &fy0, &fx1, &fy1, (double)bw, (double)bh))
		return;
	int x0 = (int)fx0, y0 = (int)fy0, x1 = (int)fx1, y1 = (int)fy1;
	if (x0 >= bw) x0 = bw - 1;
	if (x1 >= bw) x1 = bw - 1;
	if (y0 >= bh) y0 = bh - 1;
	if (y1 >= bh) y1 = bh - 1;
	if (x0 < 0) x0 = 0;
	if (x1 < 0) x1 = 0;
	if (y0 < 0) y0 = 0;
	if (y1 < 0) y1 = 0;
	const int dx = abs(x1 - x0), dy = -abs(y1 - y0);
	const int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? pitch : -pitch;
	int err = dx + dy;
	uint16_t *p = bm + y0 * pitch + x0;
	int n = (dx > -dy ? dx : -dy) + 1;
	while (n--) {
		*p = add555(*p, c);
		const int e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			p += sx;
		}
		if (e2 <= dx) {
			err += dx;
			p += sy;
		}
	}
}

void rbx_vector_draw(const rbx_vpoint *list, int count, const rbx_vector_frame *f, uint16_t *bitmap, int pitch)
{
	for (int y = 0; y < f->bh; y++)
		memset(bitmap + y * pitch, 0, (size_t)f->bw * 2);
	// beam units (16.16) to pixels: MAME's normalized (x - xoffs) / (65536 * width) times the bitmap's size
	const double sx = (double)f->bw / (65536.0 * f->vis_w), sy = (double)f->bh / (65536.0 * f->vis_h);
	const double ox = (double)f->vis_x0, oy = (double)f->vis_y0;
	int32_t lastx = 0, lasty = 0;
	for (int i = 0; i < count; i++) {
		const rbx_vpoint *pt = &list[i];
		if (pt->intensity) {
			const int in = pt->intensity;
			const int r = (int)(((pt->col >> 16) & 0xff) * in / 255) >> 3;
			const int g = (int)(((pt->col >> 8) & 0xff) * in / 255) >> 3;
			const int b = (int)((pt->col & 0xff) * in / 255) >> 3;
			const uint16_t c = (uint16_t)(r << 10 | g << 5 | b);
			if (c) {
				double x0 = ((double)lastx - ox) * sx, y0 = ((double)lasty - oy) * sy;
				double x1 = ((double)pt->x - ox) * sx, y1 = ((double)pt->y - oy) * sy;
				if (f->flip_x) {
					x0 = f->bw - x0;
					x1 = f->bw - x1;
				}
				if (f->flip_y) {
					y0 = f->bh - y0;
					y1 = f->bh - y1;
				}
				draw_line(bitmap, pitch, f->bw, f->bh, x0, y0, x1, y1, c);
			}
		}
		lastx = pt->x;
		lasty = pt->y;
	}
}
