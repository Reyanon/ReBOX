/*  The Kaneko RLE sprite chip (SKNS-style sprites) for boards other than the Super Nova System (jchan.c). Ported from
    MAME 0.289 src/mame/kaneko/kaneko_rlespr.cpp (BSD-3-Clause, copyright-holders: David Haywood, Sylvain Glaize,
    Paul Priest, Olivier Galibert), the same way as suprnova.c's copy (that one stays as it is, ADR-210 hashes).
    The including file defines RLE_W / RLE_H (the visible area, the clip and the flip extents).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#define RLE_DECODE_SIZE 0x2000

typedef struct {
	const uint8_t *rom;          // the sprite ROM region
	uint32_t size, mask;         // (a power of two: the region mirrors)
	uint8_t *decode;             // RLE_DECODE_SIZE bytes
	uint16_t *bmp[2];            // RLE_W x RLE_H each, double buffered (kept between frames)
	int buffer;                  // (saved by the board)
	int kludge_x, kludge_y;      // (x 64)
} rlespr_t;

typedef struct { int min_x, max_x, min_y, max_y; } rle_rect;

static uint32_t rle_decode(rlespr_t *c, uint32_t romoffset, int size)
{
	uint32_t dec = 0;
	while (size > 0 && romoffset + 129 <= c->size) {   // (runs inside the ROM: memcpy / memset, the same bytes)
		const uint8_t code = c->rom[romoffset++];
		const int n = (code & 0x7f) + 1;
		size -= n;
		if (code & 0x80) {
			memcpy(c->decode + dec, c->rom + romoffset, (size_t)n);
			romoffset += (uint32_t)n;
		} else
			memset(c->decode + dec, c->rom[romoffset++], (size_t)n);
		dec += (uint32_t)n;
	}
	while (size > 0) {
		uint8_t code = c->rom[(romoffset++) & c->mask];
		size -= (code & 0x7f) + 1;
		if (code & 0x80) {
			code &= 0x7f;
			do {
				c->decode[(dec++) & (RLE_DECODE_SIZE - 1)] = c->rom[(romoffset++) & c->mask];
				code--;
			} while (code != 0xff);
		} else {
			const uint8_t val = c->rom[(romoffset++) & c->mask];
			do {
				c->decode[(dec++) & (RLE_DECODE_SIZE - 1)] = val;
				code--;
			} while (code != 0xff);
		}
	}
	return romoffset & ((1u << 27) - 1);
}

static uint32_t rle_skip(const rlespr_t *c, uint32_t romoffset, int size)
{
	while (size > 0) {
		const uint8_t code = c->rom[(romoffset++) & c->mask];
		size -= (code & 0x7f) + 1;
		romoffset += (code & 0x80) ? (uint32_t)(code & 0x7f) + 1 : 1;
	}
	return romoffset & ((1u << 27) - 1);
}

#define RZ_DECLS(step) \
	uint32_t zxs = 0x10000 - (zx_m); \
	uint32_t zxd = 0x10000 - (zx_s); \
	uint32_t zys = 0x10000 - (zy_m); \
	uint32_t zyd = 0x10000 - (zy_s); \
	uint32_t bxs = 0, bys = 0, xs, ys; \
	int xd, yd, old, old2; \
	int step_spr = step; \
	rle_rect clip; \
	clip.min_x = cr->min_x << 16; \
	clip.max_x = (cr->max_x + 1) << 16; \
	clip.min_y = cr->min_y << 16; \
	clip.max_y = (cr->max_y + 1) << 16; \
	sx = (int)((uint32_t)sx << 16); \
	sy = (int)((uint32_t)sy << 16); \
	x = (int)((uint32_t)x << 10); \
	y = (int)((uint32_t)y << 10); \
	(void)old2;

#define RZ_CLAMP_X_MIN() if (x < clip.min_x) { do { bxs += zxs; x = (int)((uint32_t)x + zxd); } while (x < clip.min_x); }
#define RZ_CLAMP_X_MAX() if (x >= clip.max_x) { do { bxs += zxs; x = (int)((uint32_t)x - zxd); } while (x >= clip.max_x); }
#define RZ_CLAMP_Y_MIN() if (y < clip.min_y) { do { bys += zys; y = (int)((uint32_t)y + zyd); } while (y < clip.min_y); \
	src += (bys >> 16) * (uint32_t)step_spr; }
#define RZ_CLAMP_Y_MAX() if (y >= clip.max_y) { do { bys += zys; y = (int)((uint32_t)y - zyd); } while (y >= clip.max_y); \
	src += (bys >> 16) * (uint32_t)step_spr; }
#define RZ_LOOP_X()      xs = bxs; xd = x; while (xs < (uint32_t)sx && xd < clip.max_x)
#define RZ_LOOP_X_FLIP() xs = bxs; xd = x; while (xs < (uint32_t)sx && xd >= clip.min_x)
#define RZ_LOOP_Y()      ys = bys; yd = y; while (ys < (uint32_t)sy && yd < clip.max_y)
#define RZ_LOOP_Y_FLIP() ys = bys; yd = y; while (ys < (uint32_t)sy && yd >= clip.min_y)
#define RZ_DRAW_PIXEL() { const uint8_t val = src[(xs >> 16) & 0x3f]; \
	if (val) bmp[(yd >> 16) * RLE_W + (xd >> 16)] = (uint16_t)(val + colour); }
#define RZ_X_DST(op) old = xd; do { xs += zxs; xd = (int)((uint32_t)xd op zxd); } while (!((xd ^ old) & ~0xffff));
#define RZ_Y_DST(op) old = yd; old2 = (int)ys; do { ys += zys; yd = (int)((uint32_t)yd op zyd); } while (!((yd ^ old) & ~0xffff)); \
	while ((ys ^ (uint32_t)old2) & ~0xffffu) { src += step_spr; old2 += 0x10000; }

#define RZ_BLIT(name, cx, cy, ly, lx, opx, opy) \
static void name(uint16_t *bmp, const rle_rect *cr, const uint8_t *src, int x, int y, int sx, int sy, uint16_t zx_m, \
                 uint16_t zx_s, uint16_t zy_m, uint16_t zy_s, int colour) \
{ \
	RZ_DECLS(sx) \
	cx() \
	cy() \
	ly() { \
		lx() { \
			RZ_DRAW_PIXEL() \
			RZ_X_DST(opx) \
		} \
		RZ_Y_DST(opy) \
	} \
}
RZ_BLIT(rle_blit_nf, RZ_CLAMP_X_MIN, RZ_CLAMP_Y_MIN, RZ_LOOP_Y, RZ_LOOP_X, +, +)
RZ_BLIT(rle_blit_fy, RZ_CLAMP_X_MIN, RZ_CLAMP_Y_MAX, RZ_LOOP_Y_FLIP, RZ_LOOP_X, +, -)
RZ_BLIT(rle_blit_fx, RZ_CLAMP_X_MAX, RZ_CLAMP_Y_MIN, RZ_LOOP_Y, RZ_LOOP_X_FLIP, -, +)
RZ_BLIT(rle_blit_fxy, RZ_CLAMP_X_MAX, RZ_CLAMP_Y_MAX, RZ_LOOP_Y_FLIP, RZ_LOOP_X_FLIP, -, -)
typedef void (*rle_blit_fn)(uint16_t *bmp, const rle_rect *cr, const uint8_t *src, int x, int y, int sx, int sy,
                            uint16_t zx_m, uint16_t zx_s, uint16_t zy_m, uint16_t zy_s, int colour);
static const rle_blit_fn k_rle_blit[4] = { rle_blit_nf, rle_blit_fy, rle_blit_fx, rle_blit_fxy };

// draw_sprites: source = the sprite RAM as 32-bit words (n of them), regs = the 16 registers; into bmp[buffer ^ 1]
static void rlespr_draw(rlespr_t *c, const uint32_t *source, int n, const uint32_t *regs)
{
	c->buffer ^= 1;
	uint16_t *bmp = c->bmp[c->buffer];
	const rle_rect clip = { 0, RLE_W - 1, 0, RLE_H - 1 };
	const uint32_t *finish = source + n;
	const int clear_bitmap = !((regs[1] >> 2) & 1);
	const int disabled = (regs[1] >> 3) & 1;
	if (clear_bitmap)
		memset(bmp, 0, sizeof(uint16_t) * RLE_W * RLE_H);
	if (disabled)
		return;
	const int group_enable = (regs[0] >> 6) & 1;
	const uint8_t sprite_flip = (uint8_t)(regs[1] & 3);
	int16_t sprite_y_scroll = (int16_t)((int16_t)((regs[2] & 0x7fff) << 1) >> 1);
	int16_t sprite_x_scroll = (int16_t)((int16_t)((regs[4] & 0x7fff) << 1) >> 1);
	int16_t group_x_offset[4];
	int group_y_offset[4];
	for (int i = 0; i < 4; i++) {
		group_x_offset[i] = (int16_t)(regs[6 + 2 * i] & 0xffff);
		group_y_offset[i] = (int)(regs[7 + 2 * i] & 0xffff);
	}
	sprite_x_scroll = (int16_t)(sprite_x_scroll + c->kludge_x);
	sprite_y_scroll = (int16_t)(sprite_y_scroll + c->kludge_y);
	int pri = 0, colour = 0;
	uint32_t endromoffs = 0;
	uint32_t skip_off = 0;   // (a sprite not drawn: the end of its data found only when the next one continues from it)
	int skip_size = 0;
	int16_t xpos = 0, ypos = 0;
	for (; source < finish; source += 4) {
		uint8_t xflip = (source[0] >> 9) & 1;
		uint8_t yflip = (source[0] >> 8) & 1;
		const int ysize = ((int)((source[0] & 0x30000000) >> 28) + 1) * 16;
		const int xsize = ((int)((source[0] & 0x03000000) >> 24) + 1) * 16;
		const int size = xsize * ysize;
		const uint8_t joint = (uint8_t)((source[0] & 0x0000e000) >> 13);
		if (!(joint & 1)) {
			xpos = (int16_t)(source[2] & 0xffff);
			ypos = (int16_t)(source[3] & 0xffff);
			xpos = (int16_t)(xpos + sprite_x_scroll);
			ypos = (int16_t)(ypos + sprite_y_scroll);
			if (group_enable) {
				const int gn = (int)((source[0] & 0x00001800) >> 11);
				xpos = (int16_t)(xpos + group_x_offset[gn]);
				ypos = (int16_t)(ypos + group_y_offset[gn]);
			}
		} else {
			xpos = (int16_t)(xpos + (int)(source[2] & 0xffff));
			ypos = (int16_t)(ypos + (int)(source[3] & 0xffff));
		}
		int sx = xpos, sy = ypos;
		if (sprite_flip & 2) {
			xflip ^= 1;
			sx = (RLE_W << 6) - sx;
		}
		if (sprite_flip & 1) {
			yflip ^= 1;
			sy = (RLE_H << 6) - sy;
		}
		if (!(joint & 2))
			colour = (int)(source[0] & 0x3f);
		uint32_t romoffset;
		if (!(joint & 4)) {
			romoffset = source[1] & 0x07ffffff;
			pri = (int)((source[0] & 0xc0) >> 6);
		} else {
			if (skip_size) {
				endromoffs = rle_skip(c, skip_off, skip_size);
				skip_size = 0;
			}
			romoffset = endromoffs;
		}
		const int grow = (source[0] >> 23) & 1;
		uint16_t zoomx_m, zoomx_s, zoomy_m, zoomy_s;
		if (!grow) {
			zoomx_m = (uint16_t)((source[2] & 0xff000000) >> 16);
			zoomx_s = (uint16_t)((source[2] & 0x00ff0000) >> 8);
			zoomy_m = (uint16_t)((source[3] & 0xff000000) >> 16);
			zoomy_s = (uint16_t)((source[3] & 0x00ff0000) >> 8);
		} else {
			zoomx_m = 0;
			zoomx_s = (uint16_t)((source[2] & 0xffff0000) >> 16);
			zoomy_m = 0;
			zoomy_s = (uint16_t)((source[3] & 0xffff0000) >> 16);
		}
		const int out_colour = (colour << 8) | (pri << 14);
		const int zoomed = zoomx_m || zoomx_s || zoomy_m || zoomy_s;
		if (!zoomed) {
			int x0 = sx >> 6, y0 = sy >> 6;
			if (xflip) x0 -= xsize;
			if (yflip) y0 -= ysize;
			if (x0 > clip.max_x || x0 + xsize <= clip.min_x || y0 > clip.max_y || y0 + ysize <= clip.min_y) {
				skip_off = romoffset;
				skip_size = size;
				continue;
			}
		}
		skip_size = 0;
		endromoffs = rle_decode(c, romoffset, size);
		if (zoomed) {
			k_rle_blit[(xflip << 1) | yflip](bmp, &clip, c->decode, sx, sy, xsize, ysize, zoomx_m, zoomx_s, zoomy_m,
			                                 zoomy_s, out_colour);
			continue;
		}
		sx >>= 6;
		sy >>= 6;
		int startx, incx, starty, incy;
		if (xflip) {
			sx -= xsize;
			startx = xsize - 1;
			incx = -1;
		} else {
			startx = 0;
			incx = 1;
		}
		if (yflip) {
			sy -= ysize;
			starty = ysize - 1;
			incy = -1;
		} else {
			starty = 0;
			incy = 1;
		}
		int xx0 = 0, xx1 = xsize;   // (the columns inside the clip: x = sx + startx + xx * incx)
		if (incx > 0) {
			if (sx < clip.min_x) xx0 = clip.min_x - sx;
			if (sx + xsize - 1 > clip.max_x) xx1 = clip.max_x - sx + 1;
		} else {
			if (sx + xsize - 1 > clip.max_x) xx0 = sx + xsize - 1 - clip.max_x;
			if (sx < clip.min_x) xx1 = xsize - (clip.min_x - sx);
		}
		for (int yy = 0, drawy = starty; yy < ysize; yy++, drawy += incy) {
			const int py = sy + drawy;
			if (py > clip.max_y || py < clip.min_y)
				continue;
			uint16_t *dst = bmp + py * RLE_W + sx + startx;
			const uint8_t *s = c->decode + xsize * yy;
			for (int xx = xx0; xx < xx1; xx++) {
				const uint8_t pix = s[xx];
				if (pix)
					dst[xx * incx] = (uint16_t)(pix + out_colour);
			}
		}
	}
}
