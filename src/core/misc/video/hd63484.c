/*  Hitachi HD63484 ACRTC. Ported from MAME 0.289 src/devices/video/hd63484.cpp (BSD-3-Clause, copyright-holders:
    Angelo Salese, Sandro Ronco). See hd63484.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "hd63484.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SR_CER 0x80
#define SR_ARD 0x40
#define SR_CED 0x20
#define SR_LPD 0x10
#define SR_RFF 0x08
#define SR_RFR 0x04
#define SR_WFR 0x02
#define SR_WFE 0x01

#define PI2 (2.0 * 3.14159265358979323846)

enum {
	C_INVALID = -1, C_ORG, C_WPR, C_RPR, C_WPTN, C_RPTN, C_DRD, C_DWT, C_DMOD, C_RD, C_WT, C_MOD, C_CLR, C_SCLR, C_CPY,
	C_SCPY, C_AMOVE, C_RMOVE, C_ALINE, C_RLINE, C_ARCT, C_RRCT, C_APLL, C_RPLL, C_APLG, C_RPLG, C_CRCL, C_ELPS, C_AARC,
	C_RARC, C_AEARC, C_REARC, C_AFRCT, C_RFRCT, C_PAINT, C_DOT, C_PTN, C_AGCPY, C_RGCPY
};

// (the space: 20-bit word addresses, RAM at 0x00000-0x3ffff, unmapped reads 0)
static inline uint16_t rw(const hd63484_t *c, uint32_t a)
{
	a &= 0xfffff;
	return a < HD63484_VRAM_WORDS ? c->vram[a] : 0;
}
static inline void ww(hd63484_t *c, uint32_t a, uint16_t d)
{
	a &= 0xfffff;
	if (a < HD63484_VRAM_WORDS)
		c->vram[a] = d;
}

static void inc_ar(hd63484_t *c, int value)
{
	if (c->ar & 0x80)
		c->ar = (uint8_t)((c->ar + value) & 0xff);
}

static void fifo_w_clear(hd63484_t *c)
{
	memset(c->fifo, 0, sizeof(c->fifo));
	c->fifo_ptr = -1;
	c->sr |= SR_WFR | SR_WFE;
}

static void queue_w(hd63484_t *c, uint8_t data)
{
	if (c->fifo_ptr < 15) {
		c->fifo_ptr++;
		c->fifo[c->fifo_ptr] = data;
		if (c->fifo_ptr == 16)
			c->sr &= ~SR_WFR;
		c->sr &= ~SR_WFE;
	}
}

static void dequeue_w(hd63484_t *c, uint8_t *data)
{
	*data = c->fifo[0];
	if (c->fifo_ptr > -1) {
		memmove(c->fifo, c->fifo + 1, 15);
		c->fifo[15] = 0;
		c->fifo_ptr--;
		c->sr |= SR_WFR;
		if (c->fifo_ptr == -1)
			c->sr |= SR_WFE;
	}
}

static void fifo_r_clear(hd63484_t *c)
{
	memset(c->fifo_r, 0, sizeof(c->fifo_r));
	c->fifo_r_ptr = -1;
	c->sr &= ~(SR_RFR | SR_RFF);
}

static void queue_r(hd63484_t *c, uint8_t data)
{
	if (c->fifo_r_ptr < 15) {
		c->fifo_r_ptr++;
		c->fifo_r[c->fifo_r_ptr] = data;
		if (c->fifo_r_ptr == 16)
			c->sr |= SR_RFF;
		c->sr |= SR_RFR;
	}
}

static void dequeue_r(hd63484_t *c, uint8_t *data)
{
	*data = c->fifo_r[0];
	if (c->fifo_r_ptr > -1) {
		memmove(c->fifo_r, c->fifo_r + 1, 15);
		c->fifo_r[15] = 0;
		c->fifo_r_ptr--;
		c->sr &= ~SR_RFF;
		if (c->fifo_r_ptr == -1)
			c->sr &= ~SR_RFR;
	}
}

int hd63484_bpp(const hd63484_t *c)
{
	const int gbm = (c->ccr >> 8) & 7;
	return gbm <= 4 ? 1 << gbm : 1;
}

static void recompute_parameters(hd63484_t *c)
{
	if (c->hdw < 3 || c->hc == 0 || c->vc == 0)
		return;
	const int gai = (c->omr >> 4) & 7;
	const int acm = (c->omr & 0x08) ? 2 : 1;
	const int ppw = 16 / hd63484_bpp(c);
	const int ppmc = ppw * (1 << gai) / acm;
	int vbstart = c->vds + c->sp[1];
	const int hbend = (c->hsw + c->hds + c->external_skew) * ppmc;
	if (c->dcr & 0x2000) vbstart += c->sp[0];
	if (c->dcr & 0x0800) vbstart += c->sp[2];
	c->scr_w = c->hc * ppmc;
	c->scr_h = c->vc;
	c->vis_x0 = hbend;
	c->vis_x1 = hbend + c->hdw * ppmc - 1;
	c->vis_y0 = c->vds;
	c->vis_y1 = vbstart - 1;
}

static int translate_command(uint16_t data)
{
	switch (data) {
	case 0x0400: return C_ORG;
	case 0x2400: return C_DRD;
	case 0x2800: return C_DWT;
	case 0x4400: return C_RD;
	case 0x4800: return C_WT;
	case 0x5800: return C_CLR;
	case 0x8000: return C_AMOVE;
	case 0x8400: return C_RMOVE;
	}
	switch (data & ~0x3) {
	case 0x2c00: return C_DMOD;
	case 0x4c00: return C_MOD;
	case 0x5c00: return C_SCLR;
	}
	switch (data & ~0xf) {
	case 0x1800: return C_WPTN;
	case 0x1c00: return C_RPTN;
	}
	switch (data & ~0x1f) {
	case 0x0800: return C_WPR;
	case 0x0c00: return C_RPR;
	}
	switch (data & ~0x0f03) {
	case 0x6000: return C_CPY;
	case 0x7000: return C_SCPY;
	}
	switch (data & ~0x00ff) {
	case 0x8800: return C_ALINE;
	case 0x8c00: return C_RLINE;
	case 0x9000: return C_ARCT;
	case 0x9400: return C_RRCT;
	case 0x9800: return C_APLL;
	case 0x9c00: return C_RPLL;
	case 0xa000: return C_APLG;
	case 0xa400: return C_RPLG;
	case 0xc000: return C_AFRCT;
	case 0xc400: return C_RFRCT;
	case 0xcc00: return C_DOT;
	}
	switch (data & ~0x01ff) {
	case 0xa800: return C_CRCL;
	case 0xac00: return C_ELPS;
	case 0xb000: return C_AARC;
	case 0xb400: return C_RARC;
	case 0xb800: return C_AEARC;
	case 0xbc00: return C_REARC;
	case 0xc800: return C_PAINT;
	}
	switch (data & ~0x0fff) {
	case 0xd000: return C_PTN;
	case 0xe000: return C_AGCPY;
	case 0xf000: return C_RGCPY;
	}
	return C_INVALID;
}

static void command_end_seq(hd63484_t *c) { c->sr |= SR_CED; }

static void calc_offset(const hd63484_t *c, int16_t x, int16_t y, uint32_t *offset, uint8_t *bit_pos)
{
	const int bpp = hd63484_bpp(c);
	const int ppw = 16 / bpp;
	const int gbm = (c->ccr >> 8) & 7;
	x = (int16_t)(x + (c->org_dpd >> gbm));
	if (x >= 0) {
		*offset = (uint32_t)(x / ppw);
		*bit_pos = (uint8_t)(x % ppw);
	} else {
		*offset = (uint32_t)(x / ppw);
		*bit_pos = (uint8_t)((-x) % ppw);
		if (*bit_pos != 0) {
			(*offset)--;
			*bit_pos = (uint8_t)(ppw - *bit_pos);
		}
	}
	*offset += c->org_dpa - (uint32_t)(y * c->mwr[c->org_dn]);
	*bit_pos = (uint8_t)(*bit_pos * bpp);
}

static uint16_t get_dot(const hd63484_t *c, int16_t x, int16_t y)
{
	const uint8_t bpp = (uint8_t)hd63484_bpp(c);
	uint32_t offset = 0;
	uint8_t bit_pos = 0;
	calc_offset(c, x, y, &offset, &bit_pos);
	return (uint16_t)((rw(c, offset) >> bit_pos) & ((1 << bpp) - 1));
}

static int set_dot_col(hd63484_t *c, int16_t x, int16_t y, uint16_t color)
{
	const uint8_t bpp = (uint8_t)hd63484_bpp(c);
	uint32_t offset = 0;
	uint8_t bit_pos = 0;
	const uint8_t opm = c->cr & 7;
	calc_offset(c, x, y, &offset, &bit_pos);
	const uint16_t mask = (uint16_t)(((1 << bpp) - 1) << bit_pos);
	const uint16_t color_shifted = (uint16_t)((color << bit_pos) & mask);
	const uint16_t data = rw(c, offset);
	uint16_t res = data;
	switch (opm) {
	case 0: res = (uint16_t)((data & ~mask) | color_shifted); break;
	case 1: res = (uint16_t)((data & ~mask) | ((data & mask) | color_shifted)); break;
	case 2: res = (uint16_t)((data & ~mask) | ((data & mask) & color_shifted)); break;
	case 3: res = (uint16_t)((data & ~mask) | ((data & mask) ^ color_shifted)); break;
	case 4:
		if (get_dot(c, x, y) == ((c->ccmp & mask) >> bit_pos))
			res = (uint16_t)((data & ~mask) | color_shifted);
		break;
	case 5:
		if (get_dot(c, x, y) != ((c->ccmp & mask) >> bit_pos))
			res = (uint16_t)((data & ~mask) | color_shifted);
		break;
	case 6:
		if (get_dot(c, x, y) < ((c->cl0 & mask) >> bit_pos))
			res = (uint16_t)((data & ~mask) | color_shifted);
		break;
	case 7:
		if (get_dot(c, x, y) > ((c->cl1 & mask) >> bit_pos))
			res = (uint16_t)((data & ~mask) | color_shifted);
		break;
	}
	ww(c, offset, res);
	return 0;
}

static int set_dot_ptn(hd63484_t *c, int16_t x, int16_t y, int16_t px, int16_t py)
{
	const int xs = c->pex - c->psx + 1;
	const int ys = c->pey - c->psy + 1;
	const int zx = c->pzx + 1;
	const int zy = c->pzy + 1;
	int xp = c->psx + ((px % (xs * zx)) / zx);
	int yp = c->psy + ((py % (ys * zy)) / zy);
	if (xp < c->psx)
		xp = (c->pex + 1) - (c->psx - xp);
	if (yp < c->psy)
		yp = (c->pey + 1) - (c->psy - yp);
	const int pix = (c->pram[yp & 0x0f] >> (xp & 0x0f)) & 1;
	const uint8_t col = (c->cr >> 3) & 3;
	const uint8_t bpp = (uint8_t)hd63484_bpp(c);
	const uint16_t mask = (uint16_t)((1 << bpp) - 1);
	const uint16_t xmask = (uint16_t)((16 / bpp) - 1);
	const uint16_t cl0 = (uint16_t)((c->cl0 >> ((x & xmask) * bpp)) & mask);
	const uint16_t cl1 = (uint16_t)((c->cl1 >> ((x & xmask) * bpp)) & mask);
	switch (col) {
	case 0: return set_dot_col(c, x, y, pix ? cl1 : cl0);
	case 1:
		if (pix)
			return set_dot_col(c, x, y, cl1);
		break;
	case 2:
		if (!pix)
			return set_dot_col(c, x, y, cl0);
		break;
	case 3:   // (MAME: fatalerror, pattern RAM indirect)
		break;
	}
	return 0;
}

static void draw_line(hd63484_t *c, int16_t sx, int16_t sy, int16_t ex, int16_t ey)
{
	const uint16_t delta_x = (uint16_t)(abs(ex - sx) * 2);
	const uint16_t delta_y = (uint16_t)(abs(ey - sy) * 2);
	const int dir_x = (ex < sx) ? -1 : ((ex > sx) ? 1 : 0);
	const int dir_y = (ey < sy) ? -1 : ((ey > sy) ? 1 : 0);
	int pram_pos = 0;
	if (delta_x > delta_y) {
		int delta = delta_y - delta_x / 2;
		while (sx != ex) {
			set_dot_ptn(c, sx, sy, (int16_t)pram_pos, 0);
			if (delta >= 0) {
				sy = (int16_t)(sy + dir_y);
				delta -= delta_x;
			}
			pram_pos++;
			sx = (int16_t)(sx + dir_x);
			delta += delta_y;
		}
	} else {
		int delta = delta_x - delta_y / 2;
		while (sy != ey) {
			set_dot_ptn(c, sx, sy, (int16_t)pram_pos, 0);
			if (delta >= 0) {
				sx = (int16_t)(sx + dir_x);
				delta -= delta_y;
			}
			pram_pos++;
			sy = (int16_t)(sy + dir_y);
			delta += delta_x;
		}
	}
}

static void draw_ellipse(hd63484_t *c, int16_t cx, int16_t cy, double dx, double dy, double s_angol, double e_angol, int cw)
{
	const double inc = 1.0 / ((dx > dy ? dx : dy) * 100);
	for (double angol = s_angol; fabs(angol - e_angol) >= inc * 2; angol += inc * (cw ? -1 : 1)) {
		if (angol > PI2) angol -= PI2;
		if (angol < 0.0) angol += PI2;
		const double px = cos(angol) * dx;
		const double py = sin(angol) * dy;
		set_dot_ptn(c, (int16_t)(cx + (int)round(px)), (int16_t)(cy + (int)round(py)), 0, 0);
	}
}

static void paint(hd63484_t *c, int16_t sx, int16_t sy)
{
	const uint8_t e = (c->cr >> 8) & 1;
	const uint8_t bpp = (uint8_t)hd63484_bpp(c);
	const uint16_t mask = (uint16_t)((1 << bpp) - 1);
	const uint16_t xmask = (uint16_t)((16 / bpp) - 1);
	for (int ydir = 0; ydir < 2; ydir++)
		for (uint16_t y = 0; y < 0x7fff; y++) {
			int limit = 1, unpaintable_up = 0, unpaintable_dn = 0;
			for (int xdir = 0; xdir < 2; xdir++)
				for (uint16_t x = 0; x < 0x7fff; x++) {
					const int16_t px = (int16_t)(sx + (xdir ? -x : x));
					const int16_t py = (int16_t)(sy + (ydir ? -y : y));
					uint16_t dot = get_dot(c, px, py);
					const uint16_t edg = (uint16_t)((c->edg >> (px & xmask) * bpp) & mask);
					const uint16_t cl0 = (uint16_t)((c->cl0 >> (px & xmask) * bpp) & mask);
					const uint16_t cl1 = (uint16_t)((c->cl1 >> (px & xmask) * bpp) & mask);
					if ((e && dot != edg) || (!e && dot == edg) || dot == cl0 || dot == cl1)
						break;
					if ((!ydir && !xdir && x && y) || (xdir && y) || (ydir && x) || (ydir && xdir))
						set_dot_ptn(c, px, py, (int16_t)(px - c->cpx), (int16_t)(py - c->cpy));
					dot = get_dot(c, px, (int16_t)(py + 1));
					if (unpaintable_up && !((e && dot == edg) && (!e && dot != edg) && dot != cl0 && dot != cl1))
						paint(c, px, (int16_t)(py + 1));
					else if (!unpaintable_up && ((e && dot != edg) || (!e && dot == edg) || dot == cl0 || dot == cl1))
						unpaintable_up = 1;
					dot = get_dot(c, px, (int16_t)(py - 1));
					if (unpaintable_dn && !((e && dot == edg) && (!e && dot != edg) && dot != cl0 && dot != cl1))
						paint(c, px, (int16_t)(py - 1));
					else if (!unpaintable_dn && ((e && dot != edg) || (!e && dot == edg) || dot == cl0 || dot == cl1))
						unpaintable_dn = 1;
					limit = 0;
				}
			if (limit)
				break;
		}
}

static uint16_t command_rpr_exec(const hd63484_t *c)
{
	switch (c->cr & 0x1f) {
	case 0x00: return c->cl0;
	case 0x01: return c->cl1;
	case 0x02: return c->ccmp;
	case 0x03: return c->edg;
	case 0x04: return c->mask;
	case 0x05: return (uint16_t)((c->ppy << 12) | (c->pzcy << 8) | (c->ppx << 4) | c->pzcx);
	case 0x06: return (uint16_t)((c->psy << 12) | (c->psx << 4));
	case 0x07: return (uint16_t)((c->pey << 12) | (c->pzy << 8) | (c->pex << 4) | c->pzx);
	case 0x08: return c->xmin;
	case 0x09: return c->ymin;
	case 0x0a: return c->xmax;
	case 0x0b: return c->ymax;
	case 0x0c: return (uint16_t)((c->rwp_dn << 14) | ((c->rwp[c->rwp_dn] >> 12) & 0xff));
	case 0x0d: return (uint16_t)((c->rwp[c->rwp_dn] & 0x0fff) << 4);
	}
	return 0;
}

static void command_wpr_exec(hd63484_t *c)
{
	const uint16_t p = c->pr[0];
	switch (c->cr & 0x1f) {
	case 0x00: c->cl0 = p; break;
	case 0x01: c->cl1 = p; break;
	case 0x02: c->ccmp = p; break;
	case 0x03: c->edg = p; break;
	case 0x04: c->mask = p; break;
	case 0x05:
		c->pzcx = p & 0x0f; c->ppx = (p >> 4) & 0x0f; c->pzcy = (p >> 8) & 0x0f; c->ppy = (p >> 12) & 0x0f;
		break;
	case 0x06:
		c->psx = (p >> 4) & 0x0f; c->psy = (p >> 12) & 0x0f;
		break;
	case 0x07:
		c->pzx = p & 0x0f; c->pex = (p >> 4) & 0x0f; c->pzy = (p >> 8) & 0x0f; c->pey = (p >> 12) & 0x0f;
		break;
	case 0x08: c->xmin = p; break;
	case 0x09: c->ymin = p; break;
	case 0x0a: c->xmax = p; break;
	case 0x0b: c->ymax = p; break;
	case 0x0c:
		c->rwp_dn = (uint8_t)((p & 0xc000) >> 14);
		c->rwp[c->rwp_dn] = (c->rwp[c->rwp_dn] & 0x00fff) | ((uint32_t)(p & 0x00ff) << 12);
		break;
	case 0x0d:
		c->rwp[c->rwp_dn] = (c->rwp[c->rwp_dn] & 0xff000) | ((uint32_t)(p & 0xfff0) >> 4);
		break;
	}
}

static uint16_t logic_op(int mm, uint16_t data, uint16_t d, uint16_t m)
{
	switch (mm) {
	case 0: return (uint16_t)((data & ~m) | (d & m));
	case 1: return (uint16_t)((data & ~m) | ((data | d) & m));
	case 2: return (uint16_t)((data & ~m) | ((data & d) & m));
	default: return (uint16_t)((data & ~m) | ((data ^ d) & m));
	}
}

static void command_clr_exec(hd63484_t *c)
{
	const uint8_t mm = c->cr & 3;
	const uint16_t d = c->pr[0];
	const int16_t ax = (int16_t)c->pr[1];
	const int16_t ay = (int16_t)c->pr[2];
	const int d0_inc = (ax < 0) ? -1 : 1;
	const int d1_inc = (ay < 0) ? -1 : 1;
	const uint32_t mw = c->mwr[c->rwp_dn];
	for (int16_t d1 = 0; d1 != ay + d1_inc; d1 = (int16_t)(d1 + d1_inc))
		for (int16_t d0 = 0; d0 != ax + d0_inc; d0 = (int16_t)(d0 + d0_inc)) {
			const uint32_t offset = c->rwp[c->rwp_dn] - (uint32_t)(d1 * (int)mw) + (uint32_t)d0;
			uint16_t res;
			if (c->cr & 0x0400)
				res = logic_op(mm, rw(c, offset), d, c->mask);
			else
				res = d;
			ww(c, offset, res);
		}
	c->rwp[c->rwp_dn] -= (uint32_t)((ay + d1_inc) * (int)mw);
	c->rwp[c->rwp_dn] &= 0xfffff;
}

static void command_cpy_exec(hd63484_t *c)
{
	const uint8_t mm = c->cr & 3;
	const uint8_t dsd = (c->cr >> 8) & 7;
	const uint8_t s = (c->cr >> 11) & 1;
	const uint32_t SA = ((uint32_t)(c->pr[0] & 0xff) << 12) | ((uint32_t)(c->pr[1] & 0xfff0) >> 4);
	const int16_t DX = (int16_t)c->pr[s ? 3 : 2];
	const int16_t DY = (int16_t)c->pr[s ? 2 : 3];
	const int sd0_inc = (DX < 0) ? -1 : 1;
	const int sd1_inc = (DY < 0) ? -1 : 1;
	int dd0_inc, dd1_inc;
	if (dsd & 4) {
		dd0_inc = dsd & 1 ? -1 : 1;
		dd1_inc = dsd & 2 ? -1 : 1;
	} else {
		dd0_inc = dsd & 2 ? -1 : 1;
		dd1_inc = dsd & 1 ? -1 : 1;
	}
	const int mw = c->mwr[c->rwp_dn];
	for (int16_t sd1 = 0, dd1 = 0; sd1 != DY + sd1_inc; sd1 = (int16_t)(sd1 + sd1_inc), dd1 = (int16_t)(dd1 + dd1_inc))
		for (int16_t sd0 = 0, dd0 = 0; sd0 != DX + sd0_inc; sd0 = (int16_t)(sd0 + sd0_inc), dd0 = (int16_t)(dd0 + dd0_inc)) {
			uint32_t src_offset, dst_offset;
			if (s)
				src_offset = SA + (uint32_t)sd1 - (uint32_t)(sd0 * mw);
			else
				src_offset = SA + (uint32_t)sd0 - (uint32_t)(sd1 * mw);
			if (dsd & 4)
				dst_offset = c->rwp[c->rwp_dn] + (uint32_t)dd1 - (uint32_t)(dd0 * mw);
			else
				dst_offset = c->rwp[c->rwp_dn] + (uint32_t)dd0 - (uint32_t)(dd1 * mw);
			const uint16_t src_data = rw(c, src_offset);
			uint16_t dst_data = rw(c, dst_offset);
			if (c->cr & 0x1000)
				dst_data = logic_op(mm, dst_data, src_data, c->mask);
			else
				dst_data = src_data;
			ww(c, dst_offset, dst_data);
		}
	c->rwp[c->rwp_dn] += dsd & 4 ? (uint32_t)(DY + dd1_inc) : (uint32_t)(-(DY + dd1_inc) * mw);
	c->rwp[c->rwp_dn] &= 0xfffff;
}

static void command_line_exec(hd63484_t *c)
{
	int16_t x = (int16_t)c->pr[0];
	int16_t y = (int16_t)c->pr[1];
	if (c->cr & 0x0400) {
		x = (int16_t)(x + c->cpx);
		y = (int16_t)(y + c->cpy);
	}
	draw_line(c, c->cpx, c->cpy, x, y);
	c->cpx = x;
	c->cpy = y;
}

static void command_rct_exec(hd63484_t *c)
{
	int16_t dX = (int16_t)c->pr[0];
	int16_t dY = (int16_t)c->pr[1];
	if (c->cr & 0x0400) {
		dX = (int16_t)(dX + c->cpx);
		dY = (int16_t)(dY + c->cpy);
	}
	draw_line(c, c->cpx, c->cpy, dX, c->cpy);
	draw_line(c, dX, c->cpy, dX, dY);
	draw_line(c, dX, dY, c->cpx, dY);
	draw_line(c, c->cpx, dY, c->cpx, c->cpy);
}

static void command_gcpy_exec(hd63484_t *c)
{
	const uint8_t dsd = (c->cr >> 8) & 7;
	const uint8_t s = (c->cr >> 11) & 1;
	int16_t Xs = (int16_t)c->pr[0];
	int16_t Ys = (int16_t)c->pr[1];
	const int16_t DX = (int16_t)c->pr[s ? 3 : 2];
	const int16_t DY = (int16_t)c->pr[s ? 2 : 3];
	if (c->cr & 0x1000) {
		Xs = (int16_t)(Xs + c->cpx);
		Ys = (int16_t)(Ys + c->cpy);
	}
	const int sd0_inc = (DX < 0) ? -1 : 1;
	const int sd1_inc = (DY < 0) ? -1 : 1;
	int dd0_inc, dd1_inc;
	if (dsd & 4) {
		dd0_inc = dsd & 1 ? -1 : 1;
		dd1_inc = dsd & 2 ? -1 : 1;
	} else {
		dd0_inc = dsd & 2 ? -1 : 1;
		dd1_inc = dsd & 1 ? -1 : 1;
	}
	for (int16_t sd1 = 0, dd1 = 0; sd1 != DY + sd1_inc; sd1 = (int16_t)(sd1 + sd1_inc), dd1 = (int16_t)(dd1 + dd1_inc))
		for (int16_t sd0 = 0, dd0 = 0; sd0 != DX + sd0_inc; sd0 = (int16_t)(sd0 + sd0_inc), dd0 = (int16_t)(dd0 + dd0_inc)) {
			uint16_t color;
			if (s)
				color = get_dot(c, (int16_t)(Xs + sd1), (int16_t)(Ys + sd0));
			else
				color = get_dot(c, (int16_t)(Xs + sd0), (int16_t)(Ys + sd1));
			if (dsd & 4)
				set_dot_col(c, (int16_t)(c->cpx + dd1), (int16_t)(c->cpy + dd0), color);
			else
				set_dot_col(c, (int16_t)(c->cpx + dd0), (int16_t)(c->cpy + dd1), color);
		}
	if (dsd & 4)
		c->cpx = (int16_t)(c->cpx + DY + dd1_inc);
	else
		c->cpy = (int16_t)(c->cpy + DY + dd1_inc);
}

static void command_frct_exec(hd63484_t *c)
{
	int16_t X = (int16_t)c->pr[0];
	int16_t Y = (int16_t)c->pr[1];
	if (!(c->cr & 0x0400)) {
		X = (int16_t)(X - c->cpx);
		Y = (int16_t)(Y - c->cpy);
	}
	const int d0_inc = (X < 0) ? -1 : 1;
	const int d1_inc = (Y < 0) ? -1 : 1;
	for (int16_t d1 = 0; d1 != Y + d1_inc; d1 = (int16_t)(d1 + d1_inc))
		for (int16_t d0 = 0; d0 != X + d0_inc; d0 = (int16_t)(d0 + d0_inc))
			set_dot_ptn(c, (int16_t)(c->cpx + d0), (int16_t)(c->cpy + d1), d0, d1);
	c->cpy = (int16_t)(c->cpy + Y + d1_inc);
}

static void command_ptn_exec(hd63484_t *c)
{
	const int16_t szx = (int16_t)(c->pr[0] & 0xff);
	const int16_t szy = (int16_t)((c->pr[0] >> 8) & 0xff);
	const uint8_t sl_sd = (c->cr >> 8) & 0x0f;
	int16_t px = 0, py = 0;
	for (int16_t d1 = 0; d1 != szy + 1; d1++) {
		switch (sl_sd) {
		case 0x00: px = 0; py = d1; break;
		case 0x01: px = (int16_t)-d1; py = d1; break;
		case 0x02: py = 0; px = (int16_t)-d1; break;
		case 0x03: px = (int16_t)-d1; py = (int16_t)-d1; break;
		case 0x04: px = 0; py = (int16_t)-d1; break;
		case 0x05: px = d1; py = (int16_t)-d1; break;
		case 0x06: py = 0; px = d1; break;
		case 0x07: px = d1; py = d1; break;
		case 0x08: px = d1; py = d1; break;
		case 0x09: px = 0; py = d1; break;
		case 0x0a: px = (int16_t)-d1; py = d1; break;
		case 0x0b: px = (int16_t)-d1; py = 0; break;
		case 0x0c: px = (int16_t)-d1; py = (int16_t)-d1; break;
		case 0x0d: px = 0; py = (int16_t)-d1; break;
		case 0x0e: px = d1; py = (int16_t)-d1; break;
		case 0x0f: px = d1; py = 0; break;
		}
		for (int16_t d0 = 0; d0 != szx + 1; d0++) {
			set_dot_ptn(c, (int16_t)(c->cpx + px), (int16_t)(c->cpy + py), d0, d1);
			switch (sl_sd) {
			case 0x00: px++; break;
			case 0x01: px++; py++; break;
			case 0x02: py++; break;
			case 0x03: px--; py++; break;
			case 0x04: px--; break;
			case 0x05: px--; py--; break;
			case 0x06: py--; break;
			case 0x07: px++; py--; break;
			case 0x08: px++; break;
			case 0x09: px++; py++; break;
			case 0x0a: py++; break;
			case 0x0b: px--; py++; break;
			case 0x0c: px--; break;
			case 0x0d: px--; py--; break;
			case 0x0e: py--; break;
			case 0x0f: px++; py--; break;
			}
		}
	}
	const int n = szy + 1;
	switch (sl_sd) {
	case 0x00: c->cpy = (int16_t)(c->cpy + n); break;
	case 0x01: c->cpx = (int16_t)(c->cpx - n); c->cpy = (int16_t)(c->cpy + n); break;
	case 0x02: c->cpx = (int16_t)(c->cpx - n); break;
	case 0x03: c->cpx = (int16_t)(c->cpx - n); c->cpy = (int16_t)(c->cpy - n); break;
	case 0x04: c->cpy = (int16_t)(c->cpy - n); break;
	case 0x05: c->cpx = (int16_t)(c->cpx + n); c->cpy = (int16_t)(c->cpy - n); break;
	case 0x06: c->cpx = (int16_t)(c->cpx + n); break;
	case 0x07: c->cpx = (int16_t)(c->cpx + n); c->cpy = (int16_t)(c->cpy + n); break;
	case 0x08: c->cpx = (int16_t)(c->cpx + n); c->cpy = (int16_t)(c->cpy + n); break;
	case 0x09: c->cpy = (int16_t)(c->cpy + n); break;
	case 0x0a: c->cpx = (int16_t)(c->cpx - n); c->cpy = (int16_t)(c->cpy + n); break;
	case 0x0b: c->cpx = (int16_t)(c->cpx - n); break;
	case 0x0c: c->cpx = (int16_t)(c->cpx - n); c->cpy = (int16_t)(c->cpy - n); break;
	case 0x0d: c->cpy = (int16_t)(c->cpy - n); break;
	case 0x0e: c->cpx = (int16_t)(c->cpx + n); c->cpy = (int16_t)(c->cpy - n); break;
	case 0x0f: c->cpx = (int16_t)(c->cpx + n); break;
	}
}

static void command_plg_exec(hd63484_t *c)
{
	int sx = c->cpx, sy = c->cpy, ex = 0, ey = 0;
	for (int i = 0; i < c->dn; i++) {
		if (c->cr & 0x0400) {
			ex = sx + (int16_t)c->pr[1 + i * 2];
			ey = sy + (int16_t)c->pr[1 + i * 2 + 1];
		} else {
			ex = (int16_t)c->pr[1 + i * 2];
			ey = (int16_t)c->pr[1 + i * 2 + 1];
		}
		draw_line(c, (int16_t)sx, (int16_t)sy, (int16_t)ex, (int16_t)ey);
		sx = ex;
		sy = ey;
	}
	if (c->cr & 0x2000)
		draw_line(c, (int16_t)sx, (int16_t)sy, c->cpx, c->cpy);
	else {
		c->cpx = (int16_t)ex;
		c->cpy = (int16_t)ey;
	}
}

static void command_arc_exec(hd63484_t *c)
{
	int16_t xc = (int16_t)c->pr[0], yc = (int16_t)c->pr[1], xe = (int16_t)c->pr[2], ye = (int16_t)c->pr[3];
	if (c->cr & 0x0400) {
		xc = (int16_t)(xc + c->cpx); yc = (int16_t)(yc + c->cpy);
		xe = (int16_t)(xe + c->cpx); ye = (int16_t)(ye + c->cpy);
	}
	const double r = sqrt(pow((double)(xc - c->cpx), 2) + pow((double)(yc - c->cpy), 2));
	double s_angol = atan2((double)(c->cpy - yc), (double)(c->cpx - xc));
	double e_angol = atan2((double)(ye - yc), (double)(xe - xc));
	if (s_angol < 0) s_angol += PI2;
	if (e_angol < 0) e_angol += PI2;
	draw_ellipse(c, xc, yc, r, r, s_angol, e_angol, (c->cr >> 8) & 1);
	c->cpx = xe;
	c->cpy = ye;
}

static void command_earc_exec(hd63484_t *c)
{
	const uint16_t a = c->pr[0], b = c->pr[1];
	int16_t xc = (int16_t)c->pr[2], yc = (int16_t)c->pr[3], xe = (int16_t)c->pr[4], ye = (int16_t)c->pr[5];
	if (c->cr & 0x0400) {
		xc = (int16_t)(xc + c->cpx); yc = (int16_t)(yc + c->cpy);
		xe = (int16_t)(xe + c->cpx); ye = (int16_t)(ye + c->cpy);
	}
	const double r = sqrt(pow((double)(xc - c->cpx), 2) / a + pow((double)(yc - c->cpy), 2) / b);
	const double dx = sqrt((double)a), dy = sqrt((double)b);
	double s_angol = atan2((double)(c->cpy - yc) / dy, (double)(c->cpx - xc) / dx);
	double e_angol = atan2((double)(ye - yc) / dy, (double)(xe - xc) / dx);
	if (s_angol < 0) s_angol += PI2;
	if (e_angol < 0) e_angol += PI2;
	draw_ellipse(c, xc, yc, r * dx, r * dy, s_angol, e_angol, (c->cr >> 8) & 1);
	c->cpx = xe;
	c->cpy = ye;
}

static void process_fifo(hd63484_t *c)
{
	uint8_t data;
	dequeue_w(c, &data);
	if (c->sr & SR_CED) {
		c->cr = (uint16_t)((data & 0xff) << 8);
		dequeue_w(c, &data);
		c->cr |= data & 0xff;
		c->param_ptr = 0;
		c->sr &= ~SR_CED;
	} else {
		c->pr[c->param_ptr & 0xff] = (uint16_t)((data & 0xff) << 8);
		dequeue_w(c, &data);
		c->pr[c->param_ptr & 0xff] |= data & 0xff;
		c->param_ptr++;
	}
	const int pp = c->param_ptr;
	switch (translate_command(c->cr)) {
	case C_INVALID:
		c->sr |= SR_CER;
		command_end_seq(c);
		break;
	case C_ORG:
		if (pp == 2) {
			c->org_dn = (uint8_t)((c->pr[0] & 0xc000) >> 14);
			c->org_dpa = ((uint32_t)(c->pr[0] & 0xff) << 12) | ((uint32_t)(c->pr[1] & 0xfff0) >> 4);
			c->org_dpd = c->pr[1] & 0xf;
			c->cpx = c->cpy = 0;
			command_end_seq(c);
		}
		break;
	case C_WPR:
		if (pp == 1) {
			command_wpr_exec(c);
			command_end_seq(c);
		}
		break;
	case C_RPR:
		if (pp == 0) {
			const uint16_t d = command_rpr_exec(c);
			queue_r(c, (uint8_t)(d >> 8));
			queue_r(c, (uint8_t)d);
			command_end_seq(c);
		}
		break;
	case C_WPTN:
		if (pp == 1)
			c->dn = (uint8_t)c->pr[0];
		if (pp == 1 + c->dn) {
			const int pra = c->cr & 0xf;
			for (int i = 0; i < c->dn; i++)
				c->pram[(i + pra) & 0xf] = c->pr[1 + i];
			command_end_seq(c);
		}
		break;
	case C_RPTN:   // (MAME: fatalerror)
		if (pp == 1)
			command_end_seq(c);
		break;
	case C_DRD:
	case C_DWT:
	case C_DMOD:
		if (pp == 2)
			command_end_seq(c);
		break;
	case C_RD:
		if (pp == 0) {
			const uint16_t d = rw(c, c->rwp[c->rwp_dn]);
			queue_r(c, (uint8_t)(d >> 8));
			queue_r(c, (uint8_t)d);
			c->rwp[c->rwp_dn] = (c->rwp[c->rwp_dn] + 1) & 0xfffff;
			command_end_seq(c);
		}
		break;
	case C_WT:
		if (pp == 1) {
			ww(c, c->rwp[c->rwp_dn], c->pr[0]);
			c->rwp[c->rwp_dn] = (c->rwp[c->rwp_dn] + 1) & 0xfffff;
			command_end_seq(c);
		}
		break;
	case C_MOD:
		if (pp == 1) {
			ww(c, c->rwp[c->rwp_dn], logic_op(c->cr & 3, rw(c, c->rwp[c->rwp_dn]), c->pr[0], c->mask));
			command_end_seq(c);
		}
		break;
	case C_CLR:
	case C_SCLR:
		if (pp == 3) {
			command_clr_exec(c);
			command_end_seq(c);
		}
		break;
	case C_CPY:
	case C_SCPY:
		if (pp == 4) {
			command_cpy_exec(c);
			command_end_seq(c);
		}
		break;
	case C_AMOVE:
	case C_RMOVE:
		if (pp == 2) {
			if (c->cr & 0x0400) {
				c->cpx = (int16_t)(c->cpx + (int16_t)c->pr[0]);
				c->cpy = (int16_t)(c->cpy + (int16_t)c->pr[1]);
			} else {
				c->cpx = (int16_t)c->pr[0];
				c->cpy = (int16_t)c->pr[1];
			}
			command_end_seq(c);
		}
		break;
	case C_RRCT:
	case C_ARCT:
		if (pp == 2) {
			command_rct_exec(c);
			command_end_seq(c);
		}
		break;
	case C_RLINE:
	case C_ALINE:
		if (pp == 2) {
			command_line_exec(c);
			command_end_seq(c);
		}
		break;
	case C_APLG:
	case C_RPLG:
	case C_APLL:
	case C_RPLL:
		if (pp == 1)
			c->dn = (uint8_t)c->pr[0];
		if (pp == 1 + c->dn * 2) {
			command_plg_exec(c);
			command_end_seq(c);
		}
		break;
	case C_CRCL:
		if (pp == 1) {
			const uint16_t r = c->pr[0] & 0x1fff;
			draw_ellipse(c, c->cpx, c->cpy, r, r, 0.0, PI2, (c->cr >> 8) & 1);
			command_end_seq(c);
		}
		break;
	case C_ELPS:
		if (pp == 3) {
			const double dx = (double)c->pr[3];
			const double dy = sqrt(pow(dx, 2) / ((double)c->pr[0] / c->pr[1]));
			draw_ellipse(c, c->cpx, c->cpy, dx, dy, 0.0, PI2, (c->cr >> 8) & 1);
			command_end_seq(c);
		}
		break;
	case C_AARC:
	case C_RARC:
		if (pp == 4) {
			command_arc_exec(c);
			command_end_seq(c);
		}
		break;
	case C_AEARC:
	case C_REARC:
		if (pp == 6) {
			command_earc_exec(c);
			command_end_seq(c);
		}
		break;
	case C_AFRCT:
	case C_RFRCT:
		if (pp == 2) {
			command_frct_exec(c);
			command_end_seq(c);
		}
		break;
	case C_PAINT:
		if (pp == 0) {
			paint(c, c->cpx, c->cpy);
			command_end_seq(c);
		}
		break;
	case C_DOT:
		if (pp == 0) {
			set_dot_ptn(c, c->cpx, c->cpy, 0, 0);
			command_end_seq(c);
		}
		break;
	case C_PTN:
		if (pp == 1) {
			command_ptn_exec(c);
			command_end_seq(c);
		}
		break;
	case C_RGCPY:
	case C_AGCPY:
		if (pp == 4) {
			command_gcpy_exec(c);
			command_end_seq(c);
		}
		break;
	}
}

static void exec_abort_sequence(hd63484_t *c)
{
	fifo_w_clear(c);
	fifo_r_clear(c);
	c->sr = SR_WFR | SR_WFE | SR_CED;
}

static uint16_t video_registers_r(hd63484_t *c, int offset)
{
	switch (offset) {
	case 0x06: return c->dcr;
	case 0x80: return (uint16_t)((c->vpos ? c->vpos() : 0) & 0xfff);
	}
	return (uint16_t)((c->vreg[offset] << 8) | (c->vreg[(offset + 1) & 0xff] & 0xff));
}

static void video_registers_w(hd63484_t *c, int offset)
{
	const uint16_t v = (uint16_t)((c->vreg[offset] << 8) | (c->vreg[(offset + 1) & 0xff] & 0xff));
	const int n = (offset & 0x18) >> 3;
	switch (offset) {
	case 0x00:
		queue_w(c, (uint8_t)(v >> 8));
		queue_w(c, (uint8_t)v);
		process_fifo(c);
		break;
	case 0x02:
		if (v & 0x8000)
			exec_abort_sequence(c);
		c->ccr = v;
		break;
	case 0x04: c->omr = v; break;
	case 0x06: c->dcr = v; recompute_parameters(c); break;
	case 0x82:
		c->hc = (uint16_t)(((v & 0xff00) >> 8) + 1);
		c->hsw = v & 0x1f;
		recompute_parameters(c);
		break;
	case 0x84:
		c->hds = (uint16_t)(((v & 0xff00) >> 8) + 1);
		c->hdw = (uint16_t)((v & 0x00ff) + 1);
		recompute_parameters(c);
		break;
	case 0x92:
		c->hws = (uint16_t)(((v & 0xff00) >> 8) + 1);
		c->hww = (uint16_t)((v & 0x00ff) + 1);
		recompute_parameters(c);
		break;
	case 0x86: c->vc = v & 0xfff; recompute_parameters(c); break;
	case 0x88:
		c->vds = (uint16_t)(((v & 0xff00) >> 8) + 1);
		c->vsw = v & 0x1f;
		recompute_parameters(c);
		break;
	case 0x8a: c->sp[1] = v & 0x0fff; recompute_parameters(c); break;
	case 0x8c: c->sp[0] = v & 0x0fff; recompute_parameters(c); break;
	case 0x8e: c->sp[2] = v & 0x0fff; recompute_parameters(c); break;
	case 0x94: c->vws = (uint16_t)((v & 0xfff) + 1); recompute_parameters(c); break;
	case 0x96: c->vww = v & 0xfff; recompute_parameters(c); break;
	case 0xc2: case 0xca: case 0xd2: case 0xda:
		c->mwr[n] = v & 0xfff;
		c->mwr_chr[n] = (uint8_t)((v & 0x8000) >> 15);
		break;
	case 0xc4: case 0xcc: case 0xd4: case 0xdc:
		c->sar[n] = ((uint32_t)(v & 0xf) << 16) | (c->sar[n] & 0xffff);
		c->sda[n] = (uint8_t)((v & 0x0f00) >> 8);
		break;
	case 0xc6: case 0xce: case 0xd6: case 0xde:
		c->sar[n] = (uint32_t)v | (c->sar[n] & 0xf0000);
		break;
	}
}

uint16_t hd63484_read16(hd63484_t *c, int offset)
{
	if (offset & 1) {
		uint16_t res;
		if (c->ar == 0) {
			uint8_t d;
			dequeue_r(c, &d);
			res = (uint16_t)((d & 0xff) << 8);
			dequeue_r(c, &d);
			res |= d & 0xff;
		} else
			res = video_registers_r(c, c->ar);
		inc_ar(c, 2);
		return res;
	}
	return (uint16_t)(c->sr | 0xff00);
}

void hd63484_write16(hd63484_t *c, int offset, uint16_t data)
{
	if (offset & 1) {
		c->vreg[c->ar] = (uint8_t)(data >> 8);
		c->vreg[(c->ar + 1) & 0xff] = (uint8_t)data;
		video_registers_w(c, c->ar);
		inc_ar(c, 2);
	} else
		c->ar = data & 0xfe;
}

uint8_t hd63484_read8(hd63484_t *c, int offset)
{
	if (offset & 1) {
		uint8_t res = 0xff;
		if (c->ar < 2)
			dequeue_r(c, &res);
		else
			res = (uint8_t)(video_registers_r(c, c->ar & 0xfe) >> (c->ar & 1 ? 0 : 8));
		inc_ar(c, 1);
		return res;
	}
	return c->sr;
}

void hd63484_write8(hd63484_t *c, int offset, uint8_t data)
{
	if (offset & 1) {
		c->vreg[c->ar] = data;
		if (c->ar < 2) {
			queue_w(c, data);
			if (c->ar & 1)
				process_fifo(c);
			c->ar ^= 1;
		} else
			video_registers_w(c, c->ar & 0xfe);
		inc_ar(c, 1);
	} else
		c->ar = data;
}

void hd63484_init(hd63484_t *c, uint16_t *vram, int width, int height)
{
	memset(c, 0, sizeof(*c));
	c->vram = vram;
	c->fifo_ptr = c->fifo_r_ptr = -1;
	c->scr_w = width;
	c->scr_h = height;
	c->vis_x0 = 0;
	c->vis_x1 = width - 1;
	c->vis_y0 = 0;
	c->vis_y1 = height - 1;
}

void hd63484_reset(hd63484_t *c)
{
	c->sr = SR_CED | SR_WFR | SR_WFE;
	c->ccr = c->omr = c->edg = c->dcr = 0;
	c->hsw = 0;
	c->hc = c->hds = c->hdw = c->hws = c->hww = 0;
	c->vc = c->vws = c->vww = c->vds = 0;
	c->vsw = 0;
	c->sp[0] = c->sp[1] = c->sp[2] = 0;
	c->cl0 = c->cl1 = 0;
	c->xmin = c->ymin = c->xmax = c->ymax = 0;
	c->ppx = c->pzcx = c->psx = c->pzx = c->pex = 0;
	c->ppy = c->pzcy = c->psy = c->pzy = c->pey = 0;
	c->ar = 0;
	c->cr = 0;
	c->param_ptr = 0;
	c->rwp_dn = 0;
	c->org_dpa = 0;
	c->org_dn = 0;
	c->org_dpd = 0;
	c->ccmp = 0;
	c->mask = 0xffff;
	c->cpx = c->cpy = 0;
	c->dn = 0;
	memset(c->vreg, 0, sizeof(c->vreg));
	memset(c->fifo, 0, sizeof(c->fifo));
	memset(c->fifo_r, 0, sizeof(c->fifo_r));
	memset(c->pr, 0, sizeof(c->pr));
	memset(c->rwp, 0, sizeof(c->rwp));
	memset(c->mwr, 0, sizeof(c->mwr));
	memset(c->mwr_chr, 0, sizeof(c->mwr_chr));
	memset(c->sar, 0, sizeof(c->sar));
	memset(c->sda, 0, sizeof(c->sda));
	memset(c->pram, 0, sizeof(c->pram));
}

// MAME draw_graphics_line: the words of line y (the bitmap's own coordinates)
static void capture_line(const hd63484_t *c, uint16_t *out, int nw, int vs, int y, int layer_n, int active, int ins_window)
{
	const int bpp = hd63484_bpp(c);
	const int ppw = 16 / bpp;
	uint32_t base_offs = c->sar[layer_n] + (uint32_t)((y - vs) * c->mwr[layer_n]) + (uint32_t)c->external_skew;
	uint32_t wind_offs = c->sar[3] + (uint32_t)((y - c->vws) * c->mwr[3]) + (uint32_t)c->external_skew;
	const int step = (c->omr & 0x08) ? 2 : 1;
	const int gai = (c->omr >> 4) & 7;
	const int ppmc = ppw * (1 << gai) / step;
	int ws = c->hsw + c->hws + c->external_skew;
	if (c->omr & 0x08) {
		if (c->hww & 1)
			ws += step;
		if ((c->hws & 1) ^ (c->hds & 1))
			wind_offs++;
	}
	int x = c->vis_x0;
	for (int k = 0; k < nw; k++, x += ppw) {
		uint16_t data = 0;
		if (ins_window && x >= ws * ppmc && x < (ws + c->hww) * ppmc) {
			data = rw(c, wind_offs);
			wind_offs++;
		} else if (active)
			data = rw(c, base_offs);
		out[k] = data;
		base_offs++;
	}
}

int hd63484_capture(const hd63484_t *c, uint16_t *words, int stride, uint8_t *shown)
{
	const int ppw = 16 / hd63484_bpp(c);
	const int w = c->vis_x1 - c->vis_x0 + 1;
	int nw = (w + ppw - 1) / ppw;
	if (nw > stride)
		nw = stride;
	const int miny = c->vis_y0, maxy = c->vis_y1;
	const int l0 = miny + ((c->dcr & 0x2000) ? c->sp[0] : 0);
	const int l1 = l0 + c->sp[1];
	const int l2 = l1 + ((c->dcr & 0x0800) ? c->sp[2] : 0);
	for (int y = miny; y <= maxy; y++) {
		uint16_t *o = words + (size_t)(y - miny) * (size_t)stride;
		uint8_t *sh = &shown[y - miny];
		*sh = 0;
		if (!(c->omr & 0x4000))
			continue;
		const int ins_window = (c->dcr & 0x0200) && y >= c->vws && y < c->vws + c->vww;
		*sh = 1;
		if ((c->dcr & 0x2000) && y >= miny && y < l0)
			capture_line(c, o, nw, miny, y, 0, (c->dcr >> 12) & 1, ins_window);
		else if (y >= l0 && y < l1)
			capture_line(c, o, nw, l0, y, 1, (c->dcr >> 14) & 1, ins_window);
		else if ((c->dcr & 0x0800) && y >= l1 && y < l2)
			capture_line(c, o, nw, l1, y, 2, (c->dcr >> 10) & 1, ins_window);
		else
			*sh = 0;
	}
	return nw;
}
