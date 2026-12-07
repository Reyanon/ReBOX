/*  Atari DVG / AVG vector generators (avgdvg.h), after MAME src/devices/video/avgdvg.cpp (BSD-3-Clause,
    copyright-holders: Brad Oliver, Bernd Wiebelt, Allard van der Bas).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "avgdvg.h"
#include "../../rbx.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VGSLICE 10000
#define VGVECTOR 0
#define VGCLIP 1

#define OP0 (vg->op & 1)
#define OP1 (vg->op & 2)
#define OP2 (vg->op & 4)
#define OP3 (vg->op & 8)
#define ST3 (vg->state_latch & 8)

static inline uint32_t color111(int c)
{
	return (uint32_t)(((c >> 2) & 1 ? 0xff0000u : 0) | ((c >> 1) & 1 ? 0x00ff00u : 0) | (c & 1 ? 0x0000ffu : 0));
}

static void apply_flipping(const avgdvg_t *vg, int32_t *x, int32_t *y)
{
	if (vg->flip_x)
		*x += (vg->xcenter - *x) * 2;
	if (vg->flip_y)
		*y += (vg->ycenter - *y) * 2;
}

// ---- the vector buffer ----
static void add_point_buf(avgdvg_t *vg, int32_t x, int32_t y, uint32_t color, int intensity)
{
	if (vg->nvect < VG_MAXVECT) {
		vg_vec *v = &vg->vectbuf[vg->nvect++];
		v->status = VGVECTOR;
		v->x = x;
		v->y = y;
		v->color = color;
		v->intensity = intensity;
	}
}

static void add_clip(avgdvg_t *vg, int32_t xmin, int32_t ymin, int32_t xmax, int32_t ymax)
{
	if (vg->nvect < VG_MAXVECT) {
		vg_vec *v = &vg->vectbuf[vg->nvect++];
		v->status = VGCLIP;
		v->x = xmin;
		v->y = ymin;
		v->arg1 = xmax;
		v->arg2 = ymax;
	}
}

static void flush(avgdvg_t *vg)
{
	int32_t cx0 = INT32_MIN, cy0 = INT32_MIN, cx1 = INT32_MAX, cy1 = INT32_MAX;
	int i = 0;
	while (i < vg->nvect && vg->vectbuf[i].status == VGCLIP)
		i++;
	int32_t xs = i < vg->nvect ? vg->vectbuf[i].x : 0, ys = i < vg->nvect ? vg->vectbuf[i].y : 0;
	for (i = 0; i < vg->nvect; i++) {
		const vg_vec *v = &vg->vectbuf[i];
		if (v->status == VGVECTOR) {
			int32_t x0 = xs, y0 = ys, x1 = v->x, y1 = v->y;
			xs = x1;
			ys = y1;
			if ((x0 < cx0 && x1 < cx0) || (x0 > cx1 && x1 > cx1))
				continue;
			if (x0 < cx0) {
				y0 += (int32_t)((int64_t)(cx0 - x0) * (int64_t)(y1 - y0) / (x1 - x0));
				x0 = cx0;
			} else if (x0 > cx1) {
				y0 += (int32_t)((int64_t)(cx1 - x0) * (int64_t)(y1 - y0) / (x1 - x0));
				x0 = cx1;
			}
			if (x1 < cx0) {
				y1 += (int32_t)((int64_t)(cx0 - x1) * (int64_t)(y1 - y0) / (x1 - x0));
				x1 = cx0;
			} else if (x1 > cx1) {
				y1 += (int32_t)((int64_t)(cx1 - x1) * (int64_t)(y1 - y0) / (x1 - x0));
				x1 = cx1;
			}
			if ((y0 < cy0 && y1 < cy0) || (y0 > cy1 && y1 > cy1))
				continue;
			if (y0 < cy0) {
				x0 += (int32_t)((int64_t)(cy0 - y0) * (int64_t)(x1 - x0) / (y1 - y0));
				y0 = cy0;
			} else if (y0 > cy1) {
				x0 += (int32_t)((int64_t)(cy1 - y0) * (int64_t)(x1 - x0) / (y1 - y0));
				y0 = cy1;
			}
			if (y1 < cy0) {
				x1 += (int32_t)((int64_t)(cy0 - y1) * (int64_t)(x1 - x0) / (y1 - y0));
				y1 = cy0;
			} else if (y1 > cy1) {
				x1 += (int32_t)((int64_t)(cy1 - y1) * (int64_t)(x1 - x0) / (y1 - y0));
				y1 = cy1;
			}
			rbx_vector_add(vg->list, &vg->count, x0, y0, v->color, 0);
			rbx_vector_add(vg->list, &vg->count, x1, y1, v->color, v->intensity);
		} else {
			cx0 = v->x;
			cy0 = v->y;
			cx1 = v->arg1;
			cy1 = v->arg2;
			if (cx0 > cx1) { const int32_t t = cx0; cx0 = cx1; cx1 = t; }
			if (cy0 > cy1) { const int32_t t = cy0; cy0 = cy1; cy1 = t; }
		}
	}
	vg->nvect = 0;
}

// ---- DVG ----
static void dvg_draw_to(avgdvg_t *vg, int x, int y, int intensity)
{
	if (((x | y) & 0x400) == 0) {
		int32_t px = (vg->dvg_xoff + x) << 16, py = (vg->dvg_yoff - y) << 16;
		apply_flipping(vg, &px, &py);
		add_point_buf(vg, px, py, 0xffffff, intensity << 4);
	}
}

// the pulses of the two 7497 rate multipliers (m: the 12-bit rate) in counts 1..fin: count c pulses when bit
// 11 - (its lowest set bit) of m is set
static int rate_pulses(int m, int fin)
{
	int n = 0;
	for (int k = 0; k < 12; k++)
		if (m & (0x800 >> k))
			n += (fin >> k) - (fin >> (k + 1));
	return n;
}

static int dvg_handler(avgdvg_t *vg, int h)
{
	switch (h) {
	case 0:   // dmapush
		if (!OP0) {
			vg->sp = (uint8_t)((vg->sp + 1) & 0xf);
			vg->stack[vg->sp & 3] = vg->pc;
		}
		return 0;
	case 1:   // dmald
		if (vg->op == 0xd) {
			vg->pc = vg->stack[vg->sp & 3];
			vg->sp = (uint8_t)((vg->sp - 1) & 0xf);
		} else
			vg->pc = vg->dvy & 0xfff;
		return 0;
	case 2: {   // gostrobe
		int scale;
		if (vg->op == 0xf) {
			scale = (vg->scale + (((vg->dvy & 0x800) >> 11) | (((vg->dvx & 0x800) ^ 0x800) >> 10) |
			                      ((vg->dvx & 0x800) >> 9))) & 0xf;
			vg->dvy &= 0xf00;
			vg->dvx &= 0xf00;
		} else
			scale = (vg->scale + vg->op) & 0xf;
		const int fin = 0xfff - (((2 << scale) & 0x7ff) ^ 0xfff);
		const int dx = (vg->dvx & 0x400) ? -1 : 1, dy = (vg->dvy & 0x400) ? -1 : 1;
		const int mx = (vg->dvx << 2) & 0xfff, my = (vg->dvy << 2) & 0xfff;
		vg->xpos = (vg->xpos + dx * rate_pulses(mx, fin)) & 0xfff;
		vg->ypos = (vg->ypos + dy * rate_pulses(my, fin)) & 0xfff;
		dvg_draw_to(vg, vg->xpos, vg->ypos, vg->intensity);
		return 8 * fin;
	}
	case 3:   // haltstrobe
		vg->halt = (uint8_t)OP0;
		if (!OP0) {
			vg->xpos = vg->dvx & 0xfff;
			vg->ypos = vg->dvy & 0xfff;
			vg->scale = vg->intensity;
			dvg_draw_to(vg, vg->xpos, vg->ypos, 0);
		}
		return 0;
	case 4:   // latch0
		vg->dvy &= 0xf00;
		if (vg->op == 0xf) {   // (SVEC: the low byte is latch3's)
			vg->dvx = (uint16_t)((vg->dvx & 0xff) | ((vg->data & 0xf) << 8));
			vg->intensity = (uint8_t)(vg->data >> 4);
		} else
			vg->dvy |= vg->data;
		vg->pc++;
		return 0;
	case 5:   // latch1
		vg->op = (uint8_t)(vg->data >> 4);
		vg->dvy = (uint16_t)((vg->dvy & 0xff) | ((vg->data & 0xf) << 8));
		return 0;
	case 6:   // latch2
		vg->dvx = (uint16_t)((vg->dvx & 0xf00) | vg->data);
		vg->pc++;
		return 0;
	default:  // latch3
		vg->dvx = (uint16_t)((vg->dvx & 0xff) | ((vg->data & 0xf) << 8));
		vg->intensity = (uint8_t)(vg->data >> 4);
		return 0;
	}
}

// ---- AVG ----
static void avg_add(avgdvg_t *vg, int32_t x, int32_t y, uint32_t color, int intensity)
{
	apply_flipping(vg, &x, &y);
	add_point_buf(vg, x, y, color, intensity);
}

static int avg_strobe3_common(avgdvg_t *vg)
{
	int cycles = 0;
	vg->halt = (uint8_t)OP0;
	if ((vg->op & 5) == 0) {   // (VCTR, SVEC)
		cycles = OP1 ? 0x100 - (vg->timer & 0xff) : 0x8000 - vg->timer;
		vg->timer = 0;
		const int64_t f = (int64_t)cycles * (vg->scale ^ 0xff);
		vg->xpos += (int32_t)(((int64_t)((((vg->dvx >> 3) ^ vg->xdac_xor) - 0x200)) * f) >> 4);
		vg->ypos -= (int32_t)(((int64_t)((((vg->dvy >> 3) ^ vg->ydac_xor) - 0x200)) * f) >> 4);
	}
	if (OP2) {   // (CNTR)
		cycles = 0x8000 - vg->timer;
		vg->timer = 0;
		vg->xpos = vg->xcenter;
		vg->ypos = vg->ycenter;
		avg_add(vg, vg->xpos, vg->ypos, 0, 0);
	}
	return cycles;
}

static int avg_point_intensity(const avgdvg_t *vg)
{
	return ((vg->int_latch >> 1) == 1 ? vg->intensity : (vg->int_latch & 0xe)) << 4;
}

static int avg_handler(avgdvg_t *vg, int h)
{
	switch (h) {
	case 0:   // latch0
		vg->dvy = (uint16_t)((vg->dvy & 0x1f00) | vg->data);
		vg->pc++;
		return 0;
	case 1:   // latch1
		vg->dvy12 = (uint8_t)((vg->data >> 4) & 1);
		vg->op = (uint8_t)(vg->data >> 5);
		vg->int_latch = 0;
		vg->dvy = (uint16_t)((vg->dvy12 << 12) | ((vg->data & 0xf) << 8));
		vg->dvx = 0;
		vg->pc++;
		return 0;
	case 2:   // latch2
		vg->dvx = (uint16_t)((vg->dvx & 0x1f00) | vg->data);
		vg->pc++;
		return 0;
	case 3:   // latch3
		vg->int_latch = (uint8_t)(vg->data >> 4);
		vg->dvx = (uint16_t)(((vg->int_latch & 1) << 12) | ((vg->data & 0xf) << 8) | (vg->dvx & 0xff));
		vg->pc++;
		return 0;
	case 4:   // strobe0
		if (OP0)
			vg->stack[vg->sp & 3] = vg->pc;
		else {
			// normalization: dvx / dvy doubled and the time halved while both have room
			for (int i = 0; i < 15 && ((vg->dvy ^ (vg->dvy << 1)) & 0x1000) == 0 &&
			                ((vg->dvx ^ (vg->dvx << 1)) & 0x1000) == 0; i++) {
				vg->dvy = (uint16_t)((vg->dvy & 0x1000) | ((vg->dvy << 1) & 0x1fff));
				vg->dvx = (uint16_t)((vg->dvx & 0x1000) | ((vg->dvx << 1) & 0x1fff));
				vg->timer >>= 1;
				vg->timer |= (uint16_t)(0x4000 | (OP1 << 6));
			}
			if (OP1)
				vg->timer &= 0xff;
		}
		return 0;
	case 5:   // strobe1
		if (OP2) {
			if (OP1)
				vg->sp = (uint8_t)((vg->sp - 1) & 0xf);
			else
				vg->sp = (uint8_t)((vg->sp + 1) & 0xf);
		} else {
			for (int i = vg->bin_scale; i > 0; i--) {
				vg->timer >>= 1;
				vg->timer |= (uint16_t)(0x4000 | (OP1 << 6));
			}
			if (OP1)
				vg->timer &= 0xff;
		}
		return 0;
	case 6:   // strobe2
		if (OP2) {
			if (OP1 && !OP0)
				vg->pc = vg->stack[vg->sp & 3];
			else {
				vg->pc = (uint16_t)(vg->dvy << 1);
				// Tempest runs its list in a loop (a JMPL back to 0, no HALT, no GO for many frames): each pass is
				// shown as a frame of its own (MAME's display follows it the same)
				if (vg->type == VG_AVG_TEMPEST && OP1 && vg->pc == 0 && vg->nvect > 10) {
					vg->count = 0;
					flush(vg);
				}
			}
		} else if (vg->dvy12) {
			vg->scale = (uint8_t)(vg->dvy & 0xff);
			vg->bin_scale = (uint8_t)((vg->dvy >> 8) & 7);
		} else {
			switch (vg->type) {
			case VG_AVG_MHAVOC:   // (the vector ROM page, the sparkle)
				vg->map = (uint8_t)((vg->dvy >> 8) & 3);
				vg->enspkl = (uint8_t)((vg->dvy >> 11) & 1);
				/* fall through */
			case VG_AVG_TEMPEST:
				vg->intensity = (uint8_t)((vg->dvy >> 4) & 0xf);
				vg->color = (uint8_t)(vg->dvy & 0xf);
				break;
			case VG_AVG_STARWARS:
				vg->intensity = (uint8_t)(vg->dvy & 0xff);
				vg->color = (uint8_t)((vg->dvy >> 8) & 0xf);
				break;
			case VG_AVG_BZONE:
				vg->intensity = (uint8_t)((vg->dvy >> 4) & 0xf);
				if (!(vg->dvy & 0x400)) {
					vg->lst = vg->dvy & 0x200;
					vg->hst = vg->lst ^ 0x200;
					vg->izblank = (uint16_t)(vg->dvy & 0x100);
					// the clip window: the beam's position latched as one corner (lst) or the other (hst)
					int32_t x = vg->xpos, y = vg->ypos;
					apply_flipping(vg, &x, &y);
					if (vg->lst) {
						vg->clipx_max = x;
						vg->clipy_max = y;
					} else {
						vg->clipx_min = x;
						vg->clipy_min = y;
					}
					add_clip(vg, vg->clipx_min, vg->clipy_min, vg->clipx_max, vg->clipy_max);
				}
				break;
			default:
				vg->intensity = (uint8_t)((vg->dvy >> 4) & 0xf);
				vg->color = (uint8_t)(vg->dvy & 7);
				break;
			}
		}
		return 0;
	default: {   // strobe3
		const int cycles = avg_strobe3_common(vg);
		if ((vg->op & 5) == 0) {
			uint32_t col;
			switch (vg->type) {
			case VG_AVG_TEMPEST: {
				const uint8_t d = vg->colorram ? vg->colorram[vg->color & 0xf] : 0;
				const int b3 = (~d >> 3) & 1, b2 = (~d >> 2) & 1, b1 = (~d >> 1) & 1, b0 = ~d & 1;
				col = (uint32_t)((b1 * 0xf3 + b0 * 0x0c) << 16 | (b3 * 0xf3) << 8 | (b2 * 0xf3));
				break;
			}
			case VG_AVG_BZONE:
				col = color111(7);
				break;
			case VG_AVG_MHAVOC: {   // (the colour RAM; a sparkling vector takes its colour from the shift register)
				int c = vg->color;
				if (vg->enspkl) {
					for (int i = 0; i < cycles / 8 && i < 16; i++)
						vg->spkl_shift = (uint8_t)(((vg->spkl_shift << 1) & 0x7e) |
						                           (((vg->spkl_shift >> 6) ^ (vg->spkl_shift >> 5) ^ 1) & 1));
					c = 0x10 | (vg->spkl_shift & 0xf);
				}
				const uint8_t d = vg->colorram ? vg->colorram[c & 0x1f] : 0;
				const int b3 = (~d >> 3) & 1, b2 = (~d >> 2) & 1, b1 = (~d >> 1) & 1, b0 = ~d & 1;
				col = (uint32_t)((b3 * 0xcb + b2 * 0x34) << 16 | (b1 * 0xcb) << 8 | (b0 * 0xcb));
				break;
			}
			case VG_AVG_STARWARS:   // (the 8-bit intensity scaled by the latch's 3 bits)
				avg_add(vg, vg->xpos, vg->ypos, color111(vg->color), ((vg->int_latch >> 1) * vg->intensity) >> 3);
				return cycles;
			default:
				col = color111(vg->color);
				break;
			}
			avg_add(vg, vg->xpos, vg->ypos, col, avg_point_intensity(vg));
		}
		return cycles;
	}
	}
}

static void update_databus(avgdvg_t *vg)
{
	if (vg->type == VG_DVG)
		vg->data = vg->read(vg->ctx, vg->membase + (uint32_t)(((vg->pc & 0xfff) << 1) | (vg->state_latch & 1)));
	else if (vg->type == VG_AVG_MHAVOC && (vg->pc & 0x2000) && vg->bankrom)   // (the paged vector ROM)
		vg->data = vg->bankrom[(vg->map << 13) | ((vg->pc ^ 1) & 0x1fff)];
	else if (vg->type == VG_AVG_STARWARS)   // (the 6809's big-endian words: the high byte first as it is)
		vg->data = vg->read(vg->ctx, vg->membase + (uint32_t)vg->pc);
	else
		vg->data = vg->read(vg->ctx, vg->membase + (uint32_t)(vg->pc ^ 1));
}

static int state_addr(const avgdvg_t *vg)
{
	if (vg->type == VG_DVG)
		return (((vg->state_latch >> 4) ^ 1) << 7) | ((OP3 ? (vg->op & 7) : 0) << 4) | (vg->state_latch & 0xf);
	return (((vg->state_latch >> 4) ^ 1) << 7) | ((vg->op & 7) << 4) | (vg->state_latch & 0xf);
}

// one slice from time t (MAME run_state_machine)
static void run_slice(avgdvg_t *vg, int64_t t)
{
	int cycles = 0;
	while (cycles < VGSLICE) {
		vg->state_latch = (uint8_t)((vg->state_latch & 0x10) | (vg->prom[state_addr(vg)] & 0xf));
		if (ST3) {
			update_databus(vg);
			cycles += vg->type == VG_DVG ? dvg_handler(vg, vg->state_latch & 7) : avg_handler(vg, vg->state_latch & 7);
		}
		if (vg->halt && !(vg->state_latch & 0x10))
			vg->halt_at = t + cycles;
		vg->state_latch = (uint8_t)((vg->halt << 4) | (vg->state_latch & 0xf));
		cycles += 8;
		if (vg->halt && vg->state_latch == 0x10 && (vg->prom[state_addr(vg)] & 0xf) == 0)
			break;   // (halted in the idle state: nothing changes until the next GO)
	}
	vg->resume_at = vg->halt ? -1 : t + cycles;
}

void avgdvg_run(avgdvg_t *vg, int64_t now)
{
	for (;;) {
		if (vg->halt_at >= 0 && vg->halt_at <= now && (vg->resume_at < 0 || vg->halt_at <= vg->resume_at)) {
			vg->halt = vg->sync_halt = 1;   // (vg_set_halt(1))
			vg->last_ev = vg->halt_at;
			vg->halt_at = -1;
			continue;
		}
		if (vg->resume_at >= 0 && vg->resume_at <= now) {
			vg->last_ev = vg->resume_at;
			run_slice(vg, vg->resume_at);
			continue;
		}
		break;
	}
}

void avgdvg_go(avgdvg_t *vg, int64_t now)
{
	avgdvg_run(vg, now);
	if (vg->type == VG_DVG) {   // (vggo: the DVG's latches cleared, its first DMA load jumps to 0)
		vg->dvy = 0;
		vg->op = 0;
	} else
		vg->pc = 0;
	if (vg->sync_halt && vg->nvect > 10)
		vg->count = 0;   // (the vector list cleared: a new frame)
	flush(vg);
	vg->halt = vg->sync_halt = 0;
	vg->resume_at = now;
	avgdvg_run(vg, now);
}

int avgdvg_done(avgdvg_t *vg, int64_t now)
{
	avgdvg_run(vg, now);
	return vg->sync_halt;
}

void avgdvg_rebase(avgdvg_t *vg, int64_t d)
{
	if (vg->resume_at >= 0)
		vg->resume_at -= d;
	if (vg->halt_at >= 0)
		vg->halt_at -= d;
	vg->last_ev -= d;
}

void avgdvg_reset(avgdvg_t *vg)
{
	memset(vg, 0, offsetof(avgdvg_t, state_end));
	vg->resume_at = -1;
	vg->halt_at = -1;
	vg->xdac_xor = 0x200;
	vg->ydac_xor = 0x200;
	vg->halt = 1;   // (vgrst: halted, the state latch 0)
	vg->sync_halt = vg->type == VG_DVG;   // (MAME: an AVG's done line reads 0 until the first reset_w / halt)
	vg->state_latch = 0x10;
	vg->count = 0;
}

void avgdvg_reset_w(avgdvg_t *vg)
{
	vg->state_latch = 0;   // (vgrst)
	vg->bin_scale = 0;
	vg->scale = 0;
	vg->color = 0;
	vg->halt = vg->sync_halt = 1;
}

int avgdvg_init(avgdvg_t *vg, int type, const uint8_t *prom, uint8_t (*read)(void *ctx, uint32_t a), void *ctx,
                uint32_t membase, int vminx, int vmaxx, int vminy, int vmaxy)
{
	memset(vg, 0, sizeof(*vg));
	vg->type = type;
	vg->prom = prom;
	vg->read = read;
	vg->ctx = ctx;
	vg->membase = membase;
	vg->xmin = vminx;
	vg->ymin = vminy;
	vg->xcenter = ((vmaxx - vminx) / 2) << 16;
	vg->ycenter = ((vmaxy - vminy) / 2) << 16;
	vg->dvg_xoff = vminx - 512;   // (MAME: xmin + x - 512, ymin + 512 - y; the screen counts from 0)
	vg->dvg_yoff = vminy + 512;
	vg->vectbuf = calloc(VG_MAXVECT, sizeof(vg_vec));
	vg->list = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	if (!vg->vectbuf || !vg->list) {
		avgdvg_exit(vg);
		return -1;
	}
	avgdvg_reset(vg);
	return 0;
}

void avgdvg_exit(avgdvg_t *vg)
{
	free(vg->vectbuf);
	vg->vectbuf = NULL;
	free(vg->list);
	vg->list = NULL;
	vg->count = 0;
}

int avgdvg_state(avgdvg_t *vg, void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "vg", vg, (uint32_t)offsetof(avgdvg_t, state_end));
	uint32_t n = (uint32_t)vg->nvect * (uint32_t)sizeof(vg_vec);
	void *p = rbx_state_var(ctx, "vg_buf", &n, load);
	if (p) {
		if (load) {
			if (n <= VG_MAXVECT * sizeof(vg_vec))
				memcpy(vg->vectbuf, p, n);
			else
				rc = -1;
		} else
			memcpy(p, vg->vectbuf, n);
	} else if (load)
		rc = -1;
	uint32_t m = (uint32_t)vg->count * (uint32_t)sizeof(rbx_vpoint);
	p = rbx_state_var(ctx, "vg_list", &m, load);
	if (p) {
		if (load) {
			if (m <= RBX_VECTOR_MAX_POINTS * sizeof(rbx_vpoint)) {
				memcpy(vg->list, p, m);
				vg->count = (int)(m / sizeof(rbx_vpoint));
			} else
				rc = -1;
		} else
			memcpy(p, vg->list, m);
	} else if (load)
		rc = -1;
	return rc ? -1 : 0;
}
