/*  Kaneko CALC1 (kaneko_hit type 0). Ported from MAME 0.289 src/mame/kaneko/kaneko_hit.cpp (BSD-3-Clause,
    copyright-holders: Luca Elia, David Haywood).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "kaneko_calc1.h"

#include <stddef.h>
#include <string.h>

void kaneko_calc1_reset(kaneko_calc1 *c, uint32_t seed)
{
	memset(c, 0, sizeof(*c));
	c->rng = seed;
}

static uint16_t rand16(kaneko_calc1 *c)
{
	c->rng = 1664525u * c->rng + 1013904223u;
	return (uint16_t)((c->rng >> 16) | (c->rng << 16));
}

uint16_t kaneko_calc1_r(kaneko_calc1 *c, int offset)
{
	uint16_t data = 0;
	switch (offset) {
	case 0x04 / 2: {
		if (c->x1p > c->x2p) data |= 0x0200;
		else if (c->x1p == c->x2p) data |= 0x0400;
		else data |= 0x0800;
		if (c->y1p > c->y2p) data |= 0x2000;
		else if (c->y1p == c->y2p) data |= 0x4000;
		else data |= 0x8000;
		const int16_t x12 = (int16_t)(c->x1p - (c->x2p + c->x2s)), y12 = (int16_t)(c->y1p - (c->y2p + c->y2s));
		const int16_t x21 = (int16_t)(c->x1p + c->x1s - c->x2p), y21 = (int16_t)(c->y1p + c->y1s - c->y2p);
		if (x12 < 0 && y12 < 0 && x21 >= 0 && y21 >= 0)
			data |= 0x0001;
		return data;
	}
	case 0x10 / 2: return (uint16_t)(((uint32_t)c->mult_a * c->mult_b) >> 16);
	case 0x12 / 2: return (uint16_t)((uint32_t)c->mult_a * c->mult_b);
	case 0x14 / 2: return rand16(c);
	default: return 0;
	}
}

void kaneko_calc1_w(kaneko_calc1 *c, int offset, uint16_t data, uint16_t mask)
{
	uint16_t *r = NULL;
	switch (offset) {
	case 0x00 / 2: r = &c->x1p; break;
	case 0x02 / 2: r = &c->x1s; break;
	case 0x04 / 2: r = &c->y1p; break;
	case 0x06 / 2: r = &c->y1s; break;
	case 0x08 / 2: r = &c->x2p; break;
	case 0x0a / 2: r = &c->x2s; break;
	case 0x0c / 2: r = &c->y2p; break;
	case 0x0e / 2: r = &c->y2s; break;
	case 0x10 / 2: r = &c->mult_a; break;
	case 0x12 / 2: r = &c->mult_b; break;
	}
	if (r)
		*r = (uint16_t)((*r & ~mask) | (data & mask));
}
