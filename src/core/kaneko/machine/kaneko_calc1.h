/*  Kaneko CALC1 (kaneko_hit type 0: Gals Panic, Sand Scorpion): two boxes' overlap test, a 16 x 16 multiplier and a
    random number. Ported from MAME 0.289 src/mame/kaneko/kaneko_hit.cpp (BSD-3-Clause, copyright-holders: Luca Elia,
    David Haywood). Air Buster and EXPRO-02 keep their own copies (their save state layout).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_KANEKO_CALC1_H
#define RBX_KANEKO_CALC1_H

#include <stdint.h>

typedef struct {   // (saved as a block)
	uint16_t x1p, y1p, x1s, y1s, x2p, y2p, x2s, y2s, mult_a, mult_b;
	uint32_t rng;   // (MAME running_machine::rand)
} kaneko_calc1;

void kaneko_calc1_reset(kaneko_calc1 *c, uint32_t seed);
uint16_t kaneko_calc1_r(kaneko_calc1 *c, int offset);   // (word offset)
void kaneko_calc1_w(kaneko_calc1 *c, int offset, uint16_t data, uint16_t mask);

#endif
