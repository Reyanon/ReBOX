/*  GI SP0250 LPC speech synthesizer, ported to C from MAME 0.289 src/devices/sound/sp0250.cpp
    (BSD-3-Clause, copyright-holders: Olivier Galibert). See sp0250.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "sp0250.h"

#include <string.h>

static uint16_t sp0250_ga(uint8_t v) { return (uint16_t)((v & 0x1f) << (v >> 5)); }

static int16_t sp0250_gc(uint8_t v)
{
	// internal ROM to the chip, cf. the manual
	static const uint16_t coefs[128] = {
		  0,   9,  17,  25,  33,  41,  49,  57,  65,  73,  81,  89,  97, 105, 113, 121,
		129, 137, 145, 153, 161, 169, 177, 185, 193, 201, 209, 217, 225, 233, 241, 249,
		257, 265, 273, 281, 289, 297, 301, 305, 309, 313, 317, 321, 325, 329, 333, 337,
		341, 345, 349, 353, 357, 361, 365, 369, 373, 377, 381, 385, 389, 393, 397, 401,
		405, 409, 413, 417, 421, 425, 427, 429, 431, 433, 435, 437, 439, 441, 443, 445,
		447, 449, 451, 453, 455, 457, 459, 461, 463, 465, 467, 469, 471, 473, 475, 477,
		479, 481, 482, 483, 484, 485, 486, 487, 488, 489, 490, 491, 492, 493, 494, 495,
		496, 497, 498, 499, 500, 501, 502, 503, 504, 505, 506, 507, 508, 509, 510, 511
	};
	int16_t res = (int16_t)coefs[v & 0x7f];
	if (!(v & 0x80))
		res = (int16_t)-res;
	return res;
}

static void load_values(sp0250_t *s)
{
	s->filter[0].B = sp0250_gc(s->fifo[0]);
	s->filter[0].F = sp0250_gc(s->fifo[1]);
	s->amp = (int16_t)sp0250_ga(s->fifo[2]);
	s->filter[1].B = sp0250_gc(s->fifo[3]);
	s->filter[1].F = sp0250_gc(s->fifo[4]);
	s->pitch = s->fifo[5];
	s->filter[2].B = sp0250_gc(s->fifo[6]);
	s->filter[2].F = sp0250_gc(s->fifo[7]);
	s->repeat = s->fifo[8] & 0x3f;
	s->voiced = s->fifo[8] & 0x40;
	s->filter[3].B = sp0250_gc(s->fifo[9]);
	s->filter[3].F = sp0250_gc(s->fifo[10]);
	s->filter[4].B = sp0250_gc(s->fifo[11]);
	s->filter[4].F = sp0250_gc(s->fifo[12]);
	s->filter[5].B = sp0250_gc(s->fifo[13]);
	s->filter[5].F = sp0250_gc(s->fifo[14]);
	s->fifo_pos = 0;
	s->pcount = 0;
	s->rcount = 0;
	for (int f = 0; f < 6; f++)
		s->filter[f].z1 = s->filter[f].z2 = 0;
}

void sp0250_init(sp0250_t *s)
{
	memset(s, 0, sizeof(*s));
	s->lfsr = 0x7fff;
	load_values(s);
}

void sp0250_reset(sp0250_t *s) { load_values(s); }

void sp0250_write(sp0250_t *s, uint8_t data)
{
	if (s->fifo_pos != 15)
		s->fifo[s->fifo_pos++] = data;
}

static inline int16_t filter_apply(sp0250_filter_t *f, int16_t in)
{
	const int16_t z0 = (int16_t)(in + ((f->z1 * f->F) >> 8) + ((f->z2 * f->B) >> 9));
	f->z2 = f->z1;
	f->z1 = z0;
	return z0;
}

int sp0250_next(sp0250_t *s)
{
	if (s->rcount >= s->repeat) {
		if (s->fifo_pos == 15)
			load_values(s);
		else {
			// the SP0250 runs "NOPs" with a repeat count of 1 and the pitch unchanged while waiting for input
			s->repeat = 1;
			s->pcount = 0;
			s->rcount = 0;
		}
	}
	// the 15-bit LFSR, clocked every sample voiced or not
	s->lfsr ^= (uint16_t)((s->lfsr ^ (s->lfsr >> 1)) << 15);
	s->lfsr >>= 1;
	int16_t z0;
	if (s->voiced)
		z0 = s->pcount == 0 ? s->amp : 0;
	else
		z0 = (s->lfsr & 1) ? s->amp : (int16_t)-s->amp;
	for (int f = 0; f < 6; f++)
		z0 = filter_apply(&s->filter[f], z0);
	// the amplitude is about 13 bits: to 7 (it may clip)
	int dac = z0 >> 6;
	if (dac < -64)
		dac = -64;
	if (dac > 63)
		dac = 63;
	if (s->pcount++ == s->pitch) {
		s->pcount = 0;
		s->rcount++;
	}
	return dac;
}
