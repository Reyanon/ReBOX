/*  Atari Math Box (Battlezone, Red Baron, Tempest), ported from MAME 0.289 src/mame/atari/mathbox.cpp
    (BSD-3-Clause, copyright-holders: Eric Smith). The struct is plain state (saved by the board); the status is
    always "done".
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_MATHBOX_H
#define RBX_MATHBOX_H

#include <stdint.h>

typedef struct {
	int16_t result;
	int16_t reg[16];
} mathbox_t;

void mathbox_reset(mathbox_t *m);
void mathbox_go_w(mathbox_t *m, int offset, uint8_t data);
static inline uint8_t mathbox_status_r(const mathbox_t *m) { (void)m; return 0x00; }
static inline uint8_t mathbox_lo_r(const mathbox_t *m) { return (uint8_t)(m->result & 0xff); }
static inline uint8_t mathbox_hi_r(const mathbox_t *m) { return (uint8_t)((m->result >> 8) & 0xff); }

#endif
