/*  GI SP0250 LPC speech synthesizer, ported to C from MAME 0.289 src/devices/sound/sp0250.cpp, sp0250.h
    (BSD-3-Clause, copyright-holders: Olivier Galibert). The frame-rate output (MAME without set_pwm_mode): a sample of
    next() / 128 at clock / 2 / 156 (10 kHz at 3.12 MHz); the driver calls sp0250_next for each one, in time order with
    its FIFO writes and DRQ reads (MAME's stream update before them).
    Left out: the PWM output mode, the DRQ timer (the boards that use one).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SP0250_H
#define RBX_SP0250_H

#include <stdint.h>

typedef struct { int16_t F, B, z1, z2; } sp0250_filter_t;

typedef struct {
	uint8_t voiced, pitch, pcount, repeat, rcount, fifo_pos;
	int16_t amp;
	uint16_t lfsr;
	sp0250_filter_t filter[6];
	uint8_t fifo[15];
	uint8_t pad_;
} sp0250_t;

void sp0250_init(sp0250_t *s);                  // (power on: MAME's constructor and device_reset)
void sp0250_reset(sp0250_t *s);                 // MAME device_reset (load_values)
void sp0250_write(sp0250_t *s, uint8_t data);
static inline int sp0250_drq(const sp0250_t *s) { return s->fifo_pos != 15; }   // (1 = asserted)
int sp0250_next(sp0250_t *s);                   // the next sample, -64 .. 63 (MAME next())

#endif
