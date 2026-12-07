/*  Intel 8253 programmable interval timer, ported to C from MAME 0.289 src/devices/machine/pit8253.cpp
    (BSD-3-Clause, copyright-holders: Wilbert Pol, Nathan Woods).
    Time is the caller's clock (int64 ticks); each counter has a period in those ticks (its CLK input), or 0 when the
    board clocks it by hand (pit8253_clk). MAME's synchronize()d writes take effect at the time given.
    The counter outputs go to out(ctx, counter, state); pit8253_next() is the next time a counter needs an update (its
    output may change then; INT64_MAX: none), pit8253_update() brings the counters up to a time.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_PIT8253_H
#define RBX_PIT8253_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	int64_t period;          // ticks per clock (0: clocked by hand)
	int64_t last_updated, next_update;
	uint16_t value, count, latch, lowcount;
	uint8_t control, status;
	uint8_t wmsb, rmsb;
	int8_t output, output_pin;
	uint8_t gate, gate_input, gate_rose, latched_count, latched_status, null_count, phase, clock_signal;
} pit8253_counter;

typedef struct {
	pit8253_counter c[3];
	void (*out)(void *ctx, int counter, int state);
	void *ctx;
} pit8253_t;

void pit8253_init(pit8253_t *p, int64_t period0, int64_t period1, int64_t period2);
void pit8253_reset(pit8253_t *p, int64_t now);
uint8_t pit8253_read(pit8253_t *p, int64_t now, int offset);
void pit8253_write(pit8253_t *p, int64_t now, int offset, uint8_t data);
void pit8253_gate(pit8253_t *p, int64_t now, int counter, int state);
void pit8253_clk(pit8253_t *p, int64_t now, int counter, int state);   // (a counter clocked by hand)
int64_t pit8253_next(const pit8253_t *p);
void pit8253_update(pit8253_t *p, int64_t now);   // (the counters whose next_update has come)

#ifdef __cplusplus
}
#endif

#endif
