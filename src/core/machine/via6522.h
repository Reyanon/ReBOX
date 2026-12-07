/*  MOS 6522 VIA, ported to C from MAME src/devices/machine/6522via.cpp (BSD-3-Clause, copyright-holders: Peter Trauner,
    Mathis Rosenhauer).
    Ports A / B with their DDRs and latches, CA1 / CA2 / CB1 / CB2 (input edges, handshake, pulse and fixed outputs),
    timer 1 (one-shot / continuous, PB7), timer 2 (one-shot / PB6 pulse counting), IFR / IER and the IRQ output, as
    MAME. The shift register only holds its value (no shifting: no board here uses it).
    Time is the board's count of VIA clocks (the "now" arguments); the timers fire in via6522_update, and
    via6522_next_event tells the board how far its CPU may run before the next one.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_VIA6522_H
#define RBX_VIA6522_H

#include <stddef.h>
#include <stdint.h>

#define VIA6522_NEVER INT64_MAX

typedef struct via6522_s via6522_t;
struct via6522_s {
	// state (saved: up to the callbacks)
	int64_t t1_at, t2_at, ca2_at, time1, time2;   // the timers' expiry (VIA6522_NEVER: off), the free-run origins
	uint8_t out_a, out_b, ddr_a, ddr_b, latch_a, latch_b, in_a, in_b;
	uint8_t pcr, acr, ier, ifr, sr;
	uint8_t t1ll, t1lh, t2ll, t2lh, t1cl, t1ch, t2cl, t2ch;
	uint8_t t1_active, t1_pb7, t2_active;
	uint8_t out_ca2, out_cb1, out_cb2, in_ca1, in_ca2, in_cb1, in_cb2;
	uint8_t pad_[2];
	// callbacks (configuration; NULL = not connected)
	uint8_t (*in_a_cb)(void *user);   // (MAME readpa: the port's input; 0xff when not set)
	uint8_t (*in_b_cb)(void *user);
	void (*out_a_cb)(void *user, uint8_t data);
	void (*out_b_cb)(void *user, uint8_t data);
	void (*ca2_cb)(void *user, int state);
	void (*cb1_cb)(void *user, int state);
	void (*cb2_cb)(void *user, int state);
	void (*irq_cb)(void *user, int state);
	void *user;
};
#define VIA6522_STATE_SIZE ((uint32_t)offsetof(via6522_t, in_a_cb))

// MAME constructor + device_start (the callbacks cleared: set them after), then call via6522_reset
void via6522_init(via6522_t *v, int64_t now);
void via6522_reset(via6522_t *v);
uint8_t via6522_read(via6522_t *v, int offset, int64_t now);
void via6522_write(via6522_t *v, int offset, uint8_t data, int64_t now);
// the timers that expire up to now (in time order)
void via6522_update(via6522_t *v, int64_t now);
int64_t via6522_next_event(const via6522_t *v);
// inputs
void via6522_write_ca1(via6522_t *v, int state);
void via6522_write_ca2(via6522_t *v, int state);
void via6522_write_cb1(via6522_t *v, int state);
void via6522_write_cb2(via6522_t *v, int state);
void via6522_write_pa(via6522_t *v, uint8_t data);
void via6522_write_pb(via6522_t *v, uint8_t data);
void via6522_set_pb_line(via6522_t *v, int line, int state);
static inline int via6522_irq(const via6522_t *v) { return (v->ifr & 0x80) != 0; }

#endif
