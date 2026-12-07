/*  MOS 6532 RIOT (RAM, I/O, timer), ported to C from MAME src/devices/machine/mos6530.cpp (BSD-3-Clause,
    copyright-holders: Curt Coder), as misc/boards/gottlieb.c has it inline: ports A / B with their DDRs, the PA7 edge
    detector, the interval timer (1 / 8 / 64 / 1024) and its IRQ, the 128 bytes of RAM.
    Time is the board's count of RIOT clocks (the "now" arguments).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_MOS6532_H
#define RBX_MOS6532_H

#include <stddef.h>
#include <stdint.h>

typedef struct mos6532_s mos6532_t;
struct mos6532_s {
	// state (saved: up to the callbacks)
	int64_t timer_end, timeout;
	uint8_t ram[0x80];
	uint8_t pa_in, pa_out, pa_ddr, pb_in, pb_out, pb_ddr;
	uint8_t pa7, pa7_dir, ie_timer, irq_timer, ie_edge, irq_edge, timer_counting, timershift;
	uint8_t irq, pad_[7];
	// callbacks (configuration; NULL = not connected)
	void (*pa_out_cb)(void *user, uint8_t data);
	void (*pb_out_cb)(void *user, uint8_t data);
	void (*irq_cb)(void *user, int state);
	void *user;
};
#define MOS6532_STATE_SIZE ((uint32_t)offsetof(mos6532_t, pa_out_cb))

void mos6532_init(mos6532_t *r);   // (callbacks cleared: set them after)
void mos6532_reset(mos6532_t *r, int64_t now);
uint8_t mos6532_io_r(mos6532_t *r, int offset, int64_t now);   // io_map: 0x00-0x1f
void mos6532_io_w(mos6532_t *r, int offset, uint8_t data, int64_t now);
void mos6532_update(mos6532_t *r, int64_t now);   // the timer's expiries up to now
int64_t mos6532_next_event(const mos6532_t *r);
// MAME pa_w(offset, data, mask): the port A inputs (the PA7 edge detector follows)
void mos6532_pa_w(mos6532_t *r, uint8_t data, uint8_t mask);

#endif
