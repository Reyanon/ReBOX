/*  MOS 6532 RIOT, ported to C from MAME src/devices/machine/mos6530.cpp (BSD-3-Clause, copyright-holders: Curt Coder).
    See mos6532.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "mos6532.h"

#include <string.h>

static void update_irq(mos6532_t *r)
{
	const int s = (r->ie_timer && r->irq_timer) || (r->ie_edge && r->irq_edge);
	if (s != r->irq) {
		r->irq = (uint8_t)s;
		if (r->irq_cb) r->irq_cb(r->user, s);
	}
}

static void update_pa(mos6532_t *r)
{
	if (r->pa_out_cb)
		r->pa_out_cb(r->user, (uint8_t)((r->pa_out & r->pa_ddr) | (r->pa_ddr ^ 0xff)));
}

static void update_pb(mos6532_t *r)
{
	if (r->pb_out_cb)
		r->pb_out_cb(r->user, (uint8_t)((r->pb_out & r->pb_ddr) | (r->pb_ddr ^ 0xff)));
}

static void edge_detect(mos6532_t *r)
{
	const uint8_t data = (uint8_t)((r->pa_out & r->pa_ddr) | (r->pa_in & ~r->pa_ddr));
	const int state = (data >> 7) & 1;
	if ((r->pa7 ^ state) && !(r->pa7_dir ^ state) && !r->irq_edge) {
		r->irq_edge = 1;
		update_irq(r);
	}
	r->pa7 = (uint8_t)state;
}

void mos6532_update(mos6532_t *r, int64_t now)
{
	while (r->timer_end <= now) {
		if (r->timer_counting) {
			r->timeout = r->timer_end;
			r->irq_timer = 1;
			update_irq(r);
		}
		r->timer_counting = 0;
		r->timer_end += 256;
	}
}

int64_t mos6532_next_event(const mos6532_t *r) { return r->timer_end; }

static void timer_start(mos6532_t *r, uint8_t data, int64_t now)
{
	r->timer_counting = 1;
	r->timer_end = now + 1 + ((int64_t)data << r->timershift);
}

static uint8_t get_timer(const mos6532_t *r, int64_t now)
{
	const int shift = r->timer_counting ? r->timershift : 0;
	const int64_t remain = r->timer_end - now;
	const uint8_t val = (uint8_t)(remain >> shift);
	return (remain & ((1 << shift) - 1)) ? val : (uint8_t)(val - 1);
}

void mos6532_init(mos6532_t *r)
{
	memset(r, 0, sizeof(*r));
	r->pa_in = r->pb_in = 0xff;
	r->pa7 = 1;
	r->timershift = 10;
	r->timer_counting = 1;
	r->timer_end = (int64_t)256 << 10;
	r->timeout = -1000;
}

void mos6532_reset(mos6532_t *r, int64_t now)
{
	mos6532_update(r, now);   // (the timer keeps running from power on)
	r->pa_out = r->pa_ddr = r->pb_out = r->pb_ddr = 0;
	r->ie_timer = r->ie_edge = r->irq_edge = 0;
	r->pa7_dir = 0;
	update_pa(r);
	update_pb(r);
	update_irq(r);
	edge_detect(r);
}

void mos6532_pa_w(mos6532_t *r, uint8_t data, uint8_t mask)
{
	r->pa_in = (uint8_t)((r->pa_in & ~mask) | (data & mask));
	edge_detect(r);
}

uint8_t mos6532_io_r(mos6532_t *r, int o, int64_t now)
{
	mos6532_update(r, now);
	if (!(o & 4)) {
		switch (o & 3) {
		case 0: return (uint8_t)((r->pa_out & r->pa_ddr) | (r->pa_in & ~r->pa_ddr));
		case 1: return r->pa_ddr;
		case 2: return (uint8_t)((r->pb_out & r->pb_ddr) | (r->pb_in & ~r->pb_ddr));
		default: return r->pb_ddr;
		}
	}
	if (o & 1) {   // irq_r
		const uint8_t d = (uint8_t)((r->irq_timer ? 0x80 : 0) | (r->irq_edge ? 0x40 : 0));
		if (r->irq_edge) {
			r->irq_edge = 0;
			update_irq(r);
		}
		return d;
	}
	{   // timer_r
		const uint8_t d = get_timer(r, now);
		if (r->timeout < now) {   // (not the very clock the IRQ was raised)
			r->irq_timer = 0;
			if (!r->timer_counting)
				timer_start(r, d, now);
		}
		r->ie_timer = (uint8_t)((o >> 3) & 1);
		update_irq(r);
		return d;
	}
}

void mos6532_io_w(mos6532_t *r, int o, uint8_t v, int64_t now)
{
	mos6532_update(r, now);
	if (!(o & 4)) {
		switch (o & 3) {
		case 0: r->pa_out = v; update_pa(r); edge_detect(r); break;
		case 1: r->pa_ddr = v; update_pa(r); edge_detect(r); break;
		case 2: r->pb_out = v; update_pb(r); break;
		case 3: r->pb_ddr = v; update_pb(r); break;
		}
		return;
	}
	if (o & 0x10) {   // timer_w (0x14-0x17 IRQ off, 0x1c-0x1f on)
		static const uint8_t ts[4] = { 0, 3, 6, 10 };
		r->timershift = ts[o & 3];
		timer_start(r, v, now);
		r->irq_timer = 0;
		r->ie_timer = (uint8_t)((o >> 3) & 1);
		update_irq(r);
	} else {          // edge_w
		r->pa7_dir = (uint8_t)(o & 1);
		r->ie_edge = (uint8_t)((o >> 1) & 1);
		update_irq(r);
	}
}
