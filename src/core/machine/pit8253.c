/*  Intel 8253 programmable interval timer, ported to C from MAME 0.289 src/devices/machine/pit8253.cpp
    (BSD-3-Clause, copyright-holders: Wilbert Pol, Nathan Woods). See pit8253.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "pit8253.h"
#include "../rbx.h"

#include <string.h>

#define NEVER INT64_MAX
#define CTRL_ACCESS(control) (((control) >> 4) & 0x03)
#define CTRL_MODE(control)   (((control) >> 1) & (((control) & 0x04) ? 0x03 : 0x07))
#define CTRL_BCD(control)    (((control) >> 0) & 0x01)

static void flush_output(pit8253_t *p, int idx)
{
	pit8253_counter *c = &p->c[idx];
	int new_output = c->output;
	if (c->period == 0) {
		const int mode = CTRL_MODE(c->control);
		if ((mode == 2 || mode == 3) && c->gate_input == 0)
			new_output = 1;
	}
	if (new_output != c->output_pin) {
		c->output_pin = (int8_t)new_output;
		if (p->out)
			p->out(p->ctx, idx, new_output);
	}
}

static void set_output(pit8253_t *p, int idx, int output)
{
	pit8253_counter *c = &p->c[idx];
	if (output != c->output) {
		c->output = (int8_t)output;
		flush_output(p, idx);
	}
}

static uint32_t adjusted_count(const pit8253_counter *c)
{
	const uint16_t val = c->value;
	if (!CTRL_BCD(c->control))
		return (val == 0) ? 0x10000 : val;
	else if (val == 0)
		return 10000;
	return ((val >> 12) & 0xf) * 1000 + ((val >> 8) & 0xf) * 100 + ((val >> 4) & 0xf) * 10 + (val & 0xf);
}

static void decrease_counter_value(pit8253_counter *c, int64_t cycles)
{
	if (CTRL_BCD(c->control) == 0) {
		c->value = (uint16_t)(c->value - (cycles & 0xffff));
		return;
	}
	uint8_t units = c->value & 0xf, tens = (c->value >> 4) & 0xf, hundreds = (c->value >> 8) & 0xf,
	        thousands = (c->value >> 12) & 0xf;
	if (cycles <= units)
		units = (uint8_t)(units - cycles);
	else {
		cycles -= units;
		units = (uint8_t)((10 - cycles % 10) % 10);
		cycles = (cycles + 9) / 10;
		if (cycles <= tens)
			tens = (uint8_t)(tens - cycles);
		else {
			cycles -= tens;
			tens = (uint8_t)((10 - cycles % 10) % 10);
			cycles = (cycles + 9) / 10;
			if (cycles <= hundreds)
				hundreds = (uint8_t)(hundreds - cycles);
			else {
				cycles -= hundreds;
				hundreds = (uint8_t)((10 - cycles % 10) % 10);
				cycles = (cycles + 9) / 10;
				thousands = (uint8_t)((10 + thousands - cycles % 10) % 10);
			}
		}
	}
	c->value = (uint16_t)(thousands << 12 | hundreds << 8 | tens << 4 | units);
}

static void load_counter_value(pit8253_counter *c)
{
	c->value = c->count;
	c->null_count = 0;
}

static void simulate(pit8253_t *p, int idx, int64_t elapsed_cycles)
{
	pit8253_counter *c = &p->c[idx];
	const int mode = CTRL_MODE(c->control);
	const uint32_t CYCLES_NEVER = 0xffffffffu;
	uint32_t cycles_to_output = 0;
	uint32_t adjusted_value;

	switch (mode) {
	case 0:
		if (c->phase == 0)
			cycles_to_output = CYCLES_NEVER;
		else {
			if (elapsed_cycles >= 0 && c->phase == 1) {
				if (elapsed_cycles > 0) {
					--elapsed_cycles;
					c->phase = 2;
				}
				load_counter_value(c);
			}
			if (c->gate == 0)
				cycles_to_output = CYCLES_NEVER;
			else {
				if (c->phase == 2) {
					adjusted_value = adjusted_count(c);
					if (elapsed_cycles >= adjusted_value) {
						elapsed_cycles -= adjusted_value;
						c->phase = 3;
						c->value = 0;
						set_output(p, idx, 1);
					}
				}
				decrease_counter_value(c, elapsed_cycles);
				switch (c->phase) {
				case 1: cycles_to_output = 1; break;
				case 2: cycles_to_output = adjusted_count(c); break;
				case 3: cycles_to_output = adjusted_count(c); break;
				}
			}
		}
		break;

	case 1:
		if (elapsed_cycles >= 0 && c->phase == 1) {
			if (elapsed_cycles > 0) {
				--elapsed_cycles;
				c->phase = 2;
			}
			load_counter_value(c);
			set_output(p, idx, 0);
		}
		if (c->phase == 2) {
			adjusted_value = adjusted_count(c);
			if (elapsed_cycles >= adjusted_value) {
				c->phase = 3;
				set_output(p, idx, 1);
			}
		}
		decrease_counter_value(c, elapsed_cycles);
		switch (c->phase) {
		case 1: cycles_to_output = 1; break;
		case 2: cycles_to_output = adjusted_count(c); break;
		default: cycles_to_output = CYCLES_NEVER; break;
		}
		break;

	case 2:
		if (c->gate == 0 || c->phase == 0) {
			set_output(p, idx, 1);
			cycles_to_output = CYCLES_NEVER;
		} else {
			if (elapsed_cycles >= 0 && c->phase == 1) {
				if (elapsed_cycles > 0) {
					--elapsed_cycles;
					c->phase = 2;
				}
				load_counter_value(c);
			}
			adjusted_value = adjusted_count(c);
			do {
				if (c->phase == 2) {
					if (elapsed_cycles + 1 >= adjusted_value) {
						c->phase = 3;
						set_output(p, idx, 0);
					}
				}
				if (elapsed_cycles >= adjusted_value && c->phase == 3) {
					elapsed_cycles -= adjusted_value;
					c->phase = 2;
					load_counter_value(c);
					adjusted_value = adjusted_count(c);
					set_output(p, idx, 1);
				}
			} while (elapsed_cycles >= adjusted_value);
			decrease_counter_value(c, elapsed_cycles);
			switch (c->phase) {
			case 1: cycles_to_output = 1; break;
			default: cycles_to_output = (c->value == 1) ? 1 : (adjusted_count(c) - 1); break;
			}
		}
		break;

	case 3:
		if (c->gate == 0 || c->phase == 0) {
			set_output(p, idx, 1);
			cycles_to_output = CYCLES_NEVER;
		} else {
			if (elapsed_cycles >= 0 && c->phase == 1) {
				if (elapsed_cycles > 0) {
					--elapsed_cycles;
					c->phase = 2;
				}
				load_counter_value(c);
			}
			if (elapsed_cycles > 0) {
				adjusted_value = adjusted_count(c);
				do {
					if (c->phase == 2 && elapsed_cycles >= ((adjusted_value + 1) >> 1)) {
						elapsed_cycles -= ((adjusted_value + 1) >> 1);
						c->phase = 3;
						load_counter_value(c);
						adjusted_value = adjusted_count(c);
						set_output(p, idx, 0);
					}
					if (c->phase == 3 && elapsed_cycles >= (adjusted_value >> 1)) {
						elapsed_cycles -= (adjusted_value >> 1);
						c->phase = 2;
						load_counter_value(c);
						adjusted_value = adjusted_count(c);
						set_output(p, idx, 1);
					}
				} while ((c->phase == 2 && elapsed_cycles >= ((adjusted_value + 1) >> 1)) ||
				         (c->phase == 3 && elapsed_cycles >= (adjusted_value >> 1)));
				decrease_counter_value(c, elapsed_cycles * 2);
				switch (c->phase) {
				case 1: cycles_to_output = 1; break;
				case 2: cycles_to_output = (adjusted_count(c) + 1) >> 1; break;
				case 3: cycles_to_output = adjusted_count(c) >> 1; break;
				}
			}
		}
		break;

	case 4:
	case 5:
		if (c->gate == 0 && mode == 4)
			cycles_to_output = CYCLES_NEVER;
		else {
			if (elapsed_cycles >= 0 && c->phase == 1) {
				if (elapsed_cycles > 0) {
					--elapsed_cycles;
					c->phase = 2;
				}
				load_counter_value(c);
			}
			if (c->value == 0 && c->phase == 2)
				adjusted_value = 0;
			else
				adjusted_value = adjusted_count(c);
			if (c->phase == 2 && elapsed_cycles >= adjusted_value) {
				elapsed_cycles -= adjusted_value;
				c->phase = 3;
				c->value = 0;
				set_output(p, idx, 0);
			}
			if (elapsed_cycles > 0 && c->phase == 3) {
				--elapsed_cycles;
				c->phase = 0;
				decrease_counter_value(c, 1);
				set_output(p, idx, 1);
			}
			decrease_counter_value(c, elapsed_cycles);
			switch (c->phase) {
			case 1: cycles_to_output = 1; break;
			case 2: cycles_to_output = adjusted_count(c); break;
			case 3: cycles_to_output = 1; break;
			}
		}
		break;
	}

	if (cycles_to_output == CYCLES_NEVER || c->period == 0)
		c->next_update = NEVER;
	else
		c->next_update = c->last_updated + (int64_t)cycles_to_output * c->period;
}

static void update(pit8253_t *p, int idx, int64_t now)
{
	pit8253_counter *c = &p->c[idx];
	int64_t elapsed_cycles = 0;
	if (c->period != 0) {
		if (now > c->last_updated) {
			elapsed_cycles = rbx_div64(now - c->last_updated, c->period);   // (exact: no ARM division call)
			c->last_updated += elapsed_cycles * c->period;
		}
	} else
		c->last_updated = now;
	if (elapsed_cycles > 0)
		simulate(p, idx, elapsed_cycles);
	else if (c->period != 0)
		c->next_update = c->last_updated + c->period;
}

static uint16_t masked_value(const pit8253_counter *c)
{
	if (CTRL_MODE(c->control) == 3)
		return c->value & 0xfffe;
	return c->value;
}

static void counter_reset(pit8253_t *p, int idx, int64_t now)
{
	pit8253_counter *c = &p->c[idx];
	c->control = c->status = 0x30;
	c->rmsb = c->wmsb = 0;
	c->count = c->value = c->latch = 0;
	c->lowcount = 0;
	c->output = 2;
	c->output_pin = 2;
	c->latched_count = 0;
	c->latched_status = 0;
	c->null_count = 1;
	c->last_updated = now;
	update(p, idx, now);
}

void pit8253_init(pit8253_t *p, int64_t period0, int64_t period1, int64_t period2)
{
	memset(p, 0, sizeof(*p));
	const int64_t per[3] = { period0, period1, period2 };
	for (int i = 0; i < 3; i++) {
		pit8253_counter *c = &p->c[i];
		c->period = per[i];
		c->next_update = NEVER;
		c->gate = 1;
		c->gate_input = 1;
		c->control = c->status = 0x30;
		c->null_count = 1;
	}
}

void pit8253_reset(pit8253_t *p, int64_t now)
{
	for (int i = 0; i < 3; i++)
		counter_reset(p, i, now);
}

static uint8_t counter_read(pit8253_t *p, int idx, int64_t now)
{
	pit8253_counter *c = &p->c[idx];
	uint8_t data;
	update(p, idx, now);
	if (c->latched_status) {
		data = c->status;
		c->latched_status = 0;
	} else if (c->latched_count != 0) {
		data = (uint8_t)((c->latch >> (c->rmsb ? 8 : 0)) & 0xff);
		c->rmsb = !c->rmsb;
		--c->latched_count;
	} else {
		const uint16_t value = masked_value(c);
		switch (CTRL_ACCESS(c->control)) {
		case 0:
		default: data = 0; break;
		case 1: data = (uint8_t)(value & 0xff); break;
		case 2: data = (uint8_t)((value >> 8) & 0xff); break;
		case 3:
			if (c->wmsb)
				data = (uint8_t)~c->lowcount;
			else
				data = (uint8_t)(value >> (c->rmsb ? 8 : 0));
			c->rmsb = !c->rmsb;
			break;
		}
	}
	return data;
}

uint8_t pit8253_read(pit8253_t *p, int64_t now, int offset)
{
	offset &= 3;
	if (offset == 3)
		return 0;
	return counter_read(p, offset, now);
}

static void load_count(pit8253_counter *c, uint16_t newcount)
{
	const int mode = CTRL_MODE(c->control);
	if (newcount == 1) {
		if (mode == 2)
			newcount = 2;
		if (mode == 3)
			newcount = 0;
	}
	c->count = newcount;
	if (mode == 2 || mode == 3) {
		if (c->phase == 0)
			c->phase = 1;
	} else if (mode == 0 || mode == 4)
		c->phase = 1;
}

static void readback(pit8253_t *p, int idx, int64_t now, int command)
{
	pit8253_counter *c = &p->c[idx];
	update(p, idx, now);
	if ((command & 1) == 0) {
		if (!c->latched_status) {
			c->status = (uint8_t)((c->control & 0x3f) | ((c->output != 0) ? 0x80 : 0) | (c->null_count ? 0x40 : 0));
			c->latched_status = 1;
		}
	}
	if ((command & 2) == 0 && !c->rmsb) {
		if (c->latched_count == 0) {
			const uint16_t value = masked_value(c);
			switch (CTRL_ACCESS(c->control)) {
			case 0: break;
			case 1: c->latch = (uint16_t)(((value << 8) & 0xff00) | (value & 0xff)); c->latched_count = 1; break;
			case 2: c->latch = (uint16_t)((value & 0xff00) | ((value >> 8) & 0xff)); c->latched_count = 1; break;
			case 3: c->latch = value; c->latched_count = 2; break;
			}
		}
	}
}

static void control_w(pit8253_t *p, int idx, int64_t now, uint8_t data)
{
	pit8253_counter *c = &p->c[idx];
	update(p, idx, now);
	if (CTRL_ACCESS(data) == 0)
		readback(p, idx, now, 1);
	else {
		c->control = data & 0x3f;
		c->null_count = 1;
		c->wmsb = c->rmsb = 0;
		c->phase = 0;
		set_output(p, idx, CTRL_MODE(c->control) ? 1 : 0);
	}
}

static void count_w(pit8253_t *p, int idx, int64_t now, uint8_t data)
{
	pit8253_counter *c = &p->c[idx];
	update(p, idx, now);
	const int middle_of_a_cycle = (now > c->last_updated && c->period != 0);
	switch (CTRL_ACCESS(c->control)) {
	case 0: break;
	case 1:
		if (middle_of_a_cycle)
			c->last_updated += c->period;
		load_count(c, data);
		if (c->period != 0)
			simulate(p, idx, 0);
		if (CTRL_MODE(c->control) == 0)
			set_output(p, idx, 0);
		break;
	case 2:
		if (middle_of_a_cycle)
			c->last_updated += c->period;
		load_count(c, (uint16_t)(data << 8));
		if (c->period != 0)
			simulate(p, idx, 0);
		if (CTRL_MODE(c->control) == 0)
			set_output(p, idx, 0);
		break;
	case 3:
		if (c->wmsb) {
			if (middle_of_a_cycle)
				c->last_updated += c->period;
			load_count(c, (uint16_t)(c->lowcount | (data << 8)));
			if (c->period != 0)
				simulate(p, idx, 0);
		} else {
			c->lowcount = data;
			if (CTRL_MODE(c->control) == 0) {
				c->phase = 0;
				set_output(p, idx, 0);
			}
		}
		c->wmsb = !c->wmsb;
		break;
	}
}

void pit8253_write(pit8253_t *p, int64_t now, int offset, uint8_t data)
{
	offset &= 3;
	if (offset == 3) {
		const int timer = (data >> 6) & 3;
		if (timer != 3)   // (the 8253 has no readback command)
			control_w(p, timer, now, data);
	} else
		count_w(p, offset, now, data);
}

static int edge_sensitive_gate(const pit8253_counter *c)
{
	const int mode = CTRL_MODE(c->control);
	return mode == 1 || mode == 2 || (mode == 3 && c->period == 0) || mode == 5;
}

void pit8253_gate(pit8253_t *p, int64_t now, int idx, int state)
{
	pit8253_counter *c = &p->c[idx];
	update(p, idx, now);
	if (state != c->gate_input) {
		update(p, idx, now);
		c->gate_input = (uint8_t)state;
		if (c->period != 0)
			c->gate = (uint8_t)state;
		if (state != 0 && edge_sensitive_gate(c)) {
			if (c->period != 0)
				c->phase = 1;
			else
				c->gate_rose = 1;
		}
		if (c->period == 0)
			flush_output(p, idx);
		update(p, idx, now);
	}
}

void pit8253_clk(pit8253_t *p, int64_t now, int idx, int state)
{
	pit8253_counter *c = &p->c[idx];
	(void)now;
	if (!c->clock_signal && state) {
		c->gate = c->gate_input;
		if (c->gate_rose) {
			if (edge_sensitive_gate(c))
				c->phase = 1;
			c->gate_rose = 0;
		}
	}
	if (c->clock_signal && !state)
		simulate(p, idx, 1);
	c->clock_signal = (uint8_t)state;
}

int64_t pit8253_next(const pit8253_t *p)
{
	int64_t n = NEVER;
	for (int i = 0; i < 3; i++)
		if (p->c[i].next_update < n)
			n = p->c[i].next_update;
	return n;
}

void pit8253_update(pit8253_t *p, int64_t now)
{
	for (int i = 0; i < 3; i++)
		if (p->c[i].next_update <= now)
			update(p, i, p->c[i].next_update);
}
