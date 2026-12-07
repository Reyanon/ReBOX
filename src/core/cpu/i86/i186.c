/*  Intel 80186. Ported from MAME 0.289 src/devices/cpu/i86/i186.cpp (BSD-3-Clause, copyright-holders: Carl).
    See i186.h. The instruction set is i86.c built again with I86_186 (the 8086 build stays as it was).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "i186.h"

// (the core's entry points under names of their own in this build)
#define i86_init i186c_init
#define i86_reset i186c_reset
#define i86_execute i186c_execute
#define i86_abort i186c_abort
#define i86_set_nmi i186c_set_nmi
#define i86_set_irq i186c_set_irq
#define i86_set_test i186c_set_test
void i186c_init(i86_t *c);
void i186c_reset(i86_t *c);
int i186c_execute(i86_t *c, int n);
void i186c_abort(i86_t *c);
void i186c_set_nmi(i86_t *c, int state);
void i186c_set_irq(i86_t *c, int state);
void i186c_set_test(i86_t *c, int state);

#define I86_186
#include "i86.c"

// external int priority masks
#define EXTINT_CTRL_PRI_MASK 0x07
#define EXTINT_CTRL_MSK      0x08
#define EXTINT_CTRL_LTM      0x10
#define EXTINT_CTRL_CASCADE  0x20
#define EXTINT_CTRL_SFNM     0x40

// DMA control register
#define DEST_MIO          0x8000
#define DEST_DECREMENT    0x4000
#define DEST_INCREMENT    0x2000
#define DEST_INCDEC_MASK  (DEST_DECREMENT | DEST_INCREMENT)
#define SRC_MIO           0x1000
#define SRC_DECREMENT     0x0800
#define SRC_INCREMENT     0x0400
#define SRC_INCDEC_MASK   (SRC_DECREMENT | SRC_INCREMENT)
#define TERMINATE_ON_ZERO 0x0200
#define INTERRUPT_ON_ZERO 0x0100
#define SYNC_MASK         0x00c0
#define CHANNEL_PRIORITY  0x0020
#define TIMER_DRQ         0x0010
#define CHG_NOCHG         0x0004
#define ST_STOP           0x0002
#define BYTE_WORD         0x0001

#define BIT(x, n) (((x) >> (n)) & 1)

static void set_line(i186_t *p, int state)
{
	if (p->int_line)
		p->int_line(p->cpu.ctx, state);
}

// ---- interrupt controller ----
static int int_callback(i186_t *p)
{
	// clear the interrupt
	if (!BIT(p->reloc, 14))
		set_line(p, 0);
	p->intr.pending = 0;
	// clear the request and set the in-service bit
	if (p->intr.ack_mask & 0xf0) {
		int i;
		for (i = 0; i < 4; i++)
			if (BIT(p->intr.ack_mask, i + 4))
				break;
		if (i < 4 && !(p->intr.ext[i] & EXTINT_CTRL_LTM))
			p->intr.request &= (uint16_t)~p->intr.ack_mask;
	} else
		p->intr.request &= (uint16_t)~p->intr.ack_mask;
	p->intr.in_service |= p->intr.ack_mask;
	uint8_t vector;
	if (!BIT(p->reloc, 14)) {
		if (p->intr.ack_mask == 0x0001) {
			switch (p->intr.poll_status & 0x1f) {
			case 0x08: p->intr.status &= (uint16_t)~0x01; break;
			case 0x12: p->intr.status &= (uint16_t)~0x02; break;
			case 0x13: p->intr.status &= (uint16_t)~0x04; break;
			}
		}
		switch (p->intr.poll_status & 0x1f) {
		case 0x0c: vector = (p->intr.ext[0] & EXTINT_CTRL_CASCADE) ? 0 : (uint8_t)(p->intr.poll_status & 0x1f); break;
		case 0x0d: vector = (p->intr.ext[1] & EXTINT_CTRL_CASCADE) ? 0 : (uint8_t)(p->intr.poll_status & 0x1f); break;
		default: vector = (uint8_t)(p->intr.poll_status & 0x1f); break;
		}
	} else {
		if (p->intr.ack_mask & 0x31) {
			if (p->intr.ack_mask & 1)
				p->intr.status &= (uint16_t)~0x01;
			else if (p->intr.ack_mask & 0x10)
				p->intr.status &= (uint16_t)~0x02;
			else if (p->intr.ack_mask & 0x20)
				p->intr.status &= (uint16_t)~0x04;
		}
		vector = (uint8_t)(p->intr.poll_status & 0xff);
	}
	p->intr.ack_mask = 0;
	// a request no longer pending
	p->intr.poll_status &= (uint16_t)~0x8000;
	return vector;
}

static int i186_inta(i186_t *p)
{
	if (BIT(p->reloc, 14))
		return 0;   // (the iRMX slave acknowledge: none)
	return int_callback(p);
}

static void update_interrupt_state(i186_t *p)
{
	int new_vector = 0;
	for (int priority = 0; priority <= p->intr.priority_mask; priority++) {
		if (BIT(p->reloc, 14)) {
			for (int int_num = 0; int_num < 3; int_num++) {
				if ((p->intr.timer[int_num] & 0x0f) == priority) {
					static const int irq_map[3] = { 0x01, 0x10, 0x20 };
					const int irq = irq_map[int_num];
					if (p->intr.in_service & irq)
						return;
					if (BIT(p->intr.status, int_num)) {
						new_vector = p->intr.vector | priority;
						p->intr.ack_mask = (uint16_t)irq;
						goto generate_int;
					}
				}
			}
		} else {
			if ((p->intr.timer[0] & 0x0f) == priority) {
				const int irq = 0x01;
				if (p->intr.in_service & irq)
					return;
				if (p->intr.status & 0x07) {
					if (p->intr.status & 1)
						new_vector = 0x08;
					else if (p->intr.status & 2)
						new_vector = 0x12;
					else if (p->intr.status & 4)
						new_vector = 0x13;
					p->intr.ack_mask = (uint16_t)irq;
					goto generate_int;
				}
			}
		}
		// DMA interrupts
		for (int int_num = 0; int_num < 2; int_num++) {
			if ((p->intr.dma[int_num] & 0x0f) == priority) {
				int irq = int_num ? 0x08 : 0x04;
				if (BIT(p->reloc, 14))
					irq = int_num ? 0x04 : 0x08;
				if (p->intr.in_service & irq)
					return;
				if (p->intr.request & irq) {
					if (BIT(p->reloc, 14))
						new_vector = p->intr.vector | priority;
					else
						new_vector = 0x0a + int_num;
					p->intr.ack_mask = (uint16_t)irq;
					goto generate_int;
				}
			}
		}
		if (BIT(p->reloc, 14))
			continue;
		// external interrupts
		for (int int_num = 0; int_num < 4; int_num++) {
			if ((p->intr.ext[int_num] & 0x0f) == priority) {
				if ((p->intr.in_service & (0x10 << int_num)) && !(p->intr.ext[int_num] & EXTINT_CTRL_SFNM))
					return;
				if (p->intr.request & (0x10 << int_num)) {
					if (int_num >= 2 && (p->intr.ext[int_num - 2] & EXTINT_CTRL_CASCADE)) {
						p->intr.request &= (uint16_t)~(0x10 << int_num);
						continue;
					}
					new_vector = 0x0c + int_num;
					p->intr.ack_mask = (uint16_t)(0x0010 << int_num);
					goto generate_int;
				} else if ((p->intr.in_service & (0x10 << int_num)) && (p->intr.ext[int_num] & EXTINT_CTRL_SFNM))
					return;
			}
		}
	}
	p->intr.pending = 0;
	if (!BIT(p->reloc, 14))
		set_line(p, 0);
	return;
generate_int:
	p->intr.poll_status = (uint16_t)(0x8000 | new_vector);
	if (!p->intr.pending) {
		if (!BIT(p->reloc, 14))
			set_line(p, 1);
	}
	p->intr.pending = 1;
}

static void handle_eoi(i186_t *p, int data)
{
	int handled = 0;
	if (BIT(p->reloc, 14)) {
		const int level = data & 0x07;
		for (int int_num = 0; int_num < 3 && !handled; int_num++) {
			static const int irq_map[3] = { 0x01, 0x10, 0x20 };
			const int mask = irq_map[int_num];
			if ((p->intr.timer[int_num] & 0x07) == level && (p->intr.in_service & mask)) {
				p->intr.in_service &= (uint16_t)~mask;
				handled = 1;
			}
		}
		for (int int_num = 0; int_num < 2 && !handled; int_num++) {
			const int mask = int_num ? 0x04 : 0x08;
			if ((p->intr.dma[int_num] & 0x07) == level && (p->intr.in_service & mask)) {
				p->intr.in_service &= (uint16_t)~mask;
				handled = 1;
			}
		}
	} else if (!(data & 0x8000)) {   // specific
		switch (data & 0x1f) {
		case 0x08: p->intr.in_service &= (uint16_t)~0x01; break;
		case 0x12: p->intr.in_service &= (uint16_t)~0x01; break;
		case 0x13: p->intr.in_service &= (uint16_t)~0x01; break;
		case 0x0a: p->intr.in_service &= (uint16_t)~0x04; break;
		case 0x0b: p->intr.in_service &= (uint16_t)~0x08; break;
		case 0x0c: p->intr.in_service &= (uint16_t)~0x10; break;
		case 0x0d: p->intr.in_service &= (uint16_t)~0x20; break;
		case 0x0e: p->intr.in_service &= (uint16_t)~0x40; break;
		case 0x0f: p->intr.in_service &= (uint16_t)~0x80; break;
		}
	} else {   // non-specific
		for (int priority = 0; priority <= 7 && !handled; priority++) {
			if ((p->intr.timer[0] & 0x07) == priority && (p->intr.in_service & 0x01)) {
				p->intr.in_service &= (uint16_t)~0x01;
				handled = 1;
			}
			for (int int_num = 0; int_num < 2 && !handled; int_num++)
				if ((p->intr.dma[int_num] & 0x07) == priority && (p->intr.in_service & (0x04 << int_num))) {
					p->intr.in_service &= (uint16_t)~(0x04 << int_num);
					handled = 1;
				}
			for (int int_num = 0; int_num < 4 && !handled; int_num++)
				if ((p->intr.ext[int_num] & 0x07) == priority && (p->intr.in_service & (0x10 << int_num))) {
					p->intr.in_service &= (uint16_t)~(0x10 << int_num);
					handled = 1;
				}
		}
	}
	update_interrupt_state(p);
}

static void external_int(i186_t *p, int int_num, int state)
{
	if (BIT(p->reloc, 14)) {
		if (!int_num)
			set_line(p, state);
		return;
	}
	if (!(p->intr.ext_state & (1 << int_num)) == !state)
		return;
	if (!state) {
		p->intr.request &= (uint16_t)~(0x10 << int_num);
		p->intr.ack_mask &= (uint16_t)~(0x10 << int_num);
		p->intr.ext_state &= (uint8_t)~(1 << int_num);
	} else {
		p->intr.request |= (uint16_t)(0x10 << int_num);
		p->intr.ext_state |= (uint8_t)(1 << int_num);
	}
	update_interrupt_state(p);
}

// ---- timers ----
static void tmrout(i186_t *p, int which, int state)
{
	if (p->tmrout)
		p->tmrout(p->cpu.ctx, which, state);
}

static void restart_timer(i186_t *p, int which)
{
	const int count = (p->timer[which].control & 0x1000) ? p->timer[which].maxB : p->timer[which].maxA;
	// (timers 0 and 1 do not run while counted by timer 2's prescaler)
	if (which != 2 && (p->timer[which].control & 0x800c) == 0x8008)
		return;
	if (!(p->timer[which].control & 4))
		p->timer_set(p->cpu.ctx, which, 4 * (int64_t)(count ? count : 0x10000));
}

static void internal_timer_sync(i186_t *p, int which)
{
	// (a timing timer running: the count from its emu_timer)
	if ((p->timer[which].control & 0x8000) && !(p->timer[which].control & 0x0c) && p->timer_enabled(p->cpu.ctx, which))
		p->timer[which].count = (uint16_t)(((p->timer[which].control & 0x1000) ? p->timer[which].maxB : p->timer[which].maxA) -
		                                   p->timer_remaining(p->cpu.ctx, which) / 4);
}

static void inc_timer(i186_t *p, int which);

void i186_timer_elapsed(i186_t *p, int which)
{
	p->spin.gen++;
	struct { uint16_t control, maxA, maxB, count; } *t = (void *)&p->timer[which];
	t->control |= 0x0020;   // (the max count bit)
	if (t->control & 0x2000) {   // (an interrupt request)
		p->intr.status |= (uint16_t)(0x01 << which);
		update_interrupt_state(p);
	}
	if (which == 2) {
		if (!p->dma_latency) {
			if ((p->dma[0].control & (TIMER_DRQ | ST_STOP)) == (TIMER_DRQ | ST_STOP))
				i186_drq_callback(p, 0);
			if ((p->dma[1].control & (TIMER_DRQ | ST_STOP)) == (TIMER_DRQ | ST_STOP))
				i186_drq_callback(p, 1);
		}
		if ((p->timer[0].control & 0x800c) == 0x8008)
			inc_timer(p, 0);
		if ((p->timer[1].control & 0x800c) == 0x8008)
			inc_timer(p, 1);
	} else {
		if (!(t->control & 2))
			tmrout(p, which, 1);
		else
			tmrout(p, which, (t->control & 0x1000) ? 1 : 0);
	}
	// continuous or alternating: again
	if ((t->control & 1) || ((t->control & 2) && !(t->control & 0x1000))) {
		if ((t->control & 2) && !(t->control & 0x1000))
			t->control |= 0x1000;
		else
			t->control &= (uint16_t)~0x1000;
		restart_timer(p, which);
	} else {
		p->timer_set(p->cpu.ctx, which, -1);
		t->control &= (uint16_t)~0x9000;
	}
	t->count = 0;
}

static void inc_timer(i186_t *p, int which)
{
	p->timer[which].count++;
	if (p->timer[which].control & 2) {
		if (p->timer[which].count == ((p->timer[which].control & 0x1000) ? p->timer[which].maxB : p->timer[which].maxA))
			i186_timer_elapsed(p, which);
	} else if (p->timer[which].count == p->timer[which].maxA)
		i186_timer_elapsed(p, which);
}

static void internal_timer_update(i186_t *p, int which, int new_count, int new_maxA, int new_maxB, int new_control)
{
	int update_int_timer = 0;
	if (new_count != -1) {
		if (p->timer[which].control & 0x8000) {
			internal_timer_sync(p, which);
			update_int_timer = 1;
		}
		p->timer[which].count = (uint16_t)new_count;
	}
	if (new_maxA != -1 && new_maxA != p->timer[which].maxA) {
		if (p->timer[which].control & 0x8000) {
			internal_timer_sync(p, which);
			update_int_timer = 1;
		}
		p->timer[which].maxA = (uint16_t)new_maxA;
	}
	if (new_maxB != -1 && new_maxB != p->timer[which].maxB) {
		if (p->timer[which].control & 0x8000) {
			internal_timer_sync(p, which);
			update_int_timer = 1;
		}
		p->timer[which].maxB = (uint16_t)new_maxB;
	}
	if (new_control != -1) {
		const uint16_t resbits = (which == 2) ? 0x1fde : 0x1fc0;
		new_control = (new_control & ~resbits) | (p->timer[which].control & resbits);
		// the /INH bit
		if (!(new_control & 0x4000))
			new_control = (new_control & ~0x8000) | (p->timer[which].control & 0x8000);
		new_control &= ~0x4000;
		const uint16_t diff = (uint16_t)(new_control ^ p->timer[which].control);
		if (diff != 0) {
			if ((diff & 0x8000) && !(new_control & 0x8000)) {   // (going off: the final count)
				internal_timer_sync(p, which);
				update_int_timer = 1;
			} else if ((diff & 0x8000) && (new_control & 0x8000) && !(new_control & 0xc))
				update_int_timer = 1;   // (going on: the timers run, except with an external clock or the prescaler)
			if (!(diff & 0x8000) && (diff & 0x2000)) {
				internal_timer_sync(p, which);
				update_int_timer = 1;
			}
		}
		if (!(new_control & 0x0002))   // (RIU cleared whenever ALT = 0)
			new_control &= ~0x1000;
		p->timer[which].control = (uint16_t)new_control;
	}
	if (update_int_timer) {
		if ((p->timer[which].control & 0x8004) == 0x8000 &&
		    (!(p->timer[which].control & 0x10) || p->timer_enabled(p->cpu.ctx, which))) {
			int d = ((p->timer[which].control & 0x1000) ? p->timer[which].maxB : p->timer[which].maxA) - p->timer[which].count;
			if (d <= 0)
				d += 0x10000;
			p->timer_set(p->cpu.ctx, which, 4 * (int64_t)d);
		} else
			p->timer_set(p->cpu.ctx, which, -1);
	}
}

void i186_tmrin(i186_t *p, int which, int state)
{
	p->spin.gen++;
	if (state) {
		if ((p->timer[which].control & 0x8004) == 0x8004)
			inc_timer(p, which);
		else if ((p->timer[which].control & 0x8014) == 0x8010) {
			p->timer[which].count = 0;
			restart_timer(p, which);
		}
	}
}

// ---- DMA ----
static void update_dma_control(i186_t *p, int which, int new_control)
{
	if (!(new_control & CHG_NOCHG))
		new_control = (new_control & ~ST_STOP) | (p->dma[which].control & ST_STOP);
	new_control &= ~CHG_NOCHG;
	p->dma[which].control = (uint16_t)new_control;
}

static void i186_drq_callback(i186_t *p, int which)
{
	p->spin.dirty = 1;
	i86_t *const c = &p->cpu;
	struct { uint32_t source, dest; uint16_t count, control; uint8_t drq_state, pad[3]; } *d = (void *)&p->dma[which];
	if (!(d->control & ST_STOP))
		return;
	int incdec_size;
	if (d->control & BYTE_WORD) {
		const uint16_t w = (d->control & SRC_MIO) ? raw_rd16(c, d->source) : raw_in16(c, (uint16_t)d->source);
		if (d->control & DEST_MIO)
			raw_wr16(c, d->dest, w);
		else
			raw_out16(c, (uint16_t)d->dest, w);
		incdec_size = 2;
	} else {
		const uint8_t b = (d->control & SRC_MIO) ? raw_rd8(c, d->source) : raw_in8(c, (uint16_t)d->source);
		if (d->control & DEST_MIO)
			raw_wr8(c, d->dest, b);
		else
			raw_out8(c, (uint16_t)d->dest, b);
		incdec_size = 1;
	}
	switch (d->control & DEST_INCDEC_MASK) {
	case DEST_DECREMENT: d->dest -= (uint32_t)incdec_size; break;
	case DEST_INCREMENT: d->dest += (uint32_t)incdec_size; break;
	}
	switch (d->control & SRC_INCDEC_MASK) {
	case SRC_DECREMENT: d->source -= (uint32_t)incdec_size; break;
	case SRC_INCREMENT: d->source += (uint32_t)incdec_size; break;
	}
	d->count--;
	// terminate on zero (or unsynchronized)
	if (((d->control & TERMINATE_ON_ZERO) || !(d->control & SYNC_MASK)) && d->count == 0)
		d->control &= (uint16_t)~ST_STOP;
	// interrupt on zero
	if ((d->control & INTERRUPT_ON_ZERO) && d->count == 0) {
		int irq = which ? 0x08 : 0x04;
		if (BIT(p->reloc, 14))
			irq = which ? 0x04 : 0x08;
		p->intr.request |= (uint16_t)irq;
		update_interrupt_state(p);
	}
}

// ---- internal registers ----
static uint16_t i186_internal_r(i186_t *p, int offset, uint16_t mem_mask)
{
	p->spin.dirty = 1;   // (the timers' counts move with time)
	int temp, which;
	switch (offset) {
	case 0x10: return p->intr.vector;
	case 0x11: break;
	case 0x12:
		if (p->intr.poll_status & 0x8000)
			i186_inta(p);
		return p->intr.poll_status;
	case 0x13: return p->intr.poll_status;
	case 0x14:
		temp = (p->intr.timer[0] >> 3) & 0x01;
		temp |= (p->intr.dma[0] >> 1) & 0x04;
		temp |= (p->intr.dma[1] >> 0) & 0x08;
		if (BIT(p->reloc, 14)) {
			temp |= (p->intr.timer[1] << 1) & 0x10;
			temp |= (p->intr.timer[2] << 2) & 0x20;
		} else {
			temp |= (p->intr.ext[0] << 1) & 0x10;
			temp |= (p->intr.ext[1] << 2) & 0x20;
			temp |= (p->intr.ext[2] << 3) & 0x40;
			temp |= (p->intr.ext[3] << 4) & 0x80;
		}
		return (uint16_t)temp;
	case 0x15: return p->intr.priority_mask;
	case 0x16: return p->intr.in_service;
	case 0x17:
		temp = p->intr.request & ~0x0001;
		if (p->intr.status & 0x0007)
			temp |= 1;
		return (uint16_t)temp;
	case 0x18: return p->intr.status;
	case 0x19: return p->intr.timer[0];
	case 0x1a: return p->intr.dma[0];
	case 0x1b: return p->intr.dma[1];
	case 0x1c: return BIT(p->reloc, 14) ? p->intr.timer[1] : p->intr.ext[0];
	case 0x1d: return BIT(p->reloc, 14) ? p->intr.timer[2] : p->intr.ext[1];
	case 0x1e: return BIT(p->reloc, 14) ? 0 : p->intr.ext[2];
	case 0x1f: return BIT(p->reloc, 14) ? 0 : p->intr.ext[3];
	case 0x28: case 0x2c: case 0x30:
		which = (offset - 0x28) / 4;
		if (mem_mask & 0x00ff)
			internal_timer_sync(p, which);
		return p->timer[which].count;
	case 0x29: case 0x2d: case 0x31:
		which = (offset - 0x29) / 4;
		return p->timer[which].maxA;
	case 0x2a: case 0x2e:
		which = (offset - 0x2a) / 4;
		return p->timer[which].maxB;
	case 0x2b: case 0x2f: case 0x33:
		which = (offset - 0x2b) / 4;
		return p->timer[which].control;
	case 0x50: return p->mem.upper;
	case 0x51: return p->mem.lower;
	case 0x52: return p->mem.peripheral;
	case 0x53: return p->mem.middle;
	case 0x54: return p->mem.middle_size;
	case 0x60: case 0x68: return (uint16_t)p->dma[(offset - 0x60) / 8].source;
	case 0x61: case 0x69: return (uint16_t)(p->dma[(offset - 0x61) / 8].source >> 16);
	case 0x62: case 0x6a: return (uint16_t)p->dma[(offset - 0x62) / 8].dest;
	case 0x63: case 0x6b: return (uint16_t)(p->dma[(offset - 0x63) / 8].dest >> 16);
	case 0x64: case 0x6c: return p->dma[(offset - 0x64) / 8].count;
	case 0x65: case 0x6d: return p->dma[(offset - 0x65) / 8].control;
	case 0x7f: return p->reloc;
	default: break;
	}
	return 0x0000;
}

static void chip_select(i186_t *p, int which, uint16_t data)
{
	if (p->chip_select)
		p->chip_select(p->cpu.ctx, which, data);
}

static void i186_internal_w(i186_t *p, int offset, uint16_t data)
{
	p->spin.dirty = 1;
	int which;
	switch (offset) {
	case 0x10: p->intr.vector = (uint8_t)(data & 0xf8); break;
	case 0x11:
		handle_eoi(p, data);
		update_interrupt_state(p);
		break;
	case 0x12: case 0x13: break;
	case 0x14:
		p->intr.timer[0] = (uint16_t)((p->intr.timer[0] & ~0x08) | ((data << 3) & 0x08));
		p->intr.dma[0] = (uint16_t)((p->intr.dma[0] & ~0x08) | ((data << 1) & 0x08));
		p->intr.dma[1] = (uint16_t)((p->intr.dma[1] & ~0x08) | ((data << 0) & 0x08));
		if (BIT(p->reloc, 14)) {
			p->intr.timer[1] = (uint16_t)((p->intr.timer[1] & ~0x08) | ((data >> 1) & 0x08));
			p->intr.timer[2] = (uint16_t)((p->intr.timer[2] & ~0x08) | ((data >> 2) & 0x08));
		} else {
			p->intr.ext[0] = (uint16_t)((p->intr.ext[0] & ~0x08) | ((data >> 1) & 0x08));
			p->intr.ext[1] = (uint16_t)((p->intr.ext[1] & ~0x08) | ((data >> 2) & 0x08));
			p->intr.ext[2] = (uint16_t)((p->intr.ext[2] & ~0x08) | ((data >> 3) & 0x08));
			p->intr.ext[3] = (uint16_t)((p->intr.ext[3] & ~0x08) | ((data >> 4) & 0x08));
		}
		update_interrupt_state(p);
		break;
	case 0x15:
		p->intr.priority_mask = data & 0x0007;
		update_interrupt_state(p);
		break;
	case 0x16:
		p->intr.in_service = data & 0x00ff;
		update_interrupt_state(p);
		break;
	case 0x17:
		p->intr.request = (uint16_t)((p->intr.request & ~0x000c) | (data & 0x000c));
		update_interrupt_state(p);
		break;
	case 0x18:
		p->intr.status = (uint16_t)((p->intr.status & ~0x8007) | (data & 0x8007));
		update_interrupt_state(p);
		break;
	case 0x19: p->intr.timer[0] = data & 0x000f; update_interrupt_state(p); break;
	case 0x1a: p->intr.dma[0] = data & 0x000f; update_interrupt_state(p); break;
	case 0x1b: p->intr.dma[1] = data & 0x000f; update_interrupt_state(p); break;
	case 0x1c:
		if (BIT(p->reloc, 14))
			p->intr.timer[1] = data & 0x000f;
		else
			p->intr.ext[0] = data & 0x007f;
		update_interrupt_state(p);
		break;
	case 0x1d:
		if (BIT(p->reloc, 14))
			p->intr.timer[2] = data & 0x000f;
		else
			p->intr.ext[1] = data & 0x007f;
		update_interrupt_state(p);
		break;
	case 0x1e:
		if (!BIT(p->reloc, 14))
			p->intr.ext[2] = data & 0x001f;
		update_interrupt_state(p);
		break;
	case 0x1f:
		if (!BIT(p->reloc, 14))
			p->intr.ext[3] = data & 0x001f;
		update_interrupt_state(p);
		break;
	case 0x28: case 0x2c: case 0x30:
		which = (offset - 0x28) / 4;
		internal_timer_update(p, which, data, -1, -1, -1);
		break;
	case 0x29: case 0x2d: case 0x31:
		which = (offset - 0x29) / 4;
		internal_timer_update(p, which, -1, data, -1, -1);
		break;
	case 0x2a: case 0x2e:
		which = (offset - 0x2a) / 4;
		internal_timer_update(p, which, -1, -1, data, -1);
		break;
	case 0x2b: case 0x2f: case 0x33:
		which = (offset - 0x2b) / 4;
		internal_timer_update(p, which, -1, -1, -1, data);
		break;
	case 0x50:
		p->mem.upper = data | 0xc038;
		chip_select(p, 0, p->mem.upper);
		break;
	case 0x51:
		p->mem.lower = (uint16_t)((data & 0x3fff) | 0x0038);
		chip_select(p, 1, p->mem.lower);
		break;
	case 0x52:
		p->mem.peripheral = data | 0x0038;
		chip_select(p, 2, p->mem.peripheral);
		break;
	case 0x53:
		p->mem.middle = data | 0x01f8;
		chip_select(p, 3, p->mem.middle);
		break;
	case 0x54:
		p->mem.middle_size = data | 0x8038;
		chip_select(p, 4, p->mem.middle_size);
		break;
	case 0x60: case 0x68:
		which = (offset - 0x60) / 8;
		p->dma[which].source = (p->dma[which].source & ~0x0ffffu) | data;
		p->dma_latency = 8;
		break;
	case 0x61: case 0x69:
		which = (offset - 0x61) / 8;
		p->dma[which].source = (p->dma[which].source & ~0xf0000u) | (((uint32_t)data << 16) & 0xf0000u);
		p->dma_latency = 8;
		break;
	case 0x62: case 0x6a:
		which = (offset - 0x62) / 8;
		p->dma[which].dest = (p->dma[which].dest & ~0x0ffffu) | data;
		p->dma_latency = 8;
		break;
	case 0x63: case 0x6b:
		which = (offset - 0x63) / 8;
		p->dma[which].dest = (p->dma[which].dest & ~0xf0000u) | (((uint32_t)data << 16) & 0xf0000u);
		p->dma_latency = 8;
		break;
	case 0x64: case 0x6c:
		which = (offset - 0x64) / 8;
		p->dma[which].count = data;
		p->dma_latency = 8;
		break;
	case 0x65: case 0x6d:
		which = (offset - 0x65) / 8;
		update_dma_control(p, which, data);
		if ((p->dma[which].control & (SYNC_MASK | ST_STOP | TIMER_DRQ)) == ST_STOP) {
			while (p->dma[which].control & ST_STOP)   // (MAME: "don't do this")
				i186_drq_callback(p, which);
		}
		break;
	case 0x7f:
		p->reloc = data;
		break;
	default:
		break;
	}
}

// ---- entry points ----
void i186_init(i186_t *p)
{
	memset(p, 0, sizeof(*p));
	i186c_init(&p->cpu);
	i186_spin_reset(p);
}

void i186_reset(i186_t *p)
{
	i186c_reset(&p->cpu);
	i186_spin_reset(p);
	p->intr.priority_mask = 0x0007;
	p->intr.timer[0] = p->intr.timer[1] = p->intr.timer[2] = 0x000f;
	p->intr.dma[0] = p->intr.dma[1] = 0x000f;
	p->intr.ext[0] = p->intr.ext[1] = p->intr.ext[2] = p->intr.ext[3] = 0x000f;
	p->intr.in_service = 0;
	p->intr.pending = 0;
	p->intr.ack_mask = 0;
	p->intr.request = 0;
	p->intr.status = 0;
	p->intr.poll_status = 0;
	p->intr.ext_state = 0;
	p->reloc = 0x20ff;
	p->mem.upper = 0xfffb;
	for (int i = 0; i < 2; i++) {
		p->dma[i].drq_state = 0;
		p->dma[i].control = 0;
	}
	for (int i = 0; i < 3; i++) {
		p->timer[i].control = 0;
		p->timer[i].maxA = 0;
		p->timer[i].maxB = 0;
		p->timer[i].count = 0;
	}
}

int i186_execute(i186_t *p, int n) { return i186c_execute(&p->cpu, n); }
void i186_abort(i186_t *p) { i186c_abort(&p->cpu); }
void i186_set_irq(i186_t *p, int state) { p->spin.gen++; i186c_set_irq(&p->cpu, state); }
void i186_set_nmi(i186_t *p, int state) { p->spin.gen++; i186c_set_nmi(&p->cpu, state); }
void i186_set_test(i186_t *p, int state) { p->spin.gen++; i186c_set_test(&p->cpu, state); }
void i186_drq(i186_t *p, int which, int state)
{
	if (!(p->spin.opt & I186_SPIN_KEY))   // (with KEY the replay compares drq_state itself)
		p->spin.gen++;
	p->dma[which].drq_state = (uint8_t)(state != 0);
}
void i186_int(i186_t *p, int which, int state) { p->spin.gen++; external_int(p, which, state); }

// the idle loop replay (i186.h)
_Static_assert(offsetof(i86_t, total) <= sizeof(((i186_t *)0)->spin.st[0]), "the replay's state copy");
void i186_spin_hint(i186_t *p)
{
	const uint32_t pc = (uint32_t)p->cpu.sregs[CS] << 16 | p->cpu.prev_ip;
	if (pc != p->spin.pc) {
		// (the status read in the code that jumps to the loop: the loop's own site stays while it is reached)
		if (p->spin.pc == p->spin.good && ++p->spin.miss < 64)
			return;
		p->spin.pc = pc;
		p->spin.n = 0;
		p->spin.rec = -1;
		p->spin.miss = 0;
	}
}
void i186_spin_dirty(i186_t *p) { p->spin.dirty = 1; }
void i186_spin_touch(i186_t *p) { p->spin.gen++; }
void i186_spin_key(i186_t *p, uint32_t key)
{
	p->spin.key = key;
	if (!(p->spin.opt & I186_SPIN_KEY))
		p->spin.gen++;
}
void i186_spin_reset(i186_t *p)
{
	p->spin.pc = p->spin.good = p->spin.pcL = 0xffffffffu;
	p->spin.miss = 0;
	p->spin.n = 0;
	p->spin.rec = -1;
	p->spin.dirty = 1;
	p->spin.gen++;
}
