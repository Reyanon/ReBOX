/*  MOS 6522 VIA, ported to C from MAME src/devices/machine/6522via.cpp (BSD-3-Clause, copyright-holders: Peter Trauner,
    Mathis Rosenhauer). See via6522.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "via6522.h"

#include <string.h>

// PCR
#define CA1_LOW_TO_HIGH(c)   ((c) & 0x01)
#define CA1_HIGH_TO_LOW(c)   (!((c) & 0x01))
#define CB1_LOW_TO_HIGH(c)   ((c) & 0x10)
#define CB1_HIGH_TO_LOW(c)   (!((c) & 0x10))
#define CA2_INPUT(c)         (!((c) & 0x08))
#define CA2_LOW_TO_HIGH(c)   (((c) & 0x0c) == 0x04)
#define CA2_HIGH_TO_LOW(c)   (((c) & 0x0c) == 0x00)
#define CA2_IND_IRQ(c)       (((c) & 0x0a) == 0x02)
#define CA2_AUTO_HS(c)       (((c) & 0x0c) == 0x08)
#define CA2_PULSE_OUTPUT(c)  (((c) & 0x0e) == 0x0a)
#define CA2_FIX_OUTPUT(c)    (((c) & 0x0c) == 0x0c)
#define CA2_OUTPUT_LEVEL(c)  (((c) & 0x02) >> 1)
#define CB2_INPUT(c)         (!((c) & 0x80))
#define CB2_LOW_TO_HIGH(c)   (((c) & 0xc0) == 0x40)
#define CB2_HIGH_TO_LOW(c)   (((c) & 0xc0) == 0x00)
#define CB2_IND_IRQ(c)       (((c) & 0xa0) == 0x20)
#define CB2_AUTO_HS(c)       (((c) & 0xc0) == 0x80)
#define CB2_PULSE_OUTPUT(c)  (((c) & 0xe0) == 0xa0)
#define CB2_FIX_OUTPUT(c)    (((c) & 0xc0) == 0xc0)
#define CB2_OUTPUT_LEVEL(c)  (((c) & 0x20) >> 5)
// ACR
#define PA_LATCH_ENABLE(c)   ((c) & 0x01)
#define PB_LATCH_ENABLE(c)   ((c) & 0x02)
#define SI_EXT_CONTROL(c)    (((c) & 0x1c) == 0x0c)
#define SO_EXT_CONTROL(c)    (((c) & 0x1c) == 0x1c)
#define SI_T2_CONTROL(c)     (((c) & 0x1c) == 0x04)
#define SI_O2_CONTROL(c)     (((c) & 0x1c) == 0x08)
#define T1_SET_PB7(c)        ((c) & 0x80)
#define T1_CONTINUOUS(c)     ((c) & 0x40)
#define T2_COUNT_PB6(c)      ((c) & 0x20)
// IFR
#define INT_CA2 0x01
#define INT_CA1 0x02
#define INT_SR  0x04
#define INT_CB2 0x08
#define INT_CB1 0x10
#define INT_T2  0x20
#define INT_T1  0x40
#define INT_ANY 0x80

#define IFR_DELAY 3
#define TIMER1_VALUE(v) ((v)->t1ll + ((v)->t1lh << 8))
#define TIMER2_VALUE(v) ((v)->t2ll + ((v)->t2lh << 8))

static void output_irq(via6522_t *v)
{
	if (v->ier & v->ifr & 0x7f) {
		if (!(v->ifr & INT_ANY)) {
			v->ifr |= INT_ANY;
			if (v->irq_cb) v->irq_cb(v->user, 1);
		}
	} else if (v->ifr & INT_ANY) {
		v->ifr &= (uint8_t)~INT_ANY;
		if (v->irq_cb) v->irq_cb(v->user, 0);
	}
}

static void set_int(via6522_t *v, int data)
{
	if (!(v->ifr & data)) {
		v->ifr |= (uint8_t)data;
		output_irq(v);
	}
}

static void clear_int(via6522_t *v, int data)
{
	if (v->ifr & data) {
		v->ifr &= (uint8_t)~data;
		output_irq(v);
	}
}

#define CLR_PA_INT(v) clear_int(v, INT_CA1 | (!CA2_IND_IRQ((v)->pcr) ? INT_CA2 : 0))
#define CLR_PB_INT(v) clear_int(v, INT_CB1 | (!CB2_IND_IRQ((v)->pcr) ? INT_CB2 : 0))

static uint8_t input_pa(via6522_t *v)
{
	if (v->in_a_cb)
		return (uint8_t)((v->in_a & ~v->ddr_a & v->in_a_cb(v->user)) | (v->out_a & v->ddr_a));
	return (uint8_t)((v->out_a | ~v->ddr_a) & v->in_a);
}

static void output_pa(via6522_t *v)
{
	if (v->out_a_cb)
		v->out_a_cb(v->user, (uint8_t)((v->out_a & v->ddr_a) | ~v->ddr_a));
}

static uint8_t input_pb(via6522_t *v)
{
	uint8_t pb = (uint8_t)(v->in_b & ~v->ddr_b);
	if (v->ddr_b != 0xff && v->in_b_cb)
		pb &= v->in_b_cb(v->user);
	pb |= v->out_b & v->ddr_b;
	if (T1_SET_PB7(v->acr))
		pb = (uint8_t)((pb & 0x7f) | (v->t1_pb7 << 7));
	return pb;
}

static void output_pb(via6522_t *v)
{
	uint8_t pb = (uint8_t)((v->out_b & v->ddr_b) | ~v->ddr_b);
	if (T1_SET_PB7(v->acr))
		pb = (uint8_t)((pb & 0x7f) | (v->t1_pb7 << 7));
	if (v->out_b_cb)
		v->out_b_cb(v->user, pb);
}

static void set_ca2(via6522_t *v, int s)
{
	v->out_ca2 = (uint8_t)s;
	if (v->ca2_cb) v->ca2_cb(v->user, s);
}

static void set_cb2(via6522_t *v, int s)
{
	v->out_cb2 = (uint8_t)s;
	if (v->cb2_cb) v->cb2_cb(v->user, s);
}

static uint16_t counter1(const via6522_t *v, int64_t now)
{
	if (v->t1_active)
		return (uint16_t)(v->t1_at - now - IFR_DELAY);
	return (uint16_t)(0xffff - (now - v->time1));
}

static void counter2_decrement(via6522_t *v)
{
	if (!T2_COUNT_PB6(v->acr))
		return;
	if (v->t2cl-- != 0)
		return;
	if (v->t2ch-- != 0)
		return;
	if (v->t2_active) {   // (underflow: only one interrupt between T2CH writes)
		v->t2_active = 0;
		set_int(v, INT_T2);
	}
}

void via6522_init(via6522_t *v, int64_t now)
{
	memset(v, 0, sizeof(*v));
	v->in_a = v->in_b = 0xff;
	v->t1ll = 0xf3;
	v->t1lh = 0xb5;
	v->t2ll = v->t2lh = 0xff;
	v->time1 = v->time2 = now;
	v->t1cl = v->t1ch = v->t2cl = v->t2ch = 0xff;
	v->t1_at = v->t2_at = v->ca2_at = VIA6522_NEVER;
}

void via6522_reset(via6522_t *v)
{
	v->out_a = 0;
	v->out_ca2 = 1;
	v->ddr_a = 0;
	v->latch_a = 0;
	v->out_b = 0;
	v->out_cb1 = 1;
	v->out_cb2 = 1;
	v->ddr_b = 0;
	v->latch_b = 0;
	v->pcr = v->acr = v->ier = v->ifr = 0;
	v->t1_active = 0;
	v->t1_pb7 = 1;
	v->t2_active = 0;
	v->t1_at = v->t2_at = v->ca2_at = VIA6522_NEVER;
	output_pa(v);
	output_pb(v);
	if (v->ca2_cb) v->ca2_cb(v->user, v->out_ca2);
	if (v->cb1_cb) v->cb1_cb(v->user, v->out_cb1);
	if (v->cb2_cb) v->cb2_cb(v->user, v->out_cb2);
	if (v->irq_cb) v->irq_cb(v->user, 0);
}

int64_t via6522_next_event(const via6522_t *v)
{
	int64_t t = v->t1_at;
	if (v->t2_at < t) t = v->t2_at;
	if (v->ca2_at < t) t = v->ca2_at;
	return t;
}

void via6522_update(via6522_t *v, int64_t now)
{
	for (;;) {
		const int64_t t = via6522_next_event(v);
		if (t > now)
			return;
		if (t == v->ca2_at) {   // ca2_tick
			v->ca2_at = VIA6522_NEVER;
			set_ca2(v, 1);
		} else if (t == v->t1_at) {   // t1_tick
			if (T1_CONTINUOUS(v->acr)) {
				if (TIMER1_VALUE(v) > 0)
					v->t1_pb7 = !v->t1_pb7;
				v->t1_at = t + TIMER1_VALUE(v) + IFR_DELAY;
			} else {
				v->t1_pb7 = 1;
				v->t1_active = 0;
				v->time1 = t;
				v->t1_at = VIA6522_NEVER;
			}
			if (T1_SET_PB7(v->acr))
				output_pb(v);
			set_int(v, INT_T1);
		} else {   // t2_tick
			v->t2_active = 0;
			v->time2 = t;
			v->t2_at = VIA6522_NEVER;
			set_int(v, INT_T2);
		}
	}
}

uint8_t via6522_read(via6522_t *v, int offset, int64_t now)
{
	via6522_update(v, now);
	uint8_t val = 0;
	switch (offset & 0x0f) {
	case 0x0:   // IRB
		val = (PB_LATCH_ENABLE(v->acr) && (v->ifr & INT_CB1)) ? v->latch_b : input_pb(v);
		CLR_PB_INT(v);
		break;
	case 0x1:   // IRA
		val = (PA_LATCH_ENABLE(v->acr) && (v->ifr & INT_CA1)) ? v->latch_a : input_pa(v);
		CLR_PA_INT(v);
		if (v->out_ca2 && (CA2_PULSE_OUTPUT(v->pcr) || CA2_AUTO_HS(v->pcr)))
			set_ca2(v, 0);
		if (CA2_PULSE_OUTPUT(v->pcr))
			v->ca2_at = now + 1;
		break;
	case 0xf:   // IRA (no handshake)
		val = (PA_LATCH_ENABLE(v->acr) && (v->ifr & INT_CA1)) ? v->latch_a : input_pa(v);
		break;
	case 0x2: val = v->ddr_b; break;
	case 0x3: val = v->ddr_a; break;
	case 0x4:
		clear_int(v, INT_T1);
		val = (uint8_t)(counter1(v, now) & 0xff);
		break;
	case 0x5: val = (uint8_t)(counter1(v, now) >> 8); break;
	case 0x6: val = v->t1ll; break;
	case 0x7: val = v->t1lh; break;
	case 0x8:
	case 0x9: {
		if ((offset & 0x0f) == 0x8)
			clear_int(v, INT_T2);
		uint32_t c;
		if (v->t2_active && v->t2_at != VIA6522_NEVER)
			c = (uint32_t)(v->t2_at - now);
		else if (T2_COUNT_PB6(v->acr))
			c = (uint32_t)(v->t2ch << 8 | v->t2cl);
		else
			c = (uint32_t)(0x10000 - ((now - v->time2) & 0xffff) - 1);
		val = (offset & 0x0f) == 0x8 ? (uint8_t)c : (uint8_t)(c >> 8);
		break;
	}
	case 0xa:   // SR (no shifting)
		val = v->sr;
		clear_int(v, INT_SR);
		break;
	case 0xb: val = v->acr; break;
	case 0xc: val = v->pcr; break;
	case 0xd: val = v->ifr; break;
	case 0xe: val = (uint8_t)(v->ier | 0x80); break;
	}
	return val;
}

void via6522_write(via6522_t *v, int offset, uint8_t data, int64_t now)
{
	via6522_update(v, now);
	switch (offset & 0x0f) {
	case 0x0:   // ORB
		v->out_b = data;
		if (v->ddr_b != 0)
			output_pb(v);
		CLR_PB_INT(v);
		if (v->out_cb2 && (CB2_PULSE_OUTPUT(v->pcr) || CB2_AUTO_HS(v->pcr)))
			set_cb2(v, 0);
		// (MAME's cb2 pulse timer has no callback: CB2 is not raised again)
		break;
	case 0x1:   // ORA
		v->out_a = data;
		if (v->ddr_a != 0)
			output_pa(v);
		CLR_PA_INT(v);
		if (v->out_ca2 && (CA2_PULSE_OUTPUT(v->pcr) || CA2_AUTO_HS(v->pcr)))
			set_ca2(v, 0);
		if (CA2_PULSE_OUTPUT(v->pcr))
			v->ca2_at = now + 1;
		break;
	case 0xf:   // ORA (no handshake)
		v->out_a = data;
		if (v->ddr_a != 0)
			output_pa(v);
		break;
	case 0x2:
		if (data != v->ddr_b) {
			v->ddr_b = data;
			output_pb(v);
		}
		break;
	case 0x3:
		if (data != v->ddr_a) {
			v->ddr_a = data;
			output_pa(v);
		}
		break;
	case 0x4: case 0x6: v->t1ll = data; break;
	case 0x7:
		v->t1lh = data;
		clear_int(v, INT_T1);
		break;
	case 0x5:
		v->t1ch = v->t1lh = data;
		v->t1cl = v->t1ll;
		clear_int(v, INT_T1);
		v->t1_pb7 = 0;
		if (T1_SET_PB7(v->acr))
			output_pb(v);
		v->t1_at = now + TIMER1_VALUE(v) + IFR_DELAY;
		v->t1_active = 1;
		break;
	case 0x8: v->t2ll = data; break;
	case 0x9:
		v->t2ch = v->t2lh = data;
		v->t2cl = v->t2ll;
		clear_int(v, INT_T2);
		v->t2_active = 1;
		if (!T2_COUNT_PB6(v->acr))
			v->t2_at = now + TIMER2_VALUE(v) + IFR_DELAY;
		else
			v->time2 = now;
		break;
	case 0xa:   // SR (no shifting)
		v->sr = data;
		clear_int(v, INT_SR);
		break;
	case 0xb: {
		const uint16_t c1 = counter1(v, now);
		v->acr = data;
		output_pb(v);
		if (T1_CONTINUOUS(v->acr)) {
			v->t1_at = now + c1 + IFR_DELAY;
			v->t1_active = 1;
		}
		if (SI_T2_CONTROL(v->acr) || SI_O2_CONTROL(v->acr) || SI_EXT_CONTROL(v->acr))
			set_cb2(v, 1);
		break;
	}
	case 0xc:
		v->pcr = data;
		if (CA2_FIX_OUTPUT(data) && v->out_ca2 != CA2_OUTPUT_LEVEL(data))
			set_ca2(v, CA2_OUTPUT_LEVEL(data));
		if (CB2_FIX_OUTPUT(data) && v->out_cb2 != CB2_OUTPUT_LEVEL(data))
			set_cb2(v, CB2_OUTPUT_LEVEL(data));
		break;
	case 0xd:
		clear_int(v, data & 0x7f);
		break;
	case 0xe:
		if (data & 0x80)
			v->ier |= data & 0x7f;
		else
			v->ier &= (uint8_t)~(data & 0x7f);
		output_irq(v);
		break;
	}
}

void via6522_write_ca1(via6522_t *v, int state)
{
	if (v->in_ca1 == state)
		return;
	v->in_ca1 = (uint8_t)state;
	if ((state && CA1_LOW_TO_HIGH(v->pcr)) || (!state && CA1_HIGH_TO_LOW(v->pcr))) {
		if (PA_LATCH_ENABLE(v->acr))
			v->latch_a = input_pa(v);
		set_int(v, INT_CA1);
		if (!v->out_ca2 && CA2_AUTO_HS(v->pcr))
			set_ca2(v, 1);
	}
}

void via6522_write_ca2(via6522_t *v, int state)
{
	if (v->in_ca2 == state)
		return;
	v->in_ca2 = (uint8_t)state;
	if (CA2_INPUT(v->pcr) && ((state && CA2_LOW_TO_HIGH(v->pcr)) || (!state && CA2_HIGH_TO_LOW(v->pcr))))
		set_int(v, INT_CA2);
}

void via6522_write_cb1(via6522_t *v, int state)
{
	if (v->in_cb1 == state)
		return;
	v->in_cb1 = (uint8_t)state;
	if ((state && CB1_LOW_TO_HIGH(v->pcr)) || (!state && CB1_HIGH_TO_LOW(v->pcr))) {
		if (PB_LATCH_ENABLE(v->acr))
			v->latch_b = input_pb(v);
		set_int(v, INT_CB1);
		if (!v->out_cb2 && CB2_AUTO_HS(v->pcr))
			set_cb2(v, 1);
	}
}

void via6522_write_cb2(via6522_t *v, int state)
{
	if (v->in_cb2 == state)
		return;
	v->in_cb2 = (uint8_t)state;
	if (CB2_INPUT(v->pcr) && ((state && CB2_LOW_TO_HIGH(v->pcr)) || (!state && CB2_HIGH_TO_LOW(v->pcr))))
		set_int(v, INT_CB2);
}

void via6522_write_pa(via6522_t *v, uint8_t data) { v->in_a = data; }

void via6522_write_pb(via6522_t *v, uint8_t data)
{
	if (!(data & 0x40) && (v->in_b & 0x40))
		counter2_decrement(v);
	v->in_b = data;
}

void via6522_set_pb_line(via6522_t *v, int line, int state)
{
	if (state)
		v->in_b |= (uint8_t)(1 << line);
	else {
		if (line == 6 && (v->in_b & 0x40))
			counter2_decrement(v);
		v->in_b &= (uint8_t)~(1 << line);
	}
}
