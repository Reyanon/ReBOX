/*  Sega Universal Sound Board (G-80), ROM version. Ported from MAME 0.289 src/mame/sega/segausb.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles), the non-netlist sound path. See segausb.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "segausb.h"

#include <math.h>
#include <string.h>

#define USB_PCS_DIV 2        // (USB_2MHZ_CLOCK / USB_PCS_CLOCK)
#define USB_GOS_HALF 32      // (USB_2MHZ_CLOCK / USB_GOS_CLOCK / 2)
#define USB_NOISE_DIV 20     // (USB_2MHZ_CLOCK / MM5837_CLOCK)

static float s_exp_chan, s_exp_gate1[2], s_exp_gate2[2], s_exp_noise4, s_exp_final;

static float rc_exp(double r, double c) { return (float)(1.0 - exp(-1.0 / (r * c * USB_TICK_HZ))); }

// ---- the 8253 channels (timer8253::channel::clock) ----
static inline void chan_clock(usb_chan *ch)
{
	const uint8_t old_lastgate = ch->lastgate;
	ch->lastgate = ch->gate;
	if (ch->holding)
		return;
	switch (ch->clockmode) {
	case 1:
		if (!old_lastgate && ch->gate) {
			ch->output = 0;
			ch->remain = ch->count;
		} else if (--ch->remain == 0)
			ch->output = 1;
		break;
	case 3:
		ch->remain = (uint16_t)((ch->remain - 1) & ~1);
		if (ch->remain == 0) {
			ch->output ^= 1;
			ch->remain = ch->count;
		}
		break;
	}
}

// ---- the sound (sound_stream_update), up to tick ----
static void sound_to(usb_t *u, int64_t tick)
{
	while (u->snd_tick < tick) {
		u->snd_tick++;
		if (u->noise_subcount-- == 0) {
			u->noise_shift = (u->noise_shift << 1) | (((u->noise_shift >> 13) ^ (u->noise_shift >> 16)) & 1);
			u->noise_state = (uint8_t)((u->noise_shift >> 16) & 1);
			u->noise_subcount += USB_NOISE_DIV;
		}
		const float ns = (float)u->noise_state;
		u->noise_cap[0] = 0.99765f * u->noise_cap[0] + ns * 0.0990460f;
		u->noise_cap[1] = 0.96300f * u->noise_cap[1] + ns * 0.2965164f;
		u->noise_cap[2] = 0.57000f * u->noise_cap[2] + ns * 1.0526913f;
		float noiseval = u->noise_cap[0] + u->noise_cap[1] + u->noise_cap[2] + ns * 0.1848f;
		{   // (step_cr)
			const float r = noiseval - u->noise_cr;
			u->noise_cr += r * s_exp_noise4;
			noiseval = r * 0.075f;
		}
		float sample = 0;
		for (int g = 0; g < 3; g++) {
			usb_group *gr = &u->grp[g];
			for (int c = 0; c < 2; c++) {
				usb_chan *ch = &gr->chan[c];
				if (ch->subcount-- == 0) {
					ch->subcount += USB_PCS_DIV;
					ch->gate = 1;
					chan_clock(ch);
				}
			}
			const float r0 = (float)gr->chan[0].output - gr->chan_cap[0];
			gr->chan_cap[0] += r0 * s_exp_chan;
			const float chan0 = r0 * gr->env[0] * (1.0f / 100.0f);
			const float r1 = (float)gr->chan[1].output - gr->chan_cap[1];
			gr->chan_cap[1] += r1 * s_exp_chan;
			const float chan1 = r1 * gr->env[1] * (1.0f / 100.0f);
			usb_chan *c2 = &gr->chan[2];
			if (c2->subcount-- == 0) {
				c2->subcount += USB_GOS_HALF;
				c2->gate = !c2->gate;
			}
			chan_clock(c2);
			const float e1 = s_exp_gate1[c2->output], e2 = s_exp_gate2[c2->output];
			float mix;
			if (gr->config == 0) {
				gr->gate1_cap += (noiseval - gr->gate1_cap) * e1;
				gr->gate2_cap += (gr->gate1_cap - gr->gate2_cap) * e2;
				mix = chan0 + chan1 + gr->gate2_cap * -1.56f * gr->env[2] * (1.0f / 33.0f);
			} else {
				mix = chan0 + chan1 - noiseval * gr->env[2] * (1.0f / 33.0f);
				gr->gate1_cap += (-mix - gr->gate1_cap) * e1;
				gr->gate2_cap += (gr->gate1_cap - gr->gate2_cap) * e2;
				mix = gr->gate2_cap * 1.56f;
			}
			sample += mix;
		}
		const float rf = sample - u->final_cap;
		u->final_cap += rf * s_exp_final;
		u->acc += 0.1f * rf;
		if (++u->acc_n == USB_DECIM) {
			int32_t v = (int32_t)(u->acc * (32768.0f / USB_DECIM));
			u->acc = 0;
			u->acc_n = 0;
			if (u->put)
				u->put(v);
		}
	}
}

// ---- the timers and envelopes (timer_w / env_w) ----
static void timer_w(usb_t *u, int which, int offset, uint8_t data)
{
	usb_group *g = &u->grp[which];
	if (offset < 3) {
		usb_chan *ch = &g->chan[offset];
		const int was_holding = ch->holding;
		switch (ch->latchmode) {
		case 1: ch->count = data; ch->holding = 0; break;
		case 2: ch->count = (uint16_t)(data << 8); ch->holding = 0; break;
		case 3:
			if (ch->latchtoggle == 0) {
				ch->count = (uint16_t)((ch->count & 0xff00) | data);
				ch->latchtoggle = 1;
			} else {
				ch->count = (uint16_t)((ch->count & 0x00ff) | (data << 8));
				ch->holding = 0;
				ch->latchtoggle = 0;
			}
			break;
		}
		if (was_holding && !ch->holding)
			ch->remain = 1;
	} else if (((data & 0xc0) >> 6) < 3) {
		usb_chan *ch = &g->chan[(data & 0xc0) >> 6];
		ch->holding = 1;
		ch->latchmode = (data >> 4) & 3;
		ch->clockmode = (data >> 1) & 7;
		ch->bcdmode = data & 1;
		ch->latchtoggle = 0;
		ch->output = ch->clockmode == 1;
	}
}

// ---- the I8035 ----
static int64_t cpu_now(usb_t *u) { return u->slice_tick + (int64_t)(u->slice_req - u->cpu.icount) * 5; }

static void t1_to(usb_t *u, int64_t tick)   // (increment_t1_clock_timer_cb every 256 ticks)
{
	while (u->t1_next <= tick) {
		if (!(u->last_p2 & 0x80))
			u->t1_clock++;
		u->t1_next += 256;
	}
}

static uint8_t c_port_r(void *user, int port)
{
	usb_t *u = (usb_t *)user;
	return port == 1 ? (uint8_t)(u->in_latch & 0x7f) : 0xff;
}
static void c_port_w(void *user, int port, uint8_t data)
{
	usb_t *u = (usb_t *)user;
	if (port == 1) {
		u->out_latch = (uint8_t)((u->out_latch & 0xfe) | (data >> 7));
		return;
	}
	t1_to(u, cpu_now(u));
	const uint8_t old = u->last_p2;
	u->last_p2 = data;
	u->work_bank = data & 3;
	u->out_latch = (uint8_t)(((data & 0x40) << 1) | (u->out_latch & 0x7f));
	if ((data & 0x40) == 0)
		u->in_latch = 0;
	if ((old & 0x80) && !(data & 0x80))
		u->t1_clock = 0;
}
static int c_test_r(void *user, int t)
{
	usb_t *u = (usb_t *)user;
	if (t != 1)
		return 0;
	t1_to(u, cpu_now(u));
	return (u->t1_clock & u->t1_mask) != 0;
}
static uint8_t c_ext_r(void *user, uint8_t a)
{
	usb_t *u = (usb_t *)user;
	return u->work_ram[a + 256 * u->work_bank];
}
static void c_ext_w(void *user, uint8_t a, uint8_t data)
{
	usb_t *u = (usb_t *)user;
	const int offset = a + 256 * u->work_bank;
	u->work_ram[offset] = data;
	if (offset >= 0x18)
		return;
	sound_to(u, cpu_now(u));   // (m_stream->update())
	const int grp = offset >> 3;
	if (!(offset & 4))
		timer_w(u, grp, offset & 3, data);
	else if ((offset & 3) < 3)
		u->grp[grp].env[offset & 3] = (float)data;
	else
		u->grp[grp].config = data & 1;
}

static void cpu_config(usb_t *u)
{
	u->cpu.rom = u->rom;
	u->cpu.rom_mask = 0xfff;
	u->cpu.userdata = u;
	u->cpu.port_r = c_port_r;
	u->cpu.port_w = c_port_w;
	u->cpu.test_r = c_test_r;
	u->cpu.ext_r = c_ext_r;
	u->cpu.ext_w = c_ext_w;
}

void usb_init(usb_t *u, const uint8_t *rom, void (*put)(int32_t))
{
	memset(u, 0, sizeof(*u));
	u->rom = rom;
	u->put = put;
	mcs48_init(&u->cpu, MCS48_I8035);
	cpu_config(u);
	s_exp_chan = rc_exp(10e3, 1e-6);
	s_exp_gate1[0] = rc_exp(100e3, 0.01e-6);
	s_exp_gate1[1] = rc_exp(1e3, 0.01e-6);
	s_exp_gate2[0] = rc_exp(2 * 100e3, 0.01e-6);
	s_exp_gate2[1] = rc_exp(2 * 1e3, 0.01e-6);
	s_exp_noise4 = rc_exp(33e3, 0.1e-6);
	s_exp_final = rc_exp(100e3, 4.7e-6);
}

void usb_restore(usb_t *u)
{
	cpu_config(u);
}

void usb_reset(usb_t *u)
{
	memset(&u->state_begin, 0, USB_STATE_SIZE);
	u->noise_shift = 0x15555;
	u->t1_mask = 0x10;
	u->in_reset = 1;   // (device_reset: the I8035 held in reset)
	u->t1_next = 256;
	mcs48_reset(&u->cpu);
}

void usb_run_to(usb_t *u, int64_t tick)
{
	if (u->in_reset) {
		if (u->cpu_tick < tick)
			u->cpu_tick = tick;
	} else {
		while (u->cpu_tick + 5 <= tick) {
			const int n = (int)((tick - u->cpu_tick) / 5);
			u->slice_tick = u->cpu_tick;
			u->slice_req = n;
			const int ran = mcs48_execute(&u->cpu, n);
			u->cpu_tick += (int64_t)ran * 5;
		}
		u->slice_req = u->cpu.icount = 0;
		u->slice_tick = u->cpu_tick;
	}
	t1_to(u, tick);
	sound_to(u, tick);
}

uint8_t usb_status_r(usb_t *u, int64_t tick)
{
	usb_run_to(u, tick);
	return (uint8_t)((u->out_latch & 0x81) | (u->in_latch & 0x7e));
}

void usb_data_w(usb_t *u, int64_t tick, uint8_t data)
{
	usb_run_to(u, tick);
	// (delayed_usb_data_w) bit 7: the I8035's RESET line
	const int rst = (data & 0x80) != 0;
	if (rst && !u->in_reset)
		mcs48_reset(&u->cpu);
	u->in_reset = (uint8_t)rst;
	if ((u->last_p2 & 0x40) == 0)
		data &= 0x80;
	u->in_latch = data;
}

void usb_rebase(usb_t *u, int64_t ticks)
{
	u->cpu_tick -= ticks;
	u->snd_tick -= ticks;
	u->t1_next -= ticks;
	u->slice_tick -= ticks;
}
