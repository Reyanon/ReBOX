/*  The RP2A03 APU. Ported from MAME src/devices/sound/nes_apu.cpp, nes_defs.h (GPL-2.0+, copyright-holders:
    Matthew Conte). This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "nes_apu.h"

#include <string.h>

#define BIT(v, n) (((v) >> (n)) & 1)

static const uint8_t vbl_length[32] = {
	10, 254, 20, 2, 40, 4, 80, 6, 160, 8, 60, 10, 14, 12, 26, 14,
	12, 16, 24, 18, 48, 20, 96, 22, 192, 24, 72, 26, 16, 28, 32, 30 };
static const int freq_limit[8] = { 0x3ff, 0x555, 0x666, 0x71c, 0x787, 0x7c1, 0x7e0, 0x7f0 };
static const int noise_freq[16] = { 4, 8, 16, 32, 64, 96, 128, 160, 202, 254, 380, 508, 762, 1016, 2034, 4068 };   // (NTSC)
static const int dpcm_clocks[16] = { 428, 380, 340, 320, 286, 254, 226, 214, 190, 160, 142, 128, 106, 84, 72, 54 };
static const int duty_lut[4] = { 0x40, 0x60, 0x78, 0x9f };

static float s_square_lut[31];
static float s_tnd_lut[16][16][128];
static int s_luts;

static void build_luts(void)
{
	if (s_luts)
		return;
	for (int i = 0; i < 31; i++)
		s_square_lut[i] = i == 0 ? 0.0f : (float)(95.88 / ((8128.0 / i) + 100.0));
	for (int t = 0; t < 16; t++)
		for (int n = 0; n < 16; n++)
			for (int d = 0; d < 128; d++) {
				float tnd = (float)((t / 8227.0) + (n / 12241.0) + (d / 22638.0));
				tnd = tnd == 0.0f ? 0.0f : (float)(159.79 / ((1.0 / tnd) + 100.0));
				s_tnd_lut[t][n][d] = tnd;
			}
	s_luts = 1;
}

void nesapu_init(nesapu_t *a, int divider, int gain)
{
	build_luts();
	memset(a, 0, sizeof(*a));
	a->frame_clocks = 29830;
	a->samps_per_sync = a->frame_clocks / 4;   // calculate_rates (4-step mode tables)
	for (int i = 0; i < 32; i++) {
		a->vbl_times[i] = vbl_length[i] * a->samps_per_sync / 2;
		a->sync_times1[i] = a->samps_per_sync * (i + 1);
	}
	for (int i = 0; i < 128; i++)
		a->sync_times2[i] = (a->samps_per_sync * i) >> 2;
	a->divider = divider < 1 ? 1 : divider;
	a->gain = gain;
	a->noi.lfsr = 1;
	a->step_mode = 4;
	a->frame_irq_enabled = 1;
	a->frame_next = -1;
}

uint32_t nesapu_rate(int64_t cpu_clock, int divider) { return (uint32_t)(cpu_clock / 4 / divider); }

static void conv(int32_t *v, int to_float)
{
	if (to_float) {
		const float f = (float)*v;
		memcpy(v, &f, sizeof(f));
	} else {
		float f;
		memcpy(&f, v, sizeof(f));
		*v = (int32_t)f;
	}
}
void nesapu_state_floats(nesapu_t *a, int to_float)
{
	for (int i = 0; i < 2; i++) {
		conv(&a->squ[i].phaseacc, to_float);
		conv(&a->squ[i].env_phase, to_float);
		conv(&a->squ[i].sweep_phase, to_float);
	}
	conv(&a->tri.phaseacc, to_float);
	conv(&a->noi.phaseacc, to_float);
	conv(&a->noi.env_phase, to_float);
	conv(&a->dpcm.phaseacc, to_float);
}

static void set_irq(nesapu_t *a, int state)
{
	a->irq_line = (uint8_t)state;
	if (a->irq)
		a->irq(a->ctx, state);
}

static void apu_square(nesapu_t *a, nesapu_square_t *c)
{
	if (!c->enabled) {
		c->output = 0;
		return;
	}
	const int env_delay = a->sync_times1[c->regs[0] & 0x0f];
	c->env_phase -= 4;
	while (c->env_phase < 0) {
		c->env_phase += env_delay;
		if (c->regs[0] & 0x20)
			c->env_vol = (c->env_vol + 1) & 15;
		else if (c->env_vol < 15)
			c->env_vol++;
	}
	if (c->vbl_length > 0 && !(c->regs[0] & 0x20))
		c->vbl_length--;
	if (!c->vbl_length) {
		c->output = 0;
		return;
	}
	if ((c->regs[1] & 0x80) && (c->regs[1] & 7)) {
		const int sweep_delay = a->sync_times1[(c->regs[1] >> 4) & 7];
		c->sweep_phase -= 2;
		while (c->sweep_phase < 0) {
			c->sweep_phase += sweep_delay;
			if (c->regs[1] & 8)
				c->freq -= c->freq >> (c->regs[1] & 7);
			else
				c->freq += c->freq >> (c->regs[1] & 7);
		}
	}
	if ((!(c->regs[1] & 8) && (c->freq >> 16) > freq_limit[c->regs[1] & 7]) || (c->freq >> 16) < 4) {
		c->output = 0;
		return;
	}
	c->phaseacc -= 4;
	while (c->phaseacc < 0) {
		c->phaseacc += (c->freq >> 16);
		c->adder = (c->adder + 1) & 0x0f;
	}
	if (c->regs[0] & 0x10)
		c->output = c->regs[0] & 0x0f;
	else
		c->output = 0x0f - c->env_vol;
	c->output = (uint8_t)(c->output * BIT(duty_lut[c->regs[0] >> 6], 7 - ((c->adder >> 1) & 7)));
}

static void apu_triangle(nesapu_t *a, nesapu_triangle_t *c)
{
	if (!c->enabled)
		return;
	const int not_held = !BIT(c->regs[0], 7);
	if (!c->counter_started && not_held) {
		if (c->write_latency)
			c->write_latency--;
		if (!c->write_latency)
			c->counter_started = 1;
	}
	if (c->counter_started) {
		if (c->linear_reload)
			c->linear_length = a->sync_times2[c->regs[0] & 0x7f];
		else if (c->linear_length > 0)
			c->linear_length--;
		if (not_held)
			c->linear_reload = 0;
		if (c->vbl_length && not_held)
			c->vbl_length--;
	}
	if (!(c->linear_length && c->vbl_length))
		return;
	const int freq = ((c->regs[3] & 7) << 8) + c->regs[2] + 1;
	if (freq < 2)
		return;
	c->phaseacc -= 4;
	while (c->phaseacc < 0) {
		c->phaseacc += freq;
		c->adder++;
		c->output = c->adder & 0xf;
		if (!BIT(c->adder, 4))
			c->output ^= 0xf;
	}
}

static void apu_noise(nesapu_t *a, nesapu_noise_t *c)
{
	if (!c->enabled) {
		c->output = 0;
		return;
	}
	const int env_delay = a->sync_times1[c->regs[0] & 0x0f];
	c->env_phase -= 4;
	while (c->env_phase < 0) {
		c->env_phase += env_delay;
		if (c->regs[0] & 0x20)
			c->env_vol = (c->env_vol + 1) & 15;
		else if (c->env_vol < 15)
			c->env_vol++;
	}
	if (!(c->regs[0] & 0x20)) {
		if (c->vbl_length > 0)
			c->vbl_length--;
	}
	if (!c->vbl_length) {
		c->output = 0;
		return;
	}
	const int freq = noise_freq[c->regs[2] & 0x0f];
	c->phaseacc -= 4;
	while (c->phaseacc < 0) {
		c->phaseacc += freq;
		// (apu2a03_device::update_lfsr; the NES_APU of the RP2A03G: nesapu_device's, with the short mode)
		c->lfsr |= (uint16_t)((BIT(c->lfsr, 0) ^ BIT(c->lfsr, (a->short_noise && (c->regs[2] & 0x80)) ? 6 : 1)) << 15);
		c->lfsr >>= 1;
	}
	if (BIT(c->lfsr, 0)) {
		c->output = 0;
		return;
	}
	if (c->regs[0] & 0x10)
		c->output = c->regs[0] & 0x0f;
	else
		c->output = 0x0f - c->env_vol;
}

static void dpcm_reset(nesapu_dpcm_t *c)
{
	c->address = 0xc000 + (uint16_t)(c->regs[2] << 6);
	c->length = (uint16_t)(c->regs[3] << 4) + 1;
	c->bits_left = (int32_t)(c->length << 3);
	c->enabled = 1;
}

static void apu_dpcm(nesapu_t *a, nesapu_dpcm_t *c)
{
	if (c->enabled) {
		const int freq = dpcm_clocks[c->regs[0] & 0x0f];
		c->phaseacc -= 4;
		while (c->phaseacc < 0) {
			c->phaseacc += freq;
			if (!c->length) {
				c->enabled = 0;
				if (c->regs[0] & 0x40)
					dpcm_reset(c);
				else {
					if (c->regs[0] & 0x80) {
						c->irq_occurred = 1;
						set_irq(a, 1);
					}
					break;
				}
			}
			c->bits_left--;
			const int bit_pos = 7 - (c->bits_left & 7);
			if (bit_pos == 7) {
				c->cur_byte = a->mem_read ? a->mem_read(a->ctx, (uint16_t)c->address) : 0;
				c->address++;
				c->length--;
			}
			if ((c->cur_byte & (1 << bit_pos)) && c->vol <= 125)
				c->vol += 2;
			else if (c->vol >= 2)
				c->vol -= 2;
		}
	}
	c->output = (uint8_t)c->vol;
}

static void sample(nesapu_t *a)
{
	apu_square(a, &a->squ[0]);
	apu_square(a, &a->squ[1]);
	apu_triangle(a, &a->tri);
	apu_noise(a, &a->noi);
	apu_dpcm(a, &a->dpcm);
	float acc = s_square_lut[a->squ[0].output + a->squ[1].output];
	acc += s_tnd_lut[a->tri.output][a->noi.output][a->dpcm.output];
	a->acc += acc;
	if (++a->acc_n >= a->divider) {
		if (a->out && a->out_n < a->out_cap)
			a->out[a->out_n++] = (int32_t)(a->acc / (float)a->divider * (float)a->gain);
		a->acc = 0;
		a->acc_n = 0;
	}
}

void nesapu_run(nesapu_t *a, int64_t cyc)
{
	while (a->cyc < cyc) {
		// up to the frame timer or cyc, whichever is first: the samples on the way (one every 4 clocks), then the timer
		int64_t end = cyc;
		const int timer = a->frame_next >= 0 && a->frame_next <= cyc;
		if (timer)
			end = a->frame_next;
		const int64_t first = a->cyc + (4 - a->sub);
		if (first <= end) {
			const int64_t n = (end - first) / 4 + 1;
			for (int64_t i = 0; i < n; i++)
				sample(a);
			a->sub = (uint32_t)(end - (first + 4 * (n - 1)));
		} else
			a->sub += (uint32_t)(end - a->cyc);
		a->cyc = end;
		if (timer) {   // frame_timer_cb
			a->frame_next += a->frame_clocks;
			if (a->step_mode == 4 && a->frame_irq_enabled) {
				a->frame_irq_occurred = 1;
				set_irq(a, 1);
			}
		}
	}
}

void nesapu_write(nesapu_t *a, int64_t cyc, int offset, uint8_t value)
{
	nesapu_run(a, cyc);
	const int chan = BIT(offset, 2);
	switch (offset) {
	case 0x00: case 0x04: a->squ[chan].regs[0] = value; break;
	case 0x01: case 0x05: a->squ[chan].regs[1] = value; break;
	case 0x02: case 0x06:
		a->squ[chan].regs[2] = value;
		if (a->squ[chan].enabled)
			a->squ[chan].freq = ((((a->squ[chan].regs[3] & 7) << 8) + value) + 1) << 16;
		break;
	case 0x03: case 0x07:
		a->squ[chan].regs[3] = value;
		if (a->squ[chan].enabled) {
			a->squ[chan].vbl_length = a->vbl_times[value >> 3];
			a->squ[chan].env_vol = 0;
			a->squ[chan].freq = ((((value & 7) << 8) + a->squ[chan].regs[2]) + 1) << 16;
		}
		break;
	case 0x08:
		a->tri.regs[0] = value;
		if (a->tri.enabled && !a->tri.counter_started)
			a->tri.linear_length = a->sync_times2[value & 0x7f];
		break;
	case 0x09: a->tri.regs[1] = value; break;
	case 0x0a: a->tri.regs[2] = value; break;
	case 0x0b:
		a->tri.regs[3] = value;
		a->tri.write_latency = (a->samps_per_sync + 239) / 240;
		if (a->tri.enabled) {
			a->tri.counter_started = 0;
			a->tri.vbl_length = a->vbl_times[value >> 3];
			a->tri.linear_length = a->sync_times2[a->tri.regs[0] & 0x7f];
			a->tri.linear_reload = 1;
		}
		break;
	case 0x0c: a->noi.regs[0] = value; break;
	case 0x0d: a->noi.regs[1] = value; break;
	case 0x0e: a->noi.regs[2] = value; break;
	case 0x0f:
		a->noi.regs[3] = value;
		if (a->noi.enabled) {
			a->noi.vbl_length = a->vbl_times[value >> 3];
			a->noi.env_vol = 0;
		}
		break;
	case 0x10:
		a->dpcm.regs[0] = value;
		if (!(value & 0x80)) {
			a->dpcm.irq_occurred = 0;
			if (!a->frame_irq_occurred)
				set_irq(a, 0);
		}
		break;
	case 0x11:
		a->dpcm.regs[1] = value & 0x7f;
		a->dpcm.vol = a->dpcm.regs[1];
		break;
	case 0x12: a->dpcm.regs[2] = value; break;
	case 0x13: a->dpcm.regs[3] = value; break;
	case 0x17:
		a->step_mode = (value & 0x80) ? 5 : 4;
		a->frame_irq_enabled = !BIT(value, 6);
		if (a->frame_irq_enabled)
			a->frame_next = a->cyc + a->frame_clocks;   // (m_frame_timer->adjust(period, 0, period))
		else {
			a->frame_irq_occurred = 0;
			if (!a->dpcm.irq_occurred)
				set_irq(a, 0);
			a->frame_next = -1;
		}
		break;
	case 0x15:
		a->squ[0].enabled = value & 1;
		if (!a->squ[0].enabled) a->squ[0].vbl_length = 0;
		a->squ[1].enabled = (value >> 1) & 1;
		if (!a->squ[1].enabled) a->squ[1].vbl_length = 0;
		if (value & 0x04)
			a->tri.enabled = 1;
		else {
			a->tri.enabled = 0;
			a->tri.vbl_length = 0;
			a->tri.linear_length = 0;
			a->tri.counter_started = 0;
			a->tri.write_latency = 0;
		}
		a->noi.enabled = (value >> 3) & 1;
		if (!a->noi.enabled) a->noi.vbl_length = 0;
		if (value & 0x10) {
			if (!a->dpcm.enabled) {
				a->dpcm.enabled = 1;
				dpcm_reset(&a->dpcm);
			}
		} else
			a->dpcm.enabled = 0;
		a->dpcm.irq_occurred = 0;
		if (!a->frame_irq_occurred)
			set_irq(a, 0);
		break;
	default:
		break;
	}
}

uint8_t nesapu_status_r(nesapu_t *a, int64_t cyc)
{
	nesapu_run(a, cyc);
	uint8_t r = 0;
	if (a->squ[0].vbl_length > 0) r |= 0x01;
	if (a->squ[1].vbl_length > 0) r |= 0x02;
	if (a->tri.vbl_length > 0) r |= 0x04;
	if (a->noi.vbl_length > 0) r |= 0x08;
	if (a->dpcm.enabled) r |= 0x10;
	if (a->frame_irq_occurred) r |= 0x40;
	if (a->dpcm.irq_occurred) r |= 0x80;
	a->frame_irq_occurred = 0;
	if (!a->dpcm.irq_occurred)
		set_irq(a, 0);
	return r;
}

void nesapu_reset(nesapu_t *a, int64_t cyc)
{
	a->cyc = cyc;
	nesapu_write(a, cyc, 0x15, 0x00);
	a->tri.adder = 0;
	if (a->frame_irq_enabled)
		a->frame_next = cyc + a->frame_clocks;
}
