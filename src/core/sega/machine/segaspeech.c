/*  Sega G-80 speech board (segaspeech.h). Ported from MAME 0.289 src/mame/sega/segaspeech.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "segaspeech.h"

#include <string.h>

static int32_t cpu_now(const segaspeech_t *s) { return s->slice_start + (s->slice_req - s->cpu.icount); }

// the SP0250's samples up to the board's time t (MAME's stream update: the 10 kHz DRQ timer, a FIFO write)
static void sp_sync(segaspeech_t *s, int32_t t)
{
	int32_t target = (int32_t)((int64_t)t * SPEECH_RATE / SPEECH_CPU_HZ);
	if (target > SPEECH_MAX_FRAME)
		target = SPEECH_MAX_FRAME;
	while (s->nsamp < target) {
		const int v = sp0250_next(&s->sp);
		s->out[s->nsamp] = (int16_t)(s->gain_speech ? v * 256 : 0);
		s->ext_on[s->nsamp] = s->gain_ext;
		s->nsamp++;
	}
	s->drq = (uint8_t)sp0250_drq(&s->sp);
}

static uint8_t c_port_r(void *user, int port)
{
	segaspeech_t *s = (segaspeech_t *)user;
	return port == 1 ? (uint8_t)(s->latch & 0x7f) : 0xff;
}
static void c_port_w(void *user, int port, uint8_t v)
{
	segaspeech_t *s = (segaspeech_t *)user;
	if (port == 1) {
		if (!(v & 0x80))
			s->t0 = 0;
	} else
		s->p2 = v;
}
static int c_test_r(void *user, int t)
{
	segaspeech_t *s = (segaspeech_t *)user;
	if (t == 0)
		return s->t0;
	sp_sync(s, cpu_now(s));   // (the 10 kHz timer's updates up to now)
	return s->drq;   // (MAME's m_drq: as the SP0250's DRQ callbacks left it)
}
static uint8_t c_ext_r(void *user, uint8_t a)
{
	segaspeech_t *s = (segaspeech_t *)user;
	return s->data[0x100 * (s->p2 & 0x3f) + a];
}
static void c_ext_w(void *user, uint8_t a, uint8_t v)
{
	segaspeech_t *s = (segaspeech_t *)user;
	(void)a;
	sp_sync(s, cpu_now(s));
	sp0250_write(&s->sp, v);
	s->drq = (uint8_t)sp0250_drq(&s->sp);
}

static void cpu_config(segaspeech_t *s)
{
	s->cpu.rom_mask = 0x7ff;   // (0x0000-0x07ff mirrored at 0x0800)
	s->cpu.userdata = s;
	s->cpu.port_r = c_port_r;
	s->cpu.port_w = c_port_w;
	s->cpu.test_r = c_test_r;
	s->cpu.ext_r = c_ext_r;
	s->cpu.ext_w = c_ext_w;
}

void segaspeech_init(segaspeech_t *s, const uint8_t *rom, const uint8_t *data)
{
	memset(s, 0, sizeof(*s));
	mcs48_init(&s->cpu, MCS48_I8035);
	s->cpu.rom = rom;
	s->data = data;
	cpu_config(s);
}

void segaspeech_restore(segaspeech_t *s)
{
	cpu_config(s);
}

void segaspeech_reset(segaspeech_t *s)
{
	memset(&s->state_begin, 0, sizeof(*s) - SEGASPEECH_STATE_OFFSET);
	sp0250_init(&s->sp);
	s->drq = 1;   // (asserted at start)
	s->gain_speech = s->gain_ext = 1;
	mcs48_reset(&s->cpu);   // (the INT line clear until the first latch write)
}

static void queue(segaspeech_t *s, int32_t cyc, uint8_t type, uint8_t v)
{
	if (s->nev >= SPEECH_MAX_EV)
		segaspeech_frame(s, -1);   // (a full queue: run up to here)
	s->ev[s->nev].cyc = cyc;
	s->ev[s->nev].type = type;
	s->ev[s->nev].v = v;
	s->nev++;
}
void segaspeech_data_w(segaspeech_t *s, int32_t cyc, uint8_t data) { queue(s, cyc, 0, data); }
void segaspeech_control_w(segaspeech_t *s, int32_t cyc, uint8_t data) { queue(s, cyc, 1, data); }

static void run_to(segaspeech_t *s, int32_t t)
{
	while (s->cyc < t) {
		s->slice_start = s->cyc;
		s->slice_req = t - s->cyc;
		const int ran = mcs48_execute(&s->cpu, s->slice_req);
		s->cyc += ran;
		s->slice_start = s->cyc;
		s->slice_req = s->cpu.icount = 0;
	}
}

void segaspeech_frame(segaspeech_t *s, int32_t frame_cyc)
{
	for (int i = 0; i < s->nev; i++) {
		run_to(s, s->ev[i].cyc);
		const uint8_t v = s->ev[i].v;
		if (s->ev[i].type == 0) {   // (delayed_speech_w)
			const uint8_t old = s->latch;
			s->latch = v;
			mcs48_set_irq(&s->cpu, (v & 0x80) ? 0 : 1);
			if (!(old & 0x80) && (v & 0x80))
				s->t0 = 1;
		} else {   // (control_w: bit 3 the speech, bit 5 the external input)
			sp_sync(s, s->ev[i].cyc);
			s->gain_speech = (v >> 3) & 1;
			s->gain_ext = (v >> 5) & 1;
		}
	}
	s->nev = 0;
	if (frame_cyc < 0)
		return;
	run_to(s, frame_cyc);
	sp_sync(s, frame_cyc);
	s->cyc -= frame_cyc;   // (the caller takes out / ext_on and zeroes nsamp)
}
