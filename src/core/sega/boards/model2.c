/*  Sega Model 2A-CRX: i960KB, the TGP (MB86234) as the coprocessor, the 68000 + SCSP sound board, the 315-5881 security
    chip. Ported from MAME src/mame/sega/model2.cpp, segam1audio / 315_5649.cpp and src/devices/machine/i8251.cpp,
    gen_fifo.cpp (BSD-3-Clause, copyright-holders: R. Belmont, Olivier Galibert, ElSemi, Angelo Salese).

    Time is counted in i960 cycles (25 MHz) since the reset: 656 x 424 dots at 16 MHz are 1025 cycles a line, 434600 a
    frame. The coprocessor runs when it is needed: to give the i960 a value it waits for, to make room in its input, and
    up to the i960's time at the end of each slice. The sound board only meets the i960 through a serial line, so it runs
    behind it, a line at a time.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_prof.h"
#include "../../rbx_core.h"
#include "../../cheat_cpu.h"
#include "../../cpu/i960/i960.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/mb86233/mb86233.h"
#include "../../machine/eeprom93c46.h"
#include "../../sound/scsp.h"
#include "../stv/sega5838.h"
#include "../stv/sega5881.h"
#include "../video/model2_v.h"
#include "../video/model2_gpu.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_CYCLES 1025
#define VTOTAL 424
#define FRAME_CYCLES (LINE_CYCLES * VTOTAL)
#define FRAME_MHZ 57524           // 25 MHz / 434600
#define AUDIO_RATE 44100
#define BYTE_CYCLES 8000          // a byte on the sound board's serial line: 10 bits at 31250 baud
#define NEVER INT64_MAX
#define FIFO_MASK 1023            // (the chips' are 8 deep: the rest is room for what a waiting side has under way)
#define FIFO_DEPTH 8

enum { EV_INTENA, EV_TIMER0, EV_TIMER1, EV_TIMER2, EV_TIMER3, EV_TX, EV_RX, EV_COUNT };
enum { ST_TXRDY = 1, ST_RXRDY = 2, ST_TXEMPTY = 4, ST_OVERRUN = 0x10 };

typedef struct { uint32_t d[FIFO_MASK + 1]; uint32_t rd, wr; } fifo;
static inline uint32_t fifo_count(const fifo *f) { return f->wr - f->rd; }
static inline uint32_t fifo_pop(fifo *f) { return f->d[f->rd++ & FIFO_MASK]; }
static inline void fifo_push(fifo *f, uint32_t v)
{
	if (fifo_count(f) <= FIFO_MASK)
		f->d[f->wr++ & FIFO_MASK] = v;
}

static struct m2_t {
	uint32_t ram[0x10000], workram[0x40000], bufferram[0x8000], ram2[16];
	uint32_t backup[0x1000], crypt[0x4000];
	uint16_t sndram[0x40000];
	uint8_t comm[0x4000];
	uint8_t comm_cn, comm_fg, comm_zfg;
	int64_t now;                  // the start of the slice under way
	int64_t ev[EV_COUNT];
	int64_t frame_start;
	int64_t tgp_t;                // the coprocessor's time in half cycles (a clock of its own is 3)
	int64_t snd_t;                // the sound 68000's cycles
	int64_t snd_smp;              // samples made
	uint32_t intreq, intena, intena_next;
	uint32_t timerval[4], timerorig[4];
	uint8_t timerrun[4];
	uint32_t coproctl, coprocnt, geoctl, geocnt, geo_wr, geo_rd;
	uint32_t videocontrol, frame, framenum;
	int32_t render_mode, render_test, render_unk;
	int32_t tgp_on;
	fifo in, out;
	uint32_t tgp_bank, sincos, atan[4], inv, isqrt;
	uint8_t io_port[8], io_dir, io_mode, io_an, ctrlmode;
	uint8_t uart_cmd, uart_mode, uart_status, uart_expect_mode, uart_tx, uart_shift, uart_busy, uart_rx;
	uint8_t midi_q[64];           // bytes from the sound board on their way
	int64_t midi_t[64];
	uint32_t midi_rd, midi_wr;
	uint32_t crypt_first;
	eeprom93c46_t eeprom;
	uint32_t state_end;
} *M;

static uint32_t *s_rom, *s_data, *s_tables, *s_copro_data;
static uint32_t s_copro_mask;
static int64_t s_slice_end;       // of the slice under way
static int s_tgp_want;            // the coprocessor stops at its next output / input taken
static int s_tgp_waits;           // it stopped for an empty input
static int16_t *s_abuf[2];         // the sound of a frame (its number & 1) and its samples
static int s_an[2], s_acap;
static int s_port[4];
static int s_slider, s_adc[8], s_guns[4], s_gears, s_walk[5];   // (the ports only some games have: -1 for the others)
static char s_nv_path[512];
static uint32_t *s_nv_last;
static unsigned s_nv_tick;

// (profiling: the frontend's sampler)
enum { M2_PA_I960 = RBX_PA_DRV, M2_PA_TGP, M2_PA_SOUND, M2_PA_GEO, M2_PA_CAPTURE, M2_PA_N };
static const char *const s_pa_names[M2_PA_N - RBX_PA_DRV] = { "i960", "tgp", "sound", "geo", "capture" };

static inline int64_t main_now(void) { return M->now + i960_elapsed(); }

// an event at time t: the slice under way ends there
static void ev_set(int e, int64_t t)
{
	M->ev[e] = t;
	if (t < s_slice_end) {
		const int64_t left = t - main_now();
		s_slice_end = t;
		i960_end_slice(left > 0 ? (int)left : 0);
	}
}

static void irq_update(void)
{
	i960_set_line(0, (M->intreq & 0x001) != 0);
	i960_set_line(1, (M->intreq & 0x002) != 0);
	i960_set_line(2, (M->intreq & 0x3fc) != 0);
	i960_set_line(3, (M->intreq & 0xc00) != 0);
}

// ---- the coprocessor ----
static uint32_t tgp_rf_r(uint32_t n)
{
	if (n != 1)
		return 0;
	if (!fifo_count(&M->in)) {
		s_tgp_waits = 1;
		mb86233_stall();
		return 0;
	}
	if (s_tgp_want == 2)
		mb86233_end_slice();
	return fifo_pop(&M->in);
}

static void tgp_rf_w(uint32_t n, uint32_t v)
{
	if (n == 2) {
		fifo_push(&M->out, v);
		if (s_tgp_want == 1 || fifo_count(&M->out) > FIFO_DEPTH)
			mb86233_end_slice();
	} else if (n == 3)
		M->tgp_bank = v;
}

static uint32_t tgp_io_r(uint32_t a)
{
	a &= 0xffff;
	if (M->tgp_bank & 0xc00000) {
		const uint32_t adr = (M->tgp_bank & 0xff0000) | a;
		if (adr & 0x800000)
			return s_copro_data ? s_copro_data[adr & s_copro_mask] : 0;
		return M->bufferram[adr & 0x7fff];
	}
	switch (a) {
	case 0x20: case 0x21: case 0x22: case 0x23: {
		const uint32_t ang = M->sincos + (a & 3) * 0x4000;
		uint32_t ix = ang & 0x3fff;
		if (ang & 0x4000)
			ix = ix ? 0x4000 - ix : 0x3fff;
		return s_tables[ix] ^ ((ang & 0x8000) << 16);
	}
	case 0x24: case 0x25: case 0x26: case 0x27: {
		const uint8_t ie = (uint8_t)(0x88 - (M->atan[3] >> 23));
		const int s0 = M->atan[0] >> 31, s1 = M->atan[1] >> 31;
		const int s2 = (M->atan[0] & 0x7fffffff) <= (M->atan[1] & 0x7fffffff);
		uint32_t ix = ie <= 0x17 ? ((M->atan[3] & 0x7fffff) | 0x800000) >> ie : 0;
		if (ix == 0x4000)
			ix = 0x3fff;
		uint32_t r = s_tables[ix | 0x4000];
		if (s0 ^ s1 ^ s2)
			r >>= 16;
		if (s2)
			r += 0x4000;
		if ((s0 && !s2) || (s1 && s2))
			r += 0x8000;
		return r & 0xffff;
	}
	case 0x28: case 0x29: {
		const uint32_t r = s_tables[((M->inv >> 9) & 0x3ffe) | (a & 1) | 0x8000];
		const uint8_t exp = (uint8_t)((r >> 23) + (0x7f - ((M->inv >> 23) & 0xff)));
		return (r & 0x007fffff) | (uint32_t)exp << 23 | (a & 1 ? M->inv & 0x80000000 : 0);
	}
	case 0x2a: case 0x2b: {
		const uint32_t r = s_tables[(0x2000 ^ (((M->isqrt >> 10) & 0x3ffe) | (a & 1))) | 0xc000];
		const uint8_t exp = (uint8_t)((r >> 23) + (0x3f - ((M->isqrt >> 24) & 0x7f)));
		const uint32_t v = (r & 0x807fffff) | (uint32_t)exp << 23;
		return a & 1 ? v : v & 0x7fffffff;
	}
	}
	return 0;
}

static void tgp_io_w(uint32_t a, uint32_t v)
{
	a &= 0xffff;
	if (M->tgp_bank & 0xc00000) {
		const uint32_t adr = (M->tgp_bank & 0xff0000) | a;
		if (adr & 0x400000)
			M->bufferram[adr & 0x7fff] = v;
		return;
	}
	if (a >= 0x20 && a < 0x24)
		M->sincos = v;
	else if (a >= 0x24 && a < 0x28) {
		M->atan[a & 3] = v;
		mb86233.gpio0 = (M->atan[0] & 0x7fffffff) <= (M->atan[1] & 0x7fffffff);
	} else if (a == 0x28 || a == 0x29)
		M->inv = v;
	else if (a == 0x2a || a == 0x2b)
		M->isqrt = v;
}

// the coprocessor up to the i960's time t. want: 1 = until it gives a value, 2 = until it takes one; returns the time
// it did (or t)
static int64_t tgp_run(int64_t t, int want)
{
	const uint32_t rd0 = M->in.rd;
	while (M->tgp_t < t * 2) {
		if (!M->tgp_on || fifo_count(&M->out) > FIFO_DEPTH) {   // halted
			M->tgp_t = t * 2;
			break;
		}
		int64_t n = (t * 2 - M->tgp_t + 2) / 3;
		if (n > 1000000)
			n = 1000000;
		s_tgp_want = want;
		s_tgp_waits = 0;
		const unsigned pa = rbx_prof_enter(M2_PA_TGP);
		M->tgp_t += (int64_t)mb86233_run((int)n) * 3;
		rbx_prof_leave(pa);
		s_tgp_want = 0;
		if ((want == 1 && fifo_count(&M->out)) || (want == 2 && M->in.rd != rd0))
			return (M->tgp_t + 1) / 2;
		if (s_tgp_waits) {   // idle until something comes
			if (M->tgp_t < t * 2)
				M->tgp_t = t * 2;
			break;
		}
	}
	return t;
}

static void copro_push(uint32_t v)
{
	const int64_t now = main_now();
	if (fifo_count(&M->in) >= FIFO_DEPTH) {   // full: the i960 waits
		tgp_run(now, 0);
		if (fifo_count(&M->in) >= FIFO_DEPTH && i960.icount > 0) {
			const int64_t t = tgp_run(now + i960.icount, 2);
			if (t > now)
				i960_eat((int)(t - now));
		}
	} else if (!fifo_count(&M->in))   // (it may be waiting for this one: up to now without it)
		tgp_run(now, 0);
	fifo_push(&M->in, v);
}

static uint32_t copro_pop(void)
{
	const int64_t now = main_now();
	if (!fifo_count(&M->out)) {
		tgp_run(now, 0);
		if (!fifo_count(&M->out)) {
			const int left = i960.icount;
			const int64_t t = left > 0 ? tgp_run(now + left, 1) : now;
			if (!fifo_count(&M->out)) {   // not in this slice: the instruction again in the next
				i960_eat(left > 0 ? left : 0);
				i960_stall();
				return 0;
			}
			if (t > now)
				i960_eat((int)(t - now));
		}
	} else if (fifo_count(&M->out) > FIFO_DEPTH)   // (halted by this: it goes on from here)
		tgp_run(now, 0);
	return fifo_pop(&M->out);
}

static void copro_ctl_w(uint32_t v, uint32_t mask)
{
	if ((v ^ M->coproctl) == 0x80000000) {
		tgp_run(main_now(), 0);
		if (v & 0x80000000) {
			M->coprocnt = 0;
			M->tgp_on = 0;
		} else {
			M->tgp_on = 1;
			mb86233_reset();
		}
	}
	M->coproctl = (M->coproctl & ~mask) | (v & mask);
}

// ---- the serial line to the sound board (i8251) ----
static void sound_ready(void)
{
	const int tx = (M->uart_status & ST_TXRDY) && (M->uart_cmd & 1), rx = M->uart_status & ST_RXRDY;
	if ((tx || rx) && (M->intena & 0x400)) {
		M->intreq |= 0x400;
		irq_update();
	}
}

static void uart_start(int64_t t)   // a byte from the holding register to the line
{
	if (M->uart_busy || (M->uart_status & ST_TXRDY) || !(M->uart_cmd & 1))
		return;
	M->uart_shift = M->uart_tx;
	M->uart_busy = 1;
	M->uart_status = (uint8_t)((M->uart_status & ~ST_TXEMPTY) | ST_TXRDY);
	ev_set(EV_TX, t + BYTE_CYCLES);
	sound_ready();
}

static void uart_reset(void)
{
	M->uart_status = ST_TXRDY | ST_TXEMPTY;
	M->uart_cmd = 0;
	M->uart_mode = 0;
	M->uart_expect_mode = 1;
	M->uart_busy = 0;
	M->ev[EV_TX] = NEVER;
}

static void uart_w(int ctl, uint8_t v)
{
	if (!ctl) {
		M->uart_tx = v;
		M->uart_status &= (uint8_t)~ST_TXRDY;
		uart_start(main_now());
	} else if (M->uart_expect_mode) {
		M->uart_mode = v;
		M->uart_expect_mode = 0;
	} else if (v & 0x40)   // internal reset
		uart_reset();
	else {
		M->uart_cmd = v;
		if (v & 0x10)
			M->uart_status &= (uint8_t)~0x38;
		uart_start(main_now());
		sound_ready();
	}
}

static uint8_t uart_r(int ctl)
{
	if (ctl)
		return M->uart_status;
	M->uart_status &= (uint8_t)~ST_RXRDY;
	return M->uart_rx;
}

// ---- the sound board ----
static uint8_t *s_68k_rom, *s_samples;
static uint32_t s_ends_done;
static int s_snd_run;             // the 68000 is running

static int64_t snd_now(void) { return M->snd_t + (s_snd_run ? m68k_cycles_run() : 0); }

static void snd_render(int64_t t)
{
	const int64_t want = t / SCSP_SAMPLE_CYCLES;
	int n = (int)(want - M->snd_smp);
	if (n <= 0)
		return;
	const int b = s_ends_done & 1;
	if (s_an[b] + n > s_acap)
		n = s_acap - s_an[b];
	if (n > 0) {
		ymf292_render(s_abuf[b] + s_an[b] * 2, n);
		s_an[b] += n;
	}
	M->snd_smp = want;
}

static void snd_touch(uint32_t a, int write)   // the chip up to now, as far as the access needs it
{
	if (!ymf292_needs_render(a, write))
		return;
	const int64_t t = snd_now();
	if ((a & 0xffe) == 0x408) {
		const int n = (int)(t / SCSP_SAMPLE_CYCLES - M->snd_smp);
		if (n <= 0 || (n <= s_acap - s_an[s_ends_done & 1] && ymf292_monitor(n)))
			return;
	}
	snd_render(t);
}

static uint16_t snd_read16(uint32_t a)
{
	if ((a & 0xfff000) == 0x100000) {
		snd_touch(a, 0);
		return ymf292_read(a & 0xffe);
	}
	return 0xffff;
}
static uint8_t snd_read8(uint32_t a) { return (uint8_t)(snd_read16(a & ~1u) >> (a & 1 ? 0 : 8)); }
static void snd_write16(uint32_t a, uint16_t v)
{
	if ((a & 0xfff000) == 0x100000) {
		snd_touch(a, 1);
		ymf292_write(a & 0xffe, v, 0xffff);
	}
}
static void snd_write8(uint32_t a, uint8_t v)
{
	if ((a & 0xfff000) == 0x100000) {
		snd_touch(a, 1);
		ymf292_write(a & 0xffe, (uint16_t)(v << 8 | v), a & 1 ? 0x00ff : 0xff00);
	}
}

static void snd_irq(int level, int state)
{
	if (level)
		m68k_bus_set_line(level, state);
}
static void snd_timer(void)
{
	if (s_snd_run && ymf292_next_timer() < M->snd_t + m68k_cycles_run() + m68k_cycles_remaining())
		m68k_end_timeslice();
}
// The sound board runs on a worker, the same steps in the same order as beside the i960: "up to this time" and "this
// byte arrives" go into a ring, given to it a part of the frame at a time (a long frame's sound is then nearly done when
// that ends, the short one behind it does not wait). The frame's end is taken in a frame later, its sound and what the
// board sent back (the games of the board send to it and do not wait for an answer), whatever the threads do
#define SQ_MAX 1024               // (a power of two)
#define SO_MAX 64
#define SQ_RUN (-1)               // run up to t
#define SQ_PART (-2)              // run up to the last timer before t: the 68000 stops there anyway, so its slices stay
                                  // the same however the frame is parted
#define SQ_END (-3)               // likewise, the frame's last
static struct { int64_t t; int32_t midi; } s_sq[SQ_MAX];   // midi: the byte, or SQ_*
static uint32_t s_sq_w, s_sq_pub, s_sq_r;   // entries written, given to the worker, done by it
static uint32_t s_ends;                     // the frames' ends given (s_ends_done: done)
static struct { int64_t t; uint8_t v; } s_so[2][SO_MAX];   // by the frame's number, as s_abuf
static int s_so_n[2];

static void snd_midi_out(uint8_t v)   // a byte to the i960, there when it has gone over the line
{
	const int b = s_ends_done & 1, n = s_so_n[b];
	if (n < SO_MAX) {
		s_so[b][n].v = v;
		s_so[b][n].t = snd_now() * 15625 / 7056 + BYTE_CYCLES;
		s_so_n[b] = n + 1;
	}
}

static void snd_run(int64_t main_t, int part)   // the sound board up to the i960's time (SQ_PART: or a timer before it)
{
	const int64_t end = main_t * 7056 / 15625;   // 11.2896 MHz
	while (M->snd_t < end) {
		int64_t to = ymf292_next_timer();
		if (to > end) {
			if (part)
				break;
			to = end;
		}
		if (to > M->snd_t) {
			s_snd_run = 1;
			const int n = m68k_execute((int)(to - M->snd_t));
			s_snd_run = 0;
			M->snd_t += n;
		}
		ymf292_run_timers(M->snd_t);
	}
}

static uint32_t s_snd_us[2], s_snd_max;   // (logged: the worker's time, all and of the frame under way)
static void snd_job(void)
{
	uint64_t t0 = rbx_clock_us();
	while (s_sq_r != __atomic_load_n(&s_sq_pub, __ATOMIC_ACQUIRE)) {
		const int64_t t = s_sq[s_sq_r & (SQ_MAX - 1)].t;
		const int32_t m = s_sq[s_sq_r & (SQ_MAX - 1)].midi;
		if (m >= 0)
			ymf292_midi_in((uint8_t)m);
		else if (m == SQ_RUN)
			snd_run(t, 0);
		else {
			if (m == SQ_PART)
				snd_run(t, 1);
			snd_render(M->snd_t);
			if (m == SQ_END) {
				const uint64_t t1 = rbx_clock_us();
				const uint32_t us = s_snd_us[1] + (uint32_t)(t1 - t0);
				t0 = t1;
				s_snd_us[0] += us;
				s_snd_us[1] = 0;
				if (us > s_snd_max)
					s_snd_max = us;
				__atomic_store_n(&s_ends_done, s_ends_done + 1, __ATOMIC_RELEASE);
				if (!(s_ends_done % 60)) {
					rbx_log("m2: sound %.2f ms a frame (max %.1f)", s_snd_us[0] / 60e3, s_snd_max / 1e3);
					s_snd_us[0] = s_snd_max = 0;
				}
			}
		}
		__atomic_store_n(&s_sq_r, s_sq_r + 1, __ATOMIC_RELEASE);
	}
	s_snd_us[1] += (uint32_t)(rbx_clock_us() - t0);
}
static void snd_add(int64_t t, int midi)
{
	if (s_sq_w - __atomic_load_n(&s_sq_r, __ATOMIC_ACQUIRE) == SQ_MAX) {   // (full)
		__atomic_store_n(&s_sq_pub, s_sq_w, __ATOMIC_RELEASE);
		rbx_aux_sync();
	}
	s_sq[s_sq_w & (SQ_MAX - 1)].t = t;
	s_sq[s_sq_w++ & (SQ_MAX - 1)].midi = midi;
}
static void snd_put(int64_t t, int midi)
{
	const uint32_t last = (s_sq_w - 1) & (SQ_MAX - 1);
	if (midi == SQ_RUN && s_sq_w != s_sq_pub && s_sq[last].midi == SQ_RUN)   // (on from the time before)
		s_sq[last].t = t;
	else
		snd_add(t, midi);
}
static void snd_part(int what)
{
	const uint32_t last = (s_sq_w - 1) & (SQ_MAX - 1);
	const int run = what == SQ_PART && s_sq_w != s_sq_pub && s_sq[last].midi == SQ_RUN;
	const int64_t t = M->now;
	if (run) {
		s_sq[last].t = t;
		s_sq[last].midi = SQ_PART;
	} else
		snd_add(t, what);
	__atomic_store_n(&s_sq_pub, s_sq_w, __ATOMIC_RELEASE);
	rbx_aux_kick();
	if (run)
		snd_add(t, SQ_RUN);   // (what follows comes at t: the run goes on from here)
}
static void snd_take(void)   // the frame before is done: its sound, what it sent
{
	const int b = (s_ends - 1) & 1;
	if (__atomic_load_n(&s_ends_done, __ATOMIC_ACQUIRE) != s_ends)
		for (int i = 0; __atomic_load_n(&s_ends_done, __ATOMIC_ACQUIRE) != s_ends; i++) {
			if (i >= 6000)
				rbx_aux_sync();   // (the worker is gone)
			else if (i >= 4000)
				rbx_wait();       // (not rbx_aux_sync: that waits for this frame's parts as well)
		}
	for (int k = 0; k < s_so_n[b]; k++) {
		if (M->midi_wr - M->midi_rd >= 64)
			break;
		const uint32_t i = M->midi_wr++ & 63;
		M->midi_q[i] = s_so[b][k].v;
		M->midi_t[i] = s_so[b][k].t;
		if (M->ev[EV_RX] == NEVER)
			M->ev[EV_RX] = M->midi_t[i];
	}
	s_so_n[b] = 0;
	for (int i = 0; i < s_an[b]; i++)
		rbx_audio_put_stereo(s_abuf[b][i * 2], s_abuf[b][i * 2 + 1]);
	s_an[b] = 0;
}
static void snd_clear(void)   // (the worker idle)
{
	s_sq_w = s_sq_pub = s_sq_r = s_ends = s_ends_done = 0;
	s_so_n[0] = s_so_n[1] = s_an[0] = s_an[1] = 0;
}

// ---- I/O (315-5649) ----
static uint8_t port8(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
#define IO_AUX (M->io_port[7])   // (no such port: the light guns' register or the gear)

// the light guns' board on the serial line: 0-7 the aims' bytes (Y1, X1, Y2, X2), past them who aims off the screen
static uint8_t gun_r(void)
{
	static const uint16_t lim[4][2] = { { 36, 425 }, { 137, 630 }, { 36, 425 }, { 134, 627 } };
	if (IO_AUX < 8)
		return (uint8_t)((rbx_port_read(s_guns[IO_AUX >> 1]) & 0x3ff) >> ((IO_AUX & 1) * 8));
	uint8_t v = 0xfc;
	for (int i = 0; i < 4; i++) {
		const int a = (int)(rbx_port_read(s_guns[i]) & 0x3ff), b = (int)((lim[i][1] - lim[i][0]) * 0.05f);
		if (a <= lim[i][0] + b || a >= lim[i][1] - b)
			v |= 1 << (i >> 1);
	}
	return v;
}

// the shift lever keeps its place
static uint8_t gear_r(void)
{
	static const uint8_t val[5] = { 0, 2, 1, 6, 5 };
	const uint32_t in = rbx_port_read(s_gears);
	for (int i = 0; i < 5; i++)
		if (in >> i & 1) {
			IO_AUX = (uint8_t)i;
			break;
		}
	return val[IO_AUX > 4 ? 0 : IO_AUX];
}

static uint8_t io_read(int r)
{
	if (r < 7) {
		if (!((M->io_dir >> r) & 1))
			return M->io_port[r];
		switch (r) {
		case 1: {
			uint8_t in = (uint8_t)rbx_port_read(s_port[0]);
			if (s_walk[0] >= 0)   // (start 1 / 2 or 3 / 4)
				in = (uint8_t)((in | 0x30) & ~((rbx_port_read(s_walk[0]) >> (M->io_port[5] >> 7) * 2 & 3) << 4));
			// Manx TT waits for good for the bike's slider at the start: into the test menu and out of it, as MAME's
			// notes do by hand
			if (s_slider && ((M->frame >= 200 && M->frame < 210) || (M->frame >= 300 && M->frame < 310)))
				in &= (uint8_t)~0x04;
			return M->ctrlmode ? (uint8_t)(0xd0 | (eeprom_do(&M->eeprom) ? 0x20 : 0) | (in & 0x0f)) : in;
		}
		case 2: case 3:
			if (s_walk[0] >= 0)   // (players 1 / 2 or 3 / 4)
				return port8(s_walk[1 + (r - 2) + (M->io_port[5] >> 7) * 2]);
			if (r == 2 && s_gears >= 0)
				return (uint8_t)((port8(s_port[1]) & 0x8f) | gear_r() << 4);
			return port8(s_port[r - 1]);
		case 6: return port8(s_port[3]);
		}
		return 0xff;
	}
	if (r == 0x0d)
		return 0x0c;
	if (r == 0x0c && s_guns[0] >= 0)
		return gun_r();
	if (r == 0x0f) {
		const int p = s_adc[M->io_an];
		M->io_an = (M->io_an + 1) & 7;
		return port8(p);
	}
	return 0xff;
}

static void io_write(int r, uint8_t v)
{
	if (r < 7) {
		M->io_port[r] = v;
		if (r == 0) {
			M->ctrlmode = v & 1;
			eeprom_write_lines(&M->eeprom, (v >> 6) & 1, (v >> 7) & 1, (v >> 5) & 1);
		}
	} else if (r == 8)
		M->io_dir = v;
	else if (r == 0x0a) {
		if (s_guns[0] >= 0)
			IO_AUX = v;
	}
	else if (r == 0x0e)
		M->io_mode = v;
	else if (r == 0x0f)
		M->io_an = v & 7;
}

// ---- the i960's bus ----
static void geo_push(uint32_t v)
{
	M->bufferram[(M->geo_wr >> 2) & 0x7fff] = v;
	M->geo_wr += 4;
}

static void geo_w(uint32_t a, uint32_t v)   // the geometry engine's functions
{
	a &= 0x3fff;
	if (a < 0x1000) {
		const uint32_t func = (a >> 4) & 0x3f;
		if (v & 0x80000000)
			geo_push((v & 0x800fffff) | func << 23);
		else if (!(a & 0xf)) {
			uint32_t r = (v & 0x000fffff) | func << 23;
			if (((a >> 4) & 0xc0) && func == 1)
				r |= ((a >> 10) & 3) << 29;   // eye mode
			geo_push(r);
		}
	} else if (a == 0x1008)
		M->geo_wr = v & 0xfffff;
	else if (a == 0x3008)
		M->geo_rd = v & 0xfffff;
}

static uint32_t timer_r(int n)
{
	if (M->timerrun[n])
		M->timerval[n] = (uint32_t)(M->ev[EV_TIMER0 + n] - main_now());
	return M->timerval[n];
}

#define COMBINE(x) ((x) = ((x) & ~mask) | (v & mask))
#define PUT16(p, v, m) (*(p) = (uint16_t)((*(p) & ~(m)) | ((v) & (m))))

// ---- the 317-0229 (Dead or Alive), on a window of 32 KB ----
// what the chip was given is kept in the 32 KB after the window (no hardware there), to give it again after a state load
typedef struct { uint32_t tree_n, dict_n, dict, source, reads, busy; uint16_t tree[24], words[128]; } prot_log;
#define PROT ((prot_log *)(void *)&M->crypt[0x2000])
static int s_prot;
static uint16_t prot_word(uint32_t addr) { return ((const uint16_t *)M->crypt)[addr & 0x3fff]; }
// the first read after the source's address is only the bus's: the game throws it away
static uint32_t prot_data(void) { return PROT->reads++ ? sega5838_data_r() : 0xffff; }
static uint32_t prot_r(uint32_t o, uint32_t mask)
{
	if (o == 0x7ff8) {
		uint32_t v = 0;
		if (mask & 0xffff0000)
			v |= prot_data() << 16;
		if (mask & 0x0000ffff)
			v |= prot_data();
		return v;
	}
	if (o == 0x400c) {
		PROT->busy = !PROT->busy;
		return PROT->busy ? 0xffff : 0xfff0;
	}
	return o < 0x8000 ? M->crypt[o >> 2] : 0;
}
static void prot_w(uint32_t o, uint32_t v, uint32_t mask)
{
	prot_log *const g = PROT;
	if (o == 0x7ff0) {
		sega5838_source_w(v, mask);
		g->source = (g->source & ~mask) | (v & mask);
		g->reads = 0;
	} else if (o == 0x7ff4 && (mask & 0xffff)) {   // which table the words go to
		sega5838_table_w(0, (uint16_t)v);
		g->dict = (v >> 7) & 1;
		*(g->dict ? &g->dict_n : &g->tree_n) = 0;
	} else if (o == 0x7ff4) {
		sega5838_table_w(1, (uint16_t)(v >> 16));
		if (g->dict && g->dict_n < 128)
			g->words[g->dict_n++] = (uint16_t)(v >> 16);
		else if (!g->dict && g->tree_n < 24)
			g->tree[g->tree_n++] = (uint16_t)(v >> 16);
	}
}
static void prot_loaded(void)
{
	const prot_log *const g = PROT;
	sega5838_init(1, prot_word);
	for (int k = 0; k < 2; k++) {   // (the one written last, last)
		const int dict = k ? (int)g->dict : !g->dict;
		sega5838_table_w(0, dict ? 0x80 : 0);
		for (uint32_t i = 0; i < (dict ? g->dict_n : g->tree_n); i++)
			sega5838_table_w(1, dict ? g->words[i] : g->tree[i]);
	}
	sega5838_source_w(g->source, 0xffffffff);
	for (uint32_t i = 1; i < g->reads; i++)
		sega5838_data_r();
}

static uint32_t bus_read(uint32_t a, uint32_t mask)
{
	switch (a >> 16) {
	case 0x80:
		if ((a & 0xffff) == 0x2008)
			return M->geo_wr;
		if ((a & 0xffff) == 0x3008)
			return M->geo_rd;
		return a & 0x4000 ? 0xffffffff : 0;
	case 0x88:
		return (a & 0xc000) == 0x4000 ? copro_pop() : 0;
	case 0x98:
		switch (a & 0xffff) {
		case 0x00: return M->coproctl;
		case 0x04:
			tgp_run(main_now(), 0);
			return fifo_count(&M->out) ? 0 : 1;
		case 0x0c:
			return (M->render_mode ? (M->framenum & 1) << 2 : (M->framenum & 2) << 1) | (M->videocontrol & 3);
		case 0x30: return 0x48415400;   // "TAH", "AKO", "ZAK", "MTK"
		case 0x34: return 0x4f4b4100;
		case 0x38: return 0x4b415a00;
		case 0x3c: return 0x4b544d00;
		}
		return 0;
	case 0xe0:
		return (a & 0xffff) < 0x38 ? M->ram2[(a & 0x3f) >> 2] : 0;
	case 0xe8:
		return (a & 0xffff) == 0 ? M->intreq : (a & 0xffff) == 4 ? M->intena : 0;
	case 0xf0:
		return (a & 0xffff) < 0x10 ? timer_r((a >> 2) & 3) : 0;
	case 0x180:
		return (a & 0xffff) < 0x4000 ? ((const uint32_t *)m2v->palram)[(a & 0x3fff) >> 2] : 0;
	case 0x181:
		return (a & 0xffff) < 0xc000 ? ((const uint32_t *)m2v->colorxlat)[(a & 0xffff) >> 2] : 0;
	case 0x1a0: case 0x1a1: {
		const uint32_t o = a & 0xffff;
		if (o < 0x4000) {
			uint32_t v;
			memcpy(&v, M->comm + o, 4);
			return v;
		}
		if (o == 0x4000)
			return (M->comm_cn | 0xfeu) | (uint32_t)((M->comm_fg | (~(unsigned)M->comm_zfg << 7) | 0x7e) & 0xff) << 16;
		return 0;
	}
	case 0x1c0: {
		const uint32_t o = a & 0xffff;
		if (o >= 0x20)
			return 0;
		uint32_t v = 0;
		if (mask & 0x000000ff)
			v = io_read((int)(o >> 1));
		if (mask & 0x00ff0000)
			v |= (uint32_t)io_read((int)(o >> 1) + 1) << 16;
		return v;
	}
	case 0x1c8: {
		if (a & 0xffff)
			return 0;
		uint32_t v = 0;
		if (mask & 0x000000ff)
			v = uart_r(0);
		if (mask & 0x00ff0000)
			v |= (uint32_t)uart_r(1) << 16;
		return v;
	}
	case 0x1d0:
		return (a & 0xffff) < 0x4000 ? M->backup[(a & 0x3fff) >> 2] : 0;
	case 0x1d8:   // (Dead or Alive only: a page of memory for the others)
		return prot_r(a & 0xffff, mask);
	case 0x1d9:
		if ((a & 0xffff) == 0x0c && (mask & 0xffff0000)) {
			if (M->crypt_first) {   // (the first word read is a dummy one)
				M->crypt_first = 0;
				return 0;
			}
			const uint16_t v = sega5881_do_decrypt();
			return (uint32_t)(uint16_t)(v >> 8 | v << 8) << 16;
		}
		return 0;
	}
	if (a >= 0x10000000) {
		if (a < 0x10200000)
			return (uint32_t)(M->render_unk << 14 | M->render_mode << 2 | M->render_test);
		if (a >= 0x10400000 && a < 0x10600000) {
			rbx_video_wait_idle();
			return m2v_polygon_count();
		}
		if (a >= 0x12800000 && a < 0x12820000)
			return m2v->lumaram[(a & 0x1ffff) >> 2];
	}
	return 0;
}

static void bus_write(uint32_t a, uint32_t v, uint32_t mask)
{
	const uint32_t o = a & 0xffff;
	switch (a >> 16) {
	case 0x80:
		if (o < 0x4000)
			geo_w(o, v);
		else if (o < 0x8000) {
			if (M->geoctl & 0x80000000)
				M->geocnt++;
			else
				geo_push(v);
		}
		return;
	case 0x88:
		if (o < 0x4000)
			copro_push((v & 0x800fffff) | ((o >> 4) & 0xff) << 23);
		else if (o < 0x8000) {
			if (M->coproctl & 0x80000000) {
				mb86233.program[M->coprocnt++ & 0xfff] = v;
				mb86233_program_changed();
			} else
				copro_push(v);
		}
		return;
	case 0x98:
		if (o == 0)
			copro_ctl_w(v, mask);
		else if (o == 8) {
			if ((v ^ M->geoctl) == 0x80000000 && (v & 0x80000000))
				M->geocnt = 0;
			M->geoctl = v;
		} else if (o == 0xc)
			COMBINE(M->videocontrol);
		return;
	case 0xe0:
		if (o < 0x38)
			COMBINE(M->ram2[o >> 2]);
		return;
	case 0xe8:
		if (o == 0) {
			M->intreq &= v;
			irq_update();
		} else if (o == 4) {
			M->intena_next = (M->intena & ~mask) | (v & mask);
			ev_set(EV_INTENA, main_now() + 2);
		}
		return;
	case 0xf0:
		if (o < 0x10) {
			const int n = (int)(o >> 2);
			COMBINE(M->timerval[n]);
			M->timerorig[n] = M->timerval[n];
			M->timerrun[n] = 1;
			ev_set(EV_TIMER0 + n, main_now() + M->timerorig[n]);
		}
		return;
	case 0x104: case 0x114:
		if (o == 0 && (mask & 0xffff))
			m2v->crtc_x = 84 + (int16_t)v;
		return;
	case 0x106: case 0x116:
		if (o == 0 && (mask & 0xffff))
			m2v->crtc_y = 130 + (int16_t)v;
		return;
	case 0x180:
		if (o < 0x4000) {
			COMBINE(((uint32_t *)m2v->palram)[o >> 2]);
			m2v_dirty |= o < 0x2000 ? M2V_D_PENS : M2V_D_PAL3D;
		}
		return;
	case 0x181:
		if (o < 0xc000) {
			COMBINE(((uint32_t *)m2v->colorxlat)[o >> 2]);
			m2v_dirty |= M2V_D_XLAT;
		} else if (o == 0xc000)
			m2v_zclip(v);
		return;
	case 0x1a0: case 0x1a1:
		if (o < 0x4000) {
			uint32_t x;
			memcpy(&x, M->comm + o, 4);
			COMBINE(x);
			memcpy(M->comm + o, &x, 4);
		} else if (o == 0x4000) {
			if (mask & 0xff)
				M->comm_cn = v & 1;
			if (mask & 0xff0000)
				M->comm_fg = (v >> 16) & 1;
		}
		return;
	case 0x1c0:
		if (o < 0x20) {
			if (mask & 0x000000ff)
				io_write((int)(o >> 1), (uint8_t)v);
			if (mask & 0x00ff0000)
				io_write((int)(o >> 1) + 1, (uint8_t)(v >> 16));
		}
		return;
	case 0x1c8:
		if (o == 0) {
			if (mask & 0x000000ff)
				uart_w(0, (uint8_t)v);
			if (mask & 0x00ff0000)
				uart_w(1, (uint8_t)(v >> 16));
		}
		return;
	case 0x1d0:
		if (o < 0x4000)
			COMBINE(M->backup[o >> 2]);
		return;
	case 0x1d8:
		if (o < 0x8000)
			COMBINE(M->crypt[o >> 2]);
		prot_w(o, v, mask);
		return;
	case 0x1d9:
		if (o == 0x08) {
			if (mask & 0x0000ffff) {
				sega5881_set_addr_low((uint16_t)v);
				M->crypt_first = 1;
			}
			if (mask & 0xffff0000) {
				sega5881_set_addr_high(0);
				M->crypt_first = 1;
			}
		} else if (o == 0x0c && (mask & 0xffff))
			sega5881_set_subkey((uint16_t)v);
		return;
	}
	if (a >= 0x01000000 && a < 0x01200000) {   // the tilemaps (read directly)
		const uint32_t t = a & 0xfffff;
		if (t < 0x20000) {
			COMBINE(((uint32_t *)m2v->tileram)[(t & 0xffff) >> 2]);
			m2v_dirty |= M2V_D_TILE;
		} else if (t >= 0x80000) {
			COMBINE(((uint32_t *)m2v->charram)[(t & 0x7ffff) >> 2]);
			m2v_dirty |= M2V_D_CHAR;
			m2v_char_dirty[(t & 0x7ffff) >> 12] = 1;
		}
		return;
	}
	if (a >= 0x10000000) {
		if (a < 0x10200000) {
			M->render_test = v & 1;
			M->render_mode = (v >> 2) & 1;
			M->render_unk = (v >> 14) & 1;
		} else if (a >= 0x12000000 && a < 0x12800000) {
			const uint32_t sh = (a >> 22) & 1, w = (a & 0x1fffff) >> 2;
			m2v->tex[sh][w] = (uint16_t)v;
			m2v_tex_dirty[sh][w >> M2V_TEX_SHIFT] = 1;
		} else if (a >= 0x12800000 && a < 0x12820000) {
			if (mask & 0xff) {
				m2v->lumaram[(a & 0x1ffff) >> 2] = (uint8_t)v;
				m2v_dirty |= M2V_D_LUMA;
			}
		}
	}
}

// bus_write for what is only memory (and a flag that it changed)
static int bus_store(uint32_t a, int size, int n, const uint32_t *v)
{
	const uint32_t len = (uint32_t)(size * n);
	uint8_t *d;
	if (a >= 0x12000000) {
		if (a & 3)               // (a part of the word: bus_write)
			return 0;
		if (a < 0x12800000) {
			const uint32_t sh = (a >> 22) & 1, w = (a & 0x1fffff) >> 2;
			if (w + (uint32_t)n > 0x80000)
				return 0;
			uint16_t *t = &m2v->tex[sh][w];
			for (int i = 0; i < n; i++)
				t[i] = (uint16_t)v[i];
			m2v_tex_dirty[sh][w >> M2V_TEX_SHIFT] = 1;
			m2v_tex_dirty[sh][(w + (uint32_t)n - 1) >> M2V_TEX_SHIFT] = 1;
			return 1;
		}
		if (a + len > 0x12820000)
			return 0;
		for (int i = 0; i < n; i++)
			m2v->lumaram[((a & 0x1ffff) >> 2) + (uint32_t)i] = (uint8_t)v[i];
		m2v_dirty |= M2V_D_LUMA;
		return 1;
	}
	if (a >= 0x01000000 && a < 0x01200000) {
		const uint32_t t = a & 0xfffff;
		if (t < 0x20000 && (t & 0xffff) + len <= 0x10000) {
			d = (uint8_t *)m2v->tileram + (t & 0xffff);
			m2v_dirty |= M2V_D_TILE;
		} else if (t >= 0x80000 && t + len <= 0x100000) {
			d = (uint8_t *)m2v->charram + (t & 0x7ffff);
			m2v_char_dirty[(t & 0x7ffff) >> 12] = 1;
			m2v_char_dirty[((t & 0x7ffff) + len - 1) >> 12] = 1;
			m2v_dirty |= M2V_D_CHAR;
		} else
			return 0;
	} else if (a >= 0x01800000 && a + len <= 0x01804000) {
		d = (uint8_t *)m2v->palram + (a & 0x3fff);
		m2v_dirty |= (a & 0x3fff) < 0x2000 ? M2V_D_PENS : M2V_D_PAL3D;
		m2v_dirty |= (a & 0x3fff) + len <= 0x2000 ? M2V_D_PENS : M2V_D_PAL3D;
	} else if (a >= 0x01810000 && a + len <= 0x0181c000) {
		d = (uint8_t *)m2v->colorxlat + (a & 0xffff);
		m2v_dirty |= M2V_D_XLAT;
	} else
		return 0;
	if (size == 4)
		memcpy(d, v, len);
	else if (size == 2)
		*(uint16_t *)(void *)d = (uint16_t)*v;
	else
		*d = (uint8_t)*v;
	return 1;
}

// MAME's BURST ranges among the handled ones (the others: a block's words all at one address)
static int bus_burst(uint32_t a)
{
	const uint32_t p = a >> 16, o = a & 0xffff;
	switch (p) {
	case 0x80: return o >= 0x4000;
	case 0x88: return o < 0x4000;
	case 0x98: case 0xe0: case 0xe8: case 0xf0: case 0x104: case 0x106: case 0x114: case 0x116:
	case 0x1c0: case 0x1c8: case 0x1d9:
		return 0;
	case 0x181: return o < 0xc000;
	case 0x1a0: case 0x1a1: return o < 0x4000;
	}
	return a < 0x10000000 || a >= 0x11000000;
}

// (the video control register: the frame's number changes between slices)
static int bus_steady(uint32_t a) { return a == 0x98000c; }

static void map_pages(uint32_t start, uint32_t end, void *mem, int wr)
{
	for (uint32_t p = start >> 16; p <= end >> 16; p++) {
		uint8_t *b = (uint8_t *)mem + ((p << 16) - start);
		i960_bus->rd[p] = b;
		if (wr)
			i960_bus->wr[p] = b;
	}
}

static uint8_t cheat_rd(void *ctx, uint32_t a)
{
	(void)ctx;
	const uint8_t *p = i960_bus->rd[a >> 16];
	return p ? p[a & 0xffff] : (a >> 16) == 0x1d0 && (a & 0xffff) < 0x4000 ? ((uint8_t *)M->backup)[a & 0x3fff] : 0;
}
static void cheat_wr(void *ctx, uint32_t a, uint8_t v)
{
	(void)ctx;
	if ((a >> 20) == 5) {
		i960_poke(a, v);
		return;
	}
	uint8_t *p = (a >> 16) < 0x20 ? i960_bus->rd[a >> 16] : i960_bus->wr[a >> 16];   // (the program too)
	if (p) {
		if ((a >> 16) < 0x20 && p[a & 0xffff] != v)
			i960_program_changed();
		p[a & 0xffff] = v;
	} else if ((a >> 16) == 0x1d0 && (a & 0xffff) < 0x4000)
		((uint8_t *)M->backup)[a & 0x3fff] = v;
}

static uint16_t crypt_read(uint32_t addr)
{
	const uint16_t v = ((const uint16_t *)M->crypt)[addr & 0x7fff];
	return (uint16_t)(v >> 8 | v << 8);
}

// ---- NVRAM: the EEPROM and the backup RAM ----
#define NV_WORDS (32 + 0x1000)
static void nv_pack(uint32_t *d)
{
	memcpy(d, M->eeprom.data, 128);
	memcpy(d + 32, M->backup, sizeof(M->backup));
}
extern const char *rbx_nvram_dir(void);
static void nv_load(const char *set)
{
	const char *dir = rbx_nvram_dir();
	s_nv_path[0] = 0;
	if (dir)
		snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, set);
	FILE *f = s_nv_path[0] ? fopen(s_nv_path, "rb") : NULL;
	if (f) {
		if (fread(s_nv_last, 4, NV_WORDS, f) == NV_WORDS) {
			memcpy(M->eeprom.data, s_nv_last, 128);
			memcpy(M->backup, s_nv_last + 32, sizeof(M->backup));
		}
		fclose(f);
	}
	nv_pack(s_nv_last);
}
static void nv_flush(int now)
{
	if (!s_nv_path[0] || !s_nv_last || !M)
		return;
	if (!memcmp(M->eeprom.data, s_nv_last, 128) && !memcmp(M->backup, s_nv_last + 32, sizeof(M->backup)))
		return;
	nv_pack(s_nv_last);
	(now ? rbx_file_put_now : rbx_file_put)(s_nv_path, s_nv_last, NV_WORDS * 4);
}

// ---- the frame ----
static void event(int e, int64_t t)
{
	M->ev[e] = NEVER;
	if (e == EV_INTENA) {
		M->intena = M->intena_next;
		sound_ready();
	} else if (e <= EV_TIMER3) {
		const int n = e - EV_TIMER0;
		if (M->intena & (4u << n)) {
			M->intreq |= 4u << n;
			irq_update();
		}
		M->timerval[n] = 0xfffff;
		M->timerrun[n] = 0;
	} else if (e == EV_TX) {
		snd_put(t, M->uart_shift);   // (after the sound board's run up to here)
		M->uart_busy = 0;
		if (M->uart_status & ST_TXRDY)
			M->uart_status |= ST_TXEMPTY;
		uart_start(t);
		sound_ready();
	} else if (e == EV_RX) {
		if (M->uart_cmd & 4) {
			if (M->uart_status & ST_RXRDY)
				M->uart_status |= ST_OVERRUN;
			M->uart_rx = M->midi_q[M->midi_rd & 63];
			M->uart_status |= ST_RXRDY;
		}
		M->midi_rd++;
		if (M->midi_rd != M->midi_wr)
			M->ev[EV_RX] = M->midi_t[M->midi_rd & 63];
		sound_ready();
	}
}

static void run_until(int64_t end)   // everything up to the i960's time end
{
	while (M->now < end) {
		int64_t to = end;
		for (int e = 0; e < EV_COUNT; e++)
			if (M->ev[e] < to)
				to = M->ev[e];
		if (to > M->now) {
			s_slice_end = to;
			rbx_prof_set(M2_PA_I960);
			const int n = i960_run((int)(to - M->now));
			i960.given = i960.icount = 0;
			M->now += n;
			s_slice_end = 0;
			tgp_run(M->now, 0);
			rbx_prof_set(M2_PA_SOUND);
			snd_put(M->now, -1);
			rbx_prof_set(RBX_PA_DRIVER);
		}
		for (int e = 0; e < EV_COUNT; e++)
			if (M->ev[e] <= M->now)
				event(e, M->now);
	}
}

static void m2_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 1; line <= VTOTAL; line++) {
		run_until(M->frame_start + line * LINE_CYCLES);
		if (!(line % 48) && line < VTOTAL - 24)
			snd_part(SQ_PART);
		if (line == M2_H) {   // vblank
			M->framenum = M->frame;
			if (!(M->videocontrol & 1) || !(M->framenum & 1)) {
				rbx_prof_set(M2_PA_GEO);
				m2v_geo_list(M->bufferram, M->geo_rd);
				rbx_prof_set(RBX_PA_DRIVER);
			}
			if (M->intena & 1) {
				M->intreq |= 1;
				irq_update();
			}
		}
	}
	rbx_prof_set(M2_PA_SOUND);
	snd_take();
	if (ymf292_jit_pending()) {
		rbx_aux_sync();
		ymf292_jit_install();
	}
	s_ends++;
	snd_part(SQ_END);
	rbx_prof_set(RBX_PA_DRIVER);
	M->frame_start += FRAME_CYCLES;
	if (i960_jit_us > 2000)
		rbx_log("i960: frame %u: %u blocks translated, %.1f ms", (unsigned)M->frame, i960_jit_n, i960_jit_us / 1e3);
	i960_jit_us = i960_jit_n = 0;
	m2v->test_mode = M->render_test;
	m2v->frame = (int32_t)M->frame;
	M->frame++;
	if (!rbx_video_skipping()) {
		rbx_prof_set(M2_PA_CAPTURE);
		m2v_capture();
		rbx_prof_set(RBX_PA_DRIVER);
	} else {
		rbx_video_wait_idle();
		m2v_geo_skip();
	}
	rbx_video_frame_done();
	if (++s_nv_tick >= 300) {
		s_nv_tick = 0;
		nv_flush(0);
	}
}

// the picture's lines in the frontend's format (its color function joins the three channels' bits)
static uint32_t s_oc[3][256];

static void out_lines(int y0, int y1)
{
	for (int y = y0; y < y1; y++) {
		const uint32_t *s = m2v_out + y * M2_W;
		if (rbx_video.out && rbx_video.out_color) {
			uint8_t *d = (uint8_t *)rbx_video.out + (size_t)y * rbx_video.out_pitch;
			if (rbx_video.out_bpp == 2)
				for (int x = 0; x < M2_W; x++)
					((uint16_t *)d)[x] = (uint16_t)(s_oc[0][(s[x] >> 16) & 0xff] | s_oc[1][(s[x] >> 8) & 0xff] | s_oc[2][s[x] & 0xff]);
			else
				for (int x = 0; x < M2_W; x++)
					((uint32_t *)d)[x] = s_oc[0][(s[x] >> 16) & 0xff] | s_oc[1][(s[x] >> 8) & 0xff] | s_oc[2][s[x] & 0xff];
		} else {
			uint16_t *d = rbx_video.bitmap + (size_t)y * rbx_video.pitch;
			for (int x = 0; x < M2_W; x++)
				d[x] = (uint16_t)((s[x] >> 19 & 0x1f) | (s[x] >> 11 & 0x1f) << 5 | (s[x] >> 3 & 0x1f) << 10);
		}
	}
}

// the frame in bands: the render thread takes them, the threads waiting for it help
#define BAND_H 16
#define BANDS (M2_H / BAND_H)
static int s_band_next, s_band_left, s_band_active, s_band_helpers;

static int take_bands(int one)
{
	int did = 0;
	for (;;) {
		const int b = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (b >= BANDS)
			break;
		m2v_draw_band(b * BAND_H, (b + 1) * BAND_H);
		out_lines(b * BAND_H, (b + 1) * BAND_H);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
		did = 1;
		if (one)
			break;
	}
	return did;
}

static void m2_render(void)
{
	if (rbx_video.out && rbx_video.out_color)
		for (int i = 0; i < 256; i++) {
			s_oc[0][i] = rbx_video.out_color(i, 0, 0);
			s_oc[1][i] = rbx_video.out_color(0, i, 0);
			s_oc[2][i] = rbx_video.out_color(0, 0, i);
		}
	const uint32_t k = rbx_video_render_seq();
	m2v_drawing(k);
	const int slot = m2v_draw_gpu();
	rbx_m2_frame_drawn(k, slot);
	if (slot >= 0) {   // (the frontend shows the renderer's picture)
		rbx_video.out_done = 1;
		return;
	}
	m2v_draw_begin();
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	take_bands(0);
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_SEQ_CST) > 0)
		;
	m2v_draw_end();
	if (rbx_video.out && rbx_video.out_color)
		rbx_video.out_done = 1;
}

static int m2_render_help(int helper)
{
	if (!__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		did = take_bands(helper & 0x100);
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

// ---- setup ----
static void m2_exit(void)
{
	rbx_video_wait_idle();
	rbx_aux_set_job(NULL);
	rbx_aux2_set_job(NULL);
	nv_flush(1);
	m68k_set_mame_timing(0);
	ymf292_exit();
	m2v_exit();
	i960_exit();
	free(i960_bus);
	i960_bus = NULL;
	mb86233_exit();
	free(s_abuf[0]);
	s_abuf[0] = s_abuf[1] = NULL;
	free(s_nv_last);
	s_nv_last = NULL;
	free(M);
	M = NULL;
	s_nv_path[0] = 0;
}

static void m2_reset(void)
{
	rbx_video_wait_idle();
	rbx_aux_sync();
	snd_clear();
	const eeprom93c46_t ee = M->eeprom;   // (kept: the NVRAM)
	uint32_t *backup = s_nv_last;
	memcpy(backup + 32, M->backup, sizeof(M->backup));
	memset(M, 0, sizeof(*M));
	memcpy(M->eeprom.data, ee.data, sizeof(ee.data));
	uint16_t keep[64];
	memcpy(keep, ee.data, sizeof(keep));
	eeprom_init(&M->eeprom);
	memcpy(M->eeprom.data, keep, sizeof(keep));
	memcpy(M->backup, backup + 32, sizeof(M->backup));
	for (int e = 0; e < EV_COUNT; e++)
		M->ev[e] = NEVER;
	for (int i = 0; i < 4; i++)
		M->timerval[i] = 0xfffff;
	for (int i = 0; i < 0x8000; i++)
		M->bufferram[i] = 0x07800f0f;
	M->io_dir = 0xff;
	uart_reset();
	s_slice_end = 0;
	s_tgp_want = s_tgp_waits = 0;
	s_snd_run = 0;
	m2v_reset();
	i960_reset();
	i960_program_changed();      // (the RAM cleared)
	memset(&mb86233, 0, sizeof(mb86233));
	mb86233_program_changed();
	mb86233_reset();
	memcpy(M->sndram, s_68k_rom, 16);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	irq_update();
}

static int m2_init(const rbx_game *g)
{
	uint32_t n_rom, n_data, n_tab, n_poly, n_tex, n_68k, n_smp, n_cd = 0;
	s_rom = (uint32_t *)rbx_region("maincpu", &n_rom);
	s_data = (uint32_t *)rbx_region("main_data", &n_data);
	s_tables = (uint32_t *)rbx_region("copro_tgp_tables", &n_tab);
	const uint32_t *poly = (const uint32_t *)rbx_region("polygons", &n_poly);
	const uint16_t *tex = (const uint16_t *)rbx_region("textures", &n_tex);
	s_68k_rom = rbx_region("audiocpu", &n_68k);
	s_samples = rbx_region("samples", &n_smp);
	s_copro_data = (uint32_t *)rbx_region_opt("copro_data", &n_cd);
	s_copro_mask = n_cd ? n_cd / 4 - 1 : 0;
	if (!s_rom || !s_data || !s_tables || !poly || !tex || !s_68k_rom || !s_samples)
		return -1;
	if (n_rom < 0x200000 || n_data < 0x2000000 || n_tab < 0x40000 || n_68k < 0x80000 || n_smp < 0x400000) {
		rbx_fail("%s: ROM regions too small", g->set);
		return -1;
	}
	M = (struct m2_t *)calloc(1, sizeof(*M));
	i960_bus = (i960_bus_t *)calloc(1, sizeof(*i960_bus));
	s_acap = AUDIO_RATE / 20;   // (two frames and more: a full list is handed over within the frame)
	s_abuf[0] = (int16_t *)calloc((size_t)s_acap * 4, sizeof(int16_t));
	s_abuf[1] = s_abuf[0] ? s_abuf[0] + s_acap * 2 : NULL;
	s_nv_last = (uint32_t *)calloc(NV_WORDS, 4);
	if (!M || !i960_bus || !s_abuf[0] || !s_nv_last || m2v_init(tex, n_tex / 2, poly, n_poly / 4) ||
	    rbx_video_setup(M2_W, M2_H, 32768) || rbx_audio_setup_stereo(AUDIO_RATE)) {
		rbx_fail("%s: out of memory", g->set);
		m2_exit();
		return -1;
	}
	const scsp_config sc = { M->sndram, snd_irq, snd_midi_out, snd_now, snd_timer };
	if (ymf292_init(&sc)) {
		rbx_fail("%s: out of memory", g->set);
		m2_exit();
		return -1;
	}
	for (int i = 0; i < 32768; i++)
		rbx_video.palette[i] = (uint32_t)((i & 31) << 3) << 16 | (uint32_t)(((i >> 5) & 31) << 3) << 8 |
		                       (uint32_t)(((i >> 10) & 31) << 3);
	rbx_audio.frame_mhz = FRAME_MHZ;

	rbx_prof_name(RBX_PA_DRV, s_pa_names, M2_PA_N - RBX_PA_DRV);
	i960_bus->read = bus_read;
	i960_bus->write = bus_write;
	i960_bus->burst = bus_burst;
	i960_bus->store = bus_store;
	i960_bus->steady = bus_steady;
	map_pages(0x00000000, 0x001fffff, s_rom, 0);
	map_pages(0x00200000, 0x0023ffff, M->ram, 1);
	map_pages(0x00500000, 0x005fffff, M->workram, 1);
	for (uint32_t m = 0; m < 0x80000; m += 0x20000)
		map_pages(0x00900000 + m, 0x0091ffff + m, M->bufferram, 1);
	for (uint32_t m = 0; m < 0x200000; m += 0x100000) {
		map_pages(0x01000000 + m, 0x0100ffff + m, m2v->tileram, 0);
		map_pages(0x01010000 + m, 0x0101ffff + m, m2v->tileram, 0);
		map_pages(0x01080000 + m, 0x010fffff + m, m2v->charram, 0);
	}
	s_prot = !strncmp(g->machine, "model2a_0229", 12);
	if (s_prot)
		sega5838_init(1, prot_word);
	else
		map_pages(0x01d80000, 0x01d8ffff, M->crypt, 1);
	map_pages(0x02000000, 0x03ffffff, s_data, 0);
	map_pages(0x06000000, 0x06ffffff, s_data + 0x400000, 0);
	map_pages(0x11600000, 0x1167ffff, m2v->fb[0], 1);
	map_pages(0x11680000, 0x116fffff, m2v->fb[1], 1);
	mb86233_io.io_r = tgp_io_r;
	mb86233_io.io_w = tgp_io_w;
	mb86233_io.rf_r = tgp_rf_r;
	mb86233_io.rf_w = tgp_rf_w;
	uint32_t key = 0x2c2a4a93;   // (Dynamite Cop)
	if (!strncmp(g->set, "zerogun", 7)) {
		key = 0x042c0d13;
		s_rom[0x700 / 4] = 0x08000004;   // (MAME's patch, as the next one: the game destroys the interrupt table)
	} else if (!strncmp(g->set, "pltkids", 7)) {
		key = 0x042e2dc1;
		s_rom[0x730 / 4] = 0x08000004;
	}
	sega5881_init(key, crypt_read);

	m68k_bus_swap16(s_68k_rom, 0x80000);
	m68k_bus_swap16(s_samples, n_smp);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x07ffff, M->sndram, 0x80000, 1, 1);
	m68k_bus_map(0x600000, 0x67ffff, s_68k_rom, 0x80000, 1, 0);
	m68k_bus_map(0x800000, 0x9fffff, s_samples, 0x200000, 1, 0);
	if (n_smp >= 0x800000) {
		m68k_bus_map(0xa00000, 0xdfffff, s_samples + 0x200000, 0x400000, 1, 0);
		m68k_bus_map(0xe00000, 0xffffff, s_samples + 0x600000, 0x200000, 1, 0);
	} else
		m68k_bus_map(0xa00000, 0xbfffff, s_samples + 0x200000, 0x200000, 1, 0);
	m68k_bus.read8 = snd_read8;
	m68k_bus.read16 = snd_read16;
	m68k_bus.write8 = snd_write8;
	m68k_bus.write16 = snd_write16;

	static const char *const names[4] = { "IN0", "IN1", "IN2", "SW" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	static const struct { const char *set, *an[3]; } an[] = {
		{ "manxtt", { "THROTTLE", "BRAKE", "BANK" } }, { "motoraid", { "THROTTLE", "BRAKE", "BANK" } },
		{ "srallyc", { "STEER", "ACCEL", "BRAKE" } }, { "skytargt", { "STICKY", NULL, "STICKX" } },
	};
	static const char *const guns[4] = { "P1_Y", "P1_X", "P2_Y", "P2_X" };
	static const char *const walk[5] = { "IN_START", "IN_P1", "IN_P2", "IN_P3", "IN_P4" };
	for (int i = 0; i < 8; i++)
		s_adc[i] = -1;
	for (unsigned k = 0; k < sizeof(an) / sizeof(an[0]); k++)
		if (!strncmp(g->set, an[k].set, strlen(an[k].set)))
			for (int i = 0; i < 3; i++)
				s_adc[i] = an[k].an[i] ? rbx_port_find(an[k].an[i]) : -1;
	for (int i = 0; i < 4; i++)
		s_guns[i] = rbx_port_find(guns[i]);
	for (int i = 0; i < 5; i++)
		s_walk[i] = rbx_port_find(walk[i]);
	s_gears = rbx_port_find("GEARS");
	s_slider = !strncmp(g->set, "manxtt", 6);
	eeprom_init(&M->eeprom);
	memset(M->backup, 0xff, sizeof(M->backup));
	nv_load(g->set);
	s_nv_tick = 0;
	rbx_cheat_offer("i960", cheat_rd, cheat_wr, NULL, 0, 1);
	rbx_cheat_prefer("i960");
	m2_reset();
	rbx_video_set_depth(2);   // (m2v_capture)
	rbx_aux_set_job(snd_job);
	rbx_aux2_set_job(m2v_help_job);
	rbx_aux2_set_alone(1);
	rbx_aux2_set_spin(1000);   // (a frame has a few parts for it, close together)
	return 0;
}

static int m2_state(void *ctx, int load)
{
	rbx_video_wait_idle();
	rbx_aux_sync();   // (between frames: the sound board's last frame done, its sound and answers not taken yet)
	int rc = rbx_state_io(ctx, "m2", M, (uint32_t)offsetof(struct m2_t, state_end));
	rc |= rbx_state_io(ctx, "m2_i960", &i960, (uint32_t)offsetof(i960_state, state_end));
	rc |= rbx_state_io(ctx, "m2_tgp", &mb86233.st, (uint32_t)(offsetof(mb86233_state, state_end) - offsetof(mb86233_state, st)));
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	rc |= rbx_state_io(ctx, "m2_68k", cpu, csize);
	if (!rc && load)
		m68k_set_context(cpu);
	free(cpu);
	uint32_t lines = m68k_bus.irq_asserted;
	rc |= rbx_state_io(ctx, "m2_irq", &lines, sizeof(lines));
	if (load) {
		m68k_bus.irq_asserted = lines;
		m68k_bus_update_irq();
	}
	rc |= ymf292_state(ctx, load);
	rc |= sega5881_state_io(ctx, load, rbx_state_io);
	rc |= m2v_state(ctx, load);
	if (load)
		snd_clear();
	const int b = (s_ends - 1) & 1;   // (the last frame's, not taken yet)
	int32_t left[2] = { s_an[b], s_so_n[b] };
	rc |= rbx_state_io(ctx, "m2_left", left, sizeof(left));
	rc |= rbx_state_io(ctx, "m2_midi", s_so[b], sizeof(s_so[b]));
	rc |= rbx_state_io(ctx, "m2_pcm", s_abuf[b], (uint32_t)s_acap * 4);
	if (load) {
		mb86233_program_changed();
		i960_program_changed();
	}
	if (load && !rc && s_prot)
		prot_loaded();
	if (load && !rc) {
		s_an[b] = left[0] < 0 || left[0] > s_acap ? 0 : left[0];
		s_so_n[b] = left[1] < 0 || left[1] > SO_MAX ? 0 : left[1];
		irq_update();
	}
	return rc ? -1 : 0;
}
static int m2_save(void *ctx) { return m2_state(ctx, 0); }
static int m2_load(void *ctx) { return m2_state(ctx, 1); }

// (2B: a SHARC, 2C: two MB86235 as the coprocessor, not emulated)
static int m2_supported(const char *machine)
{
	static const char *const ok[] = { "model2a", "model2a_5881", "model2a_0229", "zeroguna", "vcop2", "skytargt",
		"manxtt", "manxttdx", "srallyc", "airwlkrs" };
	const size_t n = strcspn(machine, ":");
	for (unsigned i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_model2 = { "Sega Model 2", m2_init, m2_exit, m2_reset, m2_frame, m2_save, m2_load, m2_supported,
                                    m2_render, m2_render_help };
