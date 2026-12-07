/*  Jaleco driving games (cischeat.c): the sound side. A 68000 (YM2151, two OKIs with banked samples; on Big Run and
    Cisco Heat its ROM behind a Mega System 1 gate array) that only takes a latch, an interrupt and its reset line from
    the main CPU: the main CPU never reads its answer latch while playing (0 reads a frame in play), so the sound side
    runs on a worker (rbx_aux2) a slice or more behind the board and nothing it does is seen before the board asks.
    Ported from MAME 0.289 src/mame/jaleco/cischeat.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    The CPU is the second Musashi instance (cpu/m68k_snd), its polling loops skipped with that instance's m68k_spin.
    The same results as running it in the board's CPU order (main, road 1, road 2, sound, I/O, a slice at a time):
    - what the main CPU does to it in slice s (cis_snd_event) is queued with s and applied before its part of slice s,
      as the main CPU's slice ran before it there; an interrupt from the main CPU is pending only (it was not the
      current CPU), taken when it next runs (the switch to it updated its interrupt level);
    - its reset released: as m68k_multi_switch to it, its pending levels kept over the reset (the board's
      cpu_reset_line), the main side doing what switching back to the main CPU did (cischeat.c);
    - the YM2151's interrupt taken at once while it is the current CPU of the board's order (it ran last in the
      slice: not on F-1 GP Star II, whose I/O CPU runs after it), else pending;
    - the main CPU reading its latch (or a state save, a reset, the frame's end) waits for the slices done
      (cis_snd_sync); the frame's sound is taken after all of them.
    RBX_CIS_SNDINLINE=1: no worker (the sound side run on the emulation thread a slice at a time).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_multi.h"
#include "../../cpu/m68k_snd/m68k_snd_names.h"
#include "../../cpu/m68k_snd/m68k_snd_spin.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../machine/ms1_gatearray.h"
#include "cischeat.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define b (*cis_bp)

static okim6295_t s_oki[2];
static uint8_t *s_oki_rom[2];
static uint32_t s_oki_size[2];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t s_out_rate;
static int s_ga_page = -1;
static m68k_spin_t s_spin;
static int s_inline;        // RBX_CIS_SNDINLINE
static int s_job_set;

// the worker's
static uint16_t s_latch0;   // the latch as the sound CPU sees it (the main CPU's writes of the slices applied)
static int s_current;       // the sound CPU the current one in the board's CPU order
static uint32_t s_seq;      // the next slice to run
// the main side's
static uint32_t s_seq_main; // the slice the main CPU runs
static uint32_t s_done_main;   // (atomic) slices whose main side is done

// (profiling, the log line every 300 frames: the worker's time on one frame in 16, the emulation thread's wait at
// the frame's end, the main CPU's reads of the answer)
static uint64_t s_job_us, s_wait_us;
static uint32_t s_job_frames, s_frames, s_answer_reads;

#define EVQ 4096
static struct { uint32_t seq; uint16_t v; uint8_t ev; } s_evq[EVQ];
static uint32_t s_ev_in, s_ev_out;   // (atomic: the main side writes in, the worker out)

// ---- the sound CPU's bus ----
static uint8_t oki_rd(void *user, uint32_t a)
{
	const int c = (int)(intptr_t)user;
	const uint32_t o = (uint32_t)b.okibank[c] * 0x40000 + (a & 0x3ffff);
	return o < s_oki_size[c] ? s_oki_rom[c][o] : 0;
}

static void ga_map(void)
{
	const int ov = ms1_ga_overlay(b.ga_hs_ram, b.ga_hs);
	const int want = ov >= 0 ? (int)((uint32_t)ov >> M68K_PAGE_BITS) : -1;
	if (want == s_ga_page)
		return;
	if (s_ga_page >= 0)
		m68k_bus_cur->rd[s_ga_page] = cis_srom + ((uint32_t)s_ga_page << M68K_PAGE_BITS);
	if (want >= 0)
		m68k_bus_cur->rd[want] = NULL;
	s_ga_page = want;
}

static uint16_t snd_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a < 0x40000) {   // (only the gate array's overlay page comes here)
		if (ms1_ga_overlay(b.ga_hs_ram, b.ga_hs) == (int)(a & 0x3ffc0))
			return ms1_ga_value(cis_ga);
		return a < cis_srom_size ? ((const uint16_t *)cis_srom)[a >> 1] : 0;
	}
	if (a >= 0x080000 && a < 0x080004)
		return rbx_ym_read(0, (a >> 1) & 1);
	if (a >= 0x0a0000 && a < 0x0a0004)
		return oki_read(&s_oki[0]);
	if (a >= 0x0c0000 && a < 0x0c0004)
		return oki_read(&s_oki[1]);
	switch (cis_kind) {
	case K_BIGRUN: if (a == 0x040000) return s_latch0; break;
	case K_F1GPSTAR: if (a == 0x060000) return s_latch0; break;
	default: if (a == 0x060004) return s_latch0; break;
	}
	return 0;
}
static uint8_t snd_r8(uint32_t a)
{
	const uint16_t w = snd_r16(a);
	return (a & 1) ? (uint8_t)w : (uint8_t)(w >> 8);
}
static void snd_w16m(uint32_t a, uint16_t d, uint16_t mask)
{
	a &= 0xfffffe;
	if (a >= 0x020000 && a < 0x030000) {
		if (cis_ga != MS1_GA_NONE) {
			ms1_ga_write(cis_ga, b.ga_hs_ram, &b.ga_hs, a, d, mask);
			ga_map();
		}
		return;
	}
	if (a >= 0x080000 && a < 0x080004) {
		if (mask & 0xff)
			rbx_ym_write(0, (a >> 1) & 1, (uint8_t)d);
		return;
	}
	if (a >= 0x0a0000 && a < 0x0a0004) {
		if (mask & 0xff)
			oki_write(&s_oki[0], (uint8_t)d);
		return;
	}
	if (a >= 0x0c0000 && a < 0x0c0004) {
		if (mask & 0xff)
			oki_write(&s_oki[1], (uint8_t)d);
		return;
	}
	switch (cis_kind) {
	case K_BIGRUN:
		if (a == 0x040000 && (mask & 0xff)) {   // bigrun_soundbank_w
			b.okibank[0] = d & 1;
			b.okibank[1] = (d >> 4) & 1;
		} else if (a == 0x060000)
			b.latch[1] = d;
		break;
	case K_CISCHEAT:
		if (a == 0x040002 && (mask & 0xff)) b.okibank[0] = d & 1;
		else if (a == 0x040004 && (mask & 0xff)) b.okibank[1] = d & 1;
		else if (a == 0x060002) b.latch[1] = d;
		break;
	case K_F1GPSTAR:
		if (a == 0x040004 && (mask & 0xff)) b.okibank[0] = d & 1;
		else if (a == 0x040008 && (mask & 0xff)) b.okibank[1] = d & 1;
		else if (a == 0x060000) b.latch[1] = d;
		break;
	default:   // K_F1GPSTR2
		if (a == 0x040004 && (mask & 0xff)) b.okibank[0] = d & 1;
		else if (a == 0x040008 && (mask & 0xff)) b.okibank[1] = d & 1;
		else if (a == 0x060002) b.latch[1] = d;
		break;
	}
}
static void snd_w8(uint32_t a, uint8_t v) { snd_w16m(a, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00); }
static void snd_w16(uint32_t a, uint16_t v) { snd_w16m(a, v, 0xffff); }

static void ym_irq(int state)
{
	if (!state)
		return;
	if (s_current)
		m68k_bus_hold_irq(4);
	else
		m68k_bus_cur->irq_pending |= 1u << 4;   // (m68k_multi_hold_irq on a CPU not current)
}

// (m68k_spin_t.quiet: the YM2151's status, the OKIs' and the latch do not change within its slice)
static int quiet_rd(uint32_t a, int wr) { return !wr && a >= 0x040000; }

// ---- the worker ----
static void sound_line(void)
{
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 3500000, FPS_MHZ, LINES);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	for (int i = 0; i < n; i++) {
		int32_t s = 0;
		for (int c = 0; c < 2; c++) {
			b.oki_acc[c] += s_oki[c].rate;
			while (b.oki_acc[c] >= s_out_rate) {
				b.oki_acc[c] -= s_out_rate;
				b.oki_hold[c] = oki_sample(&s_oki[c]);
			}
			s += b.oki_hold[c];
		}
		s_mix[s_mix_n + i] += s;
	}
	s_mix_n += n;
}

static void apply(int ev, uint16_t v)
{
	switch (ev) {
	case CIS_EV_LATCH:
		s_latch0 = v;
		break;
	case CIS_EV_IRQ4:
		m68k_bus_cur->irq_pending |= 1u << 4;
		break;
	default:   // CIS_EV_RESET
		if (v)
			b.held[C_SOUND] = 1;
		else if (b.held[C_SOUND]) {   // (released: reset and run, its pending interrupts kept)
			m68k_bus_update_irq();   // (as m68k_multi_switch to it)
			const uint32_t pend = m68k_bus_irq_pending();
			m68k_bus_irq_reset();
			m68k_pulse_reset();
			m68k_bus_set_irq_pending(pend);
			b.held[C_SOUND] = 0;
		}
		break;
	}
}

static void run_slices(void)
{
	const uint32_t done = __atomic_load_n(&s_done_main, __ATOMIC_ACQUIRE);
	if (s_seq == done)
		return;
	const int timed = ((s_seq >> 9) & 15) == 0;   // (a frame is 512 slices)
	const uint64_t t0 = timed ? rbx_clock_us() : 0;
	while (s_seq != done) {
		uint32_t out = s_ev_out;
		const uint32_t in = __atomic_load_n(&s_ev_in, __ATOMIC_ACQUIRE);
		for (; out != in && s_evq[out % EVQ].seq == s_seq; out++)
			apply(s_evq[out % EVQ].ev, s_evq[out % EVQ].v);
		__atomic_store_n(&s_ev_out, out, __ATOMIC_RELEASE);
		s_current = 0;
		const int cyc = rbx_line_cycles(&b.frac[C_SOUND], SND_CLOCK, FPS_MHZ, LINES * SLICES);
		if (!b.held[C_SOUND]) {
			m68k_bus_update_irq();   // (as m68k_multi_switch to it)
			s_current = 1;
			m68k_spin_execute(&s_spin, cyc, 0);
			s_current = cis_ncpu <= C_IO;   // (F-1 GP Star II's I/O CPU runs after it)
		}
		if (s_seq & 1)
			sound_line();
		s_seq++;
	}
	if (timed) {
		s_job_us += rbx_clock_us() - t0;
		if (!(s_seq & 511))
			s_job_frames++;
	}
}

// ---- the board's side ----
void cis_snd_event(int ev, uint16_t v)
{
	while (s_ev_in - __atomic_load_n(&s_ev_out, __ATOMIC_ACQUIRE) >= EVQ)
		cis_snd_sync();   // (full: the worker catches up with the slices done; a slice never fills it)
	s_evq[s_ev_in % EVQ].seq = s_seq_main;
	s_evq[s_ev_in % EVQ].ev = (uint8_t)ev;
	s_evq[s_ev_in % EVQ].v = v;
	__atomic_store_n(&s_ev_in, s_ev_in + 1, __ATOMIC_RELEASE);
}

void cis_snd_slice_done(int sl)
{
	__atomic_store_n(&s_done_main, ++s_seq_main, __ATOMIC_RELEASE);
	if (s_inline)
		run_slices();
	else if (sl)
		rbx_aux2_kick();
}

void cis_snd_sync(void)
{
	if (s_inline)
		run_slices();
	else
		rbx_aux2_sync();
}

void cis_snd_answer_read(void)
{
	s_answer_reads++;
	cis_snd_sync();
}

void cis_snd_frame_end(void)
{
	const uint64_t t0 = rbx_clock_us();
	cis_snd_sync();   // (the counters go on: a frame is an even count of slices, s & 1 the line's half)
	s_wait_us += rbx_clock_us() - t0;
	if (++s_frames == 300) {
		rbx_log("cischeat: sound side %.2f ms a frame (%s), the frame's end waited %.2f ms a frame, answer reads %u\n",
		        s_job_frames ? s_job_us / 1000.0 / s_job_frames : 0.0, s_inline ? "inline" : "worker", s_wait_us / 300000.0,
		        s_answer_reads);
		s_job_us = s_wait_us = 0;
		s_job_frames = s_frames = s_answer_reads = 0;
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

int cis_snd_init(uint8_t *const oki_rom[2], const uint32_t oki_size[2])
{
	// sound: YM2151 7 MHz / 2 (0.50 a side), two OKIs 4 MHz pin 7 high (0.25)
	memset(s_oki, 0, sizeof(s_oki));
	for (int c = 0; c < 2; c++) {
		s_oki_rom[c] = oki_rom[c];
		s_oki_size[c] = oki_size[c];
		oki_init(&s_oki[c], 4000000, 1, s_oki_rom[c], s_oki_size[c], 64);
		s_oki[c].read = oki_rd;
		s_oki[c].user = (void *)(intptr_t)c;
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2151;
	yc.clock = 3500000;
	yc.gain[0] = yc.gain[1] = 64;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1))
		return -1;
	s_out_rate = rbx_ym_rate(0);
	s_mix_cap = (int)(s_out_rate / 40) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(s_out_rate))
		return -1;
	s_spin.quiet = quiet_rd;
	const char *e = getenv("RBX_CIS_SNDINLINE");
	s_inline = e && atoi(e);
	if (!s_inline) {
		rbx_aux2_set_job(run_slices);
		// (CPU3 alone, above the drawing helper: below the render thread on CPU2 it finished 1.6-1.9 ms after the
		// frame's end (the drawing takes 8 ms there), 0/17 60fps windows; on CPU3 0.03 ms, 17/17 and 18/18, cischeat
		// and f1gpstar on the Vita 12-07. RBX_DATA_DIR "aux2cpu1": CPU1)
		rbx_aux2_set_alone(1);
		rbx_aux2_set_spin(300);   // (a kick every line)
		s_job_set = 1;
	}
	return 0;
}

void cis_snd_map(void)
{
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_select(NULL);
	m68k_bus_reset_map();
	m68k_bus.read8 = snd_r8;
	m68k_bus.read16 = snd_r16;
	m68k_bus.write8 = snd_w8;
	m68k_bus.write16 = snd_w16;
	if (cis_srom && cis_srom_size)
		m68k_bus_map(0x000000, 0x03ffff, cis_srom, cis_srom_size, 1, 0);
	if (cis_kind >= K_F1GPSTAR)
		m68k_bus_map(0x0e0000, 0x0fffff, b.sram, 0x20000, 1, 1);
	else
		m68k_bus_map(0x0f0000, 0x0fffff, b.sram, 0x10000, 1, 1);
	s_ga_page = -1;
}

void cis_snd_exit(void)
{
	if (s_job_set) {
		rbx_aux2_set_job(NULL);
		s_job_set = 0;
	}
	rbx_ym_exit(0);
	m68k_spin_free(&s_spin);
	free(s_mix);
	s_mix = NULL;
	s_mix_n = 0;
}

// the CPU's context and interrupt levels from its slot of m68k_multi (reset there, or loaded)
static void take_slot(void)
{
	m68k_set_context(m68k_multi_ctx(C_SOUND));
	m68k_bus_cur->irq_pending = *m68k_multi_pending(C_SOUND);
	s_current = 0;
}

static void queue_clear(void)
{
	s_seq = s_seq_main = 0;
	__atomic_store_n(&s_done_main, 0, __ATOMIC_RELEASE);
	s_ev_in = s_ev_out = 0;
}

void cis_snd_reset(void)
{
	if (s_ga_page >= 0) {   // (the overlay page back in the page table)
		m68k_bus_cur->rd[s_ga_page] = cis_srom + ((uint32_t)s_ga_page << M68K_PAGE_BITS);
		s_ga_page = -1;
	}
	m68k_bus_irq_reset();
	take_slot();
	m68k_spin_clear(&s_spin);
	for (int c = 0; c < 2; c++)
		oki_reset(&s_oki[c]);
	rbx_ym_reset(0);
	s_mix_n = 0;
	s_latch0 = 0;
	queue_clear();
}

void cis_snd_state_pre(int load)
{
	cis_snd_sync();
	if (!load) {
		m68k_get_context(m68k_multi_ctx(C_SOUND));
		*m68k_multi_pending(C_SOUND) = m68k_bus_cur->irq_pending;
	}
}

int cis_snd_state_chips(void *ctx, int load)
{
	if (load)
		take_slot();   // (before the YM2151's state: an interrupt it raises is pending on the loaded levels)
	int rc = 0;
	for (int c = 0; c < 2; c++)
		rc |= rbx_state_io(ctx, c ? "oki1" : "oki0", &s_oki[c], (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	return rc;
}

void cis_snd_state_post(void)
{
	ga_map();
	s_latch0 = b.latch[0];
	queue_clear();
}
