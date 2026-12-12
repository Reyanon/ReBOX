/*  Atari System 2: Paperboy, 720 Degrees, Super Sprint, Championship Sprint, APB. Ported from MAME
    src/mame/atari/atarisy2.cpp, atarisy2.h, atarisy2_v.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    T-11 at 10 MHz; a 128x64 playfield (two 0x2000 banks behind the slapstic's view), 64x48 alphanumerics and the
    motion objects in a view of 0x2000-0x3fff selected by the slapstic (105, 107-110 on 0x8000-0x81ff, every access
    of the T-11 tapped); ROM banks at 0x4000 / 0x6000; an ADC0809 (paddles, pedals). Sound: 6502 at 1.79 MHz with a
    YM2151, two POKEYs, a TMS5220C (not on the Sprints), a 2804 EEPROM; the 6502's IRQ at 244 Hz, its NMI the sound
    latch. 512x384 of 640x416 at 16 MHz (60.10 Hz), the screen drawn in pieces up to the beam (MAME's partial updates)
    into the driver's own bitmap.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../rbx_prof.h"
#include "../../cpu/t11/t11.h"
#include "../../cpu/m6502/m6502.h"
#include "../../machine/adc0808.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/pokey.h"
#include "../../sound/tms5220.h"
#include "../../video/gfxlayout.h"
#include "../video/atarimo.h"
#include "../machine/slapstic.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_CLOCK 10000000u
#define SND_CLOCK 1789772u          // 14.318181 MHz / 8
#define YM_CLOCK 3579545u
#define LINE_CYC 400                // T-11 clocks a line (16 MHz / 640 = 25 kHz)
#define LINES 416
#define VIS_W 512
#define VIS_H 384
#define FRAME_MHZ 60096
#define SIRQ_PERIOD 40960           // the 6502's IRQ: MASTER_CLOCK/2/16/16/16/10
#define TMS_BASE 5000000u           // MASTER_CLOCK / 4

enum { G_PAPERBOY, G_720, G_SSPRINT, G_CSPRINT, G_APB };

// ---- configuration ----
static int s_game, s_has_tms, s_pedal_count;
static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_gpf, s_gmo, s_gal;
static amo_t s_mo;
static slapstic_t s_slap;
static int s_port_in0, s_port_in1, s_port_adc[4], s_port_leta[4], s_port_dsw[2], s_port_sel, s_port_fjx, s_port_fjy,
	s_port_fsp;
static char s_nv_path[512];
// (for A/B: RBX_SY2_YMSYNC the YM2151 on the emulation thread. The POKEYs are there too unless
// RBX_SY2_PKTHREAD: on CPU3 the worker, held off by the system, kept the emulation thread waiting, and they cost
// little more here)
static int s_ym_sync, s_pk_sync;

// ---- main memory ----
static t11_t s_cpu;
static uint8_t s_ram[0x1000];
static uint16_t s_pal[0x100];
static uint16_t s_alpha[0xc00];     // 0x2000-0x37ff of view 0
static uint16_t s_mob[0x400];       // 0x3800-0x3fff of view 0
static uint16_t *s_pft, *s_pfb;     // views 2 and 3 (0x1000 words each)
static uint8_t s_none[256];         // (view 1: unmapped, read through the handler)

// ---- machine state ----
static uint8_t s_int_enable, s_sound_reset_state, s_ym_rst;   // (s_ym_rst: the YM2151's /IC line, writes only when 1)
static uint8_t s_scanline_int, s_video_int, s_p2portwr, s_p2portrd;
static uint8_t s_soundlatch, s_mainlatch, s_snd_pending, s_main_pending;
static uint8_t s_bank[2];
static uint16_t s_xscroll, s_yscroll;
static int s_scrollx, s_scrolly, s_yreset;
static uint8_t s_tile_bank[2];
static adc0808_t s_adc;
static int s_adc_frac;
static int s_line, s_last_drawn;
static int64_t s_mdebt;
static int s_pq;                    // the perfect quantum after a sound command: T-11 clocks left
static uint64_t s_sacc;             // 6502 clocks carried (x 80000000)
static int s_sirq_acc;
static uint32_t s_ymacc;
// 720's fake controllers
static double s_joy_last_angle;
static int s_joy_rotations;
static uint32_t s_spin_last, s_spin_center;
static int32_t s_spin_pos;

// ---- sound ----
static m6502_t s_snd;
static uint8_t s_sram[0x1000];
static uint8_t s_eeprom[0x200];
static int s_snd_reset;
static pokey_t s_pokey[2];
static tms5220_t s_tms;
static uint32_t s_tms_clock;
static int s_g_ym, s_g_pk, s_g_tms;   // the mixer's gains (x 1024)
static int64_t s_snd_cyc0, s_pk_done, s_tms_last;
static uint64_t s_tms_acc;
static uint32_t s_tms_frac;
static int32_t *s_ym_l, *s_ym_r;
static int s_ym_n, s_ym_cap;
static int16_t *s_pk_buf[2], *s_tms_buf;
static int s_pk_n, s_pk_cap, s_tms_n, s_tms_cap;
static uint64_t s_pk_tot;          // the POKEYs' samples queued since the reset (pokey_rd's pots)
static int s_pg_chk;               // RBX_SY2_PGCHK: the pots' reads checked against the chip

// ---- video ----
// The drawing is deferred to the render thread (ADR-462): each partial update (MAME's update_partial up to the beam)
// records its lines with what they read (the scroll, the tile banks and a copy of the playfield, alphanumerics and
// motion object RAMs); at vblank the frame's list goes to render, which draws the pieces in order: the same pixels.
// Two lists: render draws one while the emulation thread records the next frame's into the other.
typedef struct { int y0, y1, scrollx, scrolly; uint8_t tb0, tb1; } sy_seg;
#define SEG_PF 0x0000                // the copy's words: pft, pfb, alpha, mob
#define SEG_AL 0x2000
#define SEG_MO 0x2c00
#define SEG_WORDS 0x3000
typedef struct { int n, cap; sy_seg *seg; uint16_t *ram; } sy_list;
static sy_list s_list[2];
static int s_rec;                    // the list being recorded (the emulation thread's), the other one is render's
static uint32_t s_snap_pal[0x100];
static uint16_t *s_mobm;             // the MO bitmap (VIS_W x VIS_H, render's)

// the sampled profile's marks (ADR-155)
enum { SY_PA_T11 = RBX_PA_DRV, SY_PA_6502, SY_PA_DRAW, SY_PA_YM, SY_PA_POKEY, SY_PA_TMS, SY_PA_MIX, SY_PA_PKWAIT,
       SY_PA_END };
static const char *const s_sy_pa_names[] = { "t11", "6502", "draw", "ym2151", "pokey", "tms5220", "mix", "pokey wait" };

// the two POKEYs on the second worker (gauntlet's way): the 6502's writes and the samples to make are queued in order
// and done in that order (the same calls: the same samples). A read, the mix, a reset and the state need all queued
// done first.
// The worker runs a batch on copies of the chips into its own buffers and puts them back only if no one went on
// meanwhile; the emulation thread, needing the work, waits a moment for a batch under way, else (the worker not on it,
// or held off its core: CPU3 is shared with the system) does the rest itself on the chips. Either way each item runs
// once on the state that counts: the same samples
enum { PK_RENDER = 0x01000000u, PK_WRITE = 0x02000000u, PK_KIND = 0xff000000u };
#define PKQ 4096
static uint32_t s_pkq[PKQ][2];
static volatile uint32_t s_pkq_h, s_pkq_t;
static volatile int s_pk_lock;          // the chips, s_pkq_t, the buffers and s_pk_gen
static volatile uint32_t s_pk_gen;      // bumped when the chips move on: a batch run on older copies is dropped
static volatile uint32_t s_pk_wend;     // the worker's batch under way: its end + 1 (0: none)
static pokey_t s_pk_wchip[2];           // (the worker's copies and buffers)
static int16_t *s_pk_wbuf[2];
static int s_pk_wait_us = 200;          // how long the emulation thread waits for a batch under way (RBX_SY2_PKWAIT)
static unsigned s_pk_took, s_pk_got;    // (counts: rest done by the emulation thread, by the worker)
static int s_pk_frames;

static void pk_lock(void)
{
	for (;;) {
		int free = 0;
		if (__atomic_compare_exchange_n(&s_pk_lock, &free, 1, 0, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
			return;
		while (__atomic_load_n(&s_pk_lock, __ATOMIC_RELAXED)) {}
	}
}
static void pk_unlock(void) { __atomic_store_n(&s_pk_lock, 0, __ATOMIC_RELEASE); }

// items t..h on the chips c into the buffers b (0: an item out of range, the queue overwritten under a stale batch)
static int pk_run(pokey_t *c, int16_t *const *b, uint32_t t, uint32_t h)
{
	for (uint32_t i = t; i != h; i++) {
		const uint32_t a = s_pkq[i % PKQ][0], v = s_pkq[i % PKQ][1];
		if ((a & PK_KIND) == PK_WRITE)
			pokey_write(&c[(a >> 4) & 1], (uint8_t)(a & 0x0f), (uint8_t)v);
		else {
			const uint32_t n = a & 0xffff;
			if (v > (uint32_t)s_pk_cap || n > (uint32_t)s_pk_cap - v)
				return 0;
			pokey_render(&c[0], b[0] + v, (int)n);
			pokey_render(&c[1], b[1] + v, (int)n);
		}
	}
	return 1;
}

// the queue up to the head done on the chips themselves (the emulation thread)
static void pk_finish(void)
{
	pk_lock();
	const uint32_t t = s_pkq_t, h = s_pkq_h;
	if (t != h) {
		pk_run(s_pokey, s_pk_buf, t, h);
		s_pk_gen++;
		__atomic_store_n(&s_pkq_t, h, __ATOMIC_RELEASE);
		s_pk_took++;
	}
	pk_unlock();
}

// the worker: batches until the queue is empty
static void pk_job(void)
{
	if (!rbx_aux2_threaded()) {   // (no worker thread: here, at each kick)
		pk_finish();
		return;
	}
	for (;;) {
		pk_lock();
		const uint32_t t = s_pkq_t, h = __atomic_load_n(&s_pkq_h, __ATOMIC_ACQUIRE), gen = s_pk_gen;
		if (t == h) {
			pk_unlock();
			return;
		}
		s_pk_wchip[0] = s_pokey[0];
		s_pk_wchip[1] = s_pokey[1];
		__atomic_store_n(&s_pk_wend, h + 1, __ATOMIC_RELEASE);
		pk_unlock();
		const int ok = pk_run(s_pk_wchip, s_pk_wbuf, t, h);
		pk_lock();
		if (ok && s_pk_gen == gen) {
			s_pokey[0] = s_pk_wchip[0];
			s_pokey[1] = s_pk_wchip[1];
			for (uint32_t i = t; i != h; i++) {
				const uint32_t a = s_pkq[i % PKQ][0], v = s_pkq[i % PKQ][1];
				if ((a & PK_KIND) == PK_RENDER) {
					const size_t n = (a & 0xffff) * sizeof(int16_t);
					memcpy(s_pk_buf[0] + v, s_pk_wbuf[0] + v, n);
					memcpy(s_pk_buf[1] + v, s_pk_wbuf[1] + v, n);
				}
			}
			s_pk_gen++;
			__atomic_store_n(&s_pkq_t, h, __ATOMIC_RELEASE);
			s_pk_got++;
		}
		__atomic_store_n(&s_pk_wend, 0, __ATOMIC_RELEASE);
		pk_unlock();
	}
}

// all queued done (the emulation thread): the worker's batches under way are waited for a moment, the rest done here
static void pk_wait(void)
{
	const uint32_t h = s_pkq_h;
	if (__atomic_load_n(&s_pkq_t, __ATOMIC_ACQUIRE) == h)
		return;
	if (s_pk_wait_us > 0 && rbx_aux2_threaded()) {
		uint64_t t0 = 0;
		for (unsigned k = 0; __atomic_load_n(&s_pkq_t, __ATOMIC_ACQUIRE) != h; k++) {
			if (!__atomic_load_n(&s_pk_wend, __ATOMIC_ACQUIRE) && k > 64)   // (no batch: the worker not on it)
				break;
			if ((k & 63) == 63) {
				const uint64_t now = rbx_clock_us();
				if (!now) {   // (no clock: by the count)
					if (k > 200000u)
						break;
				} else if (!t0)
					t0 = now;
				else if (now - t0 > (uint64_t)s_pk_wait_us)
					break;
			}
		}
		if (__atomic_load_n(&s_pkq_t, __ATOMIC_ACQUIRE) == h)
			return;
	}
	pk_finish();
}

static void pk_push(uint32_t a, uint32_t b)
{
	const uint32_t h = s_pkq_h;
	if (h - __atomic_load_n(&s_pkq_t, __ATOMIC_ACQUIRE) >= PKQ)
		pk_wait();
	s_pkq[h % PKQ][0] = a;
	s_pkq[h % PKQ][1] = b;
	__atomic_store_n(&s_pkq_h, h + 1, __ATOMIC_RELEASE);
	rbx_aux2_kick();
}

// nothing queued and no batch under way (a reset, the state, the exit)
static void pk_idle(void)
{
	pk_wait();
	rbx_aux2_sync();
}

static void update_partial(int vpos);
static void pokey_sync(void);
static uint8_t pokey_rd(int chip, int reg);
static void pokey_wr(int chip, int reg, uint8_t v);
static uint8_t pokey_pot0(void *ctx);
static uint8_t pokey_pot1(void *ctx);
static void tms_sync(void);
static void map_view(void);

// ---- the sound CPU's idle loop (ADR-462) ----
// Every game's sound program waits in the same loop: L: LDA $02 / AND #$FE / STA $02 / LDA #$02 / BIT $1840 / BNE + /
// LDY q0 / CPY q1 / BEQ + / (a byte to the main CPU) / +: LDX p0 / CPX p1 / BEQ + / (a byte from the queue) / +:
// JMP L. With no interrupt pending (the lines change between the slices only), the main latch's flag steady (BIT's
// bit 1) and both queues empty, a pass reads only RAM and $1840 (the ports, steady within a frame) and leaves the
// registers, flags and $02 as the pass before (A 2, X p0's value, the flags of BIT / CPX): after one such pass the
// CPU's state at L is a fixed point. Then the 6502 is not run slice by slice: its clock is advanced on a model of the
// pass (the period and the instruction boundaries, recorded from a real pass), the slices ending on the boundaries
// as the steps would, until something it reads or that reads it changes (an interrupt line, the latch flag, a reset,
// the frame's end): then it is brought to that point, whole passes skipped and the last one run. The same results
// (RBX_SY2_NOIDLE: off).
#define IL_MAXB 24
static uint16_t s_il_pc, s_il_q0, s_il_q1, s_il_p0, s_il_p1;   // (s_il_pc 0: no loop found, or off)
static int s_il_per[2], s_il_m[2];        // a pass's clocks and its boundaries, the latch flag clear / set
static uint8_t s_il_b[2][IL_MAXB];        // (the instruction boundaries' offsets in the pass, after 0)
static unsigned s_il_ev;                  // counts the events above: a pass recorded over one is not used
static int s_il_rec, s_il_rpend, s_il_rn; // recording a pass: from s_il_rc0, under s_il_rev
static unsigned s_il_rev;
static int64_t s_il_rc0;
static uint8_t s_il_rb[IL_MAXB];
static unsigned s_il_fpv[2], s_il_fpev;  // the fixed point's flags seen (s_il_fpev + 1: this frame's) and them
static uint8_t s_il_fpp[2];
static int s_snd_idle, s_il_pend;        // the 6502 left at L, its clock on the model: s_il_h a pass start, s_il_v
static int64_t s_il_c0, s_il_h, s_il_v;   // where the steps would be; s_il_c0 the real clock (at L)

static void il_find(void)
{
	static const uint8_t pat[0x40] = {
		0xa5, 0x02, 0x29, 0xfe, 0x85, 0x02, 0xa9, 0x02, 0x2c, 0x40, 0x18, 0xd0, 0x18, 0xac, 0, 0, 0xcc, 0, 0, 0xf0, 0x10,
		0xb9, 0, 0, 0x8d, 0x74, 0x18, 0xc8, 0xc0, 0, 0x90, 0x02, 0xa0, 0x00, 0x8c, 0, 0, 0xae, 0, 0, 0xec, 0, 0, 0xf0,
		0x10 };
	static const uint8_t any[0x40] = { [0x0e] = 1, [0x0f] = 1, [0x11] = 1, [0x12] = 1, [0x16] = 1, [0x17] = 1, [0x1d] = 1,
	                                   [0x23] = 1, [0x24] = 1, [0x26] = 1, [0x27] = 1, [0x29] = 1, [0x2a] = 1 };
	s_il_pc = 0;
	if (getenv("RBX_SY2_NOIDLE") || s_srom_size < 0x10000)
		return;
	for (uint32_t a = 0x4000; a + 0x40 <= 0x10000; a++) {
		const uint8_t *p = s_srom + a;
		int ok = p[0x3d] == 0x4c && p[0x3e] == (a & 0xff) && p[0x3f] == (a >> 8);
		for (int i = 0; ok && i < 0x2d; i++)
			ok = any[i] || p[i] == pat[i];
		if (!ok)
			continue;
		const uint16_t q0 = (uint16_t)(p[0x0e] | p[0x0f] << 8), q1 = (uint16_t)(p[0x11] | p[0x12] << 8),
		               p0 = (uint16_t)(p[0x26] | p[0x27] << 8), p1 = (uint16_t)(p[0x29] | p[0x2a] << 8);
		if (q0 >= 0x1000 || q1 >= 0x1000 || p0 >= 0x1000 || p1 >= 0x1000 || (p[0x23] | p[0x24] << 8) != q0)
			continue;
		s_il_pc = (uint16_t)a;
		s_il_q0 = q0;
		s_il_q1 = q1;
		s_il_p0 = p0;
		s_il_p1 = p1;
		return;
	}
}

// the 6502 at L (its opcode fetched): with the idle pass ahead (nothing pending, the queues empty) 1 + the latch
// flag, else 0
static int il_at(void)
{
	const m6502_t *c = &s_snd;
	if (c->nmi_pending || c->irq_state || c->waiting || c->halted)
		return 0;
	const int pend = s_main_pending != 0;
	if ((!pend && s_sram[s_il_q0] != s_sram[s_il_q1]) || s_sram[s_il_p0] != s_sram[s_il_p1])
		return 0;
	return 1 + pend;
}

// the model: the clock where run_until(target) would stop (the first boundary at or after target)
static void il_advance(int64_t target)
{
	if (target <= s_il_v)
		return;
	const int per = s_il_per[s_il_pend];
	int d = (int)(target - s_il_h);
	while (d > per) {
		d -= per;
		s_il_h += per;
	}
	int b = per;
	if (d == 0)
		b = 0;
	else
		for (int i = 0; i < s_il_m[s_il_pend]; i++)
			if (s_il_b[s_il_pend][i] >= d) {
				b = s_il_b[s_il_pend][i];
				break;
			}
	if (b == per) {
		s_il_h += per;
		b = 0;
	}
	s_il_v = s_il_h + b;
}

// the 6502 brought to the model's point (whole passes skipped, then stepped)
static void snd_catch_up(void)
{
	if (!s_snd_idle)
		return;
	s_snd_idle = 0;
	m6502_t *c = &s_snd;
	c->cycles = s_il_h;   // (s_il_h - s_il_c0: whole passes)
	while (c->cycles < s_il_v)
		m6502_step(c);
}

// an event the idle 6502 depends on (before it changes)
static void snd_event(void)
{
	snd_catch_up();
	s_il_ev++;
	s_il_rec = 0;
}

// the slice's run of the 6502 (m6502_run_until's), left at L on the model when it can
static void snd_run(int64_t target)
{
	if (s_snd_idle) {
		il_advance(target);
		return;
	}
	m6502_t *c = &s_snd;
	if (!s_il_pc) {
		m6502_run_until(c, target);
		return;
	}
	while (c->cycles < target) {
		if (c->halted || (c->waiting && !c->nmi_pending && !c->irq_state)) {
			c->cycles = target;
			return;
		}
		const int head = c->pc == (uint16_t)(s_il_pc + 1) && c->ir == 0xa5 && c->inst_state == -1;
		const int at = head ? il_at() : 0;
		if (head && !at)
			s_il_rec = 0;
		else if (at) {
			const int pend = at - 1;
			if (s_il_rec && s_il_rpend == pend && s_il_rev == s_il_ev) {   // a whole idle pass since the last arrival
				const int per = (int)(c->cycles - s_il_rc0);
				if (!s_il_per[pend] && per < 256 && s_il_rn <= IL_MAXB) {
					s_il_per[pend] = per;
					s_il_m[pend] = s_il_rn;
					memcpy(s_il_b[pend], s_il_rb, sizeof(s_il_rb));
				}
				if (s_il_per[pend] == per) {   // (the state at L a fixed point: on the model from here)
					s_il_fpv[pend] = s_il_fpev + 1;
					s_il_fpp[pend] = c->p;
				}
			}
			// the fixed point already (its flags seen this frame, the registers as a pass leaves them)
			if (s_il_per[pend] && s_il_fpv[pend] == s_il_fpev + 1 && c->p == s_il_fpp[pend] && c->a == 2 &&
			    c->x == s_sram[s_il_p0] && (pend || c->y == s_sram[s_il_q0]) && !(s_sram[2] & 1)) {
				s_snd_idle = 1;
				s_il_pend = pend;
				s_il_c0 = s_il_h = s_il_v = c->cycles;
				il_advance(target);
				return;
			}
			s_il_rec = 1;
			s_il_rpend = pend;
			s_il_rev = s_il_ev;
			s_il_rc0 = c->cycles;
			s_il_rn = 0;
		} else if (s_il_rec) {
			const int64_t off = c->cycles - s_il_rc0;
			if (s_il_rn < IL_MAXB && off < 256)
				s_il_rb[s_il_rn++] = (uint8_t)off;
			else
				s_il_rec = 0;
		}
		m6502_step(c);
	}
}

// ---- interrupts ----
static void update_interrupts(void)
{
	t11_set_line(&s_cpu, T11_CP3, s_video_int);
	t11_set_line(&s_cpu, T11_CP2, s_scanline_int);
	t11_set_line(&s_cpu, T11_CP1, s_p2portwr);
	t11_set_line(&s_cpu, T11_CP0, s_p2portrd);
	t11_stop(&s_cpu);   // (the line's change synchronizes: the T-11 checks it when it runs again)
}

// ---- sound control ----
static void mixer_w(uint8_t data)
{
	double rtop = 1.0 / (1.0 / 100 + 1.0 / 100), rbott = 0;
	if (!(data & 1)) rbott += 1.0 / 100;
	if (!(data & 2)) rbott += 1.0 / 47;
	if (!(data & 4)) rbott += 1.0 / 22;
	double gain = rbott == 0 ? 1.0 : (1.0 / rbott) / (rtop + 1.0 / rbott);
	s_g_ym = (int)(gain * 0.60 * 1024 + 0.5);
	rbott = 0;
	if (!(data & 8)) rbott += 1.0 / 47;
	if (!(data & 16)) rbott += 1.0 / 22;
	gain = rbott == 0 ? 1.0 : (1.0 / rbott) / (rtop + 1.0 / rbott);
	s_g_pk = (int)(gain * 1.35 * 1024 + 0.5);
	rbott = 0;
	if (!(data & 32)) rbott += 1.0 / 100;
	if (!(data & 64)) rbott += 1.0 / 47;
	if (!(data & 128)) rbott += 1.0 / 22;
	gain = rbott == 0 ? 1.0 : (1.0 / rbott) / (rtop + 1.0 / rbott);
	s_g_tms = (int)(gain * 0.75 * 1024 + 0.5);
}

static void sndrst_6502_w(uint8_t data)
{
	if ((data & 1) == s_sound_reset_state)
		return;
	s_sound_reset_state = data & 1;
	s_ym_rst = s_sound_reset_state;   // (ym2151 reset_w)
	if (!s_sound_reset_state)
		return;
	rbx_ym_reset(0);   // (reset_w(1): the chip reset)
	if (s_has_tms) {
		tms_sync();
		tms5220_reset(&s_tms);
	}
	mixer_w(0);
}

static void switch_6502_w(uint8_t data)
{
	if (s_has_tms) {
		const uint32_t divider = 16u - (12u | ((data >> 5) & 1));
		const uint32_t clk = TMS_BASE / divider / 2;
		if (clk != s_tms_clock) {
			tms_sync();
			s_tms_clock = clk;
			tms5220_set_clock(&s_tms, clk);
		}
	}
}

static void sound_reset_w(uint8_t data)
{
	snd_event();
	if (data & 1) {   // the sound CPU held in reset
		s_snd_reset = 1;
	} else if (s_snd_reset) {
		s_snd_reset = 0;
		m6502_reset(&s_snd);
		m6502_set_nmi(&s_snd, s_snd_pending);
	}
	sndrst_6502_w(0);
	switch_6502_w(0);
}

// ---- 720's controls (leta_r) ----
static uint8_t leta_r(int offset)
{
	if (offset <= 1 && s_pedal_count == -1) {
		switch (rbx_port_read(s_port_sel) & 3) {
		case 0: break;
		case 1: {   // fake joystick
			const int ax = (int)(rbx_port_read(s_port_fjx) & 0xff) - 128, ay = (int)(rbx_port_read(s_port_fjy) & 0xff) - 128;
			double angle = s_joy_last_angle;
			if (ax < -32 || ax > 32 || ay < -32 || ay > 32)
				angle = atan2((double)ax, (double)ay) * (180.0 / 3.14159265358979323846);
			if (s_joy_last_angle < -90 && angle > 90)
				s_joy_rotations--;
			else if (s_joy_last_angle > 90 && angle < -90)
				s_joy_rotations++;
			s_joy_last_angle = angle;
			if (offset == 0)
				return (angle >= -5.0 && angle <= 5.0) ? 0xff : 0x00;
			return (uint8_t)((s_joy_rotations * 144 + (int)(angle * 144.0 / 360.0)) & 0xff);
		}
		case 2: {   // fake spinner
			const uint32_t rc = rbx_port_read(s_port_fsp) & 0xffff;
			if (rc != s_spin_last) {
				int32_t diff;
				if (s_spin_last > 0xc000 && rc < 0x03ff)
					diff = (int32_t)(rc + (0xffff - s_spin_last) + 1);
				else if (rc > 0xc000 && s_spin_last < 0x03ff)
					diff = (int32_t)s_spin_last - (int32_t)(0xffff - rc) - 1;
				else
					diff = (int32_t)(rc - s_spin_last);
				s_spin_last = rc;
				if (diff < 0) {
					for (int i = 0; i > diff; i--) {
						if (--s_spin_pos < 0)
							s_spin_pos = 143;
						else if (s_spin_pos == 2 || s_spin_pos == 3 || s_spin_pos == 141 || s_spin_pos == 142)
							s_spin_center--;
					}
				} else {
					for (int i = 0; i < diff; i++) {
						if (++s_spin_pos > 143)
							s_spin_pos = 0;
						else if (s_spin_pos == 2 || s_spin_pos == 3 || s_spin_pos == 141 || s_spin_pos == 142)
							s_spin_center++;
					}
				}
			}
			return (uint8_t)(offset == 0 ? s_spin_center & 0xff : rc & 0xff);
		}
		default: return 0xff;
		}
	}
	return (uint8_t)rbx_port_read(s_port_leta[offset]);
}

// ---- the sound CPU ----
static uint8_t snd_r(void *ctx, uint16_t a)
{
	(void)ctx;
	switch (a & 0x0070) {
	case 0x00: return pokey_rd(0, a & 0x0f);
	case 0x10: return leta_r(a & 3);
	case 0x30: return pokey_rd(1, a & 0x0f);
	case 0x40: {   // IN1
		uint8_t v = (uint8_t)rbx_port_read(s_port_in1);
		v = (uint8_t)((v & ~3u) | (s_snd_pending ? 1 : 0) | (s_main_pending ? 2 : 0));
		if (s_has_tms) {
			tms_sync();
			v = (uint8_t)((v & ~4u) | (tms5220_readyq_r(&s_tms) ? 4 : 0));
		}
		return v;
	}
	case 0x50: return rbx_ym_read(0, a & 1);
	case 0x60:   // sound_6502_r
		s_p2portrd = (s_int_enable >> 0) & 1;
		update_interrupts();
		s_snd_pending = 0;
		m6502_set_nmi(&s_snd, 0);
		return s_soundlatch;
	default: return 0;
	}
}

static void snd_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	switch (a & 0x0070) {
	case 0x00: pokey_wr(0, a & 0x0f, v); return;
	case 0x30: pokey_wr(1, a & 0x0f, v); return;
	case 0x50:
		if (s_ym_rst)
			rbx_ym_write(0, a & 1, v);
		return;
	case 0x70: break;
	default: return;
	}
	switch (a & 0x0e) {
	case 0x0:
		if (s_has_tms) {
			tms_sync();
			tms5220_data_w(&s_tms, v);
		}
		break;
	case 0x2:
		if (s_has_tms) {
			tms_sync();
			tms5220_wsq_w(&s_tms, 1 - (a & 1));
		}
		break;
	case 0x4:   // sound_6502_w
		s_p2portwr = (s_int_enable >> 1) & 1;
		update_interrupts();
		s_mainlatch = v;
		s_main_pending = 1;
		break;
	case 0x6: break;   // coin counters
	case 0x8: m6502_set_irq(&s_snd, 0); break;
	case 0xa: mixer_w(v); break;
	case 0xc: switch_6502_w(v); break;
	case 0xe: sndrst_6502_w(v); break;
	}
}

static void pokey_sync(void)
{
	const int64_t now = (s_snd_idle ? s_il_v : s_snd.cycles) - s_snd_cyc0;   // (the idle model's clock)
	if (now <= s_pk_done)
		return;
	const uint32_t rate = pokey_rate(&s_pokey[0]);
	const int64_t want = rbx_div64_small((uint64_t)now * rate, SND_CLOCK);
	const int64_t have = rbx_div64_small((uint64_t)s_pk_done * rate, SND_CLOCK);
	s_pk_done = now;
	int n = (int)(want - have);
	if (s_pk_n + n > s_pk_cap)
		n = s_pk_cap - s_pk_n;
	if (n <= 0)
		return;
	if (!s_pk_sync)
		pk_push(PK_RENDER | (uint32_t)n, (uint32_t)s_pk_n);   // (pk_job)
	else {
		const unsigned pa = rbx_prof_enter(SY_PA_POKEY);
		pokey_render(&s_pokey[0], s_pk_buf[0] + s_pk_n, n);
		pokey_render(&s_pokey[1], s_pk_buf[1] + s_pk_n, n);
		rbx_prof_leave(pa);
	}
	s_pk_n += n;
	s_pk_tot += (uint64_t)n;
}

// the POKEYs' reads: their samples done first (the worker's queue), then on this thread
// The pots' scan (ADR-462): no pot is connected here (pot_set 0: every POTx 228), so a POTn read gives the scan
// counter, min(it, 228). POTGO (and a reset) sets it to 0; while the chip runs (SKCTL's reset bits on) it counts the
// 15 kHz prescaler's ticks (one when the prescaler, counting the chip's clocks, reaches 114), or every clock in paddle
// mode, up to 228; stopped, it holds and the prescaler is cleared. The chip advances 28 clocks a sample queued
// (pokey_sync), and the writes land between samples: so this thread follows the counter and the prescaler from the
// writes and the samples queued (taken from the chip itself at a reset or a state load), and a pot read is answered
// without waiting for the worker (the same value; RBX_SY2_PGCHK checks each against the chip)
typedef struct { uint64_t at; uint32_t pre; uint32_t cnt; uint8_t skctl; } sy_pot;
static sy_pot s_pot[2];

// the counter (and the prescaler) at the samples queued so far
static void pot_now(sy_pot *q)
{
	const uint64_t e = (s_pk_tot - q->at) * POKEY_DIVIDER;
	q->at = s_pk_tot;
	if (!(q->skctl & 0x03) || !e)
		return;
	uint64_t t;
	if (q->skctl & 0x04)   // (paddle mode: every clock)
		t = e;
	else
		t = (q->pre + e) / 114u;
	q->pre = (uint32_t)((q->pre + e) % 114u);
	q->cnt = (uint32_t)(q->cnt + t > 228 ? 228 : q->cnt + t);
}

// from the chip (its jobs done)
static void pot_take(int chip)
{
	sy_pot *q = &s_pot[chip];
	q->at = s_pk_tot;
	q->pre = (uint32_t)s_pokey[chip].clock_cnt[2];   // (pokey.c's CLK_114)
	q->cnt = s_pokey[chip].pot_counter;
	q->skctl = s_pokey[chip].SKCTL;
}

static uint8_t pokey_rd(int chip, int reg)
{
	if (reg == 8 && !s_pk_sync)   // (ALLPOT: the DIP switches through allpot_r, nothing of the chip's state)
		return chip ? pokey_pot1(NULL) : pokey_pot0(NULL);
	pokey_sync();
	if (reg < 8 && !s_pk_sync && !s_pokey[chip].pot_set) {
		sy_pot *q = &s_pot[chip];
		pot_now(q);
		const uint8_t v = (uint8_t)q->cnt;
		if (s_pg_chk) {
			pk_wait();
			const uint8_t r = pokey_read(&s_pokey[chip], reg);
			if (r != v)
				fprintf(stderr, "atarisy2: pot read %d.%d %u, the chip %u\n", chip, reg, v, r);
		}
		return v;
	}
	if (!s_pk_sync) {
		const unsigned pa = rbx_prof_enter(SY_PA_PKWAIT);
		pk_wait();
		rbx_prof_leave(pa);
	}
	return pokey_read(&s_pokey[chip], reg);
}
static void pokey_wr(int chip, int reg, uint8_t v)
{
	pokey_sync();
	sy_pot *q = &s_pot[chip];
	if (reg == 0x0f) {   // SKCTL (stopped: the prescaler cleared, the counter held)
		pot_now(q);
		if (v != q->skctl && !(v & 0x03))
			q->pre = 0;
		q->skctl = v;
	} else if (reg == 0x0b && (q->skctl & 0x03)) {   // POTGO (a no-op with the chip stopped)
		pot_now(q);
		q->cnt = 0;
	}
	if (!s_pk_sync)
		pk_push(PK_WRITE | (uint32_t)chip << 4 | (uint32_t)reg, v);
	else
		pokey_write(&s_pokey[chip], reg, v);
}

static void tms_sync(void)
{
	if (!s_has_tms)
		return;
	const int64_t now = (s_snd_idle ? s_il_v : s_snd.cycles) - s_snd_cyc0;   // (the idle model's clock)
	if (now <= s_tms_last)
		return;
	s_tms_acc += (uint64_t)(now - s_tms_last) * s_tms_clock;
	s_tms_last = now;
	const uint32_t clocks = (uint32_t)(s_tms_acc / SND_CLOCK);
	s_tms_acc -= (uint64_t)clocks * SND_CLOCK;
	s_tms_frac += clocks;
	int n = (int)(s_tms_frac / 80);
	s_tms_frac -= (uint32_t)n * 80;
	if (s_tms_n + n > s_tms_cap)
		n = s_tms_cap - s_tms_n;
	if (n <= 0)
		return;
	const unsigned pa = rbx_prof_enter(SY_PA_TMS);
	tms5220_render(&s_tms, s_tms_buf + s_tms_n, n);
	rbx_prof_leave(pa);
	s_tms_n += n;
}

static uint8_t pokey_pot0(void *ctx) { (void)ctx; return (uint8_t)rbx_port_read(s_port_dsw[0]); }
static uint8_t pokey_pot1(void *ctx) { (void)ctx; return (uint8_t)rbx_port_read(s_port_dsw[1]); }

// ---- the slapstic and the view ----
static void map_view(void)
{
	for (int p = 0x20; p < 0x40; p++) {
		uint8_t *m = NULL;
		switch (s_slap.current_bank & 3) {
		case 0: m = p < 0x38 ? (uint8_t *)s_alpha + (p - 0x20) * 256 : (uint8_t *)s_mob + (p - 0x38) * 256; break;
		case 2: m = (uint8_t *)s_pft + (p - 0x20) * 256; break;
		case 3: m = (uint8_t *)s_pfb + (p - 0x20) * 256; break;
		default: break;
		}
		s_cpu.rpage[p] = m;
		s_cpu.wpage[p] = (p == 0x38 && (s_slap.current_bank & 3) == 0) ? NULL : m;   // (the MO's first page through the handler: entry 0's link)
	}
}

static void slap_tap(void *ctx, uint16_t a)
{
	(void)ctx;
	const uint8_t old = s_slap.current_bank;
	slapstic_access(&s_slap, a);
	s_cpu.tap_all = s_slap.state != 0;   // (S_IDLE: only the range's accesses matter)
	if (s_slap.current_bank != old)
		map_view();
}

// ---- video ----
static uint32_t pal_rgb(uint16_t raw)
{
	static const int ZB = 115, Z3 = 78, Z2 = 37, Z1 = 17, Z0 = 9;
	static const int it[16] = { 0, ZB + Z0, ZB + Z1, ZB + Z1 + Z0, ZB + Z2, ZB + Z2 + Z0, ZB + Z2 + Z1, ZB + Z2 + Z1 + Z0,
	                            ZB + Z3, ZB + Z3 + Z0, ZB + Z3 + Z1, ZB + Z3 + Z1 + Z0, ZB + Z3 + Z2, ZB + Z3 + Z2 + Z0,
	                            ZB + Z3 + Z2 + Z1, ZB + Z3 + Z2 + Z1 + Z0 };
	static const int ct[16] = { 0x0, 0x3, 0x4, 0x5, 0x6, 0x7, 0x8, 0x9, 0xa, 0xb, 0xc, 0xd, 0xe, 0xe, 0xf, 0xf };
	const int i = it[raw & 15];
	const uint32_t r = (uint32_t)((ct[(raw >> 12) & 15] * i) >> 4) & 0xff;
	const uint32_t g = (uint32_t)((ct[(raw >> 8) & 15] * i) >> 4) & 0xff;
	const uint32_t b = (uint32_t)((ct[(raw >> 4) & 15] * i) >> 4) & 0xff;
	return r << 16 | g << 8 | b;
}

// The drawing in pieces (ADR-463): the motion objects of all the recorded pieces (one task: the MO state is shared)
// and the playfield in 4 bands first, then the merge and the alphanumerics in 8 bands; the tasks are taken by the
// render thread and by threads waiting for it (render_help). The same pixels as drawing piece by piece: a piece's
// objects are clipped to its own lines
#define PF_BANDS 4
#define MG_BANDS 8
#define TASKS (1 + PF_BANDS + MG_BANDS)
static uint8_t *s_prif;            // the playfield's priority per pixel (VIS_W x VIS_H, render's)
static int16_t s_lseg[VIS_H];      // the piece drawing each line (-1: none)
static const sy_list *s_dl;        // the list being drawn
static uint16_t *s_dfb;
static int s_dpitch;
static int s_task_next, s_p1_left, s_left, s_active, s_helpers;

static void mo_all(void)
{
	for (int i = 0; i < s_dl->n; i++) {
		const sy_seg *sg = &s_dl->seg[i];
		amo_draw(&s_mo, s_dl->ram + (size_t)i * SEG_WORDS + SEG_MO, NULL, s_mobm, VIS_W, 0, VIS_W - 1, sg->y0, sg->y1);
	}
}

static void pf_lines(int y0, int y1)
{
	const rbx_gfx *pg = &s_gpf;
	for (int y = y0; y <= y1; y++) {
		const int si = s_lseg[y];
		if (si < 0)
			continue;
		const sy_seg *sg = &s_dl->seg[si];
		const uint16_t *pf = s_dl->ram + (size_t)si * SEG_WORDS + SEG_PF;
		const uint32_t bank0 = (uint32_t)sg->tb0 << 10, bank1 = (uint32_t)sg->tb1 << 10;
		uint16_t *d = s_dfb + y * s_dpitch;
		uint8_t *pr = s_prif + y * VIS_W;
		// the playfield (128x64 tiles, by rows)
		const int ty = (y + sg->scrolly) & 511, py = ty & 7;
		const int row = ty >> 3;
		int x = 0, tx = sg->scrollx & 1023;
		while (x < VIS_W) {
			const int idx = row * 128 + (tx >> 3);
			const uint16_t data = pf[idx & 0x1fff];
			const uint32_t code = rbx_wrap(((data >> 10) & 1 ? bank1 : bank0) | (data & 0x3ff), pg->count);
			const uint16_t color = (uint16_t)(128 + ((data >> 11) & 7) * 16);
			const uint8_t pri = (uint8_t)((~data >> 14) & 3);
			const uint8_t *src = pg->pix + code * 64 + py * 8;
			const int px0 = tx & 7;
			int n = 8 - px0;
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int k = 0; k < n; k++) {
				d[x + k] = (uint16_t)(color + src[px0 + k]);
				pr[x + k] = pri;
			}
			x += n;
			tx = (tx + n) & 1023;
		}
	}
}

static void merge_lines(int y0, int y1)
{
	const rbx_gfx *ag = &s_gal;
	for (int y = y0; y <= y1; y++) {
		const int si = s_lseg[y];
		if (si < 0)
			continue;
		const uint16_t *alpha = s_dl->ram + (size_t)si * SEG_WORDS + SEG_AL;
		uint16_t *d = s_dfb + y * s_dpitch;
		const uint8_t *pr = s_prif + y * VIS_W;
		// merge the motion objects
		const uint16_t *mo = s_mobm + y * VIS_W;
		for (int xx = 0; xx < VIS_W; xx++) {
			const uint16_t m = mo[xx];
			if (m == 0xffff)
				continue;
			if (((m >> AMO_PRIORITY_SHIFT) + pr[xx]) & 2) {
				if (!(d[xx] & 0x08))
					d[xx] = (uint16_t)(m & 0x0fff);
			} else
				d[xx] = (uint16_t)(m & 0x0fff);
		}
		// the alphanumerics (64x48), pen 0 transparent
		const int arow = y >> 3, apy = y & 7;
		for (int col = 0; col < 64; col++) {
			const uint16_t data = alpha[arow * 64 + col];
			const uint32_t code = rbx_wrap(data & 0x3ff, ag->count);
			if (!ag->used[code])
				continue;
			const uint16_t color = (uint16_t)(64 + ((data >> 13) & 7) * 4);
			const uint8_t *src = ag->pix + code * 64 + apy * 8;
			uint16_t *dd = d + col * 8;
			for (int k = 0; k < 8; k++)
				if (src[k])
					dd[k] = (uint16_t)(color + src[k]);
		}
	}
}

static void run_task(int t)
{
	if (t == 0)
		mo_all();
	else if (t <= PF_BANDS) {
		const int b = t - 1;
		pf_lines(VIS_H * b / PF_BANDS, VIS_H * (b + 1) / PF_BANDS - 1);
	} else {
		const int b = t - 1 - PF_BANDS;
		while (__atomic_load_n(&s_p1_left, __ATOMIC_ACQUIRE) > 0)   // (the merge needs the first phase whole)
			;
		merge_lines(VIS_H * b / MG_BANDS, VIS_H * (b + 1) / MG_BANDS - 1);
	}
	if (t <= PF_BANDS)
		__atomic_sub_fetch(&s_p1_left, 1, __ATOMIC_ACQ_REL);
	__atomic_sub_fetch(&s_left, 1, __ATOMIC_ACQ_REL);
}

static int take_tasks(int one, int owner)
{
	int did = 0;
	for (;;) {
		// (a helper does not wait for the first phase: it leaves the merge bands to the render thread until then)
		if (!owner && __atomic_load_n(&s_task_next, __ATOMIC_ACQUIRE) > PF_BANDS &&
		    __atomic_load_n(&s_p1_left, __ATOMIC_ACQUIRE) > 0)
			break;
		const int t = __atomic_fetch_add(&s_task_next, 1, __ATOMIC_ACQ_REL);
		if (t >= TASKS)
			break;
		run_task(t);
		did = 1;
		if (one)
			break;
	}
	return did;
}

// the recorded pieces into fb (render's)
static void draw_list(const sy_list *l, uint16_t *fb, int pitch)
{
	for (int y = 0; y < VIS_H; y++)
		s_lseg[y] = -1;
	for (int i = 0; i < l->n; i++)
		for (int y = l->seg[i].y0; y <= l->seg[i].y1; y++)
			if (y >= 0 && y < VIS_H)
				s_lseg[y] = (int16_t)i;
	s_dl = l;
	s_dfb = fb;
	s_dpitch = pitch;
	__atomic_store_n(&s_task_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_p1_left, 1 + PF_BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_left, TASKS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_active, 1, __ATOMIC_SEQ_CST);
	take_tasks(0, 1);
	while (__atomic_load_n(&s_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int sy_render_help(int helper)
{
	const int one = helper & 0x100;
	helper &= 0xff;
	// (helper 2, the frontend's on CPU3, shares that core with the POKEYs' worker: only the waiting emulation thread)
	if (helper != 1 || !__atomic_load_n(&s_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_active, __ATOMIC_SEQ_CST))
		did = take_tasks(one, 0);
	__atomic_sub_fetch(&s_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

static void update_partial(int vpos)
{
	if (vpos > VIS_H - 1)
		vpos = VIS_H - 1;
	if (vpos <= s_last_drawn)
		return;
	const unsigned pa = rbx_prof_enter(SY_PA_DRAW);
	sy_list *l = &s_list[s_rec];
	if (l->n == l->cap) {   // (grown here: render has the other list)
		const int cap = l->cap ? l->cap * 2 : 4;
		sy_seg *ns = (sy_seg *)realloc(l->seg, sizeof(sy_seg) * (size_t)cap);
		uint16_t *nr = ns ? (uint16_t *)realloc(l->ram, sizeof(uint16_t) * SEG_WORDS * (size_t)cap) : NULL;
		if (ns)
			l->seg = ns;
		if (!nr) {   // (out of memory: the piece is lost, the lines keep the last frame's)
			rbx_prof_leave(pa);
			s_last_drawn = vpos;
			return;
		}
		l->ram = nr;
		l->cap = cap;
	}
	sy_seg *sg = &l->seg[l->n];
	uint16_t *r = l->ram + (size_t)l->n * SEG_WORDS;
	l->n++;
	sg->y0 = s_last_drawn + 1;
	sg->y1 = vpos;
	sg->scrollx = s_scrollx;
	sg->scrolly = s_scrolly;
	sg->tb0 = s_tile_bank[0];
	sg->tb1 = s_tile_bank[1];
	memcpy(r + SEG_PF, s_pft, 0x2000);
	memcpy(r + SEG_PF + 0x1000, s_pfb, 0x2000);
	memcpy(r + SEG_AL, s_alpha, sizeof(s_alpha));
	memcpy(r + SEG_MO, s_mob, sizeof(s_mob));
	rbx_prof_leave(pa);
	s_last_drawn = vpos;
}

static void xscroll_w(uint16_t data, uint16_t mask)
{
	const uint16_t n = (uint16_t)((s_xscroll & ~mask) | (data & mask));
	if (n != s_xscroll)
		update_partial(s_line);
	s_scrollx = n >> 6;
	s_tile_bank[0] = n & 0x0f;
	s_xscroll = n;
}

static void yscroll_w(uint16_t data, uint16_t mask)
{
	const uint16_t n = (uint16_t)((s_yscroll & ~mask) | (data & mask));
	if (n != s_yscroll)
		update_partial(s_line);
	if (!(n & 0x10))
		s_scrolly = (n >> 6) - s_line;
	else
		s_yreset = n >> 6;
	s_tile_bank[1] = n & 0x0f;
	s_yscroll = n;
}

// ---- main bus ----
static void set_bank(int offset, uint8_t b)
{
	s_bank[offset] = b;
	uint8_t *base = s_rom + 0x10000 + (uint32_t)b * 0x2000;
	for (int p = 0; p < 0x20; p++)
		s_cpu.rpage[0x40 + offset * 0x20 + p] = base + p * 256;
}

static void bankselect_w(int offset, uint16_t data)
{
	uint8_t b = (uint8_t)(((data >> 10) & 077) ^ 3);
	b = (uint8_t)((b & 0x30) | ((b & 2) << 2) | ((b & 1) << 2) | ((b & 8) >> 2) | ((b & 4) >> 2));   // bitswap 5,4,1,0,3,2
	set_bank(offset, b);
}

static uint16_t main_read16(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0x2000 && a < 0x4000)
		return 0xffff;   // (view 1: unmapped)
	switch (a & 0xfc00) {
	case 0x1400:
		if (a < 0x1480)
			return (uint16_t)(0xff00 | adc0808_data_r(&s_adc));
		return 0xffff;
	case 0x1800: {
		uint16_t v = (uint16_t)rbx_port_read(s_port_in0);
		return (uint16_t)((v & ~0x30u) | (s_main_pending ? 0x10 : 0) | (s_snd_pending ? 0x20 : 0));
	}
	case 0x1c00:   // sound_r
		snd_event();   // (the latch flag the idle 6502 reads)
		s_p2portwr = 0;
		update_interrupts();
		s_main_pending = 0;
		return (uint16_t)(0xff00 | s_mainlatch);
	default: return 0xffff;
	}
}

static uint8_t main_read8(void *ctx, uint16_t a)
{
	const uint16_t v = main_read16(ctx, (uint16_t)(a & ~1u));
	return (uint8_t)(a & 1 ? v >> 8 : v);
}

static void main_write16m(uint16_t a, uint16_t v, uint16_t mask)
{
	if (a >= 0x3800 && a < 0x4000) {   // spriteram_w (view 0)
		if ((s_slap.current_bank & 3) != 0)
			return;
		const int off = (a - 0x3800) >> 1;
		if (off == 3)
			update_partial(s_line);
		s_mob[off] = (uint16_t)((s_mob[off] & ~mask) | (v & mask));
		return;
	}
	if (a < 0x1400 || a >= 0x1800)
		return;   // (ROM, the unmapped view, the watchdog)
	const int lo = (mask & 0x00ff) != 0;
	if (a < 0x1480) {
		bankselect_w((a >> 1) & 1, v);
	} else if (a < 0x1500) {
		if (lo) {
			s_adc.addr = (uint8_t)((a >> 1) & 7);
			adc0808_start(&s_adc, (a >> 1) & 7);
		}
	} else if (a < 0x1580) {
	} else if (a < 0x15a0) {
		if (lo) {
			s_p2portrd = 0;
			update_interrupts();
		}
	} else if (a < 0x15c0) {
		if (lo)
			sound_reset_w((uint8_t)v);
	} else if (a < 0x15e0) {
		if (lo) {
			s_scanline_int = 0;
			update_interrupts();
		}
	} else if (a < 0x1600) {
		if (lo) {
			s_video_int = 0;
			update_interrupts();
		}
	} else if (a < 0x1680) {
		if (lo)
			s_int_enable = (uint8_t)v;
	} else if (a < 0x1700) {
		if (lo) {   // the sound command
			snd_event();
			s_soundlatch = (uint8_t)v;
			s_snd_pending = 1;
			m6502_set_nmi(&s_snd, 1);
			s_pq = 2000;   // (200 us)
			t11_stop(&s_cpu);
		}
	} else if (a < 0x1780)
		xscroll_w(v, mask);
	else
		yscroll_w(v, mask);
}

static void main_write16(void *ctx, uint16_t a, uint16_t v) { (void)ctx; main_write16m(a, v, 0xffff); }
static void main_write8(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a & 1)
		main_write16m((uint16_t)(a & ~1u), (uint16_t)(v << 8), 0xff00);
	else
		main_write16m(a, v, 0x00ff);
}

// ---- the ADC's inputs ----
static void adc_advance(int t11clocks)
{
	s_adc_frac += t11clocks;
	const int n = s_adc_frac >> 4;   // (625 kHz)
	s_adc_frac &= 15;
	if (adc0808_advance(&s_adc, n)) {
		const int ch = s_adc.addr;
		uint8_t v = 0xff;
		if (ch < 4) {
			v = (uint8_t)rbx_port_read(s_port_adc[ch]);
			if (s_pedal_count > 0 && rbx_port_has(s_port_adc[ch], RBX_IPT_PEDAL))
				v ^= 0xff;   // (PORT_INVERT)
		}
		s_adc.sar = v;
	}
}

// ---- frame ----
static int s_sq_step;
static uint32_t s_sq_q, s_sq_r;
static void run_cpus(int cycles)
{
	while (cycles > 0) {
		int step = s_pq > 0 ? 20 : 100;
		if (step > cycles)
			step = cycles;
		cycles -= step;
		s_mdebt += step;
		rbx_prof_set(SY_PA_T11);
		while (s_mdebt > 0)
			s_mdebt -= t11_execute(&s_cpu, (int)s_mdebt);
		if (s_pq > 0)
			s_pq = s_pq > step ? s_pq - step : 0;
		adc_advance(step);
		s_sirq_acc += step;
		if (s_sirq_acc >= SIRQ_PERIOD) {
			s_sirq_acc -= SIRQ_PERIOD;
			if (!s_snd_reset) {
				snd_event();
				m6502_set_irq(&s_snd, 1);
			}
		}
		// (the 6502's clocks: step x 14318181 / 80000000 carried in s_sacc, below 80000000; the step's quotient and
		// remainder kept for the next same step, without a 64-bit divide)
		if (step != s_sq_step) {
			const uint64_t x = (uint64_t)step * 14318181u;
			s_sq_step = step;
			s_sq_q = (uint32_t)(x / 80000000u);
			s_sq_r = (uint32_t)(x - (uint64_t)s_sq_q * 80000000u);
		}
		uint32_t sc = s_sq_q;
		s_sacc += s_sq_r;
		if (s_sacc >= 80000000u) {
			s_sacc -= 80000000u;
			sc++;
		}
		if (s_snd_reset)
			s_snd.cycles += sc;
		else {
			rbx_prof_set(SY_PA_6502);
			snd_run((s_snd_idle ? s_il_v : s_snd.cycles) + sc);
		}
	}
}

static void capture(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 0x100; i++)
		s_snap_pal[i] = pal_rgb(s_pal[i]);
	s_rec ^= 1;   // (render draws the list just recorded)
	s_list[s_rec].n = 0;
	rbx_video_frame_done();
}

static void sy_render(void)
{
	const sy_list *l = &s_list[s_rec ^ 1];
	draw_list(l, rbx_video.bitmap, rbx_video.pitch);
	memcpy(rbx_video.palette, s_snap_pal, sizeof(s_snap_pal));
}

static void sy_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	snd_event();   // (the ports read at $1840 may have changed: the flags of the fixed point too)
	s_il_fpev++;
	s_snd_cyc0 = s_snd.cycles;
	s_pk_done = s_tms_last = 0;
	s_pk_n = s_tms_n = 0;
	s_last_drawn = -1;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == 0 && s_yreset >= 0) {   // reset_yscroll_callback
			s_scrolly = s_yreset;
			s_yreset = -1;
		}
		if ((line & 63) == 0) {   // the 32V interrupt
			s_scanline_int = (s_int_enable >> 2) & 1;
			update_interrupts();
		}
		if (line == VIS_H) {
			update_partial(VIS_H - 1);
			capture();
			s_video_int = (s_int_enable >> 3) & 1;
			update_interrupts();
		}
		run_cpus(LINE_CYC);
		// (the POKEYs' samples queued every 128 lines besides the 6502's accesses, so the worker is ahead when the
		// 6502 reads the pots (twice a frame, a wait for all queued). Not finer: their silent loop skip needs long
		// runs, in pieces of 8 lines they cost 3 times more)
		if ((line & 127) == 127 && !s_pk_sync)
			pokey_sync();
		rbx_prof_set(SY_PA_YM);
		// (YM_CLOCK / 25000 = 143 r 4545, without a divide; s_ymacc stays below 25000)
		s_ymacc += YM_CLOCK - 143u * 25000u;
		uint32_t yc = 143;
		if (s_ymacc >= 25000u) {
			s_ymacc -= 25000u;
			yc++;
		}
		s_ym_n += rbx_ym_advance_lr(0, yc, s_ym_l + s_ym_n, s_ym_r + s_ym_n, s_ym_cap - s_ym_n);
	}
	rbx_prof_set(SY_PA_6502);
	snd_event();   // (the 6502's clock real at the frame's end)
	pokey_sync();
	tms_sync();
	if (!s_pk_sync) {
		rbx_prof_set(SY_PA_PKWAIT);
		pk_wait();   // (the POKEYs' samples done)
		if (++s_pk_frames == 1800) {   // (a log line every 30 s: who did the POKEYs' work)
			if (rbx_aux2_threaded())
				rbx_log("atarisy2: POKEY batches by the worker %u, finished here %u\n", s_pk_got, s_pk_took);
			s_pk_frames = 0;
			s_pk_got = s_pk_took = 0;
		}
	}
	rbx_prof_set(SY_PA_MIX);
	if (!s_ym_sync)
		rbx_ym_async_take_lr(0, s_ym_l, s_ym_r, s_ym_n);
	int pi = 0, pr = 0, ti = 0, tr = 0;
	for (int i = 0; i < s_ym_n; i++) {
		int32_t l = (int32_t)(((int64_t)s_ym_l[i] * s_g_ym) >> 10), r = (int32_t)(((int64_t)s_ym_r[i] * s_g_ym) >> 10);
		if (s_pk_n) {
			l += (s_pk_buf[0][pi] * s_g_pk) >> 10;
			r += (s_pk_buf[1][pi] * s_g_pk) >> 10;
		}
		if (s_tms_n) {
			const int32_t t = (s_tms_buf[ti] * s_g_tms) >> 10;
			l += t;
			r += t;
		}
		rbx_audio_put_stereo(l, r);
		for (pr += s_pk_n; pr >= s_ym_n; pr -= s_ym_n)
			pi++;
		for (tr += s_tms_n; tr >= s_ym_n; tr -= s_ym_n)
			ti++;
	}
	memset(s_ym_l, 0, sizeof(int32_t) * (size_t)s_ym_n);   // (rbx_ym_advance_lr adds into them)
	memset(s_ym_r, 0, sizeof(int32_t) * (size_t)s_ym_n);
	s_ym_n = 0;
	rbx_prof_set(RBX_PA_DRIVER);
}

// ---- init / reset ----
static void sy_reset(void)
{
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_alpha, 0, sizeof(s_alpha));
	memset(s_mob, 0, sizeof(s_mob));
	memset(s_pft, 0, 0x2000);
	memset(s_pfb, 0, 0x2000);
	memset(s_sram, 0, sizeof(s_sram));
	s_xscroll = s_yscroll = 0;
	s_scrollx = s_scrolly = 0;
	s_yreset = -1;
	s_tile_bank[0] = s_tile_bank[1] = 0;
	s_scanline_int = s_video_int = s_p2portwr = s_p2portrd = 0;
	s_soundlatch = s_mainlatch = 0;
	s_snd_pending = s_main_pending = 0;
	s_sound_reset_state = 0;
	s_ym_rst = 1;
	s_joy_last_angle = 90.0;
	s_joy_rotations = 0;
	s_spin_last = s_spin_center = 0;
	s_spin_pos = 0;
	adc0808_reset(&s_adc);
	s_adc_frac = 0;
	s_mdebt = 0;
	s_pq = 0;
	s_sacc = 0;
	s_sirq_acc = 0;
	s_ymacc = 0;
	s_line = 0;
	s_last_drawn = -1;
	// the T-11 (initial mode 0x36ff: PC 0x2000)
	t11_init(&s_cpu, 0x36ff);
	for (int p = 0; p < 0x10; p++)
		s_cpu.rpage[p] = s_cpu.wpage[p] = s_ram + p * 256;
	for (int p = 0x10; p < 0x14; p++)
		s_cpu.rpage[p] = s_cpu.wpage[p] = (uint8_t *)s_pal + (p & 1) * 256;
	for (int p = 0x14; p < 0x20; p++)
		s_cpu.rpage[p] = s_cpu.wpage[p] = NULL;
	for (int p = 0x40; p < 0x100; p++) {
		s_cpu.rpage[p] = s_rom + p * 256;
		s_cpu.wpage[p] = NULL;
	}
	s_cpu.ctx = NULL;
	s_cpu.read8 = main_read8;
	s_cpu.read16 = main_read16;
	s_cpu.write8 = main_write8;
	s_cpu.write16 = main_write16;
	s_cpu.tap = slap_tap;
	s_cpu.tap_lo = 0x8000;
	s_cpu.tap_hi = 0x81ff;
	slapstic_reset(&s_slap);
	s_cpu.tap_all = 0;
	map_view();
	bankselect_w(0, 0);
	bankselect_w(1, 0);
	t11_reset(&s_cpu);
	// the sound CPU
	m6502_init(&s_snd, M6502_NMOS);
	for (int p = 0; p < 0x40; p++) {
		if (!(p & 0x10)) {
			s_snd.rpage[p] = s_snd.wpage[p] = s_sram + (p & 0x0f) * 256;
		} else if (!(p & 0x08)) {
			s_snd.rpage[p] = s_snd.wpage[p] = s_eeprom + (p & 1) * 256;
		}
	}
	for (int p = 0x40; p < 0x100; p++)
		s_snd.rpage[p] = s_srom + p * 256;
	s_snd.read = snd_r;
	s_snd.write = snd_w;
	s_snd_cyc0 = s_snd.cycles = 0;
	s_snd_idle = s_il_rec = 0;
	s_il_ev = 0;
	memset(s_il_per, 0, sizeof(s_il_per));
	memset(s_il_m, 0, sizeof(s_il_m));
	memset(s_il_fpv, 0, sizeof(s_il_fpv));
	s_il_fpev = 0;
	rbx_ym_reset(0);
	pk_idle();
	s_pkq_h = s_pkq_t = 0;
	pokey_reset(&s_pokey[0]);
	pokey_reset(&s_pokey[1]);
	s_pk_tot = 0;
	pot_take(0);   // (pokey_rd's pots followed from here)
	pot_take(1);
	if (s_has_tms) {
		s_tms_clock = TMS_BASE / 4 / 2;
		tms5220_set_clock(&s_tms, s_tms_clock);
		tms5220_reset(&s_tms);
		tms5220_rsq_w(&s_tms, 1);
	}
	s_tms_acc = 0;
	s_tms_frac = 0;
	s_pk_done = s_tms_last = 0;
	s_pk_n = s_tms_n = s_ym_n = 0;
	// (gain 1 until the first mixer_w)
	s_g_ym = (int)(0.60 * 1024 + 0.5);
	s_g_pk = (int)(1.35 * 1024 + 0.5);
	s_g_tms = (int)(0.75 * 1024 + 0.5);
	// machine_reset
	s_int_enable = 0;
	s_snd_reset = 0;
	sound_reset_w(1);
	update_interrupts();
}

static void sy_exit(void);

static int sy_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_game = !strncmp(m, "_720:", 5) ? G_720 : !strncmp(m, "ssprint:", 8) ? G_SSPRINT : !strncmp(m, "csprint:", 8) ? G_CSPRINT
	       : !strncmp(m, "apb:", 4) ? G_APB : G_PAPERBOY;
	static const int chips[5] = { 105, 107, 108, 109, 110 };
	s_has_tms = s_game != G_SSPRINT && s_game != G_CSPRINT;
	s_pedal_count = s_game == G_720 ? -1 : s_game == G_SSPRINT ? 3 : s_game == G_CSPRINT || s_game == G_APB ? 2 : 0;
	uint32_t ts, ms, cs;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ms), *chars = rbx_region("chars", &cs);
	if (!s_rom || s_rom_size < 0x90000 || !s_srom || s_srom_size < 0x10000 || !tiles || !spr || !chars) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_game == G_PAPERBOY)   // the 16k program ROMs expanded into 64k chunks
		for (uint32_t i = 0x10000; i < 0x90000; i += 0x20000) {
			memcpy(s_rom + i + 0x08000, s_rom + i, 0x8000);
			memcpy(s_rom + i + 0x10000, s_rom + i, 0x8000);
			memcpy(s_rom + i + 0x18000, s_rom + i, 0x8000);
		}
	else if (s_game == G_SSPRINT || s_game == G_CSPRINT)
		for (uint32_t i = 0x10000; i < 0x90000; i += 0x20000)
			memcpy(s_rom + i + 0x10000, s_rom + i, 0x10000);
	memset(&s_gpf, 0, sizeof(s_gpf));
	memset(&s_gmo, 0, sizeof(s_gmo));
	memset(&s_gal, 0, sizeof(s_gal));
	{
		static const uint32_t ax[8] = { 0, 1, 2, 3, 8, 9, 10, 11 }, ay[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
		static const uint32_t ap[2] = { 0, 4 };
		const rbx_gfx_layout la = { 8, 8, 2, ap, ax, ay, 128 };
		const uint32_t ph = ts / 2 * 8;
		const uint32_t pq[4] = { 0, 4, ph + 0, ph + 4 };
		const rbx_gfx_layout lp = { 8, 8, 4, pq, ax, ay, 128 };
		static const uint32_t mx[16] = { 0, 1, 2, 3, 8, 9, 10, 11, 16, 17, 18, 19, 24, 25, 26, 27 };
		static const uint32_t my[16] = { 0, 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 352, 384, 416, 448, 480 };
		const uint32_t mh = ms / 2 * 8;
		const uint32_t mp[4] = { 0, 4, mh + 0, mh + 4 };
		const rbx_gfx_layout lm = { 16, 16, 4, mp, mx, my, 512 };
		if (rbx_gfx_decode(&s_gal, &la, chars, cs) || rbx_gfx_decode(&s_gpf, &lp, tiles, ts / 2) ||
		    rbx_gfx_decode(&s_gmo, &lm, spr, ms / 2)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			sy_exit();
			return -1;
		}
	}
	static amo_config moc;
	memset(&moc, 0, sizeof(moc));
	moc.bankcount = 1;
	moc.linked = 1;
	moc.palettebase = 0;
	moc.transpen = 15;
	moc.link[3] = 0x07f8;
	moc.code[1] = 0x07ff;
	moc.code_hi[0] = 0x0007;
	moc.color[3] = 0x3000;
	moc.xpos[2] = 0xffc0;
	moc.ypos[0] = 0x7fc0;
	moc.height[1] = 0x3800;
	moc.hflip[1] = 0x4000;
	moc.priority[3] = 0xc000;
	moc.neighbor[1] = 0x8000;
	if (amo_init(&s_mo, &moc, 16, 16)) {
		rbx_fail("%s: out of memory", g->set);
		sy_exit();
		return -1;
	}
	s_mo.gfx[0] = &s_gmo;
	s_mo.granularity[0] = 16;
	if (slapstic_init(&s_slap, chips[s_game], 0x8000, 0x81ff, 0, 16)) {
		rbx_fail("%s: slapstic", g->set);
		sy_exit();
		return -1;
	}
	s_pft = (uint16_t *)calloc(0x1000, sizeof(uint16_t));
	s_pfb = (uint16_t *)calloc(0x1000, sizeof(uint16_t));
	s_mobm = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_prif = (uint8_t *)calloc(VIS_W * VIS_H, 1);
	s_ym_sync = getenv("RBX_SY2_YMSYNC") != NULL;
	s_pk_sync = getenv("RBX_SY2_PKTHREAD") == NULL;
	s_pg_chk = getenv("RBX_SY2_PGCHK") != NULL;
	{
		const char *e = getenv("RBX_SY2_PKWAIT");   // (testing: 0 = never wait for the worker's batch)
		s_pk_wait_us = e ? atoi(e) : 200;
	}
	s_pk_took = s_pk_got = 0;
	s_pk_frames = 0;
	s_rec = 0;
	int lrc = 0;
	for (int i = 0; i < 2; i++) {
		memset(&s_list[i], 0, sizeof(s_list[i]));
		s_list[i].seg = (sy_seg *)calloc(8, sizeof(sy_seg));
		s_list[i].ram = (uint16_t *)calloc((size_t)8 * SEG_WORDS, sizeof(uint16_t));
		if (s_list[i].seg && s_list[i].ram)
			s_list[i].cap = 8;
		else
			lrc = 1;
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2151;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = 256;
	// (the YM2151's samples on the first worker, as gauntlet's: the same samples, ADR-462)
	int rc = !s_pft || !s_pfb || lrc || !s_mobm || !s_prif || rbx_ym_init(0, &yc) || (!s_ym_sync && rbx_ym_set_async(0, 2));
	if (!rc) {
		s_ym_cap = (int)(rbx_ym_rate(0) / 50) + 256;
		s_ym_l = (int32_t *)calloc((size_t)s_ym_cap, sizeof(int32_t));
		s_ym_r = (int32_t *)calloc((size_t)s_ym_cap, sizeof(int32_t));
		for (int i = 0; i < 2; i++)
			pokey_init(&s_pokey[i], SND_CLOCK);
		s_pokey[0].allpot_r = pokey_pot0;
		s_pokey[1].allpot_r = pokey_pot1;
		tms5220_init(&s_tms, TMS5220_VARIANT_5220C, TMS_BASE / 4 / 2);
		s_pk_cap = (int)(pokey_rate(&s_pokey[0]) / 50) + 64;
		s_tms_cap = 20000 / 50 + 64;
		s_pk_buf[0] = (int16_t *)calloc((size_t)s_pk_cap, sizeof(int16_t));
		s_pk_buf[1] = (int16_t *)calloc((size_t)s_pk_cap, sizeof(int16_t));
		s_pk_wbuf[0] = (int16_t *)calloc((size_t)s_pk_cap, sizeof(int16_t));
		s_pk_wbuf[1] = (int16_t *)calloc((size_t)s_pk_cap, sizeof(int16_t));
		s_tms_buf = (int16_t *)calloc((size_t)s_tms_cap, sizeof(int16_t));
		s_pkq_h = s_pkq_t = 0;
		if (!s_pk_sync) {
			rbx_aux2_set_alone(1);   // (CPU3 on the Vita: the YM is on the first worker, the drawing on CPU2)
			rbx_aux2_set_job(pk_job);
			rbx_aux2_set_spin(300);   // (the 6502's writes come in bursts: it waits for the next by spinning)
		}
		rc = !s_ym_l || !s_ym_r || !s_pk_buf[0] || !s_pk_buf[1] || !s_pk_wbuf[0] || !s_pk_wbuf[1] || !s_tms_buf ||
		     rbx_audio_setup_stereo(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x100);
	}
	if (rc) {
		rbx_fail("%s: out of memory", g->set);
		sy_exit();
		return -1;
	}
	rbx_prof_name(RBX_PA_DRV, s_sy_pa_names, SY_PA_END - RBX_PA_DRV);
	il_find();
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	static const char *const an[4] = { "ADC0", "ADC1", "ADC2", "ADC3" }, *const ln[4] = { "LETA0", "LETA1", "LETA2", "LETA3" };
	for (int i = 0; i < 4; i++) {
		s_port_adc[i] = rbx_port_find(an[i]);
		s_port_leta[i] = rbx_port_find(ln[i]);
	}
	s_port_dsw[0] = rbx_port_find("DSW0");
	s_port_dsw[1] = rbx_port_find("DSW1");
	s_port_sel = rbx_port_find("SELECT");
	s_port_fjx = rbx_port_find("FAKE_JOY_X");
	s_port_fjy = rbx_port_find("FAKE_JOY_Y");
	s_port_fsp = rbx_port_find("FAKE_SPINNER");
	// the EEPROM: the NVRAM file, else the set's default
	{
		uint32_t es;
		const uint8_t *def = rbx_region_opt("eeprom", &es);
		memset(s_eeprom, 0xff, sizeof(s_eeprom));
		if (def)
			memcpy(s_eeprom, def, es < sizeof(s_eeprom) ? es : sizeof(s_eeprom));
	}
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t tmp[0x200];
				if (fread(tmp, 1, sizeof(tmp), f) == sizeof(tmp))
					memcpy(s_eeprom, tmp, sizeof(tmp));
				fclose(f);
			}
		}
	}
	sy_reset();
	return 0;
}

static void sy_exit(void)
{
	pk_idle();
	if (s_pk_took + s_pk_got)
		rbx_log("atarisy2: POKEY batches by the worker %u, finished here %u\n", s_pk_got, s_pk_took);
	rbx_aux2_set_job(NULL);
	rbx_video_wait_idle();
	if (s_nv_path[0]) {
		rbx_file_put_now(s_nv_path, s_eeprom, sizeof(s_eeprom));
		s_nv_path[0] = 0;
	}
	rbx_ym_exit(0);
	amo_exit(&s_mo);
	rbx_gfx_free(&s_gpf);
	rbx_gfx_free(&s_gmo);
	rbx_gfx_free(&s_gal);
	free(s_pft);
	free(s_pfb);
	for (int i = 0; i < 2; i++) {
		free(s_list[i].seg);
		free(s_list[i].ram);
		memset(&s_list[i], 0, sizeof(s_list[i]));
	}
	free(s_mobm);
	free(s_prif);
	s_prif = NULL;
	free(s_ym_l);
	free(s_ym_r);
	free(s_pk_buf[0]);
	free(s_pk_buf[1]);
	free(s_pk_wbuf[0]);
	free(s_pk_wbuf[1]);
	s_pk_wbuf[0] = s_pk_wbuf[1] = NULL;
	free(s_tms_buf);
	s_pft = s_pfb = s_mobm = NULL;
	s_ym_l = s_ym_r = NULL;
	s_pk_buf[0] = s_pk_buf[1] = s_tms_buf = NULL;
}

// ---- save state ----
static int sy_state(void *ctx, int load)
{
	snd_event();   // (the 6502 real; a load starts its idle model over)
	int32_t regs[40] = { s_int_enable, s_sound_reset_state, s_scanline_int, s_video_int, s_p2portwr, s_p2portrd,
	                     s_soundlatch, s_mainlatch, s_snd_pending, s_main_pending, s_bank[0], s_bank[1], s_xscroll,
	                     s_yscroll, s_scrollx, s_scrolly, s_yreset, s_tile_bank[0], s_tile_bank[1], s_adc_frac,
	                     (int32_t)s_mdebt, s_pq, s_sirq_acc, (int32_t)s_ymacc, s_joy_rotations, (int32_t)s_spin_last,
	                     (int32_t)s_spin_center, s_spin_pos, s_snd_reset, (int32_t)s_tms_clock, s_g_ym, s_g_pk,
	                     s_g_tms, (int32_t)s_tms_frac, s_ym_rst, 0, 0, 0, 0, 0 };
	uint8_t slap[3] = { s_slap.state, s_slap.current_bank, s_slap.loaded_bank };
	uint64_t acc[2] = { s_tms_acc, s_sacc };
	double ang = s_joy_last_angle;
	int rc = 0;
	rc |= rbx_state_io(ctx, "t11", &s_cpu, (uint32_t)T11_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "alpha", s_alpha, sizeof(s_alpha));
	rc |= rbx_state_io(ctx, "mob", s_mob, sizeof(s_mob));
	rc |= rbx_state_io(ctx, "pft", s_pft, 0x2000);
	rc |= rbx_state_io(ctx, "pfb", s_pfb, 0x2000);
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= rbx_state_io(ctx, "slap", slap, sizeof(slap));
	rc |= rbx_state_io(ctx, "adc", &s_adc, sizeof(s_adc));
	rc |= rbx_state_io(ctx, "acc", acc, sizeof(acc));
	rc |= rbx_state_io(ctx, "ang", &ang, sizeof(ang));
	rc |= rbx_state_io(ctx, "m6502", &s_snd, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sram", s_sram, sizeof(s_sram));
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_ym_state(0, ctx, load);
	pk_idle();
	rc |= pokey_state(&s_pokey[0], ctx, load, "pokey0");
	rc |= pokey_state(&s_pokey[1], ctx, load, "pokey1");
	if (load) {   // (pokey_rd's pots followed from the loaded chips)
		pot_take(0);
		pot_take(1);
	}
	if (s_has_tms)
		rc |= tms5220_state(&s_tms, ctx, load, "tms");
	if (!rc && load) {
		s_int_enable = (uint8_t)regs[0];
		s_sound_reset_state = (uint8_t)regs[1];
		s_scanline_int = (uint8_t)regs[2];
		s_video_int = (uint8_t)regs[3];
		s_p2portwr = (uint8_t)regs[4];
		s_p2portrd = (uint8_t)regs[5];
		s_soundlatch = (uint8_t)regs[6];
		s_mainlatch = (uint8_t)regs[7];
		s_snd_pending = (uint8_t)regs[8];
		s_main_pending = (uint8_t)regs[9];
		set_bank(0, (uint8_t)(regs[10] & 63));
		set_bank(1, (uint8_t)(regs[11] & 63));
		s_xscroll = (uint16_t)regs[12];
		s_yscroll = (uint16_t)regs[13];
		s_scrollx = regs[14];
		s_scrolly = regs[15];
		s_yreset = regs[16];
		s_tile_bank[0] = (uint8_t)regs[17];
		s_tile_bank[1] = (uint8_t)regs[18];
		s_adc_frac = regs[19];
		s_mdebt = regs[20];
		s_pq = regs[21];
		s_sirq_acc = regs[22];
		s_ymacc = (uint32_t)regs[23];
		s_joy_rotations = regs[24];
		s_spin_last = (uint32_t)regs[25];
		s_spin_center = (uint32_t)regs[26];
		s_spin_pos = regs[27];
		s_snd_reset = regs[28];
		s_tms_clock = (uint32_t)regs[29];
		s_g_ym = regs[30];
		s_g_pk = regs[31];
		s_g_tms = regs[32];
		s_tms_frac = (uint32_t)regs[33];
		s_ym_rst = (uint8_t)regs[34];
		s_slap.state = slap[0];
		s_slap.current_bank = slap[1];
		s_slap.loaded_bank = slap[2];
		s_cpu.tap_all = s_slap.state != 0;
		map_view();
		s_tms_acc = acc[0];
		s_sacc = acc[1];
		s_joy_last_angle = ang;
	}
	return rc ? -1 : 0;
}

static int sy_save(void *ctx) { return sy_state(ctx, 0); }
static int sy_load(void *ctx) { return sy_state(ctx, 1); }
static int sy_supported(const char *machine)
{
	static const char *const ok[] = { "paperboy:", "_720:", "ssprint:", "csprint:", "apb:" };
	for (unsigned i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (!strncmp(machine, ok[i], strlen(ok[i])))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_atarisy2 = { "Atari System 2", sy_init, sy_exit, sy_reset, sy_frame, sy_save, sy_load,
                                      sy_supported, sy_render, sy_render_help };
