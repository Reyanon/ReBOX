/*  Sony ZN-1 / ZN-2 (arcade PlayStation hardware) on the ReSys12 PS1 core (ADR-461, ADR-465).
    The board follows MAME src/mame/sony/zn.cpp (BSD-3-Clause, copyright-holders: smf, R. Belmont) and znmcu.cpp
    (BSD-3-Clause, copyright-holders: smf): the PS1 CPU, GTE, GPU and SPU are the shared PS1 core (src/core/psx:
    pcsx_rearmed c8816799 with the ReSys12 changes, dfsound), the picture, the EEPROM file and the states the shared
    driver frame (psx/drv/psxdrv.c). Here: the main board's I/O (the inputs, the board configuration, the coin counters,
    the AT28C16, the security select), the SIO0 port with its CAT702s and the ZN MCU (sony/machine/znsec.c), and the
    game boards:
      Capcom CPS ZN1 / ZN2 (COH-1000C, COH-1002C, COH-3002C): the ROM banks, the Z80 + QSound sound board.
      Taito FX-1A (COH-1000TA): the ROM bank, the Z80 + YM2610B sound board behind a TC0140SYT (machine/taitosnd.c).
      Taito FX-1B (COH-1000TB, COH-1002TB): the ROM bank, the FRAM; the Taito Zoom sound board (MN10200 + ZSG-2,
        MAME sony/taito_zm.cpp) is not emulated (no sound, its shared RAM only).
      Eighting / Raizing (COH-1002E): the ROM bank, the 68000 + YMF271 sound board.
      Atlus (COH-1001L): the ROM bank, the 68000 + YMZ280B sound board.
      Video System (COH-1002V): the fixed ROMs and the 1 MB bank.
      Tecmo TPS (COH-1002M): the ROM bank; cbaj's Z80 + YMZ280B board with its two IDT7202 FIFOs.
      Acclaim (COH-1000A) nbajamex: the bank map and the battery SRAM; the RAX sound board (ADSP-2181) not emulated.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "psxcommon.h"
#include "r3000a.h"
#include "psxhw.h"
#include "psxmem.h"
#include "psxevents.h"
#include "s12_bus.h"
#include "s12_state.h"
#include "psxdrv.h"
#include "psx_spu.h"
#include "../machine/znsec.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/qsound.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/ymf271.h"
#include "../../sound/ymz280b.h"
#include "../../machine/taitosnd.h"
#include "../../machine/fifo7200.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m68k_bus.h"

// ---- the sets' machine configurations (MAME zn.cpp machine_config functions) ----
enum { ZN_CAPCOM, ZN_FX1A, ZN_FX1B, ZN_RAIZING, ZN_ATLUS, ZN_VISCO, ZN_TECMO, ZN_CBAJ, ZN_NBAJAM };
typedef struct {
	const char *machine;
	int kind, zn2, vram2;
} zn_machine;
static const zn_machine s_machines[] = {
	{ "coh1000c", ZN_CAPCOM, 0, 0 },
	{ "coh1002c", ZN_CAPCOM, 0, 1 },
	{ "coh3002c", ZN_CAPCOM, 1, 1 },
	{ "coh1000ta", ZN_FX1A, 0, 0 },
	{ "coh1000tb", ZN_FX1B, 0, 0 },
	{ "coh1002tb", ZN_FX1B, 0, 1 },
	{ "coh1002e", ZN_RAIZING, 0, 1 },
	{ "coh1001l", ZN_ATLUS, 0, 1 },
	{ "coh1002v", ZN_VISCO, 0, 1 },
	{ "coh1002m", ZN_TECMO, 0, 1 },
	{ "coh1002ml", ZN_TECMO, 0, 1 },   // (glpracr2l: its link Z80 has no I/O, left out)
	{ "cbaj", ZN_CBAJ, 0, 1 },
	{ "nbajamex", ZN_NBAJAM, 0, 1 },
	{ "coh1000a", ZN_NBAJAM, 0, 1 },   // (the BIOS alone: no game board)
};
// the sound board's CPU (the boards other than Capcom's): its clock, the chip's
enum { SUB_NONE, SUB_Z80, SUB_68K };
#define NV_EXTRA 0x8000            // (nbajamex's 71256 SRAM; FX-1B's FRAM in the first 0x200)

#define PSX_HZ 33868800u
#define Z80_HZ 8000000u
#define QS_HZ 60000000u          // (the QSound's clock: a sample every 2 * 1248 clocks)
#define QS_MAX 4096              // (the sound chip's samples in a frame: QSound about 400, YMZ280B 1470)

// the SIO0's registers (MAME psxsio)
#define SIO_ST_TX_RDY 0x001
#define SIO_ST_RX_RDY 0x002
#define SIO_ST_TX_EMPTY 0x004
#define SIO_ST_OVERRUN 0x010
#define SIO_ST_DSR 0x080
#define SIO_ST_IRQ 0x200
#define SIO_CT_TX_ENA 0x0001
#define SIO_CT_IACK 0x0010
#define SIO_CT_RESET 0x0040
#define SIO_CT_TX_IENA 0x0400
#define SIO_CT_RX_IENA 0x0800
#define SIO_CT_DSR_IENA 0x1000

typedef struct {
	// main board
	uint8_t coin, znsecsel;
	uint16_t zn2_spu_hack;
	uint8_t eeprom[0x800];
	uint8_t nvx[NV_EXTRA];     // (saved after the EEPROM in <set>.nv)
	int eeprom_dirty;
	cat702_t cat[2];
	znmcu_t mcu;
	// SIO0
	uint16_t status, ctrl, mode;
	uint8_t tx_data, rx_data;
	int tx_phase;              // 0 idle, 1 waiting for the first bit, 2 shifting
	uint32_t tx_at;            // (main CPU cycles)
	int cat_out[2], mcu_out;
	// Capcom
	uint8_t rombank, soundbank, soundlatch;
	int latch_pending;
	int zline;
	int32_t zirq_left;
	uint32_t z_last;           // main CPU cycle of the last catch-up
	uint64_t z_frac;           // (main cycles * Z80_HZ carried)
	uint32_t qs_acc;           // (QSound clocks)
	uint64_t qs_frac;
	uint32_t mix_pos;          // (the QSound -> 44.1 kHz resampler's phase, 16.16)
	int16_t qs_last[2];
	uint8_t zram[0x1000];
	// the other boards' ROM banks
	uint8_t bank;
	uint8_t wd_ck;             // (Taito FX: the MB3773 watchdog's clock line, bit 5 of the bank write)
	uint16_t wd_frames;        // (frames since its last falling edge)
	uint16_t nba_bank[2];
	uint8_t shared[0x100];     // (FX-1B: the M66220FP mailbox to the Zoom board)
	// the other boards' sound CPU and chip (time in the sound CPU's cycles)
	uint64_t sub_t, sub_target, sub_frac, chip_n, ym_clk;
	uint8_t nba_map, nba_e[2];   // (nbajamex: the bank map, its two ROM banks)
	uint64_t ymf_at[2];        // (the YMF271's timers: due at that sound CPU cycle, 0 off)
	uint32_t sub_last;         // main CPU cycle of the last catch-up
	uint8_t sub_reset;         // (FX-1A: held in reset by the TC0140SYT)
	uint8_t latch8, latch_full, zbank, nmi_line;
	uint16_t latch16;
	int zirq;                  // the Z80's INT line (the YM2610B)
	tc0140syt_t syt;
	fifo7200_t fifo[2];        // (cbaj: 0 main -> Z80, 1 Z80 -> main)
	uint32_t m68k_irq[3];      // (the 68000 bus's pending / asserted / NMI taken)
	uint8_t state_end;
} zn_board;

static zn_board *b;

// Taito FX's first boot (a blank FRAM / EEPROM): the game initialises it, then waits in the test menu for the operator.
// FB_* walk the menu to its last item, "EXIT (RESET)", once the game has stopped writing (user 12-07)
enum { FB_OFF, FB_FIRST, FB_IDLE, FB_KEYS };
static int s_fb, s_fb_n;
static uint32_t s_nv_wr, s_fb_wr;
static uint8_t s_fb_p1;            // (the P1 bits held low by the walk)
static void nv_written(void)
{
	b->eeprom_dirty = 1;
	s_nv_wr++;
}
static const zn_machine *s_m;
static const rbx_game *s_game;
static int s_glpracr;           // (glpracr: the QSound ROM sockets are empty, the Z80 held in reset)
static const uint8_t *s_bios, *s_bank, *s_country, *s_zrom, *s_qrom, *s_dsp;
static uint32_t s_bios_size, s_bank_size, s_country_size, s_zrom_size, s_qrom_size, s_dsp_size;
static int s_port[6], s_kick[2], s_dsw, s_analog[2];
static z80 s_z80;
static const uint8_t *s_zmap[256];
static qsound_t *s_qs;
static int16_t *s_qbuf;         // the frame's QSound samples (stereo)
static int s_qn;
static int16_t *s_mix;
// the other boards' sound
static int s_sub;                  // SUB_*
static uint32_t s_sub_hz, s_chip_rate;
static uint8_t *s_sram;            // the sound CPU's RAM
static uint32_t s_sram_size;
static uint8_t *s_srom;            // its ROM (68000: host-order words)
static uint32_t s_srom_size;
static const uint8_t *s_fixed;     // (Video System: fixedroms)
static uint32_t s_fixed_size;
static ymf271_t *s_ymf;
static ymz280b_t s_ymz;
static int s_ym_on, s_ymz_on;
static int s_chip_gain;            // (the chip's route to the speaker, 1/256)
static uint64_t s_slice_t;         // (the sound CPU's time at the start of the slice it runs)
static unsigned long s_slice_c0;

// ---- profile (envset RBX_ZN_PROF=1, ADR-491): a line a second, where the emulation thread's frame goes ----
// frame = psxdrv_frame (the PS1 CPU, the GPU commands, the SPU, the board, the Z80 and the QSound; on the Vita also
// psxdrv's wait for the render thread, the "s12: render thread" line's wait); zsnd = the Z80 and the QSound caught up
// (latch writes, frame end), of it qs = the QSound's samples; spu = the SPU's functions; mix = the frame's QSound
// resampled into the SPU's pairs; ndrc = blocks compiled on this thread. 2 (not the Vita): also the Z80's PCs at
// its runs' ends, the most counted each 600 frames
static int s_prof;
static struct {
	uint64_t frame_ns, frame_max_ns, z_ns, q_ns, mix_ns, take_ns;
	uint32_t frames, catchups, zruns, zcyc, qn, sio, bus;
	uint32_t qn_at[4];   // (ADR-505) the chip's samples queued by where in the frame (the main CPU's time, quarters)
	uint32_t soft;       // (ADR-505) soft catch-ups
} s_pf;
static uint32_t s_frame_c0;   // (the main CPU's cycle at the frame's start: s_pf.qn_at)
// (ADR-505) soft catch-ups: the sound CPU caught up a few times a frame (the board's event) so that the chip's worker
// gets its samples while the frame runs, not all at its end. A soft one makes only the runs any later catch-up would
// make the same (none whose length its end sets): the results are those without them
static int s_soft;              // (in a soft catch-up)
static int s_z_owe;             // (the Z80's clocks a soft catch-up left to the next run; past it, < 0)
static uint32_t s_soft_step;    // (the main CPU's cycles between soft catch-ups, 0 off; RBX_ZN_NOSOFT=1)
static void pf_qn_at(uint32_t n)
{
	uint32_t q = (uint32_t)(((uint64_t)(psxRegs.cycle - s_frame_c0) * 4u) / (PSX_HZ / 60u));
	s_pf.qn_at[q > 3 ? 3 : q] += n;
}
static uint32_t *s_zpc;
#ifndef DRC_DISABLE
extern const unsigned char *rbx_ndrc_xrom;   // (new_dynarec.c: a board ROM the CPU runs code from)
extern unsigned int rbx_ndrc_xrom_base, rbx_ndrc_xrom_size;
extern int rbx_ndrc_prof;
extern uint64_t rbx_ndrc_prof_ns;
extern uint32_t rbx_ndrc_prof_blocks, rbx_ndrc_prof_inv;
#endif
#ifdef VITA
extern uint64_t sceKernelGetProcessTimeWide(void);
static uint64_t prof_ns(void) { return sceKernelGetProcessTimeWide() * 1000u; }
#else
#include <time.h>
static uint64_t prof_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}
#endif

// ---- (ADR-514) the sound board on the second worker ----
// The Capcom (Z80 + QSound) and Raizing (68000 + YMF271) boards only listen: the main CPU writes the latch and the IRQ
// and never reads the board back. The emulation thread works out each catch-up's end (its own time, as before) and
// queues it with the writes, in order; the worker (rbx_aux2) runs the sound CPU and renders its chip as the
// emulation thread did (the chip without its own worker: the same samples), and the frame's end waits for it.
// Without a worker thread the job runs at each kick: the same work at the same points. RBX_ZN_BOARDSYNC=1: off
enum { BQ_ZRUN, BQ_ZLATCH, BQ_SUBRUN, BQ_LATCH8, BQ_IRQ2, BQ_FRAME };
typedef struct {
	uint8_t op, soft, v, q;   // (q: profile, the frame quarter it was queued in)
	int32_t n;       // (BQ_ZRUN: the Z80's clocks)
	uint64_t t;      // (BQ_SUBRUN: the sound CPU's target cycle)
	uint32_t at;     // (profile: queued at, wall clock us)
} bq_op;
#define BQ_N 512u
static int s_bw;                          // (the board on the worker)
static bq_op *s_bq;
static uint32_t s_bq_head, s_bq_tail;     // (written by the emulation thread / the job, atomics)
static uint64_t s_bw_ns, s_bw_wait_ns;    // (profile: the job's time (any thread), the frame end's wait for it)
static uint32_t s_bw_ops, s_bw_full;
// (ADR-522, profile) the job's work by the frame quarter its entries were queued in, the work done after the frame
// end's wait began, the delay from an entry's queuing to its start (sum, most): wall clock us, atomics
static uint32_t s_bwq_us[4], s_bw_done_us, s_bw_late_us, s_bw_lat_us, s_bw_lat_max, s_bw_lat_n;
static uint32_t wall_us(void)
{
#ifdef VITA
	return (uint32_t)sceKernelGetProcessTimeWide();
#else
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint32_t)((uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u);
#endif
}
// (ADR-522) the frame's samples closed by the job (BQ_FRAME, n = the frame's number) into one of two slots. With the
// worker on its own thread the frame's end plays the frame before's slot (one frame later: the worker has the whole
// next frame for it, as the emulation thread's real time goes mostly to the frame's start and its idle end runs by in
// no time); without it (or RBX_ZN_NOPIPE=1) the frame's own, waited for, as ADR-4sa
static int16_t *s_slot[2];
static int s_slot_n[2];
static uint32_t s_fr_done;        // (the last frame closed, atomic)
static uint32_t s_fr_n;           // (the emulation thread's frames closed)
static int s_pend;                // (a slot to play at the next frame's end: 1, none: 0)
static uint32_t s_pend_fr, s_want_fr;
static int s_pipe_on;             // (RBX_ZN_NOPIPE=1: 0)
static void frame_close(uint32_t fr)
{
	const int k = (int)(fr & 1);
	memcpy(s_slot[k], s_qbuf, sizeof(int16_t) * 2 * (size_t)s_qn);
	s_slot_n[k] = s_qn;
	s_qn = 0;
	__atomic_store_n(&s_fr_done, fr, __ATOMIC_RELEASE);
}
static int fr_ready(void) { return (int32_t)(__atomic_load_n(&s_fr_done, __ATOMIC_ACQUIRE) - s_want_fr) >= 0; }
static void z_exec(int zc, int soft);
static void sub_run_to(uint64_t target, int soft);
static void soundlatch_do(uint8_t v);
static void bq_do_run(const bq_op *o);
static void bq_do(const bq_op *o)
{
	if (!s_prof || !s_bw) {
		bq_do_run(o);
		return;
	}
	const uint32_t t0 = wall_us();
	const uint32_t lat = t0 - o->at;
	__atomic_add_fetch(&s_bw_lat_us, lat, __ATOMIC_RELAXED);
	__atomic_add_fetch(&s_bw_lat_n, 1, __ATOMIC_RELAXED);
	if (lat > __atomic_load_n(&s_bw_lat_max, __ATOMIC_RELAXED))
		__atomic_store_n(&s_bw_lat_max, lat, __ATOMIC_RELAXED);
	bq_do_run(o);
	const uint32_t dt = wall_us() - t0;
	__atomic_add_fetch(&s_bwq_us[o->q & 3], dt, __ATOMIC_RELAXED);
	__atomic_add_fetch(&s_bw_done_us, dt, __ATOMIC_RELAXED);
}
static void bq_do_run(const bq_op *o)
{
	switch (o->op) {
	case BQ_ZRUN: z_exec(o->n, o->soft); break;
	case BQ_ZLATCH: soundlatch_do(o->v); break;
	case BQ_SUBRUN: sub_run_to(o->t, o->soft); break;
	case BQ_LATCH8: b->latch8 = o->v; break;
	case BQ_IRQ2: m68k_bus_hold_irq(2); break;
	case BQ_FRAME: frame_close((uint32_t)o->n); break;
	}
}
static void bw_job(void)
{
	uint32_t tail = __atomic_load_n(&s_bq_tail, __ATOMIC_RELAXED);
	const uint32_t head = __atomic_load_n(&s_bq_head, __ATOMIC_ACQUIRE);
	if (tail == head)
		return;
	const uint64_t t0 = s_prof ? prof_ns() : 0;
	for (; tail != head; tail++)
		bq_do(&s_bq[tail % BQ_N]);
	__atomic_store_n(&s_bq_tail, tail, __ATOMIC_RELEASE);
	if (s_prof)
		s_bw_ns += prof_ns() - t0;
}
static void bq_push(int op, int soft, uint8_t v, int32_t n, uint64_t t)
{
	if (!s_bw) {   // (here at once)
		const bq_op o = { (uint8_t)op, (uint8_t)soft, v, 0, n, t, 0 };
		bq_do(&o);
		return;
	}
	const uint32_t head = s_bq_head;
	if (head - __atomic_load_n(&s_bq_tail, __ATOMIC_ACQUIRE) >= BQ_N) {
		s_bw_full++;
		rbx_aux2_sync();
	}
	bq_op *o = &s_bq[head % BQ_N];
	o->op = (uint8_t)op;
	o->soft = (uint8_t)soft;
	o->v = v;
	o->n = n;
	o->t = t;
	if (s_prof) {
		const uint32_t q = (uint32_t)(((uint64_t)(psxRegs.cycle - s_frame_c0) * 4u) / (PSX_HZ / 60u));
		o->q = (uint8_t)(q > 3 ? 3 : q);
		o->at = wall_us();
	}
	__atomic_store_n(&s_bq_head, head + 1, __ATOMIC_RELEASE);
	s_bw_ops++;
	rbx_aux2_kick();
}
// the board's state is the emulation thread's again (the frame's end, states, resets)
static void bw_sync(void)
{
	if (!s_bw)
		return;
	const uint64_t t0 = s_prof ? prof_ns() : 0;
	const uint32_t d0 = __atomic_load_n(&s_bw_done_us, __ATOMIC_ACQUIRE);
	rbx_aux2_sync();
	if (s_prof) {
		s_bw_late_us += __atomic_load_n(&s_bw_done_us, __ATOMIC_ACQUIRE) - d0;
		const uint64_t dt = prof_ns() - t0;
		s_bw_wait_ns += dt;
		s_pf.z_ns += dt;
	}
}

// ---- the SIO0 and its devices ----
static uint32_t now(void) { return psxRegs.cycle; }
static void sio_irq(void)
{
	b->status |= SIO_ST_IRQ;
	psxHu32ref(0x1070) |= SWAPu32(0x80);
}
static void write_dsr(int state)
{
	if (state)
		b->status &= ~SIO_ST_DSR;
	else if (!(b->status & SIO_ST_DSR)) {
		b->status |= SIO_ST_DSR;
		if (b->ctrl & SIO_CT_DSR_IENA)
			sio_irq();
	}
	psxHu16ref(0x1044) = SWAPu16(b->status);
}
// the next time something on the port happens: the core's PSXINT_SIO event
static void sio_schedule(void)
{
	uint32_t best = 0;
	int have = 0;
	if (b->tx_phase) {
		best = b->tx_at;
		have = 1;
	}
	if (b->mcu.timer_on && (!have || (int32_t)(b->mcu.timer_at - best) < 0)) {
		best = b->mcu.timer_at;
		have = 1;
	}
	if (have) {
		int32_t d = (int32_t)(best - now());
		set_event(PSXINT_SIO, d > 0 ? (u32)d : 1);
	}
}
static uint32_t bit_time(void)
{
	static const uint32_t pre[4] = { 0, 1, 16, 64 };
	const uint32_t baud = SWAPu16(psxHu16(0x104e));
	uint32_t t = pre[b->mode & 3] * baud;
	return t ? t : 8;
}
static void sio_shift_byte(void)
{
	// the 8 bits as MAME's ticks: SCK low, TXD, SCK high, RXD sampled
	uint8_t rx = 0;
	for (int i = 0; i < 8; i++) {
		const int d = (b->tx_data >> i) & 1;
		znmcu_sck(&b->mcu, 0);
		for (int c = 0; c < 2; c++)
			cat702_clock(&b->cat[c], 0);
		for (int c = 0; c < 2; c++)
			cat702_datain(&b->cat[c], d);
		znmcu_sck(&b->mcu, 1);
		for (int c = 0; c < 2; c++)
			cat702_clock(&b->cat[c], 1);
		const int rxd = b->cat[0].dataout && b->cat[1].dataout && b->mcu.txd;
		rx |= (uint8_t)(rxd << i);
	}
	if (b->status & SIO_ST_RX_RDY)
		b->status |= SIO_ST_OVERRUN;
	else {
		b->rx_data = rx;
		b->status |= SIO_ST_RX_RDY;
	}
	if (b->ctrl & (SIO_CT_RX_IENA | SIO_CT_TX_IENA))
		sio_irq();
}
static void sio_event(void)
{
	if (!b)
		return;
	if (s_prof)
		s_pf.sio++;
	const uint32_t t = now();
	for (int guard = 0; guard < 8; guard++) {
		if (b->tx_phase && (int32_t)(t - b->tx_at) >= 0) {
			if (b->tx_phase == 1) {   // (the first tick: the byte loaded, the buffer free)
				b->status |= SIO_ST_TX_EMPTY | SIO_ST_TX_RDY;
				b->tx_phase = 2;
				b->tx_at += bit_time() * 7;
			} else {
				b->tx_phase = 0;
				sio_shift_byte();
			}
			psxHu16ref(0x1044) = SWAPu16(b->status);
			continue;
		}
		if (b->mcu.timer_on && (int32_t)(t - b->mcu.timer_at) >= 0) {
			znmcu_tick(&b->mcu);
			continue;
		}
		break;
	}
	sio_schedule();
}
extern u32 rs12_spu_dma_cycles;   // (psxdma.c)
static int s_sio_log;
static uint32_t s_frame;   // (RBX_ZN_SIO=1: the port's traffic on stderr, as out/znsio.lua logs MAME's)
static void sio_write(uint8_t v)
{
	if (s_sio_log)
		fprintf(stderr, "f%u T %02x\n", s_frame, v);
	b->tx_data = v;
	b->status &= ~(SIO_ST_TX_RDY | SIO_ST_TX_EMPTY);
	psxHu16ref(0x1044) = SWAPu16(b->status);
	if (b->ctrl & SIO_CT_TX_ENA) {
		b->tx_phase = 1;
		b->tx_at = now() + bit_time();
		sio_schedule();
	} else
		b->tx_phase = 0;
}
static uint8_t sio_read(void)
{
	const uint8_t v = b->rx_data;
	if (s_sio_log)
		fprintf(stderr, "f%u R %02x\n", s_frame, v);
	b->status &= ~SIO_ST_RX_RDY;
	psxHu16ref(0x1044) = SWAPu16(b->status);
	return v;
}
static void sio_mode(uint16_t v)
{
	b->mode = v;
	psxHu16ref(0x1048) = SWAPu16(v);
}
static void sio_ctrl(uint16_t v)
{
	b->ctrl = v;
	if (v & SIO_CT_RESET) {
		b->status |= SIO_ST_TX_RDY | SIO_ST_TX_EMPTY;
		b->status &= ~(SIO_ST_RX_RDY | SIO_ST_OVERRUN | SIO_ST_IRQ);
		b->ctrl &= ~SIO_CT_RESET;
		b->tx_phase = 0;
	}
	if (v & SIO_CT_IACK) {
		b->status &= ~(SIO_ST_OVERRUN | SIO_ST_IRQ);
		b->ctrl &= ~SIO_CT_IACK;
	}
	if ((b->ctrl & SIO_CT_TX_ENA) && !b->tx_phase && !(b->status & SIO_ST_TX_EMPTY)) {   // (a byte waiting)
		b->tx_phase = 1;
		b->tx_at = now() + bit_time();
		sio_schedule();
	}
	psxHu16ref(0x1044) = SWAPu16(b->status);
	psxHu16ref(0x104a) = SWAPu16(b->ctrl);
}
static void sio_reset(void)
{
	b->status = SIO_ST_TX_RDY | SIO_ST_TX_EMPTY;
	if (b->mcu.dsr == 0)
		b->status |= SIO_ST_DSR;
	b->ctrl = 0;
	b->mode = 0;
	b->tx_phase = 0;
	psxHu16ref(0x1044) = SWAPu16(b->status);
}

// the ZN MCU's side
static uint8_t mcu_dsw(void) { return s_dsw >= 0 ? (uint8_t)rbx_port_read(s_dsw) : 0xff; }
static uint8_t mcu_analog(int i)
{
	// (MAME: ANALOG1, ANALOG2 for the first two; the rest read the unbound default 0xff)
	return i < 2 && s_analog[i] >= 0 ? (uint8_t)rbx_port_read(s_analog[i]) : 0xff;
}
static uint16_t mcu_trackball(int i) { (void)i; return 0; }
static void mcu_dsr(int state) { write_dsr(state); }
static void mcu_timer(void) { sio_schedule(); }
static const znmcu_if s_mcu_if = { mcu_dsw, mcu_analog, mcu_trackball, mcu_dsr, mcu_timer, now, PSX_HZ / 1000000u };

// ---- the Capcom sound board: the Z80 (8 MHz, IRQ at 250 Hz, NMI from the latch) and the QSound ----
static void z_bank(uint8_t v)
{
	b->soundbank = v & 0x0f;
	const uint32_t base = 0x8000u + (uint32_t)b->soundbank * 0x4000u;
	for (int p = 0; p < 0x40; p++) {
		const uint32_t o = base + (uint32_t)p * 0x100u;
		s_zmap[0x80 + p] = o + 0x100u <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static int s_zp_on;   // (the idle loops' probe watching the Z80: zi_probe_*, below)
static void zi_probe_ram(uint16_t a, uint8_t v);
static void zi_probe_bad(void);
static uint8_t qz_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (s_zp_on) {   // (probing: the RAM's pages off the map, its reads seen here)
		if (a >= 0xf000) {
			const uint8_t v = b->zram[a - 0xf000];
			zi_probe_ram(a, v);
			return v;
		}
		if (a == 0xd007 && s_qs) {   // (ADR-495: the QSound's ready flag, as a RAM byte: it changes only with a sample
			const uint8_t v = qsound_r(s_qs);   // made at a run's end or a write, and a pass reading it is left then)
			zi_probe_ram(a, v);
			return v;
		}
		zi_probe_bad();   // (the unmapped: not a loop to skip)
	}
	if (a == 0xd007)
		return qsound_r(s_qs);
	return 0xff;   // (unmapped; the bank past the ROM: MAME's bank reads the memory after the region)
}
static void qz_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_zp_on)
		zi_probe_bad();
	if (a >= 0xf000)
		b->zram[a - 0xf000] = v;
	else if (a >= 0xd000 && a <= 0xd002)
		qsound_w(s_qs, a - 0xd000, v);
	else if (a == 0xd003)
		z_bank(v);
}
static uint8_t qz_in(z80 *z, uint8_t p)
{
	(void)z;
	(void)p;
	if (s_zp_on)
		zi_probe_bad();
	b->latch_pending = 0;   // (generic_latch_8 read: the NMI line released)
	return b->soundlatch;   // (global_mask 0xff: every port reads the latch)
}
static void qz_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	(void)p;
	(void)v;
	if (s_zp_on)
		zi_probe_bad();
}

// ---- the Z80's idle loops run by their sums (ADR-491; RBX_ZN_NOIDLE=1: off) ----
// The sound driver spends most of its time in loops that read RAM flags its interrupts set (sfex: f001 f003 f002,
// 99 clocks a pass). A probe steps the Z80 an instruction at a time (each step a z80_run to the next clock: the same
// as one run) and keeps the state before each one; when a state comes back (all registers, flags, interrupt state,
// the sound bank; not R) with no write, port access, QSound or unmapped read between, that pass is a loop the CPU
// stays in until an interrupt: kept with each instruction's state, clocks and R steps, and the RAM bytes it read.
// Later, at a run's start, a state equal to one of a kept pass's (and its RAM bytes the same, no NMI, no INT the
// CPU would take) is moved on by the pass's clocks: the stop of z80_run (the first instruction start at or past the
// end) found in the pass's offsets, R moved by its steps, the registers of the instruction it stops at. The chunks,
// the clocks run, the IRQ and the QSound's samples are those of the stepped Z80
#define ZI_MAXI 48        // instructions in a pass
#define ZI_PASSES 8
#define ZI_RAM 16         // RAM bytes a pass reads
#define ZI_PROBE 96       // instructions a probe watches
typedef struct {
	uint16_t pc, sp, ix, iy, wz;
	uint8_t a, b, c, d, e, h, l, a_, b_, c_, d_, e_, h_, l_, f_, i, im, iff_delay, int_data;
	uint8_t sf, zf, yf, hf, xf, pf, nf, cf, iff1, iff2, halted, nmi, bank;
} zi_st;
typedef struct {
	int n;
	zi_st st[ZI_MAXI];           // the state before each instruction
	uint32_t off[ZI_MAXI + 1];   // clocks from the pass's start to each instruction (off[n]: the pass)
	uint8_t rinc[ZI_MAXI + 1];   // R's steps likewise (mod 128)
	int nram;
	int qs;                      // (it reads the QSound's ready flag: left when a sample is made)
	uint16_t ram_a[ZI_RAM];
	uint8_t ram_v[ZI_RAM];
} zi_pass;
typedef struct {
	int n, bad_at, nram;         // (bad_at: the entries before it are not part of a pass)
	zi_st st[ZI_PROBE];
	unsigned long cyc[ZI_PROBE];
	uint8_t r[ZI_PROBE];
	uint16_t ram_a[64];
	uint8_t ram_v[64];
	uint8_t ram_i[64];           // (the instruction that read it)
} zi_probe_t;
static zi_pass *s_zi;            // ZI_PASSES
static int s_zi_n, s_zi_next;
static uint16_t *s_zi_at;        // pc -> (pass << 8 | instruction) + 1 of a kept pass (0: none); bit 15: in a pass found before
static zi_probe_t *s_zp;
static int s_zi_off, s_zi_cool;
static int s_zi_big_off;         // (RBX_ZN_NOBIG=1: kept passes in 64-clock runs too, ADR-495)
static int s_zf_p = -1, s_zf_j;  // the pass the CPU runs in now (-1: none) and its instruction
static uint32_t s_zi_skips, s_zi_steps, s_zi_learned;   // (profile: runs moved on by sums, probe steps, passes kept)

static void zi_pack(zi_st *s)
{
	const z80 *z = &s_z80;
	memset(s, 0, sizeof(*s));
	s->pc = z->pc; s->sp = z->sp; s->ix = z->ix; s->iy = z->iy; s->wz = z->mem_ptr;
	s->a = z->a; s->b = z->b; s->c = z->c; s->d = z->d; s->e = z->e; s->h = z->h; s->l = z->l;
	s->a_ = z->a_; s->b_ = z->b_; s->c_ = z->c_; s->d_ = z->d_; s->e_ = z->e_; s->h_ = z->h_; s->l_ = z->l_;
	s->f_ = z->f_; s->i = z->i; s->im = z->interrupt_mode; s->iff_delay = z->iff_delay; s->int_data = z->int_data;
	s->sf = z->sf; s->zf = z->zf; s->yf = z->yf; s->hf = z->hf; s->xf = z->xf; s->pf = z->pf; s->nf = z->nf; s->cf = z->cf;
	s->iff1 = z->iff1; s->iff2 = z->iff2; s->halted = z->halted; s->nmi = z->nmi_pending; s->bank = b->soundbank;
}
static void zi_unpack(const zi_st *s)
{
	z80 *z = &s_z80;
	z->pc = s->pc; z->sp = s->sp; z->ix = s->ix; z->iy = s->iy; z->mem_ptr = s->wz;
	z->a = s->a; z->b = s->b; z->c = s->c; z->d = s->d; z->e = s->e; z->h = s->h; z->l = s->l;
	z->a_ = s->a_; z->b_ = s->b_; z->c_ = s->c_; z->d_ = s->d_; z->e_ = s->e_; z->h_ = s->h_; z->l_ = s->l_;
	z->f_ = s->f_; z->i = s->i; z->interrupt_mode = s->im; z->iff_delay = s->iff_delay; z->int_data = s->int_data;
	z->sf = s->sf; z->zf = s->zf; z->yf = s->yf; z->hf = s->hf; z->xf = s->xf; z->pf = s->pf; z->nf = s->nf; z->cf = s->cf;
	z->iff1 = s->iff1; z->iff2 = s->iff2; z->halted = s->halted; z->nmi_pending = s->nmi;
}
static void zi_probe_ram(uint16_t a, uint8_t v)
{
	zi_probe_t *p = s_zp;
	if (p->nram < 64) {
		p->ram_a[p->nram] = a;
		p->ram_v[p->nram] = v;
		p->ram_i[p->nram] = (uint8_t)(p->n > 0 ? p->n - 1 : 0);
		p->nram++;
	} else
		p->bad_at = p->n;   // (too many: none of these)
}
static void zi_probe_bad(void) { s_zp->bad_at = s_zp->n; }
static void zi_probe_map(int on)   // (the RAM's pages off the map while probing: its reads through qz_read)
{
	s_zp_on = on;
	for (int pg = 0; pg < 0x10; pg++)
		s_zmap[0xf0 + pg] = on ? NULL : b->zram + pg * 0x100;
}
// a kept pass the CPU's state is in (its RAM bytes the same): s_zf_p, s_zf_j set, 1
static int zi_match(void)
{
	const uint16_t at = s_zi_at[s_z80.pc] & 0x7fff;
	if (!at)
		return 0;
	const int p = (at - 1) >> 8, j = (at - 1) & 0xff;
	const zi_pass *ps = &s_zi[p];
	zi_st s;
	zi_pack(&s);
	if (memcmp(&s, &ps->st[j], sizeof(s)))
		return 0;
	for (int k = 0; k < ps->nram; k++)
		if ((ps->ram_a[k] == 0xd007 ? qsound_r(s_qs) : b->zram[ps->ram_a[k] - 0xf000]) != ps->ram_v[k])
			return 0;
	s_zf_p = p;
	s_zf_j = j;
	return 1;
}
// the pass's state from the probe's entries k..n-1 (the state now equal to entry k's)
static void zi_learn(int k)
{
	zi_probe_t *pr = s_zp;
	const int n = pr->n - k;
	if (n < 1 || n > ZI_MAXI)
		return;
	const int slot = s_zi_n < ZI_PASSES ? s_zi_n++ : (s_zi_next++ % ZI_PASSES);
	zi_pass *ps = &s_zi[slot];
	for (int j = 0; j < ps->n; j++)   // (the pass it replaces off the map)
		if ((s_zi_at[ps->st[j].pc] & 0x7fff) == (uint16_t)(((slot << 8) | j) + 1))
			s_zi_at[ps->st[j].pc] = 0x8000;
	ps->n = n;
	for (int j = 0; j < n; j++) {
		ps->st[j] = pr->st[k + j];
		ps->off[j] = (uint32_t)(pr->cyc[k + j] - pr->cyc[k]);
		ps->rinc[j] = (uint8_t)((pr->r[k + j] - pr->r[k]) & 0x7f);
	}
	ps->off[n] = (uint32_t)(s_z80.cyc - pr->cyc[k]);
	ps->rinc[n] = (uint8_t)((s_z80.r - pr->r[k]) & 0x7f);
	ps->nram = 0;
	ps->qs = 0;
	for (int i = 0; i < pr->nram; i++) {
		if (pr->ram_i[i] < k)
			continue;
		int dup = 0;
		for (int m = 0; m < ps->nram; m++)
			dup |= ps->ram_a[m] == pr->ram_a[i];
		if (dup)
			continue;
		if (ps->nram == ZI_RAM) {   // (reads too many bytes: not kept)
			ps->n = 0;
			return;
		}
		ps->ram_a[ps->nram] = pr->ram_a[i];
		ps->ram_v[ps->nram] = pr->ram_v[i];
		ps->qs |= pr->ram_a[i] == 0xd007;
		ps->nram++;
	}
	for (int j = 0; j < n; j++)
		s_zi_at[ps->st[j].pc] = (uint16_t)(0x8000 | (((slot << 8) | j) + 1));
}
// the probe's step: the state before the next instruction kept; 1 when a pass was found (the probe ends)
static int zi_probe_note(void)
{
	zi_probe_t *p = s_zp;
	zi_st s;
	zi_pack(&s);
	if (s.halted || s.nmi || s.iff_delay)   // (HALT is skipped by the core; no EI's delay or NMI in a pass)
		p->bad_at = p->n;
	for (int k = p->n - 1; k >= p->bad_at; k--)
		if (p->st[k].pc == s.pc && !memcmp(&p->st[k], &s, sizeof(s))) {
			zi_learn(k);
			return 1;
		}
	if (p->n == ZI_PROBE)
		return -1;
	p->st[p->n] = s;
	p->cyc[p->n] = s_z80.cyc;
	p->r[p->n] = s_z80.r;
	p->n++;
	return 0;
}
// the CPU moved on by the pass's sums to the first instruction start at or past end (as z80_run)
static void zi_advance(unsigned long end)
{
	const zi_pass *ps = &s_zi[s_zf_p];
	const uint32_t per = ps->off[ps->n];
	const uint32_t u = ps->off[s_zf_j];
	const uint32_t ut = u + (uint32_t)(end - s_z80.cyc);
	uint32_t q = ut / per;
	const uint32_t rr = ut - q * per;
	int jj = 0;
	while (ps->off[jj] < rr)
		jj++;
	if (jj == ps->n) {
		q++;
		jj = 0;
	}
	const uint32_t adv = q * per + ps->off[jj] - u;
	const uint32_t ri = q * ps->rinc[ps->n] + ps->rinc[jj] - ps->rinc[s_zf_j];
	const uint8_t r = s_z80.r;
	zi_unpack(&ps->st[jj]);
	s_z80.cyc += adv;
	s_z80.r = (uint8_t)((r & 0x80) | ((r + ri) & 0x7f));
	s_z80.int_pending = b->zline ? 1 : 0;
	s_zf_j = jj;
}
// a run of the Z80 to end (z80_run's stop): by the sums, the probe's steps, or the core
static void zi_run(unsigned long end)
{
	if (s_zf_p >= 0 || (s_zi_n && zi_match())) {
		zi_advance(end);
		s_zi_skips++;
		return;
	}
	if (s_zp_on) {
		while ((long)(s_z80.cyc - end) < 0) {
			const int f = zi_probe_note();
			if (f) {   // (found, or too long: the probe ends)
				zi_probe_map(0);
				s_zi_cool = 256;
				s_zi_learned += f > 0;
				if (f > 0 && zi_match()) {   // (the pass it found: on by the sums now)
					zi_advance(end);
					s_zi_skips++;
					return;
				}
				break;
			}
			z80_run(&s_z80, s_z80.cyc + 1, &b->zline, 1);
			s_zi_steps++;
		}
		if ((long)(s_z80.cyc - end) >= 0)
			return;
	} else if (!s_zi_off && ((s_zi_at[s_z80.pc] & 0x8000) || --s_zi_cool <= 0)) {   // (a probe: at a pass's pc, else now and then)
		s_zp->n = s_zp->bad_at = s_zp->nram = 0;
		zi_probe_map(1);
		zi_run(end);
		return;
	}
	z80_run(&s_z80, end, &b->zline, 1);
}

#define QZ_IRQ (Z80_HZ / 250u)
// the Z80 and the QSound up to the main CPU's time
static void z_run(void);
static void z_catch_up(void)
{
	if (!s_prof) {
		z_run();
		return;
	}
	const uint64_t t0 = prof_ns();
	z_run();
	s_pf.z_ns += prof_ns() - t0;
	s_pf.catchups++;
}
static uint32_t s_soft_t;   // (ADR-505: a soft catch-up's end, in the main CPU's cycles)
static void z_run(void)
{
	const uint32_t t = s_soft ? s_soft_t : now();
	const uint32_t d = t - b->z_last;
	b->z_last = t;
	if (!s_qs)
		return;
	b->z_frac += (uint64_t)d * Z80_HZ;
	int zc = (int)(b->z_frac / PSX_HZ);
	b->z_frac -= (uint64_t)zc * PSX_HZ;
	if (s_prof)
		s_pf.zcyc += (uint32_t)zc;
	bq_push(BQ_ZRUN, s_soft, 0, zc, 0);   // (ADR-514: on the board's worker, or here)
}
// the Z80 and the QSound over zc clocks (the board's worker, or the emulation thread)
static void z_exec(int zc, int soft)
{
	zc += s_z_owe;   // (ADR-505: what a soft catch-up left)
	s_z_owe = 0;
	s_zf_p = -1;   // (an NMI may have come since the last run)
	// the QSound's clocks over the same time (its samples are rendered as the Z80 goes)
	while (zc > 0) {
		if (s_glpracr) {   // (held in reset)
			b->zirq_left -= zc;
			while (b->zirq_left <= 0)
				b->zirq_left += QZ_IRQ;
		} else {
			if (b->zirq_left <= 0) {
				b->zline = 1;
				b->zirq_left += QZ_IRQ;
				s_zf_p = -1;
			}
		}
		int n = zc < b->zirq_left ? zc : b->zirq_left;
		// (ADR-505, a soft catch-up: a run whose length the catch-up's end sets (one of 64 clocks or less, or a pass up
		// to it) is left to the next catch-up, whose end is later: the runs made here are those that one would make)
		if (soft && zc < b->zirq_left && zc <= 64) {
			s_z_owe = zc;
			break;
		}
		// (the QSound's samples in step with the Z80's writes: 64-clock runs. ADR-495: in a kept pass that does not
		// read the QSound, up to the IRQ or the catch-up's end in one: no access to the chip in it, the same stop as
		// the runs', the same samples made)
		if (n > 64 && (s_glpracr || (b->zline && s_z80.iff1) || s_zi_big_off ||
		               !(s_zf_p >= 0 || (s_zi_n && zi_match())) || s_zi[s_zf_p].qs))
			n = 64;
		if (soft && n == zc && zc < b->zirq_left) {
			s_z_owe = zc;
			break;
		}
		int ran = n;
		if (!s_glpracr) {
			const unsigned long c0 = s_z80.cyc;
			if (b->zline && s_z80.iff1)   // (an INT it takes: the core)
				z80_run(&s_z80, c0 + (unsigned long)n, &b->zline, 1);
			else
				zi_run(c0 + (unsigned long)n);
			ran = (int)(s_z80.cyc - c0);
			if (ran <= 0)
				ran = n;
			if (s_prof) {
				s_pf.zruns++;
				if (s_zpc)
					s_zpc[s_z80.pc]++;
			}
		}
		b->zirq_left -= ran;
		zc -= ran;
		// (QS_HZ / Z80_HZ = 7.5: the remainder is 0 or Z80_HZ / 2, the sum in halves without the 64-bit division)
		uint32_t qc;
		if (b->qs_frac == 0 || b->qs_frac == Z80_HZ / 2) {
			const uint32_t h = (b->qs_frac ? 1u : 0u) + (uint32_t)ran * (2u * QS_HZ / Z80_HZ);
			qc = h >> 1;
			b->qs_frac = h & 1 ? Z80_HZ / 2 : 0;
		} else {
			b->qs_frac += (uint64_t)ran * QS_HZ;
			qc = (uint32_t)(b->qs_frac / Z80_HZ);
			b->qs_frac -= (uint64_t)qc * Z80_HZ;
		}
		b->qs_acc += qc;
		if (b->qs_acc < 2496)
			continue;
		// (a sample made: the ready flag may change. A pass reading it is left, a probe's steps so far are no pass)
		if (s_zf_p >= 0 && s_zi[s_zf_p].qs)
			s_zf_p = -1;
		if (s_zp_on)
			zi_probe_bad();
		const uint64_t q0 = s_prof ? prof_ns() : 0;
		if (s_qs->as) {   // (ADR-495: made by the worker's copy, taken at the frame's end)
			int k = 0;
			while (b->qs_acc >= 2496) {
				b->qs_acc -= 2496;
				k++;
			}
			qsound_step(s_qs, k);
			s_qn = s_qn + k < QS_MAX ? s_qn + k : QS_MAX;
			if (s_prof) {
				s_pf.qn += (uint32_t)k;
				s_pf.q_ns += prof_ns() - q0;
				pf_qn_at((uint32_t)k);
			}
			continue;
		}
		while (b->qs_acc >= 2496) {
			b->qs_acc -= 2496;
			int32_t l = 0, r = 0;
			qsound_render(s_qs, &l, &r, 1);
			if (s_qn < QS_MAX) {
				s_qbuf[2 * s_qn] = (int16_t)(l < -32768 ? -32768 : l > 32767 ? 32767 : l);
				s_qbuf[2 * s_qn + 1] = (int16_t)(r < -32768 ? -32768 : r > 32767 ? 32767 : r);
				s_qn++;
			}
			if (s_prof)
				s_pf.qn++;
		}
		if (q0)
			s_pf.q_ns += prof_ns() - q0;
	}
	if (soft && zc < 0)   // (ADR-505: a run past a soft end (up to an IRQ there): the longer catch-up goes on from it)
		s_z_owe = zc;
	if (s_zp_on) {   // (a probe ends with the run: the RAM's pages back on the map)
		zi_probe_map(0);
		s_zi_cool = 64;
	}
}
static void soundlatch_w(uint8_t v)
{
	z_catch_up();
	bq_push(BQ_ZLATCH, 0, v, 0, 0);
}
static void soundlatch_do(uint8_t v)
{
	b->soundlatch = v;
	if (!b->latch_pending && !s_glpracr)
		z80_gen_nmi(&s_z80);
	b->latch_pending = 1;
}

// ---- the other boards' sound: the sound CPU run up to the main CPU's time in short slices, its chip rendered
// to the CPU's time before each access and after each slice; the samples go to s_qbuf as the QSound's do ----
#define SUB_SLICE 64u
static uint32_t s_sub_slice = SUB_SLICE;   // (RBX_ZN_SLICE: another, a test)
// (ADR-491) the Raizing 68000: its 64-cycle slices in one m68k_execute_grid up to the next stop (the same cycles, the
// same clock at each access; its YMF271 timers end the run as they end a slice; its IRQ lines change outside runs),
// without a return here after each slice. The chip still catches up at each access and after the run (its samples do
// not depend on where it is caught up)
static int s_sub_grid;
static int s_in_exec;
static uint64_t sub_now(void)
{
	if (s_sub == SUB_Z80 && s_in_exec)
		return s_slice_t + (uint64_t)(s_z80.cyc - s_slice_c0);
	if (s_sub == SUB_68K && s_in_exec)
		return s_slice_t + (uint64_t)m68k_cycles_run();
	return b->sub_t;
}
static void chip_put(const int32_t *l, const int32_t *r, int n, int shift)
{
	for (int i = 0; i < n && s_qn < QS_MAX; i++) {
		int32_t vl = (int32_t)(((int64_t)(l[i] >> shift) * s_chip_gain) >> 8);
		int32_t vr = (int32_t)(((int64_t)(r[i] >> shift) * s_chip_gain) >> 8);
		s_qbuf[2 * s_qn] = (int16_t)(vl < -32768 ? -32768 : vl > 32767 ? 32767 : vl);
		s_qbuf[2 * s_qn + 1] = (int16_t)(vr < -32768 ? -32768 : vr > 32767 ? 32767 : vr);
		s_qn++;
	}
}
// the chip up to sound CPU cycle t
// (ADR-491) the YMF271's samples made on the second aux worker (ymf271_set_async, as MS32 and SPI; RBX_ZN_YMFSYNC=1:
// here): its render queued with the writes, the samples the same values, put in the frame's buffer at its end
static int s_ymf_pend;          // (samples queued since the last take)
static int32_t *s_ymf_buf;      // (4 * QS_MAX)
static void ymf_job(void) { ymf271_async_job(s_ymf, 0); }
static void qs_job(void) { qsound_async_job(s_qs); }
static void ymf_kick(void *u) { (void)u; rbx_aux2_kick(); }
static void ymf_sync(void *u) { (void)u; rbx_aux2_sync(); }
static void chip_put(const int32_t *l, const int32_t *r, int n, int shift);
static void ymf_take(void)
{
	if (!s_ymf || !s_ymf->wk || !s_ymf_buf)
		return;
	const uint64_t t0 = s_prof ? prof_ns() : 0;
	int n = s_ymf_pend;
	s_ymf_pend = 0;
	if (n > QS_MAX)
		n = QS_MAX;
	ymf271_async_take(s_ymf, s_ymf_buf, n);
	int32_t l[256], r[256];
	for (int done = 0; done < n;) {
		const int k = n - done > 256 ? 256 : n - done;
		for (int i = 0; i < k; i++) {
			l[i] = s_ymf_buf[4 * (done + i)];
			r[i] = s_ymf_buf[4 * (done + i) + 1];
		}
		chip_put(l, r, k, 2);   // (full scale 32768 << 2)
		done += k;
	}
	if (s_prof) {
		const uint64_t dt = prof_ns() - t0;
		s_pf.q_ns += dt;
		s_pf.z_ns += dt;
		s_pf.take_ns += dt;
		s_pf.qn += (uint32_t)n;
	}
}
static void chip_to_run(uint64_t t);
static void chip_to(uint64_t t)
{
	if (!s_prof) {
		chip_to_run(t);
		return;
	}
	const uint32_t n0 = s_qn;
	const int p0 = s_ymf_pend;
	const uint64_t t0 = prof_ns();
	chip_to_run(t);
	s_pf.q_ns += prof_ns() - t0;
	s_pf.qn += (uint32_t)(s_qn - n0);
	if (s_ymf_pend > p0)
		pf_qn_at((uint32_t)(s_ymf_pend - p0));
}
// (ADR-570) the Raizing 68000 polls the YMF271's status a few hundred times a frame between its runs' ends, and each
// read rendered the chip up to it: ~250 renders of ~3 samples a frame, the render's own cost (per group and slot) about
// as much as its samples'. A read that ymf271_quiet_for says can see nothing new from those samples (no end flag set
// in them) and whose split cannot change them (no slot that gates its group going quiet in them) is answered without
// rendering; the samples up to it (s_lz_to) are rendered at the next render in one go (lz_flush), then that render from
// there as before (the same pieces from the last read on). Reads only within a run: each run's end renders. The same
// samples and chip state (RBX_ZN_NOLAZY=1: a render at each read as before)
static uint64_t s_lz_to;   // (samples up to here owed, > b->chip_n when some are)
static int s_lz_off;
// (the chip's quiet horizon made at chip_n s_lz_hz_n after the write count s_lz_hz_gen)
static uint64_t s_lz_hz_n = ~0ull;
static uint32_t s_lz_gen, s_lz_hz_gen;
// (the reads as the sound CPU's times: the last owed one (s_lz_pend), the first that has a sample to render, the
// first past the horizon; the owed samples s_lz_to made from s_lz_t at the next render)
static uint64_t s_lz_t, s_lz_t_new, s_lz_t_hz;
static int s_lz_pend;
static void lz_flush(void)
{
	int32_t m[4 * 256], l[256], r[256];
	while (b->chip_n < s_lz_to) {
		const int n = (int)(s_lz_to - b->chip_n > 256 ? 256 : s_lz_to - b->chip_n);
		b->chip_n += (uint64_t)n;
		ymf271_render(s_ymf, m, n);
		for (int i = 0; i < n; i++) {
			l[i] = m[4 * i];
			r[i] = m[4 * i + 1];
		}
		chip_put(l, r, n, 2);   // (full scale 32768 << 2)
	}
}
static void chip_to_run(uint64_t t)
{
	int32_t l[256], r[256];
	if (s_ym_on) {   // (the YM2610B at twice the Z80's clock, its timers counted at its samples)
		while (b->ym_clk < t * 2) {
			uint64_t d = t * 2 - b->ym_clk;
			if (d > 144u * 200u)
				d = 144u * 200u;
			b->ym_clk += d;
			memset(l, 0, sizeof(l));
			memset(r, 0, sizeof(r));
			const int n = rbx_ym_advance_lr(0, (uint32_t)d, l, r, 256);
			chip_put(l, r, n, 0);
		}
		return;
	}
	if (!s_chip_rate)
		return;
	const uint64_t due = t * s_chip_rate / s_sub_hz;
	if (s_lz_pend) {
		s_lz_pend = 0;
		s_lz_to = s_lz_t * s_chip_rate / s_sub_hz;
		if (s_lz_to > b->chip_n)
			lz_flush();
	}
	while (b->chip_n < due) {
		int n = (int)(due - b->chip_n > 256 ? 256 : due - b->chip_n);
		b->chip_n += (uint64_t)n;
		if (s_ymf && s_ymf->wk) {   // (on the worker: the samples taken at the frame's end, ymf_take)
			int32_t m[4 * 64];
			for (int done = 0; done < n;) {
				const int k = n - done > 64 ? 64 : n - done;
				ymf271_render(s_ymf, m, k);
				done += k;
			}
			s_ymf_pend += n;
		} else if (s_ymf) {
			int32_t m[4 * 64];
			for (int done = 0; done < n;) {
				const int k = n - done > 64 ? 64 : n - done;
				ymf271_render(s_ymf, m, k);
				for (int i = 0; i < k; i++) {
					l[done + i] = m[4 * i];
					r[done + i] = m[4 * i + 1];
				}
				done += k;
			}
			chip_put(l, r, n, 2);   // (full scale 32768 << 2)
		} else if (s_ymz_on) {
			memset(l, 0, sizeof(int32_t) * (size_t)n);
			memset(r, 0, sizeof(int32_t) * (size_t)n);
			ymz280b_render(&s_ymz, l, r, n);
			chip_put(l, r, n, 0);
		}
	}
}
static void chip_sync(void) { chip_to(sub_now()); }
// (ADR-570) before a Raizing YMF271 read: the render up to it owed when the samples cannot change what it reads
static void chip_sync_read(void)
{
	if (!s_lz_off && s_ymf && !s_ymf->wk && s_chip_rate) {
		const uint64_t t = sub_now();
		if (s_lz_hz_n != b->chip_n || s_lz_hz_gen != s_lz_gen) {   // (the horizon again after a render or a write)
			s_lz_hz_n = b->chip_n;
			s_lz_hz_gen = s_lz_gen;
			const uint64_t hz = b->chip_n + (uint64_t)ymf271_quiet_horizon(s_ymf);
			// (as times: the first t whose sample count t * rate / sub_hz passes x is ceil((x + 1) * sub_hz / rate))
			s_lz_t_new = ((b->chip_n + 1) * s_sub_hz + s_chip_rate - 1) / s_chip_rate;
			s_lz_t_hz = ((hz + 1) * s_sub_hz + s_chip_rate - 1) / s_chip_rate;
		}
		if (t < s_lz_t_new)
			return;   // (no sample up to it: chip_sync would render nothing)
		if (t < s_lz_t_hz) {   // (its samples within the horizon: owed)
			s_lz_t = t;
			s_lz_pend = 1;
			return;
		}
	}
	chip_sync();
}

static void sub_run_to(uint64_t target, int soft)
{
	while (b->sub_t < target) {
		uint64_t end = target;
		for (int i = 0; i < 2; i++)
			if (b->ymf_at[i] && b->ymf_at[i] <= b->sub_t) {
				b->ymf_at[i] = 0;
				chip_to(b->sub_t);
				ymf271_timer_expired(s_ymf, i);   // (may start it again)
				s_lz_gen++;   // (ADR-570: the quiet horizon made again, as after a write)
			}
		for (int i = 0; i < 2; i++)
			if (b->ymf_at[i] && b->ymf_at[i] < end)
				end = b->ymf_at[i];
		uint32_t n = (uint32_t)(end - b->sub_t);
		if (n > s_sub_slice && !s_sub_grid)
			n = s_sub_slice;
		if (!n)
			n = 1;
		// (ADR-505, a soft catch-up: only slices whose length the soft end does not set (whole ones, or up to a timer
		// before it); the rest is the next catch-up's, as its run would make them)
		const int whole = soft && end == target;
		if (whole && n < s_sub_slice && !s_sub_grid)
			break;
		uint32_t ran = n;
		s_slice_t = b->sub_t;
		if (whole && s_sub_grid) {
			s_in_exec = 1;
			const int c = m68k_execute_grid_whole((int)n, (int)SUB_SLICE);
			s_in_exec = 0;
			if (c <= 0)
				break;
			ran = (uint32_t)c;
		} else if (s_sub == SUB_Z80) {
			if (!b->sub_reset) {
				s_slice_c0 = s_z80.cyc;
				s_in_exec = 1;
				z80_run(&s_z80, s_slice_c0 + n, &b->zirq, 0);
				s_in_exec = 0;
				ran = (uint32_t)(s_z80.cyc - s_slice_c0);
			}
		} else {
			s_in_exec = 1;
			const int c = s_sub_grid ? m68k_execute_grid((int)n, (int)SUB_SLICE) : m68k_execute((int)n);
			s_in_exec = 0;
			ran = c > 0 ? (uint32_t)c : n;
		}
		if (!ran)
			ran = n;
		if (s_prof) {
			s_pf.zruns++;
			s_pf.zcyc += ran;
			if (s_zpc && s_sub == SUB_68K)   // (the 68000: 8-byte buckets, printed as their address / 8)
				s_zpc[(m68k_get_reg(NULL, M68K_REG_PC) >> 3) & 0xffff]++;
		}
		b->sub_t += ran;
		// (ADR-505: also after a soft run. A render's length can matter (a group or PCM slot found off at its start is
		// not run to its end: SPI viprp1 changed with renders joined), but the hashes are the same with this render
		// end and not without it (bldyror2, beastrzr boot): kept)
		chip_to(b->sub_t);
	}
}
// the sound CPU up to the main CPU's time
static void sub_catch_up_run(void);
static void sub_catch_up(void)
{
	if (!s_sub)
		return;
	if (!s_prof) {
		sub_catch_up_run();
		return;
	}
	const uint64_t t0 = prof_ns();
	sub_catch_up_run();
	s_pf.z_ns += prof_ns() - t0;
	s_pf.catchups++;
}
static void sub_catch_up_run(void)
{
	const uint32_t t = s_soft ? s_soft_t : now();
	const uint32_t d = t - b->sub_last;
	b->sub_last = t;
	b->sub_frac += (uint64_t)d * s_sub_hz;
	const uint64_t c = b->sub_frac / PSX_HZ;
	b->sub_frac -= c * PSX_HZ;
	b->sub_target += c;
	bq_push(BQ_SUBRUN, s_soft, 0, 0, b->sub_target);   // (ADR-514: on the board's worker, or here)
}

// the YMF271's timers (in its clocks) as sound CPU cycles
#define YMF_HZ 16934400u
static void ymf_timer(void *user, int which, int64_t clocks)
{
	(void)user;
	if (clocks < 0)
		b->ymf_at[which] = 0;
	else {
		const uint64_t c = ((uint64_t)clocks * s_sub_hz + YMF_HZ - 1) / YMF_HZ;
		b->ymf_at[which] = sub_now() + (c ? c : 1);
		if (s_in_exec)
			m68k_end_timeslice();
	}
}
static uint8_t ymf_mem_r(void *user, uint32_t addr) { (void)user; (void)addr; return 0; }
static void ymf_mem_w(void *user, uint32_t addr, uint8_t data) { (void)user; (void)addr; (void)data; }
static void ymz_irq(void *user, int state)
{
	(void)user;
	m68k_bus_set_line(2, state);   // (Atlus; cbaj leaves it out)
}
static void ym_irq(int state) { b->zirq = state; }

// Taito FX-1A: the Z80 (4 MHz) with the YM2610B and the TC0140SYT; cbaj: the Z80 (4 MHz) with the YMZ280B and FIFOs
static void fz_bank(void)
{
	const uint32_t base = (uint32_t)(b->zbank & 7) * 0x4000u;
	for (int p = 0; p < 0x40; p++) {
		const uint32_t o = base + (uint32_t)p * 0x100u;
		s_zmap[0x40 + p] = o + 0x100u <= s_srom_size ? s_srom + o : NULL;
	}
}
static uint8_t fz_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (s_m->kind == ZN_FX1A) {
		if (a >= 0xe000 && a <= 0xe003) {
			chip_sync();
			return rbx_ym_read(0, a & 3);
		}
		if (a == 0xe201)
			return tc0140syt_slave_comm_r(&b->syt);
	}
	return 0;
}
static void fz_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m->kind == ZN_CBAJ) {
		if (a >= 0x8000)
			s_sram[a - 0x8000] = v;
		return;
	}
	if (a >= 0xc000 && a < 0xe000)
		s_sram[a - 0xc000] = v;
	else if (a >= 0xe000 && a <= 0xe003) {
		chip_sync();
		rbx_ym_write(0, a & 3, v);
	} else if (a == 0xe200)
		tc0140syt_slave_port_w(&b->syt, v);
	else if (a == 0xe201)
		tc0140syt_slave_comm_w(&b->syt, v);
	else if (a == 0xf200) {
		b->zbank = v & 7;
		fz_bank();
	}
}
static uint8_t fz_in(z80 *z, uint8_t p)
{
	(void)z;
	if (s_m->kind == ZN_CBAJ) {
		if (p == 0x84 || p == 0x85) {
			chip_sync();
			return ymz280b_read(&s_ymz, p & 1);
		}
		if (p == 0x90)
			return (uint8_t)fifo7200_read(&b->fifo[0]);
		if (p == 0x91)
			return (uint8_t)(fifo7200_ef_r(&b->fifo[0]) << 1);
	}
	return 0;
}
static void fz_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_m->kind == ZN_CBAJ) {
		if (p == 0x84 || p == 0x85) {
			chip_sync();
			ymz280b_write(&s_ymz, p & 1, v);
		} else if (p == 0x90)
			fifo7200_write(&b->fifo[1], v);
	}
}
static void fz_reset(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = fz_read;
	s_z80.write_byte = fz_write;
	s_z80.port_in = fz_in;
	s_z80.port_out = fz_out;
	memset(s_zmap, 0, sizeof(s_zmap));
	if (s_m->kind == ZN_CBAJ) {
		for (int p = 0; p < 0x80; p++)
			s_zmap[p] = (uint32_t)(p + 1) * 0x100u <= s_srom_size ? s_srom + p * 0x100 : NULL;
		for (int p = 0; p < 0x80; p++)
			s_zmap[0x80 + p] = s_sram + p * 0x100;
	} else {
		for (int p = 0; p < 0x40; p++)
			s_zmap[p] = (uint32_t)(p + 1) * 0x100u <= s_srom_size ? s_srom + p * 0x100 : NULL;
		for (int p = 0; p < 0x20; p++)
			s_zmap[0xc0 + p] = s_sram + p * 0x100;
		fz_bank();
	}
	s_z80.read_map = s_zmap;
	s_z80.op_rom = NULL;
}
static void syt_nmi(int state)
{
	if (state && !b->nmi_line && !b->sub_reset)
		z80_gen_nmi(&s_z80);
	b->nmi_line = (uint8_t)state;
}
static void syt_reset(int state)
{
	if (state && !b->sub_reset)
		fz_reset();   // (MAME: the reset line held, the CPU starts again when it drops)
	b->sub_reset = (uint8_t)(state != 0);
}

// Eighting / Raizing and Atlus: the 68000
static uint8_t sm_r8(uint32_t a)
{
	if (s_m->kind == ZN_RAIZING) {
		if (a >= 0x100000 && a < 0x100020 && (a & 1)) {
			chip_sync_read();
			return ymf271_read(s_ymf, (int)((a - 0x100000) >> 1));
		}
		if (a == 0x180009)
			return b->latch8;
	} else {
		if (a >= 0x200000 && a < 0x200004 && (a & 1)) {
			chip_sync();
			return ymz280b_read(&s_ymz, (int)((a - 0x200000) >> 1));
		}
		if ((a & ~1u) == 0x100000) {
			b->latch_full = 0;
			m68k_bus_set_line(3, 0);
			return (uint8_t)(a & 1 ? b->latch16 : b->latch16 >> 8);
		}
	}
	return 0;
}
static uint16_t sm_r16(uint32_t a)
{
	if (s_m->kind == ZN_ATLUS && a == 0x100000) {
		b->latch_full = 0;
		m68k_bus_set_line(3, 0);
		return b->latch16;
	}
	return (uint16_t)(sm_r8(a) << 8 | sm_r8(a + 1));
}
static void sm_w8(uint32_t a, uint8_t v)
{
	if (s_m->kind == ZN_RAIZING) {
		if (a >= 0x100000 && a < 0x100020 && (a & 1)) {
			chip_sync();
			ymf271_write(s_ymf, (int)((a - 0x100000) >> 1), v);
			s_lz_gen++;
		}
	} else if (a >= 0x200000 && a < 0x200004 && (a & 1)) {
		chip_sync();
		ymz280b_write(&s_ymz, (int)((a - 0x200000) >> 1), v);
	}
}
static void sm_w16(uint32_t a, uint16_t v) { sm_w8(a + 1, (uint8_t)v); }
static void sm_reset(void)
{
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_select(NULL);
	m68k_bus_reset_map();
	m68k_bus.read8 = sm_r8;
	m68k_bus.read16 = sm_r16;
	m68k_bus.write8 = sm_w8;
	m68k_bus.write16 = sm_w16;
	if (s_m->kind == ZN_RAIZING) {
		m68k_bus_map(0x000000, 0x07ffff, s_srom, s_srom_size < 0x80000u ? s_srom_size : 0x80000u, 1, 0);
		m68k_bus_map(0x080000, 0x0fffff, s_sram, 0x80000, 1, 1);
	} else {
		m68k_bus_map(0x000000, 0x03ffff, s_srom, s_srom_size < 0x40000u ? s_srom_size : 0x40000u, 1, 0);
		m68k_bus_map(0x700000, 0x70ffff, s_sram, 0x10000, 1, 1);
	}
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

// the main CPU's side
static void sub_reset_all(void)
{
	if (!s_sub)
		return;
	b->sub_t = b->sub_target = b->sub_frac = b->chip_n = b->ym_clk = 0;
	s_lz_to = 0;
	s_lz_pend = 0;
	s_lz_hz_n = ~0ull;
	b->ymf_at[0] = b->ymf_at[1] = 0;
	b->sub_last = now();
	b->sub_reset = 0;
	b->latch8 = b->latch_full = b->nmi_line = 0;
	b->latch16 = 0;
	b->zirq = 0;
	b->zbank = 1;   // (FX-1A: MAME's soundbank set_entry(1))
	memset(s_sram, 0, s_sram_size);
	if (s_m->kind == ZN_FX1A) {
		tc0140syt_reset(&b->syt);
		b->syt.reset_line = 0;
	}
	if (s_m->kind == ZN_CBAJ) {
		fifo7200_init(&b->fifo[0], 0x400);
		fifo7200_init(&b->fifo[1], 0x400);
	}
	if (s_sub == SUB_Z80)
		fz_reset();
	else
		sm_reset();
	if (s_ym_on)
		rbx_ym_reset(0);
	if (s_ymf)
		ymf271_reset(s_ymf);
	if (s_ymz_on)
		ymz280b_reset(&s_ymz);
}
static void syt_hooks(void)
{
	b->syt.nmi = syt_nmi;
	b->syt.reset = syt_reset;
	b->syt.sync = sub_catch_up;
}

static void map_other(void);
static int other_r8(uint32_t a);

// ---- the main CPU's bus ----
static uint8_t port8(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t boardconfig(void)
{
	// rev = 1 (64 | 32), vmem 2M (8), mem 4M (1)
	return (uint8_t)(64 | 32 | (s_m->vram2 ? 8 : 0) | 1);
}
static uint8_t rom_byte(const uint8_t *r, uint32_t size, uint32_t o) { return o < size ? r[o] : 0xff; }
static uint32_t bank_off(uint32_t a) { return 0x400000u + (uint32_t)b->rombank * 0x400000u + (a - 0x1f400000u); }

// the byte at a (no side effects but the ones MAME's 8-bit handlers have)
static uint8_t bus_r8(uint32_t a)
{
	if (a >= 0x1fc00000u)
		return psxRegs.ptrs.psxR[(a - 0x1fc00000u) & PSX_ROM_MASK];
	if (s_m->kind == ZN_CAPCOM) {
		if (a < 0x1f400000u && a >= 0x1f000000u)
			return rom_byte(s_bank, s_bank_size, a - 0x1f000000u);
		if (a >= 0x1f400000u && a < 0x1f800000u)
			return rom_byte(s_bank, s_bank_size, bank_off(a));
		if (a >= 0x1fb80000u && a < 0x1fc00000u)
			return rom_byte(s_country, s_country_size, a - 0x1fb80000u);
		if ((a & ~3u) == 0x1fb40010u)
			return a & 3 ? 0 : port8(s_kick[0]);
		if ((a & ~3u) == 0x1fb40020u)
			return a & 3 ? 0 : port8(s_kick[1]);
	} else {
		const int v = other_r8(a);
		if (v >= 0)
			return (uint8_t)v;
	}
	switch (a & ~3u) {
	case 0x1fa00000u: return a & 3 ? 0 : (uint8_t)(port8(s_port[0]) & ~s_fb_p1);
	case 0x1fa00100u: return a & 3 ? 0 : port8(s_port[1]);
	case 0x1fa00200u: return a & 3 ? 0 : port8(s_port[2]);
	case 0x1fa00300u: return a & 3 ? 0 : port8(s_port[3]);
	case 0x1fa10000u: return a & 3 ? 0 : port8(s_port[4]);
	case 0x1fa10100u: return a & 3 ? 0 : port8(s_port[5]);
	}
	if (a == 0x1fa10200u)
		return boardconfig();
	if (a == 0x1fa10300u)
		return b->znsecsel;
	if (a == 0x1fa20000u)
		return b->coin;
	if (a >= 0x1faf0000u && a < 0x1faf0800u)
		return b->eeprom[a - 0x1faf0000u];
	if (a >= 0x1fb20000u && a < 0x1fb20008u)
		return 0xff;
	if (s_sio_log > 1)
		fprintf(stderr, "f%u unmapped r %08x pc %08x\n", s_frame, a, psxRegs.pc);
	return 0;
}

static void znsecsel_w(uint8_t v)
{
	if (s_sio_log)
		fprintf(stderr, "f%u S %02x\n", s_frame, v);
	cat702_select(&b->cat[0], (v >> 2) & 1);   // (both CAT702s on every board here)
	cat702_select(&b->cat[1], (v >> 3) & 1);
	if (s_m->kind == ZN_RAIZING) {
		b->bank = v & 3;
		map_other();
	}
	znmcu_analog_read(&b->mcu, (v >> 4) & 1);
	znmcu_trackball_read(&b->mcu, (v >> 5) & 1);
	znmcu_select(&b->mcu, (v & 0x8c) != 0x8c);
	b->znsecsel = v;
}

static void map_bank(void);
static void map_other(void);
// the other boards' ROM windows: the source of the byte at a (-1: not a window)
static int win_off(uint32_t a, const uint8_t **src, uint32_t *size)
{
	*src = s_bank;
	*size = s_bank_size;
	switch (s_m->kind) {
	case ZN_FX1A: case ZN_FX1B: case ZN_RAIZING: case ZN_ATLUS: case ZN_TECMO: case ZN_CBAJ:
		if (a >= 0x1f000000u && a < 0x1f800000u)
			return (int)((uint32_t)b->bank * 0x800000u + (a - 0x1f000000u));
		break;
	case ZN_VISCO:
		if (a >= 0x1f000000u && a < 0x1f280000u) {
			*src = s_fixed;
			*size = s_fixed_size;
			return (int)(a - 0x1f000000u);
		}
		if (a >= 0x1fb00000u && a < 0x1fc00000u)
			return (int)((uint32_t)b->bank * 0x100000u + (a - 0x1fb00000u));
		break;
	case ZN_NBAJAM:
		if (a >= 0x1f000000u && a < 0x1f800000u) {
			const uint32_t x = a - 0x1f000000u;
			if (x < 0x200000u)
				return (int)((uint32_t)b->nba_e[0] * 0x200000u + x);
			if (b->nba_map)
				return (int)((uint32_t)b->nba_e[1] * 0x200000u + (x - 0x200000u));
		}
		break;
	}
	return -1;
}
static int other_r8(uint32_t a)
{
	const uint8_t *src;
	uint32_t size;
	const int o = win_off(a, &src, &size);
	if (o >= 0)
		return (uint32_t)o < size && src ? src[o] : 0;
	switch (s_m->kind) {
	case ZN_FX1A:
		if (a == 0x1fb80002u) {
			return tc0140syt_master_comm_r(&b->syt);   // (syncs the Z80 first)
		}
		break;
	case ZN_FX1B:
		if (a >= 0x1fb00000u && a < 0x1fb00400u)
			return (a & 1) ? 0 : b->nvx[((a - 0x1fb00000u) >> 2) * 2 + ((a >> 1) & 1)];
		if (a >= 0x1fbe0000u && a < 0x1fbe0200u)
			return (a & 1) ? 0 : b->shared[((a - 0x1fbe0000u) >> 2) * 2 + ((a >> 1) & 1)];
		break;
	case ZN_CBAJ:
		if (a == 0x1fb00000u) {
			sub_catch_up();
			return (uint8_t)fifo7200_read(&b->fifo[1]);
		}
		if (a == 0x1fb00003u) {
			sub_catch_up();
			return (uint8_t)(fifo7200_ef_r(&b->fifo[1]) << 1);
		}
		break;
	case ZN_NBAJAM:
		if (a >= 0x1f200000u && a < 0x1f208000u && !b->nba_map)
			return b->nvx[a - 0x1f200000u];
		if (a == 0x1fbfff08u || a == 0x1fbfff09u)
			return a & 1 ? 0x04 : 0x00;   // (sound_08_r: 0x400)
		if (a == 0x1fbfff80u || a == 0x1fbfff81u)
			return 0xff;
		break;
	}
	return -1;
}
static void nba_bank_w(int offset, uint16_t data)
{
	b->nba_bank[offset] = data;
	const uint8_t e0 = (uint8_t)(((b->nba_bank[0] >> 4) & 1) | ((b->nba_bank[0] & 7) << 1));
	const uint8_t e1 = (uint8_t)(((~b->nba_bank[1] >> 4) & 1) | ((b->nba_bank[1] & 7) << 1));
	if (offset == 0) {
		if (b->nba_bank[0] == 0)
			b->nba_map = 0;
		else {
			b->nba_map = 1;
			b->nba_e[1] = e1;
		}
		b->nba_e[0] = e0;
	} else if (b->nba_bank[0] != 0) {
		b->nba_map = 1;
		b->nba_e[1] = e1;
	}
	map_other();
}
// the other boards' 16-bit registers (MAME's 16-bit handlers: one call for the half-word): 1 = done
static int other_w16(uint32_t a, uint16_t v)
{
	if (s_m->kind == ZN_ATLUS && a == 0x1fb00000u) {
		sub_catch_up();
		b->latch16 = v;
		b->latch_full = 1;
		m68k_bus_set_line(3, 1);
		return 1;
	}
	if (s_m->kind == ZN_NBAJAM) {
		if (a == 0x1fbfff00u || a == 0x1fbfff02u) {
			nba_bank_w((int)((a >> 1) & 1), v);
			return 1;
		}
		if (a == 0x1fbfff12u || a == 0x1fbfff80u)
			return 1;   // (acpsx_10_w; the RAX's data latch: no sound board)
	}
	return 0;
}
static int other_w8(uint32_t a, uint8_t v)
{
	if ((s_m->kind == ZN_ATLUS && (a & ~1u) == 0x1fb00000u) ||
	    (s_m->kind == ZN_NBAJAM && ((a & ~3u) == 0x1fbfff00u || (a & ~1u) == 0x1fbfff12u || (a & ~1u) == 0x1fbfff80u)))
		return other_w16(a & ~1u, (a & 1) ? (uint16_t)(v << 8) : v);
	switch (s_m->kind) {
	case ZN_FX1A: case ZN_FX1B:
		if (a == 0x1fb40000u) {
			b->bank = v & 3;
			if (!(v & 0x20) && b->wd_ck)   // (bit 5: the MB3773 watchdog's clock, restarted on its falling edge)
				b->wd_frames = 0;
			b->wd_ck = v & 0x20;
			map_other();
			return 1;
		}
		if (s_m->kind == ZN_FX1A) {
			if (a == 0x1fb80000u) {
				tc0140syt_master_port_w(&b->syt, v);
				return 1;
			}
			if (a == 0x1fb80002u) {
				tc0140syt_master_comm_w(&b->syt, v);
				return 1;
			}
		} else {
			if (a >= 0x1fb00000u && a < 0x1fb00400u) {
				if (!(a & 1)) {
					uint8_t *p = &b->nvx[((a - 0x1fb00000u) >> 2) * 2 + ((a >> 1) & 1)];
					if (*p != v) {
						*p = v;
						nv_written();
					}
				}
				return 1;
			}
			if (a >= 0x1fbe0000u && a < 0x1fbe0200u) {
				if (!(a & 1))
					b->shared[((a - 0x1fbe0000u) >> 2) * 2 + ((a >> 1) & 1)] = v;
				return 1;
			}
		}
		break;
	case ZN_RAIZING:
		if (a == 0x1fb00000u) {
			sub_catch_up();
			bq_push(BQ_LATCH8, 0, v, 0, 0);
			return 1;
		}
		if (a == 0x1fb00004u) {
			sub_catch_up();
			bq_push(BQ_IRQ2, 0, 0, 0, 0);
			return 1;
		}
		break;
	case ZN_ATLUS:
		if (a == 0x1fb00002u) {
			b->bank = v & 3;
			map_other();
			return 1;
		}
		break;
	case ZN_VISCO:
		if (a == 0x1fb00000u) {
			b->bank = v;
			map_other();
			return 1;
		}
		break;
	case ZN_TECMO: case ZN_CBAJ:
		if (a == 0x1fb00006u) {
			b->bank = v;
			map_other();
			return 1;
		}
		if (s_m->kind == ZN_CBAJ && a == 0x1fb00000u) {
			sub_catch_up();
			fifo7200_write(&b->fifo[0], v);
			return 1;
		}
		break;
	case ZN_NBAJAM:
		if (a >= 0x1f200000u && a < 0x1f208000u) {   // (the 71256 in both maps)
			if (b->nvx[a - 0x1f200000u] != v) {
				b->nvx[a - 0x1f200000u] = v;
				nv_written();
			}
			return 1;
		}
		break;
	}
	return 0;
}
// the windows on the core's read tables, in 512 KB pieces (a piece past the ROM: the handlers, reading 0)
static void map_other(void)
{
	static const uint32_t bases[3] = { 0x1f000000u, 0x1fb00000u, 0 };
	for (int w = 0; bases[w]; w++) {
		if (s_m->kind != ZN_VISCO && w == 1)
			break;
		const uint32_t end = w ? 0x1fc00000u : 0x1f800000u;
		for (uint32_t a = bases[w]; a < end; a += 0x80000u) {
			const uint8_t *src;
			uint32_t size;
			const int o = win_off(a, &src, &size);
			const int o2 = win_off(a + 0x7ffffu, &src, &size);
			u8 *p = NULL;
			if (o >= 0 && o2 == o + 0x7ffff && src && (uint32_t)o + 0x80000u <= size)
				p = (u8 *)src + o;
			if (s_m->kind == ZN_NBAJAM && a == 0x1f200000u)
				p = NULL;   // (the SRAM's piece: the handlers)
			psxMemMapRead(a, 0x80000u, p);
		}
	}
}

static void bus_w8(uint32_t a, uint8_t v)
{
	if (s_prof)
		s_pf.bus++;
	if (s_m->kind != ZN_CAPCOM && other_w8(a, v))
		return;
	if (a == 0x1fa10300u) {
		znsecsel_w(v);
		return;
	}
	if (a == 0x1fa20000u) {
		b->coin = v;
		return;
	}
	if (a >= 0x1faf0000u && a < 0x1faf0800u) {
		if (b->eeprom[a - 0x1faf0000u] != v) {
			b->eeprom[a - 0x1faf0000u] = v;
			nv_written();
		}
		return;
	}
	if (s_m->kind == ZN_CAPCOM) {
		if (a == 0x1fb00000u) {
			b->rombank = v & 0x0f;
			map_bank();
			return;
		}
		if (a == 0x1fb60000u) {
			soundlatch_w(v);
			return;
		}
	}
	if (s_sio_log > 1)
		fprintf(stderr, "f%u unmapped w %08x %02x pc %08x\n", s_frame, a, v, psxRegs.pc);
}

static uint16_t zn2_hack(uint32_t a)   // (each read of the board)
{
	int h = 0;
	if (s_prof)
		s_pf.bus++;
	if (s_m->zn2 && a >= 0x1fa51c00u && a < 0x1fa51e00u)
		h = 1;
	else if (s_m->zn2 && (a & ~1u) == 0x1fa60000u)
		h = 2;
	if (h && s_sio_log > 1)
		fprintf(stderr, "f%u zn2 r %08x pc %08x\n", s_frame, a, psxRegs.pc);
	return (uint16_t)h;
}
static uint8_t zn_read8(uint32_t phys)
{
	const uint16_t h = zn2_hack(phys);
	if (h == 1)
		return 0;
	if (h == 2) {
		b->zn2_spu_hack ^= 8;
		return (uint8_t)((phys & 1) ? b->zn2_spu_hack >> 8 : b->zn2_spu_hack);
	}
	return bus_r8(phys);
}
static uint16_t zn_read16(uint32_t phys)
{
	phys &= ~1u;
	const uint16_t h = zn2_hack(phys);
	if (h == 1)
		return 0;
	if (h == 2) {
		b->zn2_spu_hack ^= 8;
		return b->zn2_spu_hack;
	}
	return (uint16_t)(bus_r8(phys) | (bus_r8(phys + 1) << 8));
}
static uint32_t zn_read32(uint32_t phys)
{
	phys &= ~3u;
	const uint16_t h = zn2_hack(phys);
	if (h == 1)
		return 0;
	if (h == 2) {
		b->zn2_spu_hack ^= 8;
		return b->zn2_spu_hack;
	}
	return (uint32_t)bus_r8(phys) | ((uint32_t)bus_r8(phys + 1) << 8) | ((uint32_t)bus_r8(phys + 2) << 16) |
	       ((uint32_t)bus_r8(phys + 3) << 24);
}
static void zn_write8(uint32_t phys, uint32_t v) { bus_w8(phys, (uint8_t)v); }
static void zn_write16(uint32_t phys, uint32_t v)
{
	phys &= ~1u;
	if (s_m->kind != ZN_CAPCOM && other_w16(phys, (uint16_t)v))
		return;
	bus_w8(phys, (uint8_t)v);
	bus_w8(phys + 1, (uint8_t)(v >> 8));
}
static void zn_write32(uint32_t phys, uint32_t v)
{
	phys &= ~3u;
	if (s_m->kind != ZN_CAPCOM) {
		for (int h = 0; h < 2; h++) {
			const uint32_t a = phys + 2u * (uint32_t)h;
			const uint16_t d = (uint16_t)(v >> (16 * h));
			if (!other_w16(a, d)) {
				bus_w8(a, (uint8_t)d);
				bus_w8(a + 1, (uint8_t)(d >> 8));
			}
		}
		return;
	}
	for (int i = 0; i < 4; i++)
		bus_w8(phys + (uint32_t)i, (uint8_t)(v >> (8 * i)));
}

// the ROM windows on the core's read tables (512 KB granularity): the fixed 4 MB, the bank, the country ROM
static void map_bank(void)
{
	if (s_m->kind != ZN_CAPCOM || s_bank_size < 0x400000u)
		return;
	const uint32_t o = bank_off(0x1f400000u);
	psxMemMapRead(0x1f400000u, 0x400000u, o + 0x400000u <= s_bank_size ? (u8 *)s_bank + o : NULL);
}
static void map_fixed(void)
{
	if (s_m->kind != ZN_CAPCOM)
		return;
	if (s_bank_size >= 0x400000u)
		psxMemMapRead(0x1f000000u, 0x400000u, (u8 *)s_bank);
	if (s_country_size >= 0x80000u)
		psxMemMapRead(0x1fb80000u, 0x80000u, (u8 *)s_country);
}

// ---- resets ----
static void zn_mem_reset(void)
{
	uint32_t n = s_bios_size;
	if (n > PSX_ROM_SIZE)
		n = PSX_ROM_SIZE;
	memset(psxRegs.ptrs.psxR, 0xff, PSX_ROM_SIZE);
	memcpy(psxRegs.ptrs.psxR, s_bios, n);
	b->rombank = 0;
	map_fixed();
	map_bank();
	if (s_m->kind != ZN_CAPCOM) {
		b->bank = 0;
		b->wd_ck = 0;
		b->wd_frames = 0;
		b->nba_map = 0;
		b->nba_e[0] = b->nba_e[1] = 0;
		b->nba_bank[0] = b->nba_bank[1] = 0;
		map_other();
	}
}

static void z_start(void);
static void zn_cpu_reset(void)
{
	bw_sync();   // (ADR-514)
	b->coin = 0;
	b->znsecsel = 0;
	b->zn2_spu_hack = 0;
	for (int c = 0; c < 2; c++) {
		char t[16];
		snprintf(t, sizeof(t), "cat702_%d", c + 1);
		uint32_t sz = 0;
		const uint8_t *tr = rbx_region_opt(t, &sz);
		cat702_init(&b->cat[c], sz >= 8 ? tr : NULL);
	}
	znmcu_init(&b->mcu, &s_mcu_if);
	b->z_last = now();
	b->z_frac = 0;
	if (s_m->kind == ZN_CAPCOM) {
		b->rombank = 0;
		map_bank();
		z_start();
	} else {
		b->bank = 0;
		b->nba_map = 0;
		b->nba_e[0] = b->nba_e[1] = 0;
		b->nba_bank[0] = b->nba_bank[1] = 0;
		memset(b->shared, 0, sizeof(b->shared));
		map_other();
		sub_reset_all();
	}
}

static void zn_dma5_done(void)
{
	HW_DMA5_CHCR &= SWAP32(~0x01000000u);
	DMA_INTERRUPT(5);
}
static void zn_dma5(uint32_t madr, uint32_t bcr, uint32_t chcr)
{
	(void)madr;
	(void)bcr;
	(void)chcr;
	zn_dma5_done();
}
// (ADR-505) the board's event: a soft catch-up of the sound CPU (its chip's samples to the worker), the next armed
#define SOFT_MARGIN 512u
static uint32_t s_soft_at;   // (the armed event's time)
static void soft_arm(void)
{
	if (s_soft_step) {
		set_event(PSXINT_S12, s_soft_step);
		s_soft_at = now() + s_soft_step;
	}
}
static void zn_event(void)
{
	if (!b || !s_soft_step)
		return;
	// (the run's end: the event's time less a margin, not the main CPU's time now: the recompiler takes an event at a
	// block's end, past its time; a margin against an access to the board after it timed a little before that end.
	// ARM (ari64): the sound with soft catch-ups differs from without, but the same with a soft event that runs
	// nothing: the recompiler's IRQ checks at the extra event, not the sound CPU's runs)
	s_soft_t = s_soft_at - SOFT_MARGIN;
	if ((int32_t)(s_soft_t - (s_qs ? b->z_last : b->sub_last)) <= 0) {
		soft_arm();
		return;
	}
	const uint64_t t0 = s_prof ? prof_ns() : 0;
	s_soft = 1;
	if (s_qs)
		z_run();
	else
		sub_catch_up_run();
	s_soft = 0;
	if (s_prof) {
		s_pf.z_ns += prof_ns() - t0;
		s_pf.soft++;
	}
	soft_arm();
}
static void zn_vblank(int state) { (void)state; }

static const psx_board_t zn_bus = { zn_read8, zn_read16, zn_read32, zn_write8, zn_write16, zn_write32, zn_mem_reset,
	zn_cpu_reset, zn_dma5, zn_dma5_done, zn_event, zn_vblank, 0x1f400000u, 0x400000u,
	sio_write, sio_read, sio_mode, sio_ctrl, sio_reset, sio_event };

// ---- the Capcom sound board's start ----
static void z_start(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = qz_read;
	s_z80.write_byte = qz_write;
	s_z80.port_in = qz_in;
	s_z80.port_out = qz_out;
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x80; p++)
		s_zmap[p] = (uint32_t)(p + 1) * 0x100u <= s_zrom_size ? s_zrom + p * 0x100 : NULL;
	for (int p = 0; p < 0x10; p++)
		s_zmap[0xf0 + p] = b->zram + p * 0x100;
	s_z80.read_map = s_zmap;
	s_z80.op_rom = NULL;
	z_bank(0);
	b->soundlatch = 0;
	b->latch_pending = 0;
	b->zline = 0;
	b->zirq_left = QZ_IRQ;
	b->qs_acc = 0;
	b->qs_frac = 0;
	s_z_owe = 0;
	if (s_qs)
		qsound_reset(s_qs);
}

// ---- the frame's sound: the SPU (MAME 0.35, the SPU's volume) and the QSound (1.0) resampled to 44.1 kHz ----
#define MIX_MAX 8192
static int sound_take(const int16_t **pcm)
{
	const int n = psx_spu_take(pcm);
	s_frame++;
	if (s_sio_log > 2 && s_frame % 30 == 0)
		fprintf(stderr, "f%u pc %08x ra %08x epc %08x\n", s_frame, psxRegs.pc, psxRegs.GPR.n.ra, psxRegs.CP0.n.EPC);
	if (s_sio_log > 3 && s_frame == 300) {   // (RBX_ZN_SIO=4: the code at RBX_ZN_DUMP)
		const uint32_t at = (uint32_t)strtoul(getenv("RBX_ZN_DUMP") ? getenv("RBX_ZN_DUMP") : "0", NULL, 16) & 0x3ffffc;
		for (uint32_t i = 0; i < 0x80; i += 4)
			fprintf(stderr, "m %08x %08x\n", 0x80000000u + at + i, *(uint32_t *)(psxRegs.ptrs.psxM + at + i));
		fprintf(stderr, "hw dpcr %08x dma4 %08x %08x %08x dicr %08x istat %08x imask %08x spucnt %04x spustat %04x\n",
		        SWAPu32(psxHu32(0x10f0)), SWAPu32(psxHu32(0x10c0)), SWAPu32(psxHu32(0x10c4)), SWAPu32(psxHu32(0x10c8)), SWAPu32(psxHu32(0x10f4)),
		        SWAPu32(psxHu32(0x1070)), SWAPu32(psxHu32(0x1074)), SWAPu16(psxHu16(0x1daa)), SWAPu16(psxHu16(0x1dae)));
	}
	if ((!s_qs && !s_sub) || !s_mix || n <= 0 || n > MIX_MAX)
		return n;
	if (s_qs) {
		z_catch_up();
		if (s_qs->as) {   // (the worker's samples of the frame: the same count, the same values)
			const uint64_t w0 = s_prof ? prof_ns() : 0;
			s_qn = qsound_async_take(s_qs, s_qbuf, QS_MAX);
			if (s_prof) {
				const uint64_t dt = prof_ns() - w0;
				s_pf.q_ns += dt;
				s_pf.z_ns += dt;
				s_pf.take_ns += dt;
			}
		}
	} else {
		sub_catch_up();
		ymf_take();
	}
	const int16_t *qb = s_qbuf;
	int qn = s_qn;
	if (s_bw) {   // (ADR-514: the frame closed on the board's worker; ADR-522: played a frame later with its thread)
		const uint32_t fr = ++s_fr_n;
		bq_push(BQ_FRAME, 0, 0, (int32_t)fr, 0);
		if (s_pipe_on && rbx_aux2_threaded()) {
			qn = 0;
			if (s_pend) {
				const uint64_t t0 = s_prof ? prof_ns() : 0;
				const uint32_t d0 = __atomic_load_n(&s_bw_done_us, __ATOMIC_ACQUIRE);
				s_want_fr = s_pend_fr;
				rbx_aux2_wait_until(fr_ready);
				if (s_prof) {
					s_bw_late_us += __atomic_load_n(&s_bw_done_us, __ATOMIC_ACQUIRE) - d0;
					const uint64_t dt = prof_ns() - t0;
					s_bw_wait_ns += dt;
					s_pf.z_ns += dt;
				}
				qb = s_slot[s_pend_fr & 1];
				qn = s_slot_n[s_pend_fr & 1];
			}
			s_pend = 1;
			s_pend_fr = fr;
		} else {
			bw_sync();
			qb = s_slot[fr & 1];
			qn = s_slot_n[fr & 1];
			s_pend = 0;
		}
	}
	const uint64_t m0 = s_prof ? prof_ns() : 0;
	// the QSound's samples spread over the SPU's: linear between them (16.16 phase carried in the board)
	const uint32_t step = qn > 0 ? (uint32_t)(((uint64_t)qn << 16) / (uint32_t)n) : 0;
	uint32_t pos = 0;
	for (int i = 0; i < n; i++) {
		int32_t ql = b->qs_last[0], qr = b->qs_last[1];
		if (qn > 0) {
			const uint32_t k = pos >> 16, f = pos & 0xffff;
			const int16_t *s0 = k == 0 ? b->qs_last : qb + 2 * (k - 1);
			const int16_t *s1 = qb + 2 * (k < (uint32_t)qn ? k : (uint32_t)qn - 1);
			ql = s0[0] + (int32_t)(((int64_t)(s1[0] - s0[0]) * f) >> 16);
			qr = s0[1] + (int32_t)(((int64_t)(s1[1] - s0[1]) * f) >> 16);
		}
		int32_t l = (*pcm)[2 * i] + ql, r = (*pcm)[2 * i + 1] + qr;
		s_mix[2 * i] = (int16_t)(l < -32768 ? -32768 : l > 32767 ? 32767 : l);
		s_mix[2 * i + 1] = (int16_t)(r < -32768 ? -32768 : r > 32767 ? 32767 : r);
		pos += step;
	}
	if (qn > 0) {
		b->qs_last[0] = qb[2 * (qn - 1)];
		b->qs_last[1] = qb[2 * (qn - 1) + 1];
	}
	if (!s_bw)
		s_qn = 0;
	*pcm = s_mix;
	if (s_prof)
		s_pf.mix_ns += prof_ns() - m0;
	return n;
}

static void zn_frame_run(void);
// (ADR-541) the board's part of psxdrv's spike line (RBX_S12_SPIKE with RBX_ZN_PROF): the frame's sound board time
// (the sound CPU and its chip on this thread, the frame end's wait for the board's worker), the SPU and the reads
// of the board's registers through its handlers
static uint64_t s_sp_z, s_sp_spu;
static uint32_t s_sp_bus;
static void zn_spike_board(char *buf, int size)
{
	snprintf(buf, (size_t)size, ", board: sound %.1f ms, spu %.1f ms, accesses %u", (s_pf.z_ns - s_sp_z) / 1e6,
	         (psx_spu_prof_ns - s_sp_spu) / 1e6, (unsigned)(s_pf.bus - s_sp_bus));
}
// the frame, with the profile's line each second (RBX_ZN_PROF)
static void zn_frame(void)
{
	if (!s_prof) {
		zn_frame_run();
		return;
	}
	s_sp_z = s_pf.z_ns;
	s_sp_spu = psx_spu_prof_ns;
	s_sp_bus = s_pf.bus;
	const uint64_t t0 = prof_ns();
	zn_frame_run();
	const uint64_t fr = prof_ns() - t0;
#ifndef VITA
	if (s_prof == 3) {   // (a line a frame: the frame, the board's work (any thread), of it the chip, the sound CPU's clocks)
		extern uint64_t rs12_gpu_draw_ns;   // (psx_gpu_if.c)
		static uint64_t l_bw, l_q, l_g;
		static uint32_t l_zc, fno;
		printf("znf %u %.2f board %.2f chip %.2f gpu %.2f zclk %u\n", ++fno, fr / 1e6, (s_bw_ns - l_bw) / 1e6,
		       (s_pf.q_ns - l_q) / 1e6, (rs12_gpu_draw_ns - l_g) / 1e6, (unsigned)(s_pf.zcyc - l_zc));
		l_g = rs12_gpu_draw_ns;
		l_bw = s_bw_ns;
		l_q = s_pf.q_ns;
		l_zc = s_pf.zcyc;
		if (s_pf.frames + 1 >= 60)
			l_bw = l_q = l_zc = 0;
	}
#endif
	s_pf.frame_ns += fr;
	if (fr > s_pf.frame_max_ns)
		s_pf.frame_max_ns = fr;
	if (++s_pf.frames < 60)
		return;
	const double n = s_pf.frames;
	uint32_t nb = 0, ni = 0;
	uint64_t nns = 0;
#ifndef DRC_DISABLE
	nb = rbx_ndrc_prof_blocks;
	ni = rbx_ndrc_prof_inv;
	nns = rbx_ndrc_prof_ns;
	rbx_ndrc_prof_blocks = rbx_ndrc_prof_inv = 0;
	rbx_ndrc_prof_ns = 0;
	{	// (ADR-495) the recompiler's invalidations each second: by Clear() (DMA, interpreter stores) or by compiled
		// stores, and dirty blocks restored unchanged (no compile)
		extern uint32_t rbx_ndrc_prof_restored, rbx_ndrc_prof_inv_clear;
		if (ni || rbx_ndrc_prof_restored)
			rbx_log("zn: ndrc inv %u/s (by Clear %u, by stores %u), restored unchanged %u/s", ni, rbx_ndrc_prof_inv_clear,
			        ni > rbx_ndrc_prof_inv_clear ? ni - rbx_ndrc_prof_inv_clear : 0, rbx_ndrc_prof_restored);
		rbx_ndrc_prof_restored = rbx_ndrc_prof_inv_clear = 0;
	}
#endif
	const double rest = (double)s_pf.frame_ns - (double)s_pf.z_ns - (double)psx_spu_prof_ns - (double)s_pf.mix_ns -
	                    (double)nns;
	rbx_log("zn: frame %.2f ms/f (max %.2f) = sound board %.2f (chip %.2f) + spu %.2f + mix %.2f + ndrc %.2f (%u blocks, %u inv) "
	        "+ rest (PS1 CPU, GPU commands, board) %.2f",
	        s_pf.frame_ns / n / 1e6, s_pf.frame_max_ns / 1e6, s_pf.z_ns / n / 1e6, s_pf.q_ns / n / 1e6,
	        psx_spu_prof_ns / n / 1e6, s_pf.mix_ns / n / 1e6, nns / n / 1e6, nb, ni, rest / n / 1e6);
	{	// (ADR-495) the chip on the second worker: the frame end's take (its wait included), the worker's waits, the
		// jobs the emulation thread ran itself (the worker not on them yet)
		extern uint64_t rbx_aux_sync_us[3];
		extern uint32_t rbx_aux_sync_ran[3];
		static uint64_t l_us;
		static uint32_t l_ran;
		if ((s_qs && s_qs->as) || (s_ymf && s_ymf->wk))
			rbx_log("zn: chip worker: take %.2f ms/f (sync wait %.2f), run here %u/f", s_pf.take_ns / n / 1e6,
			        (double)(rbx_aux_sync_us[1] - l_us) / n / 1e3, (unsigned)((rbx_aux_sync_ran[1] - l_ran) / n));
		if ((s_qs && s_qs->as) || (s_ymf && s_ymf->wk))   // (ADR-505: late samples leave the worker less time)
			rbx_log("zn: chip samples queued by frame quarter %u %u %u %u /f, soft catch-ups %u/f", (unsigned)(s_pf.qn_at[0] / n),
			        (unsigned)(s_pf.qn_at[1] / n), (unsigned)(s_pf.qn_at[2] / n), (unsigned)(s_pf.qn_at[3] / n),
			        (unsigned)(s_pf.soft / n));
		// (ADR-514) the board on the second worker: its work (whichever thread ran it), the frame end's wait for it (in
		// the sound board's figure above), the queue's entries, the times it was full, the jobs the emulation thread ran
		if (s_bw)
			rbx_log("zn: board worker %.2f ms/f, frame end wait %.2f, %u queued/f (full %u), run here %u/f",
			        s_bw_ns / n / 1e6, s_bw_wait_ns / n / 1e6, (unsigned)(s_bw_ops / n), (unsigned)s_bw_full,
			        (unsigned)((rbx_aux_sync_ran[1] - l_ran) / n));
		// (ADR-522) the job's work by the quarter of the frame its entries were queued in, of it the work done after the
		// frame end's wait began (the worker behind), and an entry's delay from its queuing to its start
		if (s_bw)
			rbx_log("zn: board work by queued quarter %.2f %.2f %.2f %.2f ms/f, after the frame end %.2f, start delay %.2f ms (max %.2f)",
			        s_bwq_us[0] / n / 1e3, s_bwq_us[1] / n / 1e3, s_bwq_us[2] / n / 1e3, s_bwq_us[3] / n / 1e3,
			        s_bw_late_us / n / 1e3, s_bw_lat_n ? (double)s_bw_lat_us / s_bw_lat_n / 1e3 : 0.0, s_bw_lat_max / 1e3);
		memset(s_bwq_us, 0, sizeof(s_bwq_us));
		s_bw_late_us = s_bw_lat_us = s_bw_lat_max = s_bw_lat_n = 0;
		s_bw_ns = s_bw_wait_ns = 0;
		s_bw_ops = s_bw_full = 0;
		l_us = rbx_aux_sync_us[1];
		l_ran = rbx_aux_sync_ran[1];
	}
	rbx_log("zn: sound cpu %u Kclk/f in %u runs/f (%u by idle loop sums, probe steps %u/f, loops found %u/s, %d kept), %u catch-ups/f, chip %u samples/f, "
	        "spu async %u/f, board accesses %u/f, sio events %u/f", (unsigned)(s_pf.zcyc / n / 1000),
	        (unsigned)(s_pf.zruns / n), (unsigned)(s_zi_skips / n), (unsigned)(s_zi_steps / n), (unsigned)s_zi_learned, s_zi_n, (unsigned)(s_pf.catchups / n),
	        (unsigned)(s_pf.qn / n), (unsigned)(psx_spu_prof_n / n), (unsigned)(s_pf.bus / n), (unsigned)(s_pf.sio / n));
	psx_spu_prof_ns = 0;
	psx_spu_prof_n = 0;
	memset(&s_pf, 0, sizeof(s_pf));
	s_zi_skips = s_zi_steps = s_zi_learned = 0;
#ifndef VITA
	static uint32_t sec;
	if (s_zpc && ++sec % 10 == 0) {   // (the Z80's PCs at its runs' ends: the 16 most counted)
		for (int k = 0; k < 16; k++) {
			uint32_t best = 0, at = 0;
			for (uint32_t a = 0; a < 0x10000; a++)
				if (s_zpc[a] > best) {
					best = s_zpc[a];
					at = a;
				}
			if (!best)
				break;
			fprintf(stderr, "zn zpc %04x %u\n", at, best);
			s_zpc[at] = 0;
		}
		memset(s_zpc, 0, 0x10000 * sizeof(uint32_t));
	}
#endif
}

// ---- save states: the board, the Z80, the QSound, the SPU (after the PS1 part, s12_state.c) ----
static uint32_t board_size(void) { return (uint32_t)offsetof(zn_board, state_end); }
static void board_save(void *dst)
{
	if (s_sub == SUB_68K) {
		b->m68k_irq[0] = m68k_bus.irq_pending;
		b->m68k_irq[1] = m68k_bus.irq_asserted;
		b->m68k_irq[2] = m68k_bus.nmi_taken;
	}
	memcpy(dst, b, offsetof(zn_board, state_end));
}
static void board_load(const void *src)
{
	memcpy(b, src, offsetof(zn_board, state_end));
	s_lz_to = 0;
	s_lz_pend = 0;
	s_lz_hz_n = ~0ull;
	b->eeprom_dirty = 0;
	if (s_m->kind == ZN_CAPCOM) {
		map_bank();
		z_bank(b->soundbank);
	} else {
		map_other();
		if (s_m->kind == ZN_FX1A) {
			syt_hooks();
			fz_bank();
		}
		if (s_sub == SUB_68K) {
			m68k_bus.irq_pending = b->m68k_irq[0];
			m68k_bus.irq_asserted = b->m68k_irq[1];
			m68k_bus.nmi_taken = b->m68k_irq[2];
		}
	}
	psxHu16ref(0x1044) = SWAPu16(b->status);
	sio_schedule();
}
// the other boards' sound CPU and chip
static uint32_t sram_size(void) { return s_sub ? s_sram_size : 0; }
static void sram_save(void *dst) { if (s_sub) memcpy(dst, s_sram, s_sram_size); }
static void sram_load(const void *src) { if (s_sub) memcpy(s_sram, src, s_sram_size); }
static uint32_t m68k_size(void) { return s_sub == SUB_68K ? m68k_context_size() : 0; }
static void m68k_save(void *dst) { if (s_sub == SUB_68K) m68k_get_context(dst); }
static void m68k_load(const void *src) { if (s_sub == SUB_68K) m68k_set_context((void *)src); }
static uint32_t ymz_size(void) { return s_ymz_on ? (uint32_t)YMZ280B_STATE_SIZE : 0; }
static void ymz_save(void *dst) { if (s_ymz_on) memcpy(dst, &s_ymz, YMZ280B_STATE_SIZE); }
static void ymz_load(const void *src) { if (s_ymz_on) memcpy(&s_ymz, src, YMZ280B_STATE_SIZE); }
static uint32_t ymf_size(void) { return s_ymf ? (uint32_t)YMF271_STATE_SIZE : 0; }
static void ymf_save(void *dst)
{
	if (!s_ymf)
		return;
	ymf271_state_save_prep(s_ymf);
	memcpy(dst, s_ymf, YMF271_STATE_SIZE);
}
static void ymf_load(const void *src)
{
	if (!s_ymf)
		return;
	memcpy(s_ymf, src, YMF271_STATE_SIZE);
	ymf271_state_loaded(s_ymf);
}
static uint32_t z80_size(void) { return (uint32_t)sizeof(z80); }
static void z80_save(void *dst) { memcpy(dst, &s_z80, sizeof(z80)); }
static void z80_load(const void *src)
{
	z80 keep = s_z80;
	memcpy(&s_z80, src, sizeof(z80));
	s_z80.read_byte = keep.read_byte;
	s_z80.write_byte = keep.write_byte;
	s_z80.port_in = keep.port_in;
	s_z80.port_out = keep.port_out;
	s_z80.userdata = keep.userdata;
	s_z80.read_map = keep.read_map;
	s_z80.op_rom = keep.op_rom;
}
static uint32_t qs_size(void) { return s_qs ? QSOUND_STATE_SIZE : 0; }
static void qs_save(void *dst)
{
	if (!s_qs)
		return;
	qsound_async_save_prep(s_qs);   // (the worker's copy's full state)
	memcpy(dst, s_qs, QSOUND_STATE_SIZE);
}
static void qs_load(const void *src)
{
	if (!s_qs)
		return;
	memcpy(s_qs, src, QSOUND_STATE_SIZE);
	qsound_async_loaded(s_qs);
}
static const S12StateBlock s_blocks[8] = {
	{ board_size, board_save, board_load },
	{ psx_spu_state_size, psx_spu_state_save, psx_spu_state_load },
	{ z80_size, z80_save, z80_load },
	{ qs_size, qs_save, qs_load },
	{ sram_size, sram_save, sram_load },
	{ m68k_size, m68k_save, m68k_load },
	{ ymz_size, ymz_save, ymz_load },
	{ ymf_size, ymf_save, ymf_load },
};
// the YM2610B's state through the frontend's state (rbx_ym), after the PS1 part
static int zn_save(void *ctx)
{
	bw_sync();
	int rc = psxdrv_save(ctx);
	if (!rc && s_ym_on)
		rc = rbx_ym_state(0, ctx, 0);
	return rc;
}
static int zn_load(void *ctx)
{
	bw_sync();
	s_pend = 0;   // (ADR-522: the frame before's samples are not in the state)
	s_z_owe = 0;   // (ADR-505: none at a frame's end, where states are)
	int rc = psxdrv_load(ctx);
	if (!rc && s_ym_on)
		rc = rbx_ym_state(0, ctx, 1);
	return rc;
}

// ---- the driver ----
static int zn_supported(const char *machine)
{
	for (size_t i = 0; i < sizeof(s_machines) / sizeof(s_machines[0]); i++)
		if (!strcmp(s_machines[i].machine, machine))
			return 1;
	return 0;
}

// (RBX_ZN_SIO=5: the SPU's register writes and DMA writes on stderr)
#include "plugins.h"
static SPUwriteRegister s_spu_w;
static SPUreadRegister s_spu_r;
static SPUwriteDMAMem s_spu_dma;
static void CALLBACK dbg_spu_w(unsigned long reg, unsigned short val, unsigned int cyc)
{
	fprintf(stderr, "f%u spuw %04lx %04x pc %08x\n", s_frame, reg & 0xffff, val, psxRegs.pc);
	s_spu_w(reg, val, cyc);
}
static unsigned short CALLBACK dbg_spu_r(unsigned long reg, unsigned int cyc)
{
	const unsigned short v = s_spu_r(reg, cyc);
	if ((reg & 0xffff) >= 0x1d80)
		fprintf(stderr, "f%u spur %04lx %04x pc %08x\n", s_frame, reg & 0xffff, v, psxRegs.pc);
	return v;
}
static void CALLBACK dbg_spu_dma(unsigned short *p, int n, unsigned int cyc)
{
	fprintf(stderr, "f%u spudma %d madr %08x\n", s_frame, n, SWAPu32(psxHu32(0x10c0)));
	s_spu_dma(p, n, cyc);
}
static void read_inputs(void)
{
	if (s_sio_log > 4 && SPU_writeRegister != dbg_spu_w) {
		s_spu_w = SPU_writeRegister;
		s_spu_r = SPU_readRegister;
		s_spu_dma = SPU_writeDMAMem;
		SPU_writeRegister = dbg_spu_w;
		SPU_readRegister = dbg_spu_r;
		SPU_writeDMAMem = dbg_spu_dma;
	}
}
static void core_down(void) { psx_spu_stop(); }
static psxdrv_board s_board = { "zn", &zn_bus, 200, 178, read_inputs, NULL, core_down, NULL, 0x800, NULL, NULL,
                                sound_take, PSX_SPU_RATE };

static void zn_exit(void);
static int zn_init(const rbx_game *g)
{
	s_game = g;
	s_m = NULL;
	for (size_t i = 0; i < sizeof(s_machines) / sizeof(s_machines[0]); i++)
		if (!strcmp(s_machines[i].machine, g->machine))
			s_m = &s_machines[i];
	if (!s_m) {
		rbx_fail("%s: not supported", g->set);
		return -1;
	}
	s_glpracr = !strncmp(g->set, "glpracr", 7);
	s_sio_log = getenv("RBX_ZN_SIO") ? atoi(getenv("RBX_ZN_SIO")) : 0;
	s_frame = 0;
	s_prof = getenv("RBX_ZN_PROF") ? atoi(getenv("RBX_ZN_PROF")) : 0;
	s_lz_off = getenv("RBX_ZN_NOLAZY") && atoi(getenv("RBX_ZN_NOLAZY"));   // (ADR-570, A/B)
	s_lz_to = 0;
	s_lz_pend = 0;
	s_lz_hz_n = ~0ull;
	psxdrv_spike_board = s_prof ? zn_spike_board : NULL;
	memset(&s_pf, 0, sizeof(s_pf));
	psx_spu_prof = s_prof != 0;
	psx_spu_prof_ns = 0;
	psx_spu_prof_n = 0;
#ifndef DRC_DISABLE
	rbx_ndrc_prof = s_prof != 0;
#endif
#ifndef VITA
	if (s_prof > 1)
		s_zpc = (uint32_t *)calloc(0x10000, sizeof(uint32_t));
#endif
	s_bios = rbx_region("maincpu:rom", &s_bios_size);
	if (!s_bios)
		return -1;
	s_bank = rbx_region_opt("bankedroms", &s_bank_size);
	s_country = rbx_region_opt("countryrom", &s_country_size);
#ifndef DRC_DISABLE
	// (the recompiler compiles the code the Capcom games run in the country ROM, ADR-491)
	rbx_ndrc_xrom = s_m->kind == ZN_CAPCOM && s_country && !getenv("RBX_ZN_NOXROM") ? s_country : NULL;
	rbx_ndrc_xrom_base = 0x1fb80000u;
	rbx_ndrc_xrom_size = rbx_ndrc_xrom ? (s_country_size < 0x80000u ? s_country_size & ~3u : 0x80000u) : 0;
#endif
	s_zrom = rbx_region_opt("audiocpu", &s_zrom_size);
	s_qrom = rbx_region_opt("qsound", &s_qrom_size);
	s_dsp = rbx_region_opt("qsound:dsp", &s_dsp_size);
	if (s_m->kind == ZN_CAPCOM && (!s_bank || !s_country || !s_zrom))
		return -1;
	s_fixed = rbx_region_opt("fixedroms", &s_fixed_size);
	// the other boards' sound board
	s_sub = SUB_NONE;
	s_chip_rate = 0;
	s_ym_on = s_ymz_on = 0;
	s_chip_gain = 256;
	s_sub_slice = SUB_SLICE;
	s_sub_grid = 0;
	if (getenv("RBX_ZN_SLICE"))   // (test: the sound CPU's slice)
		s_sub_slice = (uint32_t)atoi(getenv("RBX_ZN_SLICE"));
	s_srom = rbx_region_opt("audiocpu", &s_srom_size);
	int spu_vol = 358;   // (MAME: the SPU routed at 0.35)
	uint32_t nvx = 0;
	switch (s_m->kind) {
	case ZN_FX1A:
		s_sub = SUB_Z80;
		s_sub_hz = 4000000;
		s_sram_size = 0x2000;
		break;
	case ZN_FX1B:
		spu_vol = 307;   // (0.3)
		nvx = 0x200;
		break;
	case ZN_RAIZING:
		s_sub = SUB_68K;
		s_sub_hz = 12000000;
		s_sram_size = 0x80000;
		s_sub_grid = !getenv("RBX_ZN_SLICE") && !getenv("RBX_ZN_NOGRID");
		break;
	case ZN_ATLUS:
		s_sub = SUB_68K;
		s_sub_hz = 10000000;
		s_sram_size = 0x10000;
		s_chip_gain = 90;   // (0.35)
		spu_vol = 179;      // (0.175)
		break;
	case ZN_CBAJ:
		s_sub = SUB_Z80;
		s_sub_hz = 4000000;
		s_sram_size = 0x8000;
		s_chip_gain = 90;
		break;
	case ZN_NBAJAM:
		nvx = 0x8000;
		break;
	}
	if (s_sub && !s_srom) {
		rbx_fail("%s: no sound program", g->set);
		return -1;
	}
	if (s_sub == SUB_68K) {
		// (once per load: the region in host-order words)
		m68k_bus_swap16(s_srom, s_srom_size);
	}
	static const char *const ports[6] = { "P1", "P2", "SERVICE", "SYSTEM", "P3", "P4" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(ports[i]);
	s_kick[0] = rbx_port_find("KICK1");
	s_kick[1] = rbx_port_find("KICK2");
	s_dsw = rbx_port_find("DSW");
	s_analog[0] = rbx_port_find("ANALOG1");
	s_analog[1] = rbx_port_find("ANALOG2");

	s_board.cycle_mult = s_m->zn2 ? 135 : 200;   // (ZN-2's CPU at 100 MHz: as System 12)
	s_board.cycle_mult_dynarec = s_m->zn2 ? 120 : 178;
	if (getenv("RBX_ZN_CM"))   // (test: the interpreter's cycle multiplier)
		s_board.cycle_mult = atoi(getenv("RBX_ZN_CM"));
	s_board.desc = s_m->machine;
	if (psxdrv_alloc(g, &s_board))
		return -1;
	b = (zn_board *)calloc(1, sizeof(zn_board));
	s_mix = (int16_t *)calloc(MIX_MAX * 2, sizeof(int16_t));
	s_qbuf = (int16_t *)calloc(QS_MAX * 2, sizeof(int16_t));
	{	// (ADR-495, a test: the chip's worker (the second) on CPU3 (RBX_ZN_AUX2=3) or on CPU2 below the render
		// thread (2) instead of CPU1 with the sound threads)
		const int w = getenv("RBX_ZN_AUX2") ? atoi(getenv("RBX_ZN_AUX2")) : 0;
		if (w == 3)
			rbx_aux2_set_alone(1);
		else if (w == 2)
			rbx_aux2_set_alone(RBX_AUX2_BY_RENDER);
	}
	// (ADR-514) the whole sound board on the second worker (the boards the main CPU never reads back), its chip without
	// a worker of its own; RBX_ZN_BOARDSYNC=1: the board here, its chip on the worker (ADR-491, ADR-495)
	s_bw = 0;
	s_bq_head = s_bq_tail = 0;
	s_bw_ns = s_bw_wait_ns = 0;
	s_bw_ops = s_bw_full = 0;
	if (!(getenv("RBX_ZN_BOARDSYNC") && atoi(getenv("RBX_ZN_BOARDSYNC"))) &&
	    ((s_m->kind == ZN_CAPCOM && !s_glpracr && s_dsp && s_qrom) || s_m->kind == ZN_RAIZING)) {
		s_bq = (bq_op *)calloc(BQ_N, sizeof(bq_op));
		s_slot[0] = (int16_t *)calloc(QS_MAX * 2, sizeof(int16_t));
		s_slot[1] = (int16_t *)calloc(QS_MAX * 2, sizeof(int16_t));
		if (s_bq && s_slot[0] && s_slot[1]) {
			s_bw = 1;
			rbx_aux2_set_job(bw_job);
			// (ADR-528) the board's worker on CPU1 by default: with the one-frame pipe (ADR-522) the device gave bldyror2
			// 15/17 60fps windows and sfex2p 16/18 there, on CPU3 0/17 and 6/18 (its frame 20~32 ms, CPU3 shared with
			// the system); RBX_ZN_AUX2=3: CPU3, =2: CPU2 below the render
			const int w = getenv("RBX_ZN_AUX2") ? atoi(getenv("RBX_ZN_AUX2")) : 1;
			rbx_aux2_set_alone(w == 3 ? 1 : w == 2 ? RBX_AUX2_BY_RENDER : 0);
		}
	}
	s_fr_done = s_fr_n = 0;
	s_pend = 0;
	s_pend_fr = s_want_fr = 0;
	s_pipe_on = !(getenv("RBX_ZN_NOPIPE") && atoi(getenv("RBX_ZN_NOPIPE")));
	memset(s_bwq_us, 0, sizeof(s_bwq_us));
	s_bw_done_us = s_bw_late_us = s_bw_lat_us = s_bw_lat_max = s_bw_lat_n = 0;
	if (s_m->kind == ZN_CAPCOM && !s_glpracr && s_dsp && s_qrom) {
		s_qs = (qsound_t *)calloc(1, sizeof(qsound_t));
		if (s_qs) {
			qsound_init(s_qs, s_dsp, s_qrom, s_qrom_size);
			// (ADR-495: the samples on the second worker; RBX_ZN_QSSYNC=1: here, as before)
			if (!s_bw && !(getenv("RBX_ZN_QSSYNC") && atoi(getenv("RBX_ZN_QSSYNC"))) &&
			    !qsound_set_async(s_qs, QS_MAX, rbx_aux2_kick, rbx_aux2_sync))
				rbx_aux2_set_job(qs_job);
		}
	}
	s_zi = (zi_pass *)calloc(ZI_PASSES, sizeof(zi_pass));
	s_zi_at = (uint16_t *)calloc(0x10000, sizeof(uint16_t));
	s_zp = (zi_probe_t *)calloc(1, sizeof(zi_probe_t));
	s_zi_n = s_zi_next = s_zi_cool = 0;
	s_zf_p = -1;
	s_zp_on = 0;
	s_zi_off = getenv("RBX_ZN_NOIDLE") && atoi(getenv("RBX_ZN_NOIDLE"));
	s_zi_big_off = getenv("RBX_ZN_NOBIG") && atoi(getenv("RBX_ZN_NOBIG"));
	int sub_fail = !s_zi || !s_zi_at || !s_zp;
	if (s_sub) {
		s_sram = (uint8_t *)calloc(1, s_sram_size);
		sub_fail = !s_sram;
	}
	if (!sub_fail && s_m->kind == ZN_FX1A) {
		uint32_t as = 0, bs = 0;
		const uint8_t *ar = rbx_region_opt("ym2610b:adpcma", &as);
		const uint8_t *br = rbx_region_opt("ym2610b:adpcmb", &bs);
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM2610B;
		yc.clock = 8000000;
		yc.adpcma = ar;
		yc.adpcma_size = as;
		yc.adpcmb = br ? br : ar;   // (MAME: the A region for both without a B one)
		yc.adpcmb_size = br ? bs : as;
		yc.gain[0] = 192;   // SSG 0.75
		yc.gain[1] = 256;
		yc.gain[2] = 256;
		yc.irq = ym_irq;
		sub_fail = rbx_ym_init(0, &yc) != 0;
		s_ym_on = !sub_fail;
	}
	if (!sub_fail && s_m->kind == ZN_RAIZING) {
		uint32_t ys = 0;
		const uint8_t *yr = rbx_region_opt("ymf", &ys);
		s_ymf = ymf271_create(YMF_HZ, ymf_mem_r, ymf_mem_w, NULL, ymf_timer, NULL);
		sub_fail = !s_ymf;
		if (s_ymf) {
			if (yr)
				ymf271_set_rom(s_ymf, yr, ys);
			s_chip_rate = ymf271_rate(s_ymf);
			s_ymf_pend = 0;
			if (!s_bw && !(getenv("RBX_ZN_YMFSYNC") && atoi(getenv("RBX_ZN_YMFSYNC")))) {
				s_ymf_buf = (int32_t *)malloc(sizeof(int32_t) * 4 * QS_MAX);
				if (s_ymf_buf && !ymf271_set_async(s_ymf, 1, ymf_kick, ymf_sync, NULL))
					rbx_aux2_set_job(ymf_job);
			}
		}
	}
	if (!sub_fail && (s_m->kind == ZN_ATLUS || s_m->kind == ZN_CBAJ)) {
		uint32_t ys = 0;
		const uint8_t *yr = rbx_region_opt("ymz280b", &ys);
		ymz280b_init(&s_ymz, 16934400, yr, ys, s_m->kind == ZN_ATLUS ? ymz_irq : NULL, NULL);
		s_chip_rate = ymz280b_rate(&s_ymz);
		s_ymz_on = 1;
	}
	if (!b || !s_mix || !s_qbuf || sub_fail || (s_m->kind == ZN_CAPCOM && !s_glpracr && !s_qs) || psx_spu_start(2)) {
		rbx_fail("%s: out of memory", g->set);
		zn_exit();
		return -1;
	}
	psx_spu_volume(spu_vol);
	rs12_spu_dma_cycles = getenv("RBX_ZN_SPUDMA") ? (u32)atoi(getenv("RBX_ZN_SPUDMA")) : 1;
	memset(b->eeprom, 0xff, sizeof(b->eeprom));
	memset(b->nvx, 0xff, sizeof(b->nvx));   // (MAME: the FRAM and the 71256 DEFAULT_ALL_1)
	{   // (the EEPROM's contents in the set: MAME's at28c16 region)
		uint32_t es = 0;
		const uint8_t *er = rbx_region_opt("at28c16", &es);
		if (er)
			memcpy(b->eeprom, er, es < sizeof(b->eeprom) ? es : sizeof(b->eeprom));
	}
	if (s_m->kind == ZN_FX1A)
		syt_hooks();
	s_qn = 0;
	s_board.nv = b->eeprom;
	s_board.nv_size = 0x800 + nvx;
	s_board.nv_dirty = &b->eeprom_dirty;
	s12_state_board(g->set, g->set, s_blocks, 8);
	psxdrv_nv_load();
	s_fb = FB_OFF;
	s_fb_n = 0;
	s_nv_wr = s_fb_wr = 0;
	s_fb_p1 = 0;
	if (s_m->kind == ZN_FX1A || s_m->kind == ZN_FX1B) {
		int blank = 1;
		for (uint32_t i = 0; i < s_board.nv_size && blank; i++)
			blank = s_board.nv[i] == 0xff;
		if (blank)
			s_fb = FB_FIRST;
	}
	{	// (ADR-505) soft catch-ups where the chip has a worker: RBX_ZN_SOFT = their count a frame (8), RBX_ZN_NOSOFT=1 none
		const int k = getenv("RBX_ZN_SOFT") ? atoi(getenv("RBX_ZN_SOFT")) : 8;
		const int on = !getenv("RBX_ZN_NOSOFT") && k > 0 &&
		               ((s_qs && (s_qs->as || s_bw) && !s_glpracr) ||
		                (s_sub == SUB_68K && s_sub_grid && s_ymf && (s_ymf->wk || s_bw)));
		s_soft_step = on ? PSX_HZ / 60u / (uint32_t)k : 0;
		s_soft = 0;
		s_z_owe = 0;
		rbx_log("zn: soft catch-ups %u a frame%s", on ? (unsigned)k : 0u,
		        s_bw ? ", the sound board on the second worker" : "");
	}
	return psxdrv_start(NULL, 0);
}

static void zn_exit(void)
{
	if (s_bw) {
		rbx_aux2_set_job(NULL);   // (syncs first)
		s_bw = 0;
	}
	free(s_bq);
	free(s_slot[0]);
	free(s_slot[1]);
	s_slot[0] = s_slot[1] = NULL;
	s_bq = NULL;
	psxdrv_exit();
#ifndef DRC_DISABLE
	rbx_ndrc_xrom = NULL;
	rbx_ndrc_xrom_base = rbx_ndrc_xrom_size = 0;
#endif
	rs12_spu_dma_cycles = 16;
	psx_spu_stop();   // (the core_down when the core did not start)
	s12_state_board(NULL, NULL, NULL, 0);
	free(b);
	b = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_qbuf);
	s_qbuf = NULL;
	if (s_qs && s_qs->as) {
		rbx_aux2_set_job(NULL);   // (syncs first)
		qsound_async_free(s_qs);
	}
	free(s_qs);
	s_qs = NULL;
	free(s_sram);
	s_sram = NULL;
	if (s_ym_on)
		rbx_ym_exit(0);
	s_ym_on = 0;
	if (s_ymf && s_ymf->wk)
		rbx_aux2_set_job(NULL);   // (syncs first)
	if (s_ymf)
		ymf271_destroy(s_ymf);
	s_ymf = NULL;
	rbx_aux2_set_alone(0);
	free(s_ymf_buf);
	s_ymf_buf = NULL;
	s_ymf_pend = 0;
	s_ymz_on = 0;
	s_sub = SUB_NONE;
	s_board.nv = NULL;
	s_board.nv_dirty = NULL;
	free(s_zpc);
	s_zpc = NULL;
	free(s_zi);
	s_zi = NULL;
	free(s_zi_at);
	s_zi_at = NULL;
	free(s_zp);
	s_zp = NULL;
	s_zi_n = 0;
	s_zf_p = -1;
	s_zp_on = 0;
	if (s_prof) {
		s_prof = 0;
		psx_spu_prof = 0;
#ifndef DRC_DISABLE
		rbx_ndrc_prof = 0;
#endif
	}
}

// Taito FX: the MB3773 resets the board when the game stops clocking it for 5 seconds (MAME mb3773.cpp), as the
// test menu's "EXIT (RESET)" does on purpose (raystorm's first boot with a blank FRAM)
static void fb_step(void)
{
	switch (s_fb) {
	case FB_FIRST:   // (the game's first write)
		if (s_nv_wr)
			s_fb = FB_IDLE, s_fb_wr = s_nv_wr, s_fb_n = 0;
		break;
	case FB_IDLE:    // (four seconds without one: the menu is up, drawn about two seconds after the last write)
		if (s_nv_wr != s_fb_wr)
			s_fb_wr = s_nv_wr, s_fb_n = 0;
		else if (++s_fb_n >= 240)
			s_fb = FB_KEYS, s_fb_n = 0;
		break;
	case FB_KEYS: {  // up once (the cursor wraps from the first item to the last), then button 1; 6 frames each, 16 apart
		const int k = s_fb_n / 16, held = s_fb_n % 16 < 6;
		s_fb_p1 = held ? (k < 1 ? 0x01 : 0x10) : 0;
		if (++s_fb_n >= 2 * 16) {
			s_fb = FB_OFF;
			s_fb_p1 = 0;
			rbx_log("zn: first boot, the test menu left by its EXIT item");
		}
		break;
	}
	}
}

static void zn_frame_run(void)
{
	s_frame_c0 = psxRegs.cycle;
	soft_arm();   // (ADR-505: from the frame's start, also after a load or a reset)
	if (s_fb)
		fb_step();
	psxdrv_frame();
	if ((s_m->kind == ZN_FX1A || s_m->kind == ZN_FX1B) && ++b->wd_frames >= 5 * 60) {
		rbx_log("zn: MB3773 watchdog reset");
		psxdrv_reset();
	}
}

const rbx_driver rbx_drv_zn = { "Sony ZN-1/ZN-2", zn_init, zn_exit, psxdrv_reset, zn_frame, zn_save,
                                zn_load, zn_supported, psxdrv_render };
