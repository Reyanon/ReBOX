/*  Intel 80186: the i86 interpreter built a second time with the 80186's instructions and timings (i86.c under
    I86_186), and its on-chip peripherals: the interrupt controller, the three timers, the two DMA channels, the chip
    select and relocation registers. Ported from MAME 0.289 src/devices/cpu/i86/i186.cpp, i186.h (BSD-3-Clause,
    copyright-holders: Carl).
    This file is part of ReBOX. GPL-2.0-or-later.

    A 16-bit bus: pages of i86_t rpage / wpage are read and written directly, the rest go to the word handlers with
    MAME's byte mask (0x00ff: the even byte, 0xff00: the odd one). The board keeps MAME's timing: the INT line the
    interrupt controller drives (set_input_line, synchronized by MAME: int_line), the timers' emu_timers (timer_set /
    timer_remaining; it calls i186_timer_elapsed when one expires) and the DRQ inputs (i186_drq).
    Left out: the iRMX mode's slave controller and its callbacks (only as MAME's register bits), the 80188.
*/
#ifndef RBX_I186_H
#define RBX_I186_H

#include "i86.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct i186_s i186_t;
struct i186_s {
	i86_t cpu;   // (first: the core's i86_t is the 80186's)
	// ---- peripherals (saved: from timer up to state_end) ----
	struct { uint16_t control, maxA, maxB, count; } timer[3];
	struct { uint32_t source, dest; uint16_t count, control; uint8_t drq_state, pad[3]; } dma[2];
	struct {
		uint16_t ack_mask, priority_mask, in_service, request, status, poll_status, timer[3], dma[2], ext[4];
		uint8_t vector, pending, ext_state, pad;
	} intr;
	struct { uint16_t lower, upper, middle, middle_size, peripheral; } mem;
	uint16_t reloc;
	uint8_t last_dma, pad2;
	int32_t dma_latency;
	int32_t state_end;
	// ---- the board (configuration) ----
	// memory pages not in rpage / wpage, and the I/O space: MAME's 16-bit handlers (a: even address / port)
	uint16_t (*read16)(void *ctx, uint32_t a, uint16_t mask);
	void (*write16)(void *ctx, uint32_t a, uint16_t data, uint16_t mask);
	uint16_t (*in16)(void *ctx, uint16_t port, uint16_t mask);
	void (*out16)(void *ctx, uint16_t port, uint16_t data, uint16_t mask);
	void (*int_line)(void *ctx, int state);   // set_input_line(0, state): the board applies it with i86_set_irq
	// timer `which`'s emu_timer: fire after `cycles` CPU cycles from the scheduler's time (< 0: never)
	void (*timer_set)(void *ctx, int which, int64_t cycles);
	int (*timer_enabled)(void *ctx, int which);
	int64_t (*timer_remaining)(void *ctx, int which);   // attotime_to_cycles(remaining())
	void (*tmrout)(void *ctx, int which, int state);    // TMR OUT 0 / 1 (NULL: none)
	void (*chip_select)(void *ctx, int which, uint16_t data);   // (MAME chip_select_callback; NULL: none)
	// ---- the idle loop replay (not saved) ----
	// A loop the board points at (i186_spin_hint from a status read) whose iteration comes back to the same CPU state
	// with nothing written (no changed memory byte, no output, no internal register access, no interrupt, no DMA) is
	// recorded a step at a time (each step's state and cycle count); while nothing changes (the core's dirty flag, the
	// generation i186_spin_touch and the inputs here bump), later visits run its iterations from the record: whole
	// iterations, then the steps up to where the slice's cycles run out, ending in the state the interpreter would
	// have. The board's status reads must be pure (i186_spin_dirty from a read with side effects or a value that moves
	// with time).
	struct {
		uint32_t pc;          // the hinted step start (CS << 16 | IP), ~0: none
		uint32_t good;        // the last one whose iteration was recorded (kept against other hints)
		uint32_t miss;        // (other sites' hints since it was last reached)
		uint32_t gen, rec_gen;   // the generation now, at the recording
		int32_t n;            // the recorded iteration's steps (0: none)
		int32_t rec;          // recording: the steps so far (-1: not recording)
		uint8_t dirty, opt, rec_drq, pad;
		// (opt I186_SPIN_KEY: the board's status value (i186_spin_key) and the DRQ inputs are compared with the
		// recording's instead of bumping the generation; I186_SPIN_RESTART: a recording that comes back to its start
		// in another state starts again there)
		uint32_t key, rec_key;
		// (I186_SPIN_PAT: a recorded loop of a known form, 1 or 2, whose inputs are a RAM word mm and the status:
		// replayed while they allow it, whatever the registers it writes before reading held)
		uint8_t pat, pad2;
		uint16_t patfail, mm, rec_mm;
		// (I186_SPIN_LOOP: the loop head L (form 1 / 2: tbl[0], CS << 16 | IP) and its step in the record: reached from a
		// handler, its sti / nop / cli / mov cx (form 2: and mov dx) are applied from the record up to the status read)
		uint32_t pcL;
		int32_t kL;
		int32_t icount[33], lat[33];
		uint8_t st[33][88];   // (i86_t up to `total`)
	} spin;
};
void i186_spin_hint(i186_t *p);    // (a status read: its instruction is the loop's)
void i186_spin_dirty(i186_t *p);   // (a read with side effects or a moving value)
void i186_spin_touch(i186_t *p);   // (what the status reads return changed)
#define I186_SPIN_KEY 1
#define I186_SPIN_RESTART 2
#define I186_SPIN_PAT 4
#define I186_SPIN_LOOP 8
#define I186_SPIN_CALL 16   // (I186_SPIN_PAT form 3: the loop with a call, i86.c)
void i186_spin_key(i186_t *p, uint32_t key);   // (the status reads return a value of key alone: key changed or not)
void i186_spin_reset(i186_t *p);   // (a state load)
#define I186_PERIPH_OFFSET ((uint32_t)offsetof(i186_t, timer))
#define I186_PERIPH_SIZE ((uint32_t)(offsetof(i186_t, state_end) - offsetof(i186_t, timer)))

void i186_init(i186_t *p);       // (then set the bus and the hooks, then i186_reset)
void i186_reset(i186_t *p);      // MAME device_reset (the core and the peripherals)
int i186_execute(i186_t *p, int n);
void i186_abort(i186_t *p);
void i186_set_irq(i186_t *p, int state);   // the CPU's INT line (the board's synchronized int_line)
void i186_set_nmi(i186_t *p, int state);
void i186_set_test(i186_t *p, int state);
void i186_timer_elapsed(i186_t *p, int which);   // (the board's timer `which` expired)
void i186_drq(i186_t *p, int which, int state);  // drq0_w / drq1_w
void i186_int(i186_t *p, int which, int state);  // int0_w .. int3_w (external_int)
void i186_tmrin(i186_t *p, int which, int state);

#ifdef __cplusplus
}
#endif
#endif
