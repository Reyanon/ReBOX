/*  DEC T-11, ported to C99 from MAME src/devices/cpu/t11/t11.cpp, t11.h, t11ops.hxx, t11table.hxx
    (BSD-3-Clause, copyright-holders: Aaron Giles). The T-11 only (no LSI-11 / K1801 variants).
    This file is part of ReBOX. GPL-2.0-or-later.

    Time unit: input clock cycles as MAME's icount (MAME counts the T-11's cycles in its clock: an instruction of
    12 is 12 clocks). Interrupts are checked when t11_execute starts and after the instructions that ask for it
    (RTI, MTPS, traps), as MAME: a line set while the CPU runs takes effect at the next call.

    Memory: a 16-bit little-endian space in 256-byte pages: rpage / wpage give the page's bytes (host order of a
    little-endian host), NULL goes to the handlers. Word accesses ignore the address's low bit.
*/
#ifndef RBX_T11_H
#define RBX_T11_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// input lines (MAME t11_device::CP0_LINE ...)
enum { T11_CP0 = 0, T11_CP1, T11_CP2, T11_CP3, T11_VEC, T11_PF, T11_HLT, T11_BUSERR = 8 };

typedef union {
	uint32_t d;
	struct { uint16_t l, h; } w;
	struct { uint8_t l, h, h2, h3; } b;
} t11_pair;

typedef struct t11_t t11_t;
struct t11_t {
	// ---- the state (saved: from the start to T11_STATE_SIZE) ----
	t11_pair reg[8];
	t11_pair psw, ppc;
	int32_t icount;
	uint16_t initial_pc;
	uint8_t wait_state, cp_state, vec_active, pf_active, berr_active, hlt_active, power_fail, bus_error, ext_halt,
		check_irqs, trace_trap;
	int8_t mcir;
	uint16_t vsel;
	int64_t cycles;           // total clocks run
	// ---- configuration ----
	uint8_t *rpage[256], *wpage[256];
	void *ctx;
	uint8_t (*read8)(void *ctx, uint16_t a);
	void (*write8)(void *ctx, uint16_t a, uint8_t v);
	uint16_t (*read16)(void *ctx, uint16_t a);   // (a even)
	void (*write16)(void *ctx, uint16_t a, uint16_t v);
	uint8_t (*iack)(void *ctx, uint8_t iaddr);   // NULL: 0 (MAME's default vector)
	void (*reset_out)(void *ctx);                // RESET instruction (NULL: none)
	// a bus tap (MAME install_readwrite_tap, the slapstic): called before every access (the word's even address)
	// in [tap_lo, tap_hi], or any access while tap_all is set; NULL: none
	void (*tap)(void *ctx, uint16_t a);
	uint16_t tap_lo, tap_hi;
	uint8_t tap_all;
	uint8_t stop;   // (t11_stop: t11_execute returns after the instruction)
};
#define T11_STATE_SIZE offsetof(t11_t, rpage)

// mode: MAME set_initial_mode (the start address in bits 13-15)
void t11_init(t11_t *c, uint16_t mode);
void t11_reset(t11_t *c);
void t11_set_line(t11_t *c, int line, int state);
// runs at least `cycles` clocks (fewer when WAIT stops it: the rest is skipped as MAME); the clocks used
int t11_execute(t11_t *c, int cycles);
// ends t11_execute after the current instruction (MAME abort_timeslice: a line changed, the board catches up)
static inline void t11_stop(t11_t *c) { c->stop = 1; }
static inline uint16_t t11_pc(const t11_t *c) { return c->reg[7].w.l; }

#ifdef __cplusplus
}
#endif

#endif
