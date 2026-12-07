/*  Intel 8086 / 8088 interpreter. Ported from MAME 0.289 src/devices/cpu/i86 (i86.cpp, i86.h, i86inline.h;
    BSD-3-Clause, copyright-holders: Carl; based on the NEC V20/V30 core by Bryan McPhail, Oliver Bergmann, Fabrice
    Frances and David Hedley's pcemu). The 8086 / 8088 only (no 80186 ops): MAME's instruction timings (the 8088 uses
    the 8086's table, as MAME does), its "jmp $" cycle skip and its icount model (an instruction may run past the
    slice; the cycles it overran are counted).
    This file is part of ReBOX. GPL-2.0-or-later.

    Left out: the debugger hooks, the separate stack / code / extra spaces (one program space), the I/O wait-state
    restart (access_to_be_redone), the LOCK and IF output callbacks, the ESC handlers (the opcode's operand is decoded
    and skipped, as MAME without a handler).
*/
#ifndef RBX_I86_H
#define RBX_I86_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define I86_PAGE_SHIFT 12   // the 1 MB space in 4 KB pages

typedef struct i86_s i86_t;
struct i86_s {
	// ---- state (saved: up to state_end) ----
	union { uint16_t w[8]; uint8_t b[16]; } regs;   // AX CX DX BX SP BP SI DI (little-endian host)
	uint16_t sregs[4];                                 // ES CS SS DS
	uint16_t ip, prev_ip;
	int32_t SignVal;
	uint32_t AuxVal, OverVal, ZeroVal, CarryVal, ParityVal;
	uint8_t TF, IF, DF, IOPL, NT, MF;
	uint8_t no_interrupt, fire_trap, test_state, halt, lock, seg_prefix, seg_prefix_next, pad_;
	uint32_t int_vector, pending_irq, nmi_state, prefix_seg;
	int64_t total;          // cycles run since init (MAME total_cycles)
	int32_t state_end;
	int32_t icount, stolen; // (within i86_execute: the slice's cycles left, those i86_abort took away)
	// ---- per instruction (not saved) ----
	uint8_t modrm;
	uint16_t eo;
	uint32_t ea, src, dst;
	// ---- bus (configuration) ----
	// pages read / written directly when set (addresses masked to 20 bits), else through the handlers
	const uint8_t *rpage[1 << (20 - I86_PAGE_SHIFT)];
	uint8_t *wpage[1 << (20 - I86_PAGE_SHIFT)];
	uint8_t (*read)(void *ctx, uint32_t a);
	void (*write)(void *ctx, uint32_t a, uint8_t v);
	uint8_t (*in)(void *ctx, uint16_t port);           // (NULL: 0xff)
	void (*out)(void *ctx, uint16_t port, uint8_t v);  // (NULL: dropped)
	int (*irq_ack)(void *ctx);                         // the INTA vector (NULL: 0xff)
	void *ctx;
};
#define I86_STATE_SIZE ((uint32_t)offsetof(i86_t, state_end))

// clear the state and the bus tables (then set the bus and i86_reset)
void i86_init(i86_t *c);
void i86_reset(i86_t *c);        // MAME device_reset: CS:IP = FFFF:0000
// run a slice of n cycles (MAME execute_run with icount n): returns the cycles used (may pass n by an instruction's)
int i86_execute(i86_t *c, int n);
// MAME abort_timeslice from a bus handler: the slice ends after the current instruction
void i86_abort(i86_t *c);
void i86_set_nmi(i86_t *c, int state);   // (edge: taken at the next instruction)
void i86_set_irq(i86_t *c, int state);   // INTR (level)
void i86_set_test(i86_t *c, int state);  // /TEST (WAIT)

#ifdef __cplusplus
}
#endif
#endif
