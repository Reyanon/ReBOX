/*  Fujitsu MB86233 / MB86234 (Sega's TGP) interpreter. Ported from MAME src/devices/cpu/mb86233/mb86233.cpp
    (BSD-3-Clause, copyright-holders: Olivier Galibert).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_MB86233_H
#define RBX_MB86233_H

#include <stdint.h>

typedef struct {
	int32_t stall, icount, given;   // (of the run under way; near the start for the translated code)
	uint32_t st, a, b, d, p;    // (the save state's part starts here)
	uint32_t alu_stmask, alu_stset, alu_r1, alu_r2;
	uint16_t ppc, pc, sp, b0, b1, x0, x1, i0, i1, vsmr, pcs[4], mask, m;
	uint8_t r, rpc, c0, c1, sft, vsm;
	uint8_t gpio0, gpio1, gpio2, gpio3;
	uint32_t data[0x400];       // the two RAM banks: 0x000-0x0ff, 0x200-0x3ff (the rest unmapped, reads 0)
	uint32_t program[0x1000];
	int32_t state_end;          // (the save state's part ends here)
} mb86233_state;
extern mb86233_state mb86233;

// the board: the external data space ("io") and the register file (0x20-0x2f)
typedef struct {
	uint32_t (*io_r)(uint32_t a);
	void (*io_w)(uint32_t a, uint32_t v);
	uint32_t (*rf_r)(uint32_t n);
	void (*rf_w)(uint32_t n, uint32_t v);
} mb86233_board;
extern mb86233_board mb86233_io;

void mb86233_program_changed(void);   // after a write to program[] (or a state load)
void mb86233_exit(void);
void mb86233_reset(void);         // (the program and the RAM kept)
int mb86233_run(int cycles);      // the cycles used
// from a register file read: no value yet, the instruction is run again when mb86233_run is called again
static inline void mb86233_stall(void) { mb86233.stall = 1; }
// from a register file handler: stop after this instruction
static inline void mb86233_end_slice(void)
{
	mb86233.given -= mb86233.icount;
	mb86233.icount = 0;
}

#endif
