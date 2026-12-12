/*  Zilog Z8002 (the non-segmented Z8000). Ported from MAME 0.289 src/devices/cpu/z8000/z8000.cpp, z8000.h,
    z8000cpu.h, z8000ops.hxx, z8000tbl.hxx, z8000dab.h (BSD-3-Clause, copyright-holders: Juergen Buchmueller,
    Ernesto Corvi). The opcode files are made by tools/conv_z8000.py.
    This file is part of ReBOX. GPL-2.0-or-later.

    Memory: one 16-bit big-endian bus for program, data and stack (no STn decoding). read_word / write_word get the
    even address; write_word's mask is the bytes written (0xff00 the even byte, 0x00ff the odd one, 0xffff both).
    op_rom (optional): the program as host words for the opcode fetches below op_rom_end (other fetches read_word).
    I/O ports: read_port / write_port (NULL: reads 0xffff, writes ignored).
    Time: z8002_execute runs until its cycle budget is used (MAME's icount).
*/
#ifndef RBX_Z8000_H
#define RBX_Z8000_H

#include <stddef.h>
#include <stdint.h>

enum { Z8002_NVI_LINE = 0, Z8002_VI_LINE = 1, Z8002_SEGT_LINE = 2, Z8002_NMI_LINE = 4 };

typedef struct z8002 z8002;
struct z8002 {
	// ---- configuration (not saved) ----
	void *user;
	uint16_t (*read_word)(void *user, uint32_t a);
	void (*write_word)(void *user, uint32_t a, uint16_t v, uint16_t mask);
	uint16_t (*read_port)(void *user, int mode, uint16_t a);
	void (*write_port)(void *user, int mode, uint16_t a, uint16_t v, uint16_t mask);
	const uint16_t *op_rom;
	uint32_t op_rom_end;

	// ---- state (from here to the end) ----
	uint8_t state_begin;
	union { uint8_t B[32]; uint16_t W[16]; uint32_t L[8]; uint64_t Q[4]; } regs;
	uint16_t op[4];
	uint32_t ppc, pc;
	uint16_t psapseg, psapoff, fcw, refresh, nspseg, nspoff;
	uint16_t irq_req, irq_vec, op_valid;
	int32_t irq_state[3];
	int32_t nmi_state;
	int32_t mi;
	uint8_t halt;
	int32_t icount;
	uint64_t total;   // (cycles run since reset)
};

#define Z8002_STATE_OFFSET offsetof(z8002, state_begin)
#define Z8002_STATE_SIZE (sizeof(z8002) - offsetof(z8002, state_begin))

// clear the state (device_start); then set the callbacks and call z8002_reset
void z8002_init(z8002 *c);
// device_reset: the reset vector is taken before the next instruction
void z8002_reset(z8002 *c);
// run for cycles (MAME's icount); returns the cycles used (may pass the budget by the last instruction)
int z8002_execute(z8002 *c, int cycles);
// MAME execute_set_input (Z8002_NVI_LINE, Z8002_VI_LINE, Z8002_NMI_LINE); state 0 clear, 1 assert
void z8002_set_input(z8002 *c, int line, int state);
// a ready-to-use opcode table (built at the first z8002_init)
void z8002_tables(void);

#endif
