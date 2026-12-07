/*  Hitachi HMCS40 family 4-bit MCU (HMCS43 / 44 / 45 / 46 / 47), ported from MAME 0.289
    src/devices/cpu/hmcs40/hmcs40.cpp and hmcs40op.cpp (BSD-3-Clause, copyright-holders: hap).
    Struct based. Time in instruction cycles (MAME: the device clock divided by 4; the board gives cycles).
    The R ports and D pins through callbacks, CMOS or PMOS polarity, timer / counter with its prescaler, the two
    external interrupt lines (INT0 / INT1, rising edge) and the HLT line.
    Save state: the `st` member is plain data.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_HMCS40_H
#define RBX_HMCS40_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { HMCS40_FAMILY_43 = 43, HMCS40_FAMILY_44, HMCS40_FAMILY_45, HMCS40_FAMILY_46, HMCS40_FAMILY_47 };
enum { HMCS40_INPUT_INT0 = 0, HMCS40_INPUT_INT1, HMCS40_INPUT_HLT };

typedef struct {
	uint16_t stack[4];
	uint16_t op, prev_op;
	uint8_t i;
	int8_t eint_line;
	uint8_t halt, prescaler, block_int;
	uint16_t pc, prev_pc;
	uint8_t pc_upper, a, b, x, spx, y, spy, s, c;
	uint8_t tc, cf, ie, iri, irt, tf;
	uint8_t iflag[2], intl[2];
	uint8_t r[8];
	uint16_t d;
	uint8_t ram[256];
	int32_t icount;
} hmcs40_state;

typedef struct hmcs40_t hmcs40_t;
struct hmcs40_t {
	hmcs40_state st;
	// configuration (hmcs40_init)
	int family, stack_levels;
	uint16_t polarity, pcmask, prgmask;
	uint8_t datamask;
	const uint8_t *rom;           // program ROM, 16-bit words little-endian (MAME's region)
	uint32_t rom_words;
	uint8_t (*read_r)(void *user, int index);            // NULL: the polarity's idle value
	void (*write_r)(void *user, int index, uint8_t data);
	uint16_t (*read_d)(void *user);
	void (*write_d)(void *user, uint16_t data);
	void *user;
};

void hmcs40_init(hmcs40_t *c, int family, int cmos, const uint8_t *rom, uint32_t rom_bytes);   // clears the callbacks
void hmcs40_reset(hmcs40_t *c);
// run for `cycles` instruction cycles, less the last call's overrun (MAME's icount, kept in st); returns the cycles
// spent by this call
int hmcs40_execute(hmcs40_t *c, int cycles);
void hmcs40_set_input(hmcs40_t *c, int line, int state);

#ifdef __cplusplus
}
#endif

#endif
