/*  The Atari ASIC65 (a TMS32015 with its program ROM on the ROM-based boards; its commands simulated on the others).
    Ported from MAME src/mame/atari/asic65.cpp, asic65.h (BSD-3-Clause, copyright-holders: Aaron Giles).
    The ROM-based version runs the TMS32015 (cpu/tms320c1x) when the board calls asic65_run with the 68000's clocks.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ASIC65_H
#define RBX_ASIC65_H

#include <stdint.h>

#include "../../cpu/tms320c1x/tms320c1x.h"

enum { ASIC65_STANDARD, ASIC65_STEELTAL, ASIC65_GUARDIANS, ASIC65_ROMBASED };

typedef struct {
	// ---- saved ----
	int32_t command;
	uint16_t param[32];
	uint16_t yorigin;
	uint8_t param_index, result_index, reset_state, last_bank;
	uint8_t tfull, f68full, cmd, xflg;
	uint16_t f68data, tdata;
	uint8_t cpu_reset;        // (ROM-based: the TMS32015 held in reset)
	uint8_t pend;             // (ROM-based: synced_write pending, applied before the TMS runs again)
	uint32_t pend_param;
	int64_t dsp_debt;         // (ROM-based: the TMS's clocks owed)
	uint8_t state_end;
	// ---- configuration ----
	int type;
	tms320c1x_t cpu;
	uint16_t *rom;            // (ROM-based: 0x1000 words, host order)
} asic65_t;

#define ASIC65_STATE_SIZE offsetof(asic65_t, state_end)

// rom: the "asic65:asic65cpu" region (big-endian words; ROM-based only, may be NULL otherwise); 0 = ok
int asic65_init(asic65_t *a, int type, const uint8_t *rom, uint32_t rom_size);
void asic65_exit(asic65_t *a);
void asic65_reset(asic65_t *a);
void asic65_reset_line(asic65_t *a, int state);
void asic65_data_w(asic65_t *a, int offset, uint16_t data);
uint16_t asic65_read(asic65_t *a);
uint16_t asic65_io_r(asic65_t *a);
// ROM-based: run the TMS32015 (20 MHz / 4) for the time of main_clocks of the main CPU at main_hz
void asic65_run(asic65_t *a, int main_clocks, uint32_t main_hz);
int asic65_state(asic65_t *a, void *ctx, int load);

#endif
