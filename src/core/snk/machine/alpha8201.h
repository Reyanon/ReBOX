/*  Alpha Denshi ALPHA-8201 family protection (8201 / 8301 / 8303 / 8304 / 8505: an HD44801 HMCS44 MCU with a 1 KB RAM
    shared with the host), ported from MAME 0.289 src/mame/alpha/alpha8201.cpp (BSD-3-Clause, copyright-holders: hap).
    The MCU's R0 / R1 move the RAM's data nibbles, R2 / R3 and D0 / D1 its address, D2 /RD and D3 WR (level); the host
    sets the bus direction (bus_dir: 1 = MCU side) and the MCU's INT0 (mcu_start). The host reads and writes the RAM
    whatever the direction (MAME: "going by exctsccr").
    Save state: `st` and the MCU's `st` are plain data.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ALPHA8201_H
#define RBX_ALPHA8201_H

#include <stdint.h>

#include "../../cpu/hmcs40/hmcs40.h"

typedef struct {
	hmcs40_t mcu;
	struct {
		uint8_t ram[0x400];
		uint8_t bus, mcu_r[4];
		uint16_t mcu_address, mcu_d;
	} st;
} alpha8201_t;

// rom: the MCU's 0x2000-byte region ("alpha_8201:mcu"); 0 = ok
int alpha8201_init(alpha8201_t *a, const uint8_t *rom, uint32_t size);
void alpha8201_reset(alpha8201_t *a);   // (the RAM cleared too: as at power on)
static inline int alpha8201_run(alpha8201_t *a, int cycles) { return hmcs40_execute(&a->mcu, cycles); }
void alpha8201_bus_dir_w(alpha8201_t *a, int state);
void alpha8201_mcu_start_w(alpha8201_t *a, int state);
static inline uint8_t alpha8201_ext_ram_r(alpha8201_t *a, uint32_t offset) { return a->st.ram[offset & 0x3ff]; }
static inline void alpha8201_ext_ram_w(alpha8201_t *a, uint32_t offset, uint8_t data) { a->st.ram[offset & 0x3ff] = data; }

#endif
