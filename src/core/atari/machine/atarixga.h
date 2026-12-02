/*  The Atari XGA encryption FPGAs: 136094-0072 (Moto Frenzy) and 136095-0072 (Space Lords). Ported from MAME
    src/mame/atari/atarixga.cpp, atarixga.h (BSD-3-Clause, copyright-holders: Morten Shearman Kirkegaard, Samuel Neves,
    Peter Wilhelmsen).
    The accesses are MAME's 32-bit ones: offset in longs, mem_mask (0xffff0000: the high word, 0x0000ffff: the low).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ATARIXGA_H
#define RBX_ATARIXGA_H

#include <stdint.h>

enum { XGA_136094_0072, XGA_136095_0072 };

typedef struct {
	int type;
	uint16_t ram[4096];        // CY7C185-45PC (136094: 2048 words used)
	int mode;
	// 136094-0072
	uint16_t address, ciphertext;
	// 136095-0072
	uint16_t update_addr;
	uint32_t update_data[64];
	uint8_t poly_lsb;
	uint16_t reply;
} atarixga_t;

void xga_init(atarixga_t *x, int type);    // device_start (and the members' first values)
void xga_reset(atarixga_t *x);             // device_reset
void xga_write(atarixga_t *x, uint32_t offset, uint32_t data, uint32_t mem_mask);
uint32_t xga_read(atarixga_t *x, uint32_t offset, uint32_t mem_mask);
// 136095-0072 only
void xga_polylsb_write(atarixga_t *x, uint32_t offset, uint32_t data);
uint32_t xga_polylsb_read(atarixga_t *x, uint32_t offset, uint32_t mem_mask);

#endif
