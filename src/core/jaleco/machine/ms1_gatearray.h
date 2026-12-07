/*  Jaleco Mega System 1 gate arrays (D65006 / GS-88000 / unknown): the 68000 program ROM's bit scramble and the
    handshake overlay of 0x40 bytes in the ROM. Shared by the Mega System 1 (main CPU) and the driving games (sound CPU).
    Ported from MAME 0.289 src/mame/jaleco/ms1_gatearray.cpp (BSD-3-Clause, copyright-holders: Luca Elia,
    David Haywood).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_MS1_GATEARRAY_H
#define RBX_MS1_GATEARRAY_H

#include <stdint.h>

enum { MS1_GA_NONE, MS1_GA_D65006, MS1_GA_GS88000, MS1_GA_UNK };

// descramble the first 0x40000 bytes of a program ROM (16-bit words in host order)
void ms1_ga_decode(uint16_t *rom, uint32_t size, int kind);
// a write at a (the handshake RAM, offset (a >> 1) & 7); hs_ram[8] and *hs are the caller's state
void ms1_ga_write(int kind, uint16_t *hs_ram, uint8_t *hs, uint32_t a, uint16_t d, uint16_t mask);
// the overlay's 0x40-byte block (an address & 0x3ffc0) while it is on, else -1
int ms1_ga_overlay(const uint16_t *hs_ram, uint8_t hs);
// the value the overlay reads
uint16_t ms1_ga_value(int kind);

#endif
