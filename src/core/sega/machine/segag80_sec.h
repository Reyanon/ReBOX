/*  Sega G-80 security chips 315-0062 / 0063 / 0064 / 0070 / 0076 / 0082 (the low byte of a "LD (nn),A" write's address
    scrambled by the instruction's address). Ported from MAME 0.289 src/mame/sega/segag80_m.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles; the chips' emulation by MB 971025).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SEGAG80_SEC_H
#define RBX_SEGAG80_SEC_H

#include <stdint.h>

// the four bit permutations A (none), B, C, D
static inline uint8_t g80sec_perm(int which, uint32_t b)
{
	uint32_t i;
	switch (which) {
	default:   // A
		i = b;
		break;
	case 1:   // B
		i = b & 0x03;
		i += ((b & 0x80) >> 1);
		i += ((b & 0x60) >> 3);
		i += ((~b) & 0x10);
		i += ((b & 0x08) << 2);
		i += ((b & 0x04) << 5);
		break;
	case 2:   // C
		i = b & 0x03;
		i += ((b & 0x80) >> 4);
		i += (((~b) & 0x40) >> 1);
		i += ((b & 0x20) >> 1);
		i += ((b & 0x10) >> 2);
		i += ((b & 0x08) << 3);
		i += ((b & 0x04) << 5);
		break;
	case 3:   // D
		i = b & 0x23;
		i += ((b & 0xc0) >> 4);
		i += ((b & 0x10) << 2);
		i += ((b & 0x08) << 1);
		i += (((~b) & 0x04) << 5);
		break;
	}
	return (uint8_t)(i & 0xff);
}

// chip: 62, 63, 64, 70, 76, 82 (else none); pc = the LD instruction's address, lo = the address's low byte
static inline uint8_t g80sec_decrypt(int chip, uint32_t pc, uint8_t lo)
{
	enum { A, B, C, D };
	switch (chip) {
	case 62: { static const uint8_t t[4] = { D, C, B, A }; return g80sec_perm(t[pc & 3], lo); }
	case 63: { const int k = pc & 0x09; return g80sec_perm(k == 0 ? D : k == 1 ? C : k == 8 ? B : A, lo); }
	case 64: { static const uint8_t t[4] = { A, B, C, D }; return g80sec_perm(t[pc & 3], lo); }
	case 70: { const int k = pc & 0x09; return g80sec_perm(k == 0 ? B : k == 1 ? A : k == 8 ? D : C, lo); }
	case 76: { const int k = pc & 0x09; return g80sec_perm(k == 0 ? A : k == 1 ? B : k == 8 ? C : D, lo); }
	case 82: { const int k = pc & 0x11; return g80sec_perm(k == 0 ? A : k == 1 ? B : k == 0x10 ? C : D, lo); }
	default: return lo;
	}
}

#endif
