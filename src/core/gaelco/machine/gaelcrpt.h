/*  Gaelco video RAM encryption. Ported from MAME src/mame/gaelco/gaelcrpt.cpp (BSD-3-Clause, copyright-holders:
    Manuel Abadia).
    A 32-bit write (two word writes from the same instruction to consecutive words) decrypts its second word with the
    first one's encrypted and decrypted values; the board passes the program counter of the writing instruction.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_GAELCRPT_H
#define RBX_GAELCRPT_H

#include <stdint.h>

typedef struct {
	int param1, param2;
	// state (saved)
	int32_t lastpc, lastoffset, lastencword, lastdecword;
} gaelcrpt_t;

void gaelcrpt_init(gaelcrpt_t *c, int param1, int param2);
void gaelcrpt_reset(gaelcrpt_t *c);
uint16_t gaelcrpt_decrypt(gaelcrpt_t *c, uint32_t pc, int offset, uint16_t data);

#endif
