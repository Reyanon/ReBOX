/*  Namco System 10 program ROM decryption (ADR-415): the type-1 decrypter (MEM(M), Mr. Driller 2) and the type-2
    decrypter (MEM(N): the linear masks over the previous cipher and plain words, the per-game nonlinear term).
    From MAME 0.289 src/mame/namco/ns10crypt.cpp (BSD-3-Clause, copyright-holders: Andreas Naive).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_NAMCO_NS10CRYPT_H
#define RBX_NAMCO_NS10CRYPT_H

#include <stdint.h>
#include "s10.h"

typedef struct {
	int active;
	uint16_t mask;
	uint8_t counter;            // (type 1)
	uint64_t prev_c, prev_p;    // (type 2) the previous cipher / plain words
	uint32_t nl_count;          // (type 2 with the table) the table's bit
} ns10_crypt_t;

void ns10_crypt_reset(ns10_crypt_t *c);
// the lookup tables of a game's decrypter (the same results as the bit loops, which run without them): -1 out of memory
int ns10_crypt_prepare(const s10_machine_t *m);
void ns10_crypt_release(void);
// crypto_switch_w: bit 15 on: activate with the IV in bits 0-3, off: deactivate
void ns10_crypt_switch(ns10_crypt_t *c, const s10_machine_t *m, uint16_t data);
// a word read while active (nl / nl_bytes: the nonlinear bit table of crypt 3)
uint16_t ns10_crypt_decrypt(ns10_crypt_t *c, const s10_machine_t *m, const uint8_t *nl, uint32_t nl_bytes, uint16_t cipher);

#endif
