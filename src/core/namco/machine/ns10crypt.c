/*  Namco System 10 program ROM decryption (ADR-415): see ns10crypt.h.
    From MAME 0.289 src/mame/namco/ns10crypt.cpp (BSD-3-Clause, copyright-holders: Andreas Naive), in C: the devices'
    state in ns10_crypt_t, the per-game logic (MAME's ns10_crypto_logic) in the machine table (gen/ns10_machines.inc).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "ns10crypt.h"

#include <stdlib.h>

#define BIT(x, n) (((x) >> (n)) & 1u)

// ---- lookup tables (ADR-417): the same results as the bit loops below, a few lookups a word ----
// type 2: the mask is linear in the previous cipher / plain words: bit j = parity(emask[j] & c) ^ parity(dmask[j] & p),
// so it is the XOR of one 16-bit entry per byte of c and of p (bytes no mask bit reaches left out). Type 1: the three
// bit swaps as two byte tables each.
typedef struct {
	const s10_machine_t *m;
	int nc, np;                  // (type 2) the bytes of c / p the masks reach
	uint16_t c[8][256], p[8][256];
	uint16_t sw[3][2][256];      // (type 1) T1_C, T1_M1, T1_M2: [0] low byte, [1] high byte
} ns10_tabs_t;
static ns10_tabs_t *s_tab;

static int gf2_reduce(uint64_t n)
{
	n ^= n >> 32;
	n ^= n >> 16;
	n ^= n >> 8;
	n ^= n >> 4;
	n ^= n >> 2;
	n ^= n >> 1;
	return (int)(n & 1);
}

// bitswap<16>(v, b[0] .. b[15]): result bit 15 from v's bit b[0] ... bit 0 from b[15]
static uint16_t swap16(uint16_t v, const uint8_t *bits)
{
	uint16_t r = 0;
	for (int i = 0; i < 16; i++)
		r = (uint16_t)((r << 1) | BIT(v, bits[i]));
	return r;
}

void ns10_crypt_reset(ns10_crypt_t *c)
{
	c->active = 0;
	c->mask = 0;
	c->counter = 0;
	c->prev_c = c->prev_p = 0;
	c->nl_count = 0;
}

// ---- type 1 (MAME ns10_type1_decrypter_device) ----
#define U 16
static const int TYPE1_SBOX[16] = { U, U, U, 0, 4, 9, U, U, U, 8, U, 1, U, 9, U, 5 };
#undef U
static const uint8_t T1_C[16] = { 9, 13, 15, 7, 14, 8, 6, 10, 11, 12, 3, 5, 0, 1, 4, 2 };
static const uint8_t T1_M1[16] = { 6, 11, 3, 1, 13, 5, 15, 10, 2, 9, 8, 4, 0, 12, 7, 14 };
static const uint8_t T1_M2[16] = { 9, 7, 5, 2, 14, 4, 13, 8, 0, 15, 10, 1, 3, 6, 12, 11 };

static void tab_swap(uint16_t t[2][256], const uint8_t *bits)
{
	for (int v = 0; v < 256; v++) {
		t[0][v] = swap16((uint16_t)v, bits);
		t[1][v] = swap16((uint16_t)(v << 8), bits);
	}
}
#define TSW(k, v) (s_tab->sw[k][0][(v) & 0xff] | s_tab->sw[k][1][(v) >> 8])

int ns10_crypt_prepare(const s10_machine_t *m)
{
	ns10_crypt_release();
	if (!m->crypt)
		return 0;
	s_tab = (ns10_tabs_t *)calloc(1, sizeof(ns10_tabs_t));
	if (!s_tab)
		return -1;
	s_tab->m = m;
	if (m->crypt == 1) {
		tab_swap(s_tab->sw[0], T1_C);
		tab_swap(s_tab->sw[1], T1_M1);
		tab_swap(s_tab->sw[2], T1_M2);
		return 0;
	}
	uint64_t ue = 0, ud = 0;
	for (int j = 0; j < 16; j++) {
		ue |= m->emask[j];
		ud |= m->dmask[j];
	}
	s_tab->nc = s_tab->np = 0;
	for (int k = 0; k < 8; k++) {
		if ((ue >> (8 * k)) & 0xff)
			s_tab->nc = k + 1;
		if ((ud >> (8 * k)) & 0xff)
			s_tab->np = k + 1;
	}
	for (int k = 0; k < 8; k++)
		for (int v = 0; v < 256; v++) {
			const uint64_t x = (uint64_t)v << (8 * k);
			uint16_t tc = 0, tp = 0;
			for (int j = 0; j < 16; j++) {
				tc |= (uint16_t)(gf2_reduce(m->emask[j] & x) << j);
				tp |= (uint16_t)(gf2_reduce(m->dmask[j] & x) << j);
			}
			s_tab->c[k][v] = tc;
			s_tab->p[k][v] = tp;
		}
	return 0;
}

void ns10_crypt_release(void)
{
	free(s_tab);
	s_tab = NULL;
}

static uint16_t type1_decrypt(ns10_crypt_t *c, uint16_t cw)
{
	if (s_tab) {   // (the same as below with the swaps' tables)
		const uint16_t plain = (uint16_t)(c->mask ^ TSW(0, cw));
		const unsigned k = c->counter;
		const uint16_t nbs = (uint16_t)(
			(BIT(k, 4) << 15) ^
			((BIT(cw, 2) ^ BIT(cw, 5)) << 14) ^
			(BIT(cw, 0) << 13) ^
			((BIT(cw, 4) | BIT(cw, 5)) << 12) ^
			(BIT(k, 0) << 11) ^
			(BIT(cw, 6) << 10) ^
			((BIT(cw, 4) & BIT(k, 1)) << 8) ^
			(BIT(k, 3) << 6) ^
			((BIT(cw, 3) | BIT(k, 7)) << 5) ^
			((BIT(cw, 2) ^ BIT(k, 3)) << 4) ^
			(BIT(k, 2) << 3) ^
			((BIT(cw, 7) & BIT(k, 7)) << 2) ^
			(BIT(k, 5) << 1) ^
			((BIT(cw, 7) | BIT(k, 1)) << 0));
		c->mask = (uint16_t)(nbs ^ TSW(1, cw) ^ TSW(2, plain) ^ 0xecbe);
		c->counter++;
		return plain;
	}
	const uint16_t plain = (uint16_t)(c->mask ^ swap16(cw, T1_C));
	const unsigned k = c->counter;
	const uint16_t nbs = (uint16_t)(
		(BIT(k, 4) << 15) ^
		((BIT(cw, 2) ^ BIT(cw, 5)) << 14) ^
		(BIT(cw, 0) << 13) ^
		((BIT(cw, 4) | BIT(cw, 5)) << 12) ^
		(BIT(k, 0) << 11) ^
		(BIT(cw, 6) << 10) ^
		((BIT(cw, 4) & BIT(k, 1)) << 8) ^
		(BIT(k, 3) << 6) ^
		((BIT(cw, 3) | BIT(k, 7)) << 5) ^
		((BIT(cw, 2) ^ BIT(k, 3)) << 4) ^
		(BIT(k, 2) << 3) ^
		((BIT(cw, 7) & BIT(k, 7)) << 2) ^
		(BIT(k, 5) << 1) ^
		((BIT(cw, 7) | BIT(k, 1)) << 0));
	c->mask = (uint16_t)(nbs ^ swap16(cw, T1_M1) ^ swap16(plain, T1_M2) ^ 0xecbe);
	c->counter++;
	return plain;
}

// ---- type 2 (MAME ns10_type2_decrypter_device, ns10_type2_decrypter_nonlinear_device) ----
static const int TYPE2_SBOX[16] = { 0, 12, 13, 6, 2, 4, 9, 8, 11, 1, 7, 15, 10, 5, 14, 3 };

static void type2_init(ns10_crypt_t *c, const s10_machine_t *m, int iv)
{
	if (m->iv)
		c->prev_c = m->iv[iv];
	else {   // bitswap(INIT_SBOX[iv], 3, 16, 16, 2, 1, 16, 16, 0, 16 ...): bits 15, 12, 11, 8
		const unsigned s = (unsigned)TYPE2_SBOX[iv];
		c->prev_c = (uint64_t)((BIT(s, 3) << 15) | (BIT(s, 2) << 12) | (BIT(s, 1) << 11) | (BIT(s, 0) << 8));
	}
	c->prev_p = 0;
	c->mask = 0;
}

static uint16_t type2_decrypt(ns10_crypt_t *c, const s10_machine_t *m, const uint8_t *nl, uint32_t nl_bytes, uint16_t cw)
{
	const uint16_t plain = (uint16_t)(cw ^ c->mask);
	c->prev_c = (c->prev_c << 16) ^ cw;
	c->prev_p = (c->prev_p << 16) ^ plain;
	uint16_t mask = 0;
	if (s_tab && s_tab->m == m) {
		const uint64_t pc = c->prev_c, pp = c->prev_p;
		for (int k = 0; k < s_tab->nc; k++)
			mask ^= s_tab->c[k][(pc >> (8 * k)) & 0xff];
		for (int k = 0; k < s_tab->np; k++)
			mask ^= s_tab->p[k][(pp >> (8 * k)) & 0xff];
	} else
		for (int j = 15; j >= 0; --j) {
			mask = (uint16_t)(mask << 1);
			mask ^= (uint16_t)gf2_reduce(m->emask[j] & c->prev_c);
			mask ^= (uint16_t)gf2_reduce(m->dmask[j] & c->prev_p);
		}
	mask ^= m->xmask;
	if (m->crypt == 3) {
		uint16_t bit = 0;
		if (nl && nl_bytes) {
			bit = (uint16_t)BIT(nl[c->nl_count / 8], 7 - (c->nl_count % 8));
			if (++c->nl_count >= nl_bytes * 8)
				c->nl_count = 0;
		}
		mask ^= m->nonlinear_bit(bit);
	} else if (m->nonlinear)
		mask ^= m->nonlinear(c->prev_c, c->prev_p);
	c->mask = mask;
	return plain;
}

void ns10_crypt_switch(ns10_crypt_t *c, const s10_machine_t *m, uint16_t data)
{
	if (!m->crypt)
		return;
	if (!(data & 0x8000)) {
		c->active = 0;
		return;
	}
	const int iv = data & 0xf;
	if (m->crypt == 1) {
		c->mask = (uint16_t)TYPE1_SBOX[iv];
		c->counter = 0;
	} else
		type2_init(c, m, iv);
	c->active = 1;
}

uint16_t ns10_crypt_decrypt(ns10_crypt_t *c, const s10_machine_t *m, const uint8_t *nl, uint32_t nl_bytes, uint16_t cipher)
{
	return m->crypt == 1 ? type1_decrypt(c, cipher) : type2_decrypt(c, m, nl, nl_bytes, cipher);
}
