/*  Gaelco video RAM encryption. Ported from MAME src/mame/gaelco/gaelcrpt.cpp (BSD-3-Clause, copyright-holders:
    Manuel Abadia). "Thanks to GAELCO SA for information on the algorithm."
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "gaelcrpt.h"

#define BIT(x, n) (((x) >> (n)) & 1)

// bitswap<16>(v, b15 .. b0): bit i of the result = bit b[15 - i] of v
static int bitswap16(int v, const uint8_t b[16])
{
	int r = 0;
	for (int i = 0; i < 16; i++)
		r |= BIT(v, b[i]) << (15 - i);
	return r;
}

static int decrypt(const gaelcrpt_t *c, int enc_prev_word, int dec_prev_word, int enc_word)
{
	static const uint8_t sw[4][16] = {
		{ 1, 2, 0, 14, 12, 15, 4, 8, 13, 7, 3, 6, 11, 5, 10, 9 },
		{ 14, 10, 4, 15, 1, 6, 12, 11, 8, 0, 9, 13, 7, 3, 5, 2 },
		{ 2, 13, 15, 1, 12, 8, 14, 4, 6, 0, 9, 5, 10, 7, 3, 11 },
		{ 3, 8, 1, 13, 14, 4, 15, 0, 10, 2, 7, 12, 6, 11, 9, 5 },
	};
	static const uint8_t out[16] = { 2, 6, 0, 11, 14, 12, 7, 10, 5, 4, 8, 3, 9, 1, 13, 15 };
	const int swap = (BIT(dec_prev_word, 8) << 1) | BIT(dec_prev_word, 7);
	const int type = (BIT(dec_prev_word, 12) << 1) | BIT(dec_prev_word, 2);
	int res = bitswap16(enc_word, sw[swap]);
	int k = 0;
	res ^= c->param2;
	switch (type) {
	case 0:
		k = (0 << 0) | (1 << 1) | (0 << 2) | (1 << 3) | (1 << 4) | (1 << 5);
		break;
	case 1:
		k = (BIT(dec_prev_word, 0) << 0) | (BIT(dec_prev_word, 1) << 1) | (BIT(dec_prev_word, 1) << 2) |
		    (BIT(enc_prev_word, 3) << 3) | (BIT(enc_prev_word, 8) << 4) | (BIT(enc_prev_word, 15) << 5);
		break;
	case 2:
		k = (BIT(enc_prev_word, 5) << 0) | (BIT(dec_prev_word, 5) << 1) | (BIT(enc_prev_word, 7) << 2) |
		    (BIT(enc_prev_word, 3) << 3) | (BIT(enc_prev_word, 13) << 4) | (BIT(enc_prev_word, 14) << 5);
		break;
	case 3:
		k = (BIT(enc_prev_word, 0) << 0) | (BIT(enc_prev_word, 9) << 1) | (BIT(enc_prev_word, 6) << 2) |
		    (BIT(dec_prev_word, 4) << 3) | (BIT(enc_prev_word, 2) << 4) | (BIT(dec_prev_word, 11) << 5);
		break;
	}
	k ^= c->param1;
	res = (res & 0xffc0) | ((res + k) & 0x003f);
	res ^= c->param1;
	switch (type) {
	case 0:
		k = (BIT(enc_word, 9) << 0) | (BIT(res, 2) << 1) | (BIT(enc_word, 5) << 2) | (BIT(res, 5) << 3) |
		    (BIT(res, 4) << 4);
		break;
	case 1:
		k = (BIT(dec_prev_word, 2) << 0) | (BIT(enc_prev_word, 4) << 1) | (BIT(dec_prev_word, 14) << 2) |
		    (BIT(res, 1) << 3) | (BIT(dec_prev_word, 12) << 4);
		break;
	case 2:
		k = (BIT(enc_prev_word, 6) << 0) | (BIT(dec_prev_word, 6) << 1) | (BIT(dec_prev_word, 15) << 2) |
		    (BIT(res, 0) << 3) | (BIT(dec_prev_word, 7) << 4);
		break;
	case 3:
		k = (BIT(dec_prev_word, 2) << 0) | (BIT(dec_prev_word, 9) << 1) | (BIT(enc_prev_word, 5) << 2) |
		    (BIT(dec_prev_word, 1) << 3) | (BIT(enc_prev_word, 10) << 4);
		break;
	}
	k ^= c->param1;
	res = (res & 0x003f) | ((res + (k << 6)) & 0x07c0) | ((res + (k << 11)) & 0xf800);
	res ^= (c->param1 << 6) | (c->param1 << 11);
	return bitswap16(res & 0xffff, out);
}

void gaelcrpt_init(gaelcrpt_t *c, int param1, int param2)
{
	c->param1 = param1;
	c->param2 = param2;
	gaelcrpt_reset(c);
}

void gaelcrpt_reset(gaelcrpt_t *c)
{
	c->lastpc = c->lastoffset = c->lastencword = c->lastdecword = -1;
}

uint16_t gaelcrpt_decrypt(gaelcrpt_t *c, uint32_t pc, int offset, uint16_t data)
{
	int d = data;
	if (c->lastpc == (int32_t)pc && offset == c->lastoffset + 1) {   // the second half of a 32-bit write
		c->lastpc = 0;
		d = decrypt(c, c->lastencword, c->lastdecword, d);
	} else {   // a first word
		c->lastpc = (int32_t)pc;
		c->lastoffset = offset;
		c->lastencword = d;
		d = decrypt(c, 0, 0, d);
		c->lastdecword = d;
	}
	return (uint16_t)d;
}
