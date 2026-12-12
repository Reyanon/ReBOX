/*  The Atari XGA encryption FPGAs. Ported from MAME src/mame/atari/atarixga.cpp (BSD-3-Clause, copyright-holders:
    Morten Shearman Kirkegaard, Samuel Neves, Peter Wilhelmsen).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "atarixga.h"

#include <string.h>

#define ACCESSING_BITS_16_31 ((mem_mask & 0xffff0000u) != 0)
#define ACCESSING_BITS_0_15 ((mem_mask & 0x0000ffffu) != 0)

static uint16_t ctz16(uint16_t x)
{
	uint16_t n = 0;
	if (x == 0) return 16;
	if (!(x & 0x00FF)) n += 8, x >>= 8;
	if (!(x & 0x000F)) n += 4, x >>= 4;
	if (!(x & 0x0003)) n += 2, x >>= 2;
	if (!(x & 0x0001)) n += 1;
	return n;
}

static uint16_t parity16(uint16_t x)   // (folded: no popcount library call on the Vita)
{
	x ^= x >> 8;
	x ^= x >> 4;
	x ^= x >> 2;
	x ^= x >> 1;
	return x & 1;
}

// ---- 136094-0072 (Moto Frenzy) ----
enum { M94_RESET, M94_SETKEY, M94_DECIPHER };

static uint16_t lfsr1_94(uint16_t x) { return (uint16_t)((x << 1) | parity16(x & 0x8016)); }
static uint16_t lfsr2_94(uint16_t x) { return (uint16_t)((x >> 1) | (parity16(x & 0x002D) << 15)); }

static uint16_t powers2_94_calc(uint8_t k, uint16_t x)
{
	static const uint16_t L[16] = {
		0x5E85,0xBD0B,0x2493,0x17A3,
		0x2F47,0x0005,0x000B,0x0017,
		0x002F,0x005E,0x00BD,0x017A,
		0x02F4,0x05E8,0x0BD0,0x17A1
	};
	uint16_t t = (x == 16) ? (L[4] ^ L[5]) : L[x];
	for (unsigned i = 0; i < k; ++i)
		t = lfsr1_94(t);
	return t;
}

static uint16_t s_p94[128][17];   // powers2_94 by key and bit, filled on a key's first use
static uint8_t s_p94_ok[128];
static uint16_t powers2_94(uint8_t k, uint16_t x)
{
	k &= 127;
	if (!s_p94_ok[k]) {
		for (uint16_t i = 0; i < 17; i++)
			s_p94[k][i] = powers2_94_calc(k, i);
		s_p94_ok[k] = 1;
	}
	return s_p94[k][x];
}

static uint16_t decipher_94(uint8_t k, uint16_t c)
{
	// key 0x10 is special, it has 15 "identical twins"
	static const uint8_t kmap[128] = {
		0x6B,0x11,0x1B,0x19,0x4B,0x50,0x17,0x09,
		0x5D,0x69,0x43,0x33,0x0F,0x0C,0x28,0x3F,
		0x00,0x20,0x15,0x3C,0x57,0x38,0x00,0x07,
		0x49,0x25,0x61,0x2F,0x2B,0x4E,0x64,0x00,
		0x45,0x41,0x6D,0x52,0x31,0x66,0x22,0x59,
		0x00,0x70,0x6F,0x5B,0x46,0x6E,0x67,0x5A,
		0x26,0x30,0x2C,0x65,0x21,0x3D,0x58,0x00,
		0x5E,0x44,0x0D,0x40,0x6C,0x1C,0x51,0x0A,
		0x35,0x2A,0x13,0x4D,0x63,0x00,0x00,0x3A,
		0x00,0x48,0x54,0x24,0x60,0x1E,0x2E,0x01,
		0x56,0x03,0x37,0x00,0x04,0x00,0x05,0x06,
		0x00,0x55,0x1F,0x02,0x36,0x14,0x00,0x3B,
		0x5F,0x0E,0x1D,0x0B,0x27,0x2D,0x3E,0x00,
		0x00,0x5C,0x47,0x68,0x42,0x53,0x32,0x23,
		0x4A,0x62,0x4F,0x00,0x00,0x16,0x39,0x08,
		0x6A,0x34,0x10,0x29,0x12,0x1A,0x4C,0x18
	};
	uint16_t p = 0;
	// only 128 keys internally: if the high bit is set, the 7-bit "twin" by xor 0xA8
	if (k & 0x80)
		k ^= 0xA8;
	k = kmap[k];
	if ((c & (c - 1)) == 0)
		return powers2_94(k, ctz16(c));
	for (uint16_t bit = 0; bit < 5; ++bit)
		if ((c >> bit) & 1)
			p ^= powers2_94(k, bit);
	for (uint16_t bit = 5; bit < 16; ++bit)
		if ((c >> bit) & 1)
			p ^= powers2_94(k, (uint16_t)(bit + 1));
	uint16_t x = 0x8010;
	for (uint16_t i = 0; i < k + 3; ++i) {
		if (x == c)
			return (p == 1) ? 0 : lfsr2_94(p);
		x = lfsr2_94(x);
	}
	return p;
}

static void write_94(atarixga_t *x, uint32_t offset, uint32_t data, uint32_t mem_mask)
{
	switch (x->mode) {
	case M94_RESET:
		return;
	case M94_SETKEY:   // the table to the FPGA's SRAM
		if (ACCESSING_BITS_16_31)
			x->ram[(offset << 1) & 2047] = (uint16_t)(data >> 16);
		if (ACCESSING_BITS_0_15)
			x->ram[((offset << 1) + 1) & 2047] = (uint16_t)(data & 0xFFFF);
		break;
	case M94_DECIPHER:   // the ciphertext to the FPGA
		if (ACCESSING_BITS_16_31) {
			x->address = (uint16_t)(offset << 2);
			x->ciphertext = (uint16_t)(data >> 16);
		}
		if (ACCESSING_BITS_0_15) {
			x->address = (uint16_t)((offset << 2) + 2);
			x->ciphertext = (uint16_t)(data & 0xFFFF);
		}
		break;
	}
}

static uint32_t read_94(atarixga_t *x, uint32_t offset, uint32_t mem_mask)
{
	switch (offset << 2) {
	case 0x0FC0: x->mode = M94_RESET; break;
	case 0x0010: x->mode = M94_SETKEY; break;
	case 0x0020: x->mode = M94_DECIPHER; break;
	}
	if (x->mode == M94_RESET)
		return 0;
	uint32_t plaintext = 0;
	if (x->mode == M94_DECIPHER) {
		uint16_t address = (uint16_t)((offset << 2) - 0x400);
		if (ACCESSING_BITS_0_15)
			address += 2;
		if (address == x->address) {   // the decrypted plaintext
			const uint16_t key_offset = (uint16_t)(((((address >>  4) & 1) ^ 1) << 0)
				^ ((((address >>  2) & 1) ^ 0) << 1)
				^ ((((address >>  8) & 1) ^ 0) << 2)
				^ ((((address >>  3) & 1) ^ 1) << 3)
				^ ((((address >>  1) & 1) ^ 1) << 4)
				^ ((((address >>  6) & 1) ^ 0) << 5)
				^ ((((address >>  7) & 1) ^ 0) << 6)
				^ ((((address >>  5) & 1) ^ 1) << 7)
				^ ((((address >>  9) & 1) ^ 0) << 8)
				^ ((((address >> 10) & 1) ^ 0) << 9));
			const uint16_t key_byte = x->ram[key_offset & 2047];
			plaintext = decipher_94((uint8_t)key_byte, x->ciphertext);
			if (ACCESSING_BITS_16_31)
				plaintext <<= 16;
		}
	}
	return plaintext;
}

// ---- 136095-0072 (Space Lords) ----
enum { M95_SETKEY, M95_DECIPHER, M95_PROCESS, M95_RESULT };

static uint16_t lfsr1_95(atarixga_t *x, uint16_t v) { return (uint16_t)((v << 1) | parity16(v & (0xC100 | x->poly_lsb))); }
static uint16_t lfsr2_95(atarixga_t *x, uint16_t v)
{
	return (uint16_t)((v >> 1) | (parity16(v & (uint16_t)(0x8201 | (x->poly_lsb << 1))) << 15));
}

static uint16_t powers2_95_calc(atarixga_t *x, uint8_t k, uint16_t v)
{
	uint16_t t = (uint16_t)(1 << (v % 16));
	const unsigned n = (v == 15 || v == 16) ? k + 13u : k + 14u;
	for (unsigned i = 0; i < n; ++i)
		t = lfsr1_95(x, t);
	return t;
}

static uint16_t s_p95[128][17];   // powers2_95 by key and bit for the polynomial s_p95_poly
static uint8_t s_p95_ok[128];
static int s_p95_poly = -1;
static uint16_t powers2_95(atarixga_t *x, uint8_t k, uint16_t v)
{
	k &= 127;
	if (s_p95_poly != x->poly_lsb) {
		memset(s_p95_ok, 0, sizeof(s_p95_ok));
		s_p95_poly = x->poly_lsb;
	}
	if (!s_p95_ok[k]) {
		for (uint16_t i = 0; i < 17; i++)
			s_p95[k][i] = powers2_95_calc(x, k, i);
		s_p95_ok[k] = 1;
	}
	return s_p95[k][v];
}

static uint16_t decipher_95(atarixga_t *x, uint8_t k, uint16_t c)
{
	uint16_t i, p = 0;
	// key 0x00 is special, it has 15 "identical twins"
	static const uint8_t kmap[128] = {
		0x00,0x3C,0x0D,0x0B,0x5E,0x09,0x2A,0x31,
		0x00,0x56,0x11,0x4D,0x14,0x34,0x3A,0x44,
		0x24,0x41,0x51,0x28,0x1E,0x2F,0x68,0x00,
		0x5C,0x49,0x18,0x04,0x37,0x00,0x07,0x6B,
		0x58,0x46,0x0F,0x60,0x4B,0x6D,0x53,0x20,
		0x00,0x70,0x62,0x6F,0x59,0x61,0x6E,0x54,
		0x4A,0x19,0x38,0x6C,0x42,0x52,0x1F,0x01,
		0x57,0x12,0x15,0x45,0x3D,0x0E,0x5F,0x32,
		0x4F,0x36,0x00,0x2C,0x06,0x00,0x26,0x6A,
		0x64,0x5B,0x48,0x22,0x17,0x3F,0x1B,0x03,
		0x66,0x1D,0x2E,0x00,0x67,0x00,0x00,0x00,
		0x65,0x23,0x40,0x1C,0x50,0x2D,0x00,0x27,
		0x13,0x16,0x3E,0x33,0x1A,0x39,0x43,0x02,
		0x00,0x63,0x5A,0x55,0x47,0x10,0x4C,0x21,
		0x5D,0x05,0x00,0x08,0x25,0x29,0x30,0x69,
		0x00,0x4E,0x35,0x3B,0x00,0x0C,0x0A,0x2B,
	};
	if (k & 0x80)
		k ^= 0xA8;
	k = kmap[k];
	if ((c & (c - 1)) == 0)
		return powers2_95(x, k, ctz16(c));
	for (i = 0; i < 15; ++i)
		if (1 & (c >> i))
			p ^= powers2_95(x, k, i);
	if (c & 0x8000)
		p ^= powers2_95(x, k, 16);
	uint16_t v = 0xC000;
	for (i = 0; i < k + 13; ++i) {
		if (v == c)
			return (p == 1) ? 0 : lfsr2_95(x, p);
		v = lfsr2_95(x, v);
	}
	return p;
}

void xga_polylsb_write(atarixga_t *x, uint32_t offset, uint32_t data)
{
	offset &= 63;
	x->update_addr = (uint16_t)offset;
	x->update_data[offset] = data;
}

uint32_t xga_polylsb_read(atarixga_t *x, uint32_t offset, uint32_t mem_mask)
{
	offset &= 63;
	if (x->update_addr == offset) {
		if (ACCESSING_BITS_16_31)
			x->poly_lsb = (uint8_t)((x->update_data[offset] >> 16) & 0xFF);
		else
			x->poly_lsb = (uint8_t)(x->update_data[offset] & 0xFF);
	}
	return x->update_data[offset];
}

static void write_95(atarixga_t *x, uint32_t offset, uint32_t data, uint32_t mem_mask)
{
	uint16_t address = (uint16_t)(offset << 2), value = 0;
	if (ACCESSING_BITS_16_31)
		value = (uint16_t)(data >> 16);
	if (ACCESSING_BITS_0_15) {
		address += 2;
		value = (uint16_t)(data & 0xFFFF);
	}
	switch (x->mode) {
	case M95_SETKEY:   // the table to the FPGA's SRAM
		if (ACCESSING_BITS_16_31)
			x->ram[(offset << 1) & 4095] = value;
		if (ACCESSING_BITS_0_15)
			x->ram[((offset << 1) + 1) & 4095] = value;
		break;
	case M95_DECIPHER: {   // the ciphertext to the FPGA
		const uint16_t key_offset = (uint16_t)(((((address >>  8) & 1) ^ 1) <<  0)
			| ((((address >>  2) & 1) ^ 1) <<  1)
			| ((((address >>  7) & 1) ^ 0) <<  2)
			| ((((address >>  1) & 1) ^ 0) <<  3)
			| ((((address >>  4) & 1) ^ 1) <<  4)
			| ((((address >>  5) & 1) ^ 1) <<  5)
			| ((((address >>  3) & 1) ^ 0) <<  6)
			| ((((address >>  6) & 1) ^ 1) <<  7)
			| ((((address >>  9) & 1) ^ 0) <<  8)
			| ((((address >> 10) & 1) ^ 0) <<  9)
			| ((((address >> 11) & 1) ^ 0) << 10)
			| ((((address >> 12) & 1) ^ 0) << 11));
		const uint16_t key_byte = x->ram[key_offset & 4095];
		x->reply = decipher_95(x, (uint8_t)key_byte, value);
		break;
	}
	default:
		break;
	}
}

static uint32_t read_95(atarixga_t *x, uint32_t offset, uint32_t mem_mask)
{
	uint16_t address = (uint16_t)(offset << 2);
	uint32_t reply = 0;
	if (ACCESSING_BITS_0_15)
		address += 2;
	switch (address) {
	case 0x0020: x->mode = M95_SETKEY; break;
	case 0x0042: x->mode = M95_DECIPHER; break;
	case 0x0C00: x->mode = M95_PROCESS; reply = 0xffffffffu; break;
	case 0x0FC0: x->mode = M95_RESULT; reply = (uint32_t)x->reply << 16; break;
	default: break;
	}
	return reply;
}

// ---- the device ----
void xga_init(atarixga_t *x, int type)
{
	memset(x, 0, sizeof(*x));
	x->type = type;
}

void xga_reset(atarixga_t *x)
{
	memset(x->ram, 0, sizeof(x->ram));
	if (x->type == XGA_136094_0072) {
		x->mode = M94_RESET;
		x->address = 0;
		x->ciphertext = 0;
	}
}

void xga_write(atarixga_t *x, uint32_t offset, uint32_t data, uint32_t mem_mask)
{
	offset &= 0x3ff;
	if (x->type == XGA_136094_0072)
		write_94(x, offset, data, mem_mask);
	else
		write_95(x, offset, data, mem_mask);
}

uint32_t xga_read(atarixga_t *x, uint32_t offset, uint32_t mem_mask)
{
	offset &= 0x3ff;
	return x->type == XGA_136094_0072 ? read_94(x, offset, mem_mask) : read_95(x, offset, mem_mask);
}
