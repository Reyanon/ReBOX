/*  Neo Geo bootleg cartridges' encryptions. Ported from MAME src/devices/bus/neogeo/prot_misc.cpp, prot_cthd.cpp,
    prot_kof2k3bl.cpp, sbp.cpp and boot_kof10th.cpp (BSD-3-Clause; copyright-holders: S. Smith, David Haywood,
    Fabio Priuli).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "neoboot.h"

#include <stdlib.h>
#include <string.h>

#define BIT(x, n) (((x) >> (n)) & 1)
static uint32_t bitswap(uint32_t v, int n, const int *b)   // MAME bitswap<n>: b[0] the source of the top bit
{
	uint32_t r = 0;
	for (int i = 0; i < n; i++)
		r |= (uint32_t)BIT(v, b[i]) << (n - 1 - i);
	return r;
}
#define BS(n, v, ...) bitswap((uint32_t)(v), n, (const int[]){ __VA_ARGS__ })

// a bitswap of up to 24 bits through two tables of 12 (a bitswap is the OR of its bits' moves)
typedef struct { uint32_t lo[0x1000], hi[0x1000]; } bs_tab;
static bs_tab *bs_tab_new(int n, const int *b)
{
	bs_tab *t = (bs_tab *)malloc(sizeof(bs_tab));
	if (!t)
		return NULL;
	for (uint32_t v = 0; v < 0x1000; v++) {
		t->lo[v] = bitswap(v, n, b);
		t->hi[v] = bitswap(v << 12, n, b);
	}
	return t;
}
static inline uint32_t bs_tab_get(const bs_tab *t, uint32_t v) { return t->lo[v & 0xfff] | t->hi[(v >> 12) & 0xfff]; }

static inline uint16_t rd16(const uint8_t *p, uint32_t a) { uint16_t v; memcpy(&v, p + a, 2); return v; }
static inline void wr16(uint8_t *p, uint32_t a, uint16_t v) { memcpy(p + a, &v, 2); }

// ---- general bootleg functions ----
int neo_boot_cx_decrypt(uint8_t *spr, uint32_t size)   // (the 0x40 byte halves of the tiles swapped)
{
	uint8_t t[0x40];
	for (uint32_t i = 0; i + 0x80 <= size; i += 0x80) {
		memcpy(t, spr + i, 0x40);
		memcpy(spr + i, spr + i + 0x40, 0x40);
		memcpy(spr + i + 0x40, t, 0x40);
	}
	return 0;
}

int neo_boot_sx_decrypt(uint8_t *fix, uint32_t size, int value)
{
	if (value == 1) {
		uint8_t t[8];
		for (uint32_t i = 0; i + 0x10 <= size; i += 0x10) {
			memcpy(t, fix + i, 8);
			memcpy(fix + i, fix + i + 8, 8);
			memcpy(fix + i + 8, t, 8);
		}
	} else if (value == 2) {
		for (uint32_t i = 0; i < size; i++)
			fix[i] = (uint8_t)BS(8, fix[i], 7, 6, 0, 4, 3, 2, 1, 5);
	}
	return 0;
}

// ---- The King of Fighters '97 Oroshi Plus 2003 ----
int neo_kof97oro_px_decode(uint8_t *rom, uint32_t size)
{
	if (size < 0x500000)
		return -1;
	uint16_t *tmp = (uint16_t *)malloc(0x500000);
	if (!tmp)
		return -1;
	const uint16_t *src = (const uint16_t *)rom;
	for (uint32_t i = 0; i < 0x500000 / 2; i++)
		tmp[i] = src[i ^ 0x7ffef];
	memcpy(rom, tmp, 0x500000);
	free(tmp);
	return 0;
}

// ---- The King of Fighters 10th Anniversary Extra Plus ----
int neo_kf10thep_px_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x800000)
		return -1;
	uint8_t *buf = (uint8_t *)calloc(1, 0x100000);
	if (!buf)
		return -1;
	memcpy(buf + 0x000000, rom + 0x060000, 0x20000);
	memcpy(buf + 0x020000, rom + 0x100000, 0x20000);
	memcpy(buf + 0x040000, rom + 0x0e0000, 0x20000);
	memcpy(buf + 0x060000, rom + 0x180000, 0x20000);
	memcpy(buf + 0x080000, rom + 0x020000, 0x20000);
	memcpy(buf + 0x0a0000, rom + 0x140000, 0x20000);
	memcpy(buf + 0x0c0000, rom + 0x0c0000, 0x20000);
	memcpy(buf + 0x0e0000, rom + 0x1a0000, 0x20000);
	memcpy(buf + 0x0002e0, rom + 0x0402e0, 0x6a);    // (banked code copied to a new place)
	memcpy(buf + 0x0f92bc, rom + 0x0492bc, 0xb9e);
	memcpy(rom, buf, 0x100000);
	free(buf);
	for (uint32_t a = 0xf92bc; a < 0xf9e58; a += 2) {   // (the JSR / JMP in the moved code)
		if (rd16(rom, a) == 0x4eb9 && rd16(rom, a + 2) == 0x0000)
			wr16(rom, a + 2, 0x000f);
		if (rd16(rom, a) == 0x4ef9 && rd16(rom, a + 2) == 0x0000)
			wr16(rom, a + 2, 0x000f);
	}
	wr16(rom, 0x00342, 0x000f);
	memmove(rom + 0x100000, rom + 0x200000, 0x600000);
	return 0;
}

// ---- The King of Fighters 10th Anniversary 2005 Unique ----
int neo_kf2k5uni_px_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x800000)
		return -1;
	uint8_t dst[0x80];
	for (uint32_t i = 0; i < 0x800000; i += 0x80) {
		for (int j = 0; j < 0x80; j += 2) {
			const uint32_t ofst = BS(8, j, 0, 3, 4, 5, 6, 1, 2, 7);
			memcpy(&dst[j], rom + i + ofst, 2);
		}
		memcpy(rom + i, dst, 0x80);
	}
	memcpy(rom, rom + 0x600000, 0x100000);
	return 0;
}
int neo_kf2k5uni_sx_decrypt(uint8_t *fix, uint32_t size)
{
	if (size < 0x20000)
		return -1;
	for (uint32_t i = 0; i < 0x20000; i++)
		fix[i] = (uint8_t)BS(8, fix[i], 4, 5, 6, 7, 0, 1, 2, 3);
	return 0;
}
int neo_kf2k5uni_mx_decrypt(uint8_t *audio, uint32_t size)
{
	if (size < 0x30000)
		return -1;
	for (uint32_t i = 0; i < 0x30000; i++)
		audio[i] = (uint8_t)BS(8, audio[i], 4, 5, 6, 7, 0, 1, 2, 3);
	return 0;
}

// ---- The King of Fighters Special Edition 2004 ----
int neo_kof2k4se_decrypt_68k(uint8_t *rom, uint32_t size)
{
	static const uint32_t sec[] = { 0x300000, 0x200000, 0x100000, 0x000000 };
	if (size < 0x500000)
		return -1;
	uint8_t *src = rom + 0x100000, *dst = (uint8_t *)malloc(0x400000);
	if (!dst)
		return -1;
	memcpy(dst, src, 0x400000);
	for (int i = 0; i < 4; ++i)
		memcpy(src + i * 0x100000, dst + sec[i], 0x100000);
	free(dst);
	return 0;
}

// ---- Lansquenet 2004 ----
int neo_lans2004_vx_decrypt(uint8_t *ym, uint32_t size)
{
	if (size < 0xa00000)
		return -1;
	for (uint32_t i = 0; i < 0xa00000; i++)
		ym[i] = (uint8_t)BS(8, ym[i], 0, 1, 5, 4, 3, 2, 6, 7);
	return 0;
}
int neo_lans2004_decrypt_68k(uint8_t *rom, uint32_t size)
{
	static const int sec[] = { 0x3, 0x8, 0x7, 0xc, 0x1, 0xa, 0x6, 0xd };
	if (size < 0x600000)
		return -1;
	uint8_t *dst = (uint8_t *)calloc(1, 0x600000);
	if (!dst)
		return -1;
	for (int i = 0; i < 8; i++)
		memcpy(dst + i * 0x20000, rom + sec[i] * 0x20000, 0x20000);
	memcpy(dst + 0x0bbb00, rom + 0x045b00, 0x001710);
	memcpy(dst + 0x02fff0, rom + 0x1a92be, 0x000010);
	memcpy(dst + 0x100000, rom + 0x200000, 0x400000);
	memcpy(rom, dst, 0x600000);
	free(dst);
	for (uint32_t a = 0xbbb00; a < 0xbe000; a += 2) {
		const uint16_t w = rd16(rom, a);
		if ((((w & 0xffbf) == 0x4eb9) || ((w & 0xffbf) == 0x43b9)) && rd16(rom, a + 2) == 0x0000) {
			wr16(rom, a + 2, 0x000b);
			wr16(rom, a + 4, (uint16_t)(rd16(rom, a + 4) + 0x6000));
		}
	}
	// (patched by the protection chip?)
	wr16(rom, 0x2d15c, 0x000b);
	wr16(rom, 0x2d15e, 0xbb00);
	wr16(rom, 0x2d1e4, 0x6002);
	wr16(rom, 0x2ea7e, 0x6002);
	wr16(rom, 0xbbcd0, 0x6002);
	wr16(rom, 0xbbdf2, 0x6002);
	wr16(rom, 0xbbe42, 0x6002);
	return 0;
}

// ---- Samurai Shodown V (bootleg) ----
int neo_samsho5b_px_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x800000)
		return -1;
	uint8_t *buf = (uint8_t *)malloc(size);
	if (!buf)
		return -1;
	memcpy(buf, rom, size);
	for (uint32_t i = 0; i < size / 2; i++) {
		uint32_t ofst = BS(8, i & 0xff, 7, 6, 5, 4, 3, 0, 1, 2);
		ofst += i & 0xfffff00;
		ofst ^= 0x060005;
		memcpy(rom + i * 2, buf + ofst * 2, 2);
	}
	memcpy(buf, rom, size);
	memcpy(rom + 0x000000, buf + 0x700000, 0x100000);
	memcpy(rom + 0x100000, buf + 0x000000, 0x700000);
	free(buf);
	return 0;
}
int neo_samsho5b_vx_decrypt(uint8_t *ym, uint32_t size)
{
	for (uint32_t i = 0; i < size; i++)
		ym[i] = (uint8_t)BS(8, ym[i], 0, 1, 5, 4, 3, 2, 6, 7);
	return 0;
}

// ---- Metal Slug 5 (bootleg) ----
int neo_mslug5b_vx_decrypt(uint8_t *ym, uint32_t size)   // (the odd bytes only)
{
	for (uint32_t i = 1; i < size; i += 2)
		ym[i] = (uint8_t)BS(8, ym[i], 3, 2, 4, 1, 5, 0, 6, 7);
	return 0;
}
int neo_mslug5b_cx_decrypt(uint8_t *spr, uint32_t size)   // (the address lines a18 / a19 swapped)
{
	if (size < 128u * 0x80000)
		return -1;
	uint8_t *t = (uint8_t *)malloc(0x80000);
	if (!t)
		return -1;
	for (uint32_t i = 1; i < 128; i += 4) {
		memcpy(t, spr + i * 0x80000, 0x80000);
		memcpy(spr + i * 0x80000, spr + (i + 1) * 0x80000, 0x80000);
		memcpy(spr + (i + 1) * 0x80000, t, 0x80000);
	}
	free(t);
	return 0;
}

// ---- The King of Gladiator ----
int neo_kog_px_decrypt(uint8_t *rom, uint32_t size)
{
	static const int sec[] = { 0x3, 0x8, 0x7, 0xc, 0x1, 0xa, 0x6, 0xd };
	if (size < 0x600000)
		return -1;
	uint8_t *dst = (uint8_t *)calloc(1, 0x600000);
	if (!dst)
		return -1;
	for (int i = 0; i < 8; i++)
		memcpy(dst + i * 0x20000, rom + sec[i] * 0x20000, 0x20000);
	memcpy(dst + 0x0007a6, rom + 0x0407a6, 0x000006);
	memcpy(dst + 0x0007c6, rom + 0x0407c6, 0x000006);
	memcpy(dst + 0x0007e6, rom + 0x0407e6, 0x000006);
	memcpy(dst + 0x090000, rom + 0x040000, 0x004000);
	memcpy(dst + 0x100000, rom + 0x200000, 0x400000);
	memcpy(rom, dst, 0x600000);
	free(dst);
	for (uint32_t a = 0x90000; a < 0x94000; a += 2) {
		const uint16_t w = rd16(rom, a);
		if (((w & 0xffbf) == 0x4eb9 || w == 0x43f9) && !rd16(rom, a + 2))
			wr16(rom, a + 2, 0x0009);
		if (w == 0x4eb8)
			wr16(rom, a, 0x6100);
	}
	static const uint32_t pa[] = {
		0x007a8, 0x007c8, 0x007e8, 0x93408, 0x9340c, 0x924ac, 0x9251c, 0x93966, 0x93974, 0x93982, 0x93990, 0x9399e,
		0x939ac, 0x939ba, 0x939c8, 0x939d4, 0x939e0, 0x939ec, 0x939f8, 0x93a04, 0x93a10, 0x93a1c, 0x93a28, 0x93a34,
		0x93a40, 0x93a4c, 0x93a58, 0x93a66, 0x93a72 };
	static const uint16_t pv[] = {
		0x0009, 0x0009, 0x0009, 0xf168, 0xfb7a, 0x0009, 0x0009, 0xffda, 0xffcc, 0xffbe, 0xffb0, 0xffa2,
		0xff94, 0xff86, 0xff78, 0xfa5c, 0xfa50, 0xfa44, 0xfa38, 0xfa2c, 0xfa20, 0xfa14, 0xfa08, 0xf9fc,
		0xf9f0, 0xfd14, 0xfd08, 0xf9ca, 0xf9be };
	for (unsigned i = 0; i < sizeof(pa) / sizeof(pa[0]); i++)
		wr16(rom, pa[i], pv[i]);
	return 0;
}

// ---- SNK vs. Capcom SVC Chaos (bootleg) ----
int neo_svcboot_px_decrypt(uint8_t *rom, uint32_t size)
{
	static const uint8_t sec[] = { 0x06, 0x07, 0x01, 0x02, 0x03, 0x04, 0x05, 0x00 };
	if (size < 0x100000 || size > 0x800000)
		return -1;
	uint8_t *dst = (uint8_t *)calloc(1, size);
	if (!dst)
		return -1;
	for (uint32_t i = 0; i < size / 0x100000; i++)
		memcpy(dst + i * 0x100000, rom + sec[i] * 0x100000, 0x100000);
	uint8_t t[256];
	for (int k = 0; k < 256; k++)
		t[k] = (uint8_t)BS(8, k, 7, 6, 1, 0, 3, 2, 5, 4);
	for (uint32_t i = 0; i < size / 2; i++) {
		const uint32_t ofst = t[i & 0xff] + (i & 0xffff00);
		memcpy(rom + i * 2, dst + ofst * 2, 2);
	}
	free(dst);
	return 0;
}
int neo_svcboot_cx_decrypt(uint8_t *spr, uint32_t size)   // (in blocks of 256 tiles: the swap stays inside one)
{
	static const uint8_t idx_tbl[0x10] = { 0, 1, 0, 1, 2, 3, 2, 3, 3, 4, 3, 4, 4, 5, 4, 5 };
	static const uint8_t bitswap4_tbl[6][4] = {
		{ 3, 0, 1, 2 }, { 2, 3, 0, 1 }, { 1, 2, 3, 0 }, { 0, 1, 2, 3 }, { 3, 2, 1, 0 }, { 3, 0, 2, 1 } };
	uint8_t *dst = (uint8_t *)malloc(0x80 * 256);
	if (!dst)
		return -1;
	const uint32_t tiles = size / 0x80;
	for (uint32_t blk = 0; blk < tiles; blk += 256) {
		const uint32_t nt = tiles - blk < 256 ? tiles - blk : 256;
		memcpy(dst, spr + blk * 0x80, nt * 0x80);
		const int idx = idx_tbl[(blk & 0xf00) >> 8];
		const uint8_t *b = bitswap4_tbl[idx];
		for (uint32_t k = 0; k < nt; k++) {
			const uint32_t ofst = BS(8, k, 7, 6, 5, 4, b[3], b[2], b[1], b[0]);
			if (ofst < nt)
				memcpy(spr + (blk + k) * 0x80, dst + ofst * 0x80, 0x80);
		}
	}
	free(dst);
	return 0;
}

// ---- SNK vs. Capcom SVC Chaos Plus (bootleg set 1) ----
int neo_svcplus_px_decrypt(uint8_t *rom, uint32_t size)
{
	static const int sec[] = { 0x00, 0x03, 0x02, 0x05, 0x04, 0x01 };
	static const int b[] = { 0x17, 0x16, 0x15, 0x14, 0x13, 0x00, 0x01, 0x02, 0x0f, 0x0e, 0x0d, 0x0c, 0x0b, 0x0a, 0x09,
	                         0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x10, 0x11, 0x12 };
	if (size < 0x600000)
		return -1;
	uint8_t *dst = (uint8_t *)malloc(size);
	bs_tab *t = bs_tab_new(24, b);
	if (!dst || !t) {
		free(dst);
		free(t);
		return -1;
	}
	memcpy(dst, rom, size);
	for (uint32_t i = 0; i < size / 2; i++) {
		uint32_t ofst = bs_tab_get(t, i & 0xfffff);
		ofst ^= 0x0f0007;
		ofst += i & 0xff00000;
		memcpy(rom + i * 2, dst + ofst * 2, 2);
	}
	memcpy(dst, rom, size);
	for (int i = 0; i < 6; i++)
		memcpy(rom + i * 0x100000, dst + sec[i] * 0x100000, 0x100000);
	free(dst);
	free(t);
	return 0;
}
int neo_svcplus_px_hack(uint8_t *rom, uint32_t size)   // (patched by the protection chip?)
{
	if (size < 0x100000)
		return -1;
	wr16(rom, 0x0f8016, 0x33c1);
	return 0;
}

// ---- SNK vs. Capcom SVC Chaos Plus (bootleg set 2) ----
int neo_svcplusa_px_decrypt(uint8_t *rom, uint32_t size)
{
	static const int sec[] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x00 };
	if (size < 0x600000)
		return -1;
	uint8_t *dst = (uint8_t *)malloc(size);
	if (!dst)
		return -1;
	memcpy(dst, rom, size);
	for (int i = 0; i < 6; i++)
		memcpy(rom + i * 0x100000, dst + sec[i] * 0x100000, 0x100000);
	free(dst);
	return 0;
}

// ---- SNK vs. Capcom SVC Chaos Super Plus ----
int neo_svcsplus_px_decrypt(uint8_t *rom, uint32_t size)
{
	static const int sec[] = { 0x06, 0x07, 0x01, 0x02, 0x03, 0x04, 0x05, 0x00 };
	static const int b[] = { 0x0f, 0x00, 0x08, 0x09, 0x0b, 0x0a, 0x0c, 0x0d, 0x04, 0x03, 0x01, 0x07, 0x06, 0x02, 0x05,
	                         0x0e };
	if (size < 0x100000 || size > 0x800000)
		return -1;
	uint8_t *dst = (uint8_t *)malloc(size);
	bs_tab *t = bs_tab_new(16, b);
	if (!dst || !t) {
		free(dst);
		free(t);
		return -1;
	}
	memcpy(dst, rom, size);
	for (uint32_t i = 0; i < size / 2; i++) {
		uint32_t ofst = bs_tab_get(t, i & 0x007fff);
		ofst += i & 0x078000;
		ofst += (uint32_t)sec[(i & 0xf80000) >> 19] << 19;
		memcpy(rom + i * 2, dst + ofst * 2, 2);
	}
	free(dst);
	free(t);
	return 0;
}
int neo_svcsplus_px_hack(uint8_t *rom, uint32_t size)   // (patched by the protection chip?)
{
	if (size < 0x10000)
		return -1;
	wr16(rom, 0x9e90, 0x000f);
	wr16(rom, 0x9e92, 0xc9c0);
	wr16(rom, 0xa10c, 0x4eb9);
	wr16(rom, 0xa10e, 0x000e);
	wr16(rom, 0xa110, 0x9750);
	return 0;
}

// ---- The King of Fighters 2002 (bootleg) ----
int neo_kof2002b_gfx_decrypt(uint8_t *src, uint32_t size)
{
	static const uint8_t t[8][6] = {
		{ 0, 8, 7, 6, 2, 1 }, { 1, 0, 8, 7, 6, 2 }, { 2, 1, 0, 8, 7, 6 }, { 6, 2, 1, 0, 8, 7 },
		{ 7, 6, 2, 1, 0, 8 }, { 0, 1, 2, 6, 7, 8 }, { 2, 1, 0, 6, 7, 8 }, { 8, 0, 7, 6, 2, 1 } };
	uint8_t *dst = (uint8_t *)malloc(0x10000);
	if (!dst)
		return -1;
	uint16_t ofs[0x200];
	for (int j = 0; j < 0x200; j++) {
		const int n = (j & 0x38) >> 3;
		ofs[j] = (uint16_t)BS(16, j, 15, 14, 13, 12, 11, 10, 9, t[n][0], t[n][1], t[n][2], 5, 4, 3, t[n][3], t[n][4],
		                      t[n][5]);
	}
	for (uint32_t i = 0; i + 0x10000 <= size; i += 0x10000) {
		memcpy(dst, src + i, 0x10000);
		for (int j = 0; j < 0x200; j++)
			memcpy(src + i + ofs[j] * 128u, dst + j * 128, 128);
	}
	free(dst);
	return 0;
}

// ---- The King of Fighters 2002 Magic Plus ----
int neo_kf2k2mp_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x800000)
		return -1;
	uint8_t dst[0x80];
	memmove(rom, rom + 0x300000, 0x500000);
	for (uint32_t i = 0; i < 0x800000; i += 0x80) {
		for (int j = 0; j < 0x80 / 2; j++) {
			const uint32_t ofst = BS(8, j, 6, 7, 2, 3, 4, 5, 0, 1);
			memcpy(dst + j * 2, rom + i + ofst * 2, 2);
		}
		memcpy(rom + i, dst, 0x80);
	}
	return 0;
}

// ---- The King of Fighters 2002 Magic Plus II ----
int neo_kf2k2mp2_px_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x600000)
		return -1;
	uint8_t *dst = (uint8_t *)malloc(0x600000);
	if (!dst)
		return -1;
	memcpy(dst + 0x000000, rom + 0x1c0000, 0x040000);
	memcpy(dst + 0x040000, rom + 0x140000, 0x080000);
	memcpy(dst + 0x0c0000, rom + 0x100000, 0x040000);
	memcpy(dst + 0x100000, rom + 0x200000, 0x400000);
	memcpy(rom, dst, 0x600000);
	free(dst);
	return 0;
}

// ---- The King of Fighters 10th Anniversary ----
int neo_kof10th_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x900000)
		return -1;
	uint8_t *dst = (uint8_t *)malloc(0x900000);
	if (!dst)
		return -1;
	memcpy(dst + 0x000000, rom + 0x700000, 0x100000);
	memcpy(dst + 0x100000, rom + 0x000000, 0x800000);
	uint16_t lo[0x800];   // (the bits above 10 stay)
	for (uint32_t i = 0; i < 0x800; i++)
		lo[i] = (uint16_t)BS(11, i, 2, 9, 8, 7, 1, 5, 4, 3, 10, 6, 0);
	for (uint32_t i = 0; i < 0x900000; i++)
		rom[(i & ~0x7ffu) | lo[i & 0x7ff]] = dst[i];
	free(dst);
	// (the Altera protection chip's patches over the P ROM)
	wr16(rom, 0x0124, 0x000d);   // (the XOR for the RAM moves, the soft DIPs and the USA region)
	wr16(rom, 0x0126, 0xf7a8);
	wr16(rom, 0x8bf4, 0x4ef9);   // (the code that changes the S data)
	wr16(rom, 0x8bf6, 0x000d);
	wr16(rom, 0x8bf8, 0xf980);
	return 0;
}

// ---- The King of Fighters 2003 bootlegs (prot_kof2k3bl.cpp) ----
int neo_kf2k3pl_px_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x700000)
		return -1;
	uint16_t *tmp = (uint16_t *)malloc(0x100000);
	if (!tmp)
		return -1;
	// bitswap<24>(j, 23 .. 19, 0, 1, .. 18): the 19 low bits reversed (in two halves)
	uint32_t rlo[0x400], rhi[0x200];
	for (uint32_t v = 0; v < 0x400; v++) {
		uint32_t r = 0;
		for (int k = 0; k < 10; k++)
			r |= (uint32_t)BIT(v, k) << (18 - k);
		rlo[v] = r;
	}
	for (uint32_t v = 0; v < 0x200; v++) {
		uint32_t r = 0;
		for (int k = 0; k < 9; k++)
			r |= (uint32_t)BIT(v, k) << (8 - k);
		rhi[v] = r;
	}
	uint16_t *rom16 = (uint16_t *)rom;
	for (uint32_t i = 0; i < 0x700000 / 2; i += 0x100000 / 2) {
		memcpy(tmp, &rom16[i], 0x100000);
		for (uint32_t j = 0; j < 0x100000 / 2; j++)
			rom16[i + j] = tmp[rlo[j & 0x3ff] | rhi[(j >> 10) & 0x1ff]];
	}
	free(tmp);
	wr16(rom, 0xf38ac, 0x4e75);   // (patched by the Altera protection chip)
	return 0;
}
int neo_kf2k3upl_px_decrypt(uint8_t *rom, uint32_t size)
{
	if (size < 0x800000)
		return -1;
	memmove(rom + 0x100000, rom, 0x600000);
	memmove(rom, rom + 0x700000, 0x100000);
	uint8_t *dst = rom + 0xfe000;
	const uint8_t *buf = rom + 0xd0610;
	for (uint32_t i = 0; i < 0x2000 / 2; i++) {
		const uint32_t ofst = (i & 0xff00) + BS(8, i & 0xff, 7, 6, 0, 4, 3, 2, 1, 5);
		memcpy(dst + i * 2, buf + ofst * 2, 2);
	}
	return 0;
}
int neo_kf2k3bl_w(uint16_t *ram, int offset, uint16_t data, uint16_t mask, int plus, uint16_t *overlay,
                  uint32_t *bank_base)
{
	ram[offset] = (uint16_t)((ram[offset] & ~mask) | (data & mask));
	if (offset != 0x1ff0 / 2 && offset != 0x1ff2 / 2)
		return 0;
	// (MAME's cr[BYTE_XOR_LE(0x1ff0 .. 0x1ff3)]: the bytes of the host-order words 0xff8, 0xff9 in host memory order,
	// the low byte first: the 68000's odd byte)
	uint8_t b0 = (uint8_t)ram[0xff8], b1 = (uint8_t)(ram[0xff8] >> 8), b2 = (uint8_t)ram[0xff9],
	        b3 = (uint8_t)(ram[0xff9] >> 8);
	const uint8_t prt = b2;
	if (!plus) {   // kof2003_w
		*bank_base = 0x100000 + ((uint32_t)b3 << 16 | (uint32_t)b2 << 8 | b1);
		b0 = 0xa0;
		b1 &= 0xfe;
		b3 &= 0x7f;
	} else {       // kof2003p_w
		*bank_base = 0x100000 + ((uint32_t)b3 << 16 | (uint32_t)b2 << 8 | b0);
		b0 &= 0xfe;
		b3 &= 0x7f;
	}
	ram[0xff8] = (uint16_t)(b1 << 8 | b0);
	ram[0xff9] = (uint16_t)(b3 << 8 | b2);
	*overlay = (uint16_t)((prt & 0x00ff) | (*overlay & 0xff00));
	return 1;
}

// ---- Crouching Tiger Hidden Dragon 2003 (prot_cthd.cpp: descrambling from Razoola) ----
static int cthd_fix_do(uint8_t *spr, uint32_t size, int start, int end, int bit3shift, int bit2shift, int bit1shift,
                       int bit0shift)
{
	const int tilesize = 128;
	uint8_t rom[16 * 128];
	if ((uint32_t)end * tilesize > size)
		return -1;
	uint8_t *realrom = spr + (uint32_t)start * tilesize;
	for (int i = 0; i < (end - start) / 16; i++) {
		for (int j = 0; j < 16; j++) {
			const int offset = (BIT(j, 0) << bit0shift) + (BIT(j, 1) << bit1shift) + (BIT(j, 2) << bit2shift) +
			                   (BIT(j, 3) << bit3shift);
			memcpy(&rom[j * tilesize], realrom + offset * tilesize, tilesize);
		}
		memcpy(realrom, rom, tilesize * 16);
		realrom += 16 * tilesize;
	}
	return 0;
}
static int cthd_gfx_address_fix(uint8_t *spr, uint32_t size, int start, int end)
{
	int rc = 0;
	rc |= cthd_fix_do(spr, size, start + 512 * 0, end + 512 * 0, 0, 3, 2, 1);
	rc |= cthd_fix_do(spr, size, start + 512 * 1, end + 512 * 1, 1, 0, 3, 2);
	rc |= cthd_fix_do(spr, size, start + 512 * 2, end + 512 * 2, 2, 1, 0, 3);
	// (not 3 and 4)
	rc |= cthd_fix_do(spr, size, start + 512 * 5, end + 512 * 5, 0, 1, 2, 3);
	rc |= cthd_fix_do(spr, size, start + 512 * 6, end + 512 * 6, 0, 1, 2, 3);
	rc |= cthd_fix_do(spr, size, start + 512 * 7, end + 512 * 7, 0, 2, 3, 1);
	return rc;
}
static int cthd2003_c(uint8_t *spr, uint32_t size)
{
	static const int from[6] = { 0, 200, 400, 600, 800, 1000 }, to[6] = { 192, 392, 592, 792, 992, 1016 };
	int rc = 0;
	for (int k = 0; k < 6; k++)
		for (int i = from[k]; i <= to[k]; i += 8)
			rc |= cthd_gfx_address_fix(spr, size, i * 512, i * 512 + 512);
	return rc;
}
static void cthd_quarters(uint8_t *romdata, uint8_t *tmp)   // (the 2nd and 3rd 32 KB of 128 KB swapped)
{
	memcpy(tmp + 8 * 0 * 128, romdata + 8 * 0 * 128, 8 * 32 * 128);
	memcpy(tmp + 8 * 32 * 128, romdata + 8 * 64 * 128, 8 * 32 * 128);
	memcpy(tmp + 8 * 64 * 128, romdata + 8 * 32 * 128, 8 * 32 * 128);
	memcpy(tmp + 8 * 96 * 128, romdata + 8 * 96 * 128, 8 * 32 * 128);
	memcpy(romdata, tmp, 8 * 128 * 128);
}
static int cthd_audio(uint8_t *audio, uint32_t audio_size, uint8_t *tmp)
{
	if (audio_size < 0x30000)
		return -1;
	uint8_t *romdata = audio + 0x10000;
	cthd_quarters(romdata, tmp);
	memcpy(romdata - 0x10000, romdata, 0x10000);
	return 0;
}
int neo_cthd2003_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size, uint8_t *fix,
                         uint32_t fix_size)
{
	if (fix_size < 8 * 128 * 128)
		return -1;
	uint8_t *tmp = (uint8_t *)malloc(8 * 128 * 128);
	if (!tmp)
		return -1;
	cthd_quarters(fix, tmp);
	int rc = cthd_audio(audio, audio_size, tmp);
	free(tmp);
	return rc | cthd2003_c(spr, spr_size);
}
static void ct2k3sp_sx_decrypt(uint8_t *rom, uint32_t size, uint8_t *buf)
{
	memcpy(buf, rom, size);
	for (uint32_t i = 0; i < size; i++) {
		uint32_t ofst = BS(24, i & 0x1ffff, 23, 22, 21, 20, 19, 18, 17, 3, 0, 1, 4, 2, 13, 14, 16, 15, 5, 6, 11, 10, 9,
		                   8, 7, 12);
		ofst += (i >> 17) << 17;
		rom[i] = buf[ofst];
	}
	memcpy(buf, rom, size);
	memcpy(rom + 0x08000, buf + 0x10000, 0x8000);
	memcpy(rom + 0x10000, buf + 0x08000, 0x8000);
	memcpy(rom + 0x28000, buf + 0x30000, 0x8000);
	memcpy(rom + 0x30000, buf + 0x28000, 0x8000);
}
int neo_ct2k3sp_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size, uint8_t *fix,
                        uint32_t fix_size)
{
	if (fix_size < 0x38000 || (fix_size & 0x1ffff))
		return -1;
	uint8_t *tmp = (uint8_t *)malloc(fix_size > 8 * 128 * 128 ? fix_size : 8 * 128 * 128);
	if (!tmp)
		return -1;
	int rc = cthd_audio(audio, audio_size, tmp);
	ct2k3sp_sx_decrypt(fix, fix_size, tmp);
	free(tmp);
	return rc | cthd2003_c(spr, spr_size);
}
int neo_ct2k3sa_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size)
{
	uint8_t *tmp = (uint8_t *)malloc(8 * 128 * 128);
	if (!tmp)
		return -1;
	int rc = cthd_audio(audio, audio_size, tmp);
	free(tmp);
	return rc | cthd2003_c(spr, spr_size);
}
int neo_cthd2003_patch(uint8_t *rom, uint32_t size)   // (patches from Razoola)
{
	if (size < 0x200000)
		return -1;
	// (the garbage on the S1 layer over everything)
	wr16(rom, 0xf415a, 0x4ef9);
	wr16(rom, 0xf415c, 0x000f);
	wr16(rom, 0xf415e, 0x4cf2);
	// (the corruption in the attract mode before the title screen)
	for (uint32_t a = 0x1ae290; a < 0x1ae8d0; a += 2)
		wr16(rom, a, 0x0000);
	// (the title page)
	for (uint32_t a = 0x1f8ef0; a < 0x1fa1f0; a += 4) {
		wr16(rom, a, (uint16_t)(rd16(rom, a) - 0x7000));
		wr16(rom, a + 2, (uint16_t)(rd16(rom, a + 2) - 0x0010));
	}
	// (the green dots on the title page)
	for (uint32_t a = 0xac500; a < 0xac520; a += 2)
		wr16(rom, a, 0xffff);
	// (the blanks as the screen changes at a level's end)
	wr16(rom, 0x991d0, 0xdd03);
	wr16(rom, 0x99306, 0xdd03);
	wr16(rom, 0x99354, 0xdd03);
	wr16(rom, 0x9943e, 0xdd03);
	return 0;
}
uint32_t neo_cthd2003_bank_base(uint16_t sel)
{
	static const int cthd2003_banks[8] = { 1, 0, 1, 0, 1, 0, 3, 2 };
	return (uint32_t)(cthd2003_banks[sel & 7] + 1) * 0x100000;
}

// ---- Matrimelee (bootleg) ----
static uint32_t matrimbl_z80(uint32_t i) { return i ^ (BS(8, i & 0x3, 4, 3, 1, 2, 0, 7, 6, 5) << 8); }
int neo_matrimbl_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size)
{
	if (audio_size < 0x30000)
		return -1;
	uint8_t *rom = audio + 0x10000, *buf = (uint8_t *)malloc(0x20000);
	if (!buf)
		return -1;
	memcpy(buf, rom, 0x20000);
	for (uint32_t i = 0; i < 0x20000; i++) {
		uint32_t j;
		if (i & 0x10000) {
			if (i & 0x800) {
				j = matrimbl_z80(i);
				j ^= 0x10000;
			} else
				j = matrimbl_z80(i ^ 0x01);
		} else {
			if (i & 0x800) {
				j = matrimbl_z80(i ^ 0x01);
				j ^= 0x10000;
			} else
				j = matrimbl_z80(i);
		}
		rom[j] = buf[i];
	}
	free(buf);
	memcpy(rom - 0x10000, rom, 0x10000);
	return cthd2003_c(spr, spr_size);
}

// ---- Super Bubble Pop (sbp.cpp) ----
int neo_sbp_patch(uint8_t *rom, uint32_t size)
{
	if (size < 0x40000)
		return -1;
	// (the game clears the text overlay used in game right after writing it)
	wr16(rom, 0x2a6f8, 0x4e71);
	wr16(rom, 0x2a6fa, 0x4e71);
	wr16(rom, 0x2a6fc, 0x4e71);
	wr16(rom, 0x3ff2c, 0x7001);   // (the joystick inputs: rom[0x3ff2d / 2])
	return 0;
}
uint16_t neo_sbp_lowrom(const uint8_t *rom, uint32_t a)
{
	const uint16_t origdata = rd16(rom, a & ~1u);
	if ((a & ~1u) == 0xd5e)   // (the data in the ROM as it is)
		return origdata;
	return (uint16_t)((origdata & 0xf0f0) >> 4 | (origdata & 0x0f0f) << 4);
}
