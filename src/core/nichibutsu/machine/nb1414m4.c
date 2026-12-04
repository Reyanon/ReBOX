/*  Nichibutsu NB1414M4 "text MCU" simulation. Ported from MAME src/mame/nichibutsu/nb1414m4.cpp (LGPL-2.1+,
    copyright-holders: Angelo Salese; used here under the GPL as the LGPL allows).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "nb1414m4.h"

// the call's context (one exec at a time)
static const uint8_t *s_data;
static uint32_t s_size, s_mask, s_frame;
static nb1414m4_t *s;

static uint8_t nbd(uint32_t a) { return a < s_size ? s_data[a] : 0; }
static uint16_t nb_addr(uint32_t a) { return (uint16_t)(((nbd(a) << 8) | nbd(a + 1)) & 0x3fff); }

static void nb_dma(uint16_t src, uint16_t dst, uint16_t size, uint8_t condition, uint8_t *vram)
{
	for (int i = 0; i < size; i++) {
		if (i + dst < 18)   // (avoid param overwrite)
			continue;
		vram[(i + dst) & s_mask] = condition ? nbd((uint32_t)(i + src)) : 0x20;
		vram[(i + dst + 0x400) & s_mask] = condition ? nbd((uint32_t)(i + size + src)) : nbd(0x13);
	}
}

static void nb_fill(uint16_t dst, uint8_t tile, uint8_t pal, uint8_t *vram)
{
	for (int i = 0; i < 0x400; i++) {
		if (i + dst < 18)
			continue;
		vram[(i + dst) & s_mask] = tile;
		vram[(i + dst + 0x400) & s_mask] = pal;
	}
}

static void nb_insert_coin_msg(uint8_t *vram)
{
	if (s->in_game)
		return;
	const int credit_count = vram[0xf];
	const uint8_t fl_cond = s_frame & 0x10;   // (insert coin flickering)
	if (credit_count == 0)
		nb_dma(0x0003, nb_addr(0x01), 0x10, fl_cond, vram);
	else
		nb_dma(0x004b, nb_addr(0x49), 0x18, 1, vram);
}

static void nb_credit_msg(uint8_t *vram)
{
	const int credit_count = vram[0xf];
	const uint8_t fl_cond = s_frame & 0x10;
	nb_dma(0x0025, nb_addr(0x23), 0x10, 1, vram);   // credit
	const uint16_t dst = nb_addr(0x45);              // credit num
	vram[dst & s_mask] = (credit_count & 0xf0) ? (uint8_t)(((credit_count & 0xf0) >> 4) + 0x30) : 0x20;
	vram[(dst + 0x400) & s_mask] = nbd(0x47);
	vram[(dst + 1) & s_mask] = (uint8_t)((credit_count & 0x0f) + 0x30);
	vram[(dst + 0x401) & s_mask] = nbd(0x48);
	if (s->in_game)
		return;
	if (credit_count == 1)   // ONE PLAYER ONLY
		nb_dma(0x007d, nb_addr(0x7b), 0x18, fl_cond, vram);
	else if (credit_count > 1)   // ONE OR TWO PLAYERS
		nb_dma(0x00af, nb_addr(0xad), 0x18, fl_cond, vram);
}

static void nb_kozure_score_msg(uint16_t dst, uint8_t src_base, uint8_t *vram)
{
	uint8_t first_digit = 0;
	for (int i = 0; i < 6; i++) {
		const uint8_t res = (uint8_t)((vram[(i / 2) + 5 + src_base * 3] >> (!(i & 1) * 4)) & 0xf);
		if (first_digit || res) {
			vram[(i + dst) & s_mask] = (uint8_t)(res + 0x30);
			first_digit = 1;
		} else
			vram[(i + dst) & s_mask] = 0x20;
		vram[(i + dst + 0x400) & s_mask] = nbd((uint32_t)(0x10f + src_base * 0x1c + i));
	}
	vram[(6 + dst) & s_mask] = vram[(5 + dst) & s_mask] == 0x20 ? 0x20 : 0x30;
	vram[(6 + dst + 0x400) & s_mask] = nbd((uint32_t)(0x10f + src_base * 0x1c + 6));
	vram[(7 + dst) & s_mask] = 0x30;
	vram[(7 + dst + 0x400) & s_mask] = nbd((uint32_t)(0x10f + src_base * 0x1c + 7));
}

static void nb_0200(uint16_t cmd, uint8_t *vram)
{
	s->in_game = (cmd & 0x80) != 0;
	if (s->prev_cmd == cmd && s_frame - s->prev_frame <= 1)   // (the same command again within a frame: ignored)
		return;
	const uint16_t dst = nb_addr(0x330 + (uint32_t)(cmd & 0xf) * 2);
	if (dst & 0x7ff)   // fill
		nb_fill(0x0000, nbd(dst), nbd((uint32_t)dst + 1), vram);
	else   // src -> dst
		nb_dma(dst, 0x0000, 0x400, 1, vram);
	s->prev_cmd = cmd;
	s->prev_frame = s_frame;
}

static void nb_0600(uint8_t is2p, uint8_t *vram)
{
	uint16_t dst = nb_addr(0x1f5);
	vram[dst & s_mask] = (uint8_t)((vram[7] & 0x7) + 0x30);
	nb_dma((uint16_t)(0x1fa + ((vram[7] & 0x30) >> 4) * 0x18), nb_addr(0x1f8), 12, 1, vram);
	nb_dma((uint16_t)(0x264 + ((vram[7] & 0x80) >> 7) * 0x18), nb_addr(0x262), 12, 1, vram);
	nb_dma((uint16_t)(0x296 + ((vram[7] & 0x40) >> 6) * 0x18), nb_addr(0x294), 12, 1, vram);
	vram[nb_addr(0x2c6) & s_mask] = (uint8_t)(((vram[0xf] & 0xf0) >> 4) + 0x30);
	vram[nb_addr(0x2c9) & s_mask] = (uint8_t)((vram[0xf] & 0x0f) + 0x30);
	vram[nb_addr(0x2cc) & s_mask] = (uint8_t)(((vram[0x10] & 0xf0) >> 4) + 0x30);
	vram[nb_addr(0x2cf) & s_mask] = (uint8_t)((vram[0x10] & 0x0f) + 0x30);
	dst = nb_addr(0x2d2);
	vram[dst & s_mask] = (uint8_t)(((vram[0x11] & 0xf0) >> 4) + 0x30);
	vram[(dst + 1) & s_mask] = (uint8_t)((vram[0x11] & 0x0f) + 0x30);
	nb_dma((uint16_t)(0x2d8 + is2p * 0x18), nb_addr(0x2d6), 12, 1, vram);   // 1p / 2p string
	dst = nb_addr(0x308);
	for (int i = 0; i < 5; i++)   // system inputs
		nb_dma((uint16_t)(0x310 + ((vram[0x04] >> (4 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
	dst = nb_addr(0x30a);
	for (int i = 0; i < 7; i++)   // 1p / 2p inputs
		nb_dma((uint16_t)(0x310 + ((vram[0x02 + is2p] >> (6 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
	dst = nb_addr(0x30c);
	for (int i = 0; i < 8; i++)   // dips
		nb_dma((uint16_t)(0x310 + ((vram[0x05] >> (7 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
	dst = nb_addr(0x30e);
	for (int i = 0; i < 8; i++)
		nb_dma((uint16_t)(0x310 + ((vram[0x06] >> (7 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
}

static void nb_0e00(uint16_t cmd, uint8_t *vram)
{
	nb_dma(0x00e1, nb_addr(0xdf), 8, 1, vram);                 // hi-score
	nb_dma(0x00fd, nb_addr(0xfb), 8, !(cmd & 1), vram);        // 1p-msg
	nb_kozure_score_msg(nb_addr(0x10d), 0, vram);              // 1p score
	if (cmd & 0x80) {
		nb_dma(0x0119, nb_addr(0x117), 8, !(cmd & 2), vram);   // 2p-msg
		nb_kozure_score_msg(nb_addr(0x129), 1, vram);          // 2p score
	}
	if (!(cmd & 0x04)) {
		nb_dma(0x0135, nb_addr(0x133), 0x10, 1, vram);         // game over
		nb_insert_coin_msg(vram);
		if (!(cmd & 0x18))
			nb_credit_msg(vram);
	}
}

void nb1414m4_reset(nb1414m4_t *st)
{
	st->prev_cmd = 0xffff;
	st->prev_frame = 0;
	st->in_game = 0;
}

void nb1414m4_exec(nb1414m4_t *st, uint16_t cmd, uint8_t *vram, uint32_t vmask, const uint8_t *rom, uint32_t rom_size,
                   uint32_t frame, uint16_t *scrollx, uint16_t *scrolly)
{
	s = st;
	s_data = rom;
	s_size = rom ? rom_size : 0;
	s_mask = vmask;
	s_frame = frame;
	*scrollx = (uint16_t)(vram[0x0d] | vram[0x0e] << 8);   // (the fg scroll latched)
	*scrolly = (uint16_t)(vram[0x0b] | vram[0x0c] << 8);
	switch (cmd & 0xff00) {
	case 0x0000: nb_insert_coin_msg(vram); nb_credit_msg(vram); break;   // title / continue screens
	case 0x0200: nb_0200(cmd & 0x87, vram); break;                       // direct DMA / fill
	case 0x0600: nb_0600(cmd & 1, vram); break;                          // service mode
	case 0x0e00: nb_0e00(cmd & 0xff, vram); break;                       // gameplay
	default: break;   // (0x8000 Ninja Emaki attract mode, 0xff00 its POST)
	}
}
