/*  Jaleco Mega System 1 tilemap chip (GS90015-02 / GS-9000406 pair), shared by the Mega System 1 and the driving games
    boards. Ported from MAME 0.289 src/mame/jaleco/ms1_tmap.cpp (BSD-3-Clause, copyright-holders: Luca Elia, AJR).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_MS1_TMAP_H
#define RBX_MS1_TMAP_H

#include <stdint.h>

typedef struct {
	const uint8_t *gfx;     // 8x8x4 packed tiles (32 bytes each, high nibble first)
	uint32_t n;             // tiles
	uint16_t colorbase;     // pen of colour 0
	uint8_t color_bits;     // bits of the colour code at the top of the tile word (MAME bits_per_color_code: 4 or 5)
	uint8_t f8;             // 8x8 tile code factor (MAME 8x8_scroll_factor: 1, soldam's layer 1: 4)
} ms1_tmap_t;

// one screen line y (0..255, MAME coordinates) of a layer, 256 pixels: the pen, or 0x8000 | pen for the transparent
// pen 15. ram: the layer's scroll RAM (0x2000 words used); flag: its scroll flag register (bit 4: 8x8 tiles, bits 0-1
// the size); flip: the whole screen flipped (MAME set_flip, around the 256 x 256 area)
void ms1_tmap_line(const ms1_tmap_t *t, const uint16_t *ram, int scrollx, int scrolly, int flag, int flip, int y,
                   uint16_t *d);
// the same line drawn over d: its opaque pixels only (pen 15 leaves d as it is)
void ms1_tmap_draw(const ms1_tmap_t *t, const uint16_t *ram, int scrollx, int scrolly, int flag, int flip, int y,
                   uint16_t *d);

#endif
