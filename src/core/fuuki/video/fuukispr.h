/*  Fuuki sprite hardware (FG-2, FG-3) and the 16x16x8 tile decode both boards use. Ported from MAME
    src/mame/fuuki/fuukispr.cpp, fuukifg2.cpp, fuukifg3.cpp (BSD-3-Clause, copyright-holders: Luca Elia, David Haywood,
    Paul Priest).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_FUUKISPR_H
#define RBX_FUUKISPR_H

#include <stdint.h>

typedef struct {
	const uint8_t *gfx;   // 16x16x4 packed msb, 128 bytes a tile
	uint32_t ntiles;
	uint16_t colbase;     // the palette's sprite base
	int banked;           // FG-3: tile banks from tilebank (spr_tile_cb)
	uint32_t tilebank;    // (the buffered bank register)
} fuukispr_t;

// draw_sprites with the colpri callback both boards use, lines [y0, y1) of a w-wide screen: bitmap bm (pitch in
// pixels) and its priority map pri (w a line; tile layers 1, 2, 4; becomes 0x1f where a sprite is drawn)
void fuukispr_draw(const fuukispr_t *c, const uint16_t *spriteram, uint16_t *bm, int pitch, uint8_t *pri, int w,
                   int y0, int y1);

// layout_16x16x8 to one byte a pixel (256 a tile), in place
void fuuki_decode_16x16x8(uint8_t *g, uint32_t size);

#endif
