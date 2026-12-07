/*  Kaneko PANDORA sprite generator (Gals Panic, Sand Scorpion). Ported from MAME 0.289 src/mame/kaneko/kan_pand.cpp
    (BSD-3-Clause, copyright-holders: David Haywood). Air Buster keeps its own copy (its save state layout).
    0x1000 bytes of sprite RAM; at vblank (kan_pand_eof) the sprites are drawn into the other of two 256x256 frame
    buffers (cleared first unless the game says not to), which the screen shows (pen 0 transparent) until the next one.
    Sprites: 16x16x4 elements, pen = colour_base + colour * 16 + pixel.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_KAN_PAND_H
#define RBX_KAN_PAND_H

#include "../../video/gfxlayout.h"

#include <stdint.h>

typedef struct {   // (saved as a block)
	uint8_t spriteram[0x1000];
	uint8_t buffer, clear_bitmap, flip, pad_;
	uint16_t bg_pen;
} kan_pand_state;

typedef struct {
	kan_pand_state st;
	uint16_t *bm;          // (two 256x256 frame buffers, calloc'd by kan_pand_init)
	const rbx_gfx *gfx;
	int color_base, xoffset, yoffset;
} kan_pand;

int kan_pand_init(kan_pand *p, const rbx_gfx *gfx, int color_base, int xoffset, int yoffset);   // 0 = ok
void kan_pand_exit(kan_pand *p);
void kan_pand_reset(kan_pand *p);   // (device_reset: the sprite RAM cleared, clear_bitmap set)
void kan_pand_eof(kan_pand *p);
static inline const uint16_t *kan_pand_frame(const kan_pand *p) { return p->bm + (uint32_t)p->st.buffer * 256 * 256; }
// spriteram_lsb_r / _w (16-bit CPUs: one byte per word, the same byte on both halves)
static inline uint16_t kan_pand_lsb_r(const kan_pand *p, uint32_t offset)
{
	const uint8_t v = p->st.spriteram[offset & 0xfff];
	return (uint16_t)(v | v << 8);
}
static inline void kan_pand_lsb_w(kan_pand *p, uint32_t offset, uint16_t data, uint16_t mask)
{
	if (mask & 0xff00)
		p->st.spriteram[offset & 0xfff] = (uint8_t)(data >> 8);
	if (mask & 0x00ff)
		p->st.spriteram[offset & 0xfff] = (uint8_t)data;
}
// state: the block plus both frame buffers
int kan_pand_state_io(kan_pand *p, void *ctx);

#endif
