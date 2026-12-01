/*  Atari RLE motion objects (the RLE-compressed, scaled sprites of the early 90's Atari raster games: Hydra, Pit
    Fighter ...). Ported from MAME src/mame/atari/atarirle.cpp, atarirle.h (BSD-3-Clause, copyright-holders: Aaron
    Giles).
    The objects are drawn into two VRAM bitmaps (and a second pair when the VRAM target mask is set), shown one while
    the other is drawn (the control's frame bit). The board passes the screen's partial updates (arle_control_write
    asks for one through its callback) and the VBLANK.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ATARIRLE_H
#define RBX_ATARIRLE_H

#include <stdint.h>

#define ARLE_PRIORITY_SHIFT 12
#define ARLE_CONTROL_MOGO 1
#define ARLE_CONTROL_ERASE 2
#define ARLE_CONTROL_FRAME 4
#define ARLE_COMMAND_NOP 0
#define ARLE_COMMAND_DRAW 1
#define ARLE_COMMAND_CHECKSUM 2

// atari_rle_objects_config (the masks as 8 words)
typedef struct {
	uint16_t leftclip, rightclip, palettebase;
	uint16_t code[8], color[8], xpos[8], ypos[8], scale[8], hflip[8], order[8], priority[8], vram[8];
} arle_config;

typedef struct { uint16_t word, shift, mask; } arle_param;

typedef struct {
	int16_t width, height, xoffs, yoffs;
	uint8_t bpp;
	const uint16_t *table;
	const uint16_t *data;
} arle_info;

typedef struct {
	arle_config c;
	arle_param codem, colorm, xposm, yposm, scalem, hflipm, orderm, priom, vramm;
	const uint16_t *rom;      // the "rle" region as host-order words (prescan inverts some row counts in it)
	uint32_t romwords;
	uint16_t *ram;            // the object RAM (0x800 words)
	int w, h;                 // the bitmaps' size (the screen's visible area from 0, 0)
	int clip_l, clip_r, clip_t, clip_b;
	int objectcount;
	arle_info *info;
	uint16_t *vram[2][2];     // [target][frame]
	// state (saved by the board)
	int32_t partial_scanline;
	uint8_t control_bits, command;
	// the board's partial update (screen().update_partial(scanline))
	void (*update_partial)(int scanline);
	uint16_t checksums[256];
	uint8_t rle_bpp[8];
	uint16_t *rle_table[8];
	uint16_t rle_table_data[0x500];
} arle_t;

// device_start: rom (host-order words, modified by the prescan), ram, the screen's visible size; 0 = ok
int arle_init(arle_t *m, const arle_config *c, uint16_t *rom, uint32_t romwords, uint16_t *ram, int w, int h);
void arle_exit(arle_t *m);
void arle_reset(arle_t *m);   // (device_reset; the bitmaps and the control bits cleared too: a game's first start)
void arle_control_write(arle_t *m, uint8_t data, int scanline);   // scanline: screen().vpos()
static inline void arle_command_write(arle_t *m, uint8_t data) { m->command = data; }
void arle_vblank(arle_t *m);   // the VBLANK's rising edge
static inline uint16_t *arle_vram(arle_t *m, int idx) { return m->vram[idx][(m->control_bits & ARLE_CONTROL_FRAME) >> 2]; }

#endif
