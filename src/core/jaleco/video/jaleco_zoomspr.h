/*  Jaleco zoomable sprite generator (Cisco Heat, F1 GP Star, Big Run configuration; also Scud Hammer's), drawn into a
    16-bit indexed bitmap as MAME's gfx zoom_transtable. Ported from MAME 0.289 src/mame/jaleco/jaleco_zoomspr.cpp
    (BSD-3-Clause, copyright-holders: Luca Elia).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_JALECO_ZOOMSPR_H
#define RBX_JALECO_ZOOMSPR_H

#include <stdint.h>

typedef struct {
	const uint8_t *gfx;     // 16x16x4 packed tiles (128 bytes each, rows of 8 bytes, high nibble first)
	uint32_t n;             // tiles
	uint16_t colorbase;     // pen of colour 0
	uint16_t colors;        // colour codes (64 or 128: the code wraps)
	uint16_t shadow_add;    // the palette's entries: a shadowed pen below it becomes pen + shadow_add
	int bigrun;             // the Big Run configuration (its sprite RAM format)
} jzspr_t;

// a bitmap to draw in: row y (clip_y0 .. clip_y1, MAME screen lines) at bmp + (y - clip_y0) * pitch, columns 0..255
typedef struct {
	uint16_t *bmp;
	int pitch, clip_y0, clip_y1;
} jzspr_dest;

// a sprite of the RAM decoded (jzspr_parse): its tiles' positions, scaled size and steps
#define JZSPR_MAX 256
typedef struct {
	int32_t sx, sy, xdim, ydim;   // 16.16
	uint32_t w, h;                // a tile's scaled size
	int32_t dx, dy;               // its source step a pixel (16.16)
	int32_t ymin, ymax;           // the lines its tiles may cover
	uint32_t code;
	uint16_t cb;                  // the pen of colour 0
	uint8_t xnum, ynum, flipx, flipy, pri, shadow;
} jzspr_ent;
typedef struct {
	int n;
	jzspr_ent e[JZSPR_MAX];
} jzspr_list;

// the sprites of the RAM (words, 8 a sprite; at most JZSPR_MAX drawn) decoded once for jzspr_draw_list
void jzspr_parse(const jzspr_t *z, const uint16_t *src, uint32_t words, jzspr_list *l);
// the decoded sprites whose priority is between priority1 and priority2 (MAME draw_sprites), within d's clip lines
// (several threads may draw bands of one list)
void jzspr_draw_list(const jzspr_t *z, const jzspr_dest *d, const jzspr_list *l, int priority1, int priority2);
// the sprites of the RAM (words, 8 a sprite) whose priority is between priority1 and priority2 (MAME draw_sprites)
void jzspr_draw(const jzspr_t *z, const jzspr_dest *d, int priority1, int priority2, const uint16_t *src, uint32_t words);
// one 16x16 tile as MAME gfx zoom_transtable / transtable (scale 16.16) with the zoom sprites' pen table: pen 15
// transparent, pen 0 a shadow when shadow is set
void jzspr_tile(const jzspr_t *z, const jzspr_dest *d, uint32_t code, uint32_t color, int flipx, int flipy, int destx,
                int desty, uint32_t scalex, uint32_t scaley, int shadow);

#endif
