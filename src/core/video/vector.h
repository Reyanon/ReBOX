/*  Vector display: the point list of MAME's vector_device (src/devices/video/vector.cpp, BSD-3-Clause,
    copyright-holders: Brad Oliver, Aaron Giles, Bernd Wiebelt, Allard van der Bas) and a plain rasterizer for it.
    The board adds beam points as MAME's add_point does (16.16 screen coordinates, an RGB colour, an intensity: 0 =
    a beam move); at vblank it copies the list for drawing and clears it. rbx_vector_draw draws the list as MAME's
    screen_update walks it (each point's line from the previous point, the first from (0, 0)) into a 15-bit RGB555
    bitmap (the palette rbx_vector_palette makes), one pixel wide lines added together and saturated (MAME's additive
    blending), without MAME's anti-aliasing and beam width.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_VECTOR_H
#define RBX_VECTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	int32_t x, y;         // 16.16 screen coordinates (MAME's)
	uint32_t col;         // 0x00RRGGBB
	int32_t intensity;    // 0..255 (0: a move)
} rbx_vpoint;

#define RBX_VECTOR_MAX_POINTS 20000   // (MAME's MAX_POINTS)

// MAME add_point: the intensity clamped, the last point overwritten past the list's end
static inline void rbx_vector_add(rbx_vpoint *list, int *count, int32_t x, int32_t y, uint32_t col, int intensity)
{
	if (intensity < 0) intensity = 0;
	if (intensity > 255) intensity = 255;
	rbx_vpoint *p = &list[*count];
	p->x = x;
	p->y = y;
	p->col = col;
	p->intensity = intensity;
	if (++*count >= RBX_VECTOR_MAX_POINTS)
		--*count;
}

// the drawing's frame: the screen's visible area (MAME's visarea: x0, y0, width, height in beam units) onto a
// bitmap of bw x bh pixels; flip_x / flip_y mirror it
typedef struct {
	int vis_x0, vis_y0, vis_w, vis_h;
	int bw, bh;
	int flip_x, flip_y;
} rbx_vector_frame;

// the 32768 RGB555 colours of the bitmap's pixels (palette[i]: 0x00RRGGBB)
void rbx_vector_palette(uint32_t *palette);
// clear the bitmap and draw the list into it
void rbx_vector_draw(const rbx_vpoint *list, int count, const rbx_vector_frame *f, uint16_t *bitmap, int pitch);

#ifdef __cplusplus
}
#endif

#endif
