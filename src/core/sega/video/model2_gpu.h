/*  Sega Model 2 video: what the drawing side hands a GPU renderer (the Vita's, vita/src/m2/m2gpu.c). Without one the
    CPU rasterizer of model2_v.c draws everything (the PC harness).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_MODEL2_GPU_H
#define RBX_MODEL2_GPU_H

#include <stdint.h>

typedef struct { float x, y, z, u, v; } m2v_vert;   // (view space; u, v in 1/8 texels)
typedef struct {
	uint32_t first;           // its vertices, a convex fan
	uint8_t n, luma, window;
	uint16_t z, th[4];        // the texture header
	int32_t texlod;
	int16_t viewport[4], center[2];
} m2v_poly;

typedef struct {
	const m2v_poly *poly;
	const m2v_vert *vert;
	const uint32_t *order;    // front to back: the first polygon to draw a pixel has it
	uint32_t npoly;
	uint32_t list;            // the polygons' number: the same one, the same polygons
	const uint8_t *tex[2];    // the sheets, 2048 x 1024 bytes each (the texel << 4)
	uint8_t *tex_dirty[2];    // blocks changed (M2V_TEX_BLOCKS each): the renderer clears what it has taken
	const uint16_t *palram, *colorxlat;
	const uint8_t *lumaram, *gamma;
	int colors_new;           // colorxlat or lumaram changed since the last frame drawn
	int crtc_x, crtc_y;
	const uint16_t *under, *over;   // the tilemaps behind and before the 3D, 496 x 384: 0x1000 | a pen (over: 0 = clear)
	const uint32_t *pens;     // [0x1000], 0xffRRGGBB
	int pens_new;             // they changed since the last frame drawn
	int (*tiles)(void);       // under, over, pens and line_gen may be read once it returns: 1 = the tilemaps changed
	const uint32_t *line_gen; // [384]: a number for each line, another one when its pixels may have changed
	// fn(ctx, i, slot) for each i in [0, n), on this thread and a helper (slot 0, 1)
	void (*parallel)(void (*fn)(void *ctx, int i, int slot), void *ctx, int n);
	const uint32_t *helped;   // the parts the helper has done so far (the logs)
} m2v_gpu_frame;

// the renderer: draws the frame, returns its picture's slot (>= 0), or -1: the CPU draws this one. The render thread
typedef int (*m2v_gpu_fn)(const m2v_gpu_frame *f);
void rbx_m2_set_gpu(m2v_gpu_fn fn);          // NULL: none (while no frame is being drawn)
int rbx_m2_frame_slot(uint64_t k);           // render sequence k's slot, -1: the CPU drew it. Any thread, the last 16
void rbx_m2_frame_drawn(uint32_t k, int slot);   // (the board)

#endif
