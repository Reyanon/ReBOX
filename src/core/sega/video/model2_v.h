/*  Sega Model 2 video: the geometry engine (simulated as in MAME: the 2 and 2A have its program in the DSP's ROM), the
    hardware 3D rasterizer, the System 24 tilemaps and the mix. Ported from MAME src/mame/sega/model2_v.cpp, model2rd.ipp
    and segaic24.cpp (BSD-3-Clause, copyright-holders: R. Belmont, Olivier Galibert, ElSemi, Angelo Salese, Matthew
    Daniels).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_MODEL2_V_H
#define RBX_MODEL2_V_H

#include <stdint.h>

#define M2_W 496
#define M2_H 384

// what the board writes (all of it in the save state)
typedef struct {
	uint16_t tileram[0x8000];      // 0x1000000
	uint16_t charram[0x40000];     // 0x1080000
	uint16_t palram[0x2000];       // 0x1800000
	uint16_t colorxlat[0x6000];    // 0x1810000
	uint8_t lumaram[0x8000];       // 0x12800000
	uint16_t tex[2][0x80000];      // the texture sheets, 4 bits a texel
	int32_t crtc_x, crtc_y;        // the 3D picture's offsets (the tilemap chip's sync registers)
	int32_t test_mode;             // the frame buffer is shown instead of the 3D
	int32_t frame;                 // MAME's screen frame number (the frame buffer bank)
	uint16_t fb[2][0x40000];
} m2v_ram;
extern m2v_ram *m2v;

int m2v_init(const uint16_t *tex_rom, uint32_t tex_words, const uint32_t *poly_rom, uint32_t poly_words);
void m2v_exit(void);
void m2v_reset(void);
void m2v_zclip(uint32_t data);
uint32_t m2v_polygon_count(void);
// the vertical blank: the display list at byte address start of the 128 KB buffer RAM, copied (the drawing side runs it).
// m2v_geo_skip instead of m2v_capture for a frame not drawn
void m2v_geo_list(const uint32_t *bufferram, uint32_t start);
void m2v_geo_skip(void);
// the drawing: m2v_capture at the frame's end (the drawing side idle), then on the render thread m2v_draw_begin,
// m2v_draw_band for all the lines (any threads) and m2v_draw_end: the frame into m2v_out
void m2v_capture(void);
void m2v_drawing(unsigned seq);    // the render thread, before anything of frame seq (rbx_video_render_seq)
void m2v_draw_begin(void);
void m2v_draw_band(int y0, int y1);
void m2v_draw_end(void);
void m2v_help_job(void);           // rbx_aux2's job: the tilemaps for the GPU, a share of the polygons
int m2v_draw_gpu(void);            // instead of those three: a GPU renderer draws it (model2_gpu.h), -1: it did not
enum { M2V_D_TILE = 1, M2V_D_CHAR = 2, M2V_D_PENS = 4, M2V_D_PAL3D = 8, M2V_D_XLAT = 16, M2V_D_LUMA = 32 };
extern uint8_t m2v_dirty;          // set by the writer of tileram, charram, palram (below 0x1000 / above), ...
#define M2V_TEX_SHIFT 12
#define M2V_TEX_BLOCKS (0x80000 >> M2V_TEX_SHIFT)
#define M2V_CHAR_BLOCKS 128
extern uint8_t m2v_char_dirty[M2V_CHAR_BLOCKS];    // likewise (with M2V_D_CHAR): the 4 KB of charram written
extern uint8_t m2v_tex_dirty[2][M2V_TEX_BLOCKS];   // set by the writer of m2v->tex: the block of words written
extern uint32_t *m2v_out;          // M2_W x M2_H, 0xffRRGGBB
int m2v_state(void *ctx, int load);

#endif
