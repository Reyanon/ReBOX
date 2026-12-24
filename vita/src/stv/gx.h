// From ReST-V vita/src/video/gx.h (the ReST-V project). ReBOX changes: (vita2d's context, offscreen only).
// This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_STV_GX_H
#define RBX_STV_GX_H

// Direct sceGxm backend for the ST-V GPU renderer: textures, render targets, programs, uniforms, draws.
// - The GXM context is vita2d's; scenes are offscreen only (vita2d shows the result) and run under gx_lock, which is
//   rbx_gxm_lock (gxlock.h): vita2d's own scenes hold it too.
// - Shaders: Cg source compiled with SceShaccCg (vitashark, the user's libshacccg.suprx), GXP cached in
//   ux0:data/rebox/stv/shaders/.
// - The CPU runs at most 2 frames ahead of the GPU (frame fence on a notification word).

#include <stdint.h>
#include <psp2/gxm.h>

typedef struct GxTex {
	SceGxmTexture tex;
	uint8_t *data;     // memory written directly by CPU (CDRAM or uncached LPDDR)
	int w, h, stride;  // stride: bytes
	int bpp;
	int rt;            // also used as render target?
	SceGxmColorSurface surf;
	SceGxmRenderTarget *target; // render target (slot shared, see gx_tex)
} GxTex;

typedef struct GxAttr {
	const char *name;
	SceGxmAttributeFormat fmt;
	int count;
	int offset;
} GxAttr;

typedef struct GxProg {
	const SceGxmProgram *vgxp, *fgxp;
	SceGxmVertexProgram *vp;
	SceGxmFragmentProgram *fp;
	int vbuf, fbuf; // default uniform buffer in use
} GxProg;

// uniform: also remembers which program (vertex/fragment) the parameter belongs to
typedef struct GxParam {
	const SceGxmProgramParameter *p;
	int vertex;
	unsigned index; // texture unit if sampler
} GxParam;

enum { GX_RGBA8, GX_L8 };
#define GX_CDRAM 0x100   // add to fmt to place the texture in CDRAM (video memory)
#define GX_NOCLEAR 0x200 // add to fmt: no CPU clear
enum { GX_BLEND_NONE, GX_BLEND_ALPHA, GX_BLEND_PREMUL, GX_BLEND_ADD };

int gx_init(int vsync);   // after vita2d_init; once per run (later calls return 0)
int gx_compiler_ok(void); // libshacccg found (else only cached / shipped GXP shaders)
void gx_cache_version(const char *version);
void gx_shutdown(void);

// texture (w rounded to a multiple of 8). linear: bilinear filter, rt: nonzero = also a render target (value = render
// target slot, textures in the same slot share a render target -> only 1 scene per slot per frame)
GxTex *gx_tex(int w, int h, int fmt, int linear, int rt);
void gx_tex_free(GxTex *t); // not a render target; the GPU must be done with it (gx_finish)
void gx_tex_filter(GxTex *t, int linear);
unsigned gx_gpu_wait_us(void);
unsigned gx_lpddr_kb(unsigned *n); // KB (and n textures) that wanted CDRAM and went to main memory this run
void gx_tex_repeat_u(GxTex *t);

GxProg *gx_prog(const char *vs_src, const char *fs_src, const GxAttr *attrs, int nattr, int stride, int blend);
GxParam gx_param(const GxProg *p, const char *name);
const void *gx_compile(const char *src, int fragment);
void gx_set_busy(void (*cb)(void));
extern volatile int gx_compiling;
GxProg *gx_prog_bin(const void *vgxp, const void *fgxp, const GxAttr *attrs, int nattr, int stride, int blend);

// frame: gx_frame_begin (fence wait) -> scenes (gx_begin/gx_end, under gx_lock) -> gx_frame_end
void gx_frame_begin(void);
void gx_frame_end(void);
int gx_begin(GxTex *target);   // a texture render target only; negative: no scene, nothing gets drawn
void gx_end(void);
void gx_finish(void);          // takes gx_lock itself (recursive)
void gx_lock(void);
void gx_unlock(void);

void gx_use(const GxProg *p);
void gx_set4(GxParam u, const float *v);
void gx_set_tex(GxParam sampler, const GxTex *t);
void *gx_temp(int bytes);      // temp memory the GPU reads during this frame (vertices, indices)
void *gx_static(int bytes);    // persistent GPU memory (fixed indices etc.)
void gx_draw(SceGxmPrimitiveType prim, const void *vertices, const uint16_t *indices, int count);
const uint16_t *gx_seq_indices(int count);

int gx_frame_number(void);

#endif
