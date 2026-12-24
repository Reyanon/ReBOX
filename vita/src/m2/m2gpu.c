// The Sega Model 2 GPU renderer. The rules of a pixel are MAME's (model2_v.c's CPU rasterizer, from MAME's
// src/mame/sega/model2_v.cpp / model2rd.ipp, BSD-3-Clause, R. Belmont, Olivier Galibert, ElSemi, Angelo Salese and
// Matthew Daniels): the drawing order is a depth here, the texture filter and the luma tables are the shaders'.
// This file is part of ReBOX. GPL-2.0-or-later.
#include "m2/m2gpu.h"
#include "m2/m2shader.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <psp2/gxm.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/threadmgr.h>
#include <vita2d.h>
#include <vitashark.h>

#include <arm_neon.h>

#include "../../../src/core/sega/video/model2_gpu.h"
#include "frontend/video.h"
#include "platform/log.h"
#include "stv/gxlock.h"

#define W 496
#define H 384
#define PITCH 512
// pictures: the newest is frame n, the one given to the present thread n - 2 (rbx_video_set_depth(2)), that thread may
// still draw n - 3 and the display's GPU work read the two before it
#define NOUT 7
#define NSET 3                     // what the GPU reads during a frame: the CPU is at most two frames ahead
#define NSHEET NSET                // the sheets: one the GPU does not read is always there to write
#define MAX_V 40000
#define MAX_I (MAX_V * 3)
#define TEX_BLOCKS 128             // (model2_v.h's M2V_TEX_BLOCKS: 4096 words, 16 lines of 1024 texels)
#define NOTIF 65                   // (gx.c's fence has word 64)
#define SHADER_DIR "ux0:data/rebox/m2_shaders"
#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((a) - 1))

typedef struct {
	float x, y, rank, w;           // clip space, the depth not yet times w
	float u, v, lod;
	int16_t rect[4];               // the texture's place in its sheet, its size
	int16_t c[4];                  // palette row, the microtexture's place
	uint8_t f[4];                  // smooth wrap x, y, mirror x, y
	uint8_t g[4];                  // the last level, the sheet, the polygon's luma, the luma table
	uint8_t e[4];                  // the microtexture's scale (a shift), checkerboard, transparent
} vtx;
typedef struct {
	float x, y, w, u, v;           // u, v: 1 = the texture's size
	uint16_t rank, row;            // row + 2048: checkerboard
	int16_t lod;                   // (1/128)
	uint8_t luma, table;
} cvtx;                                // of a texture of the cache: nearly all, the memory's speed is what costs
typedef struct { float x, y, z, u, v; } tvtx;
enum { P_SOLID, P_TEX, P_UTEX, P_SOLID_D, P_TEX_D, P_UTEX_D, P_UNDER, P_OVER, P_C, P_C_CLEAR, P_C_CHECK, P_N };
// (_D: with pixels left out; P_C: a texture of the cache)
typedef struct { SceGxmVertexProgram *vp; SceGxmFragmentProgram *fp; void *vg, *fg; } prog;
typedef struct { uint32_t first; uint8_t n, cls; int16_t next; } fan;

// The textures drawn, each a swizzled copy of its own with its levels (in the sheets a level is elsewhere, and a linear
// 2048 x 2048 sheet misses the GPU's texture cache at most pixels): the GPU filters, repeats and mirrors
#define NTEX 1024
#define POOL (12u * 1024 * 1024)
#define TEX_FRAME (48 * 1024)      // texels made into copies in one frame, about; the others are drawn from the sheets,
                                   // as those too large for the cache, until a later one makes theirs
typedef struct {
	uint32_t key;
	uint8_t *mem, *mems[NSET];     // the copy in use, and those taking turns when the sheet is written again
	uint32_t memsub[NSET];         // the last frame each was drawn in
	int at, size;
	uint64_t blk[2][2];            // the sheets' blocks it is made of
	uint8_t stale, clear;
	uint16_t w, h;
	uint32_t used;                 // the frame its lists are of
	int16_t head[9][2], tail[9][2];   // fans by edge modes (u + 3 v), [1]: checkerboard
} ctex;
#define MAX_D 2048
#define MAX_FAN 16384
typedef struct { int16_t tex; uint8_t mode, prog; int at, n; } tdraw;
static const SceGxmTextureAddrMode k_mode[3] = { SCE_GXM_TEXTURE_ADDR_CLAMP, SCE_GXM_TEXTURE_ADDR_REPEAT, SCE_GXM_TEXTURE_ADDR_MIRROR };

static struct {
	SceGxmContext *ctx;
	SceGxmShaderPatcher *patcher;
	void *pbuf, *pvu, *pfu;
	prog p[P_N];
	SceGxmRenderTarget *rt;
	uint8_t *out[NOUT], *depth, *sheet[NSHEET], *geo[NSET], *color[NSET], *luma[NSET], *tiles[NSET];
	vita2d_texture tex[NOUT];
	SceGxmColorSurface surf[NOUT];
	SceGxmDepthStencilSurface ds;
	uint8_t pend[NSHEET][2][TEX_BLOCKS];   // blocks written since each sheet had them
	uint8_t need[2][TEX_BLOCKS];   // the blocks this frame reads from the sheet
	uint32_t sheet_sub[NSHEET];    // the last frame that read it
	int sheet_set, blocks;
	SceGxmTexture t_sheet[NSHEET], t_color[NSET], t_luma[NSET], t_under[NSET], t_over[NSET];
	uint32_t *tag;                 // [NSET][1024]: the colour each palette row was made of
	uint32_t gen, luma_gen[NSET];  // colorxlat / lumaram versions
	int tile_set;                  // the tile pictures in use (their own turn: one stays for the frames without a change)
	uint32_t tile_gen[NSET][H];    // the lines each has
	uint8_t *pens[NSET];           // the tilemaps' colors, 256 x 16
	uint32_t pens_gen, pens_set[NSET];
	SceGxmTexture t_pens[NSET];
	fan *fans;
	uint32_t sub;                  // frames given to the GPU
	volatile unsigned *notif;
	int cur, on;
	uint32_t n, us_build, us_wait, us_gpu, nv, np, gpu_max;
	int finish;
	uint8_t *pool, *tmp[2];        // (a tmp for each of the two threads)
	int16_t todo[TEX_FRAME / 1024 + 8];   // textures whose copies are to be made in this frame
	int ntodo;
	uint32_t pool_size, pool_at, ntexb;
	uint8_t xo16[16], yo16[16];    // a coordinate's part of the address within 16 x 16
	int texels;                    // made into copies in this frame
	ctex *ct;
	int nct, x_low, reset;         // x_low: an address's bit 0 is x's
	int16_t hash[4096], *usedt;
	int nused, ndraw;
	tdraw *dr;
	int geo_set, sheet_used, again;   // the vertices in use (their own turn, as the tiles'); drawn from the sheet too;
	                               // again: a texture's copy is still to be made, the vertices cannot stay
	uint32_t l_list;
	int l_x, l_y, l_nv, l_nf, l_n, l_nd, l_clear, l_start[P_UNDER + 1];   // the last frame's
	uint16_t rows[1024];           // the palette rows its polygons have
	int nrows;
	uint8_t row_in[1024];
	uint32_t us_gen, us_put, us_ser;
	uint16_t *ix;                  // [MAX_I]: the triangles, made here first
	struct gen_s *gen_;            // [GEN]: the polygons being made into vertices
} *S;

// ---- memory ----
// MAIN: uncached; CDRAM: that, else as FAR; FAR: read little by the GPU, physically contiguous main memory when the CDRAM
// is short (the ST-V renderer keeps 56 MB of it once one of its games has run), else as CDRAM
enum { MAIN, CDRAM, FAR };
static int s_short;             // the CDRAM is short
static unsigned s_far_kb;       // (logged: what went to the main memory)
static void *gblock(unsigned size, SceKernelMemBlockType type, unsigned align)
{
	void *m = NULL;
	size = ALIGN(size, align);
	const SceUID id = sceKernelAllocMemBlock("rbx_m2", type, size, NULL);
	if (id < 0)
		return NULL;
	if (sceKernelGetMemBlockBase(id, &m) < 0 || sceGxmMapMemory(m, size, SCE_GXM_MEMORY_ATTRIB_RW) < 0) {
		sceKernelFreeMemBlock(id);
		return NULL;
	}
	return m;
}
static void *galloc(unsigned size, int where)
{
	void *m = NULL;
	if (where == CDRAM || (where == FAR && !s_short))
		m = gblock(size, SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, 256u * 1024);
	if (!m && where != MAIN) {
		if ((m = gblock(size, SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_PHYCONT_NC_RW, 1024u * 1024)))
			s_far_kb += size >> 10;
		else if (where == FAR && s_short)
			m = gblock(size, SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, 256u * 1024);
	}
	return m ? m : gblock(size, SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, 4096);
}
static void gfree(void *m)
{
	if (!m)
		return;
	const SceUID id = sceKernelFindMemBlockByAddr(m, 0);
	sceGxmUnmapMemory(m);
	if (id >= 0)
		sceKernelFreeMemBlock(id);
}
static void *ualloc(unsigned size, int frag, unsigned *off)
{
	void *m = NULL;
	const SceUID id = sceKernelAllocMemBlock("rbx_m2_usse", SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, size, NULL);
	if (id < 0)
		return NULL;
	if (sceKernelGetMemBlockBase(id, &m) < 0 || (frag ? sceGxmMapFragmentUsseMemory(m, size, off) :
			sceGxmMapVertexUsseMemory(m, size, off)) < 0) {
		sceKernelFreeMemBlock(id);
		return NULL;
	}
	return m;
}
static void ufree(void *m, int frag)
{
	if (!m)
		return;
	const SceUID id = sceKernelFindMemBlockByAddr(m, 0);
	if (frag)
		sceGxmUnmapFragmentUsseMemory(m);
	else
		sceGxmUnmapVertexUsseMemory(m);
	if (id >= 0)
		sceKernelFreeMemBlock(id);
}
static void *host_alloc(void *u, unsigned n) { (void)u; return malloc(n); }
static void host_free(void *u, void *p) { (void)u; free(p); }

// ---- programs ----
static void shark_line(const char *msg, shark_log_level level, int line)
{
	(void)msg;
	(void)level;
	(void)line;
	RBX_LOG("m2gpu: shader %d line %d: %s", (int)level, line, msg);
}

// Cg to GXP: the app's own (m2_shaders/<source hash>.gxp), the cache, else the user's compiler
static void *compile(const char *src, int frag)
{
	uint32_t h = frag ? 0x811c9dc5u : 0x01000193u;
	for (const char *p = src; *p; p++)
		h = (h ^ (uint8_t)*p) * 16777619u;
	char path[2][80];
	snprintf(path[0], sizeof(path[0]), "app0:m2_shaders/%08x.gxp", (unsigned)h);
	snprintf(path[1], sizeof(path[1]), SHADER_DIR "/%08x.gxp", (unsigned)h);
	for (int i = 0; i < 2; i++) {
		FILE *f = fopen(path[i], "rb");
		if (!f)
			continue;
		fseek(f, 0, SEEK_END);
		const long n = ftell(f);
		fseek(f, 0, SEEK_SET);
		void *b = n > 0 ? malloc((size_t)n) : NULL;
		const int ok = b && fread(b, 1, (size_t)n, f) == (size_t)n;
		fclose(f);
		if (ok && sceGxmProgramCheck((const SceGxmProgram *)b) == 0)
			return b;
		free(b);
	}
	static int s_shark;
	if (!s_shark) {
		shark_set_allocators(malloc, free);
		s_shark = shark_init(NULL) >= 0 || shark_init("ur0:data/external/libshacccg.suprx") >= 0 ? 1 : -1;
	}
	if (s_shark < 0)
		return NULL;
	shark_install_log_cb(shark_line);
	uint32_t n = (uint32_t)strlen(src);
	const SceGxmProgram *g = shark_compile_shader_extended(src, &n, frag ? SHARK_FRAGMENT_SHADER : SHARK_VERTEX_SHADER,
		SHARK_OPT_FAST, 1, 0, 1);
	void *b = g && n ? malloc(n) : NULL;
	if (b)
		memcpy(b, g, n);
	shark_clear_output();
	if (!b) {
		RBX_LOG("m2gpu: shader %08x not compiled", (unsigned)h);
		return NULL;
	}
	sceIoMkdir("ux0:data/rebox", 0777);
	sceIoMkdir(SHADER_DIR, 0777);
	FILE *f = fopen(path[1], "wb");
	if (f) {
		fwrite(b, 1, n, f);
		fclose(f);
	}
	RBX_LOG("m2gpu: shader %08x compiled, %u bytes", (unsigned)h, (unsigned)n);
	return b;
}

typedef struct { const char *name; uint8_t fmt, count, off; } attr;
static int make_prog(prog *p, const char *vs, const char *fs, const attr *a, int na, int stride, int blend)
{
	p->vg = compile(vs, 0);
	p->fg = p->vg ? compile(fs, 1) : NULL;
	if (!p->fg)
		return -1;
	SceGxmShaderPatcherId vi, fi;
	if (sceGxmShaderPatcherRegisterProgram(S->patcher, p->vg, &vi) < 0 ||
	    sceGxmShaderPatcherRegisterProgram(S->patcher, p->fg, &fi) < 0)
		return -2;
	SceGxmVertexAttribute va[8];
	for (int i = 0; i < na; i++) {
		const SceGxmProgramParameter *q = sceGxmProgramFindParameterByName(p->vg, a[i].name);
		if (!q)
			return -3;
		va[i].streamIndex = 0;
		va[i].offset = a[i].off;
		va[i].format = a[i].fmt;
		va[i].componentCount = a[i].count;
		va[i].regIndex = (uint16_t)sceGxmProgramParameterGetResourceIndex(q);
	}
	const SceGxmVertexStream st = { (uint16_t)stride, SCE_GXM_INDEX_SOURCE_INDEX_16BIT };
	const int r = sceGxmShaderPatcherCreateVertexProgram(S->patcher, vi, va, (unsigned)na, &st, 1, &p->vp);
	if (r < 0)
		return r;
	SceGxmBlendInfo b;
	memset(&b, 0, sizeof(b));
	b.colorMask = SCE_GXM_COLOR_MASK_ALL;
	b.colorFunc = SCE_GXM_BLEND_FUNC_ADD;
	b.alphaFunc = SCE_GXM_BLEND_FUNC_ADD;
	b.colorSrc = SCE_GXM_BLEND_FACTOR_SRC_ALPHA;
	b.colorDst = SCE_GXM_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
	b.alphaSrc = SCE_GXM_BLEND_FACTOR_ONE;
	b.alphaDst = SCE_GXM_BLEND_FACTOR_ONE;
	return sceGxmShaderPatcherCreateFragmentProgram(S->patcher, fi, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4,
		SCE_GXM_MULTISAMPLE_NONE, blend ? &b : NULL, p->vg, &p->fp);
}

static int make_programs(void)
{
	static const attr av[] = {
		{ "aP", SCE_GXM_ATTRIBUTE_FORMAT_F32, 4, offsetof(vtx, x) }, { "aT", SCE_GXM_ATTRIBUTE_FORMAT_F32, 3, offsetof(vtx, u) },
		{ "aR", SCE_GXM_ATTRIBUTE_FORMAT_S16, 4, offsetof(vtx, rect) }, { "aC", SCE_GXM_ATTRIBUTE_FORMAT_S16, 4, offsetof(vtx, c) },
		{ "aF", SCE_GXM_ATTRIBUTE_FORMAT_U8, 4, offsetof(vtx, f) }, { "aG", SCE_GXM_ATTRIBUTE_FORMAT_U8, 4, offsetof(vtx, g) },
		{ "aE", SCE_GXM_ATTRIBUTE_FORMAT_U8, 4, offsetof(vtx, e) } };
	static const attr at[] = { { "aP", SCE_GXM_ATTRIBUTE_FORMAT_F32, 3, 0 }, { "aT", SCE_GXM_ATTRIBUTE_FORMAT_F32, 2, 12 } };
	const size_t cap = sizeof(k_bil) + sizeof(k_fs) + sizeof(k_fs3) + 64;
	char *src = malloc(cap);
	if (!src)
		return -1;
	static const attr ac[] = {
		{ "aP", SCE_GXM_ATTRIBUTE_FORMAT_F32, 3, offsetof(cvtx, x) }, { "aT", SCE_GXM_ATTRIBUTE_FORMAT_F32, 2, offsetof(cvtx, u) },
		{ "aI", SCE_GXM_ATTRIBUTE_FORMAT_U16, 2, offsetof(cvtx, rank) }, { "aL", SCE_GXM_ATTRIBUTE_FORMAT_S16, 1, offsetof(cvtx, lod) },
		{ "aG", SCE_GXM_ATTRIBUTE_FORMAT_U8, 2, offsetof(cvtx, luma) } };
	int r = 0;
	for (int i = 0; i < P_N && r >= 0; i++) {
		if (i >= P_C) {
			snprintf(src, cap, "%s%s%s", i != P_C ? "#define CHECK" NL : "", i == P_C_CLEAR ? "#define CLEAR" NL : "", k_fs3);
			r = make_prog(&S->p[i], k_vs3, src, ac, 5, sizeof(cvtx), 0);
		} else if (i >= P_UNDER)
			r = make_prog(&S->p[i], k_vs2, k_fs2, at, 2, sizeof(tvtx), i == P_OVER);
		else {
			const int kind = i % 3;
			snprintf(src, cap, "%s%s%s%s", i >= P_SOLID_D ? "#define DISC" NL : "", kind == P_SOLID ? "#define SOLID" NL :
				kind == P_UTEX ? "#define UTEX" NL : "", kind == P_SOLID ? "" : k_bil, k_fs);
			r = make_prog(&S->p[i], k_vs, src, av, 7, sizeof(vtx), 0);
		}
		if (r < 0)
			RBX_LOG("m2gpu: program %d: %08x", i, (unsigned)r);
	}
	free(src);
	return r;
}

// ---- a frame ----
static void wait_gpu(uint32_t behind)   // until the GPU is at most that many frames behind
{
	int n = 0;
	while (S->sub - *S->notif > behind) {
		sceKernelDelayThread(100);
		if (++n == 20000)
			RBX_LOG("m2gpu: GPU stalled? done %u of %u", *S->notif, (unsigned)S->sub);
	}
}

typedef struct { float x, y, z, u, v; } pv;   // (projected, times z)
static int clip_side(const pv *a, int n, pv *o, float nx, float ny, float nz)
{
	int m = 0;
	for (int i = 0; i < n; i++) {
		const pv *p = &a[i], *q = &a[i + 1 < n ? i + 1 : 0];
		const float dp = p->x * nx + p->y * ny + p->z * nz, dq = q->x * nx + q->y * ny + q->z * nz;
		if (dp >= 0)
			o[m++] = *p;
		if ((dp >= 0) != (dq >= 0)) {
			const float t = dp / (dp - dq);
			o[m++] = (pv){ p->x + (q->x - p->x) * t, p->y + (q->y - p->y) * t, p->z + (q->z - p->z) * t,
				p->u + (q->u - p->u) * t, p->v + (q->v - p->v) * t };
		}
	}
	return m;
}

static void color_row(const m2v_gpu_frame *f, int set, int row)
{
	const uint32_t col = f->palram[0x1000 + row] & 0x7fff, tag = S->gen << 16 | 0x8000 | col;
	uint32_t *t = &S->tag[set * 1024 + row];
	if (*t == tag)
		return;
	*t = tag;
	const uint16_t *r = f->colorxlat + ((col & 0x1f) << 8), *g = f->colorxlat + 0x2000 + (((col >> 5) & 0x1f) << 8);
	const uint16_t *b = f->colorxlat + 0x4000 + (((col >> 10) & 0x1f) << 8);
	uint32_t *d = (uint32_t *)S->color[set] + row * 64;
	for (int l = 0; l < 64; l++)
		d[l] = 0xff000000u | (uint32_t)f->gamma[b[l] & 0xff] << 16 | (uint32_t)f->gamma[g[l] & 0xff] << 8 | f->gamma[r[l] & 0xff];
}

// ---- the texture cache ----
static uint32_t spread(uint32_t x)
{
	x = (x | x << 8) & 0x00ff00ff;
	x = (x | x << 4) & 0x0f0f0f0f;
	x = (x | x << 2) & 0x33333333;
	return (x | x << 1) & 0x55555555;
}
// a coordinate's part of a swizzled address (the longer side's upper bits above the square's)
static uint32_t swz(uint32_t c, int lmin, int low) { return spread(c & ((1u << lmin) - 1)) << !low | (c >> lmin) << (2 * lmin); }

static void tex_build(ctex *t, const m2v_gpu_frame *f, uint8_t *tmp)
{
	const int bank = t->key & 1, tx = (int)((t->key >> 1) & 63) * 32, ty = (int)((t->key >> 7) & 31) * 32;
	const int bpp = t->clear ? 2 : 1;
	uint8_t *o = tmp;
	uint32_t xo[1024];
	memset(t->blk, 0, sizeof(t->blk));
	const int lw = 31 - __builtin_clz(t->w), lh = 31 - __builtin_clz(t->h), top = (lw < lh ? lw : lh) - 1;
	for (int l = 0; l <= top; l++) {
		const int w = t->w >> l, h = t->h >> l, lm = (lw < lh ? lw : lh) - l, sh = bank ^ (l & 1);
		const int x0 = ((tx - 2048) >> l) & 2047, y0 = ((ty - 1024) >> l) & 1023;
		for (int x = 0; x < w; x++)
			xo[x] = swz((uint32_t)x, lm, S->x_low);
		if (!((x0 | y0) & 1) && x0 + w <= 2048 && y0 + h <= 1024 && w >= 16 && h >= 16) {   // (16 x 16 at a time: they
			// are together in the copy)
			for (int y = 0; y < h; y += 16)
				for (int x = 0; x < w; x += 16) {
					const uint8_t *s = f->tex[sh] + (size_t)(y0 + y) * 2048 + x0 + x;
					const uint32_t at = swz((uint32_t)y, lm, !S->x_low) + xo[x];
					for (int k = 0; k < 16; k += 15) {   // (its corners' blocks: 16 lines, a half of the sheet)
						const int b0 = ((y0 + y + k) >> 4) | ((x0 + x) >> 10) << 6, b1 = ((y0 + y + k) >> 4) | ((x0 + x + 15) >> 10) << 6;
						t->blk[sh][b0 >> 6] |= 1ull << (b0 & 63);
						t->blk[sh][b1 >> 6] |= 1ull << (b1 & 63);
					}
					if (bpp == 1) {
						uint8_t *q = o + at;
						for (int j = 0; j < 16; j++, s += 2048) {
							uint8_t *d = q + S->yo16[j];
							for (int i = 0; i < 16; i++)
								d[S->xo16[i]] = s[i];
						}
					} else {
						uint16_t *q = (uint16_t *)o + at;
						for (int j = 0; j < 16; j++, s += 2048) {
							uint16_t *d = q + S->yo16[j];
							for (int i = 0; i < 16; i++)
								d[S->xo16[i]] = s[i] == 0xf0 ? 0 : (uint16_t)(0xff00 | s[i]);
						}
					}
				}
			o += w * h * bpp;
			continue;
		}
		for (int y = 0; y < h; y++) {
			const uint32_t yo = swz((uint32_t)y, lm, !S->x_low);
			if (((x0 | y0) & 1) || x0 + w > 2048 || y0 + h > 1024) {   // (as model2_v.c's texel_wrap)
				for (int x = 0; x < w; x++) {
					const int x2 = x0 + x, half = x2 >= 1024;
					const uint32_t wd = (((uint32_t)((y0 + y) ^ half << 10) >> 1) * 512 +
						((uint32_t)(x2 - half * 1024) >> 1)) & 0x7ffff, ln = wd >> 9;
					const uint8_t v = f->tex[sh][((ln & 511) * 2 + (uint32_t)(y & 1)) * 2048 + (ln >> 9) * 1024 +
						(wd & 511) * 2 + (uint32_t)(x & 1)];
					t->blk[sh][wd >> 18] |= 1ull << ((wd >> 12) & 63);
					if (bpp == 1)
						o[yo + xo[x]] = v;
					else
						((uint16_t *)o)[yo + xo[x]] = v == 0xf0 ? 0 : (uint16_t)(0xff00 | v);
				}
				continue;
			}
			for (int x = 0; x < w;) {   // (runs within a half of the sheet: its blocks)
				const int sx = x0 + x, sy = y0 + y;
				int n = 1024 - (sx & 1023);
				if (n > w - x)
					n = w - x;
				const int b = (sy >> 4) | (sx >> 10) << 6;
				t->blk[sh][b >> 6] |= 1ull << (b & 63);
				const uint8_t *s = f->tex[sh] + (size_t)sy * 2048 + sx;
				if (bpp == 1)
					for (int i = 0; i < n; i++)
						o[yo + xo[x + i]] = s[i];
				else
					for (int i = 0; i < n; i++)
						((uint16_t *)o)[yo + xo[x + i]] = s[i] == 0xf0 ? 0 : (uint16_t)(0xff00 | s[i]);
				x += n;
			}
		}
		o += w * h * bpp;
	}
	memcpy(t->mem, tmp, (size_t)(o - tmp));
}

// the copies the frame asked for (tex_get), by the two threads
static void tex_job(void *ctx, int k, int slot)
{
	tex_build(&S->ct[S->todo[k]], (const m2v_gpu_frame *)ctx, S->tmp[slot & 1]);
}
static void tex_flush(const m2v_gpu_frame *f)
{
	if (S->ntodo)
		f->parallel(tex_job, (void *)f, S->ntodo);
	S->ntodo = 0;
}

static void cache_clear(void)
{
	memset(S->hash, 0xff, sizeof(S->hash));
	S->nct = 0;
	S->pool_at = 0;
	S->l_nv = -1;
}

// the memory for a texture's next copy: one the GPU is done with (0: the pool is full)
static int tex_mem(ctex *t)
{
	const uint32_t done = *S->notif;
	for (int k = 0; k < NSET; k++) {
		if (!t->mems[k]) {
			if (S->pool_at + (uint32_t)t->size > S->pool_size)
				return 0;
			t->mems[k] = S->pool + S->pool_at;
			S->pool_at += (uint32_t)t->size;
		} else if ((int32_t)(t->memsub[k] - done) > 0)
			continue;
		t->at = k;
		t->mem = t->mems[k];
		return 1;
	}
	return 0;   // (not with NSET - 1 frames under way at most)
}

// a rectangle of the sheet (bank 1 below bank 0) that this frame reads
static void need_rect(int x, int y, int w, int h)
{
	const int b1 = (y + h - 1 > 2047 ? 2047 : y + h - 1) >> 4;
	for (int b = y >> 4; b <= b1; b++) {
		if (x < 1024)
			S->need[b >> 6][b & 63] = 1;
		if (x + w > 1024)
			S->need[b >> 6][64 | (b & 63)] = 1;
	}
}

// a polygon drawn from the sheet: its texture's levels, its microtexture
static void need_poly(const vtx *o, int micro)
{
	const int bank = o->g[1];
	for (int l = 0; l <= o->g[0]; l++)
		need_rect((o->rect[0] - 2048) >> l & 2047, ((o->rect[1] - 1024) >> l & 1023) + 1024 * (bank ^ (l & 1)),
			o->rect[2] >> l, o->rect[3] >> l);
	if (micro)
		need_rect(o->c[1], o->c[2] + 1024 * (1 - bank), 128, 128);
}

// blocks of sheet k that were written and are read now
static int sheet_behind(int k)
{
	for (int s = 0; s < 2; s++)
		for (int b = 0; b < TEX_BLOCKS; b++)
			if (S->pend[k][s][b] & S->need[s][b])
				return 1;
	return 0;
}

typedef struct { const m2v_gpu_frame *f; uint8_t *sheet; const uint8_t *list; } block_ctx;
static void block_job(void *ctx, int k, int slot)
{
	const block_ctx *c = (const block_ctx *)ctx;
	(void)slot;
	const uint32_t s = c->list[k] / TEX_BLOCKS, b = c->list[k] % TEX_BLOCKS, y = (b & 63) * 16, x = b & 64 ? 1024 : 0;
	for (uint32_t l = y; l < y + 16; l++)
		memcpy(c->sheet + ((size_t)s * 1024 + l) * 2048 + x, c->f->tex[s] + (size_t)l * 2048 + x, 1024);
}

// the sheet the frame reads, with what it reads up to date
static void sheet_ready(const m2v_gpu_frame *f)
{
	int k = S->sheet_set;
	if (sheet_behind(k) && (int32_t)(S->sheet_sub[k] - *S->notif) > 0) {
		for (int i = 1; i < NSHEET; i++) {
			k = (S->sheet_set + i) % NSHEET;
			if ((int32_t)(S->sheet_sub[k] - *S->notif) <= 0)
				break;
		}
		if ((int32_t)(S->sheet_sub[k] - *S->notif) > 0)
			wait_gpu(0);
		S->sheet_set = k;
	}
	uint8_t list[2 * TEX_BLOCKS];
	int n = 0;
	for (int s = 0; s < 2; s++)
		for (int b = 0; b < TEX_BLOCKS; b++)
			if (S->pend[k][s][b] & S->need[s][b]) {
				S->pend[k][s][b] = 0;
				list[n++] = (uint8_t)(s * TEX_BLOCKS + b);
			}
	S->blocks += n;
	block_ctx c = { f, S->sheet[k], list };
	if (n)
		f->parallel(block_job, &c, n);
	S->sheet_sub[k] = S->sub + 1;
}

static ctex *tex_get(const m2v_gpu_frame *f, uint32_t key, int w, int h)
{
	uint32_t i = (key * 2654435761u) >> 20;
	for (; S->hash[i] >= 0; i = (i + 1) & 4095)
		if (S->ct[S->hash[i]].key == key)
			break;
	ctex *t = S->hash[i] >= 0 ? &S->ct[S->hash[i]] : NULL;
	if ((!t || t->stale) && S->texels && S->texels + w * h > TEX_FRAME)
		return NULL;
	if (!t) {
		uint32_t n = 0;
		const int bpp = 1 + (int)(key >> 18 & 1);
		for (int a = w, b = h; a >= 2 && b >= 2; a >>= 1, b >>= 1)
			n += (uint32_t)(a * b * bpp);
		n = ALIGN(n, 256u);
		if (S->nct == NTEX || S->pool_at + n > S->pool_size) {   // full: emptied before the next frame
			S->reset = 1;
			return NULL;
		}
		t = &S->ct[S->nct];
		S->hash[i] = (int16_t)S->nct++;
		memset(t, 0, sizeof(*t));
		t->key = key;
		t->mem = t->mems[0] = S->pool + S->pool_at;
		t->size = (int)n;
		S->pool_at += n;
		t->clear = (uint8_t)(bpp == 2);
		t->w = (uint16_t)w;
		t->h = (uint16_t)h;
		t->stale = 1;
	}
	if (t->stale) {
		if (!tex_mem(t)) {
			S->reset = 1;
			return NULL;
		}
		t->stale = 0;
		S->todo[S->ntodo++] = (int16_t)(t - S->ct);
		S->ntexb++;
		S->texels += w * h;
	}
	if (t->used != S->sub + 1) {
		t->used = t->memsub[t->at] = S->sub + 1;
		memset(t->head, 0xff, sizeof(t->head));
		S->usedt[S->nused++] = (int16_t)(t - S->ct);
	}
	return t;
}

// one axis: the edge mode; a coordinate within one repeat is moved to the first (*base, *flip)
static int edge(float lo, float hi, int size, int mirror, int wrap, float *base, uint8_t *flip)   // lo, hi: the least, the most
{
	*base = 0;
	*flip = 0;
	if (wrap)
		return 1;
	const float s = (float)size, at = (lo + 0.01f) * (1.0f / s);
	int k = (int)at;
	k -= (float)k > at;
	if (hi <= (float)(k + 1) * s + 0.01f) {
		*base = (float)k * s;
		*flip = mirror && (k & 1);
		return 0;
	}
	return mirror ? 2 : 1;
}

// the order of a swizzled address's bits, as the GPU's own copy makes it
static void probe_swizzle(void)
{
	uint8_t *m = galloc(8192, MAIN);
	S->x_low = 0;
	if (!m)
		goto tables;
	memset(m, 0, 8192);
	m[1] = 1;
	m[64] = 2;
	rbx_gxm_lock();
	const int r = sceGxmTransferCopy(64, 64, 0, 0, SCE_GXM_TRANSFER_COLORKEY_NONE, SCE_GXM_TRANSFER_FORMAT_U8_R,
		SCE_GXM_TRANSFER_LINEAR, m, 0, 0, 64, SCE_GXM_TRANSFER_FORMAT_U8_R, SCE_GXM_TRANSFER_SWIZZLED, m + 4096, 0, 0, 64,
		NULL, 0, NULL);
	sceGxmTransferFinish();
	rbx_gxm_unlock();
	S->x_low = m[4097] == 1;
	RBX_LOG("m2gpu: swizzle %08x: %d %d %d %d", (unsigned)r, m[4096], m[4097], m[4098], m[4099]);
	gfree(m);
tables:
	for (uint32_t i = 0; i < 16; i++) {
		S->xo16[i] = (uint8_t)swz(i, 4, S->x_low);
		S->yo16[i] = (uint8_t)swz(i, 4, !S->x_low);
	}
}

// a polygon on its way into vertices
typedef struct gen_s {
	pv a[16];
	vtx o;
	uint8_t n, cls, fit, m, fu, fv;   // n 0: not seen; fit: may be of the cache, m: its edge mode there
	uint8_t put;                      // from the cache
	uint16_t row;
	int16_t lod;
	uint32_t key, first;
	float bu, bv;
} gen;
#define GEN 512                    // polygons at a time
#define GRAIN 32
typedef struct { const m2v_gpu_frame *f; vtx *out; cvtx *cout; uint32_t from, to; } gen_ctx;

static void gen_one(const m2v_gpu_frame *f, uint32_t i, gen *g)
{
	g->n = 0;
	const m2v_poly *p = &f->poly[f->order[i]];
	const m2v_vert *s = f->vert + p->first;
	const int trans = (p->th[0] >> 13) & 1, tex = (p->th[0] >> 14) & 1, checker = p->th[0] >> 15;
	if (trans && !tex)
		return;
	const float x0 = (float)(p->viewport[0] + f->crtc_x), y0 = (float)(384 - p->viewport[3] + f->crtc_y);
	const float x1 = (float)(p->viewport[2] + f->crtc_x + 1), y1 = (float)(384 - p->viewport[1] + f->crtc_y + 1);
	const float cx = (float)(f->crtc_x + p->center[0]), cy = (float)(384 - p->center[1] + f->crtc_y);
	pv *a = g->a, b[16];
	int n = p->n, in = 1;
	unsigned out_all = 15;
	float32x2_t lo = vdup_n_f32(1e30f), hi = vdup_n_f32(-1e30f);   // (of u, v)
	for (int k = 0; k < n; k += 4) {   // (on vectors: a float compared stops the pipeline)
		const m2v_vert *q[4];
		for (int i1 = 0; i1 < 4; i1++)
			q[i1] = &s[k + i1 < n ? k + i1 : n - 1];
		const float32x4x2_t t0 = vtrnq_f32(vld1q_f32(&q[0]->x), vld1q_f32(&q[1]->x));
		const float32x4x2_t t1 = vtrnq_f32(vld1q_f32(&q[2]->x), vld1q_f32(&q[3]->x));
		const float32x4_t z = vcombine_f32(vget_high_f32(t0.val[0]), vget_high_f32(t1.val[0]));
		const float32x4_t x = vmlaq_n_f32(vcombine_f32(vget_low_f32(t0.val[0]), vget_low_f32(t1.val[0])), z, cx);
		const float32x4_t y = vsubq_f32(vmulq_n_f32(z, cy), vcombine_f32(vget_low_f32(t0.val[1]), vget_low_f32(t1.val[1])));
		const float32x4_t e = vmulq_n_f32(z, 0.02f), o0 = vdupq_n_f32(0);
		uint32x4_t i0 = vandq_u32(vcgeq_f32(x, vsubq_f32(vmulq_n_f32(z, x0), e)), vcleq_f32(x, vmlaq_n_f32(e, z, x1)));
		i0 = vandq_u32(i0, vcgeq_f32(y, vsubq_f32(vmulq_n_f32(z, y0), e)));
		i0 = vandq_u32(i0, vcleq_f32(y, vmlaq_n_f32(e, z, y1)));
		const uint16x4_t c0 = vmovn_u32(vcleq_f32(x, o0)), c1 = vmovn_u32(vcgeq_f32(x, vmulq_n_f32(z, W)));
		const uint16x4_t c2 = vmovn_u32(vcleq_f32(y, o0)), c3 = vmovn_u32(vcgeq_f32(y, vmulq_n_f32(z, H)));
		uint32_t m[4];
		vst1q_u32(m, vreinterpretq_u32_u8(vcombine_u8(vmovn_u16(vcombine_u16(c0, c1)), vmovn_u16(vcombine_u16(c2, c3)))));
		const uint32x2_t i2 = vreinterpret_u32_u16(vmovn_u32(i0));
		in &= vget_lane_u32(vpmin_u32(i2, i2), 0) == ~0u;
		for (unsigned i1 = 0; i1 < 4; i1++)
			if (m[i1] != ~0u)
				out_all &= ~(1u << i1);
		const float32x2_t zl = vget_low_f32(z), zh = vget_high_f32(z);
		// x0 y0 | x1 y1 | x2 y2 | x3 y3
		const float32x4x2_t zp = vzipq_f32(x, y);
		const float32x2_t pt[4] = { vget_low_f32(zp.val[0]), vget_high_f32(zp.val[0]), vget_low_f32(zp.val[1]), vget_high_f32(zp.val[1]) };
		for (int i1 = 0; i1 < 4 && k + i1 < n; i1++) {
			const float32x2_t uv = vmul_n_f32(vld1_f32(&q[i1]->u), 0.125f);
			vst1_f32(&a[k + i1].x, pt[i1]);
			vst1_f32(&a[k + i1].u, uv);
			lo = vmin_f32(lo, uv);
			hi = vmax_f32(hi, uv);
		}
		vst1_lane_f32(&a[k].z, zl, 0);
		if (k + 1 < n) vst1_lane_f32(&a[k + 1].z, zl, 1);
		if (k + 2 < n) vst1_lane_f32(&a[k + 2].z, zh, 0);
		if (k + 3 < n) vst1_lane_f32(&a[k + 3].z, zh, 1);
	}
	if (out_all)
		return;
	if (!in) {   // (beyond the viewport: the chip clips to it)
		n = clip_side(a, n, b, 1, 0, -x0);
		n = clip_side(b, n, a, -1, 0, x1);
		n = clip_side(a, n, b, 0, 1, -y0);
		n = clip_side(b, n, a, 0, -1, y1);
		if (n < 3)
			return;
		lo = vdup_n_f32(1e30f);
		hi = vdup_n_f32(-1e30f);
		for (int k = 0; k < n; k++) {
			const float32x2_t uv = vld1_f32(&a[k].u);
			lo = vmin_f32(lo, uv);
			hi = vmax_f32(hi, uv);
		}
	}
	vtx o;
	memset(&o, 0, sizeof(o));
	o.rank = (float)(i + 1) * (1.0f / 32768.0f);
	const int row = (p->th[3] >> 6) & 0x3ff;
	o.c[0] = (int16_t)row;
	o.g[2] = p->luma;
	o.e[1] = (uint8_t)checker;
	int cls = P_SOLID;
	if (tex) {
		const int w = 32 << (p->th[0] & 7), h = 32 << ((p->th[0] >> 3) & 7);
		o.rect[0] = (int16_t)(32 * (p->th[2] & 0x3f));
		o.rect[1] = (int16_t)(32 * ((p->th[2] >> 6) & 0x1f));
		o.rect[2] = (int16_t)w;
		o.rect[3] = (int16_t)h;
		o.f[2] = (p->th[0] >> 8) & 1;
		o.f[3] = (p->th[0] >> 9) & 1;
		o.f[0] = (p->th[0] >> 6) & 1 & ~o.f[2];
		o.f[1] = (p->th[0] >> 7) & 1 & ~o.f[3];
		o.g[0] = (uint8_t)(30 - __builtin_clz((unsigned)(w < h ? w : h)));
		o.g[1] = (p->th[2] >> 12) & 1;
		o.g[3] = (uint8_t)p->th[1];
		o.e[0] = (p->th[0] >> 10) & 3;
		o.e[2] = (uint8_t)trans;
		o.c[1] = (int16_t)(((p->th[2] >> 13) & 1) * 128);
		o.c[2] = (int16_t)(((p->th[2] >> 14) & 3) * 128);
		o.lod = (float)p->texlod * (1.0f / 128.0f);
		cls = (p->th[0] >> 12) & 1 ? P_UTEX : P_TEX;
	}
	g->o = o;
	g->row = (uint16_t)row;
	g->lod = (int16_t)p->texlod;
	g->cls = (uint8_t)cls;
	g->fit = cls == P_TEX && S->pool && o.rect[2] <= 1024 && o.rect[3] <= 1024;
	if (g->fit) {
		g->key = (uint32_t)o.g[1] | (p->th[2] & 0x7ffu) << 1 | (p->th[0] & 0x3fu) << 12 | (uint32_t)trans << 18;
		const int mu = edge(vget_lane_f32(lo, 0), vget_lane_f32(hi, 0), o.rect[2], o.f[2], o.f[0], &g->bu, &g->fu);
		const int mv = edge(vget_lane_f32(lo, 1), vget_lane_f32(hi, 1), o.rect[3], o.f[3], o.f[1], &g->bv, &g->fv);
		g->m = (uint8_t)(mu + 3 * mv);
	}
	g->n = (uint8_t)n;
}

static void gen_job(void *ctx, int k, int slot)
{
	const gen_ctx *c = (const gen_ctx *)ctx;
	(void)slot;
	uint32_t i = c->from + (uint32_t)k * GRAIN, to = i + GRAIN < c->to ? i + GRAIN : c->to;
	for (; i < to; i++) {
		if (i + 4 < c->to) {
			const m2v_poly *q = &c->f->poly[c->f->order[i + 4]];
			__builtin_prefetch(q);
			__builtin_prefetch(&c->f->vert[c->f->poly[c->f->order[i + 1]].first]);
		}
		gen_one(c->f, i, &S->gen_[i - c->from]);
	}
}

static void put_job(void *ctx, int k, int slot)
{
	const gen_ctx *c = (const gen_ctx *)ctx;
	(void)slot;
	// (made here, then copied: the GPU's memory is not cached, and a few bytes at a time it takes several times as long)
	cvtx part[GRAIN * 16] __attribute__((aligned(16))), *w = part;
	uint32_t first = 0;
	uint32_t i = c->from + (uint32_t)k * GRAIN, to = i + GRAIN < c->to ? i + GRAIN : c->to;
	for (; i < to; i++) {
		const gen *g = &S->gen_[i - c->from];
		const pv *a = g->a;
		if (!g->n)
			continue;
		if (g->put) {
			if (w == part)
				first = g->first;
			const float32x2_t su = { (g->fu ? -1.0f : 1.0f) / (float)g->o.rect[2], (g->fv ? -1.0f : 1.0f) / (float)g->o.rect[3] };
			const float32x2_t ou = { g->fu ? 1.0f : 0.0f, g->fv ? 1.0f : 0.0f }, ba = vld1_f32(&g->bu);
			const float32x2_t sc = { 2.0f / W, 2.0f / H };
			const uint32_t w5 = (i + 1) | (uint32_t)(g->row + (g->o.e[1] ? 2048 : 0)) << 16;
			const uint32_t w6 = (uint16_t)g->lod | (uint32_t)g->o.g[2] << 16 | (uint32_t)g->o.g[3] << 24;
			const uint32x2_t tail = { w5, w6 };
			for (int q = 0; q < g->n; q++, w++) {
				const float32x2_t z = vld1_dup_f32(&a[q].z);
				vst1_f32(&w->x, vsub_f32(vmul_f32(vld1_f32(&a[q].x), sc), z));
				vst1_lane_f32(&w->w, z, 0);
				vst1_f32(&w->u, vmla_f32(ou, vsub_f32(vld1_f32(&a[q].u), ba), su));
				vst1_u32((uint32_t *)(void *)&w->rank, tail);
			}
			continue;
		}
		vtx o = g->o, *out = c->out + g->first;
		for (int q = 0; q < g->n; q++) {
			o.x = a[q].x * (2.0f / W) - a[q].z;
			o.y = a[q].y * (2.0f / H) - a[q].z;
			o.w = a[q].z;
			o.u = a[q].u;
			o.v = a[q].v;
			out[q] = o;
		}
	}
	if (w != part)
		memcpy(c->cout + first, part, (size_t)((char *)w - (char *)part));
}

// the polygons into vertices and fans; negative: too many
static int build(const m2v_gpu_frame *f, int set, vtx *out, cvtx *cout, int *nfan)
{
	int nv = 0, nc = 0, nf = 0;
	uint32_t last = ~0u;
	S->nused = S->nrows = S->again = 0;
	memset(S->row_in, 0, sizeof(S->row_in));
	S->us_gen = S->us_put = S->us_ser = 0;
	memset(S->need, 0, sizeof(S->need));
	for (uint32_t from = 0; from < f->npoly; from += GEN) {
		gen_ctx c = { f, out, cout, from, from + GEN < f->npoly ? from + GEN : f->npoly };
		const int parts = (int)((c.to - from + GRAIN - 1) / GRAIN);
		const uint64_t t0 = sceKernelGetProcessTimeWide();
		f->parallel(gen_job, &c, parts);
		const uint64_t t1 = sceKernelGetProcessTimeWide();
		for (uint32_t i = 0; i < c.to - from; i++) {
			gen *g = &S->gen_[i];
			if (!g->n)
				continue;
			if (nv + nc + g->n > MAX_V || nf == MAX_FAN)
				return -1;
			if (!S->row_in[g->row]) {
				S->row_in[g->row] = 1;
				S->rows[S->nrows++] = g->row;
				color_row(f, set, g->row);
			}
			int cls = g->cls;
			const int checker = g->o.e[1];
			g->put = 0;
			if (g->fit) {
				ctex *t = tex_get(f, g->key, g->o.rect[2], g->o.rect[3]);
				if (t) {
					const int m = g->m;
					if (t->head[m][checker] < 0)
						t->head[m][checker] = (int16_t)nf;
					else
						S->fans[t->tail[m][checker]].next = (int16_t)nf;
					t->tail[m][checker] = (int16_t)nf;
					cls = P_C;
					g->put = 1;
				} else
					S->again = 1;
			}
			if (cls == P_TEX || cls == P_UTEX) {
				const m2v_poly *p = &f->poly[f->order[from + i]];
				const uint32_t k = (uint32_t)p->th[2] << 8 | (p->th[0] & 0x3fu) | (uint32_t)(cls == P_UTEX) << 6;
				if (k != last)
					need_poly(&g->o, cls == P_UTEX);
				last = k;
			}
			if (cls != P_C && (checker || g->o.e[2]))
				cls += P_SOLID_D;
			int *const at = cls == P_C ? &nc : &nv;
			S->fans[nf++] = (fan){ (uint32_t)*at, g->n, (uint8_t)cls, -1 };
			g->first = (uint32_t)*at;
			*at += g->n;
		}
		const uint64_t t2 = sceKernelGetProcessTimeWide();
		f->parallel(put_job, &c, parts);
		S->us_gen += (uint32_t)(t1 - t0);
		S->us_ser += (uint32_t)(t2 - t1);
		S->us_put += (uint32_t)(sceKernelGetProcessTimeWide() - t2);
	}
	*nfan = nf;
	return nv + nc;
}

static void quad(tvtx *v, float z)
{
	for (int i = 0; i < 4; i++)
		v[i] = (tvtx){ i & 1 ? 1.0f : -1.0f, i & 2 ? 1.0f : -1.0f, z, i & 1 ? (float)W / PITCH : 0.0f, i & 2 ? 1.0f : 0.0f };
}

static void draw_cached(SceGxmContext *c, const cvtx *v, const uint16_t *ix, int from, int to)
{
	int prog = -1;
	for (int i = from; i < to; i++) {
		const tdraw *d = &S->dr[i];
		const ctex *t = &S->ct[d->tex];
		if (d->prog != prog) {
			prog = d->prog;
			sceGxmSetVertexProgram(c, S->p[prog].vp);
			sceGxmSetFragmentProgram(c, S->p[prog].fp);
			sceGxmSetVertexStream(c, 0, v);
		}
		SceGxmTexture x;
		const int lm = 31 - __builtin_clz(t->w < t->h ? t->w : t->h);
		sceGxmTextureInitSwizzled(&x, t->mem, t->clear ? SCE_GXM_TEXTURE_FORMAT_U8U8_00GR : SCE_GXM_TEXTURE_FORMAT_R8,
			t->w, t->h, (unsigned)lm);
		sceGxmTextureSetMinFilter(&x, SCE_GXM_TEXTURE_FILTER_LINEAR);
		sceGxmTextureSetMagFilter(&x, SCE_GXM_TEXTURE_FILTER_LINEAR);
		sceGxmTextureSetMipFilter(&x, SCE_GXM_TEXTURE_MIP_FILTER_ENABLED);
		sceGxmTextureSetUAddrMode(&x, k_mode[d->mode % 3]);
		sceGxmTextureSetVAddrMode(&x, k_mode[d->mode / 3]);
		sceGxmSetFragmentTexture(c, 0, &x);
		sceGxmDraw(c, SCE_GXM_PRIMITIVE_TRIANGLES, SCE_GXM_INDEX_FORMAT_U16, ix + d->at, (unsigned)d->n);
	}
	sceGxmSetFragmentTexture(c, 0, &S->t_sheet[S->sheet_set]);
}

// the tilemaps' lines that changed since this set had them
#define TILE_LINES 16
typedef struct { const m2v_gpu_frame *f; int ts; } tile_ctx;
static void tile_job(void *ctx, int k, int slot)
{
	const tile_ctx *c = (const tile_ctx *)ctx;
	const m2v_gpu_frame *f = c->f;
	uint8_t *d = S->tiles[c->ts];
	(void)slot;
	for (int y = k * TILE_LINES; y < (k + 1) * TILE_LINES; y++) {
		if (S->tile_gen[c->ts][y] == f->line_gen[y])
			continue;
		S->tile_gen[c->ts][y] = f->line_gen[y];
		memcpy(d + y * PITCH * 2, f->under + y * W, W * 2);
		memcpy(d + (H + y) * PITCH * 2, f->over + y * W, W * 2);
	}
}

static int draw(const m2v_gpu_frame *f)
{
	const uint64_t t0 = sceKernelGetProcessTimeWide();
	const int dirty = memchr(f->tex_dirty[0], 1, TEX_BLOCKS) || memchr(f->tex_dirty[1], 1, TEX_BLOCKS);
	wait_gpu(S->reset ? 0 : NSET - 1);
	if (S->reset)
		cache_clear();
	S->reset = 0;
	S->texels = 0;
	S->blocks = 0;
	const uint64_t t1 = sceKernelGetProcessTimeWide();
	const int set = (int)(S->sub % NSET);
	if (dirty)
		for (int s = 0; s < 2; s++)
			for (int b = 0; b < TEX_BLOCKS; b++)
				if (f->tex_dirty[s][b]) {
					f->tex_dirty[s][b] = 0;
					for (int k = 0; k < NSHEET; k++)
						S->pend[k][s][b] = 1;
					for (int i = 0; i < S->nct; i++)
						S->ct[i].stale |= (S->ct[i].blk[s][b >> 6] >> (b & 63)) & 1;
				}
	if (f->colors_new)
		S->gen = (S->gen + 1) & 0xffff;
	if (S->luma_gen[set] != S->gen) {
		S->luma_gen[set] = S->gen;
		memcpy(S->luma[set], f->lumaram, 128 * 256);
	}
	const int same = S->l_nv >= 0 && S->l_list == f->list && S->l_x == f->crtc_x && S->l_y == f->crtc_y && !dirty && !S->again;
	if (!same)
		S->geo_set = (S->geo_set + 1) % NSET;
	vtx *v = (vtx *)S->geo[S->geo_set];
	uint16_t *const gix = (uint16_t *)(v + MAX_V), *const ix = S->ix;
	tvtx *q = (tvtx *)(gix + MAX_I);
	uint16_t *qi = (uint16_t *)(q + 8);
	cvtx *cv = (cvtx *)ALIGN((uintptr_t)(qi + 8), 64u);
	int nf = 0;
	const uint64_t tb = sceKernelGetProcessTimeWide();
	const uint32_t h0 = *f->helped;
	int nv;
	if (same) {   // (the vertices, the fans and the textures stay)
		nv = S->l_nv;
		nf = S->l_nf;
		for (int i = 0; i < S->nrows; i++)
			color_row(f, set, S->rows[i]);
		for (int i = 0; i < S->nused; i++) {
			ctex *t = &S->ct[S->usedt[i]];
			t->used = t->memsub[t->at] = S->sub + 1;
		}
		if (S->sheet_used)
			S->sheet_sub[S->sheet_set] = S->sub + 1;
	} else {
		S->l_nv = -1;
		nv = build(f, set, v, cv, &nf);
		tex_flush(f);   // (given up as well: they are the cache's)
	}
	const uint64_t tl = sceKernelGetProcessTimeWide();
	if (nv < 0) {
		for (int i = 0; i < S->nused; i++)   // (their lists are not this frame's)
			S->ct[S->usedt[i]].used = 0;
		return -1;
	}
	if (!same)
		S->sheet_used = 0;
	for (int i = 0; i < nf && !same; i++)
		if (S->fans[i].cls == P_TEX || S->fans[i].cls == P_UTEX || S->fans[i].cls == P_TEX_D || S->fans[i].cls == P_UTEX_D) {
			sheet_ready(f);
			S->sheet_used = 1;
			break;
		}
	const uint64_t te = sceKernelGetProcessTimeWide();
	const int tiles_new = f->tiles();
	const uint64_t tf = sceKernelGetProcessTimeWide();
	S->pens_gen += f->pens_new || !S->pens_gen;
	if (S->pens_set[set] != S->pens_gen) {
		S->pens_set[set] = S->pens_gen;
		memcpy(S->pens[set], f->pens, 0x1000 * 4);
	}
	if (tiles_new) {
		const int ts = S->tile_set = (S->tile_set + 1) % NSET;
		tile_ctx c = { f, ts };
		f->parallel(tile_job, &c, H / TILE_LINES);
	}
	const uint64_t tc = sceKernelGetProcessTimeWide();
	int *const start = S->l_start, n = 0;
	for (int c = 0; c < P_UNDER && !same; c++) {
		start[c] = n;
		for (int i = 0; i < nf; i++)
			if (S->fans[i].cls == c)
				for (int k = 2; k < S->fans[i].n; k++) {
					ix[n++] = (uint16_t)S->fans[i].first;
					ix[n++] = (uint16_t)(S->fans[i].first + (uint32_t)k - 1);
					ix[n++] = (uint16_t)(S->fans[i].first + (uint32_t)k);
				}
	}
	if (!same)
		start[P_UNDER] = n;
	// (the cache's: a draw for each texture and edge mode, the opaque ones before those with pixels left out)
	int nd = 0, clear_at = 0;
	if (same) {
		nd = S->l_nd;
		clear_at = S->l_clear;
	}
	for (int pass = 0; pass < 2 && !same; pass++) {
		if (pass)
			clear_at = nd;
		for (int i = 0; i < S->nused; i++) {
			const ctex *t = &S->ct[S->usedt[i]];
			for (int m = 0; m < 18; m++) {
				if ((t->clear || (m & 1)) != pass || t->head[m >> 1][m & 1] < 0)
					continue;
				const int at = n;
				for (int q1 = t->head[m >> 1][m & 1]; q1 >= 0; q1 = S->fans[q1].next)
					for (int k = 2; k < S->fans[q1].n; k++) {
						ix[n++] = (uint16_t)S->fans[q1].first;
						ix[n++] = (uint16_t)(S->fans[q1].first + (uint32_t)k - 1);
						ix[n++] = (uint16_t)(S->fans[q1].first + (uint32_t)k);
					}
				if (nd == MAX_D)
					continue;
				S->dr[nd++] = (tdraw){ S->usedt[i], (uint8_t)(m >> 1), (uint8_t)(t->clear ? P_C_CLEAR : m & 1 ? P_C_CHECK : P_C), at, n - at };
			}
		}
	}
	if (!same) {
		memcpy(gix, ix, (size_t)n * 2);
		S->l_nv = nv;
		S->l_list = f->list;
		S->l_x = f->crtc_x;
		S->l_y = f->crtc_y;
		S->l_nf = nf;
		S->l_nd = nd;
		S->l_clear = clear_at;
	}
	for (int i = 0; i < 4; i++)
		qi[i] = (uint16_t)i;
	quad(q, 0.99999f);
	quad(q + 4, 0.0f);
	__sync_synchronize();
	const uint64_t t2 = sceKernelGetProcessTimeWide();

	const int slot = S->cur;
	SceGxmContext *c = S->ctx;
	rbx_gxm_lock();
	const uint64_t s0 = sceKernelGetProcessTimeWide();
	int r = sceGxmBeginScene(c, 0, S->rt, NULL, NULL, NULL, &S->surf[slot], &S->ds);
	if (r < 0) {
		sceGxmFinish(c);
		r = sceGxmBeginScene(c, 0, S->rt, NULL, NULL, NULL, &S->surf[slot], &S->ds);
	}
	if (r < 0) {
		rbx_gxm_unlock();
		for (int i = 0; i < S->nused; i++)
			S->ct[S->usedt[i]].used = 0;
		S->l_nv = -1;
		static int s_log;
		if (s_log++ < 5)
			RBX_LOG("m2gpu: begin scene %08x", (unsigned)r);
		return -1;
	}
	const uint64_t s1 = sceKernelGetProcessTimeWide();
	// (line 0 at y -1, as the ST-V renderer's)
	sceGxmSetViewport(c, W * 0.5f, W * 0.5f, H * 0.5f, H * 0.5f, 0.5f, 0.5f);
	sceGxmSetRegionClip(c, SCE_GXM_REGION_CLIP_OUTSIDE, 0, 0, W - 1, H - 1);
	sceGxmSetCullMode(c, SCE_GXM_CULL_NONE);
	sceGxmSetFrontDepthFunc(c, SCE_GXM_DEPTH_FUNC_LESS_EQUAL);
	sceGxmSetFrontDepthWriteEnable(c, SCE_GXM_DEPTH_WRITE_ENABLED);
	sceGxmSetFragmentTexture(c, 0, &S->t_sheet[S->sheet_set]);
	sceGxmSetFragmentTexture(c, 1, &S->t_color[set]);
	sceGxmSetFragmentTexture(c, 2, &S->t_luma[set]);
	sceGxmSetFragmentTexture(c, 3, &S->t_pens[set]);
	for (int k = 0; k < P_UNDER; k++) {
		if (k == P_SOLID_D) {   // the picture behind, once everything opaque is known
			draw_cached(c, cv, gix, 0, clear_at);
			sceGxmSetFragmentTexture(c, 0, &S->t_under[S->tile_set]);
			sceGxmSetVertexProgram(c, S->p[P_UNDER].vp);
			sceGxmSetFragmentProgram(c, S->p[P_UNDER].fp);
			sceGxmSetVertexStream(c, 0, q);
			sceGxmDraw(c, SCE_GXM_PRIMITIVE_TRIANGLE_STRIP, SCE_GXM_INDEX_FORMAT_U16, qi, 4);
			sceGxmSetFragmentTexture(c, 0, &S->t_sheet[S->sheet_set]);
		}
		if (start[k + 1] == start[k])
			continue;
		sceGxmSetVertexProgram(c, S->p[k].vp);
		sceGxmSetFragmentProgram(c, S->p[k].fp);
		sceGxmSetVertexStream(c, 0, v);
		sceGxmDraw(c, SCE_GXM_PRIMITIVE_TRIANGLES, SCE_GXM_INDEX_FORMAT_U16, gix + start[k], (unsigned)(start[k + 1] - start[k]));
	}
	draw_cached(c, cv, gix, clear_at, nd);
	sceGxmSetFragmentTexture(c, 0, &S->t_over[S->tile_set]);
	sceGxmSetVertexProgram(c, S->p[P_OVER].vp);
	sceGxmSetFragmentProgram(c, S->p[P_OVER].fp);
	sceGxmSetVertexStream(c, 0, q + 4);
	sceGxmDraw(c, SCE_GXM_PRIMITIVE_TRIANGLE_STRIP, SCE_GXM_INDEX_FORMAT_U16, qi, 4);
	sceGxmSetFrontDepthFunc(c, SCE_GXM_DEPTH_FUNC_ALWAYS);   // (as gx.c leaves them for vita2d)
	sceGxmSetFrontDepthWriteEnable(c, SCE_GXM_DEPTH_WRITE_DISABLED);
	const uint64_t s2 = sceKernelGetProcessTimeWide();
	const SceGxmNotification nt = { S->notif, ++S->sub };
	sceGxmEndScene(c, NULL, &nt);
	const uint64_t t3 = sceKernelGetProcessTimeWide();
	if (S->finish)
		sceGxmFinish(c);
	rbx_gxm_unlock();
	S->cur = (slot + 1) % NOUT;

	if (t3 - t0 > 9000)
		RBX_LOG("m2gpu: slow: wait %.1f copy %.1f (%d blocks) build %.1f (%d texels; %.1f + %.1f + %.1f, helped %u of %u) tiles %.1f sort %.1f scene %.1f (lock %.1f begin %.1f draws %.1f end %.1f) ms, %d polygons %d vertices %d draws",
			(t1 - t0) / 1e3, (tc - tf + te - tl + tb - t1) / 1e3, S->blocks, (tl - tb) / 1e3, S->texels, S->us_gen / 1e3, S->us_ser / 1e3, S->us_put / 1e3,
			(unsigned)(*f->helped - h0), (f->npoly + GRAIN - 1) / GRAIN * 2, (tf - te) / 1e3, (t2 - tc) / 1e3, (t3 - t2) / 1e3,
			(s0 - t2) / 1e3, (s1 - s0) / 1e3, (s2 - s1) / 1e3, (t3 - s2) / 1e3, nf, nv, nd);
	S->us_wait += (uint32_t)(t1 - t0);
	S->us_build += (uint32_t)(t2 - t1);
	const uint32_t gpu = (uint32_t)(sceKernelGetProcessTimeWide() - t3);
	S->us_gpu += gpu;
	if (gpu > S->gpu_max)
		S->gpu_max = gpu;
	S->nv += (uint32_t)nv;
	S->np += (uint32_t)nf;
	S->ndraw += nd;
	if (++S->n == 300) {
		RBX_LOG("m2gpu: wait %.2f build %.2f GPU %.2f (max %.1f) ms (0: not measured), %u polygons %u vertices; triangles %d %d %d, clear %d %d %d",
			S->us_wait / 3e5, S->us_build / 3e5, S->us_gpu / 3e5, S->gpu_max / 1e3, (unsigned)(S->np / 300), (unsigned)(S->nv / 300),
			(start[1] - start[0]) / 3, (start[2] - start[1]) / 3, (start[3] - start[2]) / 3, (start[4] - start[3]) / 3,
			(start[5] - start[4]) / 3, (start[6] - start[5]) / 3);
		RBX_LOG("m2gpu: cache %d draws, %d textures now, %u KB, %u made", S->ndraw / 300, S->nct, (unsigned)(S->pool_at >> 10),
			(unsigned)S->ntexb);
		S->ndraw = 0;
		S->ntexb = 0;
		S->gpu_max = S->n = S->us_wait = S->us_build = S->us_gpu = S->nv = S->np = 0;
	}
	return slot;
}

static int ext_frame(uint64_t k, RbxVideoExtFrame *f)
{
	const int slot = S ? rbx_m2_frame_slot(k) : -1;
	if (slot < 0 || slot >= NOUT)
		return 0;
	f->tex = &S->tex[slot];
	f->pixels = S->out[slot];
	f->stride = PITCH * 4;
	f->w = W;
	f->h = H;
	return 1;
}

// ---- start, end ----
int rbx_m2gpu_game(const char *board) { return board && !strcmp(board, "Sega Model 2"); }

int rbx_m2gpu_on(void) { return S && S->on; }

static void point_tex(SceGxmTexture *t, const void *d, SceGxmTextureFormat fmt, unsigned w, unsigned h)
{
	sceGxmTextureInitLinear(t, d, fmt, w, h, 0);
	sceGxmTextureSetMinFilter(t, SCE_GXM_TEXTURE_FILTER_POINT);
	sceGxmTextureSetMagFilter(t, SCE_GXM_TEXTURE_FILTER_POINT);
	sceGxmTextureSetUAddrMode(t, SCE_GXM_TEXTURE_ADDR_CLAMP);
	sceGxmTextureSetVAddrMode(t, SCE_GXM_TEXTURE_ADDR_CLAMP);
}

static int start_memory(void)
{
	S->ctx = vita2d_get_context();
	S->tag = calloc(NSET * 1024, sizeof(*S->tag));
	S->fans = malloc(MAX_FAN * sizeof(*S->fans));
	if (!S->ctx || !S->tag || !S->fans)
		return -1;
	SceGxmShaderPatcherParams pp;
	memset(&pp, 0, sizeof(pp));
	pp.hostAllocCallback = host_alloc;
	pp.hostFreeCallback = host_free;
	pp.bufferMemSize = pp.vertexUsseMemSize = pp.fragmentUsseMemSize = 128 * 1024;
	pp.bufferMem = S->pbuf = galloc(pp.bufferMemSize, MAIN);
	pp.vertexUsseMem = S->pvu = ualloc(pp.vertexUsseMemSize, 0, &pp.vertexUsseOffset);
	pp.fragmentUsseMem = S->pfu = ualloc(pp.fragmentUsseMemSize, 1, &pp.fragmentUsseOffset);
	if (!S->pbuf || !S->pvu || !S->pfu || sceGxmShaderPatcherCreate(&pp, &S->patcher) < 0)
		return -2;
	SceGxmRenderTargetParams rp;
	memset(&rp, 0, sizeof(rp));
	rp.width = PITCH;
	rp.height = H;
	rp.scenesPerFrame = 1;
	rp.multisampleMode = SCE_GXM_MULTISAMPLE_NONE;
	rp.driverMemBlock = -1;
	if (sceGxmCreateRenderTarget(&rp, &S->rt) < 0)
		return -3;
	S->depth = galloc(PITCH * H * 4, CDRAM);
	if (!S->depth)
		return -4;
	for (int i = 0; i < NOUT; i++) {
		if (!(S->out[i] = galloc(PITCH * H * 4, CDRAM)))
			return -5;
		memset(S->out[i], 0, PITCH * H * 4);
		if (sceGxmColorSurfaceInit(&S->surf[i], SCE_GXM_COLOR_FORMAT_A8B8G8R8, SCE_GXM_COLOR_SURFACE_LINEAR,
				SCE_GXM_COLOR_SURFACE_SCALE_NONE, SCE_GXM_OUTPUT_REGISTER_SIZE_32BIT, PITCH, H, PITCH, S->out[i]) < 0)
			return -6;
		point_tex(&S->tex[i].gxm_tex, S->out[i], SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, PITCH, H);
		S->tex[i].data_UID = S->tex[i].palette_UID = S->tex[i].depth_UID = -1;
	}
	SceIoStat old;
	if (sceIoGetstat("ux0:data/rebox/m2old", &old) < 0)   // (tests: without the cache)
		for (S->pool_size = POOL; !S->pool && S->pool_size >= 3u * 1024 * 1024; )
			if (!(S->pool = gblock(S->pool_size, SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, 256u * 1024)))
				S->pool_size -= 3u * 1024 * 1024;
	for (int i = 0; i < NSHEET; i++) {
		if (!(S->sheet[i] = galloc(2048 * 2048, FAR)))
			return -4;
		point_tex(&S->t_sheet[i], S->sheet[i], SCE_GXM_TEXTURE_FORMAT_R8, 2048, 2048);
	}
	for (int i = 0; i < NSET; i++) {
		S->geo[i] = galloc(MAX_V * (sizeof(vtx) + sizeof(cvtx)) + MAX_I * 2 + 4096, FAR);
		S->color[i] = galloc(64 * 1024 * 4 + 128 * 256, CDRAM);
		S->tiles[i] = galloc(PITCH * H * 4 + 0x4000, CDRAM);
		if (!S->geo[i] || !S->color[i] || !S->tiles[i])
			return -7;
		S->luma[i] = S->color[i] + 64 * 1024 * 4;
		S->luma_gen[i] = ~0u;
		point_tex(&S->t_color[i], S->color[i], SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, 64, 1024);
		point_tex(&S->t_luma[i], S->luma[i], SCE_GXM_TEXTURE_FORMAT_R8, 128, 256);
		S->pens[i] = S->tiles[i] + PITCH * H * 4;
		point_tex(&S->t_under[i], S->tiles[i], SCE_GXM_TEXTURE_FORMAT_U8U8_00GR, PITCH, H);
		point_tex(&S->t_over[i], S->tiles[i] + PITCH * H * 2, SCE_GXM_TEXTURE_FORMAT_U8U8_00GR, PITCH, H);
		point_tex(&S->t_pens[i], S->pens[i], SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, 256, 16);
	}
	sceGxmDepthStencilSurfaceInit(&S->ds, SCE_GXM_DEPTH_STENCIL_FORMAT_S8D24, SCE_GXM_DEPTH_STENCIL_SURFACE_TILED, PITCH,
		S->depth, NULL);
	sceGxmDepthStencilSurfaceSetBackgroundDepth(&S->ds, 1.0f);
	return 0;
}

int rbx_m2gpu_start(void)
{
	rbx_m2gpu_end();
	S = calloc(1, sizeof(*S));
	if (!S)
		return -1;
	SceKernelFreeMemorySizeInfo fm;
	fm.size = sizeof(fm);
	s_short = sceKernelGetFreeMemorySize(&fm) >= 0 && fm.size_cdram < 48 * 1024 * 1024;
	s_far_kb = 0;
	const int r = start_memory();
	if (r < 0)
		RBX_LOG("m2gpu: out of memory (step %d)", -r);
	if (r < 0 || make_programs() < 0) {
		rbx_m2gpu_end();
		return -1;
	}
	S->ct = malloc(NTEX * sizeof(*S->ct));
	S->usedt = malloc(NTEX * sizeof(*S->usedt));
	S->dr = malloc(MAX_D * sizeof(*S->dr));
	S->tmp[0] = malloc(3u * 1024 * 1024);
	S->tmp[1] = malloc(3u * 1024 * 1024);
	S->gen_ = malloc(GEN * sizeof(gen));
	S->ix = malloc(MAX_I * sizeof(*S->ix));
	if (!S->gen_ || !S->ix) {
		rbx_m2gpu_end();
		return -1;
	}
	if (!S->ct || !S->usedt || !S->dr || !S->tmp[0] || !S->tmp[1]) {
		rbx_m2gpu_end();
		return -1;
	}
	if (S->pool)
		probe_swizzle();
	cache_clear();
	RBX_LOG("m2gpu: texture cache %u KB, %u KB in the main memory%s", S->pool ? (unsigned)(S->pool_size >> 10) : 0, s_far_kb,
		s_short ? " (CDRAM short)" : "");
	S->notif = sceGxmGetNotificationRegion() + NOTIF;
	*S->notif = 0;
	SceIoStat st;
	S->finish = sceIoGetstat("ux0:data/rebox/m2fin", &st) >= 0;   // (measuring: every frame waits for the GPU)
	S->on = 1;
	rbx_m2_set_gpu(draw);
	rbx_video_set_ext(ext_frame);
	RBX_LOG("m2gpu: on");
	return 0;
}

void rbx_m2gpu_end(void)
{
	if (!S)
		return;
	if (S->on) {
		rbx_m2_set_gpu(NULL);
		rbx_video_set_ext(NULL);
	}
	vita2d_wait_rendering_done();   // (sceGxmFinish under the shared lock)
	for (int i = 0; i < P_N; i++) {
		if (S->p[i].fp)
			sceGxmShaderPatcherReleaseFragmentProgram(S->patcher, S->p[i].fp);
		if (S->p[i].vp)
			sceGxmShaderPatcherReleaseVertexProgram(S->patcher, S->p[i].vp);
	}
	if (S->patcher)
		sceGxmShaderPatcherDestroy(S->patcher);
	for (int i = 0; i < P_N; i++) {
		free(S->p[i].vg);
		free(S->p[i].fg);
	}
	if (S->rt)
		sceGxmDestroyRenderTarget(S->rt);
	gfree(S->pbuf);
	ufree(S->pvu, 0);
	ufree(S->pfu, 1);
	for (int i = 0; i < NSHEET; i++)
		gfree(S->sheet[i]);
	gfree(S->depth);
	for (int i = 0; i < NOUT; i++)
		gfree(S->out[i]);
	for (int i = 0; i < NSET; i++) {
		gfree(S->geo[i]);
		gfree(S->color[i]);
		gfree(S->tiles[i]);
	}
	gfree(S->pool);
	free(S->ct);
	free(S->usedt);
	free(S->dr);
	free(S->tmp[0]);
	free(S->tmp[1]);
	free(S->gen_);
	free(S->ix);
	free(S->tag);
	free(S->fans);
	free(S);
	S = NULL;
}
