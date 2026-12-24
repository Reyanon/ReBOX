// Direct sceGxm backend for the ST-V GPU renderer.
// From ReST-V vita/src/video/gx.c (the ReST-V project); ReBOX changes: the GXM context is
// vita2d's (vita2d_get_context), no display buffers or display queue of its own (vita2d shows the frame), its own
// shader patcher (vita2d's is far too small for the composition variants), a frame fence of its own
// through a GXM notification on its offscreen scenes, and every scene under rbx_gxm_lock (shared with vita2d's scenes,
// gxlock.c).
// This file is part of ReBOX. GPL-2.0-or-later.
#include "stv/gx.h"
#include "stv/gxlock.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <psp2/io/dirent.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/threadmgr.h>
#include <vita2d.h>
#include <vitashark.h>

#include "platform/log.h"

#define RT_W 512
#define RT_H 256
#define NSET 3                     // frames of temp memory in rotation (the fence keeps the GPU within 2 frames)
#define TEMP_SEG (6 * 1024 * 1024) // per-frame temp memory (vertices, indices)
#define SHADER_DIR "ux0:data/rebox/stv/shaders"
#define STV_DIR "ux0:data/rebox/stv"
// the notification word used for the fence: vita2d uses none; ReBOX uses none elsewhere (one word of the region's 512)
#define NOTIF_INDEX 64

#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((a) - 1))

static SceGxmContext *s_ctx;
static SceGxmShaderPatcher *s_patcher;
static SceGxmRenderTarget *s_rt_tex;
static SceGxmRenderTarget *s_slots[32];   // (by slot number: gx_begin may replace one)
static volatile unsigned int *s_notif;
static unsigned int s_submitted;   // frames ended with at least one scene (gx_frame_end)
static int s_frame_scenes;         // scenes in the frame being built
static int s_frame_ready;          // already waited on this frame's fence?
static uint8_t *s_temp_base;
static int s_temp_off;
static int s_in_scene;
static void *s_vbuf, *s_fbuf;      // reserved default uniform buffers
static uint16_t *s_seq;
static int s_shark_ok;
static int s_inited;

// ---- memory ----

static void *gpu_alloc(SceKernelMemBlockType type, unsigned size, SceGxmMemoryAttribFlags attr, SceUID *out_uid)
{
	size = (type == SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW) ? ALIGN(size, 256 * 1024) : ALIGN(size, 4 * 1024);
	SceUID uid = sceKernelAllocMemBlock("rbx_stv_gpu", type, size, NULL);
	if (uid < 0)
		return NULL;
	void *mem = NULL;
	int r = sceKernelGetMemBlockBase(uid, &mem);
	if (r >= 0 && mem)
		r = sceGxmMapMemory(mem, size, attr);
	if (r < 0 || !mem) {
		RBX_LOG("gx: GPU memory setup failed (%08x, %u bytes)", r, size);
		sceKernelFreeMemBlock(uid);
		return NULL;
	}
	if (out_uid)
		*out_uid = uid;
	return mem;
}

static void *usse_alloc(unsigned size, int fragment, unsigned *offset)
{
	size = ALIGN(size, 4 * 1024);
	SceUID uid = sceKernelAllocMemBlock("rbx_stv_usse", SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, size, NULL);
	if (uid < 0)
		return NULL;
	void *mem = NULL;
	int r = sceKernelGetMemBlockBase(uid, &mem);
	if (r >= 0 && mem)
		r = fragment ? sceGxmMapFragmentUsseMemory(mem, size, offset)
		             : sceGxmMapVertexUsseMemory(mem, size, offset);
	if (r < 0 || !mem) {
		RBX_LOG("gx: %s USSE memory setup failed (%08x, %u bytes)", fragment ? "fragment" : "vertex", r, size);
		sceKernelFreeMemBlock(uid);
		return NULL;
	}
	return mem;
}

static void *patcher_host_alloc(void *user, unsigned int size)
{
	(void)user;
	return malloc(size);
}

static void patcher_host_free(void *user, void *mem)
{
	(void)user;
	free(mem);
}

static int make_rt(int w, int h, int scenes, SceGxmRenderTarget **rt)
{
	SceGxmRenderTargetParams p;
	memset(&p, 0, sizeof(p));
	p.width = (uint16_t)w;
	p.height = (uint16_t)h;
	p.scenesPerFrame = (uint16_t)scenes;
	p.multisampleMode = SCE_GXM_MULTISAMPLE_NONE;
	p.driverMemBlock = -1;
	return sceGxmCreateRenderTarget(&p, rt);
}

// ReST-V: a new app version starts with an empty shader cache (SHADER_DIR/version names the version the
// cache belongs to); the old one is renamed at once and deleted by a low-priority thread
static int cache_delete_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	char path[160];
	int n = 0;
	const SceUID d = sceIoDopen(SHADER_DIR "_old");
	if (d >= 0) {
		SceIoDirent e;
		while (sceIoDread(d, &e) > 0) {
			if (SCE_S_ISDIR(e.d_stat.st_mode))
				continue;
			snprintf(path, sizeof(path), SHADER_DIR "_old/%s", e.d_name);
			if (sceIoRemove(path) >= 0)
				n++;
		}
		sceIoDclose(d);
	}
	sceIoRmdir(SHADER_DIR "_old");
	RBX_LOG("gx: old shader cache deleted (%d files)", n);
	return sceKernelExitDeleteThread(0);
}
void gx_cache_version(const char *version)
{
	char path[160], old[64] = "";
	sceIoMkdir(STV_DIR, 0777);   // (a first start: the new folder below needs its parent)
	snprintf(path, sizeof(path), SHADER_DIR "/version");
	FILE *f = fopen(path, "r");
	if (f) {
		if (!fgets(old, sizeof(old), f))
			old[0] = 0;
		fclose(f);
		old[strcspn(old, "\r\n")] = 0;
	}
	if (strcmp(old, version)) {
		sceIoRmdir(SHADER_DIR "_old");
		if (sceIoRename(SHADER_DIR, SHADER_DIR "_old") < 0)
			RBX_LOG("gx: shader cache rename failed");
		sceIoMkdir(SHADER_DIR, 0777);
		snprintf(path, sizeof(path), SHADER_DIR "/version");
		f = fopen(path, "w");
		if (f) {
			fprintf(f, "%s\n", version);
			fclose(f);
		}
		RBX_LOG("gx: shader cache of %s set aside for %s", old[0] ? old : "an older version", version);
	}
	SceIoStat st;
	if (sceIoGetstat(SHADER_DIR "_old", &st) >= 0) {
		const SceUID t = sceKernelCreateThread("rbx_shdel", cache_delete_thread, 191, 0x2000, 0, 0, NULL);
		if (t >= 0)
			sceKernelStartThread(t, 0, NULL);
	}
}

// after vita2d_init (main thread). vsync: unused (vita2d's display queue paces the screen)
int gx_init(int vsync)
{
	(void)vsync;
	if (s_inited)
		return 0;
	s_ctx = vita2d_get_context();
	if (!s_ctx) {
		RBX_LOG("gx: no vita2d context");
		return -1;
	}
	// shader patcher of its own (at 256 KB each, fragment program registration failed with 805b0024)
	const unsigned pbuf = 1024 * 1024, pvu = 512 * 1024, pfu = 2048 * 1024;
	SceGxmShaderPatcherParams pp;
	memset(&pp, 0, sizeof(pp));
	pp.hostAllocCallback = patcher_host_alloc;
	pp.hostFreeCallback = patcher_host_free;
	pp.bufferMem = gpu_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, pbuf, SCE_GXM_MEMORY_ATTRIB_READ, NULL);
	pp.bufferMemSize = pbuf;
	pp.vertexUsseMem = usse_alloc(pvu, 0, &pp.vertexUsseOffset);
	pp.vertexUsseMemSize = pvu;
	pp.fragmentUsseMem = usse_alloc(pfu, 1, &pp.fragmentUsseOffset);
	pp.fragmentUsseMemSize = pfu;
	if (!pp.bufferMem || !pp.vertexUsseMem || !pp.fragmentUsseMem) {
		RBX_LOG("gx: shader patcher memory failed");
		return -1;
	}
	int r = sceGxmShaderPatcherCreate(&pp, &s_patcher);
	if (r < 0) {
		RBX_LOG("gx: sceGxmShaderPatcherCreate %08x", r);
		return -1;
	}
	if (make_rt(RT_W, RT_H, 8, &s_rt_tex) < 0) {
		RBX_LOG("gx: render target failed");
		return -1;
	}
	s_notif = sceGxmGetNotificationRegion() + NOTIF_INDEX;
	*s_notif = 0;
	s_submitted = 0;
	s_temp_base = (uint8_t *)gpu_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, TEMP_SEG * NSET, SCE_GXM_MEMORY_ATTRIB_READ, NULL);
	s_seq = (uint16_t *)gpu_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, 65536 * 2, SCE_GXM_MEMORY_ATTRIB_READ, NULL);
	if (!s_temp_base || !s_seq)
		return -1;
	for (int i = 0; i < 65536; i++)
		s_seq[i] = (uint16_t)i;

	// shader compiler (libshacccg: the user's ur0:data/external/libshacccg.suprx, as ReST-V)
	shark_set_allocators(malloc, free); // without this, compile fails with "fatal internal error"
	s_shark_ok = shark_init(NULL) >= 0;
	if (!s_shark_ok)
		s_shark_ok = shark_init("ur0:data/external/libshacccg.suprx") >= 0;
	sceIoMkdir(STV_DIR, 0777);
	sceIoMkdir(SHADER_DIR, 0777);
	s_inited = 1;
	RBX_LOG("gx: init ok on vita2d's context (shader compiler %s)", s_shark_ok ? "ok" : "missing");
	return 0;
}

int gx_compiler_ok(void) { return s_shark_ok; }

void gx_shutdown(void)
{
	gx_finish();
}

// ---- textures ----

// all textures and render targets in CDRAM (GPU bandwidth). If ux0:data/rebox/stv/nocdram exists, only those marked GX_CDRAM
static int s_cdram_all = -1;
static unsigned s_lpddr_kb, s_lpddr_n;   // (textures meant for CDRAM that went to main memory)
unsigned gx_lpddr_kb(unsigned *n)
{
	if (n)
		*n = s_lpddr_n;
	return s_lpddr_kb;
}

static int slot_scenes(int slot) { return slot == 7 || slot == 8 || slot == 28 ? 8 : 1; }

GxTex *gx_tex(int w, int h, int fmt, int linear, int rt)
{
	GxTex *t = (GxTex *)calloc(1, sizeof(GxTex));
	if (!t)
		return NULL;
	if (s_cdram_all < 0) {
		SceUID fd = sceIoOpen(STV_DIR "/nocdram", SCE_O_RDONLY, 0);
		s_cdram_all = fd < 0;
		if (fd >= 0)
			sceIoClose(fd);
		RBX_LOG("gx: textures in %s", s_cdram_all ? "CDRAM" : "LPDDR (GX_CDRAM only)");
	}
	int cdram = (fmt & GX_CDRAM) != 0 || s_cdram_all;
	const int noclear = (fmt & GX_NOCLEAR) != 0;
	fmt &= ~(GX_CDRAM | GX_NOCLEAR);
	t->w = ALIGN(w, 8);
	t->h = h;
	t->bpp = fmt == GX_L8 ? 1 : 4;
	t->stride = t->w * t->bpp;
	t->rt = rt;
	t->data = NULL;
	if (cdram)
		t->data = (uint8_t *)gpu_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, t->stride * h, SCE_GXM_MEMORY_ATTRIB_RW, NULL);
	if (!t->data) {   // (CDRAM full beside vita2d and the other boards' pools: uncached main memory)
		t->data = (uint8_t *)gpu_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, t->stride * h,
			rt ? SCE_GXM_MEMORY_ATTRIB_RW : SCE_GXM_MEMORY_ATTRIB_READ, NULL);
		// a texture the GPU wanted in CDRAM that went to main memory (slower to draw into and read): in the log,
		// and summed for the "stv gpu" line. ReST-V had the CDRAM to itself; in ReBOX the list's UI holds ~36 MB of it
		// and the renderer's ~44 MB stay for the run, so a later ST-V game can run short (rsgun after cottonbm: 6 MB)
		if (t->data && cdram) {
			const unsigned kb = (unsigned)(ALIGN(t->stride * h, 4 * 1024) / 1024);
			s_lpddr_kb += kb;
			s_lpddr_n++;
			RBX_LOG("gx: texture %dx%d (%u KB, slot %d) in main memory: CDRAM full (%u KB so far)", w, h, kb, rt, s_lpddr_kb);
		}
	}
	if (!t->data) {
		RBX_LOG("gx: texture %dx%d alloc failed", w, h);
		free(t);
		return NULL;
	}
	if (!noclear)
		memset(t->data, 0, t->stride * h);
	sceGxmTextureInitLinear(&t->tex, t->data, fmt == GX_L8 ? SCE_GXM_TEXTURE_FORMAT_R8 : SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR,
		t->w, h, 0);
	const SceGxmTextureFilter f = linear ? SCE_GXM_TEXTURE_FILTER_LINEAR : SCE_GXM_TEXTURE_FILTER_POINT;
	sceGxmTextureSetMinFilter(&t->tex, f);
	sceGxmTextureSetMagFilter(&t->tex, f);
	sceGxmTextureSetUAddrMode(&t->tex, SCE_GXM_TEXTURE_ADDR_CLAMP);
	sceGxmTextureSetVAddrMode(&t->tex, SCE_GXM_TEXTURE_ADDR_CLAMP);
	if (rt) {
		sceGxmColorSurfaceInit(&t->surf, SCE_GXM_COLOR_FORMAT_A8B8G8R8, SCE_GXM_COLOR_SURFACE_LINEAR,
			SCE_GXM_COLOR_SURFACE_SCALE_NONE, SCE_GXM_OUTPUT_REGISTER_SIZE_32BIT, t->w, h, t->w, t->data);
		// rt = slot number (1..31): textures in the same slot share a render target (1 scene per slot per frame).
		// Slots: 1~5 batch layers, 6 composite output, 7/8 VDP1, 9~13 layer cache, 14+ planes
		const int slot = rt & 31;
		if (!s_slots[slot]) {
			// (the VDP1 framebuffers 7/8 and their snapshot 28 are begun again after every snapshot: several scenes a frame)
			const int rr = make_rt(t->w, h, slot_scenes(slot), &s_slots[slot]);
			RBX_LOG("gx: render target slot %d %dx%d -> %08x", slot, t->w, h, rr);
			if (rr < 0)
				s_slots[slot] = s_rt_tex;
		}
		t->target = s_slots[slot];
	}
	return t;
}

void gx_tex_free(GxTex *t)
{
	if (!t)
		return;
	const SceUID uid = sceKernelFindMemBlockByAddr(t->data, 0);
	sceGxmUnmapMemory(t->data);
	if (uid >= 0)
		sceKernelFreeMemBlock(uid);
	free(t);
}

void gx_tex_filter(GxTex *t, int linear)
{
	const SceGxmTextureFilter f = linear ? SCE_GXM_TEXTURE_FILTER_LINEAR : SCE_GXM_TEXTURE_FILTER_POINT;
	sceGxmTextureSetMinFilter(&t->tex, f);
	sceGxmTextureSetMagFilter(&t->tex, f);
}

void gx_tex_repeat_u(GxTex *t)
{
	sceGxmTextureSetUAddrMode(&t->tex, SCE_GXM_TEXTURE_ADDR_REPEAT);
}

// ---- shaders ----

static void shark_log(const char *msg, shark_log_level level, int line)
{
	(void)msg;
	(void)level;
	(void)line;
	RBX_LOG("gx: shader %d line %d: %s", (int)level, line, msg);
}

// Cg source -> GXP. Cached in SHADER_DIR/<hash>.gxp
static const SceGxmProgram *compile(const char *src, int fragment);
static const SceGxmProgram *compile_uncached(const char *src, int fragment, uint32_t h);
const void *gx_compile(const char *src, int fragment) { return compile(src, fragment); }

// only a few vertex shaders, looked up on every variant registration: kept in memory
static struct { uint32_t h; const SceGxmProgram *p; } s_vcache[16];
static int s_nvcache;
static volatile int s_vcache_lock;

static const SceGxmProgram *compile(const char *src, int fragment)
{
	uint32_t h = 2166136261u;
	for (const char *p = src; *p; p++)
		h = (h ^ (uint8_t)*p) * 16777619u;
	h ^= fragment ? 0x9E3779B9u : 0x85EBCA6Bu;
	if (!fragment) {
		const SceGxmProgram *hit = NULL;
		while (__sync_lock_test_and_set(&s_vcache_lock, 1))
			;
		for (int i = 0; i < s_nvcache; i++)
			if (s_vcache[i].h == h)
				hit = s_vcache[i].p;
		__sync_lock_release(&s_vcache_lock);
		if (hit)
			return hit;
		const SceGxmProgram *p = compile_uncached(src, fragment, h);
		if (p) {
			while (__sync_lock_test_and_set(&s_vcache_lock, 1))
				;
			if (s_nvcache < 16) {
				s_vcache[s_nvcache].h = h;
				s_vcache[s_nvcache].p = p;
				s_nvcache++;
			}
			__sync_lock_release(&s_vcache_lock);
		}
		return p;
	}
	return compile_uncached(src, fragment, h);
}

// ReST-V: while the loading screen is up (gx_busy_cb set), a compile runs on a helper thread and the caller
// calls gx_busy_cb about every 50 ms
void (*gx_busy_cb)(void);
volatile int gx_compiling;
static SceUID s_busy_thread_owner = -1;
void gx_set_busy(void (*cb)(void))
{
	gx_busy_cb = cb;
	s_busy_thread_owner = cb ? sceKernelGetThreadId() : -1;
}
struct ShJob { const char *src; uint32_t size; int fragment; SceGxmProgram *prog; };
static int shark_job(SceSize args, void *argp)
{
	struct ShJob *j = *(struct ShJob **)argp;
	(void)args;
	j->prog = shark_compile_shader_extended(j->src, &j->size, j->fragment ? SHARK_FRAGMENT_SHADER : SHARK_VERTEX_SHADER,
		SHARK_OPT_FAST, 1, 0, 1);
	return 0;
}
static SceGxmProgram *shark_compile_busy(const char *src, uint32_t *size, int fragment)
{
	if (gx_busy_cb && sceKernelGetThreadId() == s_busy_thread_owner) {
		struct ShJob j = { src, *size, fragment, NULL }, *jp = &j;
		SceUID t = sceKernelCreateThread("rbx_shjob", shark_job, 160, 0x400000, 0, SCE_KERNEL_CPU_MASK_USER_2, NULL);
		if (t >= 0 && sceKernelStartThread(t, sizeof(jp), &jp) >= 0) {
			gx_compiling = 1;
			for (;;) {
				SceUInt to = 50000;
				if (sceKernelWaitThreadEnd(t, NULL, &to) >= 0)
					break;
				gx_busy_cb();
			}
			sceKernelDeleteThread(t);
			gx_compiling = 0;
			*size = j.size;
			return j.prog;
		}
		if (t >= 0)
			sceKernelDeleteThread(t);
	}
	return shark_compile_shader_extended(src, size, fragment ? SHARK_FRAGMENT_SHADER : SHARK_VERTEX_SHADER, SHARK_OPT_FAST, 1, 0, 1);
}

static const SceGxmProgram *compile_uncached(const char *src, int fragment, uint32_t h)
{
	char path[96], pk[96];
	snprintf(path, sizeof(path), SHADER_DIR "/%08x.gxp", (unsigned)h);
	snprintf(pk, sizeof(pk), "app0:stv_shaders/%08x.gxp", (unsigned)h);
	FILE *f = fopen(pk, "rb"); // the shaders shipped compiled first: most are there, and the name is the source's hash
	if (!f)
		f = fopen(path, "rb");
	if (f) {
		fseek(f, 0, SEEK_END);
		long n = ftell(f);
		fseek(f, 0, SEEK_SET);
		void *buf = n > 0 ? malloc(n) : NULL;
		const int ok = buf && fread(buf, 1, n, f) == (size_t)n;
		fclose(f);
		if (ok && sceGxmProgramCheck((const SceGxmProgram *)buf) == 0)
			return (const SceGxmProgram *)buf;
		free(buf);
	}
	if (!s_shark_ok)
		return NULL;
	shark_install_log_cb(shark_log);
	uint32_t size = (uint32_t)strlen(src); // in: source length, out: GXP size
	SceGxmProgram *prog = shark_compile_busy(src, &size, fragment);
	if (!prog || !size) {
		shark_clear_output();
		RBX_LOG("gx: compile failed (%s)", fragment ? "fragment" : "vertex");
		return NULL;
	}
	void *copy = malloc(size);
	if (!copy) {
		shark_clear_output();
		return NULL;
	}
	memcpy(copy, prog, size);
	shark_clear_output();
	f = fopen(path, "wb");
	if (f) {
		fwrite(copy, 1, size, f);
		fclose(f);
	}
	return (const SceGxmProgram *)copy;
}

GxProg *gx_prog(const char *vs_src, const char *fs_src, const GxAttr *attrs, int nattr, int stride, int blend)
{
	const SceGxmProgram *vg = compile(vs_src, 0), *fg = vg ? compile(fs_src, 1) : NULL;
	if (!vg || !fg)
		return NULL;
	return gx_prog_bin(vg, fg, attrs, nattr, stride, blend);
}

GxProg *gx_prog_bin(const void *vgp, const void *fgp, const GxAttr *attrs, int nattr, int stride, int blend)
{
	const SceGxmProgram *vg = (const SceGxmProgram *)vgp, *fg = (const SceGxmProgram *)fgp;
	if (!vg || !fg || !s_patcher)
		return NULL;
	SceGxmShaderPatcherId vid, fid;
	if (sceGxmShaderPatcherRegisterProgram(s_patcher, vg, &vid) < 0 || sceGxmShaderPatcherRegisterProgram(s_patcher, fg, &fid) < 0)
		return NULL;
	SceGxmVertexAttribute va[16];
	for (int i = 0; i < nattr && i < 16; i++) {
		const SceGxmProgramParameter *p = sceGxmProgramFindParameterByName(vg, attrs[i].name);
		if (!p) {
			RBX_LOG("gx: attribute %s not found", attrs[i].name);
			return NULL;
		}
		va[i].streamIndex = 0;
		va[i].offset = (uint16_t)attrs[i].offset;
		va[i].format = (uint8_t)attrs[i].fmt;
		va[i].componentCount = (uint8_t)attrs[i].count;
		va[i].regIndex = (uint16_t)sceGxmProgramParameterGetResourceIndex(p);
	}
	SceGxmVertexStream vs;
	vs.stride = (uint16_t)stride;
	vs.indexSource = SCE_GXM_INDEX_SOURCE_INDEX_16BIT;
	GxProg *g = (GxProg *)calloc(1, sizeof(GxProg));
	if (!g)
		return NULL;
	g->vgxp = vg;
	g->fgxp = fg;
	int r = sceGxmShaderPatcherCreateVertexProgram(s_patcher, vid, va, nattr, &vs, 1, &g->vp);
	if (r < 0) {
		RBX_LOG("gx: vertex program %08x", r);
		free(g);
		return NULL;
	}
	SceGxmBlendInfo bi;
	memset(&bi, 0, sizeof(bi));
	bi.colorMask = SCE_GXM_COLOR_MASK_ALL;
	bi.colorFunc = SCE_GXM_BLEND_FUNC_ADD;
	bi.alphaFunc = SCE_GXM_BLEND_FUNC_ADD;
	bi.colorSrc = blend == GX_BLEND_PREMUL || blend == GX_BLEND_ADD ? SCE_GXM_BLEND_FACTOR_ONE : SCE_GXM_BLEND_FACTOR_SRC_ALPHA;
	bi.colorDst = blend == GX_BLEND_ADD ? SCE_GXM_BLEND_FACTOR_ONE : SCE_GXM_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
	bi.alphaSrc = SCE_GXM_BLEND_FACTOR_ONE;
	bi.alphaDst = SCE_GXM_BLEND_FACTOR_ZERO;
	r = sceGxmShaderPatcherCreateFragmentProgram(s_patcher, fid, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4, SCE_GXM_MULTISAMPLE_NONE,
		blend != GX_BLEND_NONE ? &bi : NULL, vg, &g->fp);
	if (r < 0) {
		RBX_LOG("gx: fragment program %08x", r);
		free(g);
		return NULL;
	}
	g->vbuf = sceGxmProgramGetDefaultUniformBufferSize(vg) > 0;
	g->fbuf = sceGxmProgramGetDefaultUniformBufferSize(fg) > 0;
	return g;
}

GxParam gx_param(const GxProg *p, const char *name)
{
	GxParam u;
	memset(&u, 0, sizeof(u));
	u.p = sceGxmProgramFindParameterByName(p->fgxp, name);
	if (!u.p) {
		u.p = sceGxmProgramFindParameterByName(p->vgxp, name);
		u.vertex = 1;
	}
	if (u.p)
		u.index = sceGxmProgramParameterGetResourceIndex(u.p);
	else
		RBX_LOG("gx: parameter %s not found", name);
	return u;
}

// ---- frames / scenes ----

// the context is shared with vita2d and with the renderer's own worker: gx_lock is rbx_gxm_lock (recursive), held by
// vita2d's scenes too (gxlock.c). Temp memory allocation under a short spinlock
static volatile int s_templock;
static void spin_lock(volatile int *l)
{
	int n = 0;
	while (__sync_lock_test_and_set(l, 1))
		if (++n > 64)
			sceKernelDelayThread(10);
}
static void spin_unlock(volatile int *l) { __sync_lock_release(l); }
void gx_lock(void) { rbx_gxm_lock(); }
void gx_unlock(void) { rbx_gxm_unlock(); }

static void ensure_frame_locked(void);
static volatile unsigned s_gpu_wait_us;
unsigned gx_gpu_wait_us(void) { return s_gpu_wait_us; }
static void ensure_frame(void)
{
	spin_lock(&s_templock);
	ensure_frame_locked();
	spin_unlock(&s_templock);
}
// every scene of frame f writes f + 1 to the notification word when the GPU is done with it. Starting frame
// s_submitted, the resources of frame s_submitted - 3 (the same of NSET) must be free: some scene of frame
// s_submitted - 2 done (scenes complete in order)
static void ensure_frame_locked(void)
{
	if (s_frame_ready)
		return;
	int waited = 0;
	while (s_submitted >= 2 && *s_notif + 1 < s_submitted) {
		sceKernelDelayThread(100);
		s_gpu_wait_us += 100;
		if (++waited == 20000) // 2 s
			RBX_LOG("gx: GPU stalled? completed %u submitted %u", *s_notif, s_submitted);
	}
	s_temp_off = 0;
	s_frame_ready = 1;
}

void gx_frame_begin(void)
{
	ensure_frame();
}

// the frame's GPU work is all submitted: the next gx_frame_begin / gx_temp starts the next frame. A frame without a
// scene does not count (nothing of it for the GPU to finish)
void gx_frame_end(void)
{
	spin_lock(&s_templock);
	if (s_frame_scenes) {
		s_submitted++;
		s_frame_ready = 0;
		s_frame_scenes = 0;
	}
	spin_unlock(&s_templock);
}

// scenes are only offscreen (texture targets): vita2d draws the screen. Call between gx_lock and gx_unlock
// 0, or a negative error: no scene is open then, and what was meant to be drawn is not in the texture
static int begin_scene(GxTex *t)
{
	return sceGxmBeginScene(s_ctx, 0, t->target, NULL, NULL, NULL, &t->surf, NULL);
}
int gx_begin(GxTex *target)
{
	ensure_frame();
	if (!target || !target->target) {
		RBX_LOG("gx: begin without a texture target");
		return -1;
	}
	const int slot = target->rt & 31;
	if (s_slots[slot])
		target->target = s_slots[slot];   // (replaced since this texture was made)
	int r = begin_scene(target);
	if (r < 0) {
		// the driver has no room for the scene: once more when the GPU is idle. Without a scene nothing may be drawn
		const int first = r;
		sceGxmFinish(s_ctx);
		r = begin_scene(target);
		// still refused with the GPU idle: the render target itself no longer works (seen after game switches: every
		// scene of a slot failed, its layer kept the previous game's picture). Made again, the idle GPU does not use it
		int step = 2;
		if (r < 0 && target->target != s_rt_tex) {
			SceGxmRenderTarget *rt = NULL;
			const int made = make_rt(target->w, target->h, slot_scenes(slot), &rt);
			if (made >= 0) {
				sceGxmDestroyRenderTarget(target->target);
				target->target = s_slots[slot] = rt;
				r = begin_scene(target);
				step = 3;
			} else
				RBX_LOG("gx: render target slot %d not made again: %08x", slot, made);
		}
		if (r < 0 && target->target != s_rt_tex && target->w <= RT_W && target->h <= RT_H) {
			SceGxmRenderTarget *own = target->target;
			target->target = s_rt_tex;   // (the shared one, for this scene only)
			r = begin_scene(target);
			step = 4;
			if (r < 0)
				target->target = own;
		}
		static int logged;
		if (logged < 40) {
			logged++;
			RBX_LOG("gx: begin scene (texture %dx%d, slot %d) %08x, try %d: %08x", target->w, target->h, target->rt, first, step, r);
		}
		if (r < 0)
			return r;
	}
	// textures with their own render target use their full size
	const int w = (target->target != s_rt_tex || target->w < RT_W) ? target->w : RT_W;
	const int h = (target->target != s_rt_tex || target->h < RT_H) ? target->h : RT_H;
	// screen line 0 = NDC y -1 (shaders build coords with this rule). GXM resets the viewport at sceGxmEndScene, so
	// vita2d's next scene gets its default again (vitaGL sets it after every sceGxmBeginScene for that reason)
	sceGxmSetViewport(s_ctx, w * 0.5f, w * 0.5f, h * 0.5f, h * 0.5f, 0.5f, 0.5f);
	sceGxmSetRegionClip(s_ctx, SCE_GXM_REGION_CLIP_OUTSIDE, 0, 0, w - 1, h - 1);
	sceGxmSetFrontDepthFunc(s_ctx, SCE_GXM_DEPTH_FUNC_ALWAYS);
	sceGxmSetFrontDepthWriteEnable(s_ctx, SCE_GXM_DEPTH_WRITE_DISABLED);
	s_in_scene = 1;
	return 0;
}

void gx_end(void)
{
	if (!s_in_scene)
		return;
	SceGxmNotification n;
	n.address = s_notif;
	n.value = s_submitted + 1;
	const int r = sceGxmEndScene(s_ctx, NULL, &n);
	static int logged;
	if (r < 0 && logged < 5) {
		logged++;
		RBX_LOG("gx: end scene %08x", r);
	}
	s_in_scene = 0;
	s_frame_scenes++;
}

void gx_finish(void)
{
	if (!s_ctx)
		return;
	rbx_gxm_lock();
	sceGxmFinish(s_ctx);
	rbx_gxm_unlock();
}

int gx_frame_number(void)
{
	return (int)s_submitted;
}

// ---- drawing ----

void gx_use(const GxProg *p)
{
	sceGxmSetVertexProgram(s_ctx, p->vp);
	sceGxmSetFragmentProgram(s_ctx, p->fp);
	s_vbuf = s_fbuf = NULL;
	if (p->vbuf)
		sceGxmReserveVertexDefaultUniformBuffer(s_ctx, &s_vbuf);
	if (p->fbuf)
		sceGxmReserveFragmentDefaultUniformBuffer(s_ctx, &s_fbuf);
}

void gx_set4(GxParam u, const float *v)
{
	void *buf = u.vertex ? s_vbuf : s_fbuf;
	if (u.p && buf)
		sceGxmSetUniformDataF(buf, u.p, 0, 4, v);
}

void gx_set_tex(GxParam sampler, const GxTex *t)
{
	if (sampler.p && t)
		sceGxmSetFragmentTexture(s_ctx, sampler.index, &t->tex);
}

void *gx_temp(int bytes)
{
	spin_lock(&s_templock);
	ensure_frame_locked();
	bytes = ALIGN(bytes, 16);
	if (s_temp_off + bytes > TEMP_SEG) {
		spin_unlock(&s_templock);
		RBX_LOG("gx: temp memory exhausted (%d)", bytes);
		return NULL;
	}
	void *p = s_temp_base + (s_submitted % NSET) * TEMP_SEG + s_temp_off;
	s_temp_off += bytes;
	spin_unlock(&s_templock);
	return p;
}

void gx_draw(SceGxmPrimitiveType prim, const void *vertices, const uint16_t *indices, int count)
{
	if (!s_in_scene)
		return;
	sceGxmSetVertexStream(s_ctx, 0, vertices);
	const int r = sceGxmDraw(s_ctx, prim, SCE_GXM_INDEX_FORMAT_U16, indices, count);
	static int logged;
	if (r < 0 && logged < 5) {
		logged++;
		RBX_LOG("gx: draw %08x (count %d, scene %d)", r, count, s_in_scene);
	}
}

void *gx_static(int bytes)
{
	return gpu_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_RW_UNCACHE, (unsigned)bytes, SCE_GXM_MEMORY_ATTRIB_READ, NULL);
}

const uint16_t *gx_seq_indices(int count)
{
	(void)count;
	return s_seq;
}
