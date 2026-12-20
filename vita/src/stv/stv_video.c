// The ST-V GPU renderer's pictures on ReBOX's screen: output textures as vita2d textures, the frame handoff
// with the core (rbx_stv_gpu.h section 2) and video.c's hook (rbx_video_set_ext), the game start / end entry points.
// This file is part of ReBOX. GPL-2.0-or-later.
#include "stv/rbx_stv_gpu.h"
#include "stv/gx.h"

#include <string.h>

#include <vita2d.h>

#include "frontend/video.h"
#include "platform/log.h"

#ifdef RBX_STV_HAVE_VDP2
#include "stv/gvdp2.h"
#endif

// the core's side (section 2): weak until the ST-V core is in the build, so this file links without it and stays
// inert (every frame is the CPU texture's)
int rbx_stv_frame_slot(uint64_t k, int *w, int *h) __attribute__((weak));
void rbx_stv_gpu_frame(int slot, int w, int h) __attribute__((weak));
void rbx_stv_set_gpu(int on) __attribute__((weak));
void rbx_stv_set_renderer(const rbx_stv_renderer *r) __attribute__((weak));

// the renderer's output pictures: GxTex by slot (registered the first time each shows) and the vita2d textures
// wrapping them (not vita2d's memory blocks: never given to vita2d_free_texture)
static struct GxTex *s_slot_gx[RBX_STV_SLOTS];
static vita2d_texture s_slot_v2d[RBX_STV_SLOTS];
static int s_nslot;
static int s_on;   // the GPU path is on for the running game

static int slot_of(struct GxTex *t)
{
	for (int i = 0; i < s_nslot; i++)
		if (s_slot_gx[i] == t)
			return i;
	if (s_nslot == RBX_STV_SLOTS) {
		RBX_LOG("stv gpu: more output textures than %d", RBX_STV_SLOTS);
		return -1;
	}
	const int i = s_nslot++;
	s_slot_gx[i] = t;
	vita2d_texture *v = &s_slot_v2d[i];
	memset(v, 0, sizeof(*v));
	v->gxm_tex = t->tex;   // (a copy of the texture control words: the same memory)
	v->data_UID = v->palette_UID = v->depth_UID = -1;
	return i;
}

#ifdef RBX_STV_HAVE_VDP2
int stvc_prof_on(void) __attribute__((weak));   // (the core: the stv_prof switch)
// the renderer's own line every 60 GPU frames with stv_prof (ReST-V's perf / "gpuw" lines, main.c there; ReBOX
// had not printed them, so the GPU's share of a slow frame could not be seen): times in ms a frame. The "gpufinish"
// times only with ux0:data/rebox/stv/gpufinish (every pass waits for the GPU: slower, for the numbers only)
static void gpu_line(void)
{
	static unsigned n, s_gf, s_cf, s_var, s_rbg, s_rvar, s_sync, s_v1;
	if (!stvc_prof_on || !stvc_prof_on() || ++n < 60)
		return;
	gvdp2_stats g;
	gvdp2_get_stats(&g);
	const double k = 1.0 / (1000.0 * n);
	unsigned nl = 0;
	const unsigned kb = gx_lpddr_kb(&nl);
	RBX_LOG("stv gpu: frames %u cpu %u (why %x) var %u (v%u) | rbg %u var %u (why %x) | prep %.1f wait %.1f sync %u | core %.1f "
		"copy %.1f fill %.1f quad %.1f rbgprep %.1f v1build %.1f draw %.1f | gpufinish cmp %.1f nbg %.1f v1 %.1f (L %.1f %.1f %.1f "
		"%.1f %.1f) | v1 %u verts %u | qn %d %d %d %d | main memory %u KB",
		g.gpu_frames - s_gf, g.cpu_frames - s_cf, g.last_fallback_reason, g.var_frames - s_var, g.cmp_vi, g.rbg_layers - s_rbg,
		g.rbg_var_frames - s_rvar, g.rbg_why, g.t_prep_worker * k, g.t_prep_wait * k, g.prep_sync - s_sync, g.t_core * k,
		g.t_copy * k, g.t_fill * k, g.t_quad * k, g.t_rbgprep * k, g.t_v1build * k, g.t_draw * k, g.t_gpu * k, g.t_gpu_nbg * k,
		g.t_gpu_v1 * k, g.t_gpu_layer[0] * k, g.t_gpu_layer[1] * k, g.t_gpu_layer[2] * k, g.t_gpu_layer[3] * k,
		g.t_gpu_layer[4] * k, g.v1_gpu - s_v1, g.v1_verts / n, g.qn[0], g.qn[1], g.qn[2], g.qn[3], kb);
	s_gf = g.gpu_frames;
	s_cf = g.cpu_frames;
	s_var = g.var_frames;
	s_rbg = g.rbg_layers;
	s_rvar = g.rbg_var_frames;
	s_sync = g.prep_sync;
	s_v1 = g.v1_gpu;
	n = 0;
}
#endif

// gvdp2_draw_end, VBlank-in on the emulation thread: this frame is the GPU's
void rstv_video_frame_gpu(struct GxTex *tex, int w, int h)
{
	const int slot = tex ? slot_of(tex) : -1;
	if (slot >= 0 && rbx_stv_gpu_frame)
		rbx_stv_gpu_frame(slot, w, h);
#ifdef RBX_STV_HAVE_VDP2
	gpu_line();
#endif
}

struct vita2d_texture *rbx_stv_slot_texture(int slot, const void **pixels, int *stride)
{
	if (slot < 0 || slot >= s_nslot)
		return NULL;
	if (pixels)
		*pixels = s_slot_gx[slot]->data;
	if (stride)
		*stride = s_slot_gx[slot]->stride;
	return &s_slot_v2d[slot];
}

// video.c's hook: render sequence k
static int ext_frame(uint64_t k, RbxVideoExtFrame *f)
{
	if (!s_on || !rbx_stv_frame_slot)
		return 0;
	int w = 0, h = 0;
	const int slot = rbx_stv_frame_slot(k, &w, &h);
	const void *px = NULL;
	int stride = 0;
	vita2d_texture *t = slot >= 0 ? rbx_stv_slot_texture(slot, &px, &stride) : NULL;
	if (!t)
		return 0;
	static int s_lw, s_lh;   // (the picture's size in the log when it changes; the screen follows it)
	if (w != s_lw || h != s_lh) {
		s_lw = w;
		s_lh = h;
		RBX_LOG("stv gpu: picture %dx%d", w, h);
	}
	f->tex = t;
	f->pixels = px;
	f->stride = stride;
	f->w = w;
	f->h = h;
	return 1;
}

static void on_state_loaded(void)
{
#ifdef RBX_STV_HAVE_VDP2
	// the caches keyed by VRAM write stamps start again (as a game switch in ReST-V)
	gvdp2_game_end();
	gvdp2_game_start();
#endif
}
static const rbx_stv_renderer s_renderer = { on_state_loaded, on_state_loaded };

int stvc_supported(const char *set) __attribute__((weak));   // (the core: a set of the ST-V table)

int rbx_stv_gpu_game(const char *set)
{
#ifdef RBX_STV_HAVE_VDP2
	return set && rbx_stv_set_gpu && rbx_stv_frame_slot && stvc_supported && stvc_supported(set);
#else
	(void)set;
	return 0;
#endif
}

// the loading screen while the renderer starts: its steps and preloaded variants move the bar, and a
// shader compile (a first run: the base shaders, about a minute) runs on a helper thread while this redraws it
static void (*s_progress)(int permille);
static int s_progress_last;
static void progress_step(int permille)
{
	s_progress_last = permille;
	s_progress(permille);
}
static void progress_busy(void) { s_progress(s_progress_last); }

void rbx_stv_gpu_cache_version(const char *version)
{
	// ReST-V: a new app version starts with an empty shader cache (its shaders come from app0:stv_shaders/ or
	// are compiled once). Release builds only: a dev build's version changes with every commit
	if (!version || strstr(version, "-dev"))
		return;
	gx_cache_version(version);
}

int rbx_stv_gpu_game_start(const char *set, void (*progress)(int permille))
{
	(void)progress;
	s_on = 0;
#ifdef RBX_STV_HAVE_VDP2
	if (!rbx_stv_gpu_game(set))
		return -1;   // (another board, or no ST-V core in this build)
	static int s_started;   // (gvdp2_init once a run, gvdp2_game_start for the games after it)
	if (gx_init(1) != 0)
		return -1;
	extern void (*gvdp2_progress)(int permille);
	gvdp2_set_game(set);
	s_progress = progress;
	s_progress_last = 0;
	gvdp2_progress = progress ? progress_step : NULL;
	gx_set_busy(progress ? progress_busy : NULL);
	const int rc = s_started ? gvdp2_game_start() : gvdp2_init();
	gx_set_busy(NULL);
	gvdp2_progress = NULL;
	s_progress = NULL;
	if (rc != 0) {
		RBX_LOG("stv gpu: renderer init failed (shader compiler %s): CPU path", gx_compiler_ok() ? "ok" : "missing");
		rbx_stv_set_gpu(0);
		return -1;
	}
	s_started = 1;
	s_on = 1;
	rbx_stv_set_renderer(&s_renderer);
	rbx_stv_set_gpu(1);
	rbx_video_set_ext(ext_frame);
	{
		unsigned n = 0;
		const unsigned kb = gx_lpddr_kb(&n);
		RBX_LOG("stv gpu: on for %s (renderer textures in main memory: %u, %u KB)", set, n, kb);
	}
	return 0;
#else
	(void)set;
	(void)s_renderer;
	(void)ext_frame;
	(void)progress_step;
	(void)progress_busy;
	return -1;
#endif
}

void rbx_stv_gpu_game_end(void)
{
	if (!s_on)
		return;
	rbx_video_set_ext(NULL);
#ifdef RBX_STV_HAVE_VDP2
	gvdp2_game_end();
#endif
	if (rbx_stv_set_gpu)
		rbx_stv_set_gpu(0);
	if (rbx_stv_set_renderer)
		rbx_stv_set_renderer(NULL);
	s_on = 0;
}
