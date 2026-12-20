/*  ReBOX glue of the ST-V core: what ReST-V's frontends gave the core (the core lists, the Yui callbacks,
    the sound output) and the stv_rbx.h API the board driver uses. Started the way ReST-V's PC harness and Vita
    frontend start it (tools/harness/main.c, vita/src/frontend/emu.c there), the ROMs from the ReBOX core's regions.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "stv_rbx.h"
#include "stv_gpu.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cdbase.h"
#include "cs0.h"
#include "eeprom.h"
#include "m68kcore.h"
#include "memory.h"
#include "peripheral.h"
#include "scsp.h"
#include "sh2core.h"
#include "sh2int.h"
#include "stv.h"
#include "stvio.h"
#include "vidsoft.h"
#include "yabause.h"
#include "yui.h"
#include "rstv_jit.h"
#include "rstv_prof.h"

// ---- the core lists (the frontend's in Yabause) ----
#ifdef RSTV_DYNAREC
extern SH2Interface_struct SH2Dyn;
SH2Interface_struct *SH2CoreList[] = { &SH2Interpreter, &SH2Dyn, NULL };
#else
SH2Interface_struct *SH2CoreList[] = { &SH2Interpreter, NULL };
#endif
PerInterface_struct *PERCoreList[] = { &PERDummy, NULL };
CDInterface *CDCoreList[] = { &DummyCD, NULL };
VideoInterface_struct *VIDCoreList[] = { &VIDSoft, NULL };
M68K_struct *M68KCoreList[] = { &M68KMusashi, NULL };

// ---- sound: the SCSP's samples to the driver ----
// On the Vita the 68000 and SCSP run on their own thread one frame behind the SH-2 (ReST-V's ASYNC_SCSP and its sound
// lag), which gives its samples there: they wait in this ring (one writer, one reader) until
// the emulation thread's frame end. The PC harness runs the sound inline (RSTV_SYNC_SCSP): the same ring, the same order
#define SNDCORE_RBX 22
enum { SND_RING = 1 << 14 };
static stvc_audio_fn s_audio;
static int32_t *s_snd_l, *s_snd_r;
static unsigned s_snd_w, s_snd_rd;   // (written / read sample counts: the writer owns s_snd_w, the reader s_snd_rd)
static int snd_init(void) { return 0; }
static void snd_deinit(void) {}
static int snd_reset(void) { return 0; }
static int snd_vf(int f) { (void)f; return 0; }
static void snd_update(u32 *l, u32 *r, u32 n)
{
	if (!s_snd_l)
		return;
	unsigned w = s_snd_w;
	const unsigned rd = __atomic_load_n(&s_snd_rd, __ATOMIC_ACQUIRE);
	for (u32 i = 0; i < n && w - rd < SND_RING; i++, w++) {
		s_snd_l[w & (SND_RING - 1)] = (int32_t)l[i];
		s_snd_r[w & (SND_RING - 1)] = (int32_t)r[i];
	}
	__atomic_store_n(&s_snd_w, w, __ATOMIC_RELEASE);
}
static void snd_drain(void)
{
	const unsigned w = __atomic_load_n(&s_snd_w, __ATOMIC_ACQUIRE);
	unsigned rd = s_snd_rd;
	while (rd != w) {
		const unsigned at = rd & (SND_RING - 1);
		unsigned n = w - rd;
		if (n > SND_RING - at)
			n = SND_RING - at;
		if (s_audio)
			s_audio(s_snd_l + at, s_snd_r + at, n);
		rd += n;
	}
	__atomic_store_n(&s_snd_rd, rd, __ATOMIC_RELEASE);
}
static u32 snd_space(void)
{
	return SND_RING - (s_snd_w - __atomic_load_n(&s_snd_rd, __ATOMIC_ACQUIRE));
}
static void snd_nop(void) {}
static void snd_vol(int v) { (void)v; }
static SoundInterface_struct SNDRbx = { SNDCORE_RBX, "ReBOX", snd_init, snd_deinit, snd_reset, snd_vf, snd_update,
	snd_space, snd_nop, snd_nop, snd_vol };
SoundInterface_struct *SNDCoreList[] = { &SNDRbx, &SNDDummy, NULL };

// ---- Yui callbacks ----
static const rbx_stv_renderer *s_rend;   // (the GPU renderer's hooks, stv_gpu.h)
static int s_gpu;                        // the GPU renderer is there (rbx_stv_set_gpu)
// the frame just made: a GPU picture (slot >= 0) or the soft picture (-1), and the pictures of the last 16 posted
static int s_cur_slot = -1, s_cur_w, s_cur_h;
typedef struct { uint64_t k; int slot, w, h, valid; } frame_rec;
static frame_rec s_hist[16];
static uint32_t *s_pic;          // the last soft picture (w x h)
static int s_pic_w, s_pic_h;
static unsigned s_drawn;
static unsigned s_soft_n, s_gpu_n;   // (the performance line: soft and GPU pictures)
static unsigned s_soft_all, s_gpu_all;   // (the game's whole run: the line at frame 600 and at the end)
static int s_gpu_game;                   // (rbx_stv_set_gpu(1) in this game: the same line)
enum { PIC_MAX_W = 704, PIC_MAX_H = 512 };

static unsigned s_errs;   // (a game gone wild repeats its SH-2 invalid opcode each instruction: wwshin with --auto)
void YuiErrorMsg(const char *string)
{
	if (s_errs < 8)
		fprintf(stderr, "stv: %s\n", string);
	else if (s_errs == 8)
		fprintf(stderr, "stv: more errors not shown\n");
	s_errs++;
}
void YuiMsg(const char *format, ...)
{
	(void)format;
}
int YuiUseOGLOnThisThread(void) { return 0; }
int YuiRevokeOGLOnThisThread(void) { return 0; }
int YuiGetFB(void) { return 0; }

void YuiSwapBuffers(void)
{
	int w = 0, h = 0, interlace = 0;
	VIDCore->GetNativeResolution(&w, &h, &interlace);
	if (w <= 0 || h <= 0)
		return;
	s_drawn++;
	s_soft_n++;
	s_soft_all++;
	s_cur_slot = -1;
	if (!dispbuffer || !s_pic)
		return;
	if (w > PIC_MAX_W)
		w = PIC_MAX_W;
	if (h > PIC_MAX_H)
		h = PIC_MAX_H;
	memcpy(s_pic, dispbuffer, (size_t)w * h * sizeof(uint32_t));
	s_pic_w = w;
	s_pic_h = h;
}

u32 rstv_harness_frame; // (ReST-V's harness frame number in the core's diagnostics)
#ifdef __vita__
// (ReST-V's Vita frontend defines these: the VDP1 command log window of its debug tools, off; CPU3 for the SCSP DSP
// thread: the frontend's answer when it has one)
int rstv_v1log_n;
unsigned rstv_v1log_from, rstv_v1log_to;
int rbx_cpu3_usable(void) __attribute__((weak));
int rstv_cpu3_usable(void) { return rbx_cpu3_usable ? rbx_cpu3_usable() : 0; }
int rstv_fastboot_now;   // (ReST-V frontend: BIOS fast boot in progress, which ReBOX does not do; read by gvdp2.c)
// the GPU renderer's waits (vita/src/stv, only in its builds): the shared GXM context's lock, the GPU's frames
unsigned rbx_gxm_wait_us(void) __attribute__((weak));
unsigned gx_gpu_wait_us(void) __attribute__((weak));
#else
static int rstv_cpu3_usable(void) { return 0; }
#endif

// ---- test switches and the performance line ----
// a switch: the file ux0:data/rebox/<name> on the Vita (the frontend's RBX_DATA_DIR), the environment variable <name>
// elsewhere. Read at each game's start
static int sw(const char *name)
{
#ifdef __vita__
	char path[96];
	snprintf(path, sizeof(path), "ux0:data/rebox/%s", name);
	FILE *f = fopen(path, "rb");
	if (f)
		fclose(f);
	return f != NULL;
#else
	return getenv(name) != NULL;
#endif
}
void rbx_log(const char *fmt, ...);
uint64_t rbx_clock_us(void);
static u64 prof_clock(void) { return rbx_clock_us(); }
static int s_prof;                       // stv_prof: the performance line every 60 frames
static unsigned s_prof_n, s_prof_frame, s_prof_wait_us;
static u64 s_prof_sum, s_prof_max;

// the core's diagnostics (ReST-V: the Vita's UDP log)
void rstv_log_printf(const char *fmt, ...)
{
	(void)fmt;
}

// ---- the API ----
static const stvc_roms *s_roms;
static int load_regions(char *err, int errlen)
{
	return STVLoadRegions(s_roms->set, s_roms->bios, s_roms->bios_size, s_roms->nv, s_roms->nv_size, s_roms->rax,
		s_roms->rax_size, err, errlen);
}

int stvc_supported(const char *set) { return STVFindGame(set) != NULL; }
int stvc_buttons(const char *set) { return STVGameButtons(set); }

// ---- the GPU renderer contract (stv_gpu.h) ----
void rbx_stv_gpu_frame(int slot, int w, int h)
{
	s_drawn++;
	s_gpu_n++;
	s_gpu_all++;
	s_cur_slot = slot;
	s_cur_w = w;
	s_cur_h = h;
}
void stvc_frame_posted(uint64_t k)
{
	frame_rec *f = &s_hist[k & 15];
	f->k = k;
	f->slot = s_cur_slot;
	f->w = s_cur_w;
	f->h = s_cur_h;
	__atomic_store_n(&f->valid, 1, __ATOMIC_RELEASE);
}
int rbx_stv_frame_slot(uint64_t k, int *w, int *h)
{
	const frame_rec *f = &s_hist[k & 15];
	if (!__atomic_load_n(&f->valid, __ATOMIC_ACQUIRE) || f->k != k || f->slot < 0)
		return -1;
	*w = f->w;
	*h = f->h;
	return f->slot;
}
int stvc_frame_gpu(uint64_t k)
{
	int w, h;
	return rbx_stv_frame_slot(k, &w, &h) >= 0;
}
extern int rstv_gpu_compose, rstv_vdp1_gpu_on, rstv_capture_mode;
void rbx_stv_set_gpu(int on)
{
	s_gpu = on;
	if (on)
		s_gpu_game = 1;
	if (!on) {   // (the soft renderer draws everything: the PC harness, a renderer that failed to start)
		rstv_gpu_compose = 0;
		rstv_vdp1_gpu_on = 0;
		rstv_capture_mode = 0;
		s_cur_slot = -1;
		extern int rstv_hires_half;   // (half-size hi-res screens are for the GPU composition)
		rstv_hires_half = 0;
	}
}
void rbx_stv_set_renderer(const rbx_stv_renderer *r) { s_rend = r; }

extern int (*rstv_stv_loader)(char *err, int errlen);
static int s_started;

void rstv_vdp1_thread_stop(void);
void rstv_dsp_thread_stop(void);
void rstv_rax_thread_stop(void);
void rstv_thr_release(void);
// the core's helper threads stopped and its objects freed after YabauseDeInit (which joins the sound thread): ReST-V
// keeps them for the process, ReBOX starts the next game's core data from their first values
static void threads_end(void)
{
	rstv_dsp_thread_stop();
	rstv_vdp1_thread_stop();
	rstv_rax_thread_stop();
	rstv_thr_release();
}

int rstv_vidsoft_heap(int on);
int rstv_scsp_heap(int on);
int rstv_sh2int_heap(int on);
int rstv_m68k_heap(int on);
int rstv_rax_heap(int on);
int rstv_dyn_heap(int on);
// the core's large zero-filled arrays, on the heap for the game rather than in the app's BSS: taken
// before YabauseInit, given back after YabauseDeInit and the helper threads' end. 0 = taken, -1 = out of memory
static int heap(int on)
{
	int r = rstv_vidsoft_heap(on) | rstv_scsp_heap(on) | rstv_sh2int_heap(on) | rstv_m68k_heap(on) | rstv_rax_heap(on);
#ifdef RSTV_DYNAREC
	r |= rstv_dyn_heap(on);
#endif
	return r;
}

// ReST-V's Vita frontend settings (vita/src/frontend/main.c there), each with its switch back to the PC harness's way;
// the PC takes them with the switch stv_vita (the sound inline all the same: RSTV_SYNC_SCSP)
unsigned rstv_smpc_us, rstv_smpc_last, rstv_cb_init_n, rstv_cb_init_us;   // (smpc.c, DynarecSh2CInterface.cpp)
static unsigned s_slow_us = 20000;   // (harness: stv_slow=<ms>, 0 = every frame)
static int s_noahead;                // (stv_noahead, every frame waits for the last one's render)
// a ReST-V save state (ux0:data/restv/state/<name>.yss, the same core state format) loaded at a frame, to measure
// the scene ReST-V measured: the data folder's stv_loadyss (harness: the variable) holds "frame path"
static char s_yss_path[200];
static unsigned s_yss_frame, s_run_n;
int stvc_yss_due(void) { return s_yss_path[0] && s_run_n == s_yss_frame; }
void stvc_yss_load(void)
{
	FILE *f = fopen(s_yss_path, "rb");
	void *b = NULL;
	long n = 0;
	if (f && fseek(f, 0, SEEK_END) == 0 && (n = ftell(f)) > 0 && fseek(f, 0, SEEK_SET) == 0 && (b = malloc((size_t)n)) &&
	    fread(b, 1, (size_t)n, f) == (size_t)n)
		rbx_log("stv yss: %s at frame %u: %s", s_yss_path, s_run_n, stvc_state_load(b, (size_t)n) == 0 ? "loaded" : "load failed");
	else
		rbx_log("stv yss: %s not read", s_yss_path);
	if (f)
		fclose(f);
	free(b);
	s_yss_path[0] = 0;
}
int stvc_ahead_on(void) { return s_gpu && !s_noahead; }
static void settings(int *dynarec)
{
	extern int rstv_vdp1_thread, rstv_scsp_lag, rstv_scsp_dsp_thread, rstv_deciline_merge, rstv_hires_half;
	extern int rstv_prof_fine, rstv_prof_slice, rstv_probe_on;
#ifdef __vita__
	const int vita = 1;
#else
	const int vita = sw("stv_vita");
#endif
	rstv_vdp1_thread = vita && !sw("stv_novdp1thr");    // VDP1 drawing on a helper thread (CPU2)
	rstv_scsp_lag = vita && !sw("stv_nosndlag");        // the sound thread one frame behind, overlapped with the SH-2
	rstv_scsp_dsp_thread = vita && !sw("stv_nodspthr") && (rstv_cpu3_usable() || sw("stv_dspcpu2"));   // SCSP DSP
#ifndef __vita__
	{   // (testing: RSTV_SNDBATCH=n makes the samples n at a time as the device does, RSTV_SNDNEW=0 with the old loops)
		extern int rstv_scsp_batch_mode, rstv_scsp_seg;
		const char *e = getenv("RSTV_SNDBATCH"), *f = getenv("RSTV_SNDNEW");
		if (e) {
			rstv_scsp_batch_mode = atoi(e);
			rstv_scsp_seg = !f || atoi(f);
			rstv_scsp_dsp_thread = rstv_scsp_seg ? 2 : 0;
		}
	}
#endif
	{ extern int rstv_rot_thread; rstv_rot_thread = (vita && rstv_cpu3_usable() && !sw("stv_norotthr")) || getenv("RSTV_ROTTHR"); } // RBG0 line pieces on two threads
	rstv_deciline_merge = vita && !sw("stv_nomerge");   // 9 decilines as one SH-2 slice
#ifndef __vita__
	if (getenv("RSTV_MERGE")) rstv_deciline_merge = atoi(getenv("RSTV_MERGE")); // the device's slices in the harness
#endif
	rstv_hires_half = vita && !sw("stv_nohalf");        // hi-res screens composed at half size
	if (sw("stv_interp"))
		*dynarec = 0;
	s_prof = sw("stv_prof");
	s_noahead = sw("stv_noahead");
#ifdef RSTV_DYNAREC
	{ extern int rstv_sleep_loop; rstv_sleep_loop = !sw("stv_nosleeploop") && !getenv("RSTV_NOSLEEPLOOP"); } // waiting CPUs sleep from loop blocks too
	{ extern int rstv_loop2_on; rstv_loop2_on = !sw("stv_noloop2"); } // counted byte / word loops run natively
	{ extern int rstv_dhvtx_on; rstv_dhvtx_on = !sw("stv_nodhvtx"); } // diehard's vertex loop runs natively
#ifndef __vita__
	{ extern int rstv_cpy8_on; const char *e = getenv("RSTV_CPY8ON"); if (e) rstv_cpy8_on = atoi(e); } // tests (the default stays 0)
#endif
#endif
	s_yss_path[0] = 0;
	s_run_n = 0;
	{
		char line[240] = "";
#ifdef __vita__
		FILE *f = fopen("ux0:data/rebox/stv_loadyss", "r");
		if (f) {
			if (!fgets(line, sizeof(line), f))
				line[0] = 0;
			fclose(f);
		}
#else
		if (getenv("stv_loadyss"))
			snprintf(line, sizeof(line), "%s", getenv("stv_loadyss"));
#endif
		if (sscanf(line, "%u %199s", &s_yss_frame, s_yss_path) != 2)
			s_yss_path[0] = 0;
	}
	rstv_prof_clock = s_prof ? prof_clock : NULL;
	rstv_prof_fine = s_prof && sw("stv_proffine");      // (fine buckets: about 20k clock reads a frame)
	rstv_prof_slice = s_prof && sw("stv_profslice");    // (each SH-2 slice: about 2k a frame)
	rstv_probe_on = s_prof && sw("stv_probe");          // (each step of the frame loop)
	memset(rstv_prof_us, 0, sizeof(rstv_prof_us));
	s_prof_n = s_prof_frame = s_prof_wait_us = 0;
	s_prof_sum = s_prof_max = 0;
	s_soft_n = s_gpu_n = 0;
	{	// ReST-V's sampler marks (rstv_act, ReST-V vita/src/frontend/sampler.c names) as RBX_PA_CPU + mark
		static const char *const names[32] = { "stv ?", "msh2", "ssh2", "loop", "hblank", "scsp", "scu", "vblankin",
			"m68ksync", "stv front", "v2vout", "hbout", "hbin", "scudma", "erase", "v1change", "hbint", "hbdma", "v2start",
			"scu dsp", "scutimer", "v1draw", "v2screens", "v1end", "v2end", "cfetch", "cemit", "cother", "csync", "ccopy",
			"sndsync", "cheat" };
		rbx_prof_name(RBX_PA_CPU, names, 32);
	}
#ifdef RSTV_DYNAREC
	{	// the sampler's "profpc" (the data folder's file, harness RBX_PROFPC) counts the master SH-2's samples by
		// the block it entered last, rstv_act_pc (0x10 the dispatcher, 0x14 a native routine, 0x18 the on-chip timers;
		// 0x1C a tiered interpreter run, 0x20 the library routine detection, 0x24 a slice before its first block);
		// the chained blocks too then (ReST-V's profiling chain, which stores it)
		extern volatile unsigned rstv_act_pc;
		extern int rstv_chain_prof;
		rbx_prof_pc_src = (volatile uint32_t *)&rstv_act_pc;
		rstv_chain_prof = rbx_prof_pc_on;
	}
#endif
#ifndef __vita__
	s_slow_us = getenv("stv_slow") ? (unsigned)atoi(getenv("stv_slow")) * 1000u : 20000u;
#endif
}

int stvc_init(const stvc_roms *roms, stvc_audio_fn audio, int dynarec, char *err, int errlen)
{
	if (!roms || !roms->cart || roms->cart_size < STV_CART_SIZE) {
		snprintf(err, errlen, "%s: cartridge region missing", roms ? roms->set : "?");
		return -1;
	}
	s_pic = (uint32_t *)calloc((size_t)PIC_MAX_W * PIC_MAX_H, sizeof(uint32_t));
	if (!s_pic) {
		snprintf(err, errlen, "out of memory");
		return -1;
	}
	s_pic_w = s_pic_h = 0;
	s_drawn = 0;
	s_cur_slot = -1;
	memset(s_hist, 0, sizeof(s_hist));
	s_snd_l = (int32_t *)calloc(SND_RING, sizeof(int32_t));
	s_snd_r = (int32_t *)calloc(SND_RING, sizeof(int32_t));
	if (!s_snd_l || !s_snd_r) {
		free(s_snd_l);
		free(s_snd_r);
		s_snd_l = s_snd_r = NULL;
		free(s_pic);
		s_pic = NULL;
		snprintf(err, errlen, "out of memory");
		return -1;
	}
	s_snd_w = s_snd_rd = 0;
	if (heap(1) != 0) {
		heap(0);
		free(s_snd_l);
		free(s_snd_r);
		s_snd_l = s_snd_r = NULL;
		free(s_pic);
		s_pic = NULL;
		snprintf(err, errlen, "out of memory");
		return -1;
	}
	settings(&dynarec);
	s_audio = audio;
	s_roms = roms;
	rstv_cart_ext = roms->cart;
	rstv_stv_loader = load_regions;

	yabauseinit_struct yinit;
	memset(&yinit, 0, sizeof(yinit));
	yinit.percoretype = PERCORE_DUMMY;
	yinit.sh2coretype = SH2CORE_INTERPRETER;
#ifdef RSTV_DYNAREC
	if (dynarec)
		yinit.sh2coretype = 3; // SH2CORE_DYNAMIC (devmiyax)
#else
	(void)dynarec;
#endif
	yinit.vidcoretype = VIDCORE_SOFT;
	yinit.sndcoretype = SNDCORE_RBX;
	yinit.m68kcoretype = M68KCORE_MUSASHI;
	yinit.cdcoretype = CDCORE_DUMMY;
	yinit.carttype = CART_NONE;
	yinit.buppath = NULL;
	yinit.videoformattype = VIDEOFORMATTYPE_NTSC;
	yinit.clocksync = 1;
	yinit.basetime = 946684800;   // (the SMPC clock from 2000-01-01 00:00 UTC, as namcos12: the same run every time)
	yinit.usethreads = 0;
	yinit.use_new_scsp = 1;
	yinit.scsp_sync_count_per_frame = 1;
	yinit.scsp_main_mode = 0;
	yinit.stv_rom_dir = "";
	yinit.stv_romset = roms->set;
	const int r = YabauseInit(&yinit);
	s_roms = NULL;
	if (r != 0) {
		snprintf(err, errlen, "%s: core start failed (%d)", roms->set, r);
		YabauseDeInit();
		threads_end();
		heap(0);
		rstv_stv_loader = NULL;
		rstv_cart_ext = NULL;
		free(s_pic);
		s_pic = NULL;
		free(s_snd_l);
		free(s_snd_r);
		s_snd_l = s_snd_r = NULL;
		return -1;
	}
	s_started = 1;
#ifdef RSTV_DYNAREC
	{	// the memfast cartridge ROM loads and VDP2 VRAM stores (harness A/B: RSTV_NOMFCART, RSTV_NOMFVDP2)
		extern int rstv_mf_cart_on, rstv_mf_vdp2_on, rstv_mf_vdp1_on;
		extern void rstv_mf_setup(int on);
#ifndef __vita__
		rstv_mf_cart_on = !getenv("RSTV_NOMFCART");
		rstv_mf_vdp2_on = !getenv("RSTV_NOMFVDP2");
		rstv_mf_vdp1_on = !getenv("RSTV_NOMFVDP1");
#endif
		rstv_mf_setup(1);
	}
#endif
	{
		extern int rstv_vdp1_thread, rstv_scsp_lag, rstv_scsp_dsp_thread, rstv_deciline_merge, rstv_hires_half;
		size_t jit = 0;
#ifdef RSTV_DYNAREC
		rstv_jit_code_region(&jit);
#endif
		rbx_log("stv: %s, SH-2 %s, code block %u KB, sound %s%s, DSP thread %d, VDP1 thread %d, merge %d, half %d%s",
			roms->set, SH2Core ? SH2Core->Name : "?", (unsigned)(jit >> 10),
#ifdef RSTV_SYNC_SCSP
			"inline", "",
#else
			"thread", rstv_scsp_lag ? " (a frame behind)" : "",
#endif
			rstv_scsp_dsp_thread, rstv_vdp1_thread, rstv_deciline_merge, rstv_hires_half, s_prof ? ", stv_prof" : "");
	}
#ifndef __vita__
	if (getenv("RBX_STV_ROMCHECK")) {   // (testing: the regions against ReST-V's own zip loader, RBX_STV_ROMCHECK = ROM folder)
		u8 *mine = CartridgeArea->rom, *bios = (u8 *)malloc(0x80000), *ref = (u8 *)malloc(STV_CART_SIZE);
		memcpy(bios, BiosRom, 0x80000);
		CartridgeArea->rom = ref;
		char e2[256];
		if (STVLoad(getenv("RBX_STV_ROMCHECK"), roms->set, e2, sizeof(e2)) != 0)
			fprintf(stderr, "romcheck: %s\n", e2);
		else {
			u32 nd = 0, first = 0xffffffff;
			for (u32 i = 0; i < STV_CART_SIZE; i++)
				if (ref[i] != mine[i] && nd++ == 0)
					first = i;
			fprintf(stderr, "romcheck %s: cart %u bytes differ (first %x), bios %s\n", roms->set, nd, first,
				memcmp(bios, BiosRom, 0x80000) ? "differs" : "same");
		}
		CartridgeArea->rom = mine;
		memcpy(BiosRom, bios, 0x80000);
		free(ref);
		free(bios);
	}
#endif
	return 0;
}

void rstv_sound_quiesce(void);
void rstv_vdp1_quiesce(void);
void rstv_rax_quiesce(void);
int rstv_rax_thread_on(void);

// whose pictures the game showed (a GPU renderer game drawing soft ones is the CPU path: 17-27 fps after
// another ST-V game), the RAX board thread and the code region's use; at frame 600 and at the game's end
static void frames_line(const char *when)
{
	unsigned used = 0, size = 0;
#ifdef RSTV_DYNAREC
	size_t sz = 0;
	if (rstv_jit_code_region(&sz)) {
		size = (unsigned)(sz >> 10);
		used = (unsigned)((sz - rstv_jit_code_avail()) >> 10);
	}
#endif
	rbx_log("stv frames (%s f%u): soft %u gpu %u, renderer %s, rax thread %d, code region %u of %u KB", when, s_run_n,
		s_soft_all, s_gpu_all, s_gpu_game ? "gpu" : "soft", rstv_rax_thread_on(), used, size);
}

void stvc_exit(void)
{
	if (s_started)
		frames_line("end");
#ifdef RSTV_DYNAREC
	{ extern void rstv_mf_setup(int on); rstv_mf_setup(0); }
#endif
	if (s_started) {
		rstv_sound_quiesce();
		rstv_rax_quiesce();
		rstv_vdp1_quiesce();
		YabauseDeInit();
		rstv_rax_quiesce();
		threads_end();
#ifdef RSTV_DYNAREC
		rstv_jit_shutdown();
#endif
		heap(0);
		s_started = 0;
	}
	rstv_stv_loader = NULL;
	rstv_cart_ext = NULL;
	s_audio = NULL;
	free(s_pic);
	s_pic = NULL;
	free(s_snd_l);
	free(s_snd_r);
	s_snd_l = s_snd_r = NULL;
	rstv_prof_clock = NULL;
	rbx_prof_pc_src = &rbx_prof_pc;
}

void stvc_reset(void)
{
	rstv_sound_quiesce();
	rstv_rax_quiesce();
	rstv_vdp1_quiesce();
	YabauseResetNoLoad();
	if (s_rend && s_rend->reset)
		s_rend->reset();
}

static void prof_line(void);
// a frame over 20 ms (stv_prof): the SH-2 recompiler's counts of that frame alone: dispatcher entries, blocks
// compiled, compiled blocks dropped (code written), the C memory path by region (the asm fast path is not counted) and
// C-path high work RAM stores / loads. Also the frame's master / slave cycles
static void slow_line(unsigned us)
{
#ifdef RSTV_DYNAREC
	extern unsigned rstv_dyn_exec, rstv_dyn_compile, rstv_dyn_mem[16], rstv_dyn_cyc[2], rstv_comp_us[3];
	extern u32 rstv_link_gen;
	extern unsigned rstv_tier_runs, rstv_tier_us, rstv_hdet_n, rstv_hdet_us;
	static unsigned s_exec, s_comp, s_mem[16], s_cyc[2], s_gen, s_cus, s_init_n, s_init_us, s_tn, s_tus, s_hn, s_hus;
	static u64 s_snd;
	const unsigned cus = rstv_comp_us[0] + rstv_comp_us[1] + rstv_comp_us[2];
	if (us >= s_slow_us) {
		// where the frame's time went outside the SH-2 code: SMPC commands (clock change, slave on/off: their
		// resets), compiling, the sound thread waits, the code region cleared
		// + the tiered interpreter runs and the library routine detection of the dispatcher (PC samples 0x1C, 0x20)
		rbx_log("stv slow f%u parts: smpc %u us (last %02x) comp %u us sndwait %u us cbinit %u (%u us) tier %u (%u us) "
			"hdet %u (%u us)", (unsigned)yabsys.frame_count, rstv_smpc_us, rstv_smpc_last, cus - s_cus,
			(unsigned)(rstv_prof_us[RSTV_PROF_SND_WAIT] >= s_snd ? rstv_prof_us[RSTV_PROF_SND_WAIT] - s_snd :
			rstv_prof_us[RSTV_PROF_SND_WAIT]), rstv_cb_init_n - s_init_n, rstv_cb_init_us - s_init_us,
			rstv_tier_runs - s_tn, rstv_tier_us - s_tus, rstv_hdet_n - s_hn, rstv_hdet_us - s_hus);
		const unsigned *m = rstv_dyn_mem;
		rbx_log("stv slow f%u %.1f ms: dyn %u comp %u drop %u | cyc m %u s %u | mem cart %u scsp %u vdp1 %u v2v %u v2r %u scu %u "
			"onchip %u bios %u smpc %u io %u cs2 %u lowr %u loww %u hww %u hwr %u", (unsigned)yabsys.frame_count, us / 1000.0,
			rstv_dyn_exec - s_exec, rstv_dyn_compile - s_comp, (unsigned)(rstv_link_gen - s_gen), rstv_dyn_cyc[0] - s_cyc[0],
			rstv_dyn_cyc[1] - s_cyc[1], m[0] - s_mem[0], m[1] - s_mem[1], m[2] - s_mem[2], m[3] - s_mem[3], m[4] - s_mem[4],
			m[5] - s_mem[5], m[6] - s_mem[6], m[7] - s_mem[7], m[8] - s_mem[8], m[9] - s_mem[9], m[12] - s_mem[12],
			m[10] - s_mem[10], m[11] - s_mem[11], m[13] - s_mem[13], m[14] - s_mem[14]);
	}
	s_exec = rstv_dyn_exec;
	s_comp = rstv_dyn_compile;
	s_cus = cus;
	s_snd = rstv_prof_us[RSTV_PROF_SND_WAIT];
	s_init_n = rstv_cb_init_n;
	s_init_us = rstv_cb_init_us;
	s_tn = rstv_tier_runs;
	s_tus = rstv_tier_us;
	s_hn = rstv_hdet_n;
	s_hus = rstv_hdet_us;
	rstv_smpc_us = 0;
	s_gen = rstv_link_gen;
	memcpy(s_mem, rstv_dyn_mem, sizeof(s_mem));
	memcpy(s_cyc, rstv_dyn_cyc, sizeof(s_cyc));
#else
	(void)us;
#endif
}
void stvc_run_frame(uint16_t p1, uint16_t p2, uint8_t sys)
{
	StvIoSetInputs(p1, p2, sys);
	rstv_harness_frame = (u32)yabsys.frame_count; // (the frame number of the harness diagnostics: RSTV_COMPLOG ...)
	s_run_n++;
	if (s_run_n == 600)
		frames_line("start");
#ifndef __vita__
	{	// harness stv_saveyss="frame path": the core state (as ReST-V's .yss) before that frame, to test stv_loadyss
		static unsigned sf = 1u << 31; static char sp[200];
		if (sf == 1u << 31) { sf = (1u << 31) + 1; const char *e = getenv("stv_saveyss"); if (e && sscanf(e, "%u %199s", &sf, sp) != 2) sf = (1u << 31) + 1; }
		if (s_run_n - 1 == sf) {
			void *b = NULL; size_t n = 0;
			if (stvc_state_save(&b, &n) == 0) { FILE *f = fopen(sp, "wb"); if (f) { fwrite(b, 1, n, f); fclose(f); } }
			free(b);
		}
	}
#endif
#ifndef __vita__
#ifdef RSTV_DYNAREC
	{	// harness RSTV_MEMHIST=from,to: the dynarec's C-path accesses by 64 KB page over those frames
		extern unsigned rstv_memhist[4096]; extern int rstv_memhist_on;
		static int h0 = -2, h1;
		if (h0 == -2) { const char *e = getenv("RSTV_MEMHIST"); h0 = -1; if (e) sscanf(e, "%d,%d", &h0, &h1); }
		if (h0 >= 0 && (int)yabsys.frame_count == h0) { memset(rstv_memhist, 0, sizeof(rstv_memhist)); rstv_memhist_on = 1; }
		if (h0 >= 0 && (int)yabsys.frame_count == h1) {
			rstv_memhist_on = 0;
			for (int k = 0; k < 4096; k++)
				if (rstv_memhist[k] > 100)
					printf("memhist f%d-%d page %03x0000: %u\n", h0, h1, k, rstv_memhist[k]);
		}
	}
#endif
	{	// harness RSTV_DISASM="frame addr-addr[,addr-addr...]": SH-2 code of work RAM / BIOS ranges at that frame
		static int df = -2;
		static char dr[512];
		if (df == -2) {
			const char *e = getenv("RSTV_DISASM");
			df = -1;
			if (e && sscanf(e, "%d %511s", &df, dr) != 2)
				df = -1;
		}
		if (df >= 0 && (int)yabsys.frame_count == df) {
			extern void SH2Disasm(u32 v_addr, u16 op, int mode, sh2regs_struct *r, char *string);
			char *save = NULL;
			for (char *t = strtok_r(dr, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
				unsigned a0 = 0, a1 = 0;
				if (sscanf(t, "%x-%x", &a0, &a1) != 2)
					continue;
				for (u32 a = a0 & ~1u; a <= a1; a += 2) {
					const u32 m = a & 0x0FFFFFFF;
					u16 op;
					if ((m & 0x0FF00000) == 0x06000000)
						op = T2ReadWord(HighWram, m & 0xFFFFF);
					else if ((m & 0x0FF00000) == 0x00200000)
						op = T2ReadWord(LowWram, m & 0xFFFFF);
					else if (m < 0x80000)
						op = T2ReadWord(BiosRom, m);
					else
						break;
					char s[128];
					SH2Disasm(a, op, 0, NULL, s);
					printf("dis f%d %s\n", df, s);
				}
			}
		}
	}
	{	// harness RSTV_DMACLOG=from,to: on-chip DMA units by (source, destination) region over those frames
		extern unsigned rstv_dmac_hist[64][3];
		static int f0 = -2, f1;
		if (f0 == -2) { const char *e = getenv("RSTV_DMACLOG"); f0 = -1; if (e) sscanf(e, "%d,%d", &f0, &f1); }
		if (f0 >= 0 && (int)yabsys.frame_count == f0)
			memset(rstv_dmac_hist, 0, sizeof(rstv_dmac_hist));
		if (f0 >= 0 && (int)yabsys.frame_count == f1)
			for (int k = 0; k < 64; k++)
				if (rstv_dmac_hist[k][0])
					printf("dmac f%d-%d src %x dst %x: %u units (last sar %08x dar/type %08x)\n", f0, f1, k >> 3, k & 7,
					       rstv_dmac_hist[k][0], rstv_dmac_hist[k][1], rstv_dmac_hist[k][2]);
	}
#endif
	if (!s_prof) {
		YabauseExec();
		snd_drain();
		return;
	}
	const u64 t0 = rbx_clock_us();
	YabauseExec();
	const u64 dt = rbx_clock_us() - t0;
	snd_drain();
	s_prof_sum += dt;
	if (dt > s_prof_max)
		s_prof_max = dt;
	s_prof_frame++;
	slow_line((unsigned)dt);
	if (++s_prof_n == 60)
		prof_line();
}
void stvc_prof_wait(unsigned us) { s_prof_wait_us += us; }
int stvc_prof_on(void) { return s_prof; }

// the performance line (stv_prof), ms a frame over the last 60: ReST-V's buckets (the core's own timing; see its
// vita/src/frontend/main.c) and what the ReBOX side adds
static void prof_line(void)
{
	extern unsigned rstv_probe_us[12];
	extern unsigned long long rstv_snd_wall_us;
#ifdef RSTV_DYNAREC
	extern unsigned rstv_dyn_exec, rstv_dyn_compile, rstv_comp_us[3];
	static unsigned s_exec0, s_comp0, s_cus0;
	const unsigned cus = rstv_comp_us[0] + rstv_comp_us[1] + rstv_comp_us[2];
	const unsigned dexec = rstv_dyn_exec - s_exec0, dcomp = rstv_dyn_compile - s_comp0, dcus = cus - s_cus0;
	s_exec0 = rstv_dyn_exec;
	s_comp0 = rstv_dyn_compile;
	s_cus0 = cus;
#else
	const unsigned dexec = 0, dcomp = 0, dcus = 0;
#endif
	unsigned gxw = 0, gpw = 0;
#ifdef __vita__
	static unsigned s_gxw0, s_gpw0;
	if (rbx_gxm_wait_us) {
		const unsigned v = rbx_gxm_wait_us();
		gxw = v - s_gxw0;
		s_gxw0 = v;
	}
	if (gx_gpu_wait_us) {
		const unsigned v = gx_gpu_wait_us();
		gpw = v - s_gpw0;
		s_gpw0 = v;
	}
#endif
	const double k = 1.0 / (1000.0 * s_prof_n);
	const u64 *u = rstv_prof_us;
	// the sound thread split (68K, slots, mix, waiting for the DSP thread's batch), the DSP thread's own time
	// (dspthr, on CPU3: in parallel, not part of sndthr), active slots and FM-cycle slots stepped one sample at a time
	extern unsigned rstv_scsp_cnt_samples, rstv_scsp_cnt_active, rstv_scsp_cnt_fm1;
	const double ns = rstv_scsp_cnt_samples ? (double)rstv_scsp_cnt_samples : 1.0;
	rbx_log("stv f%u emu %.2f/%.2fms wait %.2f | msh2 %.1f ssh2 %.1f v1 %.1f v2 %.1f cmp %.1f | sndthr %.1f (68k %.1f "
		"slots %.1f mix %.1f drain %.2f) dspthr %.1f wall %.1f sndwait %.2f | act %.1f fm1 %.1f | v1thr %.1f v1wait %.2f | "
		"dyn %u/f comp %u (%.2fms) | gxm wait %.2f gpu wait %.2f | soft %u gpu %u", s_prof_frame, s_prof_sum * k,
		s_prof_max / 1000.0, s_prof_wait_us * k, u[RSTV_PROF_MSH2] * k, u[RSTV_PROF_SSH2] * k, u[RSTV_PROF_VDP1] * k,
		u[RSTV_PROF_VDP2L] * k, u[RSTV_PROF_COMPOSE] * k, u[RSTV_PROF_SND_THREAD] * k, u[RSTV_PROF_SND_68K] * k,
		u[RSTV_PROF_SND_SLOTS] * k, u[RSTV_PROF_SND_MIX] * k, u[RSTV_PROF_SND_DRAIN] * k, u[RSTV_PROF_SND_DSP] * k,
		rstv_snd_wall_us * k, u[RSTV_PROF_SND_WAIT] * k, rstv_scsp_cnt_active / ns, rstv_scsp_cnt_fm1 / ns,
		u[RSTV_PROF_VDP1_THREAD] * k, u[RSTV_PROF_VDP1_WAIT] * k, dexec / s_prof_n, dcomp, dcus / 1000.0, gxw * k, gpw * k,
		s_soft_n, s_gpu_n);
	rstv_scsp_cnt_samples = rstv_scsp_cnt_active = rstv_scsp_cnt_fm1 = 0;
	extern int rstv_probe_on;
	if (rstv_probe_on) {
		const unsigned *p = rstv_probe_us;
		rbx_log("stv probe msh2 %.2f ssh2 %.2f vbin %.2f vbout %.2f scu %.2f m68ksync %.2f smpc %.2f scsp %.2f hbin %.2f "
			"hbout %.2f cdb %.2f", p[0] * k, p[1] * k, p[2] * k, p[3] * k, p[4] * k, p[5] * k, p[6] * k, p[7] * k, p[8] * k,
			p[9] * k, p[10] * k);
		memset(rstv_probe_us, 0, sizeof(unsigned) * 12);
	}
	memset(rstv_prof_us, 0, sizeof(rstv_prof_us));
	rstv_snd_wall_us = 0;
	s_prof_n = 0;
	s_prof_sum = s_prof_max = 0;
	s_prof_wait_us = 0;
	s_soft_n = s_gpu_n = 0;
}

const uint32_t *stvc_picture(int *w, int *h)
{
	*w = s_pic_w;
	*h = s_pic_h;
	return s_pic_w ? s_pic : NULL;
}
unsigned stvc_frames_drawn(void) { return s_drawn; }

int stvc_eeprom(uint8_t *out128)
{
	const u8 *d = eeprom_data();
	if (!d || eeprom_size() < 128)
		return -1;
	memcpy(out128, d, 128);
	return 0;
}
void stvc_eeprom_set(const uint8_t *in128) { eeprom_start(in128); }

int stvc_state_save(void **buf, size_t *len)
{
	char *p = NULL;
	if (rstv_state_save_mem(&p, len) != 0) {
		free(p);
		return -1;
	}
	*buf = p;
	return 0;
}
int YabLoadStateBuffer(const void *buffer, size_t size);
int stvc_state_load(const void *buf, size_t len)
{
	rstv_sound_quiesce();
	rstv_vdp1_quiesce();
	const int rc = YabLoadStateBuffer(buf, len) == 0 ? 0 : -1;
	if (s_rend && s_rend->state_loaded)
		s_rend->state_loaded();
	return rc;
}

uint8_t stvc_read8(uint32_t a) { return MappedMemoryReadByteNocache(a); }
void stvc_write8(uint32_t a, uint8_t v) { MappedMemoryWriteByteNocache(a, v); }
