/*  The driver frame of the Namco PS1-based boards on the ReSys12 core (System 12, System 11): see psxdrv.h.
    Moved out of namcos12.c (ADR-404, ADR-407, ADR-409) for System 11 (ADR-412); System 12 runs as before.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../rbx_prof.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

#include "psxcommon.h"
#include "r3000a.h"
#include "plugins.h"
#include "../../psx/frontend/plugin_lib.h"
#include "psxdrv.h"
#include "s12_state.h"
#include "s12_sound.h"
#include "../../sound/c352.h"
#include "../../cheat_cpu.h"
#include "psxmem.h"
#include "rs12_jit.h"
#ifndef DRC_DISABLE
#include "new_dynarec/new_dynarec.h"
#endif

extern void rs12_psx_bind(void);
static void spike_start(void);
static uint32_t s_spike_after_load;
extern void rs12_egpu_alloc(void);
extern void renderer_finish(void);
extern void (*rs12_GPUrearmedCallbacks)(const struct rearmed_cbs *);
extern int rs12_vout_field;
#ifdef VITA
extern void rs12_gpu_split_enable(int enable);
extern void rs12_gpu_split_set_count(int n);
extern int rs12_cpu3_usable(void);   // (vita/src/frontend/psx_threads.c)
extern int rs12_cpu3_mask(void);
extern int rs12_drc_cpu_mask, rs12_drc_prio, rs12_split_helper1_prio;
extern uint64_t rs12_thread_run_us(void);
extern volatile uint64_t rs12_gpu_busy_us, rs12_gpu_wait_us;                    // gpulib gpu_async.c
extern volatile uint64_t rs12_gpu_split_busy_us, rs12_gpu_split_busy_c_us;     // gpu_neon psx_gpu_if.c
extern volatile uint64_t rs12_gpu_split_a_us, rs12_gpu_split_join_us;
extern volatile uint32_t rs12_gpu_split_stolen;
extern int rs12_gpu_interlaced(void);                                           // gpulib gpu.c
extern void rs12_gpu_set_allow_interlace(int mode);
#endif

// ---- state ----
#define SNAP_W 640
#define SNAP_H 480   // (the frontend's frame is taken at the size init leaves: the largest picture)
#define SNAP_N 4   // (the one render draws, up to 2 waiting, the one the flip writes: ReSys12 ADR-032's queue)
#define FIFO_WAIT 2
typedef struct {
	uint8_t *pix;      // rows of SNAP_W * 3 bytes (15-bit pixels use 2 bytes each)
	int w, h, rgb24;
	int field;         // (ADR-600) 0: h rows as shown; 1 / 2: a field picture, its even / odd lines drawn this frame
} snap_t;

static const psxdrv_board *s_b;
static const rbx_game *s_game;
static int s_core_up;              // psxInit done
static int s_vm_open;              // (Vita) the emulation thread opened the VM domain
static snap_t s_snap[SNAP_N];
static volatile int s_snap_pub = -1;   // the newest complete picture (written by the flip, on the GPU thread on the Vita)
static int s_snap_render = -1;         // the picture render() draws (set at the frame's end, render idle)
// ReSys12 ADR-032 (its video_gl.c): the finished pictures shown in order, one per frame end (FIFO). On the Vita the
// flip runs on the GPU thread, a few ms after the vblank that queued it, often just before or just after the
// emulation frame's end: taking the newest picture there showed one twice and skipped the next (rep / skip) at a
// steady 60 game frames. Up to FIFO_WAIT pictures wait; beyond that the oldest are dropped (latency cap).
// On by default on the Vita only (the harness is serial: see psxdrv_init). RBX_S12_FIFO=0: the newest picture at
// each frame end, as before (A/B); =1 the queue in the harness too
static int s_fifo;
static int s_bob = 0;                  // (ADR-600) field pictures: 2 median fill, 1 average, 0 the field alone (RBX_S12_BOB)
static int s_q[SNAP_N];                // the waiting pictures, s_qh (frame end) .. s_qt (flip), free-running
static uint32_t s_qh, s_qt;
static int s_qlock;
static volatile uint32_t s_pub_seq;    // pictures published (latest mode: the skips counted from it)
static uint32_t s_seen_seq;
// (the device's "s12:" line, ReSys12's perf line) rep: frame ends with no new picture (one shown again), skip:
// pictures never shown, late: flips more than 25 ms after the one before, fmax: the longest gap (us), qd: pictures
// waiting at the frame ends (sum)
static volatile uint32_t s_pf_skip, s_pf_late, s_pf_fmax;
static uint32_t s_pf_rep, s_pf_qd;
static uint64_t s_flip_last_us;
static char s_nv_path[256];
static int s_eep_frames;
static int16_t *s_snd_out;             // the batch rendered on the aux worker (stereo pairs)
static int s_snd_n;                    // its sample pairs
static S12SoundBatch *s_snd_batch;     // the batch handed to the worker (NULL: none in flight)
static int s_hash_on;
static uint64_t s_hash;                // RBX_S12_HASH: ReSys12's harness hash of the flips (FNV-1a 64 over XRGB rows)
static unsigned s_flips;
static uint64_t s_ahash;               // (and of the C352 output, 88.2 kHz, as its audio hash)
// the output conversion straight into the frontend's frame (psxdrv_render): checked once per colour function
static uint32_t (*s_fast_fn)(int r, int g, int b);
static int s_fast_bpp, s_fast_ok;
// profiling (the device's "s12:" log line each second): time in the flip's copy (GPU thread), in render (render
// thread: wall clock, of it the conversion, and the thread's own run time), sums since the last line
static volatile uint32_t s_pf_flip_us, s_pf_flip_n;
static volatile uint32_t s_pf_ren_us, s_pf_conv_us, s_pf_ren_cpu_us, s_pf_ren_n;
#ifdef VITA
static int s_il_mode;                  // allow_interlace as ReSys12's frontend: 2 auto, 1 field rendering (overloaded)
static int s_il_auto;                  // the switch above on (RBX_S12_FIELD unset: auto; 0 = off, 1 = always fields)
static double s_il_back = 8.0;         // (ADR-600) fields back to frames under this GPU thread time (RBX_S12_FIELDBACK ms)
static unsigned s_il_n;
static uint64_t s_il_q_busy, s_il_w_busy;
// (ADR-446) the render thread's core: CPU0 below the emulation thread (ADR-409) or CPU2 below the GPU thread, moved
// while running by the loads each second (RBX_S12_RCPU2 unset: auto; 0 = CPU0, 1 = CPU2 always). s_rc_emu_us: the
// frame's time on the emulation thread without its wait for the render thread (s_rc_wait_us)
static int s_rc_auto, s_rc_votes;
static uint64_t s_rc_emu_us, s_rc_wait_us;
#endif

static inline uint64_t s12_now_us(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

// ---- video: the GPU's displayed VRAM rectangle, taken at each flip ----
static void hash_flip(const uint8_t *base, int bgr24, int w, int h)
{
	for (int j = 0; j < h; j++) {
		const uint8_t *row = base + (size_t)j * 2048;
		for (int i = 0; i < w; i++) {
			uint32_t c;
			if (bgr24) {
				const uint8_t *p = row + i * 3;
				c = (uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2];
			} else {
				const uint16_t v = (uint16_t)(row[i * 2] | (row[i * 2 + 1] << 8));
				c = (uint32_t)((v & 31) << 3) << 16 | (uint32_t)(((v >> 5) & 31) << 3) << 8 | (uint32_t)(((v >> 10) & 31) << 3);
			}
			for (int k = 0; k < 4; k++) {
				s_hash ^= (uint8_t)(c >> (8 * k));
				s_hash *= 1099511628211ull;
			}
		}
	}
}

static int vout_open(void) { return 0; }
static void vout_close(void) {}
static void vout_set_mode(int w, int h, int raw_w, int raw_h, int bpp) { (void)w; (void)h; (void)raw_w; (void)raw_h; (void)bpp; }

// (the queue's few lines: the flip on the GPU thread, the frame end on the emulation thread)
static inline void fifo_lock(void)
{
	while (__atomic_exchange_n(&s_qlock, 1, __ATOMIC_ACQUIRE))
		;
}
static inline void fifo_unlock(void) { __atomic_store_n(&s_qlock, 0, __ATOMIC_RELEASE); }

// at the frame's end (render idle): the picture render draws next, the oldest waiting one (FIFO) or the newest
static void take_picture(void)
{
	const uint32_t seq = __atomic_load_n(&s_pub_seq, __ATOMIC_ACQUIRE), n = seq - s_seen_seq;
	s_seen_seq = seq;
	if (s_fifo) {
		fifo_lock();
		s_pf_qd += s_qt - s_qh;
		if (s_qt == s_qh)
			s_pf_rep++;
		else {
			s_snap_render = s_q[s_qh % SNAP_N];
			s_qh++;
		}
		fifo_unlock();
		return;
	}
	if (!n)
		s_pf_rep++;
	else
		s_pf_skip += n - 1;
	s_snap_render = __atomic_load_n(&s_snap_pub, __ATOMIC_ACQUIRE);
}

#ifdef VITA
// (ADR-598) at the frame end with no picture waiting while the GPU thread is still drawing one (a flip queued, not
// done): wait for it, up to s_fw_budget_us after the frame's start, instead of showing the last picture again (rep).
// The emulation thread (CPU0, ~8 ms of 16.7 used) meanwhile renders a split helper's pending band (as gpu_async's
// waits). Shown in order without the rep, the queue does not grow by one either (no skip later, no frame more of
// latency). RBX_S12_FLIPWAIT = the budget in ms (0: off, as before)
extern volatile uint32_t rs12_flip_queued, rs12_flip_done_async;
extern int rs12_split_worker_help(void);
extern int sceKernelDelayThread(unsigned int usec);
static uint32_t s_fw_budget_us;
static uint32_t s_pf_fw_us, s_pf_fw_n, s_pf_fw_miss;   // (the "s12: display" line: wait time, waits, waits that ran out)
static void flip_wait(uint64_t fa)
{
	if (!s_fifo || !s_fw_budget_us)
		return;
	const uint32_t pending = rs12_flip_queued - __atomic_load_n(&rs12_flip_done_async, __ATOMIC_ACQUIRE);
	if (pending - 1 >= 8)   // (none, or the counters out of step)
		return;
	fifo_lock();
	const int empty = s_qt == s_qh;
	fifo_unlock();
	if (!empty)
		return;
	const uint64_t t0 = s12_now_us(), end = fa + s_fw_budget_us;
	if (t0 >= end)
		return;
	s_pf_fw_n++;
	uint64_t t = t0;
	for (;;) {
		fifo_lock();
		const int got = s_qt != s_qh;
		fifo_unlock();
		if (got)
			break;
		if (rs12_flip_queued == __atomic_load_n(&rs12_flip_done_async, __ATOMIC_ACQUIRE)) {
			fifo_lock();   // (done: a flip with nothing to show queues no picture)
			t = s12_now_us();
			fifo_unlock();
			break;
		}
		if ((t = s12_now_us()) >= end) {
			s_pf_fw_miss++;
			break;
		}
		// (a helper's band only with 3 ms left: it runs to its end)
		if (end - t < 3000 || !rs12_split_worker_help())
			sceKernelDelayThread(50);
		t = s12_now_us();
	}
	s_pf_fw_us += (uint32_t)(t - t0);
}
#endif

static void vout_flip(const void *vram, int vram_offset, int bgr24, int x, int y, int w, int h, int dims_changed)
{
	(void)x; (void)y; (void)dims_changed;
	s_flips++;   // (empty flips counted too, as ReSys12's harness)
	if (!vram || w <= 0 || h <= 0)
		return;
	const uint8_t *base = (const uint8_t *)vram + vram_offset;
	if (s_hash_on)
		hash_flip(base, bgr24, w, h);
	const uint64_t t0 = s12_now_us();
	{	// (the game's picture rate as the player sees it, ReSys12's late / fmax)
		const uint64_t d = s_flip_last_us ? t0 - s_flip_last_us : 0;
		s_flip_last_us = t0;
		if (d > 25000 && d < 200000)
			s_pf_late++;
		if (d < 200000 && d > s_pf_fmax)
			s_pf_fmax = (uint32_t)d;
	}
	if (w > SNAP_W)
		w = SNAP_W;
	if (h > SNAP_H)
		h = SNAP_H;
	int k = 0;
	if (s_fifo) {   // a slot neither drawn nor waiting
		unsigned busy = 0;
		fifo_lock();
		if (s_snap_render >= 0)
			busy |= 1u << s_snap_render;
		for (uint32_t i = s_qh; i != s_qt; i++)
			busy |= 1u << s_q[i % SNAP_N];
		fifo_unlock();
		while (busy >> k & 1)
			k++;
	} else {        // a slot neither published nor being drawn
		const int pub = __atomic_load_n(&s_snap_pub, __ATOMIC_ACQUIRE), ren = __atomic_load_n(&s_snap_render, __ATOMIC_ACQUIRE);
		while (k == pub || k == ren)
			k++;
	}
	snap_t *s = &s_snap[k];
	const int bpp = bgr24 ? 3 : 2;
	s->field = 0;
	if (!bgr24 && rs12_vout_field && h > 256) {
		// field rendering (ReSys12 ADR-029: 480i while the renderer is overloaded): only the field's lines were drawn
		// this frame, the others are a frame older. All taken (ADR-600: render shows the field's lines and fills the
		// others from them and the older ones); RBX_S12_BOB=0: the field alone, as before
		const int f = rs12_vout_field - 1;
		if (s_bob)
			for (int j = 0; j < h; j++)
				memcpy(s->pix + (size_t)j * SNAP_W * 3, base + (size_t)j * 2048, (size_t)w * 2);
		else {
			h /= 2;
			for (int j = 0; j < h; j++)
				memcpy(s->pix + (size_t)j * SNAP_W * 3, base + (size_t)(2 * j + f) * 2048, (size_t)w * 2);
		}
		s->field = s_bob ? f + 1 : 0;
	} else
		for (int j = 0; j < h; j++)
			memcpy(s->pix + (size_t)j * SNAP_W * 3, base + (size_t)j * 2048, (size_t)w * bpp);
	s->w = w;
	s->h = h;
	s->rgb24 = bgr24;
	if (s_fifo) {
		fifo_lock();
		if (s_qt - s_qh >= FIFO_WAIT) {   // (the oldest waiting one dropped)
			s_qh++;
			s_pf_skip++;
		}
		s_q[s_qt % SNAP_N] = k;
		s_qt++;
		fifo_unlock();
	} else
		__atomic_store_n(&s_snap_pub, k, __ATOMIC_RELEASE);
	__atomic_add_fetch(&s_pub_seq, 1, __ATOMIC_RELEASE);
	s_pf_flip_us += (uint32_t)(s12_now_us() - t0);
	s_pf_flip_n++;
}

// the 15-bit colours (PS1 BGR555) as the frontend's frame wants them, without the core's 32768-entry palette pass:
// only when its colour function is RGB565 or XRGB8888 of the palette's (c << 3) channels (checked once per function)
static int out_fast(void)
{
	if (rbx_video.out_color != s_fast_fn || rbx_video.out_bpp != s_fast_bpp) {
		s_fast_fn = rbx_video.out_color;
		s_fast_bpp = rbx_video.out_bpp;
		s_fast_ok = s_fast_fn && (s_fast_bpp == 2 || s_fast_bpp == 4);
		for (uint32_t v = 0; v < 32768 && s_fast_ok; v++) {
			const uint32_t r = v & 31, g = (v >> 5) & 31, b = (v >> 10) & 31;
			const uint32_t want = s_fast_bpp == 2 ? r << 11 | g << 6 | b : r << 19 | g << 11 | b << 3;
			s_fast_ok = s_fast_fn((int)(r << 3), (int)(g << 3), (int)(b << 3)) == want;
		}
	}
	return s_fast_ok;
}

// a row of BGR555 (bit 15 ignored) to RGB565: r << 11 | g5 << 6 | b (the palette's g << 3 >> 2)
static void row_565(uint16_t *d, const uint16_t *s, int w)
{
	int i = 0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	const uint16x8_t mg = vdupq_n_u16(0x07c0), mb = vdupq_n_u16(0x001f);
	for (; i + 16 <= w; i += 16) {
		const uint16x8_t a = vld1q_u16(s + i), b = vld1q_u16(s + i + 8);
		const uint16x8_t oa = vorrq_u16(vorrq_u16(vshlq_n_u16(a, 11), vandq_u16(vshlq_n_u16(a, 1), mg)),
		                                vandq_u16(vshrq_n_u16(a, 10), mb));
		const uint16x8_t ob = vorrq_u16(vorrq_u16(vshlq_n_u16(b, 11), vandq_u16(vshlq_n_u16(b, 1), mg)),
		                                vandq_u16(vshrq_n_u16(b, 10), mb));
		vst1q_u16(d + i, oa);
		vst1q_u16(d + i + 8, ob);
	}
#endif
	for (; i < w; i++) {
		const uint32_t v = s[i];
		d[i] = (uint16_t)(v << 11 | (v << 1 & 0x07c0) | (v >> 10 & 0x1f));
	}
}

static void row_xrgb(uint32_t *d, const uint16_t *s, int w)
{
	for (int i = 0; i < w; i++) {
		const uint32_t v = s[i];
		d[i] = (v & 31) << 19 | (v >> 5 & 31) << 11 | (v >> 10 & 31) << 3;
	}
}

// (ADR-600) a field picture (field rendering): the field's lines (drawn this frame) at their own rows, each row
// between two of them made from those two and the older line at that row (drawn the frame before):
//   s_bob 2 (default): per 5-bit channel the median of the line above, the line below and the older line. Where the
//     picture stands still the older line lies between its neighbours and is kept (the full picture); where it moved it
//     is replaced by the nearer neighbour (no comb)
//   s_bob 1: the average of the two neighbours (rounded down per channel): no older line, but every still row then
//     changed between exact and averaged each frame (fine detail shimmered)
//   s_bob 0: the field's 240 rows alone, as before: every picture moved half a line up or down from the one before

static uint16_t s_fill_row[SNAP_W];
static void row_avg555(uint16_t *d, const uint16_t *a, const uint16_t *b, int w)
{
	int i = 0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	const uint16x8_t m = vdupq_n_u16(0x7bde);
	for (; i + 8 <= w; i += 8) {
		const uint16x8_t x = vld1q_u16(a + i), y = vld1q_u16(b + i);
		vst1q_u16(d + i, vaddq_u16(vandq_u16(x, y), vshrq_n_u16(vandq_u16(veorq_u16(x, y), m), 1)));
	}
#endif
	for (; i < w; i++)
		d[i] = (uint16_t)((a[i] & b[i]) + (((a[i] ^ b[i]) & 0x7bde) >> 1));
}
// med(a, b, c) = max(min(a, b), min(max(a, b), c)), per channel (5-bit fields compared in place: masked)
static void row_med555(uint16_t *d, const uint16_t *a, const uint16_t *b, const uint16_t *c, int w)
{
	int i = 0;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	const uint16x8_t m0 = vdupq_n_u16(0x001f), m1 = vdupq_n_u16(0x03e0), m2 = vdupq_n_u16(0x7c00);
	for (; i + 8 <= w; i += 8) {
		const uint16x8_t x = vld1q_u16(a + i), y = vld1q_u16(b + i), z = vld1q_u16(c + i);
		uint16x8_t o = vdupq_n_u16(0);
#define MED_CH(m) { \
			const uint16x8_t xa = vandq_u16(x, m), ya = vandq_u16(y, m), za = vandq_u16(z, m); \
			o = vorrq_u16(o, vmaxq_u16(vminq_u16(xa, ya), vminq_u16(vmaxq_u16(xa, ya), za))); }
		MED_CH(m0) MED_CH(m1) MED_CH(m2)
#undef MED_CH
		vst1q_u16(d + i, o);
	}
#endif
	for (; i < w; i++) {
		uint16_t o = 0;
		for (int k = 0; k < 3; k++) {
			const unsigned m = 0x1fu << (5 * k), x = a[i] & m, y = b[i] & m, z = c[i] & m;
			const unsigned lo = x < y ? x : y, hi = x < y ? y : x, t = hi < z ? hi : z;
			o |= (uint16_t)(lo > t ? lo : t);
		}
		d[i] = o;
	}
}

// the rows shown and the 15-bit row shown at row r (s_fill_row holds a made one)
static inline int snap_rows(const snap_t *s) { return s->h; }
static const uint16_t *snap_row(const snap_t *s, int r)
{
	const uint16_t *row = (const uint16_t *)(s->pix + (size_t)r * SNAP_W * 3);
	if (!s->field || !((r - (s->field - 1)) & 1))   // (not a field, or a line of the field)
		return row;
	if (r == 0)
		return row + SNAP_W * 3 / 2;   // (the line below)
	if (r == s->h - 1)
		return row - SNAP_W * 3 / 2;   // (the line above)
	const uint16_t *up = row - SNAP_W * 3 / 2, *dn = row + SNAP_W * 3 / 2;
	if (s_bob == 1)
		row_avg555(s_fill_row, up, dn, s->w);
	else
		row_med555(s_fill_row, up, dn, row, s->w);
	return s_fill_row;
}

static void render_slow(const snap_t *s);
extern float rs12_gpu_gun_x(float a, int *start, int *hres, int *w);   // (gpulib gpu.c)
int psxdrv_gun(int player, float *fx, float *fy)
{
	const int x = rbx_gun_frac(player, 0), y = rbx_gun_frac(player, 1);
	if (x == -1)
		return 0;
	if (x == RBX_GUN_FRAC_OUT) {
		*fx = *fy = 0.0f;
		return 1;
	}
	int start, hres, w;
	const float f = rs12_gpu_gun_x((float)x / 65535.0f, &start, &hres, &w);
	*fx = f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
	*fy = (float)y / 65535.0f;
	return 1;
}

void psxdrv_render(void)
{
	const int k = s_snap_render;
	if (k < 0) {
		rbx_video.blank = 1;
		return;
	}
	const snap_t *s = &s_snap[k];
	rbx_video.blank = 0;
	rbx_video.width = s->w;
	rbx_video.height = snap_rows(s);
	const uint64_t t0 = s12_now_us();
#ifdef VITA
	const uint64_t c0 = rs12_thread_run_us();
#endif
	if (!s->rgb24 && rbx_video.out && out_fast()) {
		// (15-bit pictures) one pass, the snapshot straight into the frontend's frame: the same pixels as the
		// bitmap and the core's palette conversion below
		const int rows = snap_rows(s);
		for (int j = 0; j < rows; j++) {
			const uint16_t *p = snap_row(s, j);
			uint8_t *d = (uint8_t *)rbx_video.out + (size_t)j * rbx_video.out_pitch;
			if (s_fast_bpp == 2)
				row_565((uint16_t *)d, p, s->w);
			else
				row_xrgb((uint32_t *)d, p, s->w);
		}
		rbx_video.out_done = 1;
		const uint64_t t1 = s12_now_us();
		s_pf_conv_us += (uint32_t)(t1 - t0);
		s_pf_ren_us += (uint32_t)(t1 - t0);
#ifdef VITA
		s_pf_ren_cpu_us += (uint32_t)(rs12_thread_run_us() - c0);
#endif
		s_pf_ren_n++;
		return;
	}
	render_slow(s);
	s_pf_ren_us += (uint32_t)(s12_now_us() - t0);
#ifdef VITA
	s_pf_ren_cpu_us += (uint32_t)(rs12_thread_run_us() - c0);
#endif
	s_pf_ren_n++;
}

// the other pictures: 24-bit ones into the frontend's frame, or the bitmap (the core converts it)
static void render_slow(const snap_t *s)
{
	if (s->rgb24 && rbx_video.out) {   // (24-bit pictures: MDEC movies) straight to the frontend's frame
		for (int j = 0; j < s->h; j++) {
			const uint8_t *p = s->pix + (size_t)j * SNAP_W * 3;
			uint8_t *d = (uint8_t *)rbx_video.out + (size_t)j * rbx_video.out_pitch;
			for (int i = 0; i < s->w; i++, p += 3) {
				const uint32_t c = rbx_video.out_color(p[0], p[1], p[2]);
				if (rbx_video.out_bpp == 2)
					((uint16_t *)d)[i] = (uint16_t)c;
				else
					((uint32_t *)d)[i] = c;
			}
		}
		rbx_video.out_done = 1;
		return;
	}
	const int rows = snap_rows(s);   // (rgb24 pictures are never fields)
	for (int j = 0; j < rows; j++) {
		uint16_t *d = rbx_video.bitmap + (size_t)j * rbx_video.pitch;
		const uint8_t *p = (const uint8_t *)snap_row(s, j);
		if (s->rgb24)   // (no frontend frame: 15 bits)
			for (int i = 0; i < s->w; i++, p += 3)
				d[i] = (uint16_t)((p[0] >> 3) | (p[1] >> 3) << 5 | (p[2] >> 3) << 10);
		else
			for (int i = 0; i < s->w; i++)
				d[i] = (uint16_t)((p[2 * i] | p[2 * i + 1] << 8) & 0x7fff);
	}
}

// ---- sound: a frame's C352 batch rendered on the aux worker (ReSys12's sound thread), played a frame later ----
static int s_snd_loaded;              // s_snd_out holds a state's samples, not yet played
static volatile int s_snd_todo;       // the batch is still to be rendered (taken by whoever renders it: once only)
// (profiling, ADR-421) batches the worker had not taken by the frame end, batches the emulation thread rendered itself,
// the render time (whichever thread). rbx_aux_sync_ran counted the job's empty extra run that each aux_sync asks for
// (its own request after the worker's run), so it read ~60/60 with the worker doing every batch
static uint32_t s_snd_late, s_snd_here, s_snd_rn;
static uint64_t s_snd_rus;
// (RBX_S12_SUBTIME=1: the sound CPU's (H8 / C76) run time on the emulation thread, s12_sub.c / s11.c catch_up)
int rs12_sub_time_on;
uint64_t rs12_sub_us;

// RBX_S12_C352CMP: the same register writes into ReBOX's C352 (sound/c352.c, from MAME 0.289) beside ReSys12's, the
// outputs compared sample by sample (ADR-404: which one the board keeps)
static c352_t *s_cmp;
static uint64_t s_cmp_n, s_cmp_diff;
static int s_cmp_max;
static void cmp_part(int16_t *ref, int n)
{
	int32_t l[512], r[512];
	while (n > 0) {
		const int k = n < 512 ? n : 512;
		memset(l, 0, sizeof(l));
		memset(r, 0, sizeof(r));
		c352_render(s_cmp, l, r, k);
		for (int i = 0; i < k; i++) {
			const int a = l[i] < -32768 ? -32768 : l[i] > 32767 ? 32767 : l[i];
			const int b = r[i] < -32768 ? -32768 : r[i] > 32767 ? 32767 : r[i];
			const int d1 = abs(a - ref[2 * i]), d2 = abs(b - ref[2 * i + 1]);
			s_cmp_n += 2;
			s_cmp_diff += (d1 != 0) + (d2 != 0);
			if (d1 > s_cmp_max)
				s_cmp_max = d1;
			if (d2 > s_cmp_max)
				s_cmp_max = d2;
		}
		ref += 2 * k;
		n -= k;
	}
}
static void cmp_batch(const S12SoundBatch *b, int16_t *out)
{
	if (b->prerendered)
		return;
	int done = 0;
	for (int i = 0; i < b->nlog; i++) {
		int t = (int)b->log[i].t;
		if (t > b->frames)
			t = b->frames;
		if (t > done) {
			cmp_part(out + done * 2, t - done);
			done = t;
		}
		c352_write(s_cmp, b->log[i].off, b->log[i].data, 0xffff);
	}
	if (b->frames > done)
		cmp_part(out + done * 2, b->frames - done);
}

static void snd_render(void)
{
	const uint64_t t0 = rbx_clock_us();
	s_snd_n = s12_sound_render(s_snd_batch, s_snd_out);
	if (s_cmp)
		cmp_batch(s_snd_batch, s_snd_out);
	if (s_hash_on)
		for (int k = 0; k < s_snd_n * 2; k++)
			s_ahash = (s_ahash ^ (uint16_t)s_snd_out[k]) * 1099511628211ull;
	s_snd_rus += rbx_clock_us() - t0;
	s_snd_rn++;
}

static void snd_job(void)
{
	if (__atomic_exchange_n(&s_snd_todo, 0, __ATOMIC_ACQ_REL) && s_snd_batch)
		snd_render();
}

// Cheats reach the R3000A through the core's own bus: RAM in any segment (KUSEG, KSEG0, KSEG1), the scratchpad,
// the I/O ports and the board's area. A write that changes RAM also drops the recompiled code there, so the
// "program code" cheats (writes to instructions) take effect. Unchanged bytes are not written again, so a cheat
// that holds a code patch every frame does not make the recompiler rebuild that block each frame.
static uint8_t cheat_rd(void *ctx, uint32_t a)
{
	(void)ctx;
	return psxMemRead8(&psxRegs, a);
}
static void cheat_wr(void *ctx, uint32_t a, uint8_t v)
{
	(void)ctx;
	if (psxMemRead8(&psxRegs, a) != v)
		psxMemWrite8(&psxRegs, a, v);
}

static void snd_frame(void)
{
	if (s_b->sound_direct) {   // (System 10: the SPU's samples of the frame, at once)
		const int16_t *pcm = NULL;
		const int n = s_b->sound_direct(&pcm);
		for (int i = 0; i < n && rbx_audio.count < rbx_audio.cap; i++)
			rbx_audio_put_stereo(pcm[2 * i], pcm[2 * i + 1]);
		if (s_hash_on)
			for (int k = 0; k < n * 2; k++)
				s_ahash = (s_ahash ^ (uint16_t)pcm[k]) * 1099511628211ull;
		return;
	}
	// (the batch of the frame before: rendered, its voice flags set. Not taken by the worker yet: rendered here, as
	// aux_sync would; taken: aux_sync waits for it)
	if (__atomic_load_n(&s_snd_todo, __ATOMIC_ACQUIRE)) {
		s_snd_late++;
		if (__atomic_exchange_n(&s_snd_todo, 0, __ATOMIC_ACQ_REL) && s_snd_batch) {
			s_snd_here++;
			snd_render();
		}
	}
	rbx_aux_sync();
	const S12SoundBatch *prev = s_snd_batch;
	if (prev || s_snd_loaded)   // (after a state load: the samples the state kept)
		for (int i = 0; i < s_snd_n && rbx_audio.count < rbx_audio.cap; i++)
			rbx_audio_put_stereo(s_snd_out[2 * i], s_snd_out[2 * i + 1]);
	s_snd_batch = s_b->sound_frame(prev);
	s_snd_n = 0;
	s_snd_loaded = 0;
	s_snd_todo = s_snd_batch != NULL;
	rbx_aux_kick();
}

// ---- EEPROM (AT28C16) in <set>.nv ----
static void eep_save(int now)
{
	if (!s_nv_path[0])
		return;
	if (now)
		rbx_file_put_now(s_nv_path, s_b->nv, s_b->nv_size);
	else
		rbx_file_put(s_nv_path, s_b->nv, s_b->nv_size);
	*s_b->nv_dirty = 0;
}

void psxdrv_nv_load(void)
{
	extern const char *rbx_nvram_dir(void);
	const char *dir = rbx_nvram_dir();
	s_nv_path[0] = 0;
	if (!dir)
		return;
	snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, s_game->set);
	FILE *f = fopen(s_nv_path, "rb");
	if (f) {
		uint8_t *b = (uint8_t *)malloc(s_b->nv_size);
		if (b && fread(b, 1, s_b->nv_size, f) == s_b->nv_size)
			memcpy(s_b->nv, b, s_b->nv_size);
		free(b);
		fclose(f);
	}
}

#ifdef VITA
// The VM domain (the code block) is held by one thread at a time (ADR-407): rbx_init runs on the loader thread, which
// gives it up at its end; the main thread (frames, states, reset, exit) takes it at its first use and gives it up at
// the exit, so that the next game's loader (a new thread) can open it. Held by a live main thread, the second game's
// new_dynarec_init (getVMBlock) faulted on the block.
extern void rs12_ndrc_vm_acquire(void);
extern void rs12_ndrc_vm_release(void);
static void vm_hold(void)
{
	if (Config.Cpu == CPU_DYNAREC && !s_vm_open) {
		rs12_ndrc_vm_acquire();
		s_vm_open = 1;
	}
}
static void vm_drop(void)
{
	if (Config.Cpu == CPU_DYNAREC) {
		rs12_ndrc_vm_release();
		s_vm_open = 0;
	}
}
#else
static void vm_hold(void) {}
static void vm_drop(void) {}
#endif

#ifndef DRC_DISABLE
// ReSys12's recompiler warm start (its frontend main.c warm_*, wired here: ADR-417): the block entry points compiled
// in earlier sessions of the game in <cache dir>rbx_<set>.bk2, compiled ahead between
// frames on the compiler thread (emu_if.c ari64_warm_*), so that a scene's first run does not interpret its way
// through dozens of compiles (the System 10 frames of 25-35 ms). The list is collected every 30 s after new code was
// compiled and at the exit, written by the frontend's file writer. The game's results do not change: the blocks are
// the same code compiled earlier (writes to their source invalidate them as usual). RBX_S12_NOWARM=1: off (A/B)
// ReBOX (ADR-563): entries of four words (address, register flags, source length, code hash: emu_if.c) in .bk2; an
// old .blk (address/flags pairs) is read when there is no .bk2, its entries without a code check. The hosts (tests):
// RBX_S12_WARMFILE=<path> read at the start and written at the exit, compiled ahead after each frame on the
// emulation thread (RBX_S12_WARMN blocks a frame, 40); RBX_S12_WARMOLD=1 lists as before (clean blocks, no check),
// RBX_S12_NOPEND=1 no passes over the pending pages
#define WARM_MAX 65536   // (ADR-569: 32768 before; the list, the cache's blocks and the blocks run could pass it)
#ifdef VITA
extern const char *rbx_cache_dir(void);
#endif
extern void rs12_ndrc_warm_set(const uint32_t *ents, int n);
extern int rs12_ndrc_warm_collect(uint32_t *out, int max);
extern void rs12_ndrc_warm_boot_end(void);
extern int rs12_ndrc_warm_delay;
extern volatile uint32_t rs12_ndrc_warm_done, rs12_ndrc_warm_skip, rs12_ndrc_warm_pass, rs12_ndrc_warm_hot;
static char s_warm_path[256];
static uint32_t *s_warm_buf;   // (WARM_MAX entries, 1 MB: on the heap)
static int s_warm_last = -1;
static unsigned s_warm_f;
static int s_warm_host;        // (the hosts: RBX_S12_WARMFILE)
static int env_on(const char *name) { const char *e = getenv(name); return e && atoi(e); }
static void warm_pause(void);
static void warm_load(void)
{
	rs12_ndrc_warm_set(NULL, 0);   // (the previous game's list and scan marks gone)
	rs12_ndrc_warm_delay = 300;    // (each game: the first lending after its first 300 frames)
	{	// (ADR-563, A/B)
		extern int rs12_ndrc_pend_off, rbx_ndrc_warm_old, rs12_ndrc_hot_off;
		rs12_ndrc_pend_off = env_on("RBX_S12_NOPEND");
		rs12_ndrc_hot_off = env_on("RBX_S12_NOHOT");   // (ADR-564, A/B: no hot pages first, no compile at a load)
		// (ADR-564) the compile at a state load: RBX_S12_LOADMS (the Vita, 1000; ADR-568) / RBX_S12_LOADN (the hosts' blocks, 1500)
		extern int rs12_ndrc_load_budget, rbx_ndrc_follow, rs12_ndrc_inner_off;
		// (ADR-568) entries inside others left to the lends at the load; ADR-569: only with RBX_S12_INNER=1
		rs12_ndrc_inner_off = !env_on("RBX_S12_INNER");
		extern int rs12_ndrc_recent_off;   // (ADR-569, A/B: the entries run in recent sessions not first)
		rs12_ndrc_recent_off = env_on("RBX_S12_NORECENT");
		// (ADR-568) interpreting on to compiled code after a block the compiler thread made: RBX_S12_FOLLOW taken branches
		rbx_ndrc_follow = getenv("RBX_S12_FOLLOW") ? atoi(getenv("RBX_S12_FOLLOW")) : 256;
#ifndef VITA
		extern int rbx_ndrc_sim;   // (ADR-568, diagnostics) RBX_S12_SIMTHREAD=k: the compiler thread mimicked after a load
		rbx_ndrc_sim = getenv("RBX_S12_SIMTHREAD") ? atoi(getenv("RBX_S12_SIMTHREAD")) : 0;
#endif
#ifdef VITA
		rs12_ndrc_load_budget = getenv("RBX_S12_LOADMS") ? atoi(getenv("RBX_S12_LOADMS")) * 1000 : 1000000;
#else
		rs12_ndrc_load_budget = getenv("RBX_S12_LOADN") ? atoi(getenv("RBX_S12_LOADN")) : 1500;
#endif
		rbx_ndrc_warm_old = env_on("RBX_S12_WARMOLD");
	}
	s_warm_path[0] = 0;
	s_warm_last = -1;
	s_warm_f = 0;
	if (Config.Cpu != CPU_DYNAREC || env_on("RBX_S12_NOWARM"))
		return;
	rbx_set_pause_hook(warm_pause);
#ifdef VITA
	{	// (ADR-495, A/B: the passes over the list after invalidations every 2 s as before, not at doubling gaps)
		extern int rs12_ndrc_rewalk_fixed;
		rs12_ndrc_rewalk_fixed = env_on("RBX_S12_REWALK2S");
	}
	const char *dir = rbx_cache_dir();   // (also in the switchtest, which has no NVRAM folder)
	if (!dir)
		return;
	snprintf(s_warm_path, sizeof(s_warm_path), "%srbx_%s.bk2", dir, s_game->set);
#else
	{
		extern int rs12_ndrc_warm_host_n;
		const char *e = getenv("RBX_S12_WARMN");
		rs12_ndrc_warm_host_n = e ? atoi(e) : 40;
	}
	const char *wf = getenv("RBX_S12_WARMFILE");
	if (!wf || !*wf)
		return;
	snprintf(s_warm_path, sizeof(s_warm_path), "%s", wf);
	s_warm_host = 1;
#endif
	s_warm_buf = (uint32_t *)malloc((size_t)WARM_MAX * 16);
	if (!s_warm_buf)
		return;
	int n = 0;
	FILE *f = fopen(s_warm_path, "rb");
	if (f) {
		n = (int)(fread(s_warm_buf, 16, WARM_MAX, f));
		fclose(f);
	}
#ifdef VITA
	else {	// (an old list: address/flags pairs, entries without a code check)
		char old[256];
		snprintf(old, sizeof(old), "%srbx_%s.blk", dir, s_game->set);
		if ((f = fopen(old, "rb")) != NULL) {
			n = (int)(fread(s_warm_buf, 8, WARM_MAX, f));
			fclose(f);
			for (int i = n - 1; i >= 0; i--) {
				const uint32_t a = s_warm_buf[i * 2], fl = s_warm_buf[i * 2 + 1];
				s_warm_buf[i * 4] = a;
				s_warm_buf[i * 4 + 1] = fl;
				s_warm_buf[i * 4 + 2] = s_warm_buf[i * 4 + 3] = 0;
			}
		}
	}
#endif
	if (n > 0) {
		rs12_ndrc_warm_set(s_warm_buf, n);
		rbx_log("%s: recompiler warm start, %d blocks from %s", s_b->name, n, s_warm_path);
	}
}
// the emulation thread, a frame's end (now: at the exit, written there)
static void warm_save(int now)
{
	if (!s_warm_path[0] || !s_warm_buf || ndrc_g.did_compile == s_warm_last)
		return;
	s_warm_last = ndrc_g.did_compile;
	const int n = rs12_ndrc_warm_collect(s_warm_buf, WARM_MAX);
	if (n <= 0)
		return;
	if (s_warm_host) {
		FILE *f = fopen(s_warm_path, "wb");
		if (f) {
			fwrite(s_warm_buf, 16, (size_t)n, f);
			fclose(f);
		}
		rbx_log("s12: warm list %d entries to %s (compiled ahead %u, hot %u, passed over %u, pending passes %u)", n,
		        s_warm_path, (unsigned)rs12_ndrc_warm_done, (unsigned)rs12_ndrc_warm_hot, (unsigned)rs12_ndrc_warm_skip,
		        (unsigned)rs12_ndrc_warm_pass);
#ifndef VITA
		{
			extern uint32_t rs12_sim_episodes, rs12_sim_follow;
			if (rs12_sim_episodes)
				rbx_log("s12: the compiler thread mimicked: %u blocks waited for, %u taken branches interpreted on",
				        (unsigned)rs12_sim_episodes, (unsigned)rs12_sim_follow);
		}
#endif
		extern uint32_t rs12_ndrc_cls[4];
		if (rs12_ndrc_cls[0] | rs12_ndrc_cls[1] | rs12_ndrc_cls[2] | rs12_ndrc_cls[3])   // (ADR-568, RBX_S12_OVLDIAG=3)
			rbx_log("s12: compiled on first use: listed %u, listed with other code %u, inside a listed block %u, not listed %u",
			        (unsigned)rs12_ndrc_cls[0], (unsigned)rs12_ndrc_cls[1], (unsigned)rs12_ndrc_cls[2],
			        (unsigned)rs12_ndrc_cls[3]);
		return;
	}
	if (now)
		rbx_file_put_now(s_warm_path, s_warm_buf, (uint32_t)n * 16);
	else
		rbx_file_put(s_warm_path, s_warm_buf, (uint32_t)n * 16);
}
static void warm_frame(void)
{
#ifndef VITA
	extern void rs12_ndrc_warm_host_frame(void);
	if (s_warm_host)
		rs12_ndrc_warm_host_frame();   // (the Vita: emu_if.c's lend at the frame's end)
	else
		return;
#endif
	// (ADR-574: no save every 1800 frames any more. Collecting and writing the list held the emulation thread 200-290 ms,
	// a stall each 30 s of play (device 12-07, techromn); it is written when the menu opens (warm_pause) and at the exit)
	++s_warm_f;
}
static void warm_pause(void)
{
	if (s_core_up && Config.Cpu == CPU_DYNAREC && !s_warm_host)
		warm_save(0);
}
static void warm_exit(void)
{
	rbx_set_pause_hook(NULL);
	if (s_core_up && Config.Cpu == CPU_DYNAREC)
		warm_save(1);
	s_warm_path[0] = 0;
	s_warm_host = 0;
	free(s_warm_buf);
	s_warm_buf = NULL;
}
#endif

// ---- driver ----
int psxdrv_alloc(const rbx_game *g, const psxdrv_board *b)
{
	s_b = b;
	s_game = g;
	{
		static const char *const gpu[1] = { "ps1 gpu dma" };
		rbx_prof_name(PSX_PA_GPU, gpu, 1);
	}
	for (int k = 0; k < SNAP_N; k++) {
		s_snap[k].pix = (uint8_t *)calloc((size_t)SNAP_W * SNAP_H, 3);
		if (!s_snap[k].pix) {
			rbx_fail("%s: out of memory", g->set);
			psxdrv_exit();
			return -1;
		}
	}
	s_snap_pub = s_snap_render = -1;
	// (the queue where the flips run on the GPU thread, the Vita: serial, each frame's flip comes before its end and
	// the newest is the same picture, except the two flips the boot makes in the first frame: a queue shows the boot
	// screens a frame later until the first frame without a flip, then the same pictures (RBX_S12_FIFO=1: tekken3 /
	// tektagt frames 1000-1701 the same), but the harness hashes would change)
#ifdef VITA
	s_fifo = 1;
#else
	s_fifo = 0;
#endif
	if (getenv("RBX_S12_FIFO"))
		s_fifo = atoi(getenv("RBX_S12_FIFO")) != 0;
	s_qh = s_qt = 0;
	s_qlock = 0;
	s_pub_seq = s_seen_seq = 0;
	s_pf_skip = s_pf_late = s_pf_fmax = s_pf_rep = s_pf_qd = 0;
	s_flip_last_us = 0;
	s_snd_out = (int16_t *)calloc(S12_SOUND_MAX_FRAMES * 2, sizeof(int16_t));
	if (!s_snd_out || rbx_video_setup(SNAP_W, SNAP_H, 32768) || rbx_audio_setup_stereo(b->audio_rate ? (int)b->audio_rate : S12_SOUND_RATE)) {
		rbx_fail("%s: out of memory", g->set);
		psxdrv_exit();
		return -1;
	}
	for (int i = 0; i < 32768; i++)
		rbx_video.palette[i] = (uint32_t)((i & 31) << 3) << 16 | (uint32_t)(((i >> 5) & 31) << 3) << 8 | (uint32_t)(((i >> 10) & 31) << 3);
	rbx_video.width = SNAP_W;
	rbx_video.height = SNAP_H;
	return 0;
}

int psxdrv_start(const uint8_t *c352, uint32_t c352_size)
{
	const rbx_game *g = s_game;
	s_hash_on = getenv("RBX_S12_HASH") ? atoi(getenv("RBX_S12_HASH")) : 0;
	s_hash = s_ahash = 1469598103934665603ull;
	s_flips = 0;
	rs12_sub_time_on = getenv("RBX_S12_SUBTIME") ? atoi(getenv("RBX_S12_SUBTIME")) : 0;

	memset(&Config, 0, sizeof(Config));
	Config.Cpu = CPU_INTERPRETER;
#ifndef DRC_DISABLE
	// the ari64 recompiler in the frontend's executable block (whole: the translation cache and the H8 code), unless
	// RBX_S12_INTERP (comparisons) or none
	if (!getenv("RBX_S12_INTERP") && rs12_jit_take())
		Config.Cpu = CPU_DYNAREC;
	else
		rbx_log("%s: no executable memory, the interpreter", s_b->name);
#endif
	Config.cycle_multiplier = Config.Cpu == CPU_DYNAREC ? s_b->cycle_mult_dynarec : s_b->cycle_mult;
	if (getenv("RBX_S12_CYCLEMULT"))   // (comparisons: the game's frame drops against MAME, ReSys12 ADR-017)
		Config.cycle_multiplier = atoi(getenv("RBX_S12_CYCLEMULT"));
	pl_rearmed_cbs.pl_vout_open = vout_open;
	pl_rearmed_cbs.pl_vout_close = vout_close;
	pl_rearmed_cbs.pl_vout_set_mode = vout_set_mode;
	pl_rearmed_cbs.pl_vout_flip = vout_flip;
	pl_rearmed_cbs.gpu_neon.allow_interlace = 2;
	s_bob = getenv("RBX_S12_BOB") ? atoi(getenv("RBX_S12_BOB")) : 0;   // (ADR-601: the fill costs the render thread 2-3 ms on CPU0, rvschool 24 -> 14/33)
	{
		extern int rs12_field_fix;
		rs12_field_fix = !getenv("RBX_S12_FIELDFIX") || atoi(getenv("RBX_S12_FIELDFIX")) != 0;
	}
#ifndef VITA
	// (ADR-600) the harness: RBX_S12_FIELD=1 draws 480i pictures a field at a time, as the device under load
	// (=0: never, whole frames: the reference for the field pictures)
	if (getenv("RBX_S12_FIELD"))
		pl_rearmed_cbs.gpu_neon.allow_interlace = atoi(getenv("RBX_S12_FIELD")) == 1 ? 1 : atoi(getenv("RBX_S12_FIELD")) == 0 ? 0 : 2;
#endif
#ifdef VITA
	// the GPU commands drawn on their own thread (CPU2), split in bands (helpers on CPU1 and CPU3), as ReSys12
	pl_rearmed_cbs.thread_rendering = 1;
	rs12_gpu_split_set_count(rs12_cpu3_usable() ? 3 : 2);
	rs12_gpu_split_enable(1);
	// the recompiler's thread on CPU3, or CPU1 when CPU3 is closed (ReSys12 ADR-069)
	rs12_drc_cpu_mask = rs12_cpu3_mask();
	// A/B (ADR-420, envset): RBX_S12_DRCCPU = the compiler's cores as digits ("1", "3", "13": either one free),
	// RBX_S12_DRCPRIO = its priority (0x49), RBX_S12_SPLITPRIO = the first split helper's (CPU1; 0x51, 0x4A before)
	{
		const char *e = getenv("RBX_S12_DRCCPU");
		int m = 0;
		for (; e && *e; e++)
			if (*e >= '0' && *e <= '3')
				m |= 0x10000 << (*e - '0');
		if (m)
			rs12_drc_cpu_mask = m;
		e = getenv("RBX_S12_DRCPRIO");
		rs12_drc_prio = e ? (int)strtol(e, NULL, 0) : 0x49;
		e = getenv("RBX_S12_SPLITPRIO");
		rs12_split_helper1_prio = e ? (int)strtol(e, NULL, 0) : 0x51;
		// (ADR-598) the helpers above their cores' other threads while they draw a band; RBX_S12_SPLITBOOST=0 as before
		extern int rs12_split_boost;
		e = getenv("RBX_S12_SPLITBOOST");
		rs12_split_boost = e ? atoi(e) : 1;   // (ADR-601: 2 starved CPU1, bldyror2 12/33)   // (ADR-600: 2 above always with a short spin, 1 while drawing, 0 off)
		// (ADR-547) a block not compiled yet: on the compiler thread while the emulation thread interprets (the
		// device, 12-07: compiled on the emulation thread a scene change's 100~300 blocks cost one frame 95~155 ms,
		// on the thread the same scene spread over frames of 22~53 ms); RBX_S12_NDRCTHREAD=0: on the emulation
		// thread (ADR-541)
		extern int rbx_ndrc_here;
		e = getenv("RBX_S12_NDRCTHREAD");
		rbx_ndrc_here = e && !atoi(e);
		// (ADR-559) the warm list's lends after the boot screens: 8 ms with the compiler thread too (device 12-07: bldyror2
		// 15/17 -> 17/17, the others the same; 2 ms before ADR-541)
		extern int rbx_ndrc_lend_us;
		e = getenv("RBX_S12_LENDUS");
		rbx_ndrc_lend_us = e ? atoi(e) : 0; // (ADR-569: 0 what the frame leaves, 2~14 ms)
		// (ADR-602) the compiler thread's writes synced again by the emulation thread as ranges; 0: one min..max span
		extern int rs12_emu_sync_ranges;
		e = getenv("RBX_S12_EMUSYNC");
		rs12_emu_sync_ranges = e ? atoi(e) : 1;
		rbx_log("s12: compiler thread mask 0x%x priority 0x%x, first split helper priority 0x%x (boost mode %d), "
		        "new blocks compiled on %s, lends %d us, emulation thread's sync %s", rs12_drc_cpu_mask, rs12_drc_prio,
		        rs12_split_helper1_prio, rs12_split_boost, rbx_ndrc_here ? "the emulation thread" : "the compiler thread",
		        rbx_ndrc_lend_us, rs12_emu_sync_ranges ? "by ranges" : "one span");
	}
	// CPU2 for the GPU thread alone, as in ReSys12 (its frame copied to the display on the emulation thread): the
	// render thread's conversion on the emulation thread's core below it (it had waited for the GPU thread above it on
	// CPU2: render 16-19 ms a frame, tektagt 54 fps). RBX_S12_RCPU2=1: on CPU2 as before (A/B), 0: CPU0 always.
	// Unset (ADR-446): CPU0 first, moved to CPU2 while CPU0 cannot fit the emulation and the conversion together and
	// CPU2 has room (System 10 MEM(P3): emulation 12 ms + a 512x480 conversion 4.6 ms on one core, the emulation
	// thread waiting ~5 ms for it at each frame end), back when CPU2 is the fuller one (frame_vita)
	{
		const char *e = getenv("RBX_S12_RCPU2");
		s_rc_auto = !e;
		rbx_render_set_by_emu(!(e && atoi(e)));
		s_rc_votes = 0;
		s_rc_emu_us = s_rc_wait_us = 0;
	}
	// ReSys12's field rendering while the GPU thread is overloaded (RBX_S12_FIELD=0: off, 1: always)
	{
		const char *e = getenv("RBX_S12_FIELD");
		const int f = e ? atoi(e) : -1;
		s_il_auto = f < 0;
		s_il_mode = f == 1 ? 1 : 2;
		pl_rearmed_cbs.gpu_neon.allow_interlace = s_il_mode;
		s_il_n = 0;
		const char *fb = getenv("RBX_S12_FIELDBACK");
		s_il_back = fb ? atof(fb) : 8.0;
		// (ADR-598) the frame end's wait for a picture still being drawn: until 11 ms after the frame's start
		const char *fw = getenv("RBX_S12_FLIPWAIT");
		s_fw_budget_us = fw ? (uint32_t)(atof(fw) * 1000.0) : 11000;
		s_pf_fw_us = s_pf_fw_n = s_pf_fw_miss = 0;
		rs12_flip_done_async = rs12_flip_queued;   // (the GPU thread idle: nothing on its way)
		s_il_q_busy = s_il_w_busy = 0;
	}
#endif
	s_fast_fn = NULL;
	s_fast_bpp = s_fast_ok = 0;
	s_pf_flip_us = s_pf_flip_n = 0;
	s_pf_ren_us = s_pf_conv_us = s_pf_ren_cpu_us = s_pf_ren_n = 0;
	psx_board = *s_b->bus;   // (the board the core reaches)
	rs12_egpu_alloc();   // (the renderer on the heap, before the first GPU call)
	rs12_psx_bind();
	if (psxInit() != 0) {
		rbx_fail("%s: the PS1 core did not start", g->set);
		psxShutdown();
		psxdrv_exit();
		return -1;
	}
	s_core_up = 1;
	rbx_cheat_offer("r3000", cheat_rd, cheat_wr, NULL, 0, 1);
	rbx_cheat_prefer("r3000");   // (the sound CPUs some boards set up first are not "maincpu")
	rs12_GPUrearmedCallbacks(&pl_rearmed_cbs);
	GPU_init();
	// (GPU_init clears the GPU's settings: handed over again)
	rs12_GPUrearmedCallbacks(&pl_rearmed_cbs);
	GPU_open(NULL, NULL, NULL);
	psxReset();
	s_snd_batch = NULL;
	s_snd_n = 0;
	if (getenv("RBX_S12_C352CMP") && c352 && (s_cmp = (c352_t *)calloc(1, sizeof(c352_t))) != NULL) {
		c352_init(s_cmp, c352, c352_size);
		c352_reset(s_cmp);
	}
	rbx_aux_set_job(snd_job);
	rbx_log("%s: %s (%s), %s", s_b->name, g->set, s_b->desc ? s_b->desc : "-",
		Config.Cpu == CPU_DYNAREC ? "ari64 recompiler" : "interpreter");
#ifndef DRC_DISABLE
	if (Config.Cpu == CPU_DYNAREC)
		warm_load();
#endif
	spike_start();
	vm_drop();   // (the loader thread is done with the code block)
	return 0;
}

void psxdrv_exit(void)
{
	rbx_video_wait_idle();
	rbx_aux_set_job(NULL);   // (syncs first)
	vm_hold();   // (the shutdown on this thread may touch the block too; a lent cache comes back first)
#ifndef DRC_DISABLE
	warm_exit();   // (the blocks compiled: listed before the core goes)
#endif
	if (s_core_up) {
		GPU_close();
		GPU_shutdown();
		psxShutdown();
		s_core_up = 0;
	}
	if (s_b && s_b->core_down)
		s_b->core_down();
	renderer_finish();      // (the renderer, when the core did not get as far as GPU_shutdown)
	if (s_nv_path[0])
		eep_save(1);
	s_nv_path[0] = 0;
	if (s_hash_on)
		fprintf(stderr, "%s: flips %u hash %016llx audio %016llx\n", s_b ? s_b->name : "psx", s_flips,
			(unsigned long long)s_hash, (unsigned long long)s_ahash);
	for (int k = 0; k < SNAP_N; k++) {
		free(s_snap[k].pix);
		s_snap[k].pix = NULL;
	}
	free(s_snd_out);
	s_snd_out = NULL;
	if (s_cmp)
		fprintf(stderr, "%s: c352 compare: %llu samples, %llu differ, max %d\n", s_b->name, (unsigned long long)s_cmp_n,
			(unsigned long long)s_cmp_diff, s_cmp_max);
	free(s_cmp);
	s_cmp = NULL;
	s_snd_batch = NULL;
	vm_drop();   // (the next game's loader thread opens it)
}

void psxdrv_reset(void)
{
	rbx_video_wait_idle();
	rbx_aux_sync();
	s_snd_batch = NULL;
	s_snd_n = 0;
	s_snd_loaded = 0;
	s_snd_todo = 0;
	// the board in place (CPU, RAM, hardware, board, sub CPU, C352, GPU), as ReSys12's menu reset: the EEPROM stays
	GPU_writeStatus(0);   // (GP1(00h): GPU reset)
	vm_hold();   // (the reset clears the translation cache)
	psxReset();
}

#ifdef VITA
// ReSys12's frontend (vita/src/frontend/main.c, its ADR on adaptive field rendering): a 480i game is drawn a field at a time while
// the GPU thread is overloaded, over 14 ms a frame (checked every 16 frames and each second), and back to the
// automatic mode under 7 ms. Then a line each second: where the frame's drawing time goes
static void frame_vita(void)
{
	const uint64_t gb = rs12_gpu_busy_us;
	s_il_n++;
	if (s_il_auto && (s_il_n & 15) == 0) {
		const double ms = (double)(gb - s_il_q_busy) / 16.0 / 1000.0;
		if (s_il_q_busy && s_il_mode == 2 && rs12_gpu_interlaced() && ms > 14.0) {
			s_il_mode = 1;
			rs12_gpu_set_allow_interlace(1);
			rbx_log("s12: field rendering on (GPU thread %.1f ms over 16 frames)", ms);
		}
		s_il_q_busy = gb;
	}
	if (s_il_n % 60)
		return;
	static uint64_t l_gb, l_gw, l_b, l_c, l_a, l_j;
	static uint32_t l_st;
	if (!s_il_w_busy) {   // (the first second of the game: the counters' starting point)
		l_gb = gb;
		l_gw = rs12_gpu_wait_us;
		l_b = rs12_gpu_split_busy_us;
		l_c = rs12_gpu_split_busy_c_us;
		l_a = rs12_gpu_split_a_us;
		l_j = rs12_gpu_split_join_us;
		l_st = rs12_gpu_split_stolen;
		s_il_w_busy = 1;
		s_pf_rep = s_pf_skip = s_pf_late = s_pf_fmax = s_pf_qd = 0;
		s_pf_flip_us = s_pf_flip_n = 0;
		s_pf_ren_us = s_pf_conv_us = s_pf_ren_cpu_us = s_pf_ren_n = 0;
		s_rc_emu_us = s_rc_wait_us = 0;
		return;
	}
	const double gthr = (double)(gb - l_gb) / 60e3;
	if (s_il_auto) {
		// (ADR-600) back to whole frames after 3 seconds in a row under s_il_back ms with fields: a whole frame costs
		// about 1.5 times the field (qemu replay of bldyror2: 7.3 / 4.9 ms) and the flip's copy 1 ms more, so 8 ms of
		// fields is about 13 ms of frames, under the 14 that turns fields on (7 before: never reached in a fight, 9.6)
		static int below;
		if (s_il_mode == 2 && rs12_gpu_interlaced() && gthr > 14.0) {
			s_il_mode = 1;
			below = 0;
			rs12_gpu_set_allow_interlace(1);
			rbx_log("s12: field rendering on (GPU thread %.1f ms)", gthr);
		} else if (s_il_mode == 1 && (!rs12_gpu_interlaced() || (gthr < s_il_back ? ++below : (below = 0)) >= 3)) {
			s_il_mode = 2;
			below = 0;
			rs12_gpu_set_allow_interlace(2);
			rbx_log("s12: field rendering auto (GPU thread %.1f ms)", gthr);
		}
	}
	// gthr: the GPU thread's drawing (CPU2, the flip's copy included), A its own band, join waiting for / taking over the
	// helpers' bands, B / C the helpers (CPU1 / CPU3), st bands taken back; gwait: the emulation thread waiting for the
	// GPU thread; flip: the copy of the shown VRAM (GPU thread); render: the render thread's call (wall clock / its
	// own run time: the rest is other threads on its core), conv: of it the conversion into the frame
	const uint32_t fn = s_pf_flip_n ? s_pf_flip_n : 1, rn = s_pf_ren_n ? s_pf_ren_n : 1;
	// (ADR-598) ch: chunks a frame (each a kick and a join of the helpers), jmax: the longest single join (ms)
	extern volatile uint32_t rs12_gpu_split_chunks, rs12_gpu_split_jmax_us;
	static uint32_t l_ch;
	rbx_log("s12: gthr %.2f (A %.2f join %.2f B %.2f C %.2f st %.1f ch %.0f jmax %.1f) gwait %.2f ms/f, flip %.2f ms x%u, "
	        "render %.2f (cpu %.2f, conv %.2f) ms x%u, %s",
	        gthr, (double)(rs12_gpu_split_a_us - l_a) / 60e3, (double)(rs12_gpu_split_join_us - l_j) / 60e3,
	        (double)(rs12_gpu_split_busy_us - l_b) / 60e3, (double)(rs12_gpu_split_busy_c_us - l_c) / 60e3,
	        (double)(rs12_gpu_split_stolen - l_st) / 60.0, (double)(rs12_gpu_split_chunks - l_ch) / 60.0,
	        rs12_gpu_split_jmax_us / 1000.0, (double)(rs12_gpu_wait_us - l_gw) / 60e3,
	        s_pf_flip_us / 1000.0 / fn, (unsigned)s_pf_flip_n, s_pf_ren_us / 1000.0 / rn, s_pf_ren_cpu_us / 1000.0 / rn,
	        s_pf_conv_us / 1000.0 / rn, (unsigned)s_pf_ren_n,
	        s_il_mode == 1 ? (rs12_vout_field ? "fields" : "fields (progressive now)") : "frames");
	l_ch = rs12_gpu_split_chunks;
	rs12_gpu_split_jmax_us = 0;
	// (ReSys12's perf line, ADR-032) the pictures shown: rep = frame ends with none new (one shown twice), skip =
	// pictures never shown, late / fmax = flips over 25 ms after the one before / the longest gap, qd = waiting
	// (ADR-598) fwait: the frame ends that waited for a picture being drawn (count, ms a frame, of them ran out)
	rbx_log("s12: display %s rep %u skip %u late %u fmax %.1f ms qd %.2f, fwait %u %.2f ms/f out %u",
	        s_fifo ? "fifo" : "newest", (unsigned)s_pf_rep, (unsigned)s_pf_skip, (unsigned)s_pf_late, s_pf_fmax / 1000.0,
	        s_pf_qd / 60.0, (unsigned)s_pf_fw_n, s_pf_fw_us / 60e3, (unsigned)s_pf_fw_miss);
	s_pf_rep = s_pf_skip = s_pf_late = s_pf_fmax = s_pf_qd = 0;
	s_pf_fw_us = s_pf_fw_n = s_pf_fw_miss = 0;
	{	// (ADR-446) the render thread's core. emu = the frame on the emulation thread (CPU0) without its wait for the
		// render thread, wait = that wait (the perf line's "sound" slot), conv = the render thread's own run time a
		// picture. Moved after 3 seconds in a row of: the emulation thread waiting for it over 1 ms a frame (its core
		// does not fit it: on CPU0 the emulation, the frontend's and the present thread's share and the conversion
		// over a frame; on CPU2 the GPU thread and it) and the other core 1 ms lighter with it (CPU0: emu + conv,
		// CPU2: gthr + conv), CPU2 also under 13.5 ms (the GPU thread above it: System 12's 13+ ms keep it on CPU0
		// as ADR-409)
		const double emu = (double)s_rc_emu_us / 60e3, wait = (double)s_rc_wait_us / 60e3;
		const double conv = s_pf_ren_n >= 30 ? s_pf_ren_cpu_us / 1000.0 / rn : 0.0;
		const int by_emu = rbx_render_by_emu();
		const double l0 = emu + conv, l2 = gthr + conv;
		int vote = 0;
		if (s_rc_auto && conv > 0.0 && wait > 1.0)
			vote = by_emu ? l2 < 13.5 && l2 < l0 - 1.0 : l0 < l2 - 1.0;
		s_rc_votes = vote ? s_rc_votes + 1 : 0;
		rbx_log("s12: render thread %s%s: emu %.2f + wait %.2f ms/f, conv %.2f ms (CPU0 %.2f, CPU2 %.2f)%s",
		        by_emu ? "CPU0" : "CPU2", s_rc_auto ? " (auto)" : "", emu, wait, conv, l0, l2,
		        s_rc_votes >= 3 ? (by_emu ? ", to CPU2" : ", to CPU0") : vote ? ", over" : "");
		if (s_rc_votes >= 3) {
			rbx_render_set_by_emu(!by_emu);   // (the frontend moves the thread at its next frame, rbx_video_render_follow)
			s_rc_votes = 0;
		}
		s_rc_emu_us = s_rc_wait_us = 0;
	}
	{	// (ADR-420) the emulation thread at the frame end waiting for the sound worker's batch (C352)
		// (ADR-421: late = not taken by the worker at the frame end, here = of them rendered by the emulation thread,
		// render = a batch's render time on whichever thread; sub = the sound CPU on the emulation thread, SUBTIME)
		extern uint64_t rbx_aux_sync_us[3];
		static uint64_t l_sw, l_rus, l_sub;
		static uint32_t l_late, l_here, l_rn;
		const uint64_t rus = s_snd_rus;
		const uint32_t rn = s_snd_rn;
		if (!s_b->sound_direct) {
			const uint32_t brn = rn - l_rn;
			char sub[48] = "";
			if (rs12_sub_time_on)
				snprintf(sub, sizeof(sub), ", sub CPU %.2f ms/f", (double)(rs12_sub_us - l_sub) / 60e3);
			rbx_log("s12: sound batch wait %.2f ms/f, late %u/60, run by the emulation thread %u/60, render %.2f ms x%u%s",
			        (double)(rbx_aux_sync_us[0] - l_sw) / 60e3, (unsigned)(s_snd_late - l_late),
			        (unsigned)(s_snd_here - l_here), brn ? (double)(rus - l_rus) / 1000.0 / brn : 0.0, (unsigned)brn, sub);
		}
		l_sw = rbx_aux_sync_us[0];
		l_late = s_snd_late;
		l_here = s_snd_here;
		l_rus = rus;
		l_rn = rn;
		l_sub = rs12_sub_us;
	}
	l_gb = gb;
	l_gw = rs12_gpu_wait_us;
	l_b = rs12_gpu_split_busy_us;
	l_c = rs12_gpu_split_busy_c_us;
	l_a = rs12_gpu_split_a_us;
	l_j = rs12_gpu_split_join_us;
	l_st = rs12_gpu_split_stolen;
	s_pf_flip_us = s_pf_flip_n = 0;
	s_pf_ren_us = s_pf_conv_us = s_pf_ren_cpu_us = s_pf_ren_n = 0;
	{	// the recompiler's second (ADR-417), when it compiled: blocks (on the compiler thread), their time, blocks
		// invalidated, compiled ahead from the warm list, entries the scans found
		// (ADR-420: and of the compile time the thread's own run time (the rest: other threads on its core), MIPS
		// instructions, cache syncs; the lends' time (warm-start slices and scans); the emulation thread's time
		// interpreting while the compiler held the cache, with its entries)
		extern volatile uint64_t rs12_ndrc_compile_us, rs12_ndrc_cpu_us, rs12_ndrc_sync_us, rs12_ndrc_warm_us;
		extern volatile uint64_t rs12_ndrc_interp_us;
		extern volatile uint32_t rs12_ndrc_blocks, rs12_ndrc_invalidated, rs12_ndrc_insns, rs12_ndrc_syncs;
		extern volatile uint32_t rs12_ndrc_interp_n, rbx_ndrc_here_n, rs12_ndrc_scan_found;
		static uint32_t l_here, l_wp, l_wk, l_wh, l_esk, l_eso, l_wr;
		extern volatile uint32_t rs12_emu_sync_bytes_kb, rs12_emu_sync_max, rs12_emu_sync_over, rs12_ndrc_wraps;
		static uint64_t l_cu, l_cpu, l_sy, l_wu, l_iu;
		static uint32_t l_bl, l_inv, l_wd, l_sf, l_ins, l_syn, l_in;
		if (rs12_ndrc_blocks != l_bl || rs12_ndrc_warm_done != l_wd)
			rbx_log("s12: ndrc %u blocks %.1f ms (cpu %.1f, %u insns, sync %.1f ms x%u), inv %u, warm %u%s (lends %.1f ms, "
			        "hot %u, pending passes %u, code not there %u), scans found %u, interp %.1f ms x%u, on the emulation thread %u, "
			        "emu sync %u KB (max %u KB%s), wraps %u",
			        (unsigned)(rs12_ndrc_blocks - l_bl), (double)(rs12_ndrc_compile_us - l_cu) / 1000.0,
			        (double)(rs12_ndrc_cpu_us - l_cpu) / 1000.0, (unsigned)(rs12_ndrc_insns - l_ins),
			        (double)(rs12_ndrc_sync_us - l_sy) / 1000.0, (unsigned)(rs12_ndrc_syncs - l_syn),
			        (unsigned)(rs12_ndrc_invalidated - l_inv), (unsigned)(rs12_ndrc_warm_done - l_wd),
			        s_warm_path[0] ? "" : " (no list)", (double)(rs12_ndrc_warm_us - l_wu) / 1000.0,
			        (unsigned)(rs12_ndrc_warm_hot - l_wh),
			        (unsigned)(rs12_ndrc_warm_pass - l_wp), (unsigned)(rs12_ndrc_warm_skip - l_wk),
			        (unsigned)(rs12_ndrc_scan_found - l_sf), (double)(rs12_ndrc_interp_us - l_iu) / 1000.0,
			        (unsigned)(rs12_ndrc_interp_n - l_in), (unsigned)(rbx_ndrc_here_n - l_here),
			        (unsigned)(rs12_emu_sync_bytes_kb - l_esk), (unsigned)(rs12_emu_sync_max >> 10),
			        rs12_emu_sync_over != l_eso ? ", overflowed" : "", (unsigned)(rs12_ndrc_wraps - l_wr));
		rs12_emu_sync_max = 0;
		l_esk = rs12_emu_sync_bytes_kb;
		l_eso = rs12_emu_sync_over;
		l_wr = rs12_ndrc_wraps;
		l_here = rbx_ndrc_here_n;
		l_wp = rs12_ndrc_warm_pass;
		l_wk = rs12_ndrc_warm_skip;
		l_wh = rs12_ndrc_warm_hot;
		l_cpu = rs12_ndrc_cpu_us;
		l_ins = rs12_ndrc_insns;
		l_sy = rs12_ndrc_sync_us;
		l_syn = rs12_ndrc_syncs;
		l_wu = rs12_ndrc_warm_us;
		l_iu = rs12_ndrc_interp_us;
		l_in = rs12_ndrc_interp_n;
		l_cu = rs12_ndrc_compile_us;
		l_bl = rs12_ndrc_blocks;
		l_inv = rs12_ndrc_invalidated;
		l_wd = rs12_ndrc_warm_done;
		l_sf = rs12_ndrc_scan_found;
	}
}
#endif

// ReBOX (ADR-541): the per-frame spike line (RBX_S12_SPIKE=<ms>, envset on the Vita): a frame whose emulation
// (the PS1 CPU's run and the sound, without the wait for the render thread) took longer, or that compiled 16+ blocks,
// and the first 8 frames after a state load, with what the recompiler did in it: blocks compiled (MIPS instructions,
// compile time: the compiler thread's wall clock on the Vita, the emulation thread's CPU time on the hosts),
// the emulation thread interpreting while the compiler held the cache (Vita), blocks invalidated (of them by
// Clear(): DMA and the interpreter's stores), dirty blocks restored unchanged, blocks kept by an unchanged Clear()
static int s_spike_ms = -1;
static uint32_t s_spike_f;
#ifndef DRC_DISABLE
static struct rbx_ndrc_mon_t s_spike_l;
static unsigned s_ovl_win[3];
static uint32_t s_ovl_seen_l;
#endif
#ifdef VITA
static uint64_t s_spike_li, s_spike_lw;
static uint32_t s_spike_lin;
#endif
void (*psxdrv_spike_board)(char *buf, int size);
int psxdrv_spike_on(void) { return s_spike_ms; }

// ---- GPU recording and replay (diagnostics, 12-07: a heavy scene's drawing taken from the device to time and study it)
// RBX_S12_GREC="from frames file": at frame "from" of the spike count (RBX_S12_SPIKE on), the GPU's inputs for that
// many frames into the file (gpulib's rs12_gpu_rec_*). RBX_S12_GPLAY="file [rounds]": at the first frame the recording
// is replayed (rounds times, default 3), each frame's drawing time and the VRAM hash logged, then the game goes on
extern int rs12_gpu_rec_start(size_t max_words, uint32_t frames);
extern const uint32_t *rs12_gpu_rec_result(size_t *words);
extern int rs12_gpu_replay(const uint32_t *b, size_t words, int with_vblank);
extern uint64_t rs12_gpu_vram_hash(void);
extern uint64_t rs12_gpu_replay_us[256];
static uint32_t s_grec_from, s_grec_frames, s_grec_state;   // (state: 0 off, 1 waiting, 2 recording, 3 written)
static char s_grec_file[160];
static void grec_start(void)
{
	const char *e = getenv("RBX_S12_GREC");
	s_grec_state = e && sscanf(e, "%u %u %159s", &s_grec_from, &s_grec_frames, s_grec_file) == 3 ? 1 : 0;
}
static void grec_frame(void)
{
	if (s_grec_state == 1 && s_spike_f + 1 >= s_grec_from) {
		s_grec_state = rs12_gpu_rec_start((size_t)3 << 20, s_grec_frames) ? 2 : 0;
		rbx_log("s12: GPU recording %s at frame %u", s_grec_state ? "started" : "failed (memory)", (unsigned)s_spike_f);
	} else if (s_grec_state == 2) {
		size_t n = 0;
		const uint32_t *b = rs12_gpu_rec_result(&n);
		if (b) {
			FILE *f = fopen(s_grec_file, "wb");
			const size_t w = f ? fwrite(b, 4, n, f) : 0;
			if (f)
				fclose(f);
			rbx_log("s12: GPU recording of %u frames, %u words into %s%s", (unsigned)b[2], (unsigned)n, s_grec_file,
			        w == n ? "" : ": write failed");
			s_grec_state = 3;
		}
	}
}
static void gplay_once(void)
{
	static int done;
	const char *e = getenv("RBX_S12_GPLAY");
	char file[160];
	int rounds = 3, bands = 0, il = -1;
	if (done || !e || sscanf(e, "%159s %d %d %d", file, &rounds, &bands, &il) < 1)
		return;
	// (the bands for the replay: 1 = one renderer, 2 or 3 split; in the harness the bands run one after the other)
	if (bands == 1)
		rs12_gpu_split_enable(0);
	else if (bands > 1) {
		rs12_gpu_split_set_count(bands);
		rs12_gpu_split_enable(1);
	}
	// (il: allow_interlace for the replay, 1 = field rendering; the vblanks are replayed then, their flips included)
	if (il >= 0)
		rs12_gpu_set_allow_interlace(il);
	done = 1;
	FILE *f = fopen(file, "rb");
	if (!f) {
		rbx_log("s12: GPU replay: no %s", file);
		return;
	}
	fseek(f, 0, SEEK_END);
	const long sz = ftell(f);
	fseek(f, 0, SEEK_SET);
	uint32_t *b = (uint32_t *)malloc((size_t)sz);
	const size_t words = b ? fread(b, 4, (size_t)sz / 4, f) : 0;
	fclose(f);
	extern volatile uint32_t rs12_gpu_split_chunks, rs12_gpu_split_barriers, rs12_gpu_split_solos, rs12_gpu_split_stolen;
	extern volatile uint64_t rs12_gpu_split_busy_us, rs12_gpu_split_busy_c_us, rs12_gpu_split_a_us, rs12_gpu_split_join_us;
	for (int r = 0; r < rounds && b; r++) {
		const uint32_t c0 = rs12_gpu_split_chunks, b0 = rs12_gpu_split_barriers, s0 = rs12_gpu_split_solos,
		               st0 = rs12_gpu_split_stolen;
		const uint64_t a0 = rs12_gpu_split_a_us, j0 = rs12_gpu_split_join_us, hb0 = rs12_gpu_split_busy_us,
		               hc0 = rs12_gpu_split_busy_c_us;
		extern volatile uint32_t rs12_gpu_tex4_updates, rs12_gpu_tex8_updates;
		const uint32_t u4 = rs12_gpu_tex4_updates, u8 = rs12_gpu_tex8_updates;
		const uint64_t t0 = s12_now_us();
		const int fr = rs12_gpu_replay(b, words, il >= 0);
		rbx_log("s12: GPU replay %d: texture cache conversions 4bpp %u, 8bpp %u", r + 1, (unsigned)(rs12_gpu_tex4_updates - u4),
		        (unsigned)(rs12_gpu_tex8_updates - u8));
		const uint64_t t1 = s12_now_us();
		char line[1024];
		int o = 0;
		for (int i = 0; i < fr && i < 256 && o < (int)sizeof(line) - 16; i++)
			o += snprintf(line + o, sizeof(line) - o, " %.1f", rs12_gpu_replay_us[i] / 1000.0);
		rbx_log("s12: GPU replay %d: %d frames in %.1f ms, vram %016llx, chunks %u barriers %u solos %u stolen %u, "
		        "A %.1f join %.1f B %.1f C %.1f ms, ms a frame:%s", r + 1, fr, (t1 - t0) / 1000.0,
		        (unsigned long long)rs12_gpu_vram_hash(), (unsigned)(rs12_gpu_split_chunks - c0),
		        (unsigned)(rs12_gpu_split_barriers - b0), (unsigned)(rs12_gpu_split_solos - s0),
		        (unsigned)(rs12_gpu_split_stolen - st0), (rs12_gpu_split_a_us - a0) / 1000.0,
		        (rs12_gpu_split_join_us - j0) / 1000.0, (rs12_gpu_split_busy_us - hb0) / 1000.0,
		        (rs12_gpu_split_busy_c_us - hc0) / 1000.0, line);
	}
	free(b);
}

static void spike_start(void)
{
	const char *e = getenv("RBX_S12_SPIKE");
	s_spike_ms = e ? atoi(e) : -1;
	s_spike_f = s_spike_after_load = 0;
	grec_start();
#ifndef DRC_DISABLE
#ifndef VITA
	rbx_syncd.on = getenv("RBX_S12_SYNCDIAG") ? 1 : 0;
	{
		extern unsigned int rbx_tc_limit;
		const char *tl = getenv("RBX_S12_TCLIMIT");
		rbx_tc_limit = tl ? (unsigned)atoi(tl) * 1024u : 0;
	}
#endif
	rbx_ndrc_time = s_spike_ms >= 0;
	s_spike_l = rbx_ndrc_mon;
	// (ADR-563, diagnostics) RBX_S12_OVLDIAG=1: "seen" on the spike line (blocks compiled again with the same code),
	// 2: each such block; RBX_S12_OVLWIN="f0 f1 at": at frame "at", the blocks first compiled in f0..f1 still clean
	extern int rbx_ndrc_diag;
	const char *d = getenv("RBX_S12_OVLDIAG");
	rbx_ndrc_diag = d ? atoi(d) : 0;
	s_ovl_win[2] = 0;
	if ((d = getenv("RBX_S12_OVLWIN")) && sscanf(d, "%u %u %u", &s_ovl_win[0], &s_ovl_win[1], &s_ovl_win[2]) != 3)
		s_ovl_win[2] = 0;
#endif
}
static void spike_frame(uint64_t us)
{
	s_spike_f++;
	if (s_spike_ms < 0)
		return;
#ifndef DRC_DISABLE
	const struct rbx_ndrc_mon_t m = rbx_ndrc_mon, l = s_spike_l;
	s_spike_l = m;
	const uint32_t blocks = m.blocks - l.blocks;
	extern uint32_t rbx_ndrc_diag_frame, rbx_ndrc_diag_seen;
	extern int rbx_ndrc_diag;
	extern void rbx_ndrc_diag_window(unsigned f0, unsigned f1);
	rbx_ndrc_diag_frame = s_spike_f + 1;   // (the next frame's compiles)
	const uint32_t seen = rbx_ndrc_diag_seen - s_ovl_seen_l;
	s_ovl_seen_l = rbx_ndrc_diag_seen;
	if (rbx_ndrc_diag && s_ovl_win[2] == s_spike_f)
		rbx_ndrc_diag_window(s_ovl_win[0], s_ovl_win[1]);
#ifdef VITA
	extern volatile uint64_t rs12_ndrc_interp_us, rs12_ndrc_warm_us;
	extern volatile uint32_t rs12_ndrc_interp_n;
	const uint64_t iu = rs12_ndrc_interp_us - s_spike_li, wu = rs12_ndrc_warm_us - s_spike_lw;
	const uint32_t in = rs12_ndrc_interp_n - s_spike_lin;
	s_spike_li = rs12_ndrc_interp_us;
	s_spike_lw = rs12_ndrc_warm_us;
	s_spike_lin = rs12_ndrc_interp_n;
#endif
	const int after_load = s_spike_after_load > 0;
	if (after_load)
		s_spike_after_load--;
	char bd[160] = "";
	if (psxdrv_spike_board)   // (always: the board's counters are per frame)
		psxdrv_spike_board(bd, sizeof(bd));
	if (!after_load && us < (uint64_t)s_spike_ms * 1000u && blocks < 16)
		return;
	char sn[24] = "";
	if (rbx_ndrc_diag)
		snprintf(sn, sizeof(sn), ", seen %u", (unsigned)seen);
	rbx_log("s12: spike f%u%s emu %.1f ms: ndrc %u blocks (%u insns) %.1f ms, "
#ifdef VITA
	        "interp %.1f ms x%u, lends %.1f ms, "
#endif
	        "inv %u (by Clear %u), restored %u, kept %u%s, pc %08x%s",
	        (unsigned)s_spike_f, after_load ? " (after a load)" : "", us / 1000.0, (unsigned)blocks,
	        (unsigned)(m.insns - l.insns), (double)(m.compile_ns - l.compile_ns) / 1e6,
#ifdef VITA
	        iu / 1000.0, (unsigned)in, wu / 1000.0,
#endif
	        (unsigned)(m.inv - l.inv), (unsigned)(m.inv_clear - l.inv_clear), (unsigned)(m.restored - l.restored),
	        (unsigned)(m.kept - l.kept), sn, (unsigned)psxRegs.pc, bd);
#else
	(void)us;
#endif
}

void psxdrv_frame(void)
{
	// the recompiler and the H8 code write the block from this thread (ReSys12 opened it at new_dynarec_init on its
	// emulation thread; here rbx_init ran on the loader thread)
	vm_hold();
#ifndef DRC_DISABLE
	{ // harness RBX_S12_IDLESTAT=1: polling loop skips every 300 frames (idle_skip.c)
		extern unsigned int ndrc_idle_stat[3];
		static int on = -1, n;
		if (on < 0)
			on = getenv("RBX_S12_IDLESTAT") != NULL;
		if (on && ++n % 300 == 0) {
			printf("idle: %u checks, %u skips, %u passes skipped a frame\n", ndrc_idle_stat[0] / 300,
				ndrc_idle_stat[1] / 300, ndrc_idle_stat[2] / 300);
			memset(ndrc_idle_stat, 0, sizeof(ndrc_idle_stat));
		}
	}
#endif
	const uint64_t fa = s12_now_us();
	s_b->inputs();
	psxRegs.stop = 0;
	psxCpu->Execute(&psxRegs);
	snd_frame();
	if (s_spike_ms >= 0)
		spike_frame(s12_now_us() - fa);
#if !defined(DRC_DISABLE) && !defined(VITA)
	if (rbx_syncd.on && ++rbx_syncd.on > 61) {   // (diagnostics: RBX_S12_SYNCDIAG, a line a second)
		static struct rbx_ndrc_mon_t l;
		static uint32_t f;
		f += 60;
		extern volatile uint32_t rs12_emu_sync_bytes_kb, rs12_emu_sync_max;
		rbx_log("s12: syncdiag f%u: blocks %u inv %u, syncs %u (%.1f KB, max %u KB, %u over 16 KB), compiles' spans %u (%.1f KB, max %.1f KB, %u over 64 KB), "
		        "by ranges %u KB (max %.1f KB), wraps %u",
		        (unsigned)f, rbx_ndrc_mon.blocks - l.blocks, rbx_ndrc_mon.inv - l.inv, rbx_syncd.calls, rbx_syncd.bytes / 1024.0,
		        rbx_syncd.smax >> 10, rbx_syncd.sbig, rbx_syncd.unions, rbx_syncd.ubytes / 1024.0, rbx_syncd.umax / 1024.0, rbx_syncd.big,
		        (unsigned)rs12_emu_sync_bytes_kb, rs12_emu_sync_max / 1024.0, rbx_syncd.wraps);
		rs12_emu_sync_bytes_kb = rs12_emu_sync_max = 0;
		l = rbx_ndrc_mon;
		rbx_syncd.calls = rbx_syncd.unions = rbx_syncd.big = rbx_syncd.wraps = rbx_syncd.umax = rbx_syncd.smax = rbx_syncd.sbig = 0;
		rbx_syncd.bytes = rbx_syncd.ubytes = 0;
		rbx_syncd.on = 1;
	}
#endif
	if (s_grec_state)
		grec_frame();
	gplay_once();
	if (s_hash_on > 1) {   // (RBX_S12_HASH=2: each frame, as ReSys12's harness --checkpoint 1)
		static int f;
		fprintf(stderr, "f%d pc %08x hash %016llx flips %u\n", ++f, psxRegs.pc, (unsigned long long)s_hash, s_flips);
	}
	if (*s_b->nv_dirty && ++s_eep_frames >= 120) {   // (written two seconds after the game's last change)
		s_eep_frames = 0;
		eep_save(0);
	}
#ifdef VITA
	const uint64_t fw = s12_now_us();
#endif
	rbx_video_wait_idle();
#ifdef VITA
	{
		const uint64_t fe = s12_now_us();
		s_rc_wait_us += fe - fw;
		s_rc_emu_us += fw - fa;
	}
	flip_wait(fa);
#endif
	take_picture();
	rbx_video_frame_done();
#ifdef VITA
	frame_vita();
#endif
#ifndef DRC_DISABLE
	warm_frame();
#ifndef VITA
	if (s_warm_host && s_spike_ms >= 0)
		s_spike_l = rbx_ndrc_mon;   // (the hosts: the spike line counts the frame's own compiles, not the list's)
#endif
#endif
}

// ---- save states: ReSys12's (the PS1 core, the board, the sub CPU, the C352) as one block, at a frame's end ----
static int state_io(void *ctx, int load)
{
	rbx_video_wait_idle();
	rbx_aux_sync();
	size_t n = 0;
	vm_hold();   // (a state may be loaded before the first frame: the load clears the translation cache)
	// (loading: a buffer of the size this game's states have, ADR-541: not a whole state written for it each time)
	uint8_t *buf = load ? s12_state_buffer(&n) : s12_state_save(&n);
	if (!buf)
		return -1;
	int rc = rbx_state_io(ctx, "s12", buf, (uint32_t)n);
	if (!rc && load && !rbx_state_checking(ctx)) {
		rc = s12_state_load(buf, n);
		s_spike_after_load = 8;   // (the spike line: the frames after a load)
#ifndef DRC_DISABLE
		// (no boot screens to compile the list behind: the short slices from now on, as ReSys12's state load)
		if (!rc && Config.Cpu == CPU_DYNAREC) {
			extern volatile uint32_t rs12_ndrc_load_blocks;
			extern volatile uint64_t rs12_ndrc_load_us;
			const uint32_t lb = rs12_ndrc_load_blocks;
			const uint64_t lu = rs12_ndrc_load_us;
			rs12_ndrc_warm_boot_end();
			extern volatile uint32_t rs12_ndrc_load_inner, rs12_ndrc_load_recent;
			static uint32_t li, lr;
			if (rs12_ndrc_load_blocks != lb)   // (ADR-564; ADR-568: the entries left to the lends, inside others; ADR-569)
				rbx_log("s12: the load compiled %u blocks of the code around it (%.1f ms), %u run in recent sessions first, "
				        "left %u inside others", (unsigned)(rs12_ndrc_load_blocks - lb), (double)(rs12_ndrc_load_us - lu) / 1000.0,
				        (unsigned)(rs12_ndrc_load_recent - lr), (unsigned)(rs12_ndrc_load_inner - li));
			li = rs12_ndrc_load_inner;
			lr = rs12_ndrc_load_recent;
		}
#endif
	}
	free(buf);
	// the samples of the frame's batch, rendered and not yet played (the next frame plays them): kept, so that a
	// state loaded plays on exactly as the game it was saved from
	const uint32_t sn = (uint32_t)(sizeof(int32_t) + S12_SOUND_MAX_FRAMES * 4);
	uint8_t *sb = rc ? NULL : (uint8_t *)calloc(1, sn);
	if (!rc && !sb)
		rc = -1;
	if (!rc) {
		const int32_t cnt = s_snd_batch || s_snd_loaded ? s_snd_n : 0;
		memcpy(sb, &cnt, sizeof(cnt));
		memcpy(sb + sizeof(cnt), s_snd_out, S12_SOUND_MAX_FRAMES * 4);
		rc = rbx_state_io(ctx, "s12snd", sb, sn);
		if (!rc && load && !rbx_state_checking(ctx)) {
			int32_t c;
			memcpy(&c, sb, sizeof(c));
			s_snd_n = c < 0 ? 0 : c > S12_SOUND_MAX_FRAMES ? S12_SOUND_MAX_FRAMES : c;
			memcpy(s_snd_out, sb + sizeof(c), S12_SOUND_MAX_FRAMES * 4);
			s_snd_batch = NULL;   // (the sound picks up from the loaded C352 state)
			s_snd_todo = 0;
			s_snd_loaded = 1;
		}
		free(sb);
	}
	return rc;
}
int psxdrv_save(void *ctx) { return state_io(ctx, 0); }
int psxdrv_load(void *ctx) { return state_io(ctx, 1); }
