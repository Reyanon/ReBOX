// The frame buffer (present.h, ADR-195). Without it the emulation thread draws each frame with vita2d and swaps; the
// swap (sceGxmDisplayQueueAddEntry) blocks while vita2d's display queue holds 2 swaps, so a slow frame can only use
// what that queue has banked. With it, a present thread does the drawing and the swap, and the emulation thread posts
// the frame number and goes on to the next frame; one posted frame (ADR-595: up to "pdepth" frames, testing) may wait
// behind the one being shown, so the emulation banks that much more time on its light frames.
//
// Threads: only one thread builds GXM commands at a time. While the present thread runs, the emulation thread calls no
// vita2d drawing (it still writes the overlay canvases' textures and layer positions, as it did while the GPU read
// them late); before it draws itself (menu, state load, reset, game end) it drains the queue, after which the present
// thread waits on its semaphore and touches nothing. The neon corridor (border Graphic) is kicked and drawn by the
// present thread only, as it was by the emulation thread alone before.
#include <stdlib.h>
#include "sampler.h"
#include "frontend/present.h"

#include <stdio.h>
#include <string.h>

#include <psp2/io/stat.h>
#include <psp2/kernel/threadmgr.h>
#include <vita2d.h>

#include "frontend/settings.h"
#include "frontend/video.h"
#include "platform/log.h"
#include "platform/timer.h"

// CPU0 with the emulation thread (main, 160): the same core does the same drawing as before, and above it so a frame
// is drawn and swapped as soon as the display has room (sound 64-100 are on CPU1, the render thread 80 on CPU2)
#define PRESENT_PRIORITY 150
#define PRESENT_STACK    (64 * 1024)

static SceUID s_th = -1;
static SceUID s_full = -1;    // posted frames not yet taken (0..depth): the present thread waits on it
static SceUID s_empty = -1;   // room for posted frames (0..depth): the emulation thread waits on it
static volatile int s_quit;
// (ADR-595) the posted frames, a ring of depth (1, as ADR-195, to RBX_PRESENT_MAXQ: the data folder's "pdepth", testing):
// the emulation may run that many frames ahead of the one being drawn, banking time on light frames for heavy runs
static volatile uint64_t s_q[RBX_PRESENT_MAXQ];   // (an entry written before s_full is signalled)
static uint32_t s_wi, s_ri;                       // (the emulation thread's / the present thread's next entry)
static int s_depth = 1;
static int s_depth_file;   // (the data folder's "pdepth", testing: 0 none)
static int depth_now(void);
static volatile uint32_t s_posted, s_shown;    // frames posted / swapped (rbx_present_drain)

#ifdef RBX_ENABLE_LOG
// (log builds) every 300 frames shown: the emulation thread's wait for room, the present thread's drawing and swap,
// and the vblanks with no new frame (the time between two swaps returning, past one vblank: the display showed the
// last frame again)
static struct {
	uint64_t wait_sum, draw_sum, swap_sum, last_swap;
	uint32_t wait_max, draw_max, swap_max, n, repeats, queued, qsum;
} s_st;
#endif

static int present_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	for (;;) {
		if (sceKernelWaitSema(s_full, 1, NULL) < 0 || s_quit)
			break;
		const uint64_t n = s_q[s_ri];
		s_ri = (s_ri + 1) % RBX_PRESENT_MAXQ;
		sceKernelSignalSema(s_empty, 1);   // (taken: the emulation thread may post the next one)
#ifdef RBX_ENABLE_LOG
		const uint64_t t0 = rbx_time_us();
#endif
		rbx_video_wait_rendered(n);   // (asleep: a spin here would hold the emulation thread off CPU0)
		vita2d_start_drawing();
		vita2d_clear_screen();
		rbx_video_draw_rendered(n);
		rbx_video_draw_layers();
		vita2d_end_drawing();
		// the corridor's moving parts for the next frame, made on CPU1 while this one waits for the display (its vertex
		// buffers rotate by three: the one written now was read by the scene two swaps back)
		rbx_video_kick_border();
#ifdef RBX_ENABLE_LOG
		const uint64_t t1 = rbx_time_us();
#endif
		vita2d_swap_buffers();
#ifdef RBX_ENABLE_LOG
		const uint64_t t2 = rbx_time_us();
		const uint32_t d = (uint32_t)(t1 - t0), s = (uint32_t)(t2 - t1);
		s_st.draw_sum += d;
		s_st.swap_sum += s;
		if (d > s_st.draw_max) s_st.draw_max = d;
		if (s > s_st.swap_max) s_st.swap_max = s;
		if (s_st.last_swap && t2 - s_st.last_swap > 16683 + 8000)
			s_st.repeats += (uint32_t)((t2 - s_st.last_swap - 8000) / 16683);
		s_st.last_swap = t2;
		{
			int v = 0;
			SceKernelSemaInfo si;
			si.size = sizeof(si);
			if (sceKernelGetSemaInfo(s_full, &si) >= 0)
				v = si.currentCount;
			s_st.queued += v > 0;   // (the next frame already waiting as this one went to the display)
			s_st.qsum += (uint32_t)v;
		}
		if (++s_st.n == 300) {
			RBX_LOG("present: 300 frames, repeated vblanks %u, next frame queued %u%% (avg %.2f of %d), emu wait %.2f/%.2f ms, "
				"draw %.2f/%.2f ms, swap %.2f/%.2f ms (avg/max)", s_st.repeats, s_st.queued * 100 / 300, s_st.qsum / 300.0,
				s_depth, s_st.wait_sum / 300000.0,
				s_st.wait_max / 1000.0, s_st.draw_sum / 300000.0, s_st.draw_max / 1000.0, s_st.swap_sum / 300000.0,
				s_st.swap_max / 1000.0);
			const uint64_t keep = s_st.last_swap;
			memset(&s_st, 0, sizeof(s_st));
			s_st.last_swap = keep;
		}
#endif
		__atomic_add_fetch(&s_shown, 1, __ATOMIC_RELEASE);
	}
	return sceKernelExitDeleteThread(0);
}

int rbx_present_running(void) { return s_th >= 0; }

int rbx_present_start(void)
{
	if (s_th >= 0)
		return 0;
	s_quit = 0;
	s_posted = s_shown = 0;
	s_wi = s_ri = 0;
	s_depth = depth_now();
#ifdef RBX_ENABLE_LOG
	memset(&s_st, 0, sizeof(s_st));
#endif
	s_full = sceKernelCreateSema("rbx_pfull", 0, 0, s_depth, NULL);
	s_empty = sceKernelCreateSema("rbx_pempty", 0, s_depth, s_depth, NULL);
	const int cpu = getenv("RBX_PRESENT_CPU") ? atoi(getenv("RBX_PRESENT_CPU")) : 0;
	if (s_full >= 0 && s_empty >= 0)
		s_th = sceKernelCreateThread("rbx_present", present_thread, PRESENT_PRIORITY, PRESENT_STACK, 0,
			cpu == 1 ? SCE_KERNEL_CPU_MASK_USER_1 : cpu == 2 ? SCE_KERNEL_CPU_MASK_USER_2 : SCE_KERNEL_CPU_MASK_USER_0, NULL);
	if (s_th < 0 || sceKernelStartThread(s_th, 0, NULL) < 0 || (rbx_sampler_watch(s_th), 0)) {
		RBX_LOG("present: thread failed 0x%08x (frames shown by the emulation thread)", (unsigned)s_th);
		if (s_th >= 0)
			sceKernelDeleteThread(s_th);
		s_th = -1;
		if (s_full >= 0)
			sceKernelDeleteSema(s_full);
		if (s_empty >= 0)
			sceKernelDeleteSema(s_empty);
		s_full = s_empty = -1;
		return -1;
	}
	RBX_LOG("present: frame buffer on (%d frame%s), present thread on CPU%d, priority %d", s_depth, s_depth > 1 ? "s" : "",
		cpu, PRESENT_PRIORITY);
	return 0;
}

void rbx_present_post(uint64_t frame_n)
{
#ifdef RBX_ENABLE_LOG
	const uint64_t t0 = rbx_time_us();
#endif
	sceKernelWaitSema(s_empty, 1, NULL);   // (a frame still queued: the emulation is a frame ahead, it waits here)
#ifdef RBX_ENABLE_LOG
	const uint32_t w = (uint32_t)(rbx_time_us() - t0);
	s_st.wait_sum += w;   // (written by this thread only; logged by the present thread, a torn read is a log line off)
	if (w > s_st.wait_max)
		s_st.wait_max = w;
#endif
	s_q[s_wi] = frame_n;
	s_wi = (s_wi + 1) % RBX_PRESENT_MAXQ;
	s_posted++;
	sceKernelSignalSema(s_full, 1);
}

void rbx_present_drain(void)
{
	if (s_th < 0)
		return;
	while (__atomic_load_n(&s_shown, __ATOMIC_ACQUIRE) != s_posted)
		sceKernelDelayThread(200);
}

void rbx_present_stop(void)
{
	if (s_th < 0)
		return;
	rbx_present_drain();
	s_quit = 1;
	sceKernelSignalSema(s_full, 1);
	sceKernelWaitThreadEnd(s_th, NULL, NULL);
	s_th = -1;
	sceKernelDeleteSema(s_full);
	sceKernelDeleteSema(s_empty);
	s_full = s_empty = -1;
	RBX_LOG("present: frame buffer off");
}

// --- the setting ---
static int s_cv1k;        // the running game is a Cave CV1000 one (Auto = on)
static int s_stv;         // a Sega ST-V one (Auto = on: a frame over 16.7 ms between shorter ones is not seen)
static int s_eo2d;        // an Eolith Gradation 2D one (Auto = on, 2 frames: Fortress 2's shell bursts, ADR-596)
static int s_force = -1;  // the data folder's runahead0 / runahead1 (testing): -1 none

void rbx_present_set_board(const char *board)
{
	s_cv1k = board && !strcmp(board, "Cave CV1000");
	s_eo2d = board && !strcmp(board, "Eolith Gradation 2D");
	s_stv = board && !strcmp(board, "Sega ST-V");
}

void rbx_present_check_files(void)
{
	SceIoStat st;
	if (sceIoGetstat(RBX_DATA_DIR "runahead1", &st) >= 0)
		s_force = 1;
	else if (sceIoGetstat(RBX_DATA_DIR "runahead0", &st) >= 0)
		s_force = 0;
	if (s_force >= 0)
		RBX_LOG("present: frame buffer %s for every game (runahead%d)", s_force ? "on" : "off", s_force);
	FILE *f = fopen(RBX_DATA_DIR "pdepth", "r");   // (ADR-595, testing: the frames the queue holds, 1..RBX_PRESENT_MAXQ)
	if (f) {
		int d = 0;
		if (fscanf(f, "%d", &d) == 1 && d >= 1 && d <= RBX_PRESENT_MAXQ)
			s_depth_file = d;
		fclose(f);
		RBX_LOG("present: queue of %d frame%s (pdepth)", s_depth_file, s_depth_file > 1 ? "s" : "");
	}
}

// (the queue a start makes: "pdepth", else 2 on Auto for an Eolith Gradation 2D game, else 1)
static int depth_now(void)
{
	if (s_depth_file)
		return s_depth_file;
	return s_eo2d && g_settings.frame_buffer == RBX_FRAMEBUF_AUTO && s_force < 0 ? 2 : 1;
}

int rbx_present_depth(void) { return s_th >= 0 ? s_depth : depth_now(); }

// (the frames of sound the ring holds past the DRC target: the queue's, and on an Eolith Gradation 2D game two more, its
// sound falls behind in Fortress 2's shell bursts longer than the picture does, ADR-596)
int rbx_present_audio_frames(void) { return rbx_present_depth() + (s_eo2d ? 2 : 0); }

int rbx_present_wanted(void)
{
	if (s_force >= 0)
		return s_force;
	return g_settings.frame_buffer == RBX_FRAMEBUF_AUTO ? (s_cv1k || s_eo2d || s_stv) : g_settings.frame_buffer == RBX_FRAMEBUF_ONE;
}

const char *rbx_present_auto_text(void)
{
	return s_eo2d ? "Auto (2 frames)" : s_cv1k || s_stv ? "Auto (1 frame)" : "Auto (Off)";
}
