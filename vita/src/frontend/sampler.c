// The sampled activity profiler (sampler.h, ADR-155). The emulation thread only stores what it does in rbx_prof_cur;
// this thread wakes every 250 us (sceKernelDelayThread), counts the value it finds, and every 5 seconds logs the shares
// by size with its sample count (a count far below 20000 a window: the thread was starved, the shares are biased).
// No clock calls on the emulation thread (a Vita clock read is a system call, ~0.5 us)
#include "frontend/sampler.h"

#include <stdio.h>
#include <string.h>

#include <psp2/io/stat.h>
#include <psp2/kernel/cpu.h>
#include <psp2/kernel/threadmgr.h>

#include "frontend/core_api.h"
#include "frontend/settings.h"
#include "frontend/threads.h"
#include "platform/log.h"
#include "platform/timer.h"

#ifdef RBX_ENABLE_LOG

#define PERIOD_US 250
#define REPORT_US 5000000u

static SceUID s_thread = -1;
static volatile int s_run;

// (RBX_DATA_DIR "profpc": the samples in the JIT counted by the block entered last, rbx_prof_pc; the top 16 a report)
#define PC_N 4096
static struct { uint32_t pc, n; } s_pc[PC_N];
static int s_jit_id = -2;
static void pc_count(uint32_t pc)
{
	uint32_t h = (pc * 2654435761u) >> 20;
	for (int k = 0; k < 64; k++, h = (h + 1) & (PC_N - 1))
		if (s_pc[h].pc == pc || !s_pc[h].n) {
			s_pc[h].pc = pc;
			s_pc[h].n++;
			return;
		}
}
static void pc_report(unsigned total)
{
	char line[480];
	int len = snprintf(line, sizeof(line), "profpc: of %u:", total);
	for (int k = 0; k < 16 && len < (int)sizeof(line) - 24; k++) {
		int best = -1;
		for (int i = 0; i < PC_N; i++)
			if (s_pc[i].n && (best < 0 || s_pc[i].n > s_pc[best].n))
				best = i;
		if (best < 0)
			break;
		len += snprintf(line + len, sizeof(line) - len, " %08x %.1f", (unsigned)s_pc[best].pc, 100.0 * s_pc[best].n / total);
		s_pc[best].n = 0;
	}
	RBX_LOG("%s", line);
	memset(s_pc, 0, sizeof(s_pc));
}

// (the game's threads: each one's share of the window it ran, the times another thread took its core, its core)
#define WATCH_N 16
static SceUID s_watch[WATCH_N];
static uint64_t s_wrun[WATCH_N];
static uint32_t s_wpre[WATCH_N];
static int s_nwatch;
void rbx_sampler_watch(int uid)
{
	if (uid >= 0 && s_nwatch < WATCH_N)
		s_watch[s_nwatch++] = uid;
}
static void watch_report(uint64_t us)
{
	char line[480];
	int len = snprintf(line, sizeof(line), "threads:");
	for (int i = 0; i < s_nwatch && len < (int)sizeof(line) - 48; i++) {
		SceKernelThreadInfo ti;
		memset(&ti, 0, sizeof(ti));
		ti.size = sizeof(ti);
		if (sceKernelGetThreadInfo(s_watch[i], &ti) < 0)
			continue;
		const uint64_t run = ti.runClocks;
		if (s_wrun[i] && us)
			len += snprintf(line + len, sizeof(line) - len, " %.10s %.1f%% p%u c%d", ti.name + (ti.name[0] == 'r' && ti.name[3] == '_' ? 4 : 0),
			                100.0 * (double)(run - s_wrun[i]) / (double)us, (unsigned)(ti.threadPreemptCount - s_wpre[i]),
			                (int)ti.lastExecutedCpuId);
		s_wrun[i] = run;
		s_wpre[i] = ti.threadPreemptCount;
	}
	RBX_LOG("%s", line);
}

static void report(const unsigned *n, unsigned total, uint64_t us)
{
	unsigned left[RBX_PROF_IDS + 1];
	memcpy(left, n, sizeof(left));
	char line[480];
	int len = snprintf(line, sizeof(line), "prof: n %u (%.0f ms):", total, us / 1000.0);
	for (;;) {   // (the largest share first; under 0.1% left out)
		int best = -1;
		for (int i = 0; i <= RBX_PROF_IDS; i++)
			if (left[i] && (best < 0 || left[i] > left[best]))
				best = i;
		if (best < 0 || left[best] * 1000u < total || len >= (int)sizeof(line) - 24)
			break;
		const char *nm = best < RBX_PROF_IDS ? rbx_prof_get_name((unsigned)best) : "?";
		if (nm[0])
			len += snprintf(line + len, sizeof(line) - len, " %s %.1f", nm, 100.0 * left[best] / total);
		else
			len += snprintf(line + len, sizeof(line) - len, " id%d %.1f", best, 100.0 * left[best] / total);
		left[best] = 0;
	}
	RBX_LOG("%s", line);
}

// (the frame being sampled: its own counts; at its end the emulation thread says how long it took, a slow one is logged)
static volatile unsigned s_fgen, s_femu, s_fno;
void rbx_sampler_frame(unsigned emu_us)
{
	s_femu = emu_us;
	s_fgen++;
}
// (profpc: the frame's own JIT samples by PC too, the top 4 on its profslow line)
static uint32_t s_fpc[256];
static unsigned s_fpcn;
static void frame_report(const unsigned *n, unsigned total, unsigned emu_us)
{
	char line[480];
	int len = snprintf(line, sizeof(line), "profslow: f%u emu %.1f ms, n %u:", s_fno, emu_us / 1000.0, total);
	for (int i = 0; i <= RBX_PROF_IDS && len < (int)sizeof(line) - 24; i++)
		if (n[i] * 20u >= total && n[i]) {   // (5% or more)
			const char *nm = i < RBX_PROF_IDS ? rbx_prof_get_name((unsigned)i) : "?";
			len += snprintf(line + len, sizeof(line) - len, " %s %u", nm[0] ? nm : "?", n[i]);
		}
	for (int k = 0; k < 4 && s_fpcn && len < (int)sizeof(line) - 24; k++) {
		unsigned best = 0, bn = 0;
		for (unsigned i = 0; i < s_fpcn; i++) {
			if (s_fpc[i] == 0xFFFFFFFFu)
				continue;
			unsigned c = 0;
			for (unsigned j = i; j < s_fpcn; j++)
				c += s_fpc[j] == s_fpc[i];
			if (c > bn) {
				bn = c;
				best = s_fpc[i];
			}
		}
		if (!bn)
			break;
		len += snprintf(line + len, sizeof(line) - len, "%s %08x %u", k ? "" : " | pc", (unsigned)best, bn);
		for (unsigned i = 0; i < s_fpcn; i++)
			if (s_fpc[i] == best)
				s_fpc[i] = 0xFFFFFFFFu;
	}
	RBX_LOG("%s", line);
}

static int sampler_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	unsigned n[RBX_PROF_IDS + 1];
	static unsigned fn[RBX_PROF_IDS + 1];
	unsigned total = 0, ftotal = 0, gen = s_fgen;
	memset(n, 0, sizeof(n));
	uint64_t t0 = rbx_time_us();
	while (s_run) {
		sceKernelDelayThread(PERIOD_US);
		const unsigned a = rbx_prof_cur;
		n[a < RBX_PROF_IDS ? a : RBX_PROF_IDS]++;
		if (gen != s_fgen) {   // (a frame ended since the last sample: its counts, logged when it was slow)
			gen = s_fgen;
			s_fno++;
			if (s_femu > 20000 && ftotal)
				frame_report(fn, ftotal, s_femu);
			memset(fn, 0, sizeof(fn));
			ftotal = 0;
			s_fpcn = 0;
		}
		fn[a < RBX_PROF_IDS ? a : RBX_PROF_IDS]++;
		ftotal++;
		if (rbx_prof_pc_on) {
			if (s_jit_id == -2) {
				s_jit_id = -1;
				for (unsigned i = 0; i < RBX_PROF_IDS; i++)
					if (!strcmp(rbx_prof_get_name(i), "sh3 jit") || !strcmp(rbx_prof_get_name(i), "a7 jit") ||
					    !strcmp(rbx_prof_get_name(i), "msh2"))   // (ST-V's master SH-2)
						s_jit_id = (int)i;
			}
			if ((int)a == s_jit_id) {
				const uint32_t pc = *rbx_prof_pc_src;
				pc_count(pc);
				if (s_fpcn < 256)
					s_fpc[s_fpcn++] = pc;
			} else if (!strcmp(rbx_prof_get_name(a < RBX_PROF_IDS ? a : 0), "ssh2"))   // (the slave SH-2's: PC + 1)
				pc_count(*rbx_prof_pc_src | 1);
		}
		total++;
		if ((total & 255) == 0) {   // (the clock read here, on this thread, every 64 ms or so)
			const uint64_t t = rbx_time_us();
			if (t - t0 >= REPORT_US) {
				report(n, total, t - t0);
				watch_report(t - t0);
				if (rbx_prof_pc_on) {
					pc_report(total);
					s_jit_id = -2;   // (looked up again: the next game's CPU)
				}
				memset(n, 0, sizeof(n));
				total = 0;
				t0 = t;
			}
		}
	}
	return sceKernelExitDeleteThread(0);
}

void rbx_sampler_start(void)
{
	if (s_thread >= 0)
		return;
	SceIoStat st;
	const int hi = sceIoGetstat(RBX_DATA_DIR "profhi", &st) >= 0;
	rbx_prof_pc_on = sceIoGetstat(RBX_DATA_DIR "profpc", &st) >= 0;
	if (!hi && sceIoGetstat(RBX_DATA_DIR "prof", &st) < 0)
		return;
	// (CPU3: the second blitter lane's core, 110; lowest 191 = below everything there, or 64 = above it. CPU3 closed:
	// CPU2, below or above the render thread and the first lane)
	rbx_sampler_watch(sceKernelGetThreadId());   // (the emulation thread)
	const int cpu3 = rbx_cpu3_usable();
	const int prio = hi ? 64 : 191;
	s_run = 1;
	s_thread = sceKernelCreateThread("rbx_sampler", sampler_thread, prio, 0x8000, 0,
		cpu3 ? 0x00080000 : SCE_KERNEL_CPU_MASK_USER_2, NULL);
	if (s_thread < 0) {
		RBX_LOG("prof: sampler thread create failed 0x%08x", s_thread);
		s_run = 0;
		return;
	}
	sceKernelStartThread(s_thread, 0, NULL);
	RBX_LOG("prof: sampler on CPU%d, priority %d, every %d us", cpu3 ? 3 : 2, prio, PERIOD_US);
}

void rbx_sampler_stop(void)
{
	s_nwatch = 0;   // (the next game's threads registered as they start)
	memset(s_wrun, 0, sizeof(s_wrun));
	if (s_thread < 0)
		return;
	s_run = 0;
	sceKernelWaitThreadEnd(s_thread, NULL, NULL);
	s_thread = -1;
}

#else

void rbx_sampler_start(void) {}
void rbx_sampler_stop(void) {}
void rbx_sampler_watch(int uid) { (void)uid; }
void rbx_sampler_frame(unsigned emu_us) { (void)emu_us; }

#endif
