/* ReBOX: from ReSys12 vita/src/frontend/rs12_threads_vita.c; the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */
// ReSys12: Vita implementation of the small thread API pcsx_rearmed's gpulib uses for threaded rendering
// (frontend/pcsxr-threads.h: sthread/slock/scond, normally libretro-common rthreads). GPL-2.0-or-later.
// The GPU thread is pinned to CPU2 (CPU0 = emulation, CPU1 = sound).
#ifdef __vita__
#include <stdlib.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/threadmgr.h>

#include "../../../src/core/psx/frontend/pcsxr-threads.h"

int pcsxr_sthread_core_count = 3;
int rs12_drc_cpu_mask = 0x80000; // CPU3 (shared with the system; CPU1 has the sound and the GPU helper: audio
// underruns there while compiling); the frontend may change it before the core starts
int rs12_drc_prio = 0x49;          // ReBOX (ADR-420): the compiler thread's priority (RBX_S12_DRCPRIO, A/B)
// ReBOX (ADR-420): the first split helper (CPU1). ReSys12 had it at 0x4A below its sound thread (0x48); ReBOX's C352
// worker (rbx_ym, threads.c) is at 80, so 0x4A put the helper, which spins 600 us after each band, above the sound
// job: a late batch is then run by the emulation thread itself at the frame end (aux_sync). Below 80 by default, as
// in ReSys12 (RBX_S12_SPLITPRIO, A/B: 0x4A as before)
int rs12_split_helper1_prio = 0x51;

struct sthread {
	SceUID uid;
	void (*func)(void *);
	int drc;
};
struct slock {
	SceKernelLwMutexWork m;
};
struct scond {
	SceKernelLwCondWork c;
	struct slock *bound; // LwCond is created on a mutex; bound on first wait
};

void pcsxr_sthread_init(void)
{
}

// ReBOX: the counters and helpers ReSys12's frontend (vita/src/frontend/main.c, platform/log.c) gave the PS1 core
// (measurements: read by nobody here yet)
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
volatile uint64_t rs12_ndrc_compile_us; // new_dynarec.c: recompiler time / blocks compiled
volatile uint32_t rs12_ndrc_blocks;
volatile uint64_t rs12_ndrc_cpu_us;     // new_dynarec.c: the compiling thread's run time in the compiler
volatile int rs12_rw_hit[5], rs12_rw_max[11]; // gpu_async.c: VRAM read rectangle waits
volatile int rs12_rw_full[6];           // gpu_async.c: VRAM reads that needed a full sync
volatile uint64_t rs12_ndrc_sync_us;    // new_dynarec.c: sceKernelSyncVMDomain time / calls
volatile uint32_t rs12_ndrc_syncs;
// run time of the calling thread (us)
uint64_t rs12_thread_run_us(void)
{
	SceKernelThreadInfo ti;
	ti.size = sizeof(ti);
	if (sceKernelGetThreadInfo(0, &ti) < 0)
		return 0;
	return (uint64_t)ti.runClocks;
}
extern void rbx_log(const char *fmt, ...);
void rs12_log_printf(const char *fmt, ...)
{
	char b[256];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	rbx_log("%s", b);
}

// ReBOX: CPU3 as the frontend found it (threads.c rbx_cpu3_usable: the kernel helper or a plugin opens it)
extern int rbx_cpu3_usable(void);
int rs12_cpu3_usable(void) { return rbx_cpu3_usable(); }

// a thread meant for CPU3: there when it can be, else on CPU1
int rs12_cpu3_mask(void)
{
	return rs12_cpu3_usable() ? 0x80000 : SCE_KERNEL_CPU_MASK_USER_1;
}

static int thread_entry(SceSize args, void *argp)
{
	struct sthread *t = *(struct sthread **)argp;
	(void)args;
	t->func(NULL);
	return 0;
}

struct sthread *pcsxr_sthread_create(void (*thread_func)(void *), enum pcsxr_thread_type type)
{
	struct sthread *t = (struct sthread *)calloc(1, sizeof(*t));
	if (!t)
		return NULL;
	t->func = thread_func;
	t->drc = type == PCSXRT_DRC;
	// GPU rendering: CPU2, just below the audio output thread (64) so sound never starves.
	// Recompiler (compiles blocks while the emulation thread interprets them): CPU1 below the sound thread (0x48) and
	// above the split render helper (0x4A, whose share the GPU thread takes over when the helper is late)
	const int prio = type == PCSXRT_GPU ? 65 : type == PCSXRT_DRC ? rs12_drc_prio : 0x60;
	int cpu = type == PCSXRT_GPU ? SCE_KERNEL_CPU_MASK_USER_2 : SCE_KERNEL_CPU_MASK_USER_1;
	if (type == PCSXRT_DRC) { // measurements: the compiler's CPU mask from ux0:data/resys12/drccpu (0x80000 = CPU3)
		extern int rs12_drc_cpu_mask;
		if (rs12_drc_cpu_mask)
			cpu = rs12_drc_cpu_mask;
	}
	t->uid = sceKernelCreateThread("rs12_psxthr", thread_entry, prio, 0x20000, 0, cpu, NULL);
	if (t->uid < 0) {
		free(t);
		return NULL;
	}
	sceKernelStartThread(t->uid, sizeof(t), &t);
	return t;
}

void sthread_join(struct sthread *t)
{
	if (!t)
		return;
	sceKernelWaitThreadEnd(t->uid, NULL, NULL);
	sceKernelDeleteThread(t->uid);
	free(t);
}

struct slock *slock_new(void)
{
	struct slock *l = (struct slock *)calloc(1, sizeof(*l));
	if (l && sceKernelCreateLwMutex(&l->m, "rs12_slock", 0, 0, NULL) < 0) {
		free(l);
		return NULL;
	}
	return l;
}

void slock_free(struct slock *l)
{
	if (!l)
		return;
	sceKernelDeleteLwMutex(&l->m);
	free(l);
}

void slock_lock(struct slock *l)
{
	sceKernelLockLwMutex(&l->m, 1, NULL);
}

void slock_unlock(struct slock *l)
{
	sceKernelUnlockLwMutex(&l->m, 1);
}

struct scond *scond_new(void)
{
	return (struct scond *)calloc(1, sizeof(struct scond));
}

void scond_free(struct scond *c)
{
	if (!c)
		return;
	if (c->bound)
		sceKernelDeleteLwCond(&c->c);
	free(c);
}

void scond_wait(struct scond *c, struct slock *l)
{
	if (!c->bound) {
		sceKernelCreateLwCond(&c->c, "rs12_scond", 0, &l->m, NULL);
		c->bound = l;
	}
	sceKernelWaitLwCond(&c->c, NULL);
}

void scond_signal(struct scond *c)
{
	if (c->bound)
		sceKernelSignalLwCond(&c->c);
}

// ---- ReSys12: split rendering helper (gpu_neon psx_gpu_if.c) ----
// One job at a time per helper: the renderer thread publishes the jobs (kick), renders its own band,
// then finishes each: if a helper has not picked its job up yet, the renderer runs it itself
// ("stolen"), otherwise it waits for it. Both sides spin briefly before sleeping on a semaphore, as
// jobs come every few hundred microseconds while a frame is drawn and a kernel wakeup costs tens of
// them. The first helper runs on CPU1 below the sound thread (0x48), which must keep its priority;
// the second (three bands) on CPU3.
#include <stdint.h>
#include <psp2/kernel/processmgr.h>

#define SPLIT_HELPER_PRIO   0x4A // first helper (CPU1) in ReSys12 (ReBOX: rs12_split_helper1_prio)
#define SPLIT_HELPER2_PRIO  0x4A // second helper (CPU3): below the recompiler (0x49), which holds the code cache
                                 // while it compiles (the emulation interprets meanwhile); a late job is taken
                                 // back by the renderer
#define SPLIT_WORKER_SPIN_US 600 // helper: spin this long after the last job before sleeping
#define SPLIT_MAIN_SPIN_US   300 // renderer: spin this long for the helper before sleeping
#define SPLIT_WORKERS 2

extern volatile uint64_t rs12_gpu_split_busy_us, rs12_gpu_split_busy_c_us; // psx_gpu_if.c

typedef struct {
	void (*job)(int);
	volatile uint32_t req, claim, done;
	volatile int worker_sleeping, main_sleeping;
	volatile uint64_t job_us;
	SceUID go, fin;
} split_worker;
static split_worker s_sw[SPLIT_WORKERS] = { { .go = -1, .fin = -1 }, { .go = -1, .fin = -1 } };
static SceUID s_sw_tid[SPLIT_WORKERS];

uint64_t rs12_split_now_us(void)
{
	return sceKernelGetProcessTimeWide();
}

static inline uint32_t split_load(volatile uint32_t *p)
{
	return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}

// run worker w's pending job request req on this thread (claimed by the caller)
static void split_run(int w, uint32_t req, volatile uint64_t *busy)
{
	split_worker *sw = &s_sw[w];
	const uint64_t t0 = sceKernelGetProcessTimeWide();
	sw->job(w);
	const uint64_t dt = sceKernelGetProcessTimeWide() - t0;
	sw->job_us = dt;
	*busy += dt;
	__atomic_store_n(&sw->done, req, __ATOMIC_RELEASE);
	__sync_synchronize();
	if (sw->main_sleeping)
		sceKernelSignalSema(sw->fin, 1);
}

// ReBOX (ADR-598): a helper runs its band above the threads it shares its core with (CPU1: the ZN board worker and
// the sound job at 80; CPU3: the recompiler at 0x49), and goes back below them SPLIT_BOOST_SPIN_US after its last band.
// Below them for the whole band, one that started was often stopped for the other thread's whole job (several ms),
// and the GPU thread waited for it at the chunk's end (join 4-6 ms a frame, bldyror2 fields). The spin after the band
// (600 us, ADR-420: above the sound job it starved it) stays below them. rs12_split_boost = 0: as before (A/B)
// ADR-599: the CPU3 helper is not raised any more. Above the recompiler (0x48 > 0x49) it starved it where code is
// invalidated a lot (techromn scene changes, device: the emulation thread waiting for the compiler 1-4 s a second,
// 5 fps). Only the CPU1 helper is raised, and only to 0x4F: below the recompiler (0x49, there when CPU3 is closed) and
// the audio output (64), above the sound / board workers (80), which have a frame of slack (ADR-522)
int rs12_split_boost = 1;   // (ADR-600: 2 always raised with a short spin, 1 raised while drawing, 0 off)
#define SPLIT_BOOST_SPIN_US 40
#define SPLIT_BOOST_PRIO1   0x4F // (CPU1: above the sound threads' 80, below the recompiler's 0x49 and the audio output's 64)
volatile uint32_t rs12_split_boosts;   // (priority changes, for the log)

static int split_worker_thread(SceSize args, void *argp)
{
	const int w = *(int *)argp;
	split_worker *sw = &s_sw[w];
	volatile uint64_t *busy = w == 0 ? &rs12_gpu_split_busy_us : &rs12_gpu_split_busy_c_us;
	uint32_t seen = 0;
	int boosted = 0;
	(void)args;
	for (;;) {
		// (ADR-600) mode 2, the CPU1 helper: at 0x4F all the time (asleep too, so that a band's wake takes the core at
		// once), spinning only SPLIT_BOOST_SPIN_US after a band. With mode 1 the helper woken for a band waited below the
		// busy sound / board worker before it could take it; with the GPU thread behind (whole frames, 2-4 chunks a
		// frame) the GPU thread took most of CPU1's bands back (device, full lines: st 1.4-2.0 a frame, B 2 ms, C 8-10)
		const int mode = w == 0 ? rs12_split_boost : 0;
		if (mode == 2 && !boosted) {
			boosted = 1;
			sceKernelChangeThreadPriority(0, SPLIT_BOOST_PRIO1);
			rs12_split_boosts++;
		} else if (mode != 2 && boosted && mode == 0) {   // (the next game turned it off)
			boosted = 0;
			sceKernelChangeThreadPriority(0, rs12_split_helper1_prio);
		}
		uint32_t req = split_load(&sw->req);
		if (req == seen) {
			const uint64_t t0 = sceKernelGetProcessTimeWide();
			const uint64_t spin = mode == 2 ? SPLIT_BOOST_SPIN_US : SPLIT_WORKER_SPIN_US;
			unsigned n = 0;
			while ((req = split_load(&sw->req)) == seen) {
				if ((++n & 63) == 0) {
					const uint64_t d = sceKernelGetProcessTimeWide() - t0;
					if (mode == 1 && boosted && d > SPLIT_BOOST_SPIN_US) {   // (back below the core's other threads)
						boosted = 0;
						sceKernelChangeThreadPriority(0, rs12_split_helper1_prio);
						rs12_split_boosts++;
					}
					if (d > spin)
						break;
				}
			}
			if (req == seen) {
				sw->worker_sleeping = 1;
				__sync_synchronize();
				if (split_load(&sw->req) == seen) {
					SceUInt timeout = 100000;
					sceKernelWaitSema(sw->go, 1, &timeout);
				}
				sw->worker_sleeping = 0;
				continue;
			}
		}
		seen = req;
		if (__sync_bool_compare_and_swap(&sw->claim, req - 1, req)) {
			if (mode == 1 && !boosted) {
				boosted = 1;
				sceKernelChangeThreadPriority(0, SPLIT_BOOST_PRIO1);
				rs12_split_boosts++;
			}
			split_run(w, req, busy);
		}
	}
	return 0;
}

// ReSys12: another thread that is only waiting (the emulation thread waiting for the GPU thread) runs a pending
// helper job itself. Returns 1 if it ran one
volatile uint64_t rs12_gpu_split_help_us;
int rs12_split_worker_help(void)
{
	for (int w = 0; w < SPLIT_WORKERS; w++) {
		split_worker *sw = &s_sw[w];
		const uint32_t req = split_load(&sw->req);
		if (!sw->job || split_load(&sw->done) == req)
			continue;
		if (!__sync_bool_compare_and_swap(&sw->claim, req - 1, req))
			continue;
		split_run(w, req, &rs12_gpu_split_help_us);
		return 1;
	}
	return 0;
}

// worker w on CPU cpu (1 or 3); returns 1 if its thread runs
int rs12_split_worker_start(int w, void (*job)(int), int cpu)
{
	static int idx[SPLIT_WORKERS] = { 0, 1 };
	if (w < 0 || w >= SPLIT_WORKERS)
		return 0;
	split_worker *sw = &s_sw[w];
	sw->job = job;
	if (s_sw_tid[w] > 0) { // (ReBOX: the helpers outlive the game; the next System 12 game uses them again)
		if (w == 0)   // (ADR-600: mode 2's thread raised itself once and stays so)
			sceKernelChangeThreadPriority(s_sw_tid[0], rs12_split_boost == 2 ? SPLIT_BOOST_PRIO1 : rs12_split_helper1_prio);
		return 1;
	}
	sw->go = sceKernelCreateSema("rs12_split_go", 0, 0, 1, NULL);
	sw->fin = sceKernelCreateSema("rs12_split_fin", 0, 0, 1, NULL);
	if (sw->go < 0 || sw->fin < 0)
		return 0;
	SceUID t = sceKernelCreateThread(w ? "rs12_gpusplit2" : "rs12_gpusplit", split_worker_thread,
		w ? SPLIT_HELPER2_PRIO : rs12_split_helper1_prio, 0x20000, 0,
		cpu == 3 ? rs12_cpu3_mask() : SCE_KERNEL_CPU_MASK_USER_1, NULL);
	if (t < 0)
		return 0;
	s_sw_tid[w] = t;
	sceKernelStartThread(t, sizeof(int), &idx[w]);
	return 1;
}

// measurements (ux0:data/resys12/splitprio): the priority of the first helper (CPU1, below the sound thread by default)
void rs12_split_helper_prio(int prio)
{
	if (s_sw_tid[0] > 0)
		sceKernelChangeThreadPriority(s_sw_tid[0], prio);
}

void rs12_split_worker_kick(int w)
{
	split_worker *sw = &s_sw[w];
	__atomic_store_n(&sw->req, sw->req + 1, __ATOMIC_RELEASE);
	__sync_synchronize();
	if (sw->worker_sleeping)
		sceKernelSignalSema(sw->go, 1);
}

// returns 0 if the job ran on this thread, 1 if a helper ran it (*job_us = its time)
int rs12_split_worker_finish(int w, uint64_t *job_us)
{
	split_worker *sw = &s_sw[w];
	const uint32_t seq = sw->req;
	if (__sync_bool_compare_and_swap(&sw->claim, seq - 1, seq)) {
		sw->job(w);
		__atomic_store_n(&sw->done, seq, __ATOMIC_RELEASE);
		return 0;
	}
	if (split_load(&sw->done) != seq) {
		const uint64_t t0 = sceKernelGetProcessTimeWide();
		unsigned n = 0;
		while (split_load(&sw->done) != seq) {
			if ((++n & 63) == 0 && sceKernelGetProcessTimeWide() - t0 > SPLIT_MAIN_SPIN_US)
				break;
		}
		if (split_load(&sw->done) != seq) {
			sw->main_sleeping = 1;
			__sync_synchronize();
			while (split_load(&sw->done) != seq) {
				SceUInt timeout = 2000;
				sceKernelWaitSema(sw->fin, 1, &timeout);
			}
			sw->main_sleeping = 0;
		}
	}
	*job_us = sw->job_us;
	return 1;
}
#endif
