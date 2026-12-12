/* ReBOX: from pcsx_rearmed c8816799 as changed by ReSys12 (src/psx/libpcsxcore/new_dynarec/emu_if.c); the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */
/*
 * (C) Gražvydas "notaz" Ignotas, 2010-2011
 *
 * This work is licensed under the terms of GNU GPL version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include <stdio.h>
#include <assert.h>

#include "emu_if.h"
#include "pcsxmem.h"
#include "../psxhle.h"
#include "../psxinterpreter.h"
#include "../psxcounters.h"
#include "../psxevents.h"
#include "../psxbios.h"
#include "../r3000a.h"
#include "compiler_features.h"
#include "arm_features.h"
#include "../gte.h"
#include "../gte_divider.h"
#if defined(NDRC_THREAD) && !defined(DRC_DISABLE) && !defined(LIGHTREC)
#include "../../frontend/pcsxr-threads.h"
#ifdef VITA
// ReSys12: no libretro-common; three user cores (CPU0 emulation, CPU1 sound + compiler, CPU2 GPU)
#include <psp2/kernel/threadmgr.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/processmgr.h>
static unsigned cpu_features_get_core_amount(void) { return 3; }
static void retro_sleep(unsigned ms) { sceKernelDelayThread(ms ? ms * 1000 : 50); }
// The translation cache (a VM domain) is writable only by the thread that opened it. The emulation thread holds it
// except while the compiler thread compiles a block (busy_addr != ~0): it closes it before handing a block over and
// opens it again once the compiler is done (the compiler opens and closes it around each block). In between the
// emulation thread only interprets, and invalidations wait for the compiler first (ari64_thread_sync).
static int vm_emu_open = 1; // opened at new_dynarec_init on the emulation thread
// Warm start: between emulated frames the emulation thread may lend the cache to the compiler thread, which then
// compiles blocks of earlier sessions (rs12_ndrc_warm_*) until it is asked to stop. Meanwhile busy_addr is the
// block being compiled, as for a normal compile: the emulation thread interprets and never waits for it
static volatile int s_lent, s_lend_stop;
static volatile uint32_t rs12_ndrc_last_blk_us; // diagnostics: the compiler thread's last warm block (or scan)
static void vm_emu_acquire(void)
{
	if (!vm_emu_open) {
		sceKernelOpenVMDomain();
		vm_emu_open = 1;
	}
}
static void vm_emu_release(void)
{
	if (vm_emu_open) {
		sceKernelCloseVMDomain();
		vm_emu_open = 0;
	}
}
#define VM_EMU_ACQUIRE() vm_emu_acquire()
#define VM_EMU_RELEASE() vm_emu_release()
#define VM_DRC_OPEN() sceKernelOpenVMDomain()
#define VM_DRC_CLOSE() sceKernelCloseVMDomain()
#else
#include "features/features_cpu.h"
#include "retro_timers.h"
#endif
#endif
#ifndef VM_EMU_ACQUIRE
#define VM_EMU_ACQUIRE() do { } while (0)
#define VM_EMU_RELEASE() do { } while (0)
#define VM_DRC_OPEN() do { } while (0)
#define VM_DRC_CLOSE() do { } while (0)
#endif
#ifdef _3DS
#include <3ds_utils.h>
#endif

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof(x[0]))
#endif

//#define evprintf printf
#define evprintf(...)

static void ari64_thread_sync(void);

void ndrc_freeze(void *f, int mode)
{
	const char header_save[8] = "ariblks";
	uint32_t addrs[1024 * 4];
	int32_t size = 0;
	int bytes;
	char header[8];

	ari64_thread_sync();

	if (mode != 0) { // save
		size = new_dynarec_save_blocks(addrs, sizeof(addrs));
		if (size == 0)
			return;

		SaveFuncs.write(f, header_save, sizeof(header_save));
		SaveFuncs.write(f, &size, sizeof(size));
		SaveFuncs.write(f, addrs, size);
	}
	else {
		do {
			bytes = SaveFuncs.read(f, header, sizeof(header));
			if (bytes != sizeof(header) || strcmp(header, header_save)) {
				if (bytes > 0)
					SaveFuncs.seek(f, -bytes, SEEK_CUR);
				break;
			}
			SaveFuncs.read(f, &size, sizeof(size));
			if (size <= 0) {
				size = 0;
				break;
			}
			if (size > sizeof(addrs)) {
				bytes = size - sizeof(addrs);
				SaveFuncs.seek(f, bytes, SEEK_CUR);
				size = sizeof(addrs);
			}
			bytes = SaveFuncs.read(f, addrs, size);
			if (bytes != size)
				size = 0;
		} while (0);

		if (psxCpu != &psxInt)
			new_dynarec_load_blocks(addrs, size);
	}

	//printf("drc: %d block info entries %s\n", size/8, mode ? "saved" : "loaded");
}

void ndrc_clear_full(void)
{
	ari64_thread_sync();
	new_dynarec_clear_full();
}

#if !defined(DRC_DISABLE) && !defined(LIGHTREC)
#include "linkage_offsets.h"

static void ari64_thread_init(void);
static int  ari64_thread_check_range(unsigned int start, unsigned int end);

void pcsx_mtc0(psxRegisters *regs, u32 reg, u32 val)
{
	evprintf("MTC0 %d #%x @%08x %u\n", reg, val, regs->pc, regs->cycle);
	{ // ReSys12 (measurements): MTC0 writes per register
		extern volatile u32 rs12_mtc0_count[16];
		rs12_mtc0_count[reg & 15]++;
	}
	MTC0(regs, reg, val);
	gen_interupt(&regs->CP0);
}

void pcsx_mtc0_ds(psxRegisters *regs, u32 reg, u32 val)
{
	evprintf("MTC0 %d #%x @%08x %u\n", reg, val, regs->pc, regs->cycle);
	MTC0(regs, reg, val);
}

/* GTE stuff */
const char *gte_opnames[64] = {
	NULL  , "RTPS" , NULL   , NULL  , NULL , NULL   , "NCLIP", NULL  , // 00
	NULL  , NULL   , NULL   , NULL  , "OP" , NULL   , NULL   , NULL  , // 08
	"DPCS", "INTPL", "MVMVA", "NCDS", "CDP", NULL   , "NCDT" , NULL  , // 10
	NULL  , NULL   , NULL   , "NCCS", "CC" , NULL   , "NCS"  , NULL  , // 18
	"NCT" , NULL   , NULL   , NULL  , NULL , NULL   , NULL   , NULL  , // 20
	"SQR" , "DCPL" , "DPCT" , NULL  , NULL , "AVSZ3", "AVSZ4", NULL  , // 28 
	"RTPT", NULL   , NULL   , NULL  , NULL , NULL   , NULL   , NULL  , // 30
	NULL  , NULL   , NULL   , NULL  , NULL , "GPF"  , "GPL"  , "NCCT", // 38
};

#define GCBIT(x) \
	(1ll << (32+x))
#define GDBIT(x) \
	(1ll << (x))
#define GCBITS3(b0,b1,b2) \
	(GCBIT(b0) | GCBIT(b1) | GCBIT(b2))
#define GDBITS2(b0,b1) \
	(GDBIT(b0) | GDBIT(b1))
#define GDBITS3(b0,b1,b2) \
	(GDBITS2(b0,b1) | GDBIT(b2))
#define GDBITS4(b0,b1,b2,b3) \
	(GDBITS3(b0,b1,b2) | GDBIT(b3))
#define GDBITS5(b0,b1,b2,b3,b4) \
	(GDBITS4(b0,b1,b2,b3) | GDBIT(b4))
#define GDBITS6(b0,b1,b2,b3,b4,b5) \
	(GDBITS5(b0,b1,b2,b3,b4) | GDBIT(b5))
#define GDBITS7(b0,b1,b2,b3,b4,b5,b6) \
	(GDBITS6(b0,b1,b2,b3,b4,b5) | GDBIT(b6))
#define GDBITS8(b0,b1,b2,b3,b4,b5,b6,b7) \
	(GDBITS7(b0,b1,b2,b3,b4,b5,b6) | GDBIT(b7))
#define GDBITS9(b0,b1,b2,b3,b4,b5,b6,b7,b8) \
	(GDBITS8(b0,b1,b2,b3,b4,b5,b6,b7) | GDBIT(b8))
#define GDBITS10(b0,b1,b2,b3,b4,b5,b6,b7,b8,b9) \
	(GDBITS9(b0,b1,b2,b3,b4,b5,b6,b7,b8) | GDBIT(b9))

const uint64_t gte_reg_reads[64] = {
	[GTEOP_RTPS]  = 0x1f0000ff00000000ll | GDBITS7(0,1,13,14,17,18,19),
	[GTEOP_NCLIP] =                        GDBITS3(12,13,14),
	[GTEOP_OP]    = GCBITS3(0,2,4)       | GDBITS3(9,10,11),
	[GTEOP_DPCS]  = GCBITS3(21,22,23)    | GDBITS4(6,8,21,22),
	[GTEOP_INTPL] = GCBITS3(21,22,23)    | GDBITS7(6,8,9,10,11,21,22),
	[GTEOP_MVMVA] = 0x00ffffff00000000ll | GDBITS9(0,1,2,3,4,5,9,10,11), // XXX: maybe decode further?
	[GTEOP_NCDS]  = 0x00ffff0000000000ll | GDBITS6(0,1,6,8,21,22),
	[GTEOP_CDP]   = 0x00ffe00000000000ll | GDBITS7(6,8,9,10,11,21,22),
	[GTEOP_NCDT]  = 0x00ffff0000000000ll | GDBITS8(0,1,2,3,4,5,6,8),
	[GTEOP_NCCS]  = 0x001fff0000000000ll | GDBITS5(0,1,6,21,22),
	[GTEOP_CC]    = 0x001fe00000000000ll | GDBITS6(6,9,10,11,21,22),
	[GTEOP_NCS]   = 0x001fff0000000000ll | GDBITS5(0,1,6,21,22),
	[GTEOP_NCT]   = 0x001fff0000000000ll | GDBITS7(0,1,2,3,4,5,6),
	[GTEOP_SQR]   =                        GDBITS3(9,10,11),
	[GTEOP_DCPL]  = GCBITS3(21,22,23)    | GDBITS7(6,8,9,10,11,21,22),
	[GTEOP_DPCT]  = GCBITS3(21,22,23)    | GDBITS4(8,20,21,22),
	[GTEOP_AVSZ3] = GCBIT(29)            | GDBITS3(17,18,19),
	[GTEOP_AVSZ4] = GCBIT(30)            | GDBITS4(16,17,18,19),
	[GTEOP_RTPT]  = 0x1f0000ff00000000ll | GDBITS7(0,1,2,3,4,5,19),
	[GTEOP_GPF]   =                        GDBITS7(6,8,9,10,11,21,22),
	[GTEOP_GPL]   =                        GDBITS10(6,8,9,10,11,21,22,25,26,27),
	[GTEOP_NCCT]  = 0x001fff0000000000ll | GDBITS7(0,1,2,3,4,5,6),
};

// note: this excludes gteFLAG that is always written to
const uint64_t gte_reg_writes[64] = {
	[GTEOP_RTPS]  = 0x0f0f7f00ll,
	[GTEOP_NCLIP] = GDBIT(24),
	[GTEOP_OP]    = GDBITS6(9,10,11,25,26,27),
	[GTEOP_DPCS]  = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_INTPL] = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_MVMVA] = GDBITS6(9,10,11,25,26,27),
	[GTEOP_NCDS]  = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_CDP]   = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_NCDT]  = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_NCCS]  = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_CC]    = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_NCS]   = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_NCT]   = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_SQR]   = GDBITS6(9,10,11,25,26,27),
	[GTEOP_DCPL]  = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_DPCT]  = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_AVSZ3] = GDBITS2(7,24),
	[GTEOP_AVSZ4] = GDBITS2(7,24),
	[GTEOP_RTPT]  = 0x0f0f7f00ll,
	[GTEOP_GPF]   = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_GPL]   = GDBITS9(9,10,11,20,21,22,25,26,27),
	[GTEOP_NCCT]  = GDBITS9(9,10,11,20,21,22,25,26,27),
};

static void ari64_reset()
{
	ari64_thread_sync();
	new_dyna_pcsx_mem_reset();
	new_dynarec_invalidate_all_pages();
	new_dyna_pcsx_mem_load_state();
}

// execute until predefined leave points
// (HLE softcall exit and BIOS fastboot end)
static void ari64_execute_until(psxRegisters *regs)
{
	void *drc_local = (char *)regs - LO_psxRegs;

	assert(drc_local == dynarec_local);
	evprintf("+exec %08x, %u->%u (%d)\n", regs->pc, regs->cycle,
		regs->next_interupt, regs->next_interupt - regs->cycle);

	{ extern unsigned int ndrc_idle_epoch; ndrc_idle_epoch++; } // (idle_skip.c: a new entry)
	new_dyna_start(drc_local);

	evprintf("-exec %08x, %u->%u (%d) stop %d \n", regs->pc, regs->cycle,
		regs->next_interupt, regs->next_interupt - regs->cycle, regs->stop);
}

#ifndef NDRC_THREAD
int rbx_ndrc_sim_on; // (ADR-568, the hosts' diagnostics: the device's compiler thread mimicked, below)
static void ari64_execute_sim(struct psxRegisters *regs);
#endif
static void ari64_execute(struct psxRegisters *regs)
{
#ifndef NDRC_THREAD
	if (unlikely(rbx_ndrc_sim_on)) {
		ari64_execute_sim(regs);
		return;
	}
#endif
	while (!regs->stop) {
		schedule_timeslice(regs);
		ari64_execute_until(regs);
		evprintf("drc left @%08x\n", regs->pc);
	}
}

static void ari64_execute_block(struct psxRegisters *regs, enum blockExecCaller caller)
{
	if (caller == EXEC_CALLER_BOOT)
		regs->stop++;

	regs->next_interupt = regs->cycle + 1;
#ifndef NDRC_THREAD
	const int sim = rbx_ndrc_sim_on;
	rbx_ndrc_sim_on = 0;
#endif
	ari64_execute_until(regs);
#ifndef NDRC_THREAD
	rbx_ndrc_sim_on = sim;
#endif

	if (caller == EXEC_CALLER_BOOT)
		regs->stop--;
}

#ifdef VITA
// ReSys12: code overwritten (DMA) while the compiler thread holds the cache. The emulation thread interprets until
// the thread is done, so the invalidation can wait for that instead of the emulation waiting for the block (5-12ms
// each, several a frame in tenkomor's scene loads): the ranges are kept here and invalidated before compiled code
// runs again (ari64_inv_apply)
#define RS12_INV_MAX 64
int rs12_ndrc_inv_defer = 1; // measurements (ux0:data/resys12/noinvdefer = 0): wait for the compiler as upstream
static u32 s_inv[RS12_INV_MAX][2];
static int s_inv_n;
static void ari64_inv_apply(void)
{
	void new_dynarec_invalidate_begin(void), new_dynarec_invalidate_end(void);
	int i;
	if (!s_inv_n)
		return;
	new_dynarec_invalidate_begin();
	for (i = 0; i < s_inv_n; i++)
		new_dynarec_invalidate_range(s_inv[i][0], s_inv[i][1]);
	new_dynarec_invalidate_end();
	s_inv_n = 0;
}
static void ari64_inv_defer(u32 start, u32 end)
{
	int i;
	for (i = 0; i < s_inv_n; i++)
		if (start <= s_inv[i][1] && s_inv[i][0] <= end) { // overlapping or adjacent: one range
			if (start < s_inv[i][0]) s_inv[i][0] = start;
			if (end > s_inv[i][1]) s_inv[i][1] = end;
			return;
		}
	if (s_inv_n == RS12_INV_MAX) { // (full: the last one grows; invalidating more is only slower)
		if (start < s_inv[s_inv_n - 1][0]) s_inv[s_inv_n - 1][0] = start;
		if (end > s_inv[s_inv_n - 1][1]) s_inv[s_inv_n - 1][1] = end;
		return;
	}
	s_inv[s_inv_n][0] = start;
	s_inv[s_inv_n][1] = end;
	s_inv_n++;
}
#endif

static void ari64_clear(u32 addr, u32 size)
{
	u32 end = addr + size * 4; /* PCSX uses DMA units (words) */

	evprintf("ari64_clear %08x %04x\n", addr, size * 4);

	if (!new_dynarec_quick_check_range(addr, end) &&
	    !ari64_thread_check_range(addr, end))
		return;

#ifdef VITA
	if (ndrc_g.thread.lock && ndrc_g.thread.busy_addr != ~0u && rs12_ndrc_inv_defer) {
		ari64_inv_defer(addr, end);
		return;
	}
	// ReSys12: stall log: waiting for the compiler thread, invalidation (code overwritten by DMA)
	extern uint64_t sceKernelGetProcessTimeWide(void);
	extern volatile uint64_t rs12_ndrc_tsync_us, rs12_ndrc_inv_us;
	const uint64_t t0 = sceKernelGetProcessTimeWide();
	ari64_thread_sync();
	const uint64_t t1 = sceKernelGetProcessTimeWide();
	new_dynarec_invalidate_range(addr, end);
	rs12_ndrc_tsync_us += t1 - t0;
	rs12_ndrc_inv_us += sceKernelGetProcessTimeWide() - t1;
#else
	ari64_thread_sync();
	new_dynarec_invalidate_range(addr, end);
#endif
}
#ifdef VITA
volatile uint64_t rs12_ndrc_tsync_us, rs12_ndrc_inv_us;
// the emulation thread may write the code block now (it holds the VM domain: no compile is running)
int rs12_ndrc_code_writable(void) { return !ndrc_g.thread.lock || (vm_emu_open && ndrc_g.thread.busy_addr == ~0u); }
// ReSys12: the emulation thread may run code of the VM block (the H8 code) only while it holds the domain: with the
// domain closed on every thread (the compiler thread done, the emulation thread still interpreting) the code page
// faults (prefetch abort at the H8 area seen on the device)
int rs12_ndrc_code_executable(void) { return !ndrc_g.thread.lock || vm_emu_open; }
// ReBOX (ADR-407): the VM domain is held by one thread at a time (another thread's open does not take it while a live
// thread holds it). rbx_init runs on the loader thread (new_dynarec_init opens it there), the frames, the states and
// rbx_exit on the main thread, which lives on to the next game, whose loader must open it again: the loader gives it
// up at the end of the init, the main thread takes it at its first use and gives it up at the exit. Pending
// invalidations are left for the next ari64_thread_sync (as before).
static void ari64_warm_stop(void);
static void ari64_vm_wait_compiler(void)
{
	if (!ndrc_g.thread.lock)
		return;
	ari64_warm_stop();
	for (;;) {
		slock_lock(ndrc_g.thread.lock);
		slock_unlock(ndrc_g.thread.lock);
		if (ndrc_g.thread.busy_addr == ~0u)
			break;
		retro_sleep(0);
	}
}
void rs12_ndrc_vm_acquire(void)
{
	ari64_vm_wait_compiler();
	VM_EMU_ACQUIRE();
}
void rs12_ndrc_vm_release(void)
{
	ari64_vm_wait_compiler();
	VM_EMU_RELEASE();
}
#endif

static void ari64_on_ext_change(int ram_replaced, int other_cpu_emu_exec)
{
	if (ram_replaced)
		ari64_reset();
	else if (other_cpu_emu_exec)
		new_dyna_pcsx_mem_load_state();
}

static void ari64_notify(enum R3000Anote note, void *data) {
	switch (note)
	{
	case R3000ACPU_NOTIFY_CACHE_UNISOLATED:
	case R3000ACPU_NOTIFY_CACHE_ISOLATED:
		new_dyna_pcsx_mem_isolate(note == R3000ACPU_NOTIFY_CACHE_ISOLATED);
		break;
	case R3000ACPU_NOTIFY_BEFORE_SAVE:
		break;
	case R3000ACPU_NOTIFY_AFTER_LOAD:
		ari64_on_ext_change(data == NULL, 0);
		psxInt.Notify(note, data);
		break;
	case R3000ACPU_NOTIFY_AFTER_LOAD_STATE:
		// no invalidate since ndrc_freeze() already did it
		new_dyna_pcsx_mem_reset();
		new_dyna_pcsx_mem_load_state();
		psxInt.Notify(note, data);
		break;
	}
}

static void ari64_apply_config()
{
	ari64_thread_sync();
	intApplyConfig();

	if (Config.DisableStalls)
		ndrc_g.hacks |= NDHACK_NO_STALLS;
	else
		ndrc_g.hacks &= ~NDHACK_NO_STALLS;

	if (Config.cycle_multiplier != ndrc_g.cycle_multiplier_old
	    || (ndrc_g.hacks | ndrc_g.hacks_pergame) != ndrc_g.hacks_old)
	{
		new_dynarec_clear_full();
	}
	ari64_thread_init();
}

// ---- the warm list (ReSys12's warm start, ADR-417; ReBOX ADR-563) ----
// The block starts compiled in earlier sessions of the game are compiled ahead of time between emulated frames
// (the Vita: on the compiler thread, lent the cache, below; the hosts: on the emulation thread with
// RBX_S12_WARMFILE, for tests), so that a scene's first run does not interpret its way through dozens of compiles.
// ReBOX (ADR-563): an entry is four words: address, register flags, source length (0: an old list's or a scan's
// entry, compiled whatever is there, as before) and the hash of the source when it was compiled (ndrc_warm_hash_at).
// Only an entry whose code is in memory now is compiled: a game that loads code over code (techromn's and rvschool's
// scene overlays) has several entries at one address, one per overlay. A RAM page with an entry whose code is not
// there, or where blocks were invalidated (rbx_ndrc_inv_pages: the next overlay copied in), is pending: once the
// invalidations have stopped for 2 frames, and then every 30 frames for at most RS12_PEND_AGE passes, a pass over the
// pending pages' entries compiles the code loaded there before it runs (techromn copies a scene's code ~170 frames
// before it runs it; each session compiled those ~250 blocks while the scene ran, 24-51 ms frames on the device)
void ndrc_vita_precompile(unsigned int addr, unsigned int regflags);
unsigned int ndrc_warm_hash_at(unsigned int addr, unsigned int len);
extern unsigned char rbx_ndrc_inv_pages[0x800];
extern volatile uint32_t rbx_ndrc_inv_marks;
#define RS12_WARM_PAGES 0x800
#define RS12_PEND_AGE 40
static uint32_t *s_warm;    // entries (4 words each), loaded at game start
static int s_warm_n, s_warm_i;
static int s_pw_i;          // the pending pages' pass (s_warm_n or more: none running)
static uint8_t s_pend[RS12_WARM_PAGES], s_pwalk[RS12_WARM_PAGES], s_pmiss[RS12_WARM_PAGES];
static int s_pend_any, s_pend_idle, s_quiet, s_new_marks;
static uint32_t s_marks_seen;
int rs12_ndrc_warm_delay = 300; // emulated frames before the first lending (the game has loaded its code by then)
volatile uint32_t rs12_ndrc_warm_done; // blocks compiled ahead (diagnostics)
volatile uint32_t rs12_ndrc_warm_skip; // (ADR-563) entries passed over, their code not in memory (diagnostics)
volatile uint32_t rs12_ndrc_warm_pass; // (ADR-563) passes over pending pages (diagnostics)
int rs12_ndrc_pend_off;                // (ADR-563) RBX_S12_NOPEND=1: no passes over pending pages (A/B)

// ReBOX (ADR-569): the third word holds the source length (low 16 bits) and the entry's age (high 8 of 16): 0 an
// older list's (not known), 1..254 sessions since the game last ran the block (1: the last one), 255 compiled but not
// seen run (new_dynarec.c ndrc_vita_collect_blocks, rs12_ndrc_warm_collect)
#define WLEN(e) ((e)[2] & 0xffffu)
#define WAGE(e) (((e)[2] >> 16) & 0xffu)
// (the top 8 bits, for age 1: the order the game first ran the block after the last session's state load, 8 blocks a
// step; 255 not known)
#define WRANK(e) ((e)[2] >> 24)
static int warm_page(uint32_t a)
{
	a &= 0x1fffffffu;
	return a < 0x800000u ? (int)(a >> 12) : -1;
}

// ReBOX (ADR-564): hot pages first. A page where the game compiled a block on first use (rbx_ndrc_hot_pages,
// new_dynarec.c), or, after a state load, the page of the PC and of the code addresses on the stack, has its list
// entries walked before the rest of the list (once a session): the code the game runs now is near the code it just
// ran. The user's techromn fight state on the device: 21298 entries walked from the lowest address over ~10 s, the
// fight compiling 15-30 blocks itself every other frame meanwhile (interpreting 2-9 ms of each 13 ms frame)
extern unsigned char rbx_ndrc_hot_pages[0x800];
static int s_hw_i;          // the hot pages' pass (s_warm_n or more: none running)
static uint8_t s_hwalk[RS12_WARM_PAGES], s_hdone[RS12_WARM_PAGES];
volatile uint32_t rs12_ndrc_warm_hot; // entries of hot pages compiled ahead (diagnostics)
int rs12_ndrc_hot_off;                // RBX_S12_NOHOT=1: off (A/B)
// ReBOX (ADR-568): the emulation thread, interpreting while the compiler thread made a block, went back to compiled
// code at its first taken branch after the block was done, compiled or not: a branch target in the middle of code
// not compiled yet then became a block of its own (and another interpreting stretch, ending at another such target).
// Now it interprets on to a branch whose target is compiled, at most rbx_ndrc_follow taken branches
// (RBX_S12_FOLLOW, psxdrv.c; 0: as before)
int rbx_ndrc_follow = 256;
volatile uint32_t rs12_ndrc_follow_n; // (diagnostics) taken branches interpreted on for it
// ReBOX (ADR-564): a page whose pending passes found none of its entries' code three times in a row (data written
// over old code: techromn's ~50 invalidations a second kept 3-6 passes a second and ~45000 code checks a second
// lent to the compiler thread) is left out of the passes for RS12_MUTE_FRAMES
#define RS12_MUTE_FRAMES 1200
static uint8_t s_pgood[RS12_WARM_PAGES], s_pbad[RS12_WARM_PAGES];
static uint32_t s_pmute[RS12_WARM_PAGES], s_wframe;

// emulation thread, the cache not lent: the hot pages marked since the last pass start a new one
static int warm_hot_begin(void)
{
	int p, any = 0;
	if (s_hw_i < s_warm_n)
		return 1;
	if (rs12_ndrc_hot_off)
		return 0;
	for (p = 0; p < RS12_WARM_PAGES; p++) {
		s_hwalk[p] = 0;
		if (!rbx_ndrc_hot_pages[p])
			continue;
		rbx_ndrc_hot_pages[p] = 0;
		if (s_hdone[p])
			continue;
		s_hdone[p] = s_hwalk[p] = 1;
		any = 1;
	}
	if (any)
		s_hw_i = 0;
	return any;
}

// a state was loaded: the pages of the PC, the return address and the code addresses on the stack are hot
static void warm_hot_from_state(void)
{
	const uint32_t sp = psxRegs.GPR.n.sp, ram = PSX_RAM_SIZE;
	uint32_t a = psxRegs.pc & 0x1fffffffu;
	if (a < 0x800000u)
		rbx_ndrc_hot_pages[a >> 12] = 1;
	a = psxRegs.GPR.n.ra & 0x1fffffffu;
	if (a < 0x800000u)
		rbx_ndrc_hot_pages[a >> 12] = 1;
	if ((sp & 0x1fffffffu) >= 0x800000u || !psxRegs.ptrs.psxM)
		return;
	for (uint32_t o = 0; o < 0x1000; o += 4) { // (4 KB of stack, RAM wraps)
		const uint32_t s = ((sp & 0x1fffffffu) + o) & (ram - 1) & ~3u;
		const uint32_t w = *(const uint32_t *)((const uint8_t *)psxRegs.ptrs.psxM + s);
		if ((w & 3) == 0 && w >= 0x80000000u && w < 0x80000000u + ram)
			rbx_ndrc_hot_pages[(w & 0x7fffffu) >> 12] = 1;
	}
}

#define WARM_SKIPPED ((const uint32_t *)1)
// the hot pages' pass: its next entry, WARM_SKIPPED or NULL (none left)
static const uint32_t *warm_next_hot(void)
{
	while (s_hw_i < s_warm_n) {
		const uint32_t *e = &s_warm[s_hw_i++ * 4];
		const int p = warm_page(e[0]);
		if (p < 0 || !s_hwalk[p])
			continue;
		if (WLEN(e) && ndrc_warm_hash_at(e[0], WLEN(e)) != e[3]) {
			rs12_ndrc_warm_skip++;
			return WARM_SKIPPED;
		}
		rs12_ndrc_warm_hot++;
		return e;
	}
	return NULL;
}

// ReBOX (ADR-569): after a state load, the entries the game first ran after a load in the last session, in that order
// (warm_load_compile; what its budget leaves goes on in the lends before anything else)
static uint32_t *s_ord;
static int s_ord_n, s_ord_i;
static const uint32_t *warm_next_ord(void)
{
	while (s_ord_i < s_ord_n) {
		const uint32_t i = s_ord[s_ord_i++] & 0xffffffu;
		if ((int)i >= s_warm_n)
			continue;
		const uint32_t *e = &s_warm[i * 4];
		if (WLEN(e) && ndrc_warm_hash_at(e[0], WLEN(e)) != e[3])
			return WARM_SKIPPED;
		return e;
	}
	return NULL;
}

// the cache's holder: the next entry to compile, from the hot pages' pass, the list or a pending pages' pass;
// WARM_SKIPPED: one passed over (its code is not in memory), NULL: nothing left
static const uint32_t *warm_next(void)
{
	const uint32_t *e;
	int first = 1, p;
	if ((e = warm_next_ord()) != NULL) // (ADR-569: the last session's order after a load first)
		return e;
	if ((e = warm_next_hot()) != NULL) // (ADR-564: hot pages first)
		return e;
	if (s_warm_i < s_warm_n)
		e = &s_warm[s_warm_i++ * 4];
	else {
		for (;;) { // (the pass: entries with a code check in its pages)
			if (s_pw_i >= s_warm_n)
				return NULL;
			e = &s_warm[s_pw_i++ * 4];
			p = warm_page(e[0]);
			if (p >= 0 && s_pwalk[p] && WLEN(e))
				break;
		}
		first = 0;
	}
	if (WLEN(e) && ndrc_warm_hash_at(e[0], WLEN(e)) != e[3]) {
		p = warm_page(e[0]);
		if (p >= 0) {
			if (!first)
				s_pmiss[p] = 1;
			else if (!s_pend[p]) {
				s_pend[p] = RS12_PEND_AGE;
				s_pend_any = 1;
			}
		}
		rs12_ndrc_warm_skip++;
		return WARM_SKIPPED;
	}
	if (!first && (p = warm_page(e[0])) >= 0)
		s_pgood[p] = 1;
	return e;
}

// ReBOX (ADR-568, diagnostics: RBX_S12_OVLDIAG=3, new_dynarec.c get_addr): a block the game compiled on first use,
// against the warm list: 0 its start listed with this code, 1 listed with other code, 2 inside a listed block with this
// code (an entry the listed block did not have), 3 not listed. rs12_ndrc_cls[] counts them; the first few are printed
uint32_t rs12_ndrc_cls[4];
static int s_cls_shown; // (counts and prints from the last state load)
void rs12_ndrc_warm_classify(uint32_t vaddr, uint32_t len)
{
	int i, c = 3;
	uint32_t in = 0;
	for (i = 0; i < s_warm_n; i++) {
		const uint32_t *e = &s_warm[i * 4];
		if (e[0] == vaddr) {
			if (!WLEN(e) || ndrc_warm_hash_at(e[0], WLEN(e)) == e[3]) {
				c = 0;
				break;
			}
			c = 1;
		} else if (c == 3 && WLEN(e) && vaddr > e[0] && vaddr < e[0] + WLEN(e) && ndrc_warm_hash_at(e[0], WLEN(e)) == e[3]) {
			c = 2;
			in = e[0];
		}
	}
	rs12_ndrc_cls[c]++;
	if (s_cls_shown < 300) {
		s_cls_shown++;
		const uint32_t a = (vaddr & (PSX_RAM_SIZE - 1)) & ~3u;
		const uint32_t prev = a >= 8 && psxRegs.ptrs.psxM ? *(const uint32_t *)((const uint8_t *)psxRegs.ptrs.psxM + a - 8) : 0;
		SysPrintf("cls %d %08x len %u in %08x (insn -2 op %u) hot %d\n", c, vaddr, len, in, prev >> 26,
		          warm_page(vaddr) >= 0 ? s_hdone[warm_page(vaddr)] : -1);
	}
}

// emulation thread, each frame's end: frames since blocks were last invalidated
static void warm_quiet(void)
{
	s_wframe++;
	if (rbx_ndrc_inv_marks != s_marks_seen) {
		s_marks_seen = rbx_ndrc_inv_marks;
		s_quiet = 0;
		s_new_marks = 1;
	}
	else if (s_quiet < 0x10000)
		s_quiet++;
}

// emulation thread, the list done: a pass over the pending pages runs or is to start
static int warm_pass_due(void)
{
	if (s_pw_i < s_warm_n)
		return 1;
	if (!s_warm_n || rs12_ndrc_pend_off || s_quiet < 2)
		return 0;
	if (s_new_marks)
		return 1;
	return s_pend_any && ++s_pend_idle >= 30;
}

// emulation thread, the cache not lent: start the pass (warm_pass_due)
static void warm_pass_begin(void)
{
	int p, any = 0, left = 0;
	if (s_pw_i < s_warm_n)
		return;
	for (p = 0; p < RS12_WARM_PAGES; p++) {
		if (s_pwalk[p] && !s_pmiss[p])
			s_pend[p] = 0; // (its code all there: compiled)
		if (s_pwalk[p]) { // (ADR-564: none of its code there again and again: data, left alone for a while)
			s_pbad[p] = s_pmiss[p] && !s_pgood[p] ? s_pbad[p] + 1 : 0;
			if (s_pbad[p] >= 3) {
				s_pbad[p] = 0;
				s_pend[p] = 0;
				s_pmute[p] = s_wframe + RS12_MUTE_FRAMES;
			}
		}
		s_pwalk[p] = s_pmiss[p] = s_pgood[p] = 0;
		if (rbx_ndrc_inv_pages[p]) {
			rbx_ndrc_inv_pages[p] = 0;
			if ((int32_t)(s_pmute[p] - s_wframe) <= 0)
				s_pend[p] = RS12_PEND_AGE;
		}
		if (s_pend[p]) {
			s_pwalk[p] = 1;
			any = 1;
			left |= --s_pend[p] != 0;
		}
	}
	s_pend_any = left;
	s_new_marks = 0;
	s_pend_idle = 0;
	if (any) {
		s_pw_i = 0;
		rs12_ndrc_warm_pass++;
	}
}

// before the game runs: the list of earlier sessions (n entries)
static void warm_list_set(const uint32_t *ents, int n)
{
	extern void ndrc_run_reset(void);
	extern int rbx_ndrc_mark;
	ndrc_run_reset(); // (ADR-569: a new game, none of its blocks run yet)
	rbx_ndrc_mark = 0;
	free(s_ord);
	s_ord = NULL;
	s_ord_n = s_ord_i = 0;
	free(s_warm);
	s_warm = NULL;
	s_warm_n = s_warm_i = s_pw_i = 0;
	memset(s_pend, 0, sizeof(s_pend));
	memset(s_pwalk, 0, sizeof(s_pwalk));
	memset(s_pmiss, 0, sizeof(s_pmiss));
	memset(rbx_ndrc_inv_pages, 0, sizeof(rbx_ndrc_inv_pages));
	memset(rbx_ndrc_hot_pages, 0, sizeof(rbx_ndrc_hot_pages));
	memset(s_hwalk, 0, sizeof(s_hwalk));
	memset(s_hdone, 0, sizeof(s_hdone));
	memset(s_pgood, 0, sizeof(s_pgood));
	memset(s_pbad, 0, sizeof(s_pbad));
	memset(s_pmute, 0, sizeof(s_pmute));
	s_wframe = 0;
	s_pend_any = s_pend_idle = s_quiet = s_new_marks = 0;
	s_marks_seen = rbx_ndrc_inv_marks;
	if (n <= 0 || !(s_warm = malloc((size_t)n * 16)))
		return;
	memcpy(s_warm, ents, (size_t)n * 16);
	s_warm_n = s_pw_i = s_hw_i = n;
	rbx_ndrc_mark = 1; // (ADR-569: blocks compiled ahead are marked when first run, new_dynarec.c)
}

// whether the list has work for a lend now (after warm_hot_begin / warm_pass_begin)
static int warm_has_work(void)
{
	return s_ord_i < s_ord_n || s_hw_i < s_warm_n || s_warm_i < s_warm_n || s_pw_i < s_warm_n;
}

// a save state was loaded: the loaded RAM has the game's code: the list's walk from the next frame, the code around
// the loaded PC first (ADR-564)
static void warm_boot_end_common(void)
{
	rs12_ndrc_warm_delay = 0;
	// ReBOX (ADR-568): the whole list again. The RAM is new: the list may have been walked before the load (the
	// device's switchtest boots the game 900 frames first, a player loads mid-session), and the load's Clear dropped
	// the blocks whose code changed, so their entries were compiled on first use (harness, the device's way: 507 blocks
	// of the fight listed with this very code, 215 of them in the load's first frame)
	s_warm_i = 0;
	extern void ndrc_run_newgen(void);
	ndrc_run_newgen(); // (ADR-569: blocks first run from here on are the loaded scene's)
	s_cls_shown = 0;
	memset(rs12_ndrc_cls, 0, sizeof(rs12_ndrc_cls));
	memset(s_hdone, 0, sizeof(s_hdone));
	memset(rbx_ndrc_hot_pages, 0, sizeof(rbx_ndrc_hot_pages));
	warm_hot_from_state();
}

// ReBOX (ADR-564): right after a state load, before its first frame, on the loading thread: the list's entries in the
// hot pages (the loaded PC's, the stack's code addresses) compiled at once, then those of the pages their code calls
// or jumps to (JAL/J), round after round, until the budget (rs12_ndrc_load_budget: us on the Vita, blocks on the
// hosts) is spent. The load is a pause anyway; each block compiled here is one the game's first frames would
// otherwise have interpreted while the compiler thread made it (techromn's fight: 15-30 blocks every other frame
// for ~100 frames after the load, 20-56 ms frames)
#ifdef VITA
int rs12_ndrc_load_budget = 1000000; // (ADR-568: 250 ms before; the device ~0.63 ms a block, the fight ~1050 blocks)
static uint64_t warm_now(void) { return sceKernelGetProcessTimeWide(); }
#else
int rs12_ndrc_load_budget = 1500;
static uint64_t warm_now(void) { return rbx_ndrc_mon.blocks; }
#endif
volatile uint32_t rs12_ndrc_load_blocks; // compiled at the load (diagnostics)
volatile uint32_t rs12_ndrc_load_inner;  // (ADR-568) entries left to the lends, inside the code of others (diagnostics)
int rs12_ndrc_inner_off = 1;             // (ADR-568) entries inside others compiled at the load too (ADR-569: RBX_S12_INNER=1: not)
#define RS12_RECENT 3                    // (ADR-569) sessions
volatile uint32_t rs12_ndrc_load_recent; // (ADR-569) entries run in recent sessions compiled at the load (diagnostics)
int rs12_ndrc_recent_off;                // (ADR-569) RBX_S12_NORECENT=1: not first (A/B)
volatile uint64_t rs12_ndrc_load_us;     // (Vita) its time
static void warm_mark_calls(uint32_t addr, uint32_t len)
{
	const uint32_t a = addr & 0x1fffffffu;
	if (a >= 0x800000u || !psxRegs.ptrs.psxM || len > 0x10000)
		return;
	for (uint32_t o = 0; o < len; o += 4) {
		const uint32_t w = *(const uint32_t *)((const uint8_t *)psxRegs.ptrs.psxM + ((a + o) & (PSX_RAM_SIZE - 1) & ~3u));
		const uint32_t op = w >> 26;
		if (op != 2 && op != 3) // (J, JAL)
			continue;
		const uint32_t t = (((addr + o) & 0xf0000000u) | ((w & 0x3ffffff) << 2)) & 0x1fffffffu;
		if (t < 0x800000u)
			rbx_ndrc_hot_pages[t >> 12] = 1;
	}
}
static int warm_cmp_u32(const void *a, const void *b)
{
	const uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
	return x < y ? -1 : x > y;
}
static void warm_load_compile(void)
{
	if (!s_warm_n || rs12_ndrc_hot_off || rs12_ndrc_load_budget <= 0)
		return;
	ari64_thread_sync(); // (the compiler thread idle; this thread holds the cache)
	const uint64_t t0 = warm_now();
	const uint32_t b0 = rbx_ndrc_mon.blocks;
	int round;
	// ReBOX (ADR-569): first the entries the game ran in the last RS12_RECENT sessions whose code is in memory, the whole
	// list. The device's list (22155 entries, harness with it, the fight loaded at frame 900): the walk below needs
	// ~8100 blocks to cover what the fight runs (~5 s on the device), 1480 blocks left ~690 to be compiled while they ran
	// (those first run after a state load in the last session (age 1) in the order the game ran them, then the rest of
	// the recent ones by address)
	if (!rs12_ndrc_recent_off) {
		free(s_ord);
		s_ord_n = s_ord_i = 0;
		if ((s_ord = malloc((size_t)s_warm_n * 4)) != NULL) {
			for (int i = 0; i < s_warm_n; i++)
				if (WAGE(&s_warm[i * 4]) == 1)
					s_ord[s_ord_n++] = WRANK(&s_warm[i * 4]) << 24 | (uint32_t)i; // (lists are below 2^24 entries)
			qsort(s_ord, (size_t)s_ord_n, 4, warm_cmp_u32);
		}
		const uint32_t *e;
		while (warm_now() - t0 < (uint64_t)rs12_ndrc_load_budget && (e = warm_next_ord()) != NULL) {
			if (e == WARM_SKIPPED)
				continue;
			ndrc_vita_precompile(e[0], e[1]);
			rs12_ndrc_warm_done++;
			rs12_ndrc_load_recent++;
		}
	}
	for (int pass = 1; pass < 2 && !rs12_ndrc_recent_off; pass++)
		for (int i = 0; i < s_warm_n && warm_now() - t0 < (uint64_t)rs12_ndrc_load_budget; i++) {
			const uint32_t *e = &s_warm[i * 4];
			const uint32_t age = WAGE(e);
			if (!age || age > RS12_RECENT || (pass == 0) != (age == 1) ||
			    (WLEN(e) && ndrc_warm_hash_at(e[0], WLEN(e)) != e[3]))
				continue;
			ndrc_vita_precompile(e[0], e[1]);
			rs12_ndrc_warm_done++;
			rs12_ndrc_load_recent++;
		}
	// ReBOX (ADR-568): an entry inside the code of the entry compiled just before it (the walks go up the addresses) is
	// left to the lends (ADR-569: only with RBX_S12_INNER=1: those entries are return points and the like the game
	// needs, the device's list with the whole walk: 217 blocks compiled while they ran, 0 with them)
	uint32_t end = 0;
	for (round = 0; round < 16 && warm_now() - t0 < (uint64_t)rs12_ndrc_load_budget; round++) {
		if (!warm_hot_begin()) // (a new pass over the pages marked since the last)
			break;
		const uint32_t *e;
		end = 0;
		while (warm_now() - t0 < (uint64_t)rs12_ndrc_load_budget && (e = warm_next_hot()) != NULL) {
			if (e == WARM_SKIPPED)
				continue;
			if (rs12_ndrc_inner_off || !WLEN(e) || e[0] >= end || e[0] < end - 0x10000u) {
				ndrc_vita_precompile(e[0], e[1]);
				rs12_ndrc_warm_done++;
				warm_mark_calls(e[0], WLEN(e));
				if (WLEN(e))
					end = e[0] + WLEN(e);
			} else
				rs12_ndrc_load_inner++;
		}
	}
	{	// the budget left: the list's walk (code reached through pointers and jump tables) from here on
		const uint32_t *e;
		end = 0;
		while (warm_now() - t0 < (uint64_t)rs12_ndrc_load_budget && s_warm_i < s_warm_n && (e = warm_next()) != NULL) {
			if (e == WARM_SKIPPED)
				continue;
			if (rs12_ndrc_inner_off || !WLEN(e) || e[0] >= end || e[0] < end - 0x10000u) {
				ndrc_vita_precompile(e[0], e[1]);
				rs12_ndrc_warm_done++;
				if (WLEN(e))
					end = e[0] + WLEN(e);
			} else
				rs12_ndrc_load_inner++;
		}
		s_warm_i = 0; // (the entries left inside others: by the lends' walk)
	}
	// (what is left of the passes and the pages marked: by the lends)
	rs12_ndrc_load_blocks += rbx_ndrc_mon.blocks - b0;
#ifdef VITA
	rs12_ndrc_load_us += warm_now() - t0;
#endif
}

static int warm_cmp(const void *a, const void *b)
{
	const uint32_t *x = a, *y = b;
	if (x[0] != y[0])
		return x[0] < y[0] ? -1 : 1;
	return x[3] < y[3] ? -1 : x[3] > y[3];
}

// emulation thread: the blocks compiled now (dirty ones too) plus the entries of earlier sessions, sorted, one entry
// per address and code (an entry without a code check gives way to one with); returns the entries written to out
int rs12_ndrc_warm_collect(uint32_t *out, int max)
{
	int ndrc_vita_collect_blocks(unsigned int *out, int max);
	ari64_thread_sync();
	int n = ndrc_vita_collect_blocks(out, max);
	for (int i = 0; i < s_warm_n && n < max; i++, n++) {
		uint32_t *const c = out + n * 4;
		memcpy(c, s_warm + i * 4, 16);
		const uint32_t age = WAGE(c); // (ADR-569: one session older)
		if (age && age < 254)
			c[2] = (c[2] & 0xff00ffffu) | (age + 1) << 16;
	}
	qsort(out, n, 16, warm_cmp);
	int d = 0;
	for (int i = 0; i < n; i++) {
		uint32_t *const c = out + i * 4;
		if (d) {
			uint32_t *const l = out + (d - 1) * 4;
			if (l[0] == c[0] && l[3] == c[3]) {
				// (ADR-569) the same block: its most recent run (not known counts as between, compiled not run last)
				const uint32_t la = WAGE(l) ? WAGE(l) : 128, ca = WAGE(c) ? WAGE(c) : 128;
				if (ca < la || (ca == la && WRANK(c) < WRANK(l)))
					l[2] = WLEN(l) | (c[2] & 0xffff0000u);
				continue;
			}
			if (l[0] == c[0] && !WLEN(l)) {
				memcpy(l, c, 16);
				continue;
			}
		}
		memmove(out + d * 4, c, 16);
		d++;
	}
	return d;
}

#ifndef NDRC_THREAD
// the hosts (tests, RBX_S12_WARMFILE in psxdrv.c): the list compiled ahead on the emulation thread after each frame,
// at most rs12_ndrc_warm_host_n blocks a frame (RBX_S12_WARMN; the Vita's lend is ~8 ms, ~40 blocks)
int rs12_ndrc_warm_host_n = 40;
int rbx_ndrc_sim; // RBX_S12_SIMTHREAD=k (psxdrv.c): from the next state load on, the compiler thread mimicked (below)
void rs12_ndrc_warm_set(const uint32_t *ents, int n) { warm_list_set(ents, n); }
void rs12_ndrc_warm_boot_end(void)
{
	warm_boot_end_common();
	warm_load_compile();
	rbx_ndrc_sim_on = rbx_ndrc_sim;
}

// ReBOX (ADR-568, diagnostics): the device's compiler thread on the hosts, deterministic. A block not compiled yet is
// interpreted for rbx_ndrc_sim taken branches (the thread's compile time), then compiled, and the interpreter stops at
// its next taken branch as ari64_execute_threaded_slow does (with rbx_ndrc_follow: at the first one whose code is
// compiled, at most that many). get_addr (new_dynarec.c) leaves the compiled code for a block not compiled yet
uint32_t rs12_sim_episodes, rs12_sim_follow;
static R3000Acpu psxSimCpu;
static void sim_clear(u32 addr, u32 size)
{
	ari64_clear(addr, size);
	psxInt.Clear(addr, size);
}
static void ari64_execute_sim_slow(struct psxRegisters *regs, struct ht_entry *ht)
{
	const u32 a = regs->pc;
	int k = 0, extra = 0, compiled = 0;
	rs12_sim_episodes++;
	memcpy(ndrc_smrv_regs, regs->GPR.r, sizeof(ndrc_smrv_regs));
	psxSimCpu = psxRec;
	psxSimCpu.Clear = sim_clear;
	psxInt.Notify(R3000ACPU_NOTIFY_AFTER_LOAD, NULL);
	psxCpu = &psxSimCpu;
	for (;;) {
		psxInt.ExecuteBlock(regs, EXEC_CALLER_OTHER);
		if (regs->branchSeen == R3000A_BRANCH_NOT_TAKEN)
			continue;
		if (!regs->stop && (regs->CP0.n.SR & (1u << 16)))
			continue;
		if (!compiled && (++k >= rbx_ndrc_sim || regs->stop)) {
			ndrc_get_addr_ht_param(ht, a, ndrc_cm_compile_in_thread);
			compiled = 1;
		}
		if (!compiled)
			continue;
		if (!regs->stop && extra < rbx_ndrc_follow && !ndrc_get_addr_ht_param(ht, regs->pc, ndrc_cm_no_compile)) {
			extra++;
			rs12_sim_follow++;
			continue;
		}
		break;
	}
	psxCpu = &psxRec;
	psxInt.Notify(R3000ACPU_NOTIFY_BEFORE_SAVE, NULL);
	ari64_on_ext_change(0, 1);
}
static void ari64_execute_sim(struct psxRegisters *regs)
{
	void *drc_local = (char *)regs - LO_psxRegs;
	struct ht_entry *ht = *(void **)((char *)drc_local + LO_hash_table_ptr);
	schedule_timeslice(regs);
	while (!regs->stop) {
		void *target = ndrc_get_addr_ht_param(ht, regs->pc, ndrc_cm_no_compile);
		if (target)
			new_dyna_start_at(drc_local, target);
		else
			ari64_execute_sim_slow(regs, ht);
		if ((s32)(regs->cycle - regs->next_interupt) >= 0)
			schedule_timeslice(regs);
	}
}
void rs12_ndrc_warm_host_frame(void)
{
	if (!s_warm_n)
		return;
	if (rs12_ndrc_warm_delay > 0) {
		rs12_ndrc_warm_delay--;
		return;
	}
	warm_quiet();
	warm_hot_begin();
	if (s_warm_i >= s_warm_n && warm_pass_due())
		warm_pass_begin();
	if (!warm_has_work())
		return;
	const uint32_t b0 = rbx_ndrc_mon.blocks;
	const uint32_t *e;
	int steps = 0;
	while (rbx_ndrc_mon.blocks - b0 < (uint32_t)rs12_ndrc_warm_host_n && steps++ < 20000 && (e = warm_next()) != NULL) {
		if (e == WARM_SKIPPED)
			continue;
		ndrc_vita_precompile(e[0], e[1]);
		rs12_ndrc_warm_done++;
	}
}
#endif

#ifdef NDRC_THREAD
static void clear_local_cache(void)
{
#if defined(__arm__) || defined(__aarch64__)
	if (ndrc_g.thread.dirty_start) {
		// see "Ensuring the visibility of updates to instructions"
		// in v7/v8 reference manuals (DDI0406, DDI0487 etc.)
#if defined(__aarch64__) || defined(HAVE_ARMV8)
		// the actual clean/invalidate is broadcast to all cores,
		// the manual only prescribes an isb
		__asm__ volatile("isb");
//#elif defined(_3DS)
//		ctr_invalidate_icache();
#else
		// while on v6 this is always required, on v7 it depends on
		// "Multiprocessing Extensions" being present, but that is difficult
		// to detect so do it always for now
		// ReBOX (ADR-602): the ranges written, not their min..max span (megabytes after the cache wrapped)
		void ndrc_sync_compiler_writes(void);
		ndrc_sync_compiler_writes();
#endif
		ndrc_g.thread.dirty_start = ndrc_g.thread.dirty_end = 0;
	}
	if (ndrc_g.thread.dirty2_start) {
#if !(defined(__aarch64__) || defined(HAVE_ARMV8))
		new_dyna_clear_cache(ndrc_g.thread.dirty2_start, ndrc_g.thread.dirty2_end);
#endif
		ndrc_g.thread.dirty2_start = ndrc_g.thread.dirty2_end = 0;
	}
#endif
}

static void mixed_execute_block(struct psxRegisters *regs, enum blockExecCaller caller)
{
	psxInt.ExecuteBlock(regs, caller);
}

static void mixed_clear(u32 addr, u32 size)
{
	ari64_clear(addr, size);
	psxInt.Clear(addr, size);
}

static void mixed_notify(enum R3000Anote note, void *data)
{
	ari64_notify(note, data);
	psxInt.Notify(note, data);
}

static R3000Acpu psxMixedCpu = {
	NULL /* Init */, NULL /* Reset */, NULL /* Execute */,
	mixed_execute_block,
	mixed_clear,
	mixed_notify,
	NULL /* ApplyConfig */,	NULL /* Shutdown */
};

#define cacheIsolated(regs) ((regs)->CP0.n.SR & (1u << 16))

#if defined(VITA)
// ReSys12: warm start on the compiler thread (the list: above, ADR-563)
volatile uint64_t rs12_ndrc_warm_us;   // ReBOX (ADR-420): the compiler thread's time in the lends (diagnostics)

// compiler thread, holding the lock: compile until asked to stop, for at most ~2ms a frame; during the game's boot
// screens (the first RS12_WARM_BOOT_LENDS lends) until the next frame asks for the cache back, so earlier sessions'
// blocks are ready before play (as ReST-V prepares its shaders while loading). busy_addr is the block being compiled,
// so writes to its source wait for it (ari64_clear)
#define RS12_WARM_BOOT_LENDS 1200
static int s_warm_lends;
// ReBOX (ADR-495): frames between passes over the list again after invalidations (doubling), frames since the last
static int s_rewalk_gap = 120, s_rewalk_idle;
int rs12_ndrc_rewalk_fixed; // (RBX_S12_REWALK2S=1, psxdrv.c: every 2 s as before)
// code found from the game's compiled code (ndrc_vita_scan_calls: branch targets out of blocks, called functions)
// joins the list: a first session then has the code of moves not used yet compiled ahead too. Scans run when the
// list is done: every second while they find something new, then every 10 s until three find nothing; s_scanned
// marks the RAM words already listed
int ndrc_vita_scan_calls(unsigned int *out, int max, volatile int *stop, int *more);
void ndrc_vita_scan_reset(void);
#define RS12_SCAN_MAX 32768
static volatile int s_scan_req;
static int s_scan_idle, s_scan_empty;
static int s_scan_more, s_scan_add; // (ADR-568) a scan stopped for the next frame, to go on at the next lend; its finds
static uint8_t s_scanned[0x400000 / 4 / 8];
volatile uint32_t rs12_ndrc_scan_found; // entries added by scans (diagnostics)
int rs12_ndrc_scan_off; // measurements (ux0:data/resys12/noscan): no scans
static void ari64_warm_scan(void)
{
	static uint32_t buf[RS12_SCAN_MAX * 2];
	const int n = ndrc_vita_scan_calls(buf, RS12_SCAN_MAX, &s_lend_stop, &s_scan_more);
	int add = 0, i;
	for (i = 0; i < n; i++) { // new ones to the front of buf
		const uint32_t w = (buf[i * 2] & 0x3fffff) >> 2;
		if (s_scanned[w >> 3] & (1u << (w & 7)))
			continue;
		s_scanned[w >> 3] |= 1u << (w & 7);
		buf[add * 2] = buf[i * 2];
		buf[add * 2 + 1] = buf[i * 2 + 1];
		add++;
	}
	s_scan_add += add;
	if (!s_scan_more) { // (the scan done)
		s_scan_empty = s_scan_add ? 0 : s_scan_empty + 1;
		s_scan_add = 0;
	}
	if (!add)
		return;
	uint32_t *nw = realloc(s_warm, (size_t)(s_warm_n + add) * 16);
	if (!nw)
		return;
	for (i = 0; i < add; i++) { // (no code check: compiled whatever is there, as before)
		nw[(s_warm_n + i) * 4] = buf[i * 2];
		nw[(s_warm_n + i) * 4 + 1] = buf[i * 2 + 1];
		nw[(s_warm_n + i) * 4 + 2] = nw[(s_warm_n + i) * 4 + 3] = 0;
	}
	s_warm = nw;
	if (s_pw_i >= s_warm_n) // (no pass running: still none)
		s_pw_i = s_warm_n + add;
	s_warm_n += add;
	rs12_ndrc_scan_found += add;
}

// ReBOX (ADR-541): a lend's compile time after the boot screens (us). 2000 before; with new blocks compiled on the
// emulation thread (rbx_ndrc_here) a lend still running at the next frame's start only makes the emulation wait for
// the block in hand, so the list goes faster: 8000 (psxdrv.c, RBX_S12_LENDUS)
// ReBOX (ADR-569): 0 (the default now): what the frame leaves, 16.7 ms less the frame's emulation and 2 ms, 2~14 ms
// (device 12-07: techromn's 30 Hz frames, 14 ms emulated then 3 ms, lent 8 ms after either)
int rbx_ndrc_lend_us = 0;
static uint64_t s_frame_t0;
static uint64_t s_lend_adapt_us = 8000;
static void ari64_warm_compile(void)
{
	const uint64_t ts = sceKernelGetProcessTimeWide();
	const uint64_t t0 = sceKernelGetProcessTimeWide();
	const uint64_t budget = s_warm_lends < RS12_WARM_BOOT_LENDS ? 14000 :
	                        rbx_ndrc_lend_us > 0 ? (uint64_t)rbx_ndrc_lend_us : s_lend_adapt_us;
	if (s_scan_req) {
		s_scan_req = 0;
		ari64_warm_scan();
		rs12_ndrc_last_blk_us = (uint32_t)(sceKernelGetProcessTimeWide() - ts); // (the scan)
	}
	sceKernelOpenVMDomain();
	ndrc_g.thread.in_compiler = 1;
	const uint32_t *e;
	while (!s_lend_stop && sceKernelGetProcessTimeWide() - t0 < budget && (e = warm_next()) != NULL) {
		if (e == WARM_SKIPPED)
			continue;
		ndrc_g.thread.busy_addr = e[0];
		__sync_synchronize();
		const uint64_t tb = sceKernelGetProcessTimeWide();
		ndrc_vita_precompile(e[0], e[1]);
		rs12_ndrc_last_blk_us = (uint32_t)(sceKernelGetProcessTimeWide() - tb);
		rs12_ndrc_warm_done++;
	}
	ndrc_g.thread.in_compiler = 0;
	sceKernelCloseVMDomain();
	rs12_ndrc_warm_us += sceKernelGetProcessTimeWide() - ts; // (ReBOX, ADR-420: the lend's time, its scan included)
}

// ReBOX: a pending pages' pass checks code that is mostly not there (the device 12-07, techromn after a state load:
// ~26000 entries a second, none compiled, 100~280 ms a second of CPU3 lent to the compiler thread at a priority over
// the GPU's third band, whose hit effects then missed their frames). The emulation thread, its frame emulated, passes
// over such entries, and those compiled already, itself until one is to compile (until the time given): the cache is
// lent only for that one
int ndrc_vita_have_block(unsigned int addr);
static int warm_pass_skip(uint64_t until) // (1: stopped at such an entry or the pass's end)
{
	// the list's walk first (as warm_next: an entry whose code is not there marks its page pending)
	while (s_warm_i < s_warm_n) {
		if (sceKernelGetProcessTimeWide() >= until)
			return 0;
		const uint32_t *e = &s_warm[s_warm_i * 4];
		if (!WLEN(e) || ndrc_warm_hash_at(e[0], WLEN(e)) == e[3]) {
			if (!ndrc_vita_have_block(e[0]))
				return 1;
			s_warm_i++; // (compiled already: the lend would only have looked it up)
			continue;
		}
		const int p = warm_page(e[0]);
		if (p >= 0 && !s_pend[p]) {
			s_pend[p] = RS12_PEND_AGE;
			s_pend_any = 1;
		}
		rs12_ndrc_warm_skip++;
		s_warm_i++;
	}
	while (s_pw_i < s_warm_n && sceKernelGetProcessTimeWide() < until) {
		const uint32_t *e = &s_warm[s_pw_i * 4];
		const int p = warm_page(e[0]);
		if (p < 0 || !s_pwalk[p] || !WLEN(e)) {
			s_pw_i++;
			continue;
		}
		if (ndrc_warm_hash_at(e[0], WLEN(e)) == e[3]) {
			if (!ndrc_vita_have_block(e[0]))
				return 1; // (its code there, not compiled: warm_next gives it to the lend)
			s_pgood[p] = 1; // (as warm_next)
			s_pw_i++;
			continue;
		}
		s_pmiss[p] = 1; // (as warm_next for a pass's entry)
		rs12_ndrc_warm_skip++;
		s_pw_i++;
	}
	return s_pw_i >= s_warm_n;
}

// emulation thread, end of an emulated frame: lend the cache while the frontend presents and waits
static void ari64_warm_lend(struct psxRegisters *regs)
{
	if (rs12_ndrc_warm_delay > 0) {
		rs12_ndrc_warm_delay--;
		return;
	}
	warm_quiet();
	if (ndrc_g.thread.busy_addr != ~0u || regs->cpuInRecursion || !vm_emu_open)
		return;
	// (ADR-564: the hot pages first, ADR-563: the list done, a pass over the pending pages)
	const int hot = warm_hot_begin();
	int scan = 0;
	const int pass = !hot && s_warm_i >= s_warm_n && warm_pass_due();
	if (!hot && s_warm_i >= s_warm_n && !pass) {
		// the list is done: look for more function entries every 10 s (until three scans find nothing new)
		if (!rs12_ndrc_scan_off && (s_scan_more || (s_scan_empty < 3 && ++s_scan_idle >= (s_scan_empty ? 600 : 60)))) {
			s_scan_idle = 0;
			scan = 1;
		}
		else {
			// a game that loads code over code drops blocks compiled ahead: go over the list again (blocks still
			// there are only looked up), at most every 2 s and only after blocks were invalidated
			// ReBOX (ADR-495): the gap doubles with each pass (2 s, 4 s ... 64 s; rs12_ndrc_rewalk_fixed: 2 s
			// always, as before). A game whose overlays put data where an earlier scene's code was can have each
			// pass compile the list's stale entries over that data, the data's stores invalidate them, and the next
			// pass 2 s later compile them again (the likely cause of techromn's ~500 blocks and ~800 invalidations a
			// second on the device, the emulation thread interpreting while the compiler held the cache)
			extern volatile uint32_t rs12_ndrc_invalidated;
			static uint32_t inv_seen;
			if (!s_warm_n || ++s_rewalk_idle < s_rewalk_gap || rs12_ndrc_invalidated == inv_seen)
				return;
			inv_seen = rs12_ndrc_invalidated;
			s_rewalk_idle = 0;
			if (!rs12_ndrc_rewalk_fixed && s_rewalk_gap < 64 * 60)
				s_rewalk_gap *= 2;
			s_warm_i = 0;
		}
	}
	if (pass)
		warm_pass_begin();
	if (!scan && !hot && s_ord_i >= s_ord_n && (s_warm_i < s_warm_n || s_pw_i < s_warm_n)) {
		// (the list's walk or a pass: their entries of code not there passed over here, for at most 3 ms of what the
		// frame leaves)
		// (a frame that leaves less than 0.5 ms: the lend as before, its checks on the compiler thread)
		const uint64_t now = sceKernelGetProcessTimeWide();
		const int64_t left = 16700 - (int64_t)(now - s_frame_t0) - 2000;
		if (left >= 500 && !warm_pass_skip(now + (uint64_t)(left > 3000 ? 3000 : left)))
			return; // (the walk goes on at the next frame's end)
	}
	if (!scan && !warm_has_work()) // (ADR-564: no lend for nothing: a lend running into the next frame interprets it)
		return;
	s_scan_req = scan;
	{
		const int64_t left = 16700 - (int64_t)(sceKernelGetProcessTimeWide() - s_frame_t0) - 2000;
		s_lend_adapt_us = left < 2000 ? 2000 : left > 14000 ? 14000 : (uint64_t)left;
	}
	sceKernelCloseVMDomain();
	vm_emu_open = 0;
	s_warm_lends++;
	slock_lock(ndrc_g.thread.lock);
	s_lend_stop = 0;
	s_lent = 1;
	// (a scan alone: the boot ROM address, which no store reaches, so no write waits for it)
	ndrc_g.thread.busy_addr = s_warm_i < s_warm_n ? s_warm[s_warm_i * 4] : 0x1fc00000u;
	slock_unlock(ndrc_g.thread.lock);
	scond_signal(ndrc_g.thread.cond);
}

// emulation thread, start of an emulated frame: ask for the cache back (until the compiler has finished its
// block, busy_addr stays set and the emulation thread interprets)
static void ari64_warm_stop(void)
{
	if (s_lent)
		s_lend_stop = 1;
}

// before the game runs: the block list of earlier sessions (n entries of four words)
void rs12_ndrc_warm_set(const uint32_t *ents, int n)
{
	s_warm_lends = 0; // (a new game in the same process: its boot screens again get the long compile slices)
	s_rewalk_gap = 120;
	s_rewalk_idle = 0;
	s_scan_idle = 599; // (the first scan at the first lending)
	s_scan_empty = 0;
	s_scan_req = 0;
	s_scan_more = s_scan_add = 0;
	ndrc_vita_scan_reset();
	memset(s_scanned, 0, sizeof(s_scanned));
	warm_list_set(ents, n);
}

// a save state was loaded: no boot screens to compile behind, so only the short slices from now on (the long ones
// made the emulation interpret its way through a fight loaded from a state)
void rs12_ndrc_warm_boot_end(void)
{
	s_warm_lends = RS12_WARM_BOOT_LENDS;
	// ReBOX (ADR-541): the loaded RAM has the game's code: the list's walk from the next frame, not 300 frames after
	// the game's start (a state loaded early in the session had a scene's code compiled on first use for seconds).
	// ReBOX (ADR-560): with the compiler thread too (device 12-07: techromn's walk after a load ran from f311 past its
	// scene change at f877, which then compiled 40 blocks itself)
	warm_boot_end_common();
	warm_load_compile(); // (ADR-564)
}
#endif

#ifdef VITA
// ReBOX (ADR-420, diagnostics): the emulation thread's time here, interpreting while the compiler thread holds the
// cache (a block it asked for, or the end of a warm-start slice), and the entries
volatile uint64_t rs12_ndrc_interp_us;
volatile uint32_t rs12_ndrc_interp_n;
// ReBOX (ADR-541): blocks compiled on the emulation thread (psxdrv.c sets rbx_ndrc_here, RBX_S12_NDRCTHREAD)
int rbx_ndrc_here = 1;
volatile uint32_t rbx_ndrc_here_n;
#endif

static noinline void ari64_execute_threaded_slow(struct psxRegisters *regs,
	enum blockExecCaller block_caller)
{
#ifdef VITA
	const uint64_t rs12_i0 = sceKernelGetProcessTimeWide();
#endif
	struct ht_entry *hash_table = *(void **)((char *)regs - LO_psxRegs + LO_hash_table_ptr);
	int follow = 0;
	if (ndrc_g.thread.busy_addr == ~0u) {
		memcpy(ndrc_smrv_regs, regs->GPR.r, sizeof(ndrc_smrv_regs));
		VM_EMU_RELEASE(); // the compiler thread writes the cache now
		slock_lock(ndrc_g.thread.lock);
		ndrc_g.thread.busy_addr = regs->pc;
		slock_unlock(ndrc_g.thread.lock);
		scond_signal(ndrc_g.thread.cond);
	}

	//ari64_notify(R3000ACPU_NOTIFY_BEFORE_SAVE, NULL);
	psxInt.Notify(R3000ACPU_NOTIFY_AFTER_LOAD, NULL);
	assert(psxCpu == &psxRec);
	psxCpu = &psxMixedCpu;
	for (;;)
	{
		mixed_execute_block(regs, block_caller);

		// drc only stops on taken branches, so avoid useless blocks
		if (regs->branchSeen == R3000A_BRANCH_NOT_TAKEN)
			continue;
		if (!regs->stop && cacheIsolated(regs))
			continue;
		if (ndrc_g.thread.busy_addr == ~0u) {
			// ReBOX (ADR-568): on to a branch whose target is compiled (rbx_ndrc_follow, above)
			if (block_caller == EXEC_CALLER_OTHER && !regs->stop && follow < rbx_ndrc_follow) {
				VM_EMU_ACQUIRE();
#ifdef VITA
				if (unlikely(s_inv_n))
					ari64_inv_apply();
#endif
				if (!ndrc_get_addr_ht_param(hash_table, regs->pc, ndrc_cm_no_compile)) {
					follow++;
					rs12_ndrc_follow_n++;
					continue;
				}
			}
			break;
		}
		if (block_caller == EXEC_CALLER_HLE) {
			if (!psxBiosSoftcallEnded())
				continue;
			break;
		}
		else if (block_caller == EXEC_CALLER_BOOT) {
			if (!psxExecuteBiosEnded())
				continue;
			break;
		}
		if (regs->stop)
			break;
	}
	psxCpu = &psxRec;

	psxInt.Notify(R3000ACPU_NOTIFY_BEFORE_SAVE, NULL);
	//ari64_notify(R3000ACPU_NOTIFY_AFTER_LOAD, NULL);
	ari64_on_ext_change(0, 1);
#ifdef VITA
	rs12_ndrc_interp_us += sceKernelGetProcessTimeWide() - rs12_i0;
	rs12_ndrc_interp_n++;
#endif
}

static void ari64_execute_threaded_once(struct psxRegisters *regs,
	enum blockExecCaller block_caller)
{
	void *drc_local = (char *)regs - LO_psxRegs;
	struct ht_entry *hash_table =
		*(void **)((char *)drc_local + LO_hash_table_ptr);
	void *target;

	if (likely(ndrc_g.thread.busy_addr == ~0u)) {
		VM_EMU_ACQUIRE(); // compiled code may link (patch) branches
#ifdef VITA
		if (unlikely(s_inv_n))
			ari64_inv_apply(); // (code overwritten while the compiler thread had the cache)
#endif
		target = ndrc_get_addr_ht_param(hash_table, regs->pc,
				ndrc_cm_no_compile);
#ifdef VITA
		// ReBOX (ADR-541): compile the block here on the emulation thread (as the hosts do) instead of interpreting
		// while the compiler thread compiles it. On the device the thread (CPU3, shared with the system) took
		// 0.8-0.9 ms of wall clock a block for ~0.2 ms of its own run time, and the interpreter got little done
		// meanwhile: a scene's new code cost the frame the wall clock. The thread keeps the warm-start lends
		// between frames. rbx_ndrc_here = 0 (RBX_S12_NDRCTHREAD=1): the thread as before
		if (!target && rbx_ndrc_here && !regs->cpuInRecursion) {
			memcpy(ndrc_smrv_regs, regs->GPR.r, sizeof(ndrc_smrv_regs));
			target = ndrc_get_addr_ht_param(hash_table, regs->pc,
					ndrc_cm_compile_in_thread);
			rbx_ndrc_here_n++;
		}
#endif
		if (target) {
			clear_local_cache();
			new_dyna_start_at(drc_local, target);
			return;
		}
	}
	ari64_execute_threaded_slow(regs, block_caller);
}

static void ari64_execute_threaded(struct psxRegisters *regs)
{
#if defined(VITA)
	ari64_warm_stop();
	s_frame_t0 = sceKernelGetProcessTimeWide();
#endif
	schedule_timeslice(regs);
	while (!regs->stop)
	{
		ari64_execute_threaded_once(regs, EXEC_CALLER_OTHER);

		if ((s32)(regs->cycle - regs->next_interupt) >= 0)
			schedule_timeslice(regs);
	}
#if defined(VITA)
	ari64_warm_lend(regs);
#endif
}

static void ari64_execute_threaded_block(struct psxRegisters *regs,
	enum blockExecCaller caller)
{
	if (caller == EXEC_CALLER_BOOT)
		regs->stop++;

	regs->next_interupt = regs->cycle + 1;

	ari64_execute_threaded_once(regs, caller);
	if (regs->cpuInRecursion) {
		// must sync since we are returning to compiled code
		ari64_thread_sync();
	}

	if (caller == EXEC_CALLER_BOOT)
		regs->stop--;
}

static void ari64_thread_sync(void)
{
	if (!ndrc_g.thread.lock || ndrc_g.thread.busy_addr == ~0u) {
		VM_EMU_ACQUIRE(); // callers go on to write the cache (invalidation)
#ifdef VITA
		ari64_inv_apply();
#endif
		return;
	}
#if defined(VITA)
	const int lent = s_lent, scanning = s_scan_req;
	const u32 busy = ndrc_g.thread.busy_addr;
	const uint64_t t0 = sceKernelGetProcessTimeWide();
	ari64_warm_stop();
#endif
	for (;;) {
		slock_lock(ndrc_g.thread.lock);
		slock_unlock(ndrc_g.thread.lock);
		if (ndrc_g.thread.busy_addr == ~0)
			break;
		retro_sleep(0);
	}
#if defined(VITA)
	{ // ReSys12 (diagnostics): long waits for the compiler thread
		const uint64_t w = sceKernelGetProcessTimeWide() - t0;
		if (w > 5000) {
			extern void rs12_log_printf(const char *fmt, ...);
			rs12_log_printf("thread wait %.1fms: lent %d scan %d busy %08x warm %d/%d last block %.1fms", w / 1000.0, lent,
				scanning, busy, s_warm_i, s_warm_n, rs12_ndrc_last_blk_us / 1000.0);
		}
	}
#endif
	VM_EMU_ACQUIRE();
#ifdef VITA
	ari64_inv_apply();
#endif
}

static int ari64_thread_check_range(unsigned int start, unsigned int end)
{
	u32 addr = ndrc_g.thread.busy_addr;
	if (addr == ~0u)
		return 0;

	addr &= 0x1fffffff;
	start &= 0x1fffffff;
	end &= 0x1fffffff;
	if (addr >= end)
		return 0;
	if (addr + MAXBLOCK * 4 <= start)
		return 0;

	//SysPrintf("%x hits %x-%x\n", addr, start, end);
	return 1;
}

static STRHEAD_RET_TYPE ari64_compile_thread(void *unused)
{
	struct ht_entry *hash_table =
		*(void **)((char *)dynarec_local + LO_hash_table_ptr);
	void *target;
	u32 addr;
#ifdef RS12_NDRC_PROFILE
	extern volatile uintptr_t rs12_ndrc_ct_sp;
	rs12_ndrc_ct_sp = (uintptr_t)&addr;
#endif

	slock_lock(ndrc_g.thread.lock);
	while (!ndrc_g.thread.exit)
	{
		addr = *(volatile unsigned int *)&ndrc_g.thread.busy_addr;
		if (addr == ~0u)
			scond_wait(ndrc_g.thread.cond, ndrc_g.thread.lock);
		addr = *(volatile unsigned int *)&ndrc_g.thread.busy_addr;
#if defined(VITA)
		if (s_lent) {
			if (!ndrc_g.thread.exit)
				ari64_warm_compile();
			s_lent = 0;
			__sync_synchronize();
			ndrc_g.thread.busy_addr = ~0u;
			continue;
		}
#endif
		if (addr == ~0u || ndrc_g.thread.exit)
			continue;

		VM_DRC_OPEN();
		ndrc_g.thread.in_compiler = 1;
		target = ndrc_get_addr_ht_param(hash_table, addr,
				ndrc_cm_compile_in_thread);
		ndrc_g.thread.in_compiler = 0;
		VM_DRC_CLOSE(); // before busy_addr is cleared: the emulation thread opens it next
		//printf("c  %08x -> %p\n", addr, target);
		ndrc_g.thread.busy_addr = ~0u;
	}
	slock_unlock(ndrc_g.thread.lock);
	(void)target;
	STRHEAD_RETURN();
}

static void ari64_thread_shutdown(void)
{
	psxRec.Execute = ari64_execute;
	psxRec.ExecuteBlock = ari64_execute_block;

	if (ndrc_g.thread.lock)
		slock_lock(ndrc_g.thread.lock);
	ndrc_g.thread.exit = 1;
	if (ndrc_g.thread.lock)
		slock_unlock(ndrc_g.thread.lock);
	if (ndrc_g.thread.cond)
		scond_signal(ndrc_g.thread.cond);
	if (ndrc_g.thread.handle) {
		sthread_join(ndrc_g.thread.handle);
		ndrc_g.thread.handle = NULL;
	}
	if (ndrc_g.thread.cond) {
		scond_free(ndrc_g.thread.cond);
		ndrc_g.thread.cond = NULL;
	}
	if (ndrc_g.thread.lock) {
		slock_free(ndrc_g.thread.lock);
		ndrc_g.thread.lock = NULL;
	}
	ndrc_g.thread.busy_addr = ~0u;
}

static void ari64_thread_init(void)
{
	int enable;

	if ((ndrc_g.hacks_pergame & NDHACK_THREAD_FORCE) ||
	    (ndrc_g.hacks & NDHACK_NO_LD_DELAY))
		enable = 0;
	else if (ndrc_g.hacks & NDHACK_THREAD_FORCE)
		enable = ndrc_g.hacks & NDHACK_THREAD_FORCE_ON;
	else {
		u32 cpu_count = cpu_features_get_core_amount();
		enable = cpu_count > 1;
#if defined(DRC_DBG) || defined(_3DS)
		// bad for old3ds, reprotedly no improvement for new3ds
		enable = 0;
#endif
	}

	if (!ndrc_g.thread.handle == !enable)
		return;

	ari64_thread_shutdown();
	ndrc_g.thread.exit = 0;
	ndrc_g.thread.busy_addr = ~0u;

	if (enable) {
		ndrc_g.thread.lock = slock_new();
		ndrc_g.thread.cond = scond_new();
	}
	if (ndrc_g.thread.lock && ndrc_g.thread.cond)
		ndrc_g.thread.handle = pcsxr_sthread_create(ari64_compile_thread, PCSXRT_DRC);
	if (ndrc_g.thread.handle) {
		psxRec.Execute = ari64_execute_threaded;
		psxRec.ExecuteBlock = ari64_execute_threaded_block;
	}
	else {
		// clean up potential incomplete init
		ari64_thread_shutdown();
	}
	SysPrintf("compiler thread %sabled\n", ndrc_g.thread.handle ? "en" : "dis");
}
#else // if !NDRC_THREAD
static void ari64_thread_init(void) {}
static void ari64_thread_shutdown(void) {}
static int ari64_thread_check_range(unsigned int start, unsigned int end) { return 0; }
#endif

static int ari64_init()
{
	new_dynarec_init();
	if (new_dyna_pcsx_mem_init())   // (ReBOX: out of memory: the core's init fails, no crash)
		return -1;

	psxH_ptr = psxRegs.ptrs.psxH;
	zeromem_ptr = zero_mem;
	gte_divider_tab_ptr = gte_divider_tab; // for gte_neon.S

	ndrc_g.cycle_multiplier_old = Config.cycle_multiplier;
	ndrc_g.hacks_old = ndrc_g.hacks | ndrc_g.hacks_pergame;
	ari64_apply_config();
	ari64_thread_init();

	return 0;
}

static void ari64_shutdown()
{
	ari64_thread_shutdown();
	new_dynarec_cleanup();
	new_dyna_pcsx_mem_shutdown();
}

R3000Acpu psxRec = {
	ari64_init,
	ari64_reset,
	ari64_execute,
	ari64_execute_block,
	ari64_clear,
	ari64_notify,
	ari64_apply_config,
	ari64_shutdown
};

#else // if DRC_DISABLE

struct ndrc_globals ndrc_g; // dummy
void new_dynarec_init() {}
void new_dyna_start(void *context) {}
void new_dynarec_cleanup() {}
void new_dynarec_clear_full() {}
void new_dynarec_invalidate_all_pages() {}
void new_dynarec_invalidate_range(unsigned int start, unsigned int end) {}
int new_dyna_pcsx_mem_init(void) { return 0; }
void new_dyna_pcsx_mem_reset(void) {}
void new_dyna_pcsx_mem_load_state(void) {}
void new_dyna_pcsx_mem_isolate(int enable) {}
void new_dyna_pcsx_mem_shutdown(void) {}
int  new_dynarec_save_blocks(void *save, int size) { return 0; }
void new_dynarec_load_blocks(const void *save, int size) {}

#endif // DRC_DISABLE

#ifndef NDRC_THREAD
static void ari64_thread_sync(void) {}
#endif

#ifdef DRC_DBG

#include <stddef.h>
static FILE *f;
u32 irq_test_cycle;
u32 handler_cycle;
u32 last_io_addr;

void dump_mem(const char *fname, void *mem, size_t size)
{
	FILE *f1 = fopen(fname, "wb");
	if (f1 == NULL)
		f1 = fopen(strrchr(fname, '/') + 1, "wb");
	fwrite(mem, 1, size, f1);
	fclose(f1);
}

static u32 memcheck_read(u32 a)
{
	if ((a >> 16) == 0x1f80)
		// scratchpad/IO
		return *(u32 *)(psxRegs.ptrs.psxH + (a & 0xfffc));

	if ((a >> 16) == 0x1f00)
		// parallel
		return *(u32 *)(psxRegs.ptrs.psxP + (a & 0xfffc));

//	if ((a & ~0xe0600000) < 0x200000)
	// RAM
	return *(u32 *)(psxRegs.ptrs.psxM + (a & 0x3ffffc)); // ReSys12: 4MB RAM
}

#if 0
void do_insn_trace(void)
{
	static psxRegisters oldregs;
	static u32 event_cycles_o[PSXINT_COUNT];
	u32 *allregs_p = (void *)&psxRegs;
	u32 *allregs_o = (void *)&oldregs;
	u32 io_data;
	int i;
	u8 byte;

	//last_io_addr = 0x5e2c8;
	if (f == NULL)
		f = fopen("tracelog", "wb");

	// log reg changes
	oldregs.code = psxRegs.code; // don't care
	for (i = 0; i < offsetof(psxRegisters, intCycle) / 4; i++) {
		if (allregs_p[i] != allregs_o[i]) {
			fwrite(&i, 1, 1, f);
			fwrite(&allregs_p[i], 1, 4, f);
			allregs_o[i] = allregs_p[i];
		}
	}
	// log event changes
	for (i = 0; i < PSXINT_COUNT; i++) {
		if (psxRegs.event_cycles[i] != event_cycles_o[i]) {
			byte = 0xf8;
			fwrite(&byte, 1, 1, f);
			fwrite(&i, 1, 1, f);
			fwrite(&psxRegs.event_cycles[i], 1, 4, f);
			event_cycles_o[i] = psxRegs.event_cycles[i];
		}
	}
	#define SAVE_IF_CHANGED(code_, name_) { \
		static u32 old_##name_ = 0xbad0c0de; \
		if (old_##name_ != name_) { \
			byte = code_; \
			fwrite(&byte, 1, 1, f); \
			fwrite(&name_, 1, 4, f); \
			old_##name_ = name_; \
		} \
	}
	SAVE_IF_CHANGED(0xfb, irq_test_cycle);
	SAVE_IF_CHANGED(0xfc, handler_cycle);
	SAVE_IF_CHANGED(0xfd, last_io_addr);
	io_data = memcheck_read(last_io_addr);
	SAVE_IF_CHANGED(0xfe, io_data);
	byte = 0xff;
	fwrite(&byte, 1, 1, f);

#if 0
	if (psxRegs.cycle == 190230) {
		dump_mem("/mnt/ntz/dev/pnd/tmp/psxram_i.dump", psxRegs.ptrs.psxM, 0x200000);
		dump_mem("/mnt/ntz/dev/pnd/tmp/psxregs_i.dump", psxRegs.ptrs.psxH, 0x10000);
		printf("dumped\n");
		exit(1);
	}
#endif
}
#endif

static const char *regnames[offsetof(psxRegisters, intCycle) / 4] = {
	"r0",  "r1",  "r2",  "r3",  "r4",  "r5",  "r6",  "r7",
	"r8",  "r9",  "r10", "r11", "r12", "r13", "r14", "r15",
	"r16", "r17", "r18", "r19", "r20", "r21", "r22", "r23",
	"r24", "r25", "r26", "r27", "r28", "r29", "r30", "r31",
	"lo",  "hi",
	"C0_0",  "C0_1",  "C0_2",  "C0_3",  "C0_4",  "C0_5",  "C0_6",  "C0_7",
	"C0_8",  "C0_9",  "C0_10", "C0_11", "C0_12", "C0_13", "C0_14", "C0_15",
	"C0_16", "C0_17", "C0_18", "C0_19", "C0_20", "C0_21", "C0_22", "C0_23",
	"C0_24", "C0_25", "C0_26", "C0_27", "C0_28", "C0_29", "C0_30", "C0_31",

	"C2D0",  "C2D1",  "C2D2",  "C2D3",  "C2D4",  "C2D5",  "C2D6",  "C2D7",
	"C2D8",  "C2D9",  "C2D10", "C2D11", "C2D12", "C2D13", "C2D14", "C2D15",
	"C2D16", "C2D17", "C2D18", "C2D19", "C2D20", "C2D21", "C2D22", "C2D23",
	"C2D24", "C2D25", "C2D26", "C2D27", "C2D28", "C2D29", "C2D30", "C2D31",

	"C2C0",  "C2C1",  "C2C2",  "C2C3",  "C2C4",  "C2C5",  "C2C6",  "C2C7",
	"C2C8",  "C2C9",  "C2C10", "C2C11", "C2C12", "C2C13", "C2C14", "C2C15",
	"C2C16", "C2C17", "C2C18", "C2C19", "C2C20", "C2C21", "C2C22", "C2C23",
	"C2C24", "C2C25", "C2C26", "C2C27", "C2C28", "C2C29", "C2C30", "C2C31",

	"PC", "code", "cycle", "interrupt",
};

static struct {
	int reg;
	u32 val, val_expect;
	u32 pc, cycle;
} miss_log[64];
static int miss_log_i;
#define miss_log_len (sizeof(miss_log)/sizeof(miss_log[0]))
#define miss_log_mask (miss_log_len-1)

static void miss_log_add(int reg, u32 val, u32 val_expect, u32 pc, u32 cycle)
{
	miss_log[miss_log_i].reg = reg;
	miss_log[miss_log_i].val = val;
	miss_log[miss_log_i].val_expect = val_expect;
	miss_log[miss_log_i].pc = pc;
	miss_log[miss_log_i].cycle = cycle;
	miss_log_i = (miss_log_i + 1) & miss_log_mask;
}

void breakme() {}

void do_insn_cmp(void)
{
	extern int last_count;
	static psxRegisters rregs;
	static u32 mem_addr, mem_val;
	static u32 irq_test_cycle_intr;
	static u32 handler_cycle_intr;
	u32 *allregs_p = (void *)&psxRegs;
	u32 *allregs_e = (void *)&rregs;
	u32 badregs_mask = 0;
	static u32 ppc, failcount;
	static u32 badregs_mask_prev;
	int i, ret, bad = 0, fatal = 0, which_event = -1;
	u32 ev_cycles = 0;
	u8 code;

	if (f == NULL)
		f = fopen("tracelog", "rb");

	while (1) {
		if ((ret = fread(&code, 1, 1, f)) <= 0)
			break;
		if (ret <= 0)
			break;
		if (code == 0xff)
			break;
		switch (code) {
		case 0xf8:
			which_event = 0;
			fread(&which_event, 1, 1, f);
			fread(&ev_cycles, 1, 4, f);
			continue;
		case 0xfb:
			fread(&irq_test_cycle_intr, 1, 4, f);
			continue;
		case 0xfc:
			fread(&handler_cycle_intr, 1, 4, f);
			continue;
		case 0xfd:
			fread(&mem_addr, 1, 4, f);
			continue;
		case 0xfe:
			fread(&mem_val, 1, 4, f);
			continue;
		}
		assert(code < offsetof(psxRegisters, intCycle) / 4);
		fread(&allregs_e[code], 1, 4, f);
	}

	if (ret <= 0) {
		printf("EOF?\n");
		exit(1);
	}

	psxRegs.code = rregs.code; // don't care
	psxRegs.cycle += last_count;
	//psxRegs.cycle = rregs.cycle; // needs reload in _cmp
	psxRegs.CP0.r[9] = rregs.CP0.r[9]; // Count

	//if (psxRegs.cycle == 166172) breakme();

	if (which_event >= 0 && psxRegs.event_cycles[which_event] != ev_cycles) {
		printf("bad ev_cycles #%d: %u %u / %u\n", which_event,
			psxRegs.event_cycles[which_event], ev_cycles, psxRegs.cycle);
		fatal = 1;
	}

	if (irq_test_cycle > irq_test_cycle_intr) {
		printf("bad irq_test_cycle: %u %u\n", irq_test_cycle, irq_test_cycle_intr);
		fatal = 1;
	}

	if (handler_cycle != handler_cycle_intr) {
		printf("bad handler_cycle: %u %u\n", handler_cycle, handler_cycle_intr);
		fatal = 1;
	}

	if (mem_val != memcheck_read(mem_addr)) {
		printf("bad mem @%08x: %08x %08x\n", mem_addr, memcheck_read(mem_addr), mem_val);
		fatal = 1;
	}

	if (!fatal && !memcmp(&psxRegs, &rregs, offsetof(psxRegisters, intCycle))) {
		failcount = 0;
		goto ok;
	}

	for (i = 0; i < offsetof(psxRegisters, intCycle) / 4; i++) {
		if (allregs_p[i] != allregs_e[i]) {
			miss_log_add(i, allregs_p[i], allregs_e[i], psxRegs.pc, psxRegs.cycle);
			bad++;
			if (i >= 32)
				fatal = 1;
			else
				badregs_mask |= 1u << i;
		}
	}

	if (badregs_mask_prev & badregs_mask)
		failcount++;
	else
		failcount = 0;

	if (!fatal && psxRegs.pc == rregs.pc && bad < 6 && failcount < 24) {
		static int last_mcycle;
		if (last_mcycle != psxRegs.cycle >> 20) {
			printf("%u\n", psxRegs.cycle);
			last_mcycle = psxRegs.cycle >> 20;
		}
		goto ok;
	}

	for (i = 0; i < miss_log_len; i++, miss_log_i = (miss_log_i + 1) & miss_log_mask)
		printf("bad %5s: %08x %08x, pc=%08x, cycle %u\n",
			regnames[miss_log[miss_log_i].reg], miss_log[miss_log_i].val,
			miss_log[miss_log_i].val_expect, miss_log[miss_log_i].pc, miss_log[miss_log_i].cycle);
	printf("-- %d\n", bad);
	for (i = 0; i < 8; i++)
		printf("r%d=%08x r%2d=%08x r%2d=%08x r%2d=%08x\n", i, allregs_p[i],
			i+8, allregs_p[i+8], i+16, allregs_p[i+16], i+24, allregs_p[i+24]);
	printf("PC: %08x/%08x, cycle %u, next %u\n", psxRegs.pc, ppc,
		psxRegs.cycle, psxRegs.next_interupt);
	//dump_mem("/tmp/psxram.dump", psxRegs.ptrs.psxM, 0x200000);
	//dump_mem("/mnt/ntz/dev/pnd/tmp/psxregs.dump", psxRegs.ptrs.psxH, 0x10000);
	exit(1);
ok:
	//psxRegs.cycle = rregs.cycle + 2; // sync timing
	ppc = psxRegs.pc;
	badregs_mask_prev = badregs_mask;
}

#endif // DRC_DBG
