/*  ReBOX: the PS1 SPU (pcsx_rearmed c8816799 plugins/dfsound, GPL-2.0-or-later) on the core: its output driver (the
    samples fed at the VBLANKs kept for the board's frame), its start and stop, its save state block. The core's side
    (the SPU_* pointers, the IRQ and update events) is in rs12_psx_glue.c (plugins.h names the plugin's functions'
    types the same as dfsound's functions, so the two stay in separate files). See psx_spu.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include <stdlib.h>
#include <string.h>

#include "psx_spu.h"
#include "../plugins/dfsound/stdafx.h"
#include "../plugins/dfsound/externals.h"
#include "../plugins/dfsound/spu_config.h"
#include "../plugins/dfsound/spu.h"
#include "../plugins/dfsound/out.h"
#include "psemu_plugin_defs.h"

// (rs12_psx_glue.c) the core's SPU pointers to these functions, or back to the stubs; the core's IRQ / update events
extern void rs12_spu_bind(void *write_reg, void *read_reg, void *write_dma, void *read_dma, void *async);
extern void rs12_spu_irq(int cycles_after);
extern void rs12_spu_schedule(unsigned int cycles_after);
extern unsigned int rs12_spu_cycle(void);

// ---- the output driver: the VBLANK's feed (SPUasync flags 1) kept until the frame takes it ----
#define OUT_MAX 8192   // stereo pairs (a frame is ~735; a few frames when the frontend does not take them)
static int16_t *s_out;
static int s_out_n;

static int out_init(void) { return 0; }
static void out_finish(void) {}
static int out_busy(void) { return 0; }
static void out_feed(void *data, int bytes)
{
	int n = bytes / 4;
	if (!s_out || n <= 0)
		return;
	if (s_out_n + n > OUT_MAX)
		n = OUT_MAX - s_out_n;
	memcpy(s_out + 2 * s_out_n, data, (size_t)n * 4);
	s_out_n += n;
}

static struct out_driver s_driver = { "rebox", out_init, out_finish, out_busy, out_feed };
struct out_driver *out_current;
void SetupSound(void) { out_current = &s_driver; }

static int s_on;

// ---- profile (psx_spu_prof): the time in the SPU's functions on the emulation thread ----
int psx_spu_prof;
uint64_t psx_spu_prof_ns;
uint32_t psx_spu_prof_n;
#ifdef VITA
extern uint64_t sceKernelGetProcessTimeWide(void);
static uint64_t prof_ns(void) { return sceKernelGetProcessTimeWide() * 1000u; }
#else
#include <time.h>
static uint64_t prof_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}
#endif
static void CALLBACK p_write(unsigned long reg, unsigned short val, unsigned int cycles)
{
	const uint64_t t = prof_ns();
	SPUwriteRegister(reg, val, cycles);
	psx_spu_prof_ns += prof_ns() - t;
}
static unsigned short CALLBACK p_read(unsigned long reg, unsigned int cycles)
{
	const uint64_t t = prof_ns();
	const unsigned short v = SPUreadRegister(reg, cycles);
	psx_spu_prof_ns += prof_ns() - t;
	return v;
}
static void CALLBACK p_wdma(unsigned short *p, int n, unsigned int cycles)
{
	const uint64_t t = prof_ns();
	SPUwriteDMAMem(p, n, cycles);
	psx_spu_prof_ns += prof_ns() - t;
}
static void CALLBACK p_rdma(unsigned short *p, int n, unsigned int cycles)
{
	const uint64_t t = prof_ns();
	SPUreadDMAMem(p, n, cycles);
	psx_spu_prof_ns += prof_ns() - t;
}
static void CALLBACK p_async(unsigned int cycle, unsigned int flags)
{
	const uint64_t t = prof_ns();
	SPUasync(cycle, flags);
	psx_spu_prof_ns += prof_ns() - t;
	psx_spu_prof_n++;
}

// (ZN: MAME routes the SPU at 0.35; 1024 = 1.0)
void psx_spu_volume(int v) { spu_config.iVolume = v; }

int psx_spu_start(int interp)
{
	s_out = (int16_t *)calloc(OUT_MAX * 2, sizeof(int16_t));
	if (!s_out)
		return -1;
	s_out_n = 0;
	memset(&spu_config, 0, sizeof(spu_config));
	spu_config.iVolume = 768;   // (MAME namcos10: the SPU routed at 0.75)
	spu_config.iUseReverb = 1;
	spu_config.iUseInterpolation = interp;
	spu_config.iTempo = 0;
	spu_config.iUseThread = 0;
	if (SPUinit() != 0) {
		free(s_out);
		s_out = NULL;
		return -1;
	}
	SPUopen();
	SPUregisterCallback(rs12_spu_irq);
	SPUregisterScheduleCb(rs12_spu_schedule);
	if (psx_spu_prof)
		rs12_spu_bind((void *)p_write, (void *)p_read, (void *)p_wdma, (void *)p_rdma, (void *)p_async);
	else
		rs12_spu_bind((void *)SPUwriteRegister, (void *)SPUreadRegister, (void *)SPUwriteDMAMem, (void *)SPUreadDMAMem,
		              (void *)SPUasync);
	s_on = 1;
	return 0;
}

void psx_spu_stop(void)
{
	if (s_on) {
		rs12_spu_bind(NULL, NULL, NULL, NULL, NULL);
		SPUclose();
		SPUshutdown();
		s_on = 0;
	}
	free(s_out);
	s_out = NULL;
	s_out_n = 0;
}

int psx_spu_take(const int16_t **pcm)
{
	const int n = s_out_n;
	*pcm = s_out;
	s_out_n = 0;
	return n;
}

// ---- save states: SPUFreeze_t, the SPU RAM, the plugin's second part (pcsx_rearmed misc.c SaveState's layout) ----
#define SPU_RAM 0x80000u
uint32_t psx_spu_state_size(void) { return (uint32_t)(sizeof(SPUFreeze_t) + SPU_RAM + SPUFREEZE_F2_MAX_SIZE); }

void psx_spu_state_save(void *dst)
{
	uint8_t *p = (uint8_t *)dst;
	unsigned short *ram = NULL;
	memset(p, 0, psx_spu_state_size());
	SPUfreeze(1, (SPUFreeze_t *)p, &ram, p + sizeof(SPUFreeze_t) + SPU_RAM, rs12_spu_cycle());
	if (ram)
		memcpy(p + sizeof(SPUFreeze_t), ram, SPU_RAM);
}

void psx_spu_state_load(const void *src)
{
	const uint8_t *p = (const uint8_t *)src;
	unsigned short *ram = NULL;
	SPUfreeze(0, NULL, &ram, NULL, rs12_spu_cycle());   // (the RAM's place)
	if (ram)
		memcpy(ram, p + sizeof(SPUFreeze_t), SPU_RAM);
	SPUfreeze(0, (SPUFreeze_t *)p, &ram, (void *)(p + sizeof(SPUFreeze_t) + SPU_RAM), rs12_spu_cycle());
	s_out_n = 0;
}
