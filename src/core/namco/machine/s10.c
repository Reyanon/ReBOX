/*  Namco System 10 board on the ReSys12 PS1 core (ADR-415): see s10.h.
    From MAME 0.289 src/mame/namco/namcos10.cpp (with its MEM(P3) part) and namcos10_exio.cpp (BSD-3-Clause,
    copyright-holders: smf, windyfairy / windyfairy), the K9F2808U0B
    from src/devices/machine/nandflash.cpp (BSD-3-Clause, copyright-holders: Nathan Woods, R. Belmont, Raphael Nabet)
    and the 28F640J5 from src/devices/machine/intelfsh.cpp (BSD-3-Clause, copyright-holders: R. Belmont), in C on the
    core's board hooks (s12_bus.h) as System 11's s11.c.
    Kept from the hardware as MAME has it: the flash's / NANDs' contents are the ROM regions themselves (MAME's devices
    start from them as their NVRAM), written in place; the saved part (<set>.nv) is the block the games keep their
    settings in (MEM(N): the first NAND's block 1; MEM(M): the flash's 0x40000-0x5ffff).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "s10.h"
#include "../../rbx_prof.h"
#include "ns10crypt.h"
#include "../../cpu/tlcs900/tlcs900.h"
#include "../../sound/lc82310.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "psxcommon.h"
#include "psxhw.h"
#include "psxmem.h"
#include "psxdma.h"
#include "r3000a.h"
#include "psxevents.h"
#include "s12_hle.h"
#include "s12_state.h"
#include "../../rbx.h"

// ---- the machine table (MAME's ns10_* configurations) ----
typedef uint64_t u64;
#define UNKNOWN 16
static int gf2_reduce(uint64_t n)
{
	n ^= n >> 32;
	n ^= n >> 16;
	n ^= n >> 8;
	n ^= n >> 4;
	n ^= n >> 2;
	n ^= n >> 1;
	return (int)(n & 1);
}
#include "../gen/ns10_machines.inc"
#undef UNKNOWN

const s10_machine_t *s10_machine(const char *name)
{
	for (size_t i = 0; i < sizeof(s10_machines) / sizeof(s10_machines[0]); i++)
		if (!strcmp(s10_machines[i].machine, name))
			return &s10_machines[i];
	return NULL;
}

#define IO_TIMER (PSXCLK / 100)      // MAME io_timer: 100 Hz, IRQ10
#define NAND_PAGE 528                // K9F2808U0B: 512 + 16 bytes
#define NAND_BLOCK (32 * NAND_PAGE)
#define FLASH_WORDS 0x400000u        // 28F640J5: 8 MB
#define FLASH_NV_LO 0x40000u         // the flash's saved bytes (two 64 KB blocks)
#define FLASH_NV_SIZE 0x20000u

enum { NM_INIT, NM_READ, NM_PROGRAM, NM_ERASE, NM_READSTATUS, NM_READID, NM_30, NM_RDO, NM_RDI };
enum { PM_A, PM_B, PM_C };
enum { FM_NORMAL, FM_READSTATUS, FM_READID, FM_WRITEPART1, FM_CLEARPART1, FM_SETMASTER, FM_WRITEBUFFER1,
       FM_WRITEBUFFER2 };
enum { I2CP_IDLE, I2CP_RECIEVE_BYTE, I2CP_RECIEVE_ACK_1, I2CP_RECIEVE_ACK_0 };

typedef struct {   // MAME nand_device's state
	uint8_t mode, pointer_mode, mode_3065, status, acc_status;
	int32_t page_addr, byte_addr, addr_load_ptr, program_count;
	uint8_t pagereg[NAND_PAGE];
} S10Nand;

// ---- state (saved: the board block) ----
typedef struct {
	uint8_t ram[0x100000];       // 0x1f500000 ("share3": the NAND block table)
	// main board
	uint16_t i2c_dev_clock, i2c_dev_data, i2c_host_clock, i2c_host_data, i2c_prev_clock, i2c_prev_data;
	int32_t i2cp_mode, i2c_bit;
	uint8_t i2c_byte;
	uint16_t intr;
	int32_t exio_ident_bit, exio_ident_byte;
	ns10_crypt_t crypt;
	// MEM(M)
	uint32_t bank_idx;
	int32_t bank_direct;
	int32_t fl_mode, fl_master_lock, fl_wb_count, fl_byte_count, fl_erase_busy;
	uint32_t fl_wb_start, fl_erase_cycle;
	uint8_t fl_status;
	uint16_t fl_wb[16];
	// MEM(N)
	uint16_t ctrl_reg;
	uint32_t nand_dev, nand_address;
	S10Nand nand[16];
	// the PS1's 100 Hz I/O interrupt
	uint32_t timer_last;
	// the EXIO (MAME namcos10_exio_device: its RAM at the TMP95C061's 0x3000-0x7fff, the CPLD's registers)
	uint16_t exio_ram[0x2800];
	uint16_t exio_ctrl, exio_bus_req;
	uint8_t exio_active;
	// its TMP95C061 (the CPU's state is a block of its own): its RAM at 0x100-0x2fff, the analog channel it asks for,
	// running (MAME: halted until the game sets the control register's bit 0), the sync with the PS1's clock
	uint8_t exio_wram[0x2f00];
	uint8_t exio_analog_idx, exio_run;
	uint32_t exio_last;          // psxRegs.cycle at the last sync
	uint32_t exio_frac;          // the remainder of (PS1 cycles x MCU clock) / PSXCLK
	int32_t exio_owed;           // MCU cycles to run (< 0: run ahead)
	uint32_t exio_idle_acc;      // the idle mode's remainder (MCU cycles)
	uint8_t exio_busy;           // frames left at the full clock (the idle mode: since the PS1's last write)
} S10Board;

static S10Board *b;
static S10Config s_cfg;
static const s10_machine_t *s_m;
static uint32_t s_nand_pages[16];
static uint8_t *s_flash_nv;           // MEM(M): the flash's 0x40000-0x5ffff (written there, read from there)
static uint8_t *s_flash_blk[128];     // MEM(M): the 64 KB blocks written (NULL: the region's)
static int s_nv_dirty;
static int s_logged;
static uint16_t s_gun[4];             // the EXIO's light guns (the frontend's: not in the states)
uint8_t *s10_nv;
uint32_t s10_nv_size;
int *s10_nv_dirty;

/* (ADR-436) NANDs kept in files (S10Config.nand_file: the sets too large for the Vita's heap): read a block (32 pages)
   at a time into a cache of s_nb_n blocks (the least recently used one taken), a block written or erased copied out
   once and kept (s_nb_own) until the game ends, as the region's bytes were before. A block read here queues the next
   s_nb_ahead on the frontend's io worker (ADR-160; the games read their data blocks in a row).
   (ADR-437) RBX_S10_NCACHE=n: n blocks (16.5 KB each), RBX_S10_AHEAD=n: n read ahead (0: none).
   (ADR-454) The reads ahead are a window kept in front of a stream: queued at a block not cached, and again each time
   a block read ahead is first used or the block after the last one of that NAND is looked up (the worker stays
   s_nb_ahead blocks ahead instead of the emulation thread reading every third block itself). The cache is as large
   as the heap allows: NB_SLOTS_BIG blocks when NB_HEADROOM is still free beside them, else NB_SLOTS. */
#define NB_SLOTS 256           // 4.1 MB
#define NB_SLOTS_BIG 1024      // 16.5 MB
#define NB_HEADROOM (32u << 20)
#define NB_SLOTS_MAX 4096
#define NB_BLOCKS 1024         // a K9F2808U0B's blocks
#define NB_AHEAD 8
#define NB_FLY_REAP 16         // (requests held before the done ones are given back; the core has 64)
// (req >= 0: being read; fresh: read ahead and not looked up yet)
typedef struct { uint32_t use; int16_t nand; uint16_t blk; int req; uint8_t fresh; } nb_slot_t;
static uint8_t *s_nb_cache;    // s_nb_n blocks
static uint16_t *s_nb_map[16];    // block -> slot + 1 (0: not cached)
static uint8_t **s_nb_own[16];    // block -> its written copy (NULL: the file's)
static nb_slot_t *s_nb_slot;
static unsigned s_nb_n = NB_SLOTS, s_nb_ahead = NB_AHEAD;
static uint32_t s_nb_use;
static int s_nb_li = -1;          // the block last looked up (nand, block, bytes)
static uint32_t s_nb_lb;
static uint8_t *s_nb_lp;
static uint32_t s_nb_miss;        // (profile: blocks read)
static int32_t s_nb_prev[16];     // each NAND's block looked up last (the stream's place)
static unsigned s_nb_fly;         // the slots with a request on the io worker
// (profile) the clock of the file NANDs' waits: the card's time is the thread's sleep, not its CPU time
#ifndef VITA
#include <time.h>
#endif
static uint64_t nb_clock(void)
{
#ifdef VITA
	return s10_prof_ns();
#else
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
#endif
}
#ifndef VITA
// diagnostics (RBX_S10_NBTRACE=1): a stderr line "nbt VBLANK nand block d|c state" each time another file NAND block is
// looked up (d: by the DMA, c: by the CPU)
static int s_nbt = -1, s_nbt_dma;
static uint32_t s_nbt_vb;
#endif

static void nb_read(int i, uint32_t blk, uint8_t *p)
{
	const uint64_t t0 = s10_prof_on ? nb_clock() : 0;
	char t[8];
	snprintf(t, sizeof(t), "nand%d", i);
	if (rbx_region_read(t, blk * NAND_BLOCK, p, NAND_BLOCK))
		memset(p, 0xff, NAND_BLOCK);
	if (s10_prof_on) {   // (the emulation thread's own card reads)
		const uint64_t dt = nb_clock() - t0;
		s10_prof.nb_read_ns += dt;
		if (dt > s10_prof.nb_read_max_ns)
			s10_prof.nb_read_max_ns = dt;
	}
}
// a slot read ahead: its bytes in place
static void nb_settle(unsigned s)
{
	if (s_nb_slot[s].req < 0)
		return;
	const int id = s_nb_slot[s].req;
	if (s10_prof_on) {   // (done by the worker: a hit; not started: read here; being read: waited for)
		if (rbx_io_ready(id))
			s10_prof.nb_hit++;
		else if (rbx_io_queued(id))
			s10_prof.nb_taken++;
		else
			s10_prof.nb_late++;
	}
	const uint64_t t0 = s10_prof_on ? nb_clock() : 0;
	const int rc = rbx_io_finish(id);
	if (s10_prof_on) {
		const uint64_t dt = nb_clock() - t0;
		s10_prof.nb_wait_ns += dt;
		if (dt > s10_prof.nb_wait_max_ns)
			s10_prof.nb_wait_max_ns = dt;
	}
	if (rc)
		nb_read(s_nb_slot[s].nand, s_nb_slot[s].blk, s_nb_cache + (size_t)s * NAND_BLOCK);
	s_nb_slot[s].req = -1;
	s_nb_fly--;
}
// a slot for a block: a free one, else the oldest not being read (its block forgotten)
static unsigned nb_victim(void)
{
	unsigned s = s_nb_n;
	for (unsigned k = 0; k < s_nb_n; k++) {
		if (!s_nb_slot[k].use)
			return k;
		if (s_nb_slot[k].req < 0 && (s == s_nb_n || (int32_t)(s_nb_slot[k].use - s_nb_slot[s].use) < 0))
			s = k;
	}
	if (s == s_nb_n) {   // (all being read)
		s = 0;
		nb_settle(0);
	}
	s_nb_map[s_nb_slot[s].nand][s_nb_slot[s].blk] = 0;
	return s;
}

/* (ADR-454) the reads ahead the worker has done given back (their request ids free again): a block read ahead and
   never looked up kept its id to the end of the game before, and once the core's 64 were all held so, no read ahead
   could be queued any more (the emulation thread read every block itself) */
static void nb_reap(void)
{
	for (unsigned s = 0; s < s_nb_n && s_nb_fly; s++)
		if (s_nb_slot[s].req >= 0 && rbx_io_ready(s_nb_slot[s].req)) {
			const int rc = rbx_io_finish(s_nb_slot[s].req);
			s_nb_slot[s].req = -1;
			s_nb_fly--;
			if (rc) {   // (not read: forgotten, read here when looked up)
				s_nb_map[s_nb_slot[s].nand][s_nb_slot[s].blk] = 0;
				s_nb_slot[s].use = 0;
				s_nb_slot[s].nand = -1;
				s_nb_slot[s].fresh = 0;
			}
		}
}

// the window after block blk of NAND i: the blocks in it neither cached nor kept queued on the io worker
static void nb_window(int i, uint32_t blk)
{
	const uint32_t nblk = s_nand_pages[i] >> 5;
	char t[8];
	t[0] = 0;
	if (s_nb_fly >= NB_FLY_REAP)
		nb_reap();
	for (uint32_t k = blk + 1; k <= blk + s_nb_ahead && k < nblk && rbx_io_on(); k++) {
		if (s_nb_map[i][k] || s_nb_own[i][k])
			continue;
		const unsigned a = nb_victim();
		if (!t[0])
			snprintf(t, sizeof(t), "nand%d", i);
		const int id = rbx_io_submit(t, k * NAND_BLOCK, s_nb_cache + (size_t)a * NAND_BLOCK, NAND_BLOCK);
		if (id < 0) {   // (the slot left free)
			s_nb_slot[a].use = 0;
			s_nb_slot[a].nand = -1;
			break;
		}
		s_nb_fly++;
		s_nb_slot[a].req = id;
		s_nb_slot[a].fresh = 1;
		if (s10_prof_on)
			s10_prof.nb_ahead++;
		s_nb_slot[a].nand = (int16_t)i;
		s_nb_slot[a].blk = (uint16_t)k;
		s_nb_slot[a].use = ++s_nb_use;
		s_nb_map[i][k] = (uint16_t)(a + 1);
	}
}

static void nb_release(void)
{
	for (unsigned s = 0; s < s_nb_n && s_nb_cache && s_nb_slot; s++)   // (the worker done with the cache before it is freed)
		if (s_nb_slot[s].req >= 0) {
			rbx_io_drop(s_nb_slot[s].req);
			s_nb_slot[s].req = -1;
		}
	s_nb_fly = 0;
	for (int i = 0; i < 16; i++) {
		if (s_nb_own[i])
			for (int k = 0; k < NB_BLOCKS; k++)
				free(s_nb_own[i][k]);
		free(s_nb_own[i]);
		free(s_nb_map[i]);
		s_nb_own[i] = NULL;
		s_nb_map[i] = NULL;
	}
	free(s_nb_cache);
	s_nb_cache = NULL;
	free(s_nb_slot);
	s_nb_slot = NULL;
	s_nb_li = -1;
}

static int nb_prepare(void)
{
	int any = 0;
	const char *e = getenv("RBX_S10_NCACHE");
	const int fixed = e && atoi(e) >= 8;
	s_nb_n = fixed ? (atoi(e) < NB_SLOTS_MAX ? (unsigned)atoi(e) : NB_SLOTS_MAX) : NB_SLOTS;
	e = getenv("RBX_S10_AHEAD");
	s_nb_ahead = e ? (atoi(e) > 0 ? (atoi(e) < 16 ? (unsigned)atoi(e) : 16) : 0) : NB_AHEAD;
	for (int i = 0; i < 16; i++)
		if (s_cfg.nand_file[i]) {
			any = 1;
			s_nb_map[i] = (uint16_t *)calloc(NB_BLOCKS, sizeof(uint16_t));
			s_nb_own[i] = (uint8_t **)calloc(NB_BLOCKS, sizeof(uint8_t *));
			if (!s_nb_map[i] || !s_nb_own[i])
				return -1;
		}
	if (!any)
		return 0;
	if (!fixed) {   // (the big cache when the heap still has NB_HEADROOM beside it: the frontend's and the next game's)
		uint8_t *big = (uint8_t *)malloc((size_t)NB_SLOTS_BIG * NAND_BLOCK);
		void *room = big ? malloc(NB_HEADROOM) : NULL;
		free(room);
		if (big && room) {
			s_nb_n = NB_SLOTS_BIG;
			s_nb_cache = big;
		} else
			free(big);
	}
	if (!(s_nb_slot = (nb_slot_t *)calloc(s_nb_n, sizeof(nb_slot_t))) ||
	    (!s_nb_cache && !(s_nb_cache = (uint8_t *)malloc((size_t)s_nb_n * NAND_BLOCK))))
		return -1;
	for (int i = 0; i < 16; i++)
		s_nb_prev[i] = -2;
	s_nb_fly = 0;
	for (unsigned s = 0; s < s_nb_n; s++) {
		s_nb_slot[s].nand = -1;
		s_nb_slot[s].req = -1;
	}
	s_nb_use = 0;
	s_nb_li = -1;
	s_nb_miss = 0;
	return 0;
}

int s10_nb_conf(unsigned *slots, unsigned *ahead)
{
	*slots = s_nb_n;
	*ahead = s_nb_ahead;
	return s_nb_cache != NULL;
}

#ifndef VITA
// (RBX_S10_NBTRACE=2: a line "nbp VBLANK nand page d|c" each time another page of a file NAND is read)
static void nbt_page(int i, uint32_t page)
{
	static int li = -1;
	static uint32_t lp;
	if (s_nbt < 0)
		s_nbt = getenv("RBX_S10_NBTRACE") ? atoi(getenv("RBX_S10_NBTRACE")) : 0;
	if (s_nbt != 2 || s_cfg.nands[i] || (i == li && page == lp))
		return;
	li = i;
	lp = page;
	fprintf(stderr, "nbp %u %d %u %c\n", s_nbt_vb, i, page, s_nbt_dma ? 'd' : 'c');
}
#else
#define nbt_page(i, page) ((void)0)
#endif

// the bytes of block blk (< s_nand_pages[i] / 32) of NAND i: its region's, its written copy or the cache's
static uint8_t *nand_blk(int i, uint32_t blk)
{
	if (s_cfg.nands[i])
		return s_cfg.nands[i] + (size_t)blk * NAND_BLOCK;
	if (i == s_nb_li && blk == s_nb_lb)
		return s_nb_lp;
#ifndef VITA
	if (s_nbt < 0)
		s_nbt = getenv("RBX_S10_NBTRACE") ? atoi(getenv("RBX_S10_NBTRACE")) : 0;
	if (s_nbt == 1) {   // (the block looked up and where its bytes are: own copy, cached, read ahead (done / queued /
		                // being read), not cached)
		const unsigned s = s_nb_map[i][blk];
		const char *st = s_nb_own[i][blk] ? "own" : !s ? "miss" : s_nb_slot[s - 1].req < 0 ? "hit" :
		                 rbx_io_ready(s_nb_slot[s - 1].req) ? "adone" : rbx_io_queued(s_nb_slot[s - 1].req) ? "aqueued" : "areading";
		fprintf(stderr, "nbt %u %d %u %c %s\n", s_nbt_vb, i, blk, s_nbt_dma ? 'd' : 'c', st);
	}
#endif
	uint8_t *p = s_nb_own[i][blk];
	if (!p) {
		unsigned s = s_nb_map[i][blk];
		int ahead;   // (the window moved on: not cached, a block read ahead first used, or the stream's next block)
		if (s) {
			s--;
			ahead = s_nb_slot[s].fresh || (int32_t)blk == s_nb_prev[i] + 1;
			if (s10_prof_on) {
				if (!s_nb_slot[s].fresh)
					s10_prof.nb_look_hit++;
				else {
					s10_prof.nb_look_ahead++;
					if (s_nb_slot[s].req < 0)   // (done and given back already: nb_settle does not count it)
						s10_prof.nb_hit++;
				}
			}
			s_nb_slot[s].fresh = 0;
			nb_settle(s);
		} else {
			s = nb_victim();
			nb_read(i, blk, s_nb_cache + (size_t)s * NAND_BLOCK);
			s_nb_slot[s].nand = (int16_t)i;
			s_nb_slot[s].blk = (uint16_t)blk;
			s_nb_slot[s].fresh = 0;
			s_nb_map[i][blk] = (uint16_t)(s + 1);
			s_nb_miss++;
			if (s10_prof_on)
				s10_prof.nb_reads++;
			ahead = 1;
		}
		s_nb_slot[s].use = ++s_nb_use;   // (kept from the reads ahead's victims)
		if (ahead)
			nb_window(i, blk);
		p = s_nb_cache + (size_t)s * NAND_BLOCK;
	}
	s_nb_prev[i] = (int32_t)blk;
	s_nb_li = i;
	s_nb_lb = blk;
	s_nb_lp = p;
	return p;
}

// the same to be written: a file NAND's block copied out and kept (NULL: no memory, the write dropped)
static uint8_t *nand_blk_w(int i, uint32_t blk)
{
	if (s_cfg.nands[i] || s_nb_own[i][blk])
		return nand_blk(i, blk);
	uint8_t *p = (uint8_t *)malloc(NAND_BLOCK);
	if (!p)
		return NULL;
	memcpy(p, nand_blk(i, blk), NAND_BLOCK);
	s_nb_own[i][blk] = p;
	s_nb_li = -1;
	return p;
}
// (a NAND with bytes: its region or its file)
static int nand_has(int i) { return s_cfg.nands[i] || s_cfg.nand_file[i]; }

// ---- profile counters (RBX_S10_PROF) ----
s10_prof_t s10_prof;
int s10_prof_on;
#ifdef VITA
extern uint64_t sceKernelGetProcessTimeWide(void);
uint64_t s10_prof_ns(void) { return sceKernelGetProcessTimeWide() * 1000u; }
#else
#include <time.h>
uint64_t s10_prof_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}
#endif
#define PROF(x) do { if (s10_prof_on) { x; } } while (0)

// the bit order as two byte tables (ADR-417: the same as the loop below; s_unscr_on 0 with RBX_S10_NOTAB)
static uint16_t s_unscr[2][256];
static int s_unscr_on;
static uint16_t s_unscr_b[2][256];   // (the NAND's byte order and the 0xaaaa mask folded in: [0] its first byte, [1] the second)
static uint16_t unscramble_loop(uint16_t v)
{
	uint16_t r = 0;
	for (int i = 0; i < 16; i++)
		r = (uint16_t)((r << 1) | ((v >> s_m->swap[i]) & 1));
	return r;
}
static uint16_t unscramble(uint16_t v)
{
	if (s_unscr_on)
		return (uint16_t)(s_unscr[0][v & 0xff] | s_unscr[1][v >> 8]);
	uint16_t r = 0;
	for (int i = 0; i < 16; i++)
		r = (uint16_t)((r << 1) | ((v >> s_m->swap[i]) & 1));
	return r;
}

static void raise_irq10(void) { psxHu32ref(0x1070) |= SWAPu32(0x400); }

// ---- the I2C bus (MAME i2c_update: nothing answers but the acknowledges) ----
static void i2c_update(void)
{
	uint16_t clock = b->i2c_dev_clock & b->i2c_host_clock & 1;
	uint16_t data = b->i2c_dev_data & b->i2c_host_data & 1;
	if (b->i2c_prev_data == data && b->i2c_prev_clock == clock)
		return;
	switch (b->i2cp_mode) {
	case I2CP_IDLE:
		if (clock && !data) {
			b->i2c_byte = 0;
			b->i2c_bit = 7;
			b->i2cp_mode = I2CP_RECIEVE_BYTE;
		}
		break;
	case I2CP_RECIEVE_BYTE:
		if (clock && data && !b->i2c_prev_data)
			b->i2cp_mode = I2CP_IDLE;
		else if (clock && !b->i2c_prev_clock) {
			b->i2c_byte |= (uint8_t)(data << b->i2c_bit);
			b->i2c_bit--;
			if (b->i2c_bit < 0) {
				b->i2cp_mode = I2CP_RECIEVE_ACK_1;
				b->i2c_dev_data = 0;
				data = 0;
			}
		}
		break;
	case I2CP_RECIEVE_ACK_1:
		if (clock && !b->i2c_prev_clock)
			b->i2cp_mode = I2CP_RECIEVE_ACK_0;
		break;
	case I2CP_RECIEVE_ACK_0:
		if (!clock && b->i2c_prev_clock) {
			b->i2c_dev_data = 1;
			data = b->i2c_host_data & 1;
			b->i2c_byte = 0;
			b->i2c_bit = 7;
			b->i2cp_mode = I2CP_RECIEVE_BYTE;
		}
		break;
	}
	b->i2c_prev_data = data;
	b->i2c_prev_clock = clock;
}

// MAME exio_ident_r: the I/O board's code, its bits MSB first as bit pairs, 3 after 0x20 bytes. EXIO 0x30 (with its
// TMP95C061), EXIO(G) 0x32 (no CPU: MAME's namcos10_exio_base_device), none 0xff. Point Blank 3 / Gunbalina came on
// the EXIO(G) (MAME's notes: "TMP95C061 and RAM not populated") but MAME gives them the EXIO: told 0x30 they upload a
// program, start the CPU and wait for it; told 0x32 they skip it and read the guns from the CPLD (as MAME's from frame 0)
static uint8_t s_exio_ident;
static uint16_t exio_ident_r(void)
{
	const uint8_t resp = s_exio_ident;
	const uint16_t res = b->exio_ident_byte >= 0x20 ? 3 : (((resp >> b->exio_ident_bit) & 1) ? 3 : 0);
	if (--b->exio_ident_bit == -1) {
		b->exio_ident_bit = 7;
		b->exio_ident_byte++;
	}
	return res;
}

// ---- the EXIO at 0x1fe00000 (MAME namcos10_map_exio_inner, namcos10_exio_device) ----
// Its TMP95C061 (cpu/tlcs900) runs the program the game uploads into the shared RAM (GAHAHA: the analog sticks on
// AN0 / AN1, the channel picked by port 7); it is halted until the game sets the control register's bit 0 and runs
// in step with the PS1's clock (synced at every EXIO access and VBLANK). The light gun games' EXIO(G) has none
// (ptblank3, gunbalina: the guns and inputs are the CPLD's).
#define EXIO_CLOCK 22118400u   // MAME XTAL(22'118'400)
static tlcs900 *s_mcu;
// the idle mode (ADR-424; RBX_EXIO_IDLE=n, the Vita's default 8, elsewhere off): the PS1 talks to the MCU through the
// shared RAM, but after the upload it hardly writes (a command now and then) while the MCU's main loop runs on and
// on (the A/D of the sticks, the inputs, a heartbeat counter, the five slots polled). With no PS1 write to the EXIO in
// EXIO_BUSY_FRAMES frames the MCU runs at the clock / n (a slower MCU: its loop counts change, the hashes too); any
// write brings the full clock back
#define EXIO_BUSY_FRAMES 2
static int s_exio_idle;

void s10_set_gun(int i, uint16_t v)
{
	if (i >= 0 && i < 4)
		s_gun[i] = v;
}

// MAME namcos10_exio_device::map
static uint8_t mcu_read8(void *user, uint32_t a)
{
	(void)user;
	if (a >= 0x100u && a < 0x3000u)
		return b->exio_wram[a - 0x100u];
	const uint32_t m = a & 0x7fffu;   // (mirror 0xff8000)
	if (m >= 0x3000u) {
		const uint16_t w = b->exio_ram[(m - 0x3000u) >> 1];
		return (uint8_t)((m & 1) ? w >> 8 : w);
	}
	return 0;
}

static void mcu_write8(void *user, uint32_t a, uint8_t v)
{
	(void)user;
	if (a >= 0x100u && a < 0x3000u) {
		b->exio_wram[a - 0x100u] = v;
		return;
	}
	const uint32_t m = a & 0x7fffu;
	if (m >= 0x3000u) {
		uint16_t *p = &b->exio_ram[(m - 0x3000u) >> 1];
		*p = (m & 1) ? (uint16_t)((*p & 0x00ff) | (v << 8)) : (uint16_t)((*p & 0xff00) | v);
	}
}

static uint8_t mcu_port_r(void *user, int port) { (void)user; (void)port; return 0; }   // (MAME port_read: 0)

static void mcu_port_w(void *user, int port, uint8_t v)
{
	(void)user;
	if (port == TMP95C061_PORT_8)
		b->exio_active |= v != 0;   // (MAME's HACK: the CPU is alive)
	else if (port == TMP95C061_PORT_7)
		b->exio_analog_idx = v;     // (the analog value the program wants on AN0 / AN1)
}

static uint16_t mcu_an_r(void *user, int ch)
{
	(void)user;
	if (ch > 1)
		return 0;
	const int p = s_cfg.port_exio_an[(b->exio_analog_idx & 3) * 2 + ch];
	return p >= 0 ? (uint16_t)rbx_port_read(p) : 0;
}

// the TMP95C061 (the EXIO's or MEM(P3)'s) up to the PS1's time
static uint32_t s_mcu_clock;
#ifndef VITA
static uint32_t *s_pch;   // (RBX_S10_MP3=4: the PCs at 0xff0000-0xffffff counted, the rest in the last)
#endif
// (MEM(P3)) the PS1's writes to the TMP95C061's RAM held back: a copy loop writes there word by word and each write
// synced the TMP95C061 for a few clocks. A write is kept with its place in the clocks owed (the TMP95C061 sees it
// from an instruction starting at or after that place) and the TMP95C061 catches up in one run at the next sync. In
// that run the held words are reached only through the callbacks, which put in the writes due at the instruction's
// place first (pw_at); the native routines that read the RAM directly step aside unless they cannot reach them
#define PW_MAX 8192
static int32_t *s_pw_e;               // (each write's place: the clocks owed just after it)
static uint16_t *s_pw_v;
static uint32_t s_pw_n, s_pw_head;    // (writes held, of them put in)
static uint32_t s_pw_lo;              // (the RAM offset of the first: the writes are the words s_pw_lo + 2 * i)
static int32_t s_pw_run;              // (the run's clocks while writes are held, else 0)
static int s_pw_off;                  // (RBX_S10_NOHOLD: never)
static int s_pw_touch;                // (an access of the run met the held words: no idle pass counted from it)
static int s_nand_run = 1;            // (the NAND DMA a page's run at a time; RBX_S10_NONANDRUN: a word at a time)
static int pw_run(void);
static void exio_run_owed(void);

// the clocks owed to the TMP95C061 up to the PS1's time (0: not running, nothing owed)
static int exio_owe(void)
{
	const uint32_t now = psxRegs.cycle, d = now - b->exio_last;
	b->exio_last = now;
	const uint64_t t = (uint64_t)d * s_mcu_clock + b->exio_frac;
	uint32_t cyc;
	if (!(t >> 32)) {   // (the usual short step: a 32-bit division by the constant, a multiply on ARM, not __aeabi_uldivmod)
		const uint32_t t32 = (uint32_t)t;
		cyc = t32 / PSXCLK;
		b->exio_frac = t32 - cyc * PSXCLK;
	} else {
		cyc = (uint32_t)(t / PSXCLK);
		b->exio_frac = (uint32_t)(t % PSXCLK);
	}
	if (!b->exio_run)
		return 0;
	if (s_exio_idle > 1 && !b->exio_busy) {   // (idle: the clock / s_exio_idle)
		cyc += b->exio_idle_acc;
		b->exio_idle_acc = cyc % (uint32_t)s_exio_idle;
		cyc /= (uint32_t)s_exio_idle;
	}
	b->exio_owed += (int32_t)cyc;
	PROF(s10_prof.mcu_sync++);
	return 1;
}

static void exio_sync(void)
{
	if (!s_mcu || !exio_owe())
		return;
#ifndef VITA
	if (s_pch && !tlcs900_pch && b->exio_owed > 0) {   // (diagnostics: an instruction at a time, the PCs counted)
		while (b->exio_owed > 0) {
			const uint32_t pc = s_mcu->m_pc.d;
			s_pch[(pc >> 16) == 0xff ? pc & 0xffff : 0x10000]++;
			const int n = tlcs900_execute(s_mcu, 1);
			b->exio_owed -= n;
		}
		return;
	}
#endif
	exio_run_owed();
}

static void exio_run_owed(void)
{
	if (b->exio_owed > 0) {
		const uint64_t t0 = s10_prof_on ? s10_prof_ns() : 0;
		const unsigned pa = rbx_prof_enter(S10_PA_MCU);
		const int n = s_pw_n ? pw_run() : tlcs900_execute(s_mcu, b->exio_owed);
		rbx_prof_leave(pa);
		b->exio_owed -= n;
		PROF(s10_prof.mcu_exec++; s10_prof.mcu_cyc += (uint32_t)n; s10_prof.mcu_ns += s10_prof_ns() - t0);
	}
}

// the held writes run through (the TMP95C061 up to the last one's place), as a sync at the last write left things
static void pw_flush(void)
{
	if (s_pw_n)
		exio_run_owed();
}

static uint16_t exio_r16(uint32_t a)
{
	const uint32_t o = a - 0x1fe00000u;
	exio_sync();
	if (o >= 0x06000u && o < 0x10000u) {   // ram_r: a byte a 16-bit word
		const uint32_t w = (o - 0x06000u) >> 1;
		return (uint16_t)((w & 1) ? b->exio_ram[w >> 1] >> 8 : b->exio_ram[w >> 1] & 0xff);
	}
	switch (o & ~3u) {
	case 0x10000u: return b->exio_ctrl;
	case 0x18000u: return b->exio_bus_req == 1 ? 2 : 0;
	case 0x28000u: return b->exio_active ? 0x0101 : 0;
	case 0x50000u: return s_cfg.port_exio_in1 >= 0 ? (uint16_t)(rbx_port_read(s_cfg.port_exio_in1) >> ((o & 2) * 8)) : 0xffff;
	case 0x58000u: return s_cfg.port_exio_in2 >= 0 ? (uint16_t)(rbx_port_read(s_cfg.port_exio_in2) >> ((o & 2) * 8)) : 0xffff;
	case 0x80000u: case 0x88000u: case 0x90000u: case 0x98000u:
	case 0xa0000u: case 0xa8000u: case 0xb0000u: case 0xb8000u: {   // exio_lightgun_io_r<N>
		const int n = (int)((o - 0x80000u) >> 15);
		const uint32_t v = s_gun[n >> 1];
		return (uint16_t)((n & 1) ? (v >> 6) & 0xffff : v & 0x3f);
	}
	}
	return 0;   // (the rest of 0x1fe00000-0x1fffffff: unmapped)
}

static void exio_w16(uint32_t a, uint16_t d)
{
	const uint32_t o = a - 0x1fe00000u;
	exio_sync();
	if (o >= 0x06000u && o < 0x10000u) {   // ram_w
		const uint32_t w = (o - 0x06000u) >> 1;
		uint16_t *p = &b->exio_ram[w >> 1];
		*p = (w & 1) ? (uint16_t)(((d & 0xff) << 8) | (*p & 0xff)) : (uint16_t)((*p & 0xff00) | (d & 0xff));
		b->exio_busy = EXIO_BUSY_FRAMES;
		return;
	}
	switch (o & ~3u) {
	case 0x10000u:   // ctrl_w: bit 0 rising resets the TMP95C061 (and runs it), falling halts it
		if ((d & 1) && !(b->exio_ctrl & 1)) {
			if (s_mcu) {
				tlcs900_reset(s_mcu);
				b->exio_run = 1;
				b->exio_owed = 0;
				b->exio_busy = EXIO_BUSY_FRAMES;
			}
		} else if (!(d & 1) && (b->exio_ctrl & 1))
			b->exio_run = 0;
		b->exio_ctrl = d;
		return;
	case 0x18000u:
		b->exio_bus_req = d;
		return;
	}
}

// ---- MEM(P3) (MAME namcos10_memp3_state): MEM(N) with a TMP95C061 and its 8 MB RAM (the PS1 sees it through a
// 128 KB window at 0x1f320000, banked by 0x1f30000c), the LC82310 MP3 decoder the TMP95C061 feeds ----
// The PS1 uploads the TMP95C061's program into the RAM and starts it (0x1f300000 = 1: reset, run); its commands go
// through the RAM and INT5 (0x1f300006, the TMP95C061 acknowledges at 0x100008). The TMP95C061 streams the MP3 data
// to the decoder a byte at a time (0x100030) while the decoder asks for more (port B) and sends the decoder its
// commands (port 7: chip select, clock, data; the volumes) bit by bit.
#define P3_CLOCK 50745600u     // MAME XTAL(101'491'200) / 2
#define P3_RAM 0x800000u       // the TMP95C061's 0x800000-0xffffff
typedef struct {               // (saved: with the RAM, the block after the TMP95C061's)
	uint16_t ram_bank;
	uint16_t unk_val, unk2_val, unk3_val;
	uint8_t subcomm_busy, port7, porta, stream_available, received_byte;
} S10P3;
static S10P3 *s_p3;
static uint8_t *s_p3_ram;      // little-endian bytes (its 16-bit words as MAME's mcu_ram share)
static lc82310_t *s_mp3;
static uint16_t s_p3_an[4];    // P3_ANALOG1..4 (the frontend's: not in the states)
static int s_p3_dipsw = -1;

void s10_set_p3_analog(int i, uint16_t v)
{
	if (i >= 0 && i < 4)
		s_p3_an[i] = v;
}

// MAME namcos10_memp3_state::mcu_map's registers (16 bits: a byte access is the word's lane)
static uint16_t p3_reg_r(uint32_t o)
{
	switch (o) {
	case 0x00: return s_p3->unk_val;
	case 0x02: return s_p3_dipsw >= 0 ? (uint16_t)rbx_port_read(s_p3_dipsw) : 0xffff;
	case 0x04: return s_p3->unk2_val;
	case 0x0e: return 1;   // decode_pld_ver_r
	case 0x10: return s_p3->unk3_val;
	case 0x32: return s_p3->stream_available;
	}
	if (o >= 0x1e && o < 0x30)   // dram_pld_ver_r, nand_pld_ver_r
		return 1;
	return 0;
}

static void p3_reg_w(uint32_t o, uint16_t d)
{
	switch (o) {
	case 0x00: s_p3->unk_val = d; break;
	case 0x04: s_p3->unk2_val = d; break;
	case 0x08:   // subcomm_ack_w
		s_p3->subcomm_busy = 0;
		tlcs900_set_input(s_mcu, TLCS900_INT5, 0);
		break;
	case 0x10: s_p3->unk3_val = d; break;
	case 0x30:   // mp3_data_w
		lc82310_dimpg_w(s_mp3, (uint8_t)d);
		s_p3->received_byte = 1;
		break;
	case 0x32: {   // mp3_stream_status_w: set to 0 and then 1 every time a new MP3 stream is started
		const uint8_t is_available = d & 1;
		if (s_p3->stream_available && !is_available)
			lc82310_reset_playback(s_mp3);
		s_p3->stream_available = is_available;
		break;
	}
	}
}

// (the held writes) those due by the place `at` of the run (its clocks spent) put in
static void pw_apply(int32_t at)
{
	while (s_pw_head < s_pw_n && s_pw_e[s_pw_head] <= at) {
		uint8_t *p = s_p3_ram + s_pw_lo + 2 * s_pw_head;
		p[0] = (uint8_t)s_pw_v[s_pw_head];
		p[1] = (uint8_t)(s_pw_v[s_pw_head] >> 8);
		s_pw_head++;
	}
}
// whether RAM bytes [a, a + len) (the TMP95C061's addresses) meet the held words
static inline int pw_meets(uint32_t a, uint32_t len)
{
	const uint32_t o = (a & 0xffffffu) - 0x800000u;
	return o < P3_RAM && o < s_pw_lo + 2 * s_pw_n && o + len > s_pw_lo;
}
// an access of the run at a (len bytes): the writes due by the current instruction's place first
static inline void pw_at(uint32_t a, uint32_t len)
{
	if (s_pw_run && pw_meets(a, len)) {
		s_pw_touch = 1;
		pw_apply(s_pw_run - s_mcu->m_icount);
	}
}

// the TMP95C061's catch-up with writes held: the RAM windows around the held words, the writes put in as the run
// reaches them, the rest at its end
static int pw_run(void)
{
	tlcs900 *c = s_mcu;
	uint8_t *const w0 = c->win0, *const w1 = c->win1;
	const uint32_t w0lo = c->win0_lo, w0sz = c->win0_size, w1m = c->win1_mask, w1lo = c->win1_lo, w1sz = c->win1_size;
	const uint32_t lo = s_pw_lo, hi = s_pw_lo + 2 * s_pw_n;
	if (w0) {
		c->win0 = s_p3_ram + hi;
		c->win0_lo = 0x800000u + hi;
		c->win0_size = P3_RAM - hi;
		c->win1 = s_p3_ram;
		c->win1_mask = 0xffffffu;
		c->win1_lo = 0x800000u;
		c->win1_size = lo;
	}
	s_pw_run = b->exio_owed;
	const int n = tlcs900_execute(c, s_pw_run);
	s_pw_run = 0;
	pw_apply(INT32_MAX);
	s_pw_n = s_pw_head = 0;
	c->win0 = w0;
	c->win0_lo = w0lo;
	c->win0_size = w0sz;
	c->win1 = w1;
	c->win1_mask = w1m;
	c->win1_lo = w1lo;
	c->win1_size = w1sz;
	return n;
}

// a PS1 write to the RAM (offset o): held when the TMP95C061 owes clocks for it, else as a sync then the write
static void p3_ram_w(uint32_t o, uint16_t d)
{
	PROF(s10_prof.p3_w++);
	if (s_pw_e && b->exio_run) {
#ifndef VITA
		if (!s_pch)
#endif
		{
			if (s_pw_n && (o != s_pw_lo + 2 * s_pw_n || s_pw_n == PW_MAX))
				exio_run_owed();   // (not the next word: the ones held run through first)
			exio_owe();
			if (b->exio_owed > 0) {
				if (!s_pw_n)
					s_pw_lo = o;
				s_pw_e[s_pw_n] = b->exio_owed;
				s_pw_v[s_pw_n++] = d;
				PROF(s10_prof.p3_held++);
				return;
			}
			s_p3_ram[o] = (uint8_t)d;   // (nothing owed: no run, as the sync's)
			s_p3_ram[o + 1] = (uint8_t)(d >> 8);
			return;
		}
	}
	exio_sync();
	s_p3_ram[o] = (uint8_t)d;
	s_p3_ram[o + 1] = (uint8_t)(d >> 8);
}

static uint8_t p3_read8(void *user, uint32_t a)
{
	(void)user;
	PROF(s10_prof.p3_cb++);
	pw_at(a, 1);
	if (a >= 0x800000u)
		return s_p3_ram[a - 0x800000u];
	if (a >= 0x100000u && a < 0x100034u) {
		const uint16_t w = p3_reg_r((a - 0x100000u) & ~1u);
		return (uint8_t)((a & 1) ? w >> 8 : w);
	}
	return 0;
}

static uint16_t p3_read16(void *user, uint32_t a)
{
	(void)user;
	PROF(s10_prof.p3_cb++);
	pw_at(a, 2);
	if (a >= 0x800000u) {
		const uint8_t *p = s_p3_ram + (a - 0x800000u);
		return (uint16_t)(p[0] | (p[1] << 8));
	}
	if (a >= 0x100000u && a < 0x100034u)
		return p3_reg_r(a - 0x100000u);
	return 0;
}

static void p3_write8(void *user, uint32_t a, uint8_t v)
{
	(void)user;
	PROF(s10_prof.p3_cb++);
	pw_at(a, 1);
	if (a >= 0x800000u)
		s_p3_ram[a - 0x800000u] = v;
	else if (a >= 0x100000u && a < 0x100034u)   // (the other lane 0, as MAME's handlers without a mask)
		p3_reg_w((a - 0x100000u) & ~1u, (uint16_t)((a & 1) ? v << 8 : v));
}

static void p3_write16(void *user, uint32_t a, uint16_t v)
{
	(void)user;
	PROF(s10_prof.p3_cb++);
	pw_at(a, 2);
	if (a >= 0x800000u) {
		uint8_t *p = s_p3_ram + (a - 0x800000u);
		p[0] = (uint8_t)v;
		p[1] = (uint8_t)(v >> 8);
	} else if (a >= 0x100000u && a < 0x100034u)
		p3_reg_w(a - 0x100000u, v);
}

static uint8_t p3_port_r(void *user, int port)
{
	(void)user;
	if (port == TMP95C061_PORT_7)
		return (uint8_t)((s_p3->port7 & ~1) | lc82310_doctl_r(s_mp3));
	if (port == TMP95C061_PORT_A)
		return s_p3->porta;
	if (port == TMP95C061_PORT_B) {
		const uint8_t r = (uint8_t)(!s_p3->received_byte && lc82310_demand_r(s_mp3));
		s_p3->received_byte = 0;
		return r;
	}
	return 0;
}

static void p3_port_w(void *user, int port, uint8_t v)
{
	(void)user;
	if (port == TMP95C061_PORT_7) {
		lc82310_zcsctl_w(s_mp3, (v >> 3) & 1);
		lc82310_dictl_w(s_mp3, (v >> 1) & 1);
		lc82310_ckctl_w(s_mp3, (v >> 2) & 1);
		s_p3->port7 = v;
	} else if (port == TMP95C061_PORT_A)
		s_p3->porta = v;   // (bit 2 toggled after an MP3 byte, bit 3 low while writing)
}

static uint16_t p3_an_r(void *user, int ch)
{
	(void)user;
	return ch >= 0 && ch < 4 ? s_p3_an[ch] : 0;
}

// The firmware's LC82310 command routine run natively (ADR-433; the same results). The firmware sends the decoder a
// volume command pair after every MP3 byte (and other commands now and then), each a call of this routine: a byte
// out and a byte in bit by bit through port 7 (chip select bit 3, clock bit 2, data bit 1; the decoder's output bit
// in bit 0), C = (XSP+4) the command, (XSP+6) the parameter, the byte read into L. It is about nine tenths of the
// TMP95C061's instructions. Here each instruction is done as the interpreter's (the same port 7 reads and writes
// through the CPU's internal registers, the registers and flags, its clocks) with each one's end through
// tlcs900_hle_*: the A/D, timers and interrupt checks at the same instructions (a check due, the run's clocks
// used up: stopped there, the interpreter goes on; it comes back at the next instruction in the routine). The
// prefetch queue is left as the instructions' fetches leave it. The routine is found by its bytes when the PS1
// starts the CPU (or a state is loaded); s_lc_pc 0: not found, the interpreter.
static const uint8_t s_lc_code[] = {
	0x8f, 0x04, 0x23, 0xc0, 0x13, 0x25, 0xcd, 0x30, 0x03, 0xf0, 0x13, 0x45, 0xdc, 0xa8, 0xc0, 0x13,
	0x25, 0xcd, 0x30, 0x02, 0xcb, 0x33, 0x00, 0x66, 0x05, 0xcd, 0x31, 0x01, 0x68, 0x03, 0xcd, 0x30,
	0x01, 0xf0, 0x13, 0x45, 0xcd, 0x31, 0x02, 0xcb, 0xef, 0x01, 0xf0, 0x13, 0x45, 0xdc, 0x61, 0xdc,
	0xcf, 0x08, 0x00, 0x61, 0xd9, 0xdc, 0xa8, 0x8f, 0x06, 0x23, 0xc0, 0x13, 0x25, 0xcd, 0x30, 0x02,
	0xcb, 0x33, 0x00, 0x66, 0x05, 0xcd, 0x31, 0x01, 0x68, 0x03, 0xcd, 0x30, 0x01, 0xf0, 0x13, 0x45,
	0xcf, 0xef, 0x01, 0xc0, 0x13, 0x25, 0xcd, 0x89, 0xc9, 0xcc, 0x01, 0xc9, 0xee, 0x07, 0xc9, 0xe7,
	0xcd, 0x31, 0x02, 0xcb, 0xef, 0x01, 0xf0, 0x13, 0x45, 0xdc, 0x61, 0xdc, 0xcf, 0x08, 0x00, 0x61,
	0xc9, 0xc0, 0x13, 0x25, 0xcd, 0x31, 0x03, 0xf0, 0x13, 0x45, 0x0e,
};
// squizchs' (the parameter a word in BC: ld BC,(XSP+6), ld A,C / bit 0,A, srl 1,BC)
static const uint8_t s_lc_code1[] = {
	0x8f, 0x04, 0x23, 0xc0, 0x13, 0x25, 0xcd, 0x30, 0x03, 0xf0, 0x13, 0x45, 0xdc, 0xa8, 0xc0, 0x13,
	0x25, 0xcd, 0x30, 0x02, 0xcb, 0x33, 0x00, 0x66, 0x05, 0xcd, 0x31, 0x01, 0x68, 0x03, 0xcd, 0x30,
	0x01, 0xf0, 0x13, 0x45, 0xcd, 0x31, 0x02, 0xcb, 0xef, 0x01, 0xf0, 0x13, 0x45, 0xdc, 0x61, 0xdc,
	0xcf, 0x08, 0x00, 0x61, 0xd9, 0xdc, 0xa8, 0x9f, 0x06, 0x21, 0xc0, 0x13, 0x25, 0xcd, 0x30, 0x02,
	0xcb, 0x89, 0xc9, 0x33, 0x00, 0x66, 0x05, 0xcd, 0x31, 0x01, 0x68, 0x03, 0xcd, 0x30, 0x01, 0xf0,
	0x13, 0x45, 0xcf, 0xef, 0x01, 0xc0, 0x13, 0x25, 0xcd, 0x89, 0xc9, 0xcc, 0x01, 0xc9, 0xee, 0x07,
	0xc9, 0xe7, 0xcd, 0x31, 0x02, 0xd9, 0xef, 0x01, 0xf0, 0x13, 0x45, 0xdc, 0x61, 0xdc, 0xcf, 0x08,
	0x00, 0x61, 0xc7, 0xc0, 0x13, 0x25, 0xcd, 0x31, 0x03, 0xf0, 0x13, 0x45, 0x0e,
};
// the instructions: at each start the case in lc_hle (the first variant's offset doing the same, 0x100 + the offset
// for the second's own; 0xffff: not a start), filled by lc_keys
typedef struct {
	const uint8_t *code;
	uint32_t len;
	uint16_t key[0x80];
} LcVar;
static LcVar s_lc_var[2] = {{s_lc_code, sizeof(s_lc_code), {0}}, {s_lc_code1, sizeof(s_lc_code1), {0}}};
static void lc_keys(void)
{
	static const uint8_t k0[] = {0x00, 0x03, 0x06, 0x09, 0x0c, 0x0e, 0x11, 0x14, 0x17, 0x19, 0x1c, 0x1e, 0x21, 0x24,
	                             0x27, 0x2a, 0x2d, 0x2f, 0x33, 0x35, 0x37, 0x3a, 0x3d, 0x40, 0x43, 0x45, 0x48, 0x4a,
	                             0x4d, 0x50, 0x53, 0x56, 0x58, 0x5b, 0x5e, 0x60, 0x63, 0x66, 0x69, 0x6b, 0x6f, 0x71,
	                             0x74, 0x77, 0x7a};
	// (the second: its offsets from 0x37 and their cases)
	static const uint16_t k1[][2] = {{0x37, 0x137}, {0x3a, 0x3a}, {0x3d, 0x3d}, {0x40, 0x140}, {0x42, 0x142},
	                                 {0x45, 0x43}, {0x47, 0x45}, {0x4a, 0x48}, {0x4c, 0x4a}, {0x4f, 0x4d},
	                                 {0x52, 0x50}, {0x55, 0x53}, {0x58, 0x56}, {0x5a, 0x58}, {0x5d, 0x5b},
	                                 {0x60, 0x5e}, {0x62, 0x60}, {0x65, 0x165}, {0x68, 0x66}, {0x6b, 0x69},
	                                 {0x6d, 0x6b}, {0x71, 0x6f}, {0x73, 0x71}, {0x76, 0x74}, {0x79, 0x77},
	                                 {0x7c, 0x7a}};
	for (int v = 0; v < 2; v++)
		for (int i = 0; i < 0x80; i++)
			s_lc_var[v].key[i] = 0xffff;
	for (size_t i = 0; i < sizeof(k0); i++) {
		s_lc_var[0].key[k0[i]] = k0[i];
		if (k0[i] < 0x37)
			s_lc_var[1].key[k0[i]] = k0[i];
	}
	for (size_t i = 0; i < sizeof(k1) / sizeof(k1[0]); i++)
		s_lc_var[1].key[k1[i][0]] = k1[i][1];
}
static uint32_t s_lc_pc;
static int s_lc_v;      // (the variant found)
static int s_lc_off;    // (RBX_S10_NOHLE: never)
// (ADR-437, measuring) RBX_S10_NOIDLE: no idle passes counted; RBX_S10_NOWHOLE: the routine step by step only;
// RBX_S10_NOMP3: the MP3 decoder not run (silent, and the stream then goes otherwise: timings only)
static int s_lc_noidle, s_lc_nowhole, s_mp3_off;
static int s_lc_need;   // (MEM(P3) attached, not yet looked for)
static void fd_find(uint32_t head);
static void fq_find(uint32_t head);
static uint32_t s_fd_at[12];   // (the feed loop's blocks, below; [0] the head, 0: not found)
static uint32_t s_fq_at[8];    // (squizchs's; [4] its volume routine)
static int s_fd_tail_v;

static void lc_find(void)
{
	s_lc_pc = 0;
	s_lc_need = 0;
	if (s_lc_var[0].key[1] != 0xffff)
		lc_keys();   // (constant: once)
	for (int v = 0; v < 2 && !s_lc_off && !s_lc_pc; v++) {
		const LcVar *lc = &s_lc_var[v];
		const uint8_t *p = s_p3_ram, *e = s_p3_ram + P3_RAM - lc->len;
		while (p < e && (p = (const uint8_t *)memchr(p, lc->code[0], (size_t)(e - p))) != NULL) {
			if (!memcmp(p, lc->code, lc->len)) {
				s_lc_pc = 0x800000u + (uint32_t)(p - s_p3_ram);
				s_lc_v = v;
				break;
			}
			p++;
		}
	}
	// the main loop's head (tlcs900 idle_pc: any head gives the same results, this one passes most often doing
	// nothing): ld A,(state); extz WA; cp WA,0; jrl Z,..; cp WA,1; jrl Z,..
	uint32_t idle = 0;
	if (!s_lc_off) {
		static const uint8_t sig[] = {0xc2, 0, 0, 0xff, 0x21, 0xd8, 0x12, 0xd8, 0xd8, 0x76, 0, 0, 0xd8, 0xd9, 0x76};
		const uint8_t *p = s_p3_ram, *e = s_p3_ram + P3_RAM - sizeof(sig);
		while (!idle && p < e && (p = (const uint8_t *)memchr(p, sig[0], (size_t)(e - p))) != NULL) {
			size_t i = 1;
			while (i < sizeof(sig) && (sig[i] == 0 || p[i] == sig[i]))
				i++;
			if (i == sizeof(sig))
				idle = 0x800000u + (uint32_t)(p - s_p3_ram);
			p++;
		}
	}
	fd_find(idle);   // (the feed loop from the same head: g13jnr's and nicetsuk's code, or squizchs's)
	fq_find(s_fd_at[0] ? 0 : idle);
	rbx_log("s10: MEM(P3) LC82310 routine %06x (%d), loop %06x, feed %s", s_lc_pc, s_lc_v, idle,
	        s_fd_at[0] ? (s_fd_tail_v ? "1" : "0") : s_fq_at[0] ? "q" : "-");
	if (s_mcu) {
		s_mcu->hle_pc = s_lc_pc;
		s_mcu->hle_len = s_lc_pc ? s_lc_var[s_lc_v].len : 0;
		s_mcu->idle_pc = s_lc_noidle ? 0 : idle;
		// (the feed loop's entries: the head, the returns from the routine's first call (and its second, between))
		s_mcu->hle2_pc = s_mcu->hle2_len = 0;
		if (s_fd_at[0] || s_fq_at[0]) {
			s_mcu->hle2_pc = s_fd_at[0] ? s_fd_at[7] + 0x118 : s_fq_at[4] + 0x85;
			s_mcu->hle2_len = idle + 1 - s_mcu->hle2_pc;
		}
	}
}

// (tlcs900 idle_board) the MEM(P3) state the port callbacks read and write and the decoder's control: kept (save)
// or compared with the kept
#define P3_SIG_A (offsetof(S10P3, received_byte) + 1)
#define P3_SIG_B (offsetof(lc82310_t, rs_pos) - offsetof(lc82310_t, mp3data_count))
static uint8_t s_p3_sig[P3_SIG_A + P3_SIG_B];
static int p3_idle_board(void *user, int save)
{
	(void)user;
	if (s_pw_run) {   // (writes held: a pass that met them is not counted; one that did not never does)
		if (save)
			s_pw_touch = 0;
		else if (s_pw_touch)
			return 0;
	}
	const uint8_t *b = (const uint8_t *)s_mp3 + offsetof(lc82310_t, mp3data_count);
	if (save) {
		memcpy(s_p3_sig, s_p3, P3_SIG_A);
		memcpy(s_p3_sig + P3_SIG_A, b, P3_SIG_B);
		return 1;
	}
	return !memcmp(s_p3_sig, s_p3, P3_SIG_A) && !memcmp(s_p3_sig + P3_SIG_A, b, P3_SIG_B);
}

#define F_S 0x80
#define F_Z 0x40
#define F_H 0x10
#define F_V 0x04
#define F_N 0x02
#define F_C 0x01
// the second variant's own instructions' clocks (measured: the interpreter's, RBX_S10_NOHLE)
#define LC1_LDBC 5
#define LC1_LDAC 2
#define LC1_BITA 3
#define LC1_SRLBC 3
// port 7 (the internal register 0x13) as the CPU's: the read is the port's (p3_port_r), the write sets its latch
// and writes the port (p3_port_w)
static inline uint8_t lc_p7_r(void) { return (uint8_t)((s_p3->port7 & ~1) | lc82310_doctl_r(s_mp3)); }
static inline void lc_p7_w(tlcs900 *c, uint8_t v)
{
	c->m_port_latch[TMP95C061_PORT_7] = v;
	p3_port_w(NULL, TMP95C061_PORT_7, v);
}
static inline uint8_t lc_parity(uint8_t a)   // (parity8: V on an even count of ones)
{
	a ^= a >> 4;
	a ^= a >> 2;
	a ^= a >> 1;
	return (a & 1) ? 0 : F_V;
}

// a whole call from its first instruction when it ends inside the quiet clocks (tlcs900_hle_quiet): the same
// instructions in order (the stack and port 7 reads and writes, each one's clocks, the A/D's count at each), the
// registers, flags and prefetch queue as they leave them; nothing else happens in it (no interrupt check due, no
// timer match). The flags: the last to set them is cp IX,8 with IX 8 (S, H, V, C clear, Z, N set); bits 5 and 3
// no instruction here changes
#define LC_MAX_CLOCKS 1400   // (above the most a call takes: 20 + 8 * 48 + 7 + 8 * 73 + 22)
#define LC_STEP(k)                         \
	do {                                   \
		cl += (k);                         \
		if (adp && (ad -= (k)) <= 0) {     \
			ad = adp;                      \
			adl = 1;                       \
		} else                             \
			adl = 0;                           \
	} while (0)
// (the call's instructions: the registers, flags and stack pointer as they leave them, the clocks and the A/D's count
// added to *pcl, *pad, *padl; *pret = the address returned to; the offset the fetches since the last jump start at)
static uint32_t lc_body(tlcs900 *c, int adp, int *pcl, int *pad, int *padl, uint32_t *pret)
{
	const int v1 = s_lc_v == 1;
	tlcs900_pair *bc = &c->m_xbc[c->m_regbank], *de = &c->m_xde[c->m_regbank], *hl = &c->m_xhl[c->m_regbank],
	             *wa = &c->m_xwa[c->m_regbank];
	uint8_t rc, rb = bc->b.h, re, rl = hl->b.l, ra = wa->b.l;
	uint32_t sp = c->m_xssp.d, seg = 0;
	int cl = *pcl, ad = *pad, adl = *padl;
	rc = tlcs900_rd8(c, sp + 4); LC_STEP(5);     // ld C,(XSP+4)
	re = lc_p7_r(); LC_STEP(5);                  // ld E,(0x13)
	re &= (uint8_t)~0x08; LC_STEP(3);            // res 3,E
	lc_p7_w(c, re); LC_STEP(5);                  // ld (0x13),E
	LC_STEP(2);                                  // ld IX,0
	for (int i = 0; i < 8; i++) {                // the command byte out, bit 0 first
		re = lc_p7_r(); LC_STEP(5);              // ld E,(0x13)
		re &= (uint8_t)~0x04; LC_STEP(3);        // res 2,E
		LC_STEP(3);                              // bit 0,C
		if (rc & 1) {
			LC_STEP(2);                          // jr Z (not taken)
			re |= 0x02; LC_STEP(3);              // set 1,E
			LC_STEP(5);                          // jr T
		} else {
			LC_STEP(5);                          // jr Z
			re &= (uint8_t)~0x02; LC_STEP(3);    // res 1,E
		}
		lc_p7_w(c, re); LC_STEP(5);              // ld (0x13),E
		re |= 0x04; LC_STEP(3);                  // set 2,E
		rc >>= 1; LC_STEP(3);                    // srl 1,C
		lc_p7_w(c, re); LC_STEP(5);              // ld (0x13),E
		LC_STEP(2);                              // inc 1,IX
		LC_STEP(4);                              // cp IX,8
		LC_STEP(i < 7 ? 5 : 2);                  // jr LT
	}
	LC_STEP(2);                                  // ld IX,0
	rc = tlcs900_rd8(c, sp + 6);                 // ld C,(XSP+6) / ld BC,(XSP+6)
	if (v1)
		rb = tlcs900_rd8(c, sp + 7);
	LC_STEP(5);
	for (int i = 0; i < 8; i++) {                // the parameter out and the answer in, a bit each
		re = lc_p7_r(); LC_STEP(5);              // ld E,(0x13)
		re &= (uint8_t)~0x04; LC_STEP(3);        // res 2,E
		if (v1) {
			ra = rc; LC_STEP(LC1_LDAC);          // ld A,C
		}
		LC_STEP(v1 ? LC1_BITA : 3);              // bit 0,C / bit 0,A
		if (rc & 1) {
			LC_STEP(2);                          // jr Z (not taken)
			re |= 0x02; LC_STEP(3);              // set 1,E
			LC_STEP(5);                          // jr T
			seg = v1 ? 0x4f : 0x4d;
		} else {
			LC_STEP(5);                          // jr Z
			re &= (uint8_t)~0x02; LC_STEP(3);    // res 1,E
			seg = v1 ? 0x4c : 0x4a;
		}
		lc_p7_w(c, re); LC_STEP(5);              // ld (0x13),E
		rl >>= 1; LC_STEP(3);                    // srl 1,L
		re = lc_p7_r(); LC_STEP(5);              // ld E,(0x13)
		ra = re; LC_STEP(2);                     // ld A,E
		ra &= 1; LC_STEP(3);                     // and A,1
		ra = (uint8_t)(ra << 7); LC_STEP(4);     // sll 7,A
		rl |= ra; LC_STEP(2);                    // or L,A
		re |= 0x04; LC_STEP(3);                  // set 2,E
		if (v1) {                                // srl 1,BC
			const uint16_t w = (uint16_t)(((rb << 8) | rc) >> 1);
			rb = (uint8_t)(w >> 8);
			rc = (uint8_t)w;
			LC_STEP(LC1_SRLBC);
		} else {
			rc >>= 1; LC_STEP(3);                // srl 1,C
		}
		lc_p7_w(c, re); LC_STEP(5);              // ld (0x13),E
		LC_STEP(2);                              // inc 1,IX
		LC_STEP(4);                              // cp IX,8
		LC_STEP(i < 7 ? 5 : 2);                  // jr LT
	}
	re = lc_p7_r(); LC_STEP(5);                  // ld E,(0x13)
	re |= 0x08; LC_STEP(3);                      // set 3,E
	lc_p7_w(c, re); LC_STEP(5);                  // ld (0x13),E
	const uint32_t ret = (uint32_t)tlcs900_rd8(c, sp) | ((uint32_t)tlcs900_rd8(c, sp + 1) << 8) |
	                     ((uint32_t)tlcs900_rd8(c, sp + 2) << 16) | ((uint32_t)tlcs900_rd8(c, sp + 3) << 24);
	LC_STEP(9);                                  // ret
	bc->b.l = rc;
	bc->b.h = rb;
	de->b.l = re;
	hl->b.l = rl;
	wa->b.l = ra;
	c->m_xix.w.l = 8;
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & 0x28) | F_Z | F_N);
	c->m_xssp.d = sp + 4;
	*pcl = cl;
	*pad = ad;
	*padl = adl;
	*pret = ret;
	return seg;
}
#undef LC_STEP

static void lc_whole(tlcs900 *c, uint32_t base, int adp)
{
	int cl = 0, ad = c->m_ad_cycles_left, adl = 0;
	uint32_t ret;
	const uint32_t seg = lc_body(c, adp, &cl, &ad, &adl, &ret);
	c->m_cycles = 9;
	if (adp)
		tlcs900_hle_ad(c, ad, adl);
	tlcs900_hle_advance(c, cl, adp);
	// the fetches since the last jump taken (the last bit's jr Z or jr T) up to the ret, then a clear
	tlcs900_fetch(c, base + seg, base + s_lc_var[s_lc_v].len - 1, 1);
	c->m_pc.d = ret;
	c->m_prefetch_clear = 1;
}

static int lc_hle(void *user, tlcs900 *c)
{
	(void)user;
	const LcVar *lc = &s_lc_var[s_lc_v];
	const uint32_t base = s_lc_pc;
	uint32_t off = c->m_pc.d - base;
	const uint8_t *code = s_p3_ram + (base - 0x800000u);
	if (lc->key[off] == 0xffff || memcmp(code, lc->code, lc->len))
		return 0;
	tlcs900_pair *bc = &c->m_xbc[c->m_regbank], *de = &c->m_xde[c->m_regbank], *hl = &c->m_xhl[c->m_regbank],
	             *wa = &c->m_xwa[c->m_regbank];
	uint8_t rc = bc->b.l, rb = bc->b.h, re = de->b.l, rl = hl->b.l, ra = wa->b.l, f = c->m_sr.b.l;
	uint16_t ix = c->m_xix.w.l;
	uint32_t sp = c->m_xssp.d, ret = 0;
	// the fetches: the segment now (from seg, after a jump to it or going on from the queue at the entry) and the one
	// before the last jump (for a stop just after it)
	uint32_t seg = off, pseg = 0, pend_ = 0;
	int seg_clear = c->m_prefetch_clear, pseg_clear = 0, have_p = 0, out = 0;
	int adp, q = tlcs900_hle_quiet(c, &adp), pend = 0, last = 0, ad = c->m_ad_cycles_left, adl = 0;
	if (off == 0 && q > LC_MAX_CLOCKS && !s_lc_nowhole) {   // (the whole call in the quiet clocks: straight through)
		PROF(s10_prof.lc_whole++);
		lc_whole(c, base, adp);
		return 1;
	}
	PROF(s10_prof.lc_step++);
	for (;;) {
		int n, jump = 0;
		uint32_t next;
		switch (lc->key[off]) {
		case 0x00: rc = tlcs900_rd8(c, sp + 4); n = 5; next = off + 3; break;                // ld C,(XSP+4)
		case 0x03: case 0x0e: case 0x3a: case 0x53: case 0x71:                             // ld E,(0x13)
			re = lc_p7_r();
			n = 5;
			next = off + 3;
			break;
		case 0x06: re &= (uint8_t)~0x08; n = 3; next = off + 3; break;                       // res 3,E
		case 0x09: case 0x21: case 0x2a: case 0x4d: case 0x66: case 0x77:                  // ld (0x13),E
			lc_p7_w(c, re);
			n = 5;
			next = off + 3;
			break;
		case 0x0c: case 0x35: ix = 0; n = 2; next = off + 2; break;                       // ld IX,0
		case 0x11: case 0x3d: re &= (uint8_t)~0x04; n = 3; next = off + 3; break;          // res 2,E
		case 0x14: case 0x40:                                                              // bit 0,C
			f = (uint8_t)((f & ~(F_Z | F_N)) | F_H | ((rc & 1) ? 0 : F_Z));
			n = 3;
			next = off + 3;
			break;
		case 0x17: case 0x43:                                                              // jr Z
			if (f & F_Z) {
				n = 5;
				next = off + 7;
				jump = 1;
			} else {
				n = 2;
				next = off + 2;
			}
			break;
		case 0x19: case 0x45: re |= 0x02; n = 3; next = off + 3; break;                    // set 1,E
		case 0x1c: case 0x48: n = 5; next = off + 5; jump = 1; break;                      // jr T
		case 0x1e: case 0x4a: re &= (uint8_t)~0x02; n = 3; next = off + 3; break;          // res 1,E
		case 0x24: case 0x60: re |= 0x04; n = 3; next = off + 3; break;                    // set 2,E
		case 0x27: case 0x63:                                                              // srl 1,C
			f = (uint8_t)((f & ~F_C) | (rc & F_C));
			rc >>= 1;
			f = (uint8_t)((f & ~(F_S | F_Z | F_H | F_V | F_N)) | (rc & F_S) | (rc ? 0 : F_Z) | lc_parity(rc));
			n = 3;
			next = off + 3;
			break;
		case 0x2d: case 0x69: ix++; n = 2; next = off + 2; break;                          // inc 1,IX
		case 0x2f: case 0x6b: {                                                            // cp IX,8
			const uint16_t r = (uint16_t)(ix - 8);
			f = (uint8_t)((f & ~(F_S | F_Z | F_H | F_V | F_C)) | ((r >> 8) & F_S) | (r ? 0 : F_Z) |
			              ((ix ^ 8 ^ r) & F_H) | (((r ^ ix) & (ix ^ 8) & 0x8000) ? F_V : 0) | (r > ix ? F_C : 0) | F_N);
			n = 4;
			next = off + 4;
			break;
		}
		case 0x33: case 0x6f:                                                              // jr LT
			if (((f & (F_S | F_V)) == F_S) || ((f & (F_S | F_V)) == F_V)) {
				n = 5;
				next = off + 2 + (uint32_t)(int8_t)code[off + 1];
				jump = 1;
			} else {
				n = 2;
				next = off + 2;
			}
			break;
		case 0x37: rc = tlcs900_rd8(c, sp + 6); n = 5; next = off + 3; break;                // ld C,(XSP+6)
		case 0x50:                                                                          // srl 1,L
			f = (uint8_t)((f & ~F_C) | (rl & F_C));
			rl >>= 1;
			f = (uint8_t)((f & ~(F_S | F_Z | F_H | F_V | F_N)) | (rl & F_S) | (rl ? 0 : F_Z) | lc_parity(rl));
			n = 3;
			next = off + 3;
			break;
		case 0x56: ra = re; n = 2; next = off + 2; break;                                    // ld A,E
		case 0x58:                                                                          // and A,1
			ra &= 1;
			f = (uint8_t)((f & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | (ra & F_S) | (ra ? 0 : F_Z) | F_H |
			              lc_parity(ra));
			n = 3;
			next = off + 3;
			break;
		case 0x5b:                                                                          // sll 7,A (sla8)
			f = (uint8_t)((f & ~F_C) | (((ra << 6) & 0x80) ? F_C : 0));   // (the last bit shifted out: bit 1)
			ra = (uint8_t)(ra << 7);
			f = (uint8_t)((f & ~(F_S | F_Z | F_H | F_V | F_N)) | (ra & F_S) | (ra ? 0 : F_Z) | lc_parity(ra));
			n = 4;
			next = off + 3;
			break;
		case 0x5e:                                                                          // or L,A
			rl |= ra;
			f = (uint8_t)((f & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | (rl & F_S) | (rl ? 0 : F_Z) | lc_parity(rl));
			n = 2;
			next = off + 2;
			break;
		case 0x74: re |= 0x08; n = 3; next = off + 3; break;                                 // set 3,E
		case 0x7a:                                                                          // ret
			ret = (uint32_t)tlcs900_rd8(c, sp) | ((uint32_t)tlcs900_rd8(c, sp + 1) << 8) |
			      ((uint32_t)tlcs900_rd8(c, sp + 2) << 16) | ((uint32_t)tlcs900_rd8(c, sp + 3) << 24);
			sp += 4;
			n = 9;
			next = off + 1;
			jump = 1;
			out = 1;
			break;
		case 0x137:                                                                         // ld BC,(XSP+6)
			rc = tlcs900_rd8(c, sp + 6);
			rb = tlcs900_rd8(c, sp + 7);
			n = LC1_LDBC;
			next = off + 3;
			break;
		case 0x140: ra = rc; n = LC1_LDAC; next = off + 2; break;                          // ld A,C
		case 0x142:                                                                         // bit 0,A
			f = (uint8_t)((f & ~(F_Z | F_N)) | F_H | ((ra & 1) ? 0 : F_Z));
			n = LC1_BITA;
			next = off + 3;
			break;
		case 0x165: {                                                                       // srl 1,BC
			uint16_t w = (uint16_t)((rb << 8) | rc);
			f = (uint8_t)((f & ~F_C) | (w & F_C));
			w >>= 1;
			f = (uint8_t)((f & ~(F_S | F_Z | F_H | F_V | F_N)) | ((w >> 8) & F_S) | (w ? 0 : F_Z) |
			              lc_parity((uint8_t)(w ^ (w >> 8))));
			rb = (uint8_t)(w >> 8);
			rc = (uint8_t)w;
			n = LC1_SRLBC;
			next = off + 3;
			break;
		}
		default: return 0;   // (not reached: the instruction tables)
		}
		if (jump) {   // (the fetches so far end with this instruction, a jr (2 bytes) or the ret; then a clear)
			pseg = seg;
			pseg_clear = seg_clear;
			pend_ = out ? off + 1 : off + 2;
			have_p = 1;
			seg = next;
			seg_clear = 1;
		}
		last = n;
		off = next;
		if (n < q) {
			q -= n;
			pend += n;
			if (adp) {   // (the A/D repeating with nothing changing: its count here)
				adl = (ad -= n) <= 0;
				if (adl)
					ad = adp;
			}
			if (out)
				break;
		} else {
			if (adp)   // (a completion before: its check at this instruction's start found nothing)
				tlcs900_hle_ad(c, ad, 0);
			tlcs900_hle_advance(c, pend, adp);
			pend = 0;
			adp = 0;
			if (tlcs900_hle_step(c, n) || out)
				break;
			q = tlcs900_hle_quiet(c, &adp);
			ad = c->m_ad_cycles_left;
			adl = 0;
		}
	}
	if (adp)
		tlcs900_hle_ad(c, ad, adl);
	tlcs900_hle_advance(c, pend, adp);
	bc->b.l = rc;
	bc->b.h = rb;
	de->b.l = re;
	hl->b.l = rl;
	wa->b.l = ra;
	c->m_xix.w.l = ix;
	c->m_sr.b.l = f;
	c->m_xssp.d = sp;
	c->m_cycles = last;
	// the prefetch queue: the fetches of the segment now up to the next instruction, or (stopped at a jump's
	// target, nothing fetched since) those of the one before and the queue to be cleared
	if (out || (have_p && off == seg)) {
		tlcs900_fetch(c, base + pseg, base + pend_ - 1, pseg_clear);
		c->m_pc.d = out ? ret : base + off;
		c->m_prefetch_clear = 1;
	} else
		tlcs900_fetch(c, base + seg, base + off - 1, seg_clear);   // (m_pc = base + off)
	return 1;
}

// ---- The firmware's MP3 feed loop natively (ADR-440; the same results) ----
// In its playing state (1) the firmware's main loop passes its head twice for each MP3 byte the decoder asks for (port
// B bit 0): a pass writing the byte (0x100030) and one sending the volume command pair (the LC82310 routine twice), about
// 130 instructions a byte and most of the instructions still interpreted; in its stopped state (0) each pass sends the
// volume command pair (the MCU busy with it all the time). Here those passes run as the interpreter
// runs them, an instruction at a time in straight C: the same reads and writes in the same order, the registers and
// flags (MAME's formulas), each one's clocks (measured: the interpreter's) and the A/D's count, while their clocks stay
// inside tlcs900_hle_quiet's (nothing else happens in them: no interrupt check due, no timer match); the routine's
// calls inside by lc_body. At a pass that would be idle (the decoder not asking, no volume due: the idle passes'
// counting does those), a branch the passes take rarely or the clocks running out it stops at that instruction's start
// (the prefetch queue as the fetches leave it) and the interpreter goes on; it comes back at the head or after a
// routine call. The blocks are found by following the jumps from the loop's head and checked by a hash of their
// bytes but the addresses (g13jnr and nicetsuk have the same code but the addresses and the tail after the first
// volume command); their bytes are kept then and compared at each run (the PS1 may load another program).
// Block offsets below are g13jnr's (H 0xff0d94, P 0xff0eda, B 0xff0fc2, B2 0xff107b, W 0xff0778, W2 0xff09ef,
// V 0xff0416, U 0xff0619, S 0xff030c, Z 0xff10aa, Z2 0xff1147, T 0xff0742).
enum { FD_H, FD_P, FD_B, FD_B2, FD_W, FD_W2, FD_V, FD_U, FD_S, FD_Z, FD_Z2, FD_T, FD_N };
typedef struct {
	uint16_t len;
	uint8_t nwild;
	uint32_t hash;          // (FNV-1a of the bytes but the wildcards)
	const uint16_t *wild;   // (the offsets of the bytes that may differ: addresses)
} FdBlk;
static const uint16_t s_fd_w_h[] = {0x01, 0x02};
static const uint16_t s_fd_w_p[] = {0x0e, 0x0f, 0x11, 0x12, 0x18, 0x19, 0x21, 0x22, 0x39, 0x3a, 0x60, 0x61, 0x63, 0x64};
static const uint16_t s_fd_w_b2[] = {0x0a, 0x0b};
static const uint16_t s_fd_w_w[] = {0x02};
static const uint16_t s_fd_w_w2[] = {0x01, 0x02, 0x06, 0x07, 0x0b};
static const uint16_t s_fd_w_v[] = {0x02, 0x03, 0x0a, 0x0b, 0x0f, 0x10, 0x1d, 0x1e};
static const uint16_t s_fd_w_u[] = {0x01, 0x02, 0x06, 0x07, 0x0f, 0x10, 0x16, 0x17, 0x44, 0x70, 0x77, 0x7e, 0x7f, 0x87,
                                    0x88, 0x93, 0x94, 0x9b, 0x9c, 0xa2, 0xa3, 0xad, 0xae, 0xb9, 0xba, 0xc0, 0xc1, 0xc5,
                                    0xc6, 0xcd, 0xce, 0xd4, 0xd5, 0xf4, 0xf5, 0xfd, 0xfe, 0x11b, 0x11c, 0x123, 0x124,
                                    0x128};
static const uint16_t s_fd_w_z[] = {0x01, 0x02, 0x0d, 0x0e};
static const uint16_t s_fd_w_z2[] = {0x01, 0x02};
#define FD_BLK(l, h, w) {(l), (uint8_t)(sizeof(w) / sizeof(w[0])), (h), (w)}
static const FdBlk s_fd_blk[FD_T] = {
	FD_BLK(17, 0x19a6070du, s_fd_w_h), FD_BLK(116, 0x86eeaa3au, s_fd_w_p), {13, 0, 0xc341df7cu, NULL},
	FD_BLK(47, 0xdccb5380u, s_fd_w_b2), FD_BLK(4, 0xdde58d5bu, s_fd_w_w), FD_BLK(15, 0x29a9fde6u, s_fd_w_w2),
	FD_BLK(36, 0x4746e5b6u, s_fd_w_v), FD_BLK(0x129, 0xa29480bbu, s_fd_w_u), {25, 0, 0x4ed9f2bbu, NULL},
	FD_BLK(22, 0x02f2acc1u, s_fd_w_z), FD_BLK(6, 0x72cfc3d8u, s_fd_w_z2),
};
// the tails (all their bytes): g13jnr's, nicetsuk's
static const FdBlk s_fd_tail[2] = {{0x36, 0, 0xbd5b701au, NULL}, {0x3e, 0, 0x375e51c6u, NULL}};
_Static_assert(sizeof(s_fd_at) / sizeof(s_fd_at[0]) == FD_N && FD_H == 0 && FD_U == 7, "s_fd_at");
// (s_fd_at: the blocks' addresses, s_fd_at[FD_H] 0: not found; s_fd_tail_v: the tail, 0 g13jnr's, 1 nicetsuk's)
// squizchs's loop (its own code, the LC82310 routine's variant 1; all their bytes): its blocks at 0xff0afb (QH, as H),
// 0xff0bef (QP: playing, the volume pass and the byte pass), 0xff04d3 (QW, as W), 0xff0801 (QW2), 0xff0417 (QV: the
// volume pair), 0xff0300 (QS, as S), 0xff0d8f (QZ, as Z), 0xff0e2b (QZ2)
enum { FQ_H, FQ_P, FQ_W, FQ_W2, FQ_V, FQ_S, FQ_Z, FQ_Z2, FQ_N };
static const FdBlk s_fq_blk[FQ_N] = {
	{0x11, 0, 0x94b0a9afu, NULL}, {0x1a0, 0, 0x92c76813u, NULL}, {0x0e, 0, 0xe5fd57dcu, NULL},
	{0x02, 0, 0xe30e989du, NULL}, {0xbc, 0, 0xe5d57965u, NULL}, {0x19, 0, 0x4ed9f2bbu, NULL},
	{0x16, 0, 0x5df3f853u, NULL}, {0x06, 0, 0x7ddb4c2bu, NULL},
};
_Static_assert(sizeof(s_fq_at) / sizeof(s_fq_at[0]) == FQ_N && FQ_V == 4, "s_fq_at");
// the blocks' bytes at the find (compared at each run)
static struct {
	uint32_t at, len;
} s_fd_seg[FD_N];
static int s_fd_nseg;
static uint8_t s_fd_code[0x400];
static uint32_t s_fd_code_n;
static int s_fd_off;             // (RBX_S10_NOFEED: never)

static void fd_keep(uint32_t at, uint32_t len)
{
	s_fd_seg[s_fd_nseg].at = at;
	s_fd_seg[s_fd_nseg++].len = len;
	memcpy(s_fd_code + s_fd_code_n, s_p3_ram + (at - P3_RAM), len);
	s_fd_code_n += len;
}

static uint32_t fd_hash(const uint8_t *p, const FdBlk *k)
{
	uint32_t h = 2166136261u;
	for (uint32_t i = 0, w = 0; i < k->len; i++) {
		if (w < k->nwild && k->wild[w] == i) {
			w++;
			continue;
		}
		h = (h ^ p[i]) * 16777619u;
	}
	return h;
}
// a jrl / calr's target (16-bit displacement after the opcode)
static uint32_t fd_rel16(uint32_t at)
{
	const uint8_t *p = s_p3_ram + (at - P3_RAM);
	return at + 3 + (uint32_t)(int32_t)(int16_t)(p[1] | (p[2] << 8));
}
static int fd_blk_ok(uint32_t at, const FdBlk *k)
{
	return at >= P3_RAM && at <= 0xffffffu - k->len && fd_hash(s_p3_ram + (at - P3_RAM), k) == k->hash;
}

// from the loop's head (lc_find's), the LC82310 routine found (variant 0)
static void fd_find(uint32_t head)
{
	uint32_t *a = s_fd_at;
	memset(s_fd_at, 0, sizeof(s_fd_at));
	if (!head || !s_lc_pc || s_lc_v != 0 || s_fd_off)
		return;
	a[FD_H] = head;
	if (!fd_blk_ok(a[FD_H], &s_fd_blk[FD_H]))
		goto no;
	a[FD_P] = fd_rel16(a[FD_H] + 0x0e);
	if (!fd_blk_ok(a[FD_P], &s_fd_blk[FD_P]) || fd_rel16(a[FD_P] + 0x58) != head || fd_rel16(a[FD_P] + 0x71) != head)
		goto no;
	a[FD_B] = fd_rel16(a[FD_P] + 0x0a);
	a[FD_W] = fd_rel16(a[FD_P] + 0x0d);
	a[FD_V] = fd_rel16(a[FD_P] + 0x5f);
	if (!fd_blk_ok(a[FD_B], &s_fd_blk[FD_B]) || !fd_blk_ok(a[FD_W], &s_fd_blk[FD_W]) ||
	    !fd_blk_ok(a[FD_V], &s_fd_blk[FD_V]))
		goto no;
	a[FD_B2] = fd_rel16(a[FD_B] + 0x0a);
	a[FD_W2] = fd_rel16(a[FD_W] + 0x01);
	a[FD_U] = fd_rel16(a[FD_V] + 0x21);
	if (!fd_blk_ok(a[FD_B2], &s_fd_blk[FD_B2]) || fd_rel16(a[FD_B2] + 0x2c) != head ||
	    !fd_blk_ok(a[FD_W2], &s_fd_blk[FD_W2]) || !fd_blk_ok(a[FD_U], &s_fd_blk[FD_U]) ||
	    fd_rel16(a[FD_U] + 0x115) != s_lc_pc)
		goto no;
	a[FD_S] = fd_rel16(a[FD_U] + 0x10a);
	a[FD_T] = a[FD_U] + 0x129;
	if (!fd_blk_ok(a[FD_S], &s_fd_blk[FD_S]))
		goto no;
	a[FD_Z] = fd_rel16(a[FD_H] + 0x09);   // (the stopped state's pass)
	if (!fd_blk_ok(a[FD_Z], &s_fd_blk[FD_Z]) || fd_rel16(a[FD_Z]) != a[FD_W])
		goto no;
	a[FD_Z2] = fd_rel16(a[FD_Z] + 0x13);
	if (!fd_blk_ok(a[FD_Z2], &s_fd_blk[FD_Z2]) || fd_rel16(a[FD_Z2]) != a[FD_V] || fd_rel16(a[FD_Z2] + 0x03) != head)
		goto no;
	s_fd_tail_v = fd_blk_ok(a[FD_T], &s_fd_tail[0]) ? 0 : fd_blk_ok(a[FD_T], &s_fd_tail[1]) ? 1 : -1;
	if (s_fd_tail_v < 0 || fd_rel16(a[FD_T] + (s_fd_tail_v ? 0x37 : 0x2f)) != s_lc_pc)
		goto no;
	s_fd_code_n = 0;
	s_fd_nseg = 0;
	for (int i = 0; i < FD_N; i++)
		fd_keep(a[i], i == FD_T ? s_fd_tail[s_fd_tail_v].len : s_fd_blk[i].len);
	return;
no:
	memset(s_fd_at, 0, sizeof(s_fd_at));
}

// squizchs's, the LC82310 routine found (variant 1)
static void fq_find(uint32_t head)
{
	uint32_t *a = s_fq_at;
	memset(s_fq_at, 0, sizeof(s_fq_at));
	if (!head || !s_lc_pc || s_lc_v != 1 || s_fd_off)
		return;
	a[FQ_H] = head;
	if (!fd_blk_ok(a[FQ_H], &s_fq_blk[FQ_H]))
		goto no;
	a[FQ_P] = fd_rel16(head + 0x0e);
	a[FQ_Z] = fd_rel16(head + 0x09);
	if (!fd_blk_ok(a[FQ_P], &s_fq_blk[FQ_P]) || !fd_blk_ok(a[FQ_Z], &s_fq_blk[FQ_Z]))
		goto no;
	a[FQ_W] = fd_rel16(a[FQ_Z]);
	a[FQ_Z2] = fd_rel16(a[FQ_Z] + 0x13);
	if (!fd_blk_ok(a[FQ_W], &s_fq_blk[FQ_W]) || !fd_blk_ok(a[FQ_Z2], &s_fq_blk[FQ_Z2]) ||
	    fd_rel16(a[FQ_P] + 0x88) != a[FQ_W] || fd_rel16(a[FQ_Z2] + 0x03) != head)
		goto no;
	a[FQ_W2] = fd_rel16(a[FQ_W] + 0x0b);
	a[FQ_V] = fd_rel16(a[FQ_Z2]);
	if (!fd_blk_ok(a[FQ_W2], &s_fq_blk[FQ_W2]) || !fd_blk_ok(a[FQ_V], &s_fq_blk[FQ_V]) ||
	    fd_rel16(a[FQ_P] + 0xdc) != a[FQ_V] || fd_rel16(a[FQ_P] + 0xd5) != head || fd_rel16(a[FQ_P] + 0xee) != head ||
	    fd_rel16(a[FQ_P] + 0x16e) != head || fd_rel16(a[FQ_P] + 0x19d) != head)
		goto no;
	a[FQ_S] = fd_rel16(a[FQ_V] + 0x77);
	if (!fd_blk_ok(a[FQ_S], &s_fq_blk[FQ_S]) || fd_rel16(a[FQ_V] + 0x82) != s_lc_pc ||
	    fd_rel16(a[FQ_V] + 0xb6) != s_lc_pc)
		goto no;
	s_fd_code_n = 0;
	s_fd_nseg = 0;
	for (int i = 0; i < FQ_N; i++)
		fd_keep(a[i], s_fq_blk[i].len);
	return;
no:
	memset(s_fq_at, 0, sizeof(s_fq_at));
}

// the blocks' bytes as at the find, and the routine's
static int fd_same(void)
{
	uint32_t o = 0;
	for (int i = 0; i < s_fd_nseg; i++) {
		if (memcmp(s_fd_code + o, s_p3_ram + (s_fd_seg[i].at - P3_RAM), s_fd_seg[i].len))
			return 0;
		o += s_fd_seg[i].len;
	}
	return !memcmp(s_p3_ram + (s_lc_pc - P3_RAM), s_lc_var[s_lc_v].code, s_lc_var[s_lc_v].len);
}

// memory as the instructions' (the RAM at 0x800000-0xffffff directly: the same bytes as the window's)
// (writes held) the feed loops' RAM accesses: s_fd_pos is the current instruction's start in clocks from the native
// run's start (FD_I), so the writes due by it go in first, as at the interpreter's place
static int32_t s_fd_pos;
static inline void fd_pw(tlcs900 *c, uint32_t a, uint32_t len)
{
	if (s_pw_run && pw_meets(a, len)) {
		s_pw_touch = 1;
		pw_apply(s_pw_run - c->m_icount + s_fd_pos);
	}
}
static inline uint8_t fd_r8(tlcs900 *c, uint32_t a)
{
	a &= 0xffffff;
	if (a < P3_RAM)
		return tlcs900_rd8(c, a);
	fd_pw(c, a, 1);
	return s_p3_ram[a - P3_RAM];
}
static inline uint16_t fd_r16(tlcs900 *c, uint32_t a)
{
	a &= 0xffffff;
	if (a >= P3_RAM && a < 0xffffffu) {
		fd_pw(c, a, 2);
		const uint8_t *p = s_p3_ram + (a - P3_RAM);
		return (uint16_t)(p[0] | (p[1] << 8));
	}
	return tlcs900_rd16(c, a);
}
static inline uint32_t fd_r32(tlcs900 *c, uint32_t a)
{
	a &= 0xffffff;
	if (a >= P3_RAM && a < 0xfffffdu) {
		fd_pw(c, a, 4);
		const uint8_t *p = s_p3_ram + (a - P3_RAM);
		return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
	}
	return tlcs900_rd32(c, a);
}
static inline void fd_w8(tlcs900 *c, uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	if (a >= P3_RAM) {
		fd_pw(c, a, 1);
		s_p3_ram[a - P3_RAM] = v;
	} else
		tlcs900_wr8(c, a, v);
}
static inline void fd_w16(tlcs900 *c, uint32_t a, uint16_t v)
{
	a &= 0xffffff;
	if (a >= P3_RAM && a < 0xffffffu) {
		fd_pw(c, a, 2);
		uint8_t *p = s_p3_ram + (a - P3_RAM);
		p[0] = (uint8_t)v;
		p[1] = (uint8_t)(v >> 8);
	} else
		tlcs900_wr16(c, a, v);
}
static inline void fd_w32(tlcs900 *c, uint32_t a, uint32_t v)
{
	a &= 0xffffff;
	if (a >= P3_RAM && a < 0xfffffdu) {
		fd_pw(c, a, 4);
		uint8_t *p = s_p3_ram + (a - P3_RAM);
		p[0] = (uint8_t)v;
		p[1] = (uint8_t)(v >> 8);
		p[2] = (uint8_t)(v >> 16);
		p[3] = (uint8_t)(v >> 24);
	} else
		tlcs900_wr32(c, a, v);
}
// an instruction's 24-bit address operand (after its first byte)
static inline uint32_t fd_ad(uint32_t at)
{
	const uint8_t *p = s_p3_ram + (at - P3_RAM);
	return (uint32_t)p[1] | ((uint32_t)p[2] << 8) | ((uint32_t)p[3] << 16);
}

// the flags as MAME's tlcs900 helpers set them (sub8 .. sra16: cp, sub, add, inc, and, or, shifts, bit)
static inline void fd_sub8(tlcs900 *c, uint8_t a, uint8_t b)
{
	const uint8_t r = (uint8_t)(a - b);
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_C)) | (r & F_S) | (r ? 0 : F_Z) |
	                        ((a ^ b ^ r) & F_H) | (((r ^ a) & (a ^ b) & 0x80) ? F_V : 0) | (r > a ? F_C : 0) | F_N);
}
static inline uint16_t fd_sub16(tlcs900 *c, uint16_t a, uint16_t b)
{
	const uint16_t r = (uint16_t)(a - b);
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_C)) | ((r >> 8) & F_S) | (r ? 0 : F_Z) |
	                        ((a ^ b ^ r) & F_H) | (((r ^ a) & (a ^ b) & 0x8000) ? F_V : 0) | (r > a ? F_C : 0) | F_N);
	return r;
}
static inline void fd_sub32(tlcs900 *c, uint32_t a, uint32_t b)
{
	const uint32_t r = a - b;
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_C)) | ((r >> 24) & F_S) | (r ? 0 : F_Z) |
	                        (((r ^ a) & (a ^ b) & 0x80000000u) ? F_V : 0) | (r > a ? F_C : 0) | F_N);
}
static inline uint32_t fd_add32(tlcs900 *c, uint32_t a, uint32_t b)
{
	const uint32_t r = a + b;
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | ((r >> 24) & F_S) | (r ? 0 : F_Z) |
	                        (((r ^ a) & (r ^ b) & 0x80000000u) ? F_V : 0) | (r < a ? F_C : 0));
	return r;
}
static inline uint16_t fd_inc16(tlcs900 *c, uint16_t a, uint16_t b)   // (incw: add16 keeping C)
{
	const uint16_t r = (uint16_t)(a + b);
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N)) | ((r >> 8) & F_S) | (r ? 0 : F_Z) |
	                        ((a ^ b ^ r) & F_H) | (((r ^ a) & (r ^ b) & 0x8000) ? F_V : 0));
	return r;
}
static inline uint8_t fd_and8(tlcs900 *c, uint8_t a, uint8_t b)
{
	const uint8_t r = a & b;
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | (r & F_S) | (r ? 0 : F_Z) | F_H |
	                        lc_parity(r));
	return r;
}
static inline uint16_t fd_and16(tlcs900 *c, uint16_t a, uint16_t b)
{
	const uint16_t r = a & b;
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | ((r >> 8) & F_S) | (r ? 0 : F_Z) |
	                        F_H | lc_parity((uint8_t)(r ^ (r >> 8))));
	return r;
}
static inline uint8_t fd_or8(tlcs900 *c, uint8_t a, uint8_t b)
{
	const uint8_t r = a | b;
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | (r & F_S) | (r ? 0 : F_Z) |
	                        lc_parity(r));
	return r;
}
static inline uint16_t fd_sla16(tlcs900 *c, uint16_t a, int n)   // (n 1..16)
{
	const uint16_t r = (uint16_t)((uint32_t)a << n);
	const uint8_t cy = (uint8_t)((a >> (16 - n)) & 1);
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | cy | ((r >> 8) & F_S) | (r ? 0 : F_Z) |
	                        lc_parity((uint8_t)(r ^ (r >> 8))));
	return r;
}
static inline uint32_t fd_sla32(tlcs900 *c, uint32_t a, int n)   // (sla / sll, n 1..15)
{
	const uint32_t r = a << n;
	const uint8_t cy = (uint8_t)((a >> (32 - n)) & 1);
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | cy | ((r >> 24) & F_S) | (r ? 0 : F_Z) |
	                        lc_parity((uint8_t)(r ^ (r >> 8) ^ (r >> 16) ^ (r >> 24))));
	return r;
}
static inline uint16_t fd_sra16(tlcs900 *c, uint16_t a, int n)   // (n 1..16)
{
	const uint16_t r = (uint16_t)((int32_t)(int16_t)a >> n);
	const uint8_t cy = (uint8_t)((a >> (n - 1)) & 1);
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_S | F_Z | F_H | F_V | F_N | F_C)) | cy | ((r >> 8) & F_S) | (r ? 0 : F_Z) |
	                        lc_parity((uint8_t)(r ^ (r >> 8))));
	return r;
}
static inline void fd_bit(tlcs900 *c, uint32_t v, int n)
{
	c->m_sr.b.l = (uint8_t)((c->m_sr.b.l & ~(F_Z | F_N)) | F_H | (((v >> n) & 1) ? 0 : F_Z));
}

// an instruction of 'k' clocks at 'at': stopped there when it would end outside the quiet clocks; else its clocks and
// the A/D's count (as LC_STEP)
#define FD_I(at, k)                                     \
	do {                                                \
		const int k_ = (k);                             \
		if (cl + k_ >= q) {                             \
			stop = (at);                                \
			goto out;                                   \
		}                                               \
		s_fd_pos = cl;                                  \
		cl += k_;                                       \
		last = k_;                                      \
		if (adp && (ad -= k_) <= 0) {                   \
			ad = adp;                                   \
			adl = 1;                                    \
		} else                                          \
			adl = 0;                                    \
	} while (0)
// a jump to 't' by the instruction ending at 'end' (the fetches start again there)
#define FD_J(t, end)            \
	do {                        \
		pfrom = from;           \
		pend = (end);           \
		pclear = clear;         \
		from = (t);             \
		clear = 1;              \
	} while (0)
#define FD_STOP(at)   \
	do {              \
		stop = (at);  \
		goto out;     \
	} while (0)
#define FD_PUSH16(v) do { sp -= 2; fd_w16(c, sp, (uint16_t)(v)); } while (0)
#define FD_PUSH32(v) do { sp -= 4; fd_w32(c, sp, (uint32_t)(v)); } while (0)
#define FD_FZ (c->m_sr.b.l & F_Z)
#define FD_FC (c->m_sr.b.l & F_C)

static int fd_run(tlcs900 *c)
{
	const uint32_t H = s_fd_at[FD_H], P = s_fd_at[FD_P], B = s_fd_at[FD_B], B2 = s_fd_at[FD_B2], W = s_fd_at[FD_W],
	               W2 = s_fd_at[FD_W2], V = s_fd_at[FD_V], U = s_fd_at[FD_U], S = s_fd_at[FD_S], T = s_fd_at[FD_T],
	               Z = s_fd_at[FD_Z], Z2 = s_fd_at[FD_Z2];
	const int t1 = s_fd_tail_v;
	const uint32_t tret = T + (t1 ? 0x3a : 0x32), pc = c->m_pc.d;
	if (pc != H && pc != U + 0x118 && pc != tret)
		return 0;
	int adp;
	const int q = tlcs900_hle_quiet(c, &adp);
	if (q <= 0 || !fd_same())
		return 0;
	tlcs900_pair *wa = &c->m_xwa[c->m_regbank], *bc = &c->m_xbc[c->m_regbank], *de = &c->m_xde[c->m_regbank],
	             *hl = &c->m_xhl[c->m_regbank];
	int cl = 0, ad = c->m_ad_cycles_left, adl = 0, last = 0, pclear = 0, clear = c->m_prefetch_clear;
	uint32_t sp = c->m_xssp.d, from = pc, pfrom = 0, pend = 0, stop, t, x;
	PROF(s10_prof.fd_run++);
	if (pc == U + 0x118)
		goto u118;
	if (pc == tret)
		goto tend;

head:   // ld A,(state); extz WA; cp WA,0; jrl Z,Z; cp WA,1; jrl Z,P (not an idle pass: the interpreter's)
	s_fd_pos = cl;   // (the reads before H's FD_I: at H's start)
	x = fd_r8(c, fd_ad(H));
	if (x > 1 || (x == 1 && (s_p3->received_byte || !lc82310_demand_r(s_mp3)) && !fd_r8(c, sp + 0x10)))
		FD_STOP(H);
	FD_I(H, 7); wa->b.l = fd_r8(c, fd_ad(H));
	FD_I(H + 0x05, 3); wa->w.l &= 0xff;
	FD_I(H + 0x07, 2); fd_sub16(c, wa->w.l, 0);
	if (FD_FZ) {   // (stopped: calr W; port A bit 3 set; the volume pair (Z2: calr V); jrl T,H)
		FD_I(H + 0x09, 5); FD_J(Z, H + 0x0c);
		FD_I(Z, 10); FD_PUSH32(Z + 0x03); FD_J(W, Z + 0x03);
		goto pw;
	}
	FD_I(H + 0x09, 2);
	FD_I(H + 0x0c, 2); fd_sub16(c, wa->w.l, 1);
	if (!FD_FZ)
		FD_STOP(H + 0x0e);
	FD_I(H + 0x0e, 5); FD_J(P, H + 0x11);
	// ld A,(0x1f) (port B); extz WA; cpl WA; bit 0,A; jrl Z,B
	FD_I(P, 5); wa->b.l = tlcs900_rd8(c, 0x1f);
	FD_I(P + 0x03, 3); wa->w.l &= 0xff;
	FD_I(P + 0x05, 2); wa->w.l = (uint16_t)~wa->w.l; c->m_sr.b.l |= F_H | F_N;
	FD_I(P + 0x07, 3); fd_bit(c, wa->b.l, 0);
	if (FD_FZ) {
		FD_I(P + 0x0a, 5); FD_J(B, P + 0x0d);
		goto pass_b;
	}
	FD_I(P + 0x0a, 2);
	// the volume pass: calr W (push XIZ; jrl T,W2: a command from the PS1 waiting: the interpreter's)
	FD_I(P + 0x0d, 10); FD_PUSH32(P + 0x10); FD_J(W, P + 0x10);
pw:
	FD_I(W, 5); FD_PUSH32(c->m_xiz.d);
	FD_I(W + 0x01, 5); FD_J(W2, W + 0x04);
	FD_I(W2, 7); wa->w.l = fd_r16(c, fd_ad(W2));
	FD_I(W2 + 0x05, 7); fd_sub16(c, wa->w.l, fd_r16(c, fd_ad(W2 + 0x05)));
	if (!FD_FZ)
		FD_STOP(W2 + 0x0a);
	FD_I(W2 + 0x0a, 2);
	FD_I(W2 + 0x0d, 6); c->m_xiz.d = fd_r32(c, sp); sp += 4;
	FD_I(W2 + 0x0e, 9); t = fd_r32(c, sp); sp += 4; FD_J(t, W2 + 0x0f);
	if (t == Z + 0x03) {
		FD_I(Z + 0x03, 5); hl->b.l = tlcs900_rd8(c, 0x1e);
		FD_I(Z + 0x06, 3); hl->b.l |= 0x08;
		FD_I(Z + 0x09, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
		FD_I(Z + 0x0c, 9); fd_sub16(c, fd_r16(c, fd_ad(Z + 0x0c)), 5);
		if (!FD_FC)
			FD_STOP(Z + 0x13);
		FD_I(Z + 0x13, 5); FD_J(Z2, Z + 0x16);
		FD_I(Z2, 10); FD_PUSH32(Z2 + 0x03); FD_J(V, Z2 + 0x03);
		goto pv;
	}
	if (t != P + 0x10)
		FD_STOP(t);
	// the stream's position: the next byte's address into (XSP+0x0c)
	FD_I(P + 0x10, 7); de->w.l = fd_r16(c, fd_ad(P + 0x10));
	FD_I(P + 0x15, 2); de->w.l += 2;
	FD_I(P + 0x17, 7); bc->w.l = fd_r16(c, fd_ad(P + 0x17));
	FD_I(P + 0x1c, 13); bc->d = (uint32_t)((int32_t)(int16_t)bc->w.l * 0x0102);
	FD_I(P + 0x20, 7); wa->d = fd_ad(P + 0x20);
	FD_I(P + 0x25, 7); wa->d += (uint32_t)(int32_t)(int16_t)bc->w.l;
	FD_I(P + 0x2a, 7); wa->b.l = fd_r8(c, wa->d + (uint32_t)(int32_t)(int16_t)de->w.l);
	FD_I(P + 0x2f, 3); wa->w.l &= 0xff;
	FD_I(P + 0x31, 2); wa->w.l -= 1;
	FD_I(P + 0x33, 2); bc->w.l = wa->w.l;
	FD_I(P + 0x35, 3); bc->w.l = fd_sla16(c, bc->w.l, 3);
	FD_I(P + 0x38, 9); wa->d = fd_r32(c, fd_ad(P + 0x38));
	FD_I(P + 0x3d, 9); wa->d = fd_r32(c, wa->d + (uint32_t)(int32_t)(int16_t)bc->w.l);
	FD_I(P + 0x42, 6); wa->d = fd_add32(c, wa->d, 0x00800000u);
	FD_I(P + 0x48, 7); fd_w32(c, sp + 0x0c, wa->d);
	FD_I(P + 0x4b, 5); hl->b.l = tlcs900_rd8(c, 0x1e);
	FD_I(P + 0x4e, 3); hl->b.l |= 0x08;
	FD_I(P + 0x51, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(P + 0x54, 6); fd_sub8(c, fd_r8(c, sp + 0x10), 0);
	if (FD_FZ) {   // (no volume due: an idle pass)
		FD_I(P + 0x58, 5); FD_J(H, P + 0x5b);
		goto head;
	}
	FD_I(P + 0x58, 2);
	FD_I(P + 0x5b, 6); fd_w8(c, sp + 0x10, 0);
	FD_I(P + 0x5f, 10); FD_PUSH32(P + 0x62); FD_J(V, P + 0x62);
pv:   // V: push IZ; the registers; cp A,(..); jrl Z,U
	FD_I(V, 3); FD_PUSH16(c->m_xiz.w.l);
	FD_I(V + 0x01, 9); wa->d = fd_r32(c, fd_ad(V + 0x01));
	FD_I(V + 0x06, 5); wa->w.l = fd_r16(c, wa->d + 4);
	FD_I(V + 0x09, 7); de->d = fd_ad(V + 0x09);
	FD_I(V + 0x0e, 7); c->m_xiy.d = fd_ad(V + 0x0e);
	FD_I(V + 0x13, 5); bc->d = c->m_xiy.d + 2;
	FD_I(V + 0x16, 5); hl->d = c->m_xiy.d + 4;
	FD_I(V + 0x19, 5); c->m_xix.d = c->m_xiy.d + 6;
	FD_I(V + 0x1c, 7); fd_sub8(c, wa->b.l, fd_r8(c, fd_ad(V + 0x1c)));
	if (!FD_FZ)
		FD_STOP(V + 0x21);
	FD_I(V + 0x21, 5); FD_J(U, V + 0x24);
	// U: the counters, the volume's
	FD_I(U, 9); x = fd_ad(U); fd_w16(c, x, fd_inc16(c, fd_r16(c, x), 1));
	FD_I(U + 0x05, 9); fd_sub16(c, fd_r16(c, fd_ad(U + 0x05)), 8);
	if (c->m_sr.b.l & (F_C | F_Z)) {
		FD_I(U + 0x0c, 5); FD_J(U + 0x7d, U + 0x0e);
	} else {   // (each ninth: the buttons' bits 4 and 5 clear)
		FD_I(U + 0x0c, 2);
		FD_I(U + 0x0e, 9); fd_w16(c, fd_ad(U + 0x0e), 0);
		FD_I(U + 0x15, 7); wa->b.l = fd_r8(c, fd_ad(U + 0x15));
		FD_I(U + 0x1a, 3); wa->w.l &= 0xff;
		FD_I(U + 0x1c, 2); wa->w.l = (uint16_t)~wa->w.l; c->m_sr.b.l |= F_H | F_N;
		FD_I(U + 0x1e, 3); fd_bit(c, wa->b.l, 4);
		if (!FD_FZ)
			FD_STOP(U + 0x21);
		FD_I(U + 0x21, 5); FD_J(U + 0x4a, U + 0x23);
		FD_I(U + 0x4a, 3); fd_bit(c, wa->b.l, 5);
		if (!FD_FZ)
			FD_STOP(U + 0x4d);
		FD_I(U + 0x4d, 5); FD_J(U + 0x7d, U + 0x4f);
	}
	FD_I(U + 0x7d, 9); fd_sub16(c, fd_r16(c, fd_ad(U + 0x7d)), 0x0a);
	if (!FD_FC)
		FD_STOP(U + 0x84);
	FD_I(U + 0x84, 5); FD_J(U + 0xbf, U + 0x86);
	FD_I(U + 0xbf, 9); x = fd_ad(U + 0xbf); fd_w16(c, x, fd_inc16(c, fd_r16(c, x), 1));
	FD_I(U + 0xc4, 8); fd_sub8(c, fd_r8(c, fd_ad(U + 0xc4)), 1);
	if (!FD_FZ) {   // (not playing: and (..),0x7ff; ld BC,0; ld WA,(..); bit 10,WA; jr Z; ld BC,0xf; push BC)
		FD_I(U + 0xca, 5); FD_J(U + 0xf3, U + 0xcc);
		FD_I(U + 0xf3, 11); x = fd_ad(U + 0xf3); fd_w16(c, x, fd_and16(c, fd_r16(c, x), 0x07ff));
		FD_I(U + 0xfa, 2); bc->w.l = 0;
		FD_I(U + 0xfc, 7); wa->w.l = fd_r16(c, fd_ad(U + 0xfc));
		FD_I(U + 0x101, 3); fd_bit(c, wa->w.l, 10);
		if (FD_FZ) {
			FD_I(U + 0x104, 5); FD_J(U + 0x109, U + 0x106);
		} else {
			FD_I(U + 0x104, 2);
			FD_I(U + 0x106, 3); bc->w.l = 0x0f;
		}
		FD_I(U + 0x109, 3); FD_PUSH16(bc->w.l);
		goto u10a;
	}
	FD_I(U + 0xca, 2);
	FD_I(U + 0xcc, 11); x = fd_ad(U + 0xcc); fd_w16(c, x, fd_and16(c, fd_r16(c, x), 0x0f));
	FD_I(U + 0xd3, 7); wa->w.l = fd_r16(c, fd_ad(U + 0xd3));
	FD_I(U + 0xd8, 2); fd_sub16(c, wa->w.l, 7);
	if (c->m_sr.b.l & (F_C | F_Z)) {
		FD_I(U + 0xda, 5); FD_J(U + 0xe3, U + 0xdc);
	} else {
		FD_I(U + 0xda, 2);
		FD_I(U + 0xdc, 3); bc->w.l = 0x10;
		FD_I(U + 0xdf, 2); bc->w.l = fd_sub16(c, bc->w.l, wa->w.l);
		FD_I(U + 0xe1, 2); wa->w.l = bc->w.l;
	}
	FD_I(U + 0xe3, 3); bc->w.l = 0x0f;
	FD_I(U + 0xe6, 3); wa->b.l = fd_and8(c, wa->b.l, 0x0f);
	if (FD_FZ) {
		FD_I(U + 0xe9, 5); FD_J(U + 0xed, U + 0xeb);
	} else {
		FD_I(U + 0xe9, 2);
		const int n = wa->b.l;   // (1..15 here)
		FD_I(U + 0xeb, 3 + (n >> 2)); bc->w.l = fd_sla16(c, bc->w.l, n);
	}
	FD_I(U + 0xed, 4); bc->w.l = fd_sra16(c, bc->w.l, 4);
	FD_I(U + 0xf0, 3); FD_PUSH16(bc->w.l);
	FD_I(U + 0xf1, 5); FD_J(U + 0x10a, U + 0xf3);
u10a:
	FD_I(U + 0x10a, 10); FD_PUSH32(U + 0x10d); FD_J(S, U + 0x10d);
	// S: port B's high nibble from the word pushed
	FD_I(S, 5); de->b.l = tlcs900_rd8(c, 0x1f);
	FD_I(S + 0x03, 5); wa->w.l = fd_r16(c, sp + 4);
	FD_I(S + 0x06, 4); wa->w.l = fd_sla16(c, wa->w.l, 4);
	FD_I(S + 0x09, 2); wa->w.l = (uint16_t)~wa->w.l; c->m_sr.b.l |= F_H | F_N;
	FD_I(S + 0x0b, 3); wa->b.l = fd_and8(c, wa->b.l, 0xf0);
	FD_I(S + 0x0e, 2); bc->b.l = wa->b.l;
	FD_I(S + 0x10, 3); de->b.l = fd_and8(c, de->b.l, 0x0f);
	FD_I(S + 0x13, 2); de->b.l = fd_or8(c, de->b.l, bc->b.l);
	FD_I(S + 0x15, 5); tlcs900_wr8(c, 0x1f, de->b.l);
	FD_I(S + 0x18, 9); t = fd_r32(c, sp); sp += 4; FD_J(t, S + 0x19);
	if (t != U + 0x10d)
		FD_STOP(t);
	FD_I(U + 0x10d, 2); sp += 2;
	FD_I(U + 0x10f, 5); FD_PUSH16(0x0000);
	FD_I(U + 0x112, 5); FD_PUSH16(0x0083);
	FD_I(U + 0x115, 10); FD_PUSH32(U + 0x118); FD_J(s_lc_pc, U + 0x118);
	goto lc;
u118:
	FD_I(U + 0x118, 2); sp += 4;
	FD_I(U + 0x11a, 8); fd_sub8(c, fd_r8(c, fd_ad(U + 0x11a)), 0);
	if (!((((c->m_sr.b.l >> 7) ^ (c->m_sr.b.l >> 2)) & 1) || FD_FZ))   // (LE)
		FD_STOP(U + 0x120);
	FD_I(U + 0x120, 5); FD_J(T, U + 0x122);
	if (!t1) {   // g13jnr: cp L,0; jr Z; cp (state),1; jr Z; push 1 / push 0; push 0x12; calr
		FD_I(T, 2); fd_sub8(c, hl->b.l, 0);
		if (!FD_FZ)
			FD_STOP(T + 0x02);
		FD_I(T + 0x02, 5); FD_J(T + 0x1c, T + 0x04);
		FD_I(T + 0x1c, 8); fd_sub8(c, fd_r8(c, fd_ad(T + 0x1c)), 1);
		if (FD_FZ) {
			FD_I(T + 0x22, 5); FD_J(T + 0x29, T + 0x24);
			FD_I(T + 0x29, 5); FD_PUSH16(0x0000);
		} else {
			FD_I(T + 0x22, 2);
			FD_I(T + 0x24, 5); FD_PUSH16(0x0001);
			FD_I(T + 0x27, 5); FD_J(T + 0x2c, T + 0x29);
		}
		FD_I(T + 0x2c, 5); FD_PUSH16(0x0012);
		FD_I(T + 0x2f, 10); FD_PUSH32(tret); FD_J(s_lc_pc, tret);
	} else {   // nicetsuk: ld C,(state); cp C,0; jr Z; ld A,L; and A,3; jr Z; cp C,1; jr Z; push 1 / push 0; push 0x12
		FD_I(T, 7); bc->b.l = fd_r8(c, fd_ad(T));
		FD_I(T + 0x05, 2); fd_sub8(c, bc->b.l, 0);
		if (FD_FZ) {
			FD_I(T + 0x07, 5); FD_J(T + 0x28, T + 0x09);
		} else {
			FD_I(T + 0x07, 2);
			FD_I(T + 0x09, 2); wa->b.l = hl->b.l;
			FD_I(T + 0x0b, 3); wa->b.l = fd_and8(c, wa->b.l, 0x03);
			if (!FD_FZ)
				FD_STOP(T + 0x0e);
			FD_I(T + 0x0e, 5); FD_J(T + 0x28, T + 0x10);
		}
		FD_I(T + 0x28, 2); fd_sub8(c, bc->b.l, 1);
		if (FD_FZ) {
			FD_I(T + 0x2a, 5); FD_J(T + 0x31, T + 0x2c);
			FD_I(T + 0x31, 5); FD_PUSH16(0x0000);
		} else {
			FD_I(T + 0x2a, 2);
			FD_I(T + 0x2c, 5); FD_PUSH16(0x0001);
			FD_I(T + 0x2f, 5); FD_J(T + 0x34, T + 0x31);
		}
		FD_I(T + 0x34, 5); FD_PUSH16(0x0012);
		FD_I(T + 0x37, 10); FD_PUSH32(tret); FD_J(s_lc_pc, tret);
	}
	goto lc;
tend:
	FD_I(tret, 2); sp += 4;
	FD_I(tret + 0x02, 4); c->m_xiz.w.l = fd_r16(c, sp); sp += 2;
	FD_I(tret + 0x03, 9); t = fd_r32(c, sp); sp += 4; FD_J(t, tret + 0x04);
	if (t == Z2 + 0x03) {   // (stopped: jrl T,H)
		FD_I(Z2 + 0x03, 5); FD_J(H, Z2 + 0x06);
		goto head;
	}
	if (t != P + 0x62)
		FD_STOP(t);
	// lda XIX,..; lda XDE,XIX+1; ld L,(XDE); lda XBC,XIX+4; cp L,(XIX); jrl Z,H
	FD_I(P + 0x62, 7); c->m_xix.d = fd_ad(P + 0x62);
	FD_I(P + 0x67, 5); de->d = c->m_xix.d + 1;
	FD_I(P + 0x6a, 4); hl->b.l = fd_r8(c, de->d);
	FD_I(P + 0x6c, 5); bc->d = c->m_xix.d + 4;
	FD_I(P + 0x6f, 4); fd_sub8(c, hl->b.l, fd_r8(c, c->m_xix.d));
	if (!FD_FZ)
		FD_STOP(P + 0x71);
	FD_I(P + 0x71, 5); FD_J(H, P + 0x74);
	goto head;

pass_b:   // the byte pass: (XSP+0x10) = 1; the position below the end: the byte to the decoder, port A bit 2 toggled
	FD_I(B, 6); fd_w8(c, sp + 0x10, 1);
	FD_I(B + 0x04, 7); wa->d = fd_r32(c, sp + 4);
	FD_I(B + 0x07, 7); fd_sub32(c, wa->d, fd_r32(c, sp + 8));
	if (!FD_FC)
		FD_STOP(B + 0x0a);
	FD_I(B + 0x0a, 5); FD_J(B2, B + 0x0d);
	FD_I(B2, 5); hl->b.l = tlcs900_rd8(c, 0x1e);
	FD_I(B2 + 0x03, 3); hl->b.l &= (uint8_t)~0x08;
	FD_I(B2 + 0x06, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(B2 + 0x09, 9); bc->d = fd_r32(c, fd_ad(B2 + 0x09));
	FD_I(B2 + 0x0e, 7); de->d = fd_r32(c, sp + 4);
	FD_I(B2 + 0x11, 4); wa->d = 1;
	FD_I(B2 + 0x13, 11); fd_w32(c, sp + 4, fd_add32(c, fd_r32(c, sp + 4), wa->d));
	FD_I(B2 + 0x16, 7); de->d = fd_add32(c, de->d, fd_r32(c, sp + 0x0c));
	FD_I(B2 + 0x19, 4); wa->b.l = fd_r8(c, de->d);
	FD_I(B2 + 0x1b, 3); wa->w.l &= 0xff;
	FD_I(B2 + 0x1d, 5); fd_w16(c, bc->d + 0x30, wa->w.l);
	FD_I(B2 + 0x20, 3); hl->b.l &= (uint8_t)~0x04;
	FD_I(B2 + 0x23, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(B2 + 0x26, 3); hl->b.l |= 0x04;
	FD_I(B2 + 0x29, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(B2 + 0x2c, 5); FD_J(H, B2 + 0x2f);
	PROF(s10_prof.fd_byte++);
	goto head;

lc:   // the LC82310 routine's call (pushed: its return address), whole when it ends inside the quiet clocks
	if (cl + LC_MAX_CLOCKS >= q)
		FD_STOP(s_lc_pc);
	c->m_xssp.d = sp;
	{
		const uint32_t seg = lc_body(c, adp, &cl, &ad, &adl, &t);
		last = 9;
		sp = c->m_xssp.d;
		pfrom = s_lc_pc + seg;
		pend = s_lc_pc + s_lc_var[s_lc_v].len;
		pclear = 1;
		from = t;
		clear = 1;
	}
	PROF(s10_prof.lc_whole++);
	if (t == U + 0x118)
		goto u118;
	if (t == tret)
		goto tend;
	FD_STOP(t);

out:
	c->m_xssp.d = sp;
	if (!cl)
		return 0;
	if (adp)
		tlcs900_hle_ad(c, ad, adl);
	tlcs900_hle_advance(c, cl, adp);
	c->m_cycles = last;
	if (stop == from && clear) {   // (at a jump's target: the fetches before it, the queue to be cleared)
		tlcs900_fetch(c, pfrom, pend - 1, pclear);
		c->m_pc.d = stop;
		c->m_prefetch_clear = 1;
	} else
		tlcs900_fetch(c, from, stop - 1, clear);   // (m_pc = stop)
	c->m_wchg++;   // (for the idle passes: a run changes things)
	return 1;
}

// squizchs's loop (the same way; offsets from its blocks, s_fq_at)
static int fq_run(tlcs900 *c)
{
	const uint32_t H = s_fq_at[FQ_H], P = s_fq_at[FQ_P], W = s_fq_at[FQ_W], W2 = s_fq_at[FQ_W2], V = s_fq_at[FQ_V],
	               S = s_fq_at[FQ_S], Z = s_fq_at[FQ_Z], Z2 = s_fq_at[FQ_Z2], pc = c->m_pc.d;
	if (pc != H && pc != V + 0x85 && pc != V + 0xb9)
		return 0;
	int adp;
	const int q = tlcs900_hle_quiet(c, &adp);
	if (q <= 0 || !fd_same())
		return 0;
	tlcs900_pair *wa = &c->m_xwa[c->m_regbank], *bc = &c->m_xbc[c->m_regbank], *de = &c->m_xde[c->m_regbank],
	             *hl = &c->m_xhl[c->m_regbank];
	int cl = 0, ad = c->m_ad_cycles_left, adl = 0, last = 0, pclear = 0, clear = c->m_prefetch_clear;
	uint32_t sp = c->m_xssp.d, from = pc, pfrom = 0, pend = 0, stop, t, x;
	PROF(s10_prof.fd_run++);
	if (pc == V + 0x85)
		goto v85;
	if (pc == V + 0xb9)
		goto vb9;

head:   // as fd_run's
	s_fd_pos = cl;   // (the reads before H's FD_I: at H's start)
	x = fd_r8(c, fd_ad(H));
	if (x > 1 || (x == 1 && (s_p3->received_byte || !lc82310_demand_r(s_mp3)) && !fd_r8(c, sp + 0x10)))
		FD_STOP(H);
	FD_I(H, 7); wa->b.l = fd_r8(c, fd_ad(H));
	FD_I(H + 0x05, 3); wa->w.l &= 0xff;
	FD_I(H + 0x07, 2); fd_sub16(c, wa->w.l, 0);
	if (FD_FZ) {   // (stopped: calr QW; port A bit 3 set; cp (..),5; jrl C,QZ2: calr QV; jrl T,H)
		FD_I(H + 0x09, 5); FD_J(Z, H + 0x0c);
		FD_I(Z, 10); FD_PUSH32(Z + 0x03); FD_J(W, Z + 0x03);
		goto pw;
	}
	FD_I(H + 0x09, 2);
	FD_I(H + 0x0c, 2); fd_sub16(c, wa->w.l, 1);
	if (!FD_FZ)
		FD_STOP(H + 0x0e);
	FD_I(H + 0x0e, 5); FD_J(P, H + 0x11);
	FD_I(P, 5); wa->b.l = tlcs900_rd8(c, 0x1f);
	FD_I(P + 0x03, 3); wa->w.l &= 0xff;
	FD_I(P + 0x05, 2); wa->w.l = (uint16_t)~wa->w.l; c->m_sr.b.l |= F_H | F_N;
	FD_I(P + 0x07, 3); fd_bit(c, wa->b.l, 0);
	if (FD_FZ) {
		FD_I(P + 0x0a, 5); FD_J(P + 0x164, P + 0x0d);
		goto pass_b;
	}
	FD_I(P + 0x0a, 2);
	// the volume pass: the position below the end (else the interpreter's)
	FD_I(P + 0x0d, 7); wa->d = fd_r32(c, sp + 4);
	FD_I(P + 0x10, 7); fd_sub32(c, wa->d, fd_r32(c, sp + 8));
	if (!FD_FC)
		FD_STOP(P + 0x13);
	FD_I(P + 0x13, 5); FD_J(P + 0x88, P + 0x15);
	FD_I(P + 0x88, 10); FD_PUSH32(P + 0x8b); FD_J(W, P + 0x8b);
pw:   // QW: push XIZ; ld WA,(..); cp WA,(..); jrl Z,QW2 (else a command: the interpreter's); QW2: pop XIZ; ret
	FD_I(W, 5); FD_PUSH32(c->m_xiz.d);
	FD_I(W + 0x01, 7); wa->w.l = fd_r16(c, fd_ad(W + 0x01));
	FD_I(W + 0x06, 7); fd_sub16(c, wa->w.l, fd_r16(c, fd_ad(W + 0x06)));
	if (!FD_FZ)
		FD_STOP(W + 0x0b);
	FD_I(W + 0x0b, 5); FD_J(W2, W + 0x0e);
	FD_I(W2, 6); c->m_xiz.d = fd_r32(c, sp); sp += 4;
	FD_I(W2 + 0x01, 9); t = fd_r32(c, sp); sp += 4; FD_J(t, W2 + 0x02);
	if (t == Z + 0x03) {
		FD_I(Z + 0x03, 5); hl->b.l = tlcs900_rd8(c, 0x1e);
		FD_I(Z + 0x06, 3); hl->b.l |= 0x08;
		FD_I(Z + 0x09, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
		FD_I(Z + 0x0c, 9); fd_sub16(c, fd_r16(c, fd_ad(Z + 0x0c)), 5);
		if (!FD_FC)
			FD_STOP(Z + 0x13);
		FD_I(Z + 0x13, 5); FD_J(Z2, Z + 0x16);
		FD_I(Z2, 10); FD_PUSH32(Z2 + 0x03); FD_J(V, Z2 + 0x03);
		goto pv;
	}
	if (t != P + 0x8b)
		FD_STOP(t);
	// the stream's position: the next byte's address into (XSP+0x0c)
	FD_I(P + 0x8b, 7); de->w.l = fd_r16(c, fd_ad(P + 0x8b));
	FD_I(P + 0x90, 3); de->d = (uint32_t)(int32_t)(int16_t)de->w.l;
	FD_I(P + 0x92, 2); de->d = fd_add32(c, de->d, de->d);
	FD_I(P + 0x94, 2); de->d += 2;
	FD_I(P + 0x96, 7); bc->w.l = fd_r16(c, fd_ad(P + 0x96));
	FD_I(P + 0x9b, 5); bc->w.l = fd_sla16(c, bc->w.l, 8);
	FD_I(P + 0x9e, 7); wa->d = fd_ad(P + 0x9e);
	FD_I(P + 0xa3, 7); wa->d += (uint32_t)(int32_t)(int16_t)bc->w.l;
	FD_I(P + 0xa8, 2); wa->d = fd_add32(c, wa->d, de->d);
	FD_I(P + 0xaa, 4); wa->w.l = fd_r16(c, wa->d);
	FD_I(P + 0xac, 2); wa->w.l -= 1;
	FD_I(P + 0xae, 3); wa->d &= 0xffff;
	FD_I(P + 0xb0, 3); wa->d = fd_sla32(c, wa->d, 3);
	FD_I(P + 0xb3, 2); bc->w.l = wa->w.l;
	FD_I(P + 0xb5, 9); wa->d = fd_r32(c, fd_ad(P + 0xb5));
	FD_I(P + 0xba, 9); wa->d = fd_r32(c, wa->d + (uint32_t)(int32_t)(int16_t)bc->w.l);
	FD_I(P + 0xbf, 6); wa->d = fd_add32(c, wa->d, 0x00800000u);
	FD_I(P + 0xc5, 7); fd_w32(c, sp + 0x0c, wa->d);
	FD_I(P + 0xc8, 5); hl->b.l = tlcs900_rd8(c, 0x1e);
	FD_I(P + 0xcb, 3); hl->b.l |= 0x08;
	FD_I(P + 0xce, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(P + 0xd1, 6); fd_sub8(c, fd_r8(c, sp + 0x10), 0);
	if (FD_FZ) {   // (no volume due: an idle pass)
		FD_I(P + 0xd5, 5); FD_J(H, P + 0xd8);
		goto head;
	}
	FD_I(P + 0xd5, 2);
	FD_I(P + 0xd8, 6); fd_w8(c, sp + 0x10, 0);
	FD_I(P + 0xdc, 10); FD_PUSH32(P + 0xdf); FD_J(V, P + 0xdf);
pv:   // QV: the counter; the volume (playing) or the mute bit's (not)
	FD_I(V, 9); fd_sub16(c, fd_r16(c, fd_ad(V)), 0x0a);
	if (!FD_FC)
		FD_STOP(V + 0x07);
	FD_I(V + 0x07, 5); FD_J(V + 0x2e, V + 0x09);
	FD_I(V + 0x2e, 7); wa->w.l = fd_r16(c, fd_ad(V + 0x2e));
	FD_I(V + 0x33, 8); fd_sub8(c, fd_r8(c, fd_ad(V + 0x33)), 1);
	if (FD_FZ) {
		FD_I(V + 0x39, 2);
		FD_I(V + 0x3b, 2); wa->w.l += 1;
		FD_I(V + 0x3d, 4); wa->w.l = fd_and16(c, wa->w.l, 0x0f);
		FD_I(V + 0x41, 7); fd_w16(c, fd_ad(V + 0x41), wa->w.l);
		FD_I(V + 0x46, 2); fd_sub16(c, wa->w.l, 7);
		if (c->m_sr.b.l & (F_C | F_Z)) {
			FD_I(V + 0x48, 5); FD_J(V + 0x51, V + 0x4a);
		} else {
			FD_I(V + 0x48, 2);
			FD_I(V + 0x4a, 3); bc->w.l = 0x10;
			FD_I(V + 0x4d, 2); bc->w.l = fd_sub16(c, bc->w.l, wa->w.l);
			FD_I(V + 0x4f, 2); wa->w.l = bc->w.l;
		}
		FD_I(V + 0x51, 3); bc->w.l = 0x0f;
		FD_I(V + 0x54, 3); wa->b.l = fd_and8(c, wa->b.l, 0x0f);
		if (FD_FZ) {
			FD_I(V + 0x57, 5); FD_J(V + 0x5b, V + 0x59);
		} else {
			FD_I(V + 0x57, 2);
			const int n = wa->b.l;   // (1..15 here)
			FD_I(V + 0x59, 3 + (n >> 2)); bc->w.l = fd_sla16(c, bc->w.l, n);
		}
		FD_I(V + 0x5b, 4); bc->w.l = fd_sra16(c, bc->w.l, 4);
		FD_I(V + 0x5e, 3); FD_PUSH16(bc->w.l);
		FD_I(V + 0x5f, 5); FD_J(V + 0x77, V + 0x61);
	} else {
		FD_I(V + 0x39, 5); FD_J(V + 0x61, V + 0x3b);
		FD_I(V + 0x61, 2); wa->w.l += 1;
		FD_I(V + 0x63, 4); wa->w.l = fd_and16(c, wa->w.l, 0x07ff);
		FD_I(V + 0x67, 7); fd_w16(c, fd_ad(V + 0x67), wa->w.l);
		FD_I(V + 0x6c, 2); bc->w.l = 0;
		FD_I(V + 0x6e, 3); fd_bit(c, wa->w.l, 10);
		if (FD_FZ) {
			FD_I(V + 0x71, 5); FD_J(V + 0x76, V + 0x73);
		} else {
			FD_I(V + 0x71, 2);
			FD_I(V + 0x73, 3); bc->w.l = 0x0f;
		}
		FD_I(V + 0x76, 3); FD_PUSH16(bc->w.l);
	}
	FD_I(V + 0x77, 10); FD_PUSH32(V + 0x7a); FD_J(S, V + 0x7a);
	// QS: port B's high nibble from the word pushed (as S)
	FD_I(S, 5); de->b.l = tlcs900_rd8(c, 0x1f);
	FD_I(S + 0x03, 5); wa->w.l = fd_r16(c, sp + 4);
	FD_I(S + 0x06, 4); wa->w.l = fd_sla16(c, wa->w.l, 4);
	FD_I(S + 0x09, 2); wa->w.l = (uint16_t)~wa->w.l; c->m_sr.b.l |= F_H | F_N;
	FD_I(S + 0x0b, 3); wa->b.l = fd_and8(c, wa->b.l, 0xf0);
	FD_I(S + 0x0e, 2); bc->b.l = wa->b.l;
	FD_I(S + 0x10, 3); de->b.l = fd_and8(c, de->b.l, 0x0f);
	FD_I(S + 0x13, 2); de->b.l = fd_or8(c, de->b.l, bc->b.l);
	FD_I(S + 0x15, 5); tlcs900_wr8(c, 0x1f, de->b.l);
	FD_I(S + 0x18, 9); t = fd_r32(c, sp); sp += 4; FD_J(t, S + 0x19);
	if (t != V + 0x7a)
		FD_STOP(t);
	FD_I(V + 0x7a, 2); sp += 2;
	FD_I(V + 0x7c, 5); FD_PUSH16(0x0000);
	FD_I(V + 0x7f, 5); FD_PUSH16(0x0083);
	FD_I(V + 0x82, 10); FD_PUSH32(V + 0x85); FD_J(s_lc_pc, V + 0x85);
	goto lc;
v85:   // inc 4,XSP; ld A,(..); cp A,0; jr LE; ld A,(state); the second command's parameter; push 0x12; calr
	FD_I(V + 0x85, 2); sp += 4;
	FD_I(V + 0x87, 7); wa->b.l = fd_r8(c, fd_ad(V + 0x87));
	FD_I(V + 0x8c, 2); fd_sub8(c, wa->b.l, 0);
	if (!((((c->m_sr.b.l >> 7) ^ (c->m_sr.b.l >> 2)) & 1) || FD_FZ))   // (LE)
		FD_STOP(V + 0x8e);
	FD_I(V + 0x8e, 5); FD_J(V + 0x99, V + 0x90);
	FD_I(V + 0x99, 7); wa->b.l = fd_r8(c, fd_ad(V + 0x99));
	FD_I(V + 0x9e, 2); fd_sub8(c, wa->b.l, 0);
	if (FD_FZ) {
		FD_I(V + 0xa0, 5); FD_J(V + 0xa7, V + 0xa2);
	} else {
		FD_I(V + 0xa0, 2);
		FD_I(V + 0xa2, 3); hl->b.l = fd_and8(c, hl->b.l, 0x03);
		if (!FD_FZ) {
			FD_I(V + 0xa5, 5); FD_J(V + 0xab, V + 0xa7);
			goto vab;
		}
		FD_I(V + 0xa5, 2);
	}
	FD_I(V + 0xa7, 2); fd_sub8(c, wa->b.l, 1);
	if (FD_FZ) {
		FD_I(V + 0xa9, 5); FD_J(V + 0xb0, V + 0xab);
		FD_I(V + 0xb0, 5); FD_PUSH16(0x0000);
	} else {
		FD_I(V + 0xa9, 2);
vab:
		FD_I(V + 0xab, 5); FD_PUSH16(0x0001);
		FD_I(V + 0xae, 5); FD_J(V + 0xb3, V + 0xb0);
	}
	FD_I(V + 0xb3, 5); FD_PUSH16(0x0012);
	FD_I(V + 0xb6, 10); FD_PUSH32(V + 0xb9); FD_J(s_lc_pc, V + 0xb9);
	goto lc;
vb9:
	FD_I(V + 0xb9, 2); sp += 4;
	FD_I(V + 0xbb, 9); t = fd_r32(c, sp); sp += 4; FD_J(t, V + 0xbc);
	if (t == Z2 + 0x03) {   // (stopped: jrl T,H)
		FD_I(Z2 + 0x03, 5); FD_J(H, Z2 + 0x06);
		goto head;
	}
	if (t != P + 0xdf)
		FD_STOP(t);
	// lda XHL,..; lda XDE,XHL+8; lda XBC,XHL+4; ld WA,(XBC); cp WA,(XDE); jrl Z,H (else the ramp: the interpreter's)
	FD_I(P + 0xdf, 7); hl->d = fd_ad(P + 0xdf);
	FD_I(P + 0xe4, 5); de->d = hl->d + 8;
	FD_I(P + 0xe7, 5); bc->d = hl->d + 4;
	FD_I(P + 0xea, 4); wa->w.l = fd_r16(c, bc->d);
	FD_I(P + 0xec, 4); fd_sub16(c, wa->w.l, fd_r16(c, de->d));
	if (!FD_FZ)
		FD_STOP(P + 0xee);
	FD_I(P + 0xee, 5); FD_J(H, P + 0xf1);
	goto head;

pass_b:   // the byte pass (as fd_run's, the end: jrl NC,H)
	FD_I(P + 0x164, 6); fd_w8(c, sp + 0x10, 1);
	FD_I(P + 0x168, 7); wa->d = fd_r32(c, sp + 4);
	FD_I(P + 0x16b, 7); fd_sub32(c, wa->d, fd_r32(c, sp + 8));
	if (!FD_FC) {
		FD_I(P + 0x16e, 5); FD_J(H, P + 0x171);
		goto head;
	}
	FD_I(P + 0x16e, 2);
	FD_I(P + 0x171, 5); hl->b.l = tlcs900_rd8(c, 0x1e);
	FD_I(P + 0x174, 3); hl->b.l &= (uint8_t)~0x08;
	FD_I(P + 0x177, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(P + 0x17a, 9); bc->d = fd_r32(c, fd_ad(P + 0x17a));
	FD_I(P + 0x17f, 7); de->d = fd_r32(c, sp + 4);
	FD_I(P + 0x182, 4); wa->d = 1;
	FD_I(P + 0x184, 11); fd_w32(c, sp + 4, fd_add32(c, fd_r32(c, sp + 4), wa->d));
	FD_I(P + 0x187, 7); de->d = fd_add32(c, de->d, fd_r32(c, sp + 0x0c));
	FD_I(P + 0x18a, 4); wa->b.l = fd_r8(c, de->d);
	FD_I(P + 0x18c, 3); wa->w.l &= 0xff;
	FD_I(P + 0x18e, 5); fd_w16(c, bc->d + 0x30, wa->w.l);
	FD_I(P + 0x191, 3); hl->b.l &= (uint8_t)~0x04;
	FD_I(P + 0x194, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(P + 0x197, 3); hl->b.l |= 0x04;
	FD_I(P + 0x19a, 5); tlcs900_wr8(c, 0x1e, hl->b.l);
	FD_I(P + 0x19d, 5); FD_J(H, P + 0x1a0);
	PROF(s10_prof.fd_byte++);
	goto head;

lc:   // the LC82310 routine's call (as fd_run's)
	if (cl + LC_MAX_CLOCKS >= q)
		FD_STOP(s_lc_pc);
	c->m_xssp.d = sp;
	{
		const uint32_t seg = lc_body(c, adp, &cl, &ad, &adl, &t);
		last = 9;
		sp = c->m_xssp.d;
		pfrom = s_lc_pc + seg;
		pend = s_lc_pc + s_lc_var[s_lc_v].len;
		pclear = 1;
		from = t;
		clear = 1;
	}
	PROF(s10_prof.lc_whole++);
	if (t == V + 0x85)
		goto v85;
	if (t == V + 0xb9)
		goto vb9;
	FD_STOP(t);

out:
	c->m_xssp.d = sp;
	if (!cl)
		return 0;
	if (adp)
		tlcs900_hle_ad(c, ad, adl);
	tlcs900_hle_advance(c, cl, adp);
	c->m_cycles = last;
	if (stop == from && clear) {
		tlcs900_fetch(c, pfrom, pend - 1, pclear);
		c->m_pc.d = stop;
		c->m_prefetch_clear = 1;
	} else
		tlcs900_fetch(c, from, stop - 1, clear);
	c->m_wchg++;
	return 1;
}
#undef FD_I
#undef FD_J
#undef FD_STOP
#undef FD_PUSH16
#undef FD_PUSH32
#undef FD_FZ
#undef FD_FC

// (tlcs900 hle) the LC82310 routine's range or the feed loop's
static int p3_hle(void *user, tlcs900 *c)
{
	if (s_pw_run) {   // (writes held: the native routines' code and stack must not meet them; the feed loops' data
		              // accesses put the writes in at their places, fd_pw)
		if (pw_meets(s_lc_pc, s_lc_var[s_lc_v].len))
			return 0;
		if (c->m_pc.d - c->hle_pc < c->hle_len)
			return pw_meets(c->m_xssp.d, 8) ? 0 : lc_hle(user, c);
		const uint32_t *at = s_fd_at[FD_H] ? s_fd_at : s_fq_at;
		const int na = s_fd_at[FD_H] ? 12 : 8;
		uint32_t lo = 0xffffffffu, hi = 0;
		for (int i = 0; i < na; i++)
			if (at[i]) {
				lo = at[i] < lo ? at[i] : lo;
				hi = at[i] > hi ? at[i] : hi;
			}
		if (!hi || pw_meets(lo, hi - lo + 0x200) || pw_meets(c->m_xssp.d - 0x100, 0x140))
			return 0;
		return s_fd_at[FD_H] ? fd_run(c) : fq_run(c);
	}
	if (c->m_pc.d - c->hle_pc < c->hle_len)
		return lc_hle(user, c);
	return s_fd_at[FD_H] ? fd_run(c) : s_fq_at[FQ_H] ? fq_run(c) : 0;
}

#ifndef VITA
// RBX_S10_MCUHASH=1: the TMP95C061's state (but the operand scratch: m_op, m_ea1/2, m_imm1/2, m_dummy), the
// board's MEM(P3) part and the decoder's control a line each VBLANK (to compare a run with the native routine
// against one without, RBX_S10_NOHLE=1)
static void lc_hash_line(void)
{
	static int f;
	uint32_t h = 2166136261u;
	const uint8_t *p = (const uint8_t *)s_mcu;
	for (size_t i = TLCS900_STATE_OFFSET; i < sizeof(tlcs900); i++) {
		if ((i >= offsetof(tlcs900, m_dummy) && i < offsetof(tlcs900, m_cycles)))
			continue;
		h = (h ^ p[i]) * 16777619u;
	}
	const uint32_t h1 = h;
	p = (const uint8_t *)s_p3;
	for (size_t i = 0; i < offsetof(S10P3, received_byte) + 1; i++)
		h = (h ^ p[i]) * 16777619u;
	p = (const uint8_t *)s_mp3 + offsetof(lc82310_t, mp3data_count);
	for (size_t i = 0; i < offsetof(lc82310_t, rs_pos) - offsetof(lc82310_t, mp3data_count); i++)
		h = (h ^ p[i]) * 16777619u;
	fprintf(stderr, "s10 mcu f%d pc %06x %08x %08x\n", ++f, s_mcu->m_pc.d, h1, h);
}
#endif

// the PS1's side: 0x1f300000-0x1f33ffff (MAME namcos10_memp3_map_inner)
static uint16_t p3_r16(uint32_t a)
{
	exio_sync();
	if (a >= 0x1f320000u) {   // ram_r
		const uint32_t w = ((uint32_t)s_p3->ram_bank * 0x10000u + ((a - 0x1f320000u) >> 1)) & (P3_RAM / 2 - 1);
		return (uint16_t)(s_p3_ram[2 * w] | (s_p3_ram[2 * w + 1] << 8));
	}
	switch (a) {
	case 0x1f300006u: return (uint16_t)!s_p3->subcomm_busy;   // subcomm_busy_r
	case 0x1f30000eu: return 1;                               // unk_status1_r: the program can be uploaded
	}
	return 0;
}

static void p3_w16(uint32_t a, uint16_t d)
{
	if (a >= 0x1f320000u) {   // ram_w
		const uint32_t w = ((uint32_t)s_p3->ram_bank * 0x10000u + ((a - 0x1f320000u) >> 1)) & (P3_RAM / 2 - 1);
		const unsigned pa = rbx_prof_enter(S10_PA_P3W);
		p3_ram_w(2 * w, d);
		rbx_prof_leave(pa);
		return;
	}
	exio_sync();
	switch (a) {
	case 0x1f300000u:   // firmware_write_w: 1 resets the TMP95C061 (and lets it run)
		if (d == 1) {
			tlcs900_reset(s_mcu);
			b->exio_run = 1;
			b->exio_owed = 0;
			lc_find();
		}
		return;
	case 0x1f300006u:   // subcomm_int_w: the commands are taken at INT5
		tlcs900_set_input(s_mcu, TLCS900_INT5, 1);
		s_p3->subcomm_busy = 1;
		return;
	case 0x1f30000cu:
		s_p3->ram_bank = d;
		return;
	}
}

int s10_mp3_render(int32_t *mix, int n, uint32_t rate)
{
	if (!s_mp3)
		return 0;
	pw_flush();   // (the decoder as the last write's sync left it)
#ifndef VITA
	// diagnostics (RBX_S10_MP3=1: a line a second, the decoder's buffer, rate, gains, stream flag, the TMP95C061's PC;
	// RBX_S10_MP3=2: the MP3 decoder muted)
	static int dbg = -1, f;
	if (dbg < 0)
		dbg = getenv("RBX_S10_MP3") ? atoi(getenv("RBX_S10_MP3")) : 0;
	if (dbg == 2)
		return 1;
	if ((dbg == 4 || dbg == 5) && !s_pch) {
		s_pch = (uint32_t *)calloc(0x10001, sizeof(uint32_t));
		if (dbg == 5)   // (RBX_S10_MP3=5: the instructions interpreted counted, the run as usual)
			tlcs900_pch = s_pch;
	}
	if ((dbg == 4 || dbg == 5) && ++f % 600 == 0 && s_pch) {   // (the 40 most counted PCs, then counts cleared)
		for (int k = 0; k < (dbg == 5 ? 400 : 40); k++) {
			uint32_t bi = 0;
			for (uint32_t i = 1; i <= 0x10000; i++)
				if (s_pch[i] > s_pch[bi])
					bi = i;
			fprintf(stderr, "s10 pch f%d %06x %u\n", f, bi == 0x10000 ? 0 : 0xff0000 + bi, s_pch[bi]);
			s_pch[bi] = 0;
		}
		memset(s_pch, 0, 0x10001 * sizeof(uint32_t));
	}
	if (dbg == 6 && ++f == (getenv("RBX_S10_TRACEF") ? atoi(getenv("RBX_S10_TRACEF")) : 3000))
		// (RBX_S10_MP3=6: a trace of the interpreted instructions from frame RBX_S10_TRACEF)
		tlcs900_trace_n = getenv("RBX_S10_TRACEN") ? atoi(getenv("RBX_S10_TRACEN")) : 30000;
	if (dbg == 3 && ++f == 3000) {   // (RBX_S10_MP3=3: the TMP95C061's RAM into out/p3ram.bin at frame 3000)
		FILE *fp = fopen("out/p3ram.bin", "wb");
		if (fp) {
			fwrite(s_p3_ram, 1, P3_RAM, fp);
			fclose(fp);
		}
	}
	if (dbg == 1 && ++f % 60 == 0)
		fprintf(stderr, "s10 mp3 f%d: buf %u, samples %d, rate %u ch %d, gain %.3f %.3f, stream %d, run %d pc %06x, "
		        "trun %02x ad %d dma %02x%02x%02x%02x\n", f,
		        s_mp3->mp3data_count, s_mp3->sample_count, s_mp3->frame_sample_rate, s_mp3->frame_channels,
		        s_mp3->gain[0], s_mp3->gain[1], s_p3->stream_available, b->exio_run, s_mcu->m_pc.d, s_mcu->m_trun,
		        s_mcu->m_ad_cycles_left, s_mcu->m_dma_vector[0], s_mcu->m_dma_vector[1], s_mcu->m_dma_vector[2],
		        s_mcu->m_dma_vector[3]);
#endif
	if (s_mp3_off)
		return 1;
	const uint64_t t0 = s10_prof_on ? s10_prof_ns() : 0;
	const unsigned pa = rbx_prof_enter(S10_PA_MP3);
	lc82310_render(s_mp3, mix, n, rate);
	rbx_prof_leave(pa);
	PROF(s10_prof.mp3_ns += s10_prof_ns() - t0);
	return 1;
}

// ---- MEM(M): the 28F640J5 (MAME intelfsh16_device, Intel 0x89 / 0x15), its 64 KB blocks written copied out ----
static uint8_t *flash_block(uint32_t blk, int write)
{
	if (blk == (FLASH_NV_LO >> 16) || blk == (FLASH_NV_LO >> 16) + 1)
		return s_flash_nv + ((blk << 16) - FLASH_NV_LO);
	if (s_flash_blk[blk])
		return s_flash_blk[blk];
	if (!write)
		return s_cfg.nand + ((size_t)blk << 16);
	uint8_t *p = (uint8_t *)malloc(0x10000);
	if (!p)
		return NULL;
	memcpy(p, s_cfg.nand + ((size_t)blk << 16), 0x10000);
	s_flash_blk[blk] = p;
	if (!s_logged++)
		rbx_log("namcos10: flash block %06x written (not kept in the .nv)", blk << 16);
	return p;
}

static uint16_t flash_word(uint32_t a)
{
	const uint32_t o = (a & (FLASH_WORDS - 1)) * 2;
	const uint8_t *p = flash_block(o >> 16, 0) + (o & 0xffff);
	return (uint16_t)(p[0] | (p[1] << 8));
}

static void flash_put(uint32_t a, uint16_t d)
{
	const uint32_t o = (a & (FLASH_WORDS - 1)) * 2;
	uint8_t *p = flash_block(o >> 16, 1);
	if (!p)
		return;
	p += o & 0xffff;
	p[0] = (uint8_t)d;
	p[1] = (uint8_t)(d >> 8);
	if (o >= FLASH_NV_LO && o < FLASH_NV_LO + FLASH_NV_SIZE)
		s_nv_dirty = 1;
}

static void flash_tick(void)   // (MAME's delay timer: the erase done a second later)
{
	if (b->fl_erase_busy && psxRegs.cycle - b->fl_erase_cycle >= (uint32_t)PSXCLK) {
		b->fl_erase_busy = 0;
		if (b->fl_mode == FM_READSTATUS)
			b->fl_status = 0x80;
	}
}

static uint16_t flash_read(uint32_t a)
{
	flash_tick();
	switch (b->fl_mode) {
	case FM_READSTATUS:
	case FM_WRITEBUFFER2:
		return b->fl_status;
	case FM_WRITEBUFFER1:
		return 0x80;
	case FM_READID:
		switch (a & 0xff) {
		case 0: return 0x89;
		case 1: return 0x15;
		case 3: return b->fl_master_lock ? 1 : 0;
		}
		return 0;
	case FM_WRITEPART1:
	case FM_CLEARPART1:
	case FM_SETMASTER:
		return 0;   // (MAME: no data in these modes)
	}
	return flash_word(a);
}

static void flash_write(uint32_t a, uint16_t d)
{
	flash_tick();
	switch (b->fl_mode) {
	case FM_NORMAL:
	case FM_READSTATUS:
	case FM_READID:
		switch (d & 0xff) {
		case 0xf0: case 0xff: b->fl_mode = FM_NORMAL; break;
		case 0x90: b->fl_mode = FM_READID; break;
		case 0x40: case 0x10: b->fl_mode = FM_WRITEPART1; break;
		case 0x50: b->fl_status = 0x80; b->fl_mode = FM_READSTATUS; break;
		case 0x20: b->fl_mode = FM_CLEARPART1; break;
		case 0x60: b->fl_mode = FM_SETMASTER; break;
		case 0x70: b->fl_mode = FM_READSTATUS; break;
		case 0xe8: b->fl_mode = FM_WRITEBUFFER1; break;
		}
		break;
	case FM_WRITEPART1:
		flash_put(a, d);
		b->fl_status = 0x80;
		b->fl_mode = FM_READSTATUS;
		break;
	case FM_CLEARPART1:
		if ((d & 0xff) == 0xd0) {
			const uint32_t blk = ((a & (FLASH_WORDS - 1)) * 2) >> 16;
			uint8_t *p = flash_block(blk, 1);
			if (p)
				memset(p, 0xff, 0x10000);
			if ((blk << 16) >= FLASH_NV_LO && (blk << 16) < FLASH_NV_LO + FLASH_NV_SIZE)
				s_nv_dirty = 1;
			b->fl_erase_busy = 1;
			b->fl_erase_cycle = psxRegs.cycle;
			b->fl_status = 0x00;
			b->fl_mode = FM_READSTATUS;
		}
		break;
	case FM_SETMASTER:
		if ((d & 0xff) == 0xf1)
			b->fl_master_lock = 1;
		else if ((d & 0xff) == 0xd0)
			b->fl_master_lock = 0;
		b->fl_mode = FM_READSTATUS;
		break;
	case FM_WRITEBUFFER1:
		b->fl_wb_count = (d > 0xf ? 0xf : d) + 1;
		b->fl_status = 0x80;
		b->fl_mode = FM_WRITEBUFFER2;
		b->fl_byte_count = 0;
		break;
	case FM_WRITEBUFFER2:
		if (b->fl_byte_count < b->fl_wb_count) {
			if (b->fl_byte_count == 0)
				b->fl_wb_start = a;
			if (a >= b->fl_wb_start + (uint32_t)b->fl_wb_count) {
				b->fl_status = 0x30;
				b->fl_mode = FM_READSTATUS;
			} else
				b->fl_wb[b->fl_byte_count++] = d;
		} else {
			if ((d & 0xff) == 0xd0) {
				for (int i = 0; i < b->fl_wb_count; i++)
					flash_put(b->fl_wb_start + (uint32_t)i, b->fl_wb[i]);
				b->fl_status = 0x80;
			} else
				b->fl_status = 0x30;
			b->fl_mode = FM_READSTATUS;
		}
		break;
	}
}

// MAME namcos10_memm_state::range_r / nand_w / bank_r / bank_w
static uint16_t memm_range_r(uint32_t offset)
{
	if (b->bank_direct == 0)
		return flash_read(0x100000u * b->bank_idx + offset);
	// the ROM regions (the flash's region as loaded: MAME reads "nand" here, not the flash device)
	const uint8_t *rgn = b->bank_idx < 0x10 ? s_cfg.nand : s_cfg.data;
	const uint32_t size = b->bank_idx < 0x10 ? s_cfg.nand_size : s_cfg.data_size;
	const size_t o = (size_t)0x200000 * (b->bank_idx < 0x10 ? b->bank_idx : b->bank_idx - 0x10) + (size_t)offset * 2;
	uint16_t data = rgn && o + 1 < size ? (uint16_t)(rgn[o] | (rgn[o + 1] << 8)) : 0;
	PROF(s10_prof.memm_words++);
	if (b->crypt.active) {
		PROF(s10_prof.dec_words++);
		return ns10_crypt_decrypt(&b->crypt, s_m, s_cfg.nl, s_cfg.nl_size, data);
	}
	if (b->bank_idx < 0x10)
		data = unscramble(data ^ 0xaaaa);
	return data;
}

// ---- MEM(N): the K9F2808U0B NANDs (MAME nand_device) ----
static void nand_command(int i, uint8_t data)
{
	S10Nand *n = &b->nand[i];
	switch (data) {
	case 0xff:
		n->mode = NM_INIT;
		n->pointer_mode = PM_A;
		n->status = (uint8_t)((n->status & 0x80) | 0x40);
		n->acc_status = 0;
		n->mode_3065 = 0;
		break;
	case 0x00:
		n->mode = NM_READ;
		n->pointer_mode = PM_A;
		n->addr_load_ptr = 0;
		break;
	case 0x01:
		n->mode = NM_READ;
		n->pointer_mode = PM_B;
		n->addr_load_ptr = 0;
		break;
	case 0x50:
		n->mode = NM_READ;
		n->pointer_mode = PM_C;
		n->addr_load_ptr = 0;
		break;
	case 0x80:
		n->mode = NM_PROGRAM;
		n->addr_load_ptr = 0;
		n->program_count = 0;
		memset(n->pagereg, 0xff, NAND_PAGE);
		break;
	case 0x10:
	case 0x15:
		if (n->mode != NM_PROGRAM && n->mode != NM_RDI)
			n->mode = NM_INIT;
		else {
			n->status = (uint8_t)((n->status & 0x80) | n->acc_status);
			if ((uint32_t)n->page_addr < s_nand_pages[i] && !nand_has(i)) {
				if (!s_logged++)   // (a NAND without a ROM: MAME's is blank and kept; not here)
					rbx_log("namcos10: blank nand%d page %x written (dropped)", i, n->page_addr);
			} else if ((uint32_t)n->page_addr < s_nand_pages[i]) {
				uint8_t *p = nand_blk_w(i, (uint32_t)n->page_addr >> 5);
				if (p) {
					p += ((uint32_t)n->page_addr & 31u) * NAND_PAGE;
					for (int k = 0; k < NAND_PAGE; k++)
						p[k] &= n->pagereg[k];
				}
				if (i == 0 && n->page_addr >= 32 && n->page_addr < 64)
					s_nv_dirty = 1;
				else if (!s_logged++)
					rbx_log("namcos10: nand%d page %x written (not kept in the .nv)", i, n->page_addr);
			}
			n->status |= 0x40;
			n->acc_status = data == 0x15 ? (uint8_t)(n->status & 0x1f) : 0;
			n->mode = NM_INIT;
		}
		break;
	case 0x60:
		n->mode = NM_ERASE;
		n->page_addr = 0;
		n->addr_load_ptr = 0;
		break;
	case 0xd0:
		if (n->mode != NM_ERASE)
			n->mode = NM_INIT;
		else {
			n->status &= 0x80;
			const uint32_t first = (uint32_t)n->page_addr & ~31u;
			if (first < s_nand_pages[i] && !nand_has(i)) {
				if (!s_logged++)
					rbx_log("namcos10: blank nand%d block %x erased (dropped)", i, first >> 5);
			} else if (first < s_nand_pages[i]) {
				uint8_t *p = nand_blk_w(i, first >> 5);
				if (p)
					memset(p, 0xff, NAND_BLOCK);
				if (i == 0 && first == 32)
					s_nv_dirty = 1;
				else if (!s_logged++)
					rbx_log("namcos10: nand%d block %x erased (not kept in the .nv)", i, first >> 5);
			}
			n->status |= 0x40;
			n->mode = NM_INIT;
			if (n->pointer_mode == PM_B)
				n->pointer_mode = PM_A;
		}
		break;
	case 0x70:
		n->mode = NM_READSTATUS;
		break;
	case 0x90:
		n->mode = NM_READID;
		n->addr_load_ptr = 0;
		break;
	case 0x30:
		n->mode = NM_30;   // (one column address cycle)
		break;
	case 0x65:
		if (n->mode != NM_30)
			n->mode = NM_INIT;
		else
			n->mode_3065 = 1;
		break;
	case 0x05:
		if (n->mode != NM_READ && n->mode != NM_RDO)
			n->mode = NM_INIT;
		else {
			n->mode = NM_RDO;
			n->addr_load_ptr = 0;
		}
		break;
	case 0xe0:
		if (n->mode != NM_RDO)
			n->mode = NM_INIT;
		break;
	case 0x85:
		if (n->mode != NM_PROGRAM && n->mode != NM_RDI)
			n->mode = NM_INIT;
		else {
			n->mode = NM_RDI;
			n->addr_load_ptr = 0;
			n->program_count = 0;
		}
		break;
	default:
		n->mode = NM_INIT;
		break;
	}
}

static void nand_address(int i, uint8_t data)
{
	S10Nand *n = &b->nand[i];
	switch (n->mode) {
	case NM_READ:
	case NM_PROGRAM:
		if (n->addr_load_ptr == 0) {
			n->page_addr = 0;
			switch (n->pointer_mode) {   // (one column address cycle)
			case PM_A: n->byte_addr = data; break;
			case PM_B: n->byte_addr = data + 256; n->pointer_mode = PM_A; break;
			case PM_C: n->byte_addr = n->mode_3065 ? (data & 0x0f) + 256 : (data & 0x0f) + 512; break;
			}
		} else if (n->addr_load_ptr < 3) {
			const int s = (n->addr_load_ptr - 1) * 8;
			n->page_addr = (int32_t)(((uint32_t)n->page_addr & ~(0xffu << s)) | ((uint32_t)data << s));
		}
		n->addr_load_ptr++;
		break;
	case NM_ERASE:
		if (n->addr_load_ptr < 2) {
			const int s = n->addr_load_ptr * 8;
			n->page_addr = (int32_t)(((uint32_t)n->page_addr & ~(0xffu << s)) | ((uint32_t)data << s));
		}
		n->addr_load_ptr++;
		break;
	case NM_RDI:
	case NM_RDO:
		if (n->addr_load_ptr < 1)
			n->byte_addr = (int32_t)(((uint32_t)n->byte_addr & ~0xffu) | data);
		n->addr_load_ptr++;
		break;
	case NM_READID:
		if (n->addr_load_ptr == 0)
			n->byte_addr = data;
		n->addr_load_ptr++;
		break;
	}
}

static uint8_t nand_data_byte(int i)
{
	S10Nand *n = &b->nand[i];
	uint8_t r = 0;
	switch (n->mode) {
	case NM_READ:
	case NM_RDO:
		if (!n->mode_3065) {
			if (n->byte_addr < NAND_PAGE && (uint32_t)n->page_addr < s_nand_pages[i] && nand_has(i))
				nbt_page(i, (uint32_t)n->page_addr);
			r = n->byte_addr < NAND_PAGE && (uint32_t)n->page_addr < s_nand_pages[i] && nand_has(i) ?
				nand_blk(i, (uint32_t)n->page_addr >> 5)[((uint32_t)n->page_addr & 31u) * NAND_PAGE +
				                                         (uint32_t)n->byte_addr] : 0xff;
		} else
			r = 0xff;
		n->byte_addr++;   // (no sequential row read)
		break;
	case NM_READSTATUS:
		r = n->status & 0xc1;
		break;
	case NM_READID:
		r = n->byte_addr == 0 ? 0xec : n->byte_addr == 1 ? 0x73 : 0;
		n->byte_addr++;
		break;
	}
	return r;
}

static void nand_data_put(int i, uint8_t data)
{
	S10Nand *n = &b->nand[i];
	if (n->mode != NM_PROGRAM && n->mode != NM_RDI)
		return;
	if (n->program_count++ < NAND_PAGE && n->byte_addr < NAND_PAGE)
		n->pagereg[n->byte_addr] = data;
	n->byte_addr++;
	if (n->byte_addr == NAND_PAGE)
		n->byte_addr = n->pointer_mode != PM_C ? 0 : 512;
}

// (a NAND of the machine: its ROM, or blank when the set has none for it, as MAME's device without a region)
static int nand_here(void) { return b->nand_dev < 16 && s_nand_pages[b->nand_dev]; }

// MAME namcos10_memn_state::nand_data_r
static uint16_t memn_data_r(void)
{
	if (!nand_here())
		return 0xffff;
	const int i = (int)b->nand_dev;
	S10Nand *n = &b->nand[i];
	uint16_t data;
	if ((n->mode == NM_READ || n->mode == NM_RDO) && !n->mode_3065 && (uint32_t)n->byte_addr + 1 < NAND_PAGE &&
	    (uint32_t)n->page_addr < s_nand_pages[i] && nand_has(i)) {   // (both bytes in the page: nand_data_byte twice)
		nbt_page(i, (uint32_t)n->page_addr);
		const uint8_t *p = nand_blk(i, (uint32_t)n->page_addr >> 5) + ((uint32_t)n->page_addr & 31u) * NAND_PAGE +
		                   (uint32_t)n->byte_addr;
		data = (uint16_t)(p[0] << 8 | p[1]);
		n->byte_addr += 2;
	} else {
		data = (uint16_t)(nand_data_byte(i) << 8);
		data |= nand_data_byte(i);
	}
	PROF(s10_prof.nand_words++);
	if (b->crypt.active) {
		PROF(s10_prof.dec_words++);
		return ns10_crypt_decrypt(&b->crypt, s_m, s_cfg.nl, s_cfg.nl_size, data);
	}
	if (i == 0 && (((b->nand_address >> 8) & 0xffff) >> 5) < 2)   // (blocks 0 and 1: plain)
		return data;
	return unscramble(data ^ 0xaaaa);
}

// memn_data_r for up to n words into ram (little-endian words) while both bytes of each stay in the page being read;
// the words done (0: not such a read, memn_data_r's single word)
static uint32_t memn_data_run(uint8_t *ram, uint32_t n)
{
	if (!nand_here())
		return 0;
	const int i = (int)b->nand_dev;
	S10Nand *nd = &b->nand[i];
	if ((nd->mode != NM_READ && nd->mode != NM_RDO) || nd->mode_3065 || (uint32_t)nd->byte_addr + 1 >= NAND_PAGE ||
	    (uint32_t)nd->page_addr >= s_nand_pages[i] || !nand_has(i))
		return 0;
	const uint32_t left = (NAND_PAGE - (uint32_t)nd->byte_addr) / 2;
	if (n > left)
		n = left;
	nbt_page(i, (uint32_t)nd->page_addr);
	const uint8_t *p = nand_blk(i, (uint32_t)nd->page_addr >> 5) + ((uint32_t)nd->page_addr & 31u) * NAND_PAGE +
	                   (uint32_t)nd->byte_addr;
	nd->byte_addr += 2 * n;
	PROF(s10_prof.nand_words += n; s10_prof.nand_run += n);
	if (b->crypt.active) {
		PROF(s10_prof.dec_words += n);
		for (uint32_t k = 0; k < n; k++, p += 2) {
			const uint16_t w = ns10_crypt_decrypt(&b->crypt, s_m, s_cfg.nl, s_cfg.nl_size, (uint16_t)(p[0] << 8 | p[1]));
			ram[2 * k] = (uint8_t)w;
			ram[2 * k + 1] = (uint8_t)(w >> 8);
		}
	} else if (i == 0 && (((b->nand_address >> 8) & 0xffff) >> 5) < 2) {   // (blocks 0 and 1: plain)
		for (uint32_t k = 0; k < n; k++, p += 2) {
			ram[2 * k] = p[1];
			ram[2 * k + 1] = p[0];
		}
	} else if (s_unscr_on) {   // (two words a step, the next lines asked for ahead)
		uint32_t k = 0;
		for (; k + 2 <= n; k += 2, p += 4) {
			__builtin_prefetch(p + 128);
			__builtin_prefetch(ram + 2 * k + 128, 1);
			const uint32_t w = (uint32_t)(s_unscr_b[0][p[0]] | s_unscr_b[1][p[1]]) |
			                   (uint32_t)(s_unscr_b[0][p[2]] | s_unscr_b[1][p[3]]) << 16;
			uint8_t *d = ram + 2 * k;
			d[0] = (uint8_t)w;
			d[1] = (uint8_t)(w >> 8);
			d[2] = (uint8_t)(w >> 16);
			d[3] = (uint8_t)(w >> 24);
		}
		if (k < n) {
			const uint16_t w = (uint16_t)(s_unscr_b[0][p[0]] | s_unscr_b[1][p[1]]);
			ram[2 * k] = (uint8_t)w;
			ram[2 * k + 1] = (uint8_t)(w >> 8);
		}
	} else {
		for (uint32_t k = 0; k < n; k++, p += 2) {
			const uint16_t w = unscramble((uint16_t)(p[0] << 8 | p[1]) ^ 0xaaaa);
			ram[2 * k] = (uint8_t)w;
			ram[2 * k + 1] = (uint8_t)(w >> 8);
		}
	}
	return n;
}

// ---- the main CPU's bus (16 bits wide, as MAME's handlers) ----
static uint16_t board_r16(uint32_t a)
{
	if (a == 0x1f450000u && s_m->mem != S10_MEM_MEMM)   // (the NAND's data: the loads' read, first)
		return memn_data_r();
	if (a >= 0x1fba0000u && a < 0x1fba0020u) {
		switch (a & 0x1e) {
		case 0x00: return s_cfg.port_system >= 0 ? (uint16_t)rbx_port_read(s_cfg.port_system) : 0xffff;
		case 0x02: return exio_ident_r();
		case 0x04: return s_cfg.port_in1 >= 0 ? (uint16_t)rbx_port_read(s_cfg.port_in1) : 0xffff;
		case 0x06: return s_cfg.port_in1 >= 0 ? (uint16_t)(rbx_port_read(s_cfg.port_in1) >> 16) : 0xffff;
		case 0x08: return b->i2c_dev_clock & b->i2c_host_clock & 1;
		case 0x0a: return b->i2c_dev_data & b->i2c_host_data & 1;
		case 0x1a: return b->intr;
		}
		return 0;
	}
	if (s_m->mem == S10_MEM_MEMM) {
		if (a >= 0x1f400000u && a < 0x1f600000u)
			return memm_range_r((a - 0x1f400000u) >> 1);
		if (a >= 0x1fb40000u && a < 0x1fb60000u) {
			b->bank_direct = 1;   // (MAME: "probably not correct but it works as a predictor")
			return 0;
		}
	} else {
		if (a >= 0x1f500000u && a < 0x1f600000u) {
			const uint32_t o = a - 0x1f500000u;
			return (uint16_t)(b->ram[o] | (b->ram[o + 1] << 8));
		}
		if (a >= 0x1f300000u && a < 0x1f340000u && s_p3)
			return p3_r16(a);
		switch (a) {
		case 0x1f400000u: return 0;   // (rnb: ready)
		case 0x1f450000u: return memn_data_r();
		case 0x1f470000u: return b->ctrl_reg;
		}
	}
	if (a >= 0x1fbf0000u && a < 0x1fbf0010u)   // (MAME cdrom_unk_r)
		return 1;
	if (a >= 0x1fe00000u && s_m->io == S10_IO_EXIO)
		return exio_r16(a);
	if (a >= 0x1fc00000u) {
		const uint8_t *r = psxRegs.ptrs.psxR + ((a - 0x1fc00000u) & PSX_ROM_MASK & ~1u);
		return (uint16_t)(r[0] | (r[1] << 8));
	}
	return 0;
}

static void board_w16(uint32_t a, uint16_t d)
{
	if (a >= 0x1fe00000u && s_m->io == S10_IO_EXIO) {
		exio_w16(a, d);
		return;
	}
	if (a >= 0x1fba0000u && a < 0x1fba0020u) {
		switch (a & 0x1e) {
		case 0x02:
			b->exio_ident_bit = 7;
			b->exio_ident_byte = 0;
			return;
		case 0x08:
			b->i2c_host_clock = d;
			i2c_update();
			return;
		case 0x0a:
			b->i2c_host_data = d;
			i2c_update();
			return;
		case 0x12: case 0x14: case 0x16: case 0x18:
			b->intr &= (uint16_t)~(1u << (((a & 0x1e) - 0x12) >> 1));
			return;
		}
		return;
	}
	if (s_m->mem == S10_MEM_MEMM) {
		if (a == 0x1f300000u) {
			ns10_crypt_switch(&b->crypt, s_m, d);
			return;
		}
		if (a >= 0x1f400000u && a < 0x1f600000u) {
			if (b->bank_direct == 0)
				flash_write(0x100000u * b->bank_idx + ((a - 0x1f400000u) >> 1), d);
			return;
		}
		if (a >= 0x1fb40000u && a < 0x1fb60000u) {
			b->bank_idx = (a - 0x1fb40000u) >> 1;
			b->bank_direct = b->bank_idx >= 0x10;
			return;
		}
		return;
	}
	if (a >= 0x1f500000u && a < 0x1f600000u) {
		const uint32_t o = a - 0x1f500000u;
		b->ram[o] = (uint8_t)d;
		b->ram[o + 1] = (uint8_t)(d >> 8);
		return;
	}
	if (a >= 0x1f300000u && a < 0x1f340000u && s_p3) {   // (MEM(P3): 0x1f300000 is the TMP95C061's reset there)
		p3_w16(a, d);
		return;
	}
	switch (a) {
	case 0x1f300000u:
	case 0x1f380000u:
		ns10_crypt_switch(&b->crypt, s_m, d);
		return;
	case 0x1f410000u:
		if (nand_here())
			nand_command((int)b->nand_dev, (uint8_t)d);
		return;
	case 0x1f420000u:
	case 0x1f430000u:
	case 0x1f440000u: {
		const int s = (int)((a - 0x1f420000u) >> 16) * 8;
		if (nand_here())
			nand_address((int)b->nand_dev, (uint8_t)d);
		b->nand_address = (b->nand_address & ~(0xffu << s)) | ((uint32_t)(d & 0xff) << s);
		return;
	}
	case 0x1f450000u:
		if (nand_here()) {
			nand_data_put((int)b->nand_dev, (uint8_t)(d >> 8));
			nand_data_put((int)b->nand_dev, (uint8_t)d);
		}
		return;
	case 0x1f460000u:
		if ((b->ctrl_reg & 4) == 0)
			b->nand_dev = d;
		return;
	case 0x1f470000u:
		b->ctrl_reg = d;
		return;
	}
}

#ifndef VITA
// diagnostics (RBX_S10_LOG): every board access but the RAM's and the program reads
static int s_dbg = -1;
static void dbg(const char *k, uint32_t a, uint32_t v)
{
	if (s_dbg < 0)
		s_dbg = getenv("RBX_S10_LOG") != NULL;
	if (s_dbg && !(a >= 0x1f500000u && a < 0x1f600000u && s_m->mem != S10_MEM_MEMM) && (a < 0x1fc00000u || (a >= 0x1fe00000u && s_m->io == S10_IO_EXIO)) &&
	    a != 0x1fb60000u && a != 0x1fb60002u)
		fprintf(stderr, "s10 %s %08x %04x\n", k, a, v & 0xffff);
}
static uint16_t board_r16_dbg(uint32_t a)
{
	const uint16_t v = board_r16(a);
	if (!(s_m->mem == S10_MEM_MEMM && a >= 0x1f400000u && a < 0x1f600000u))
		dbg("r", a, v);
	return v;
}
static void board_w16_dbg(uint32_t a, uint16_t d)
{
	dbg("w", a, d);
	board_w16(a, d);
}
#define board_r16 board_r16_dbg
#define board_w16 board_w16_dbg
#endif

static uint16_t s10_read16(uint32_t phys) { return board_r16(phys & ~1u); }
static uint8_t s10_read8(uint32_t phys)
{
	const uint16_t v = board_r16(phys & ~1u);
	return (uint8_t)((phys & 1) ? v >> 8 : v);
}
static uint32_t s10_read32(uint32_t phys)
{
	phys &= ~3u;
	const uint32_t lo = board_r16(phys);
	return lo | ((uint32_t)board_r16(phys + 2) << 16);
}
static void s10_write16(uint32_t phys, uint32_t v) { board_w16(phys & ~1u, (uint16_t)v); }
static void s10_write8(uint32_t phys, uint32_t v)
{
	// the RAM keeps the other byte; the registers take the byte in its lane
	if (s_m->mem != S10_MEM_MEMM && phys >= 0x1f500000u && phys < 0x1f600000u) {
		b->ram[phys - 0x1f500000u] = (uint8_t)v;
		return;
	}
	board_w16(phys & ~1u, (uint16_t)((phys & 1) ? (v & 0xff) << 8 : (v & 0xff)));
}
static void s10_write32(uint32_t phys, uint32_t v)
{
	phys &= ~3u;
	board_w16(phys, (uint16_t)v);
	board_w16(phys + 2, (uint16_t)(v >> 16));
}

// ---- the 100 Hz I/O interrupt (MAME io_update_interrupt_callback) ----
static void s10_event(void)
{
	const uint32_t now = psxRegs.cycle;
	if (now - b->timer_last >= IO_TIMER - 8) {
		b->timer_last += IO_TIMER;
		b->intr |= 8;
		raise_irq10();
	}
	int32_t next = (int32_t)(b->timer_last + IO_TIMER - now);
	set_event(PSXINT_S12, next > 0 ? (uint32_t)next : 1);
}

static void s10_vblank(int state)
{
	(void)state;
	exio_sync();
	if (b->exio_busy)
		b->exio_busy--;
	if (s_lc_need && b->exio_run)   // (MEM(P3) running with no upload seen since the attach: a state loaded)
		lc_find();
#ifndef VITA
	if (state)
		s_nbt_vb++;
	{
		static int hash = -1;
		if (hash < 0)
			hash = getenv("RBX_S10_MCUHASH") != NULL;
		if (hash && s_p3)
			lc_hash_line();
	}
#endif
#ifndef VITA
	// diagnostics (RBX_S10_DUMP=n): the main RAM and the BIOS into out/s10ram.bin, out/s10bios.bin at the n-th VBLANK
	static int n;
	const char *e = getenv("RBX_S10_DUMP");
	if (e && state && ++n == atoi(e)) {
		FILE *f = fopen("out/s10ram.bin", "wb");
		if (f) {
			fwrite(psxRegs.ptrs.psxM, 1, PSX_RAM_SIZE, f);
			fclose(f);
		}
		f = fopen("out/s10bios.bin", "wb");
		if (f) {
			fwrite(psxRegs.ptrs.psxR, 1, PSX_ROM_SIZE, f);
			fclose(f);
		}
		fprintf(stderr, "s10 dump at pc %08x\n", psxRegs.pc);
	}
#endif
}

// ---- resets ----
static void s10_mem_reset(void)
{
	uint32_t n = s_cfg.main_size;
	if (n > PSX_ROM_SIZE)
		n = PSX_ROM_SIZE;
	memcpy(psxRegs.ptrs.psxR, s_cfg.main, n);
	rs12_hle_lz_head = 0;
	// the EXIO's registers over the program ROM's last 2 MB (MAME namcos10_map_exio): that part on the handler path
	if (s_m->io == S10_IO_EXIO)
		psxMemMapRead(0x1fe00000u, 0x200000u, NULL);
}

static void s10_cpu_reset(void)
{
	if (s_mcu)
		pw_flush();
	// MAME machine_reset (the RAM, the flash's and NANDs' contents stay)
	b->i2c_dev_clock = b->i2c_dev_data = 1;
	b->i2c_host_clock = b->i2c_host_data = 1;
	b->i2c_prev_clock = b->i2c_prev_data = 1;
	b->i2cp_mode = I2CP_IDLE;
	b->i2c_byte = 0;
	b->i2c_bit = 0;
	b->intr = 0;
	b->exio_ident_bit = b->exio_ident_byte = 0;
	b->exio_ctrl = b->exio_bus_req = 0;   // (MAME device_reset_after_children; its RAM stays)
	b->exio_active = 0;
	b->exio_analog_idx = 0;
	b->exio_run = 0;   // (suspended; MAME resets the CPU device too)
	b->exio_last = psxRegs.cycle;
	b->exio_frac = 0;
	b->exio_owed = 0;
	b->exio_idle_acc = 0;
	b->exio_busy = 0;
	if (s_mcu)
		tlcs900_reset(s_mcu);
	if (s_p3) {   // (MAME namcos10_memp3_state::machine_reset; the LC82310's device reset)
		memset(s_p3_ram, 0, P3_RAM);
		memset(s_p3, 0, sizeof(*s_p3));
		s_p3->unk2_val = 0xffff;
		lc82310_reset(s_mp3);
	}
	ns10_crypt_reset(&b->crypt);
	b->bank_idx = 0;
	b->bank_direct = 0;
	b->fl_mode = FM_NORMAL;
	b->fl_status = 0x80;
	b->fl_erase_busy = 0;
	b->ctrl_reg = 0;
	b->nand_dev = 0;
	b->nand_address = 0;
	for (int i = 0; i < 16; i++) {
		S10Nand *n = &b->nand[i];
		n->mode = NM_INIT;
		n->pointer_mode = PM_A;
		n->page_addr = n->byte_addr = 0;
		n->acc_status = 0;
		n->mode_3065 = 0;
		n->status = 0xc0;
		memset(n->pagereg, 0, sizeof(n->pagereg));
	}
	// SIO1 with nothing attached, as MAME's psxsio after its reset: TX ready + TX empty (pcsx_rearmed's 0x01a5, for the
	// PS1's link cable checks, has bit 5 on: the BIOS's serial routine read it as an error and reset the port forever)
	psxHu16ref(0x1054) = SWAPu16(0x0005);
	b->timer_last = psxRegs.cycle;
	set_event(PSXINT_S12, IO_TIMER);
}

// ---- channel 5: the NANDs' data (MAME pio_dma_read; MEM(M) has nothing on it) ----
static void s10_dma5_done(void)
{
	HW_DMA5_CHCR &= SWAP32(~0x01000000u);
	DMA_INTERRUPT(5);
}

static void s10_dma5(uint32_t madr, uint32_t bcr, uint32_t chcr)
{
	if (s_m->mem != S10_MEM_MEMM) {
		int64_t size = -1;
		if (chcr == 0x01000000u)
			size = bcr;
		else if ((chcr & 0xffbffeffu) == 0x11000000u) {
			const int32_t n = (int32_t)(bcr >> 16);
			size = (int64_t)(n > 1 ? n : 1) * (bcr & 0xffff);
		} else if (chcr == 0x01000200u) {
			uint32_t ba = bcr >> 16;
			if (!ba)
				ba = 0x10000;
			size = (int64_t)(bcr & 0xffff) * ba;
		}
		const uint32_t addr = madr & (PSX_RAM_SIZE - 1) & ~3u;
		const int64_t left = (int64_t)(PSX_RAM_SIZE - addr) / 4;
		if (size > left)
			size = left;
		if (size > 0) {
			const uint64_t t0 = s10_prof_on ? s10_prof_ns() : 0;
			uint8_t *ram = (uint8_t *)psxRegs.ptrs.psxM + addr;
#ifndef VITA
			s_nbt_dma = 1;
#endif
			unsigned pa = rbx_prof_enter(S10_PA_NAND);
			for (int64_t i = 0; i < size * 2;) {
				const uint32_t k = s_nand_run ? memn_data_run(ram + 2 * i, (uint32_t)(size * 2 - i)) : 0;
				if (k) {   // (a run inside the page)
					i += k;
					continue;
				}
				const uint16_t w = memn_data_r();
				ram[2 * i] = (uint8_t)w;
				ram[2 * i + 1] = (uint8_t)(w >> 8);
				i++;
			}
			const uint64_t t1 = s10_prof_on ? s10_prof_ns() : 0;
			rbx_prof_set(S10_PA_CLEAR);
			psxCpu->Clear(addr, (uint32_t)size);
			rbx_prof_leave(pa);
			PROF(s10_prof.dma_n++; s10_prof.dma_words += (uint32_t)size * 2; const uint64_t t2 = s10_prof_ns();
			     s10_prof.dma_ns += t1 - t0; s10_prof.clr_ns += t2 - t1);
#ifndef VITA
			s_nbt_dma = 0;
#endif
		}
	}
	s10_dma5_done();
}

const psx_board_t s10_board = { s10_read8, s10_read16, s10_read32, s10_write8, s10_write16, s10_write32, s10_mem_reset,
	s10_cpu_reset, s10_dma5, s10_dma5_done, s10_event, s10_vblank, 0, 0 };

// ---- save states: the board, the saved flash / NAND block ----
static uint32_t board_size(void) { return (uint32_t)sizeof(S10Board); }
static void board_save(void *dst)
{
	if (s_mcu)
		pw_flush();   // (before any block: the run changes the board, the TMP95C061, its RAM and the decoder)
	memcpy(dst, b, sizeof(S10Board));
}
static void board_load(const void *src)
{
	memcpy(b, src, sizeof(S10Board));
	s_pw_n = s_pw_head = 0;
}
static uint32_t nv_size(void) { return s10_nv_size; }
static void nv_save(void *dst) { memcpy(dst, s10_nv, s10_nv_size); }
static void nv_load(const void *src)
{
	memcpy(s10_nv, src, s10_nv_size);
	s_nv_dirty = 1;
}

// SPU (psx/shim/rs12_spu.c)
#include "psx_spu.h"
// the EXIO's TMP95C061 (EXIO sets only)
static uint32_t mcu_size(void) { return (uint32_t)TLCS900_STATE_SIZE; }
static void mcu_save(void *dst) { memcpy(dst, (uint8_t *)s_mcu + TLCS900_STATE_OFFSET, TLCS900_STATE_SIZE); }
static void mcu_load(const void *src) { memcpy((uint8_t *)s_mcu + TLCS900_STATE_OFFSET, src, TLCS900_STATE_SIZE); }
// MEM(P3): its registers and the TMP95C061's 8 MB RAM, the LC82310
static uint32_t p3_size(void) { return (uint32_t)(sizeof(S10P3) + P3_RAM); }
static void p3_save(void *dst)
{
	memcpy(dst, s_p3, sizeof(S10P3));
	memcpy((uint8_t *)dst + sizeof(S10P3), s_p3_ram, P3_RAM);
}
static void p3_load(const void *src)
{
	memcpy(s_p3, src, sizeof(S10P3));
	memcpy(s_p3_ram, (const uint8_t *)src + sizeof(S10P3), P3_RAM);
}
static uint32_t mp3_size(void) { return (uint32_t)LC82310_STATE_SIZE; }
static void mp3_save(void *dst) { memcpy(dst, (uint8_t *)s_mp3 + LC82310_STATE_OFFSET, LC82310_STATE_SIZE); }
static void mp3_load(const void *src)
{
	lc82310_ahead_drop(s_mp3);
	memcpy((uint8_t *)s_mp3 + LC82310_STATE_OFFSET, src, LC82310_STATE_SIZE);
}
static const S12StateBlock s_blocks[6] = {
	{ board_size, board_save, board_load },
	{ nv_size, nv_save, nv_load },
	{ psx_spu_state_size, psx_spu_state_save, psx_spu_state_load },
	{ mcu_size, mcu_save, mcu_load },
	{ p3_size, p3_save, p3_load },
	{ mp3_size, mp3_save, mp3_load },
};

// ---- attach: the BIOS out of the program ROM (MAME memm_driver_init / init_mrdrilr2, memn_driver_init) ----
static void put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void nand_copy(uint8_t *dst, uint32_t start_page, int len)
{
	const uint8_t *nb = s_cfg.nands[0];
	for (uint32_t page = start_page; page < start_page + (uint32_t)len; page++) {
		const uint32_t address = page * 0x210;
		for (int i = 0; i < 0x200; i += 2, dst += 2) {
			const uint16_t data = (uint16_t)(nb[address + i + 1] | (nb[address + i] << 8));
			put16(dst, unscramble(data ^ 0xaaaa));
		}
	}
}

int s10_attach(const S10Config *cfg)
{
	s_cfg = *cfg;
	s_m = cfg->m;
	b = (S10Board *)calloc(1, sizeof(S10Board));
	if (!b)
		return -1;
	s_nv_dirty = 0;
	s_logged = 0;
	s_unscr_on = 0;
	s_nand_run = getenv("RBX_S10_NONANDRUN") == NULL;
	memset(s_gun, 0, sizeof(s_gun));
	s_exio_ident = s_m->io != S10_IO_EXIO ? 0xff : !strcmp(s_m->machine, "ns10_ptblank3") ? 0x32 : 0x30;
	if (!getenv("RBX_S10_NOTAB")) {   // (the tables: the same words as the loops, a few lookups each)
		for (int v = 0; v < 256; v++) {
			s_unscr[0][v] = unscramble_loop((uint16_t)v);
			s_unscr[1][v] = unscramble_loop((uint16_t)(v << 8));
		}
		for (int v = 0; v < 256; v++) {
			s_unscr_b[0][v] = s_unscr[1][v ^ 0xaa];
			s_unscr_b[1][v] = s_unscr[0][v ^ 0xaa];
		}
		s_unscr_on = 1;
		if (ns10_crypt_prepare(s_m)) {
			s10_detach();
			return -1;
		}
	}
	memset(s_flash_blk, 0, sizeof(s_flash_blk));
	s_flash_nv = NULL;
	if (s_m->mem == S10_MEM_MEMM) {
		if (s_cfg.nand_size < FLASH_WORDS * 2) {
			s10_detach();
			return -1;
		}
		s_flash_nv = (uint8_t *)malloc(FLASH_NV_SIZE);
		if (!s_flash_nv) {
			s10_detach();
			return -1;
		}
		memcpy(s_flash_nv, s_cfg.nand + FLASH_NV_LO, FLASH_NV_SIZE);
		s10_nv = s_flash_nv;
		s10_nv_size = FLASH_NV_SIZE;
		// the BIOS: the flash's first 0x62000 bytes, unscrambled
		memcpy(s_cfg.main, s_cfg.nand, 0x62000);
		for (uint32_t i = 0; i < 0x62000; i += 2)
			put16(s_cfg.main + i, unscramble((uint16_t)((s_cfg.main[i] | (s_cfg.main[i + 1] << 8)) ^ 0xaaaa)));
	} else {
		for (int i = 0; i < 16; i++)   // (the machine's NANDs without a ROM: blank, K9F2808U0B's 0x8000 pages)
			s_nand_pages[i] = nand_has(i) ? s_cfg.nands_size[i] / NAND_PAGE : i < s_m->nand_count ? 0x8000u : 0;
		if (!s_cfg.nands[0] || s_nand_pages[0] < 0x120 + 0x1f00 || nb_prepare()) {
			s10_detach();
			return -1;
		}
		s10_nv = s_cfg.nands[0] + NAND_BLOCK;   // (block 1: the games' settings)
		s10_nv_size = NAND_BLOCK;
		nand_copy(s_cfg.main, 0x40, 0xe0);
		nand_copy(s_cfg.main + 0x20000, 0x120, 0x1f00);
	}
	s10_nv_dirty = &s_nv_dirty;
#ifndef DRC_DISABLE
	{
		extern int rs12_ndrc_subst_n;   // (System 12's recompiler substitutions: none here)
		rs12_ndrc_subst_n = 0;
	}
#endif
	s_mcu = NULL;
	{
		const char *e = getenv("RBX_EXIO_IDLE");
#ifdef VITA
		s_exio_idle = e ? atoi(e) : 8;
#else
		s_exio_idle = e ? atoi(e) : 0;
#endif
	}
	if (s_exio_ident == 0x30) {   // (the EXIO with its CPU)
		s_mcu = (tlcs900 *)calloc(1, sizeof(tlcs900));
		if (!s_mcu) {
			s10_detach();
			return -1;
		}
		tlcs900_init(s_mcu, TLCS900_TMP95C061);
		s_mcu->read8 = mcu_read8;
		s_mcu->write8 = mcu_write8;
		s_mcu->port_r = mcu_port_r;
		s_mcu->port_w = mcu_port_w;
		s_mcu->an_r = mcu_an_r;
		s_mcu_clock = EXIO_CLOCK;
		// the RAMs as direct windows (mcu_read8 / mcu_write8 are the same: the shared RAM's 16-bit cells keep the
		// even byte low, the bytes of a little-endian host)
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "the EXIO's shared RAM window needs a little-endian host"
#endif
		s_mcu->win0 = b->exio_wram;
		s_mcu->win0_lo = 0x100u;
		s_mcu->win0_size = sizeof(b->exio_wram);
		s_mcu->win1 = (uint8_t *)b->exio_ram;
		s_mcu->win1_mask = 0x7fffu;
		s_mcu->win1_lo = 0x3000u;
		s_mcu->win1_size = sizeof(b->exio_ram);
	}
	s_p3 = NULL;
	s_p3_ram = NULL;
	s_mp3 = NULL;
	s_lc_need = 0;
	memset(s_p3_an, 0, sizeof(s_p3_an));
	s_p3_dipsw = -1;
	if (s_m->mem == S10_MEM_MEMP3) {   // (MEM(P3): its TMP95C061, 8 MB RAM, LC82310)
		s_mcu = (tlcs900 *)calloc(1, sizeof(tlcs900));
		s_p3 = (S10P3 *)calloc(1, sizeof(S10P3));
		s_p3_ram = (uint8_t *)calloc(1, P3_RAM);
		s_mp3 = (lc82310_t *)calloc(1, sizeof(lc82310_t));
		if (!s_mcu || !s_p3 || !s_p3_ram || !s_mp3) {
			s10_detach();
			return -1;
		}
		tlcs900_init(s_mcu, TLCS900_TMP95C061);
		s_mcu->read8 = p3_read8;
		s_mcu->write8 = p3_write8;
		s_mcu->read16 = p3_read16;
		s_mcu->write16 = p3_write16;
		s_mcu->port_r = p3_port_r;
		s_mcu->port_w = p3_port_w;
		s_mcu->an_r = p3_an_r;
		if (!getenv("RBX_S10_NOFAST")) {   // (its RAM read and written directly; the same as the callbacks')
			s_mcu->win0 = s_p3_ram;
			s_mcu->win0_lo = 0x800000u;
			s_mcu->win0_size = P3_RAM;
		}
		s_mcu->hle = p3_hle;   // (the LC82310 command routine and the feed loop natively, found at the upload)
		s_pw_n = s_pw_head = 0;
		s_pw_run = 0;
		s_pw_off = getenv("RBX_S10_NOHOLD") != NULL;
		s_pw_touch = 0;
		if (!s_pw_off) {   // (without them the writes sync as before)
			s_pw_e = (int32_t *)calloc(PW_MAX, sizeof(int32_t));
			s_pw_v = (uint16_t *)calloc(PW_MAX, sizeof(uint16_t));
			if (!s_pw_e || !s_pw_v) {
				free(s_pw_e);
				free(s_pw_v);
				s_pw_e = NULL;
				s_pw_v = NULL;
			}
		}
		s_mcu->idle_board = p3_idle_board;   // (the main loop's idle passes: its head found with the routine)
		s_lc_pc = 0;
		s_lc_need = 1;
		s_lc_off = getenv("RBX_S10_NOHLE") != NULL;
		s_lc_noidle = getenv("RBX_S10_NOIDLE") != NULL;
		s_lc_nowhole = getenv("RBX_S10_NOWHOLE") != NULL;
		s_fd_off = getenv("RBX_S10_NOFEED") != NULL;
		memset(s_fd_at, 0, sizeof(s_fd_at));
		memset(s_fq_at, 0, sizeof(s_fq_at));
		s_mp3_off = getenv("RBX_S10_NOMP3") != NULL;
		s_mcu_clock = P3_CLOCK;
		s_exio_idle = 0;   // (the EXIO's idle mode is the EXIO's)
		lc82310_init(s_mp3);
		// (the MP3 frames decoded ahead on the second worker; RBX_S10_NOAHEAD=1: all here)
		if (!getenv("RBX_S10_NOAHEAD") && !lc82310_ahead_start(s_mp3))
			rbx_aux2_set_job(lc82310_ahead_job);
		s_p3_dipsw = s_cfg.port_memp3_dipsw;
	}
	s12_state_board(s_cfg.set, s_cfg.set, s_blocks, s_p3 ? 6 : s_mcu ? 4 : 3);
	return 0;
}

void s10_detach(void)
{
	free(s_mcu);
	s_mcu = NULL;
	free(s_p3);
	s_p3 = NULL;
	free(s_p3_ram);
	s_p3_ram = NULL;
	if (s_mp3 && s_mp3->ahead) {
		uint32_t tk, hr, ms;
		lc82310_ahead_stats(s_mp3, &tk, &hr, &ms);
		rbx_log("s10: mp3 decodes taken from the worker %u, done here %u; queues dropped %u", tk, hr, ms);
		rbx_aux2_set_job(NULL);   // (syncs first)
		lc82310_ahead_stop(s_mp3);
	}
	free(s_mp3);
	s_mp3 = NULL;
	free(s_pw_e);
	free(s_pw_v);
	s_pw_e = NULL;
	s_pw_v = NULL;
	s_pw_n = s_pw_head = 0;
#ifndef VITA
	free(s_pch);
	tlcs900_pch = NULL;
	s_pch = NULL;
#endif
	s_lc_need = 0;
	free(b);
	b = NULL;
	ns10_crypt_release();
	s_unscr_on = 0;
	for (int i = 0; i < 128; i++) {
		free(s_flash_blk[i]);
		s_flash_blk[i] = NULL;
	}
	free(s_flash_nv);
	s_flash_nv = NULL;
	s10_nv = NULL;
	s10_nv_size = 0;
	s10_nv_dirty = NULL;
	nb_release();
	s_m = NULL;
	s12_state_board(NULL, NULL, NULL, 0);   // (the state blocks back to System 12's: they named this board's functions)
}
