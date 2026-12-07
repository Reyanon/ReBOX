/*  Cinematronics / Leland Cinemat System, ported from MAME 0.289 src/mame/cinematronics/leland.cpp, leland.h,
    leland_m.cpp, leland_v.cpp, leland_a.cpp, leland_a.h (BSD-3-Clause, copyright-holders: Aaron Giles, Paul Leaman,
    Scott Kelley).
    Two Z80s at 6 MHz: the master (inputs, the AY-8910 whose port A banks the graphics and the ROM, the EEPROM, the
    battery RAM, an IRQ every 16 lines, an NMI at vblank while a coin is in) and the slave (the video RAM through its
    two address ports), sharing the 64 KB bitmap through the VRAM ports. Video: a 2048 x 2048 tilemap of 3-bit tiles
    (codes from the "bg_prom") under the 4-bit bitmap, 1024 BGR-233 colours. Gen 1 sound: the AY-8910 and two 8-bit DACs
    fed from the bitmap's columns 0xa0 / 0xa1 a line at a time.
    Redline Racer, Quarterback and later (gen 2/3): an 80186 sound board (its timers, DMA and interrupt controller in
    cpu/i86/i186.c) driving six or eight 8-bit DACs with volumes, a 10-bit DAC and two or three 8254 PITs, talking to
    the master through a 16-bit command latch and a response port.
    Ataxx, World Soccer Finals, Indy Heat, Brute Force, Asylum (gen 4): the Ataxx board (a 2048 x 1024 tilemap of 6-bit
    tiles from the "qram", 1024 xRGB-444 colours, a 93C56, the XROM), the 80186 with four DACs (and a YM2151 and an
    external sample DAC on WSF's).
    MAME's scheduler is kept: the three CPUs run timeslices in turn up to the next timer (the screen's, the IRQ line's,
    the 80186's and the PITs', the synchronize()d writes), so the CPUs talk as on MAME.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/i86/i186.h"
#include "../../sound/ay8910.h"
#include "../../sound/rbx_ym.h"
#include "../../machine/pit8253.h"
#include "../../machine/eepromser.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

// ---- MAME's times (attoseconds) ----
#define AS_SEC 1000000000000000000LL
#define PIX_AS (AS_SEC / 7159090)          // the pixel clock (14.318181 MHz / 2)
#define SCAN_AS (PIX_AS * 424)
#define FRAME_AS (PIX_AS * 424 * 256)
#define FRAME_MHZ 65955                    // (7159090 / 108544 Hz)
#define Z80_AS (AS_SEC / 6000000)
#define Z80_SHIFT 7
#define Z80_DIV 1302083333ULL
#define A86_AS (AS_SEC / 8000000)          // (the 80186: 16 MHz / 2)
#define A86_SHIFT 6
#define A86_DIV 1953125000ULL
#define QUANT_AS (AS_SEC / 60)
#define NEVER INT64_MAX
#define VIS_W 320
#define VIS_H 240

enum { CFG_LELAND, CFG_REDLINE, CFG_QUARTERB, CFG_LELANDI, CFG_ATAXX, CFG_WSF, CFG_ASYLUM };
enum { SND_NONE = -1, SND_LELAND, SND_REDLINE, SND_ATAXX, SND_WSF };   // (MAME's m_type order)
enum { BK_CERB, BK_MAYHEM, BK_DANGERZ, BK_BASEBAL2, BK_REDLINE, BK_VIPER, BK_OFFROAD, BK_ATAXX };
enum { SL_SMALL, SL_LARGE, SL_ATAXX, SL_ASYLUM };

// timers (MAME's emu_timers): the screen's, the board's, the 80186's three, the PITs' nine (a counter each), the
// synchronize()d events
enum { T_VBLANK, T_SCAN0, T_MINT, T_DAC, T_I86, T_PIT = T_I86 + 3, T_SYNC = T_PIT + 9, N_SYNC = 32, T_COUNT = T_SYNC + N_SYNC };
_Static_assert(T_SYNC < 32 && T_COUNT > 32 && T_COUNT < 64, "the timers' live bits: sync_ev's two words");
enum { EV_MNMI, EV_MIRQ, EV_SIRQ, EV_SNMI, EV_SRESET, EV_AINT, EV_ARESET, EV_ATEST, EV_MVRAM, EV_LATCH };

// master I/O handlers (a table built from the game's init, as MAME installs them)
enum { RK_NONE, RK_MVRAM, RK_INPUT, RK_AKEY, RK_RESP, RK_CDIAL1, RK_CDIAL2, RK_DZU, RK_DZY, RK_DZX, RK_PED1, RK_PED2,
       RK_RWH1, RK_RWH2, RK_OWH1, RK_OWH2, RK_OWH3, RK_PORT, RK_TRACK, RK_INDY, RK_EEP, RK_AXIN };
enum { WK_NONE, WK_MVRAM, WK_OUTPUT, WK_ALT, WK_ALTCTL, WK_CMDLO, WK_CMDHI, WK_AKEY, WK_AXCTL, WK_EEP, WK_INDY, WK_AXOUT };

struct lel {
	uint8_t mram[0x1800];    // master RAM e000 (ataxx: e000-f7ff)
	uint8_t sram[0x1000];    // slave RAM e000
	uint8_t sram2[0x1000];   // (asylum's slave RAM f000-fffb)
	uint8_t batt[0x4000];    // battery RAM a000-dfff
	uint8_t pal[0x800];      // palette RAM
	uint8_t tram[0x800];     // (ataxx f800-fffb)
	uint8_t aram[0x4000];    // 80186 RAM
	uint32_t mbank, sbank;   // the banks' offsets in their regions
	uint8_t batt_view, pal_view;   // (ataxx battery view: 1 battery, 2 qram)
	uint8_t alt_bank, top_bank, spb, gfx_control, dac_control, gfxbank, master_bank;
	uint8_t analog_result, dial_in[4], dial_res[4];
	int32_t dz_x, dz_y;
	uint8_t kc_shift, kc_bit, kc_state, kc_clock, kc_cmd[3];
	uint16_t xrom_addr[2];
	uint16_t xscroll, yscroll;
	struct { uint16_t addr; uint8_t latch[2], buffer, pad; } vs[2];
	uint8_t g1dac[2];
	// the 80186 board
	uint16_t peripheral, command, response, dac9;
	uint8_t last_control, clock_active, response_sync, ext_active;
	uint32_t ext_start, ext_stop;
	uint8_t dac[8], dacvol[8];
	uint32_t pm_base, pi_base;
	uint8_t pm_on, pi_on;
	// the scheduler
	int64_t base, vbl_start;
	struct { int64_t local; int32_t irq; uint8_t susp, nsusp, nmi, pad; } cpu[3];
	struct { int64_t expire; uint32_t seq; int32_t param; uint8_t en, ev, pad[2]; } tm[T_COUNT];
	uint32_t seq;
	int64_t frame;
	int32_t last_scan;
	// the sound mixer
	int64_t snd_pos, snd_next;
	double snd_acc;
};
static struct lel *s_p;
#define t (*s_p)

static int s_cfg, s_snd, s_bk, s_sl, s_ataxx, s_ndac, s_init_alley;
static uint8_t *s_mrom, *s_srom, *s_arom, *s_prom, *s_xrom, *s_ext, *s_eeprom_rgn;
static uint32_t s_mrom_size, s_srom_size, s_arom_size, s_prom_size, s_xrom_size, s_ext_size, s_eeprom_size;
static uint8_t *s_vram, *s_qram;   // 64 KB each (MAME's VRAM is 128 KB, reachable 64 KB)
static uint8_t *s_gfx;             // decoded tiles, a byte a pixel
static uint32_t s_ntiles;
static uint16_t *s_fb;             // the frame being drawn (partial updates)
static uint32_t s_rgb[1024];
// what a line is drawn from (OPT_LINEREC: kept at its partial update, drawn by lel_render): the bitmap's row, the
// scroll, the graphics bank, and on the Ataxx board the tile codes (the qram changes within the frame; the Leland
// board's PROM does not); a line not drawn since the reset is black, as s_fb's
#define LL_NT ((VIS_W + 7 + 7) >> 3)
typedef struct {
	uint8_t fg[VIS_W / 2];
	uint16_t xs, ys;
	uint8_t gfxbank, valid, pad[2];
	uint16_t code[LL_NT];
} lline_t;
static lline_t *s_ll;              // (OPT_LINEREC) the frame being kept, in place of s_fb
static struct { uint16_t fb[VIS_W * VIS_H]; uint32_t pal[1024]; lline_t ll[VIS_H]; } *s_snap;
static z80 s_zm, s_zs;
static i186_t s_a;
static pit8253_t s_pit[3];
static int s_npit;
static ay8910_t s_ay;
static int s_ay_on, s_ym_on;
static eepser_t s_eep;
static uint8_t *s_smap[256];
// the master's maps by bank key (offroad switches its banks a hundred times a frame): the one in use is s_mmap
static uint8_t *s_mcache[8][256];
static uint32_t s_mcache_key[8];
static int s_mcache_n, s_mcache_next;
static uint8_t **s_mmap = s_mcache[0];
static uint8_t s_rk[256], s_rp[256], s_wk[256], s_wp[256];
static int s_port_in[6], s_port_an[6], s_port_x[8];   // IN0-5, AN0-5, extra ports by name
static int s_exec = -1;            // the CPU running a timeslice (-1: none)
static unsigned long s_run_start;  // (a Z80's cycle count at its timeslice's start)
static unsigned long s_run_end;    // (and its end)
static int s_run_n;                // (the 80186's timeslice)
static int s_in_cb;
static int64_t s_cb_time;
static int s_frame_done, s_catch;
static int64_t s_sp;               // the mixer's sample period
static double s_lvl;               // the DACs' level now
// the speed-ups of ADR-395, each a bit of RBX_LEL_OPT (default all on but OPT_PARGRID; 0: all off, as before them)
enum { OPT_MAPCACHE = 1, OPT_AYSILENT = 2, OPT_NEONDRAW = 4, OPT_UPDFAST = 8, OPT_AYLAZY = 16, OPT_ZLOOP = 32, OPT_LINEREC = 64,
       OPT_SPINKEY = 128, OPT_SPINRS = 256, OPT_SPINPAT = 512, OPT_SCHED = 1024, OPT_HEAD2 = 2048,
       OPT_SMAPCACHE = 4096, OPT_ZPLAIN = 8192, OPT_SPINLOOP = 16384,
       OPT_SPINCALL = 32768, OPT_AHEAD = 65536, OPT_YMBATCH = 131072,
       OPT_PARGRID = 262144, OPT_PAREARLY = 524288 };
static int s_opt = -1;
static int32_t s_mix[2048];
static int s_mix_n;
static char s_batt_path[512];
static const char *s_set;
static int s_ay_clk;
#ifdef LEL_PCSTAT
static uint64_t s_nfire[T_COUNT + 16], s_nslice, s_nrun[3];
#endif

static void update_partial(int scanline);
static void update_now(void);
static void zl_clear(void);
static void lel_catch_up(int64_t T);
static uint8_t ay_port_r(void *u);
static void ay_port_w(void *u, uint8_t data);

// ---- the scheduler (MAME device_scheduler) ----
static int64_t now(void)
{
	if (s_in_cb)
		return s_cb_time;
	if (s_exec == 0)
		return t.cpu[0].local + (int64_t)(s_zm.cyc - s_run_start) * Z80_AS;
	if (s_exec == 1)
		return t.cpu[1].local + (int64_t)(s_zs.cyc - s_run_start) * Z80_AS;
	if (s_exec == 2)
		return t.cpu[2].local + (int64_t)(s_run_n - s_a.cpu.icount - s_a.cpu.stolen) * A86_AS;
	return t.base;
}
static void abort_exec(void)
{
	if (s_exec == 0 || s_exec == 1)
		z80_break = 1;
	else if (s_exec == 2)
		i186_abort(&s_a);
}
// the list's head kept between calls (s_head: -2 = to find again): tm_adjust updates it, a fired or reset timer, the
// rebase and a state load clear it
static int s_head = -2;
// (OPT_HEAD2) and the head of the others, kept beside it (-2: unknown, -1: none): a fired head's successor without a
// scan. Every place that clears s_head leaves s_next meaningless (it is only read while s_head is known)
static int s_next = -2;
// the timers enabled with an expiry (head_scan's candidates), a bit each: tm_adjust and execute_timers keep them, the
// reset and a state load rebuild them
static uint32_t s_live[2];
static void live_set(int i, int on)
{
	if (on)
		s_live[i >> 5] |= 1u << (i & 31);
	else
		s_live[i >> 5] &= ~(1u << (i & 31));
}
static int s_sched;   // (OPT_SCHED: the timeslices' quick path)
static int s_head2;   // (OPT_HEAD2)
// ---- the 80186 board in a time of its own on a worker (RBX_LEL_PAR=1; approximate, off by default) ----
// The master and the slave run their timeslices without the sound board's timers; the 80186, its timers and PITs run
// in their own timeslices on the rbx_aux2 worker, behind the Z80s. What the master sends the board (the command, the
// control byte, the gen 2 bitmap DACs) is queued with its time and done there at that time; a response read waits for
// the worker to reach the read's time; the frame's end waits for the worker's frame. The worker never runs past the
// time the Z80s have passed (s_par_lim: everything the master sends before it is queued), so the 80186 sees the same
// things at the same times however the threads run: the results are the same with or without the worker thread, but
// not the serial ones (the board's timers no longer cut the Z80s' timeslices, MAME's interleaving).
// The worker owns the 80186's timers (T_I86, T_PIT) and the last PAR_NSYNC synchronize() slots (its own events),
// their live bits in s_alive and their order numbers from s_aseq; the Z80s' side the rest (s_live, t.seq).
enum { PAR_NSYNC = 8, PAR_SYNC0 = T_COUNT - PAR_NSYNC };
static int s_lpar;
static int s_ncpu;                 // the CPUs in the Z80s' timeslices (2 with s_lpar or without the board)
static uint32_t s_esync_hi = ~0u;  // (sync_ev's free slots in the second word: without the worker's with s_lpar)
static uint64_t s_alive;           // (s_lpar) the worker's live timers
// (the worker's head and the head of the others kept between calls, as s_head / s_next: -2 unknown, -1 none. The same
// timer as a scan's; a_tm_adjust and a_fire_due keep them, live_rebuild clears them. A frame's rebase moves every expiry
// alike: the order holds)
static int s_ahead = -2, s_anext = -2;
static int s_amemo;   // (OPT_AHEAD)
static uint32_t s_aseq;
static int64_t s_abase;            // (s_lpar) the worker's time: the end of its last timeslice
static int s_aexec, s_arun_n, s_ain_cb;
static int64_t s_acb_time;
static inline int par_owned(int i) { return (i >= T_I86 && i < T_SYNC) || i >= PAR_SYNC0; }
static inline int par_ev(int ev) { return ev == EV_AINT || ev == EV_ARESET || ev == EV_ATEST || ev == EV_LATCH; }
static void live_rebuild(void)
{
	s_live[0] = s_live[1] = 0;
	s_alive = 0;
	s_ahead = s_anext = -2;
	for (int i = 0; i < T_COUNT; i++) {
		const int on = t.tm[i].en && t.tm[i].expire != NEVER;
		if (s_lpar && par_owned(i)) {
			if (on)
				s_alive |= 1ull << i;
		} else
			live_set(i, on);
	}
}
static int head_scan(void);
static int head(void)
{
	if (s_head == -2)
		s_head = head_scan();
	return s_head;
}
// (a before b in the list: the earlier expiry, then the older adjust)
static inline int tm_before(int a, int b)
{
	return t.tm[a].expire < t.tm[b].expire || (t.tm[a].expire == t.tm[b].expire && t.tm[a].seq < t.tm[b].seq);
}
static int head_scan(void)
{
	int h = -1;
	if (s_head2) {   // (the first two)
		int n = -1;
		for (int w = 0; w < 2; w++)
			for (uint32_t m = s_live[w]; m; m &= m - 1) {
				const int i = w * 32 + __builtin_ctz(m);
				if (h < 0 || tm_before(i, h)) {
					n = h;
					h = i;
				} else if (n < 0 || tm_before(i, n))
					n = i;
			}
		s_next = n;
		return h;
	}
	for (int w = 0; w < 2; w++)
		for (uint32_t m = s_live[w]; m; m &= m - 1) {
			const int i = w * 32 + __builtin_ctz(m);
			if (h < 0 || tm_before(i, h))
				h = i;
		}
	return h;
}
static int64_t head_expire(void)
{
	const int h = head();
	return h < 0 ? NEVER : t.tm[h].expire;
}
static void tm_adjust(int i, int64_t expire, int param)
{
	t.tm[i].expire = expire;
	t.tm[i].param = param;
	t.tm[i].seq = ++t.seq;
	t.tm[i].en = 1;
	live_set(i, expire != NEVER);
	if (s_head != -2) {   // (i the newest: before the head only when it expires earlier)
		if (s_head == i)
			s_head = -2;
		else if (expire != NEVER && (s_head < 0 || expire < t.tm[s_head].expire)) {
			s_next = s_head;   // (OPT_HEAD2: the old head, before all the others)
			s_head = i;
		} else if (s_head2 && s_next != -2) {   // (the same for the rest's head)
			if (s_next == i)
				s_next = -2;
			else if (expire != NEVER && (s_next < 0 || expire < t.tm[s_next].expire))
				s_next = i;
		}
	}
	if (expire == NEVER || s_exec < 0)
		return;
	// (the new head of the list: the running CPU's timeslice ends. i is the newest, so it is the head only when every
	// other timer expires later)
	if (head() == i)
		abort_exec();
}
static void sync_ev(int ev, int param)
{
	// (a free slot: the synchronize() timers always have an expiry, so enabled = live)
	const uint32_t fr = ~s_live[T_SYNC >> 5] & (0xffffffffu << (T_SYNC & 31));
	const uint32_t fr2 = ~s_live[1] & ((1u << ((T_COUNT - 32) & 31)) - 1u) & s_esync_hi;
	const int i = fr ? (T_SYNC & ~31) + __builtin_ctz(fr) : fr2 ? 32 + __builtin_ctz(fr2) : -1;
	if (i >= 0) {
		t.tm[i].ev = (uint8_t)ev;
		tm_adjust(i, now(), param);
		return;
	}
	rbx_log("leland: sync events full\n");
}
// the 80186 board's side of the scheduler: its time, its timers, its synchronize()d events (the serial ones without
// s_lpar; with it, the worker's)
static int64_t a_now(void)
{
	if (!s_lpar)
		return now();
	if (s_ain_cb)
		return s_acb_time;
	if (s_aexec)
		return t.cpu[2].local + (int64_t)(s_arun_n - s_a.cpu.icount - s_a.cpu.stolen) * A86_AS;
	return s_abase;
}
static int a_head(void)
{
	if (s_ahead != -2)
		return s_ahead;
	if (!s_amemo) {
		int h = -1;
		for (uint64_t m = s_alive; m; m &= m - 1) {
			const int i = __builtin_ctzll(m);
			if (h < 0 || tm_before(i, h))
				h = i;
		}
		return h;
	}
	int h = -1, n = -1;
	for (uint64_t m = s_alive; m; m &= m - 1) {
		const int i = __builtin_ctzll(m);
		if (h < 0 || tm_before(i, h)) {
			n = h;
			h = i;
		} else if (n < 0 || tm_before(i, n))
			n = i;
	}
	s_anext = n;
	return s_ahead = h;
}
static void a_tm_adjust(int i, int64_t expire, int param)
{
	if (!s_lpar) {
		tm_adjust(i, expire, param);
		return;
	}
	const int64_t old = t.tm[i].expire;
	t.tm[i].expire = expire;
	t.tm[i].param = param;
	t.tm[i].seq = ++s_aseq;
	t.tm[i].en = 1;
	if (expire == NEVER) {
		s_alive &= ~(1ull << i);
		if (s_ahead == i || s_anext == i)
			s_ahead = s_anext = -2;
		return;
	}
	s_alive |= 1ull << i;
	// (i the newest: before another only when it expires earlier)
	if (s_ahead == i) {
		if (expire >= old) {   // (later or behind the older ones at its time: it or the rest's head)
			if (s_anext == -2)
				s_ahead = -2;
			else if (s_anext >= 0 && t.tm[s_anext].expire <= expire) {
				s_ahead = s_anext;
				s_anext = -2;
			}
		}
	} else if (s_ahead != -2) {
		if (s_ahead < 0 || expire < t.tm[s_ahead].expire) {
			s_anext = s_ahead;
			s_ahead = i;
		} else if (s_anext == i)
			s_anext = -2;
		else if (s_anext != -2 && (s_anext < 0 || expire < t.tm[s_anext].expire))
			s_anext = i;
	}
	if (s_aexec && a_head() == i)   // (the new head: the 80186's timeslice ends, as tm_adjust's)
		i186_abort(&s_a);
}
static void a_sync_ev(int ev, int param)
{
	if (!s_lpar) {
		sync_ev(ev, param);
		return;
	}
	const uint64_t fr = ~s_alive & (((1ull << PAR_NSYNC) - 1) << PAR_SYNC0);
	if (!fr) {
		rbx_log("leland: sound sync events full\n");
		return;
	}
	const int i = __builtin_ctzll(fr);
	t.tm[i].ev = (uint8_t)ev;
	a_tm_adjust(i, a_now(), param);
}

// the screen (MAME screen_device: 256 lines, vblank at 240; time 0 of a frame is its vblank)
static int vpos(void)
{
	const int64_t d = now() - t.vbl_start + PIX_AS / 2;
	return (int)((240 + rbx_div64(d, SCAN_AS)) % 256);
}
static int64_t time_until_pos(int v)
{
	v = (v + 16) % 256;
	int64_t target = (int64_t)v * SCAN_AS;
	const int64_t cur = now() - t.vbl_start;
	if (target <= cur + PIX_AS / 2)
		target += FRAME_AS;
	while (target <= cur)
		target += FRAME_AS;
	return target - cur;
}

// ---- sound ----
static void snd_level(void)
{
	double l = 0;
	if (s_cfg <= CFG_LELANDI)   // (the gen 1 DACs, binary weighted, -1 .. 3 x 0.0625)
		l += 0.0625 * ((-1.0 + t.g1dac[0] / 64.0) + (-1.0 + t.g1dac[1] / 64.0));
	if (s_snd != SND_NONE) {
		for (int i = 0; i < s_ndac; i++)   // AD7524 between -vol and +vol (vol: binary weighted, 0 .. 2) x 0.2
			l += 0.2 * (t.dacvol[i] / 128.0) * (2.0 * t.dac[i] / 256.0 - 1.0);
		if (s_snd != SND_REDLINE)   // AD7533
			l += -1.0 + 2.0 * (t.dac9 & 0x3ff) / 1024.0;
	}
	s_lvl = l;
}
static void snd_to_(int64_t when);
static void snd_to(int64_t when)
{
	if (s_lpar) {   // (mostly on the worker: not profiled)
		snd_to_(when);
		return;
	}
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 4);
	snd_to_(when);
	rbx_prof_leave(pa);
}
// the samples made since the last call: the DACs' levels, then the AY's for all of them in one call (the same samples
// as one call each: nothing is written to it in between)
// (the AY's samples made later, a frame's worth at a time instead of a few each time a DAC moves: s_mix holds the
// DACs' samples from s_ay_from on, the AY's added in ay_flush before its registers change and at the frame's end. The
// AY's state and output depend on its registers only, so its samples are the same; a sample past the end of s_mix is
// rendered and dropped as before)
static int s_ay_pend, s_ay_from;
static void ay_flush(void)
{
	while (s_ay_pend > 0) {
		int32_t a[64];
		const int n = s_ay_pend < 64 ? s_ay_pend : 64;
		memset(a, 0, sizeof(a[0]) * (size_t)n);
		ay8910_render(&s_ay, (uint32_t)(s_ay_clk * n), a, n);
		for (int j = 0; j < n; j++) {
			const int k = s_ay_from + j;
			if (k < (int)(sizeof(s_mix) / sizeof(s_mix[0]))) {
				int32_t v = s_mix[k] + a[j];
				if (s_snd != SND_NONE)
					v /= 2;
				s_mix[k] = v;
			}
		}
		s_ay_from += n;
		s_ay_pend -= n;
	}
}
static void snd_out(int32_t *v, int n)
{
	if (s_lpar) {   // (the DACs' samples alone: the AY's are added at the frame's end, ay_par_to)
		// (the YM2151's n samples in one step: its samples are made on the rbx_aux worker (rbx_ym_set_async), here
		// only its timers and status move, the same as n steps of one (nothing reaches it in between, and it has no
		// IRQ or timer callback on this board); one queued step instead of n)
		if (s_ym_on && (s_opt & OPT_YMBATCH))
			rbx_ym_advance(0, 64u * (uint32_t)n, v, n);
		for (int i = 0; i < n; i++) {
			if (s_ym_on && !(s_opt & OPT_YMBATCH))
				rbx_ym_advance(0, 64, &v[i], 1);
			if (s_mix_n < (int)(sizeof(s_mix) / sizeof(s_mix[0])))
				s_mix[s_mix_n++] = v[i];
		}
		return;
	}
	if (s_ay_on && (s_opt & OPT_AYLAZY)) {
		if (!s_ay_pend)
			s_ay_from = s_mix_n;
		s_ay_pend += n;
		for (int i = 0; i < n; i++)
			if (s_mix_n < (int)(sizeof(s_mix) / sizeof(s_mix[0])))
				s_mix[s_mix_n++] = v[i];
		return;
	}
	if (s_ay_on)
		ay8910_render(&s_ay, (uint32_t)(s_ay_clk * n), v, n);
	for (int i = 0; i < n; i++) {
		if (s_ym_on)
			rbx_ym_advance(0, 64, &v[i], 1);
		// (the gen 1 board's speaker and the 80186 board's own speaker: MAME's output is their average, measured
		// against MAME's -wavwrite)
		if (s_ay_on && s_snd != SND_NONE)
			v[i] /= 2;
		if (s_mix_n < (int)(sizeof(s_mix) / sizeof(s_mix[0])))
			s_mix[s_mix_n++] = v[i];
	}
}
static void snd_to_(int64_t when)
{
	int32_t v[64];
	int n = 0;
	while (t.snd_pos < when) {
		if (t.snd_next > when) {
			t.snd_acc += s_lvl * rbx_i64_to_d(when - t.snd_pos);
			t.snd_pos = when;
			break;
		}
		t.snd_acc += s_lvl * rbx_i64_to_d(t.snd_next - t.snd_pos);
		t.snd_pos = t.snd_next;
		t.snd_next += s_sp;
		v[n++] = (int32_t)(t.snd_acc / rbx_i64_to_d(s_sp) * 32767.0);
		t.snd_acc = 0;
		if (n == 64) {
			snd_out(v, n);
			n = 0;
		}
	}
	if (n)
		snd_out(v, n);
}
static void snd_now(void) { snd_to(a_now()); }   // (the 80186 board's DACs: its time)
// (s_lpar) the AY's samples, on the Z80s' side: rendered up to the samples ended by the time of each AY write (as
// snd_now + ay_flush do), added to the DACs' at the frame's end; sample k of the frame ends at s_ay_next0 + k * s_sp
static int32_t s_aymix[2048];
static int s_ay_done;
static int64_t s_ay_next0;
static void ay_par_to(int n)
{
	if (n > (int)(sizeof(s_aymix) / sizeof(s_aymix[0])))
		n = (int)(sizeof(s_aymix) / sizeof(s_aymix[0]));
	while (s_ay_done < n) {
		const int k = n - s_ay_done < 64 ? n - s_ay_done : 64;
		int32_t *a = s_aymix + s_ay_done;
		memset(a, 0, sizeof(a[0]) * (size_t)k);
		ay8910_render(&s_ay, (uint32_t)(s_ay_clk * k), a, k);
		s_ay_done += k;
	}
}
static void ay_par_now(void)
{
	const int64_t d = now() - s_ay_next0;
	ay_par_to(d < 0 ? 0 : (int)rbx_div64(d, s_sp) + 1);
}

// ---- the 80186 sound board (leland_a.cpp) ----
// the status the sound program polls (periph select 0), a value of clock_active alone (the replay's key)
static uint16_t a_status(void)
{
	return s_snd != SND_REDLINE ? (uint16_t)((t.clock_active >> 1) & 0x3e) : (uint16_t)((t.clock_active << 1) & 0x7e);
}
static void clock_line(int which, int state)
{
	const uint8_t v = state ? (uint8_t)(t.clock_active | 1 << which) : (uint8_t)(t.clock_active & ~(1 << which));
	if (v != t.clock_active) {
		t.clock_active = v;
		i186_spin_key(&s_a, a_status());   // (what the status reads return)
	}
}
static void set_command(uint16_t v)
{
	if (t.command != v) {
		t.command = v;
		i186_spin_touch(&s_a);
	}
}
static void set_dac(int i, uint8_t v)
{
	if (i < s_ndac && t.dac[i] != v) {
		snd_now();
		t.dac[i] = v;
		snd_level();
	}
}
static void set_dacvol(int i, uint8_t v)
{
	if (i < s_ndac && t.dacvol[i] != v) {
		snd_now();
		t.dacvol[i] = v;
		snd_level();
	}
}
static void dac_w(int offset, uint16_t data, uint16_t mask)
{
	const int d = offset & 7;
	if (mask & 0x00ff) {
		if ((offset & 0x60) == 0x40)
			i186_drq(&s_a, 0, 0);
		else if ((offset & 0x60) == 0x60)
			i186_drq(&s_a, 1, 0);
		set_dac(d, (uint8_t)data);
		clock_line(d, 0);
	}
	if (mask & 0xff00)
		set_dacvol(d, (uint8_t)(data >> 8));
}
static void redline_dac_w(int offset, uint16_t data)
{
	data = (uint16_t)((data & 0xff) | (offset << 8));
	offset = ((offset >> 8) & 7) | ((offset & 0x2000) ? 0x40 : 0) | ((offset & 0x800) ? 0x20 : 0);
	dac_w(offset, data, 0xffff);
}
static void pit_timers(int chip)
{
	for (int i = 0; i < 3; i++) {
		const int k = T_PIT + chip * 3 + i;
		const int64_t e = s_pit[chip].c[i].next_update;
		if (t.tm[k].expire != e || !t.tm[k].en)
			a_tm_adjust(k, e, 0);
	}
}
static uint8_t pit_r(int chip, int offset)
{
	const uint8_t v = pit8253_read(&s_pit[chip], a_now(), offset);
	pit_timers(chip);
	return v;
}
static void pit_w(int chip, int offset, uint8_t data)
{
	pit8253_write(&s_pit[chip], a_now(), offset, data);
	pit_timers(chip);
}
static void ataxx_dac_control_w(int offset, uint16_t data, uint16_t mask)
{
	if (mask & 0x00ff) {
		switch (offset & 0x1f) {
		case 0: dac_w(0x40, data, 0x00ff); return;
		case 1: dac_w(0x61, data, 0x00ff); return;
		case 2: dac_w(2, data, 0x00ff); return;
		case 3:
			set_dacvol(0, (uint8_t)((data & 7) << 5));
			set_dacvol(1, (uint8_t)(((data >> 3) & 7) << 5));
			set_dacvol(2, (uint8_t)(((data >> 6) & 3) << 6));
			return;
		}
	}
	if (s_snd == SND_WSF) {
		switch (offset) {
		case 4: t.ext_active = 1; return;
		case 5: t.ext_active = 0; return;
		case 6:
			t.ext_start >>= 4;
			t.ext_start = (t.ext_start & ~(uint32_t)mask) | (data & mask);
			t.ext_start <<= 4;
			return;
		case 7:
			t.ext_stop >>= 4;
			t.ext_stop = (t.ext_stop & ~(uint32_t)mask) | (data & mask);
			t.ext_stop <<= 4;
			return;
		}
	}
}
static uint16_t periph_r(int offset, uint16_t mask)
{
	const int select = offset >> 6;
	offset &= 0x3f;
	switch (select) {
	case 0:   // (the status the sound program's idle loop polls: its loop replayed while nothing changes, i186.h)
		i186_spin_hint(&s_a);
		return a_status();
	case 1:
		return t.command;
	}
	i186_spin_dirty(&s_a);   // (the PITs' counts and the YM's status move with time)
	switch (select) {
	case 2:
		if (mask & 0x00ff)
			return pit_r(0, offset & 3);
		break;
	case 3:
		if (s_snd <= SND_REDLINE) {
			if (mask & 0x00ff)
				return pit_r(1, offset & 3);
		} else if (s_snd == SND_WSF) {
			snd_now();
			return rbx_ym_read(0, (uint32_t)offset & 1);
		}
		break;
	case 4:
		if (s_snd == SND_REDLINE && (mask & 0x00ff))
			return pit_r(2, offset & 3);
		break;
	}
	return 0xffff;
}
static void periph_w(int offset, uint16_t data, uint16_t mask)
{
	const int select = offset >> 6;
	offset &= 0x3f;
	switch (select) {
	case 1:
		t.response = data;
		break;
	case 2:
		if (mask & 0x00ff)
			pit_w(0, offset & 3, (uint8_t)data);
		break;
	case 3:
		if (s_snd <= SND_REDLINE) {
			if (mask & 0x00ff)
				pit_w(1, offset & 3, (uint8_t)data);
		} else if (s_snd == SND_WSF) {
			snd_now();
			rbx_ym_write(0, (uint32_t)offset & 1, (uint8_t)data);
		}
		break;
	case 4:
		if (s_snd == SND_REDLINE) {
			if (mask & 0x00ff)
				pit_w(2, offset & 3, (uint8_t)data);
		} else if (mask == 0xffff) {
			if (t.dac9 != data) {
				snd_now();
				t.dac9 = data;
				snd_level();
			}
			clock_line(6, 0);
		}
		break;
	case 5:
		if (s_snd > SND_REDLINE)
			ataxx_dac_control_w(offset, data, mask);
		break;
	}
}
// the 80186's bus
static void a_pages(void)
{
	for (int p = 0; p < 256; p++) {
		if (p < 0x20) {
			s_a.cpu.rpage[p] = t.aram + ((p << 12) & 0x3fff);
			s_a.cpu.wpage[p] = t.aram + ((p << 12) & 0x3fff);
		} else {
			s_a.cpu.rpage[p] = (uint32_t)(p << 12) + 0x1000 <= s_arom_size ? s_arom + (p << 12) : NULL;
			s_a.cpu.wpage[p] = NULL;
		}
	}
	if (t.pm_on)
		for (uint32_t p = t.pm_base >> 12; p <= ((t.pm_base + 0x2ff) >> 12) && p < 256; p++)
			s_a.cpu.rpage[p] = s_a.cpu.wpage[p] = NULL;
}
static uint16_t a_read16(void *ctx, uint32_t a, uint16_t mask)
{
	(void)ctx;
	if (t.pm_on && a >= t.pm_base && a < t.pm_base + 0x300)
		return periph_r((int)((a - t.pm_base) >> 1), mask);
	if (a < 0x20000)
		return (uint16_t)(t.aram[a & 0x3fff] | t.aram[(a + 1) & 0x3fff] << 8);
	if (a + 1 < s_arom_size)
		return (uint16_t)(s_arom[a] | s_arom[a + 1] << 8);
	return 0;
}
static void a_write16(void *ctx, uint32_t a, uint16_t data, uint16_t mask)
{
	(void)ctx;
	if (t.pm_on && a >= t.pm_base && a < t.pm_base + 0x300) {
		periph_w((int)((a - t.pm_base) >> 1), data, mask);
		return;
	}
	if (a < 0x20000) {
		if (mask & 0x00ff)
			t.aram[a & 0x3fff] = (uint8_t)data;
		if (mask & 0xff00)
			t.aram[(a + 1) & 0x3fff] = (uint8_t)(data >> 8);
	}
}
static uint16_t a_in16(void *ctx, uint16_t port, uint16_t mask)
{
	(void)ctx;
	if (t.pi_on && port >= t.pi_base && port < t.pi_base + 0x300)
		return periph_r((port - (int)t.pi_base) >> 1, mask);
	return 0;
}
static void a_out16(void *ctx, uint16_t port, uint16_t data, uint16_t mask)
{
	(void)ctx;
	if (t.pi_on && port >= t.pi_base && port < t.pi_base + 0x300) {
		periph_w((port - (int)t.pi_base) >> 1, data, mask);
		return;
	}
	if (s_snd == SND_LELAND)
		dac_w(port >> 1, data, mask);
	else if (s_snd == SND_REDLINE)
		redline_dac_w(port >> 1, data);
}
static void a_int_line(void *ctx, int state) { (void)ctx; a_sync_ev(EV_AINT, state); }
static void a_timer_set(void *ctx, int which, int64_t cycles)
{
	(void)ctx;
	a_tm_adjust(T_I86 + which, cycles < 0 ? NEVER : a_now() + cycles * A86_AS, which);
}
static int a_timer_enabled(void *ctx, int which) { (void)ctx; return t.tm[T_I86 + which].en; }
static int64_t a_timer_remaining(void *ctx, int which)
{
	(void)ctx;
	const int64_t e = t.tm[T_I86 + which].expire;
	if (e == NEVER)
		return 8000000000000000LL;   // (attotime::never in cycles)
	const int64_t r = e - a_now();
	return r <= 0 ? 0 : rbx_div64(r, A86_AS / 2) / 2;
}
static void a_tmrout(void *ctx, int which, int state)
{
	(void)ctx;
	if (which == 0)
		clock_line(6, state);
	else {
		if (s_ext && state && t.ext_active && t.ext_start < t.ext_stop) {
			set_dac(3, t.ext_start < s_ext_size ? s_ext[t.ext_start] : 0xff);
			t.ext_start++;
		}
		clock_line(3, state);
	}
}
static void a_chip_select(void *ctx, int which, uint16_t data)
{
	(void)ctx;
	if (which == 2)
		t.peripheral = data;
	else if (which == 4) {
		const uint32_t temp = (uint32_t)(t.peripheral & 0xffc0) << 4;
		if (data & 0x40) {
			t.pm_base = temp;
			t.pm_on = 1;
			a_pages();
		} else {
			t.pi_base = temp & 0xffff;
			t.pi_on = 1;
		}
	}
}
static void pit_out(void *ctx, int counter, int state)
{
	const int chip = (int)(intptr_t)ctx;
	if (chip == 0) {
		if (counter < 2)
			i186_drq(&s_a, counter, state);
		else
			clock_line(2, state);
	} else if (chip == 1)
		clock_line(3 + counter, state);
	else if (counter == 0)
		clock_line(5, state);
}
// the sound device's reset (leland_80186_sound_device::reset: the device and its children)
static void a_device_reset(void)
{
	const int64_t n = a_now();
	t.cpu[2].nsusp = 0;   // (pre_reset: resumed)
	i186_reset(&s_a);
	s_a.cpu.total = 0;
	for (int i = 0; i < s_npit; i++) {
		pit8253_reset(&s_pit[i], n);
		pit_timers(i);
	}
	if (s_ym_on) {
		snd_now();
		rbx_ym_reset(0);
	}
	if (!s_lpar)   // (s_lpar: the master's, a_control_w)
		t.last_control = 0xf8;
	t.clock_active = 0;
	i186_spin_key(&s_a, a_status());
	t.response_sync = 0;
	t.ext_start = t.ext_stop = 0;
	t.ext_active = 0;
	if (s_snd == SND_WSF)
		set_dacvol(3, 0xff);
}
static void a_control_do(uint8_t data, uint8_t diff)
{
	a_sync_ev(EV_ARESET, (data & 0x80) ? 0 : 1);
	a_sync_ev(EV_ATEST, (data & 0x10) ? 0 : 1);
	i186_int(&s_a, 0, (data >> 5) & 1);
	i186_int(&s_a, 1, (data >> 3) & 1);
	if ((diff & 0x80) && (data & 0x80))
		a_device_reset();
}
// (s_lpar) what the Z80s' side sends the worker, in the order sent, each with the time it was sent at
enum { PQ_CMD, PQ_CTL, PQ_G1, PQ_CATCH, PQ_FRAME };
typedef struct { int64_t time; uint8_t kind, a, b, pad; uint16_t v; } par_msg;
enum { PQ_N = 1024 };
static par_msg s_pq[PQ_N];
static unsigned s_pq_in, s_pq_out;   // (written by the Z80s' side / the worker)
static int64_t s_par_lim;            // (the Z80s' side: all it sends before this time is queued)
static uint16_t s_mcmd;              // (the master's copies: the command it wrote, the bitmap DACs it sent)
static uint8_t s_mg1[2];
static unsigned s_ps_lims, s_ps_catch;   // (profiling: par_stat)
static void par_post(int64_t time, int kind, uint8_t a, uint8_t b, uint16_t v)
{
	if (s_pq_in - __atomic_load_n(&s_pq_out, __ATOMIC_ACQUIRE) >= PQ_N)
		rbx_aux2_sync();   // (full: the worker empties it)
	par_msg *m = &s_pq[s_pq_in & (PQ_N - 1)];
	m->time = time;
	m->kind = (uint8_t)kind;
	m->a = a;
	m->b = b;
	m->v = v;
	__atomic_store_n(&s_pq_in, s_pq_in + 1, __ATOMIC_RELEASE);
}
static void par_wait(int64_t time, int kind)   // (a catch-up or the frame's end, done by the worker)
{
	par_post(time, kind, 0, 0, 0);
	rbx_aux2_kick();
	rbx_aux2_sync();
}
static void a_control_w(uint8_t data)
{
	const uint8_t diff = (t.last_control ^ data) & 0xf8;
	if (!diff)
		return;
	t.last_control = data;
	if (s_lpar) {
		par_post(now(), PQ_CTL, data, diff, 0);
		if ((diff & 0x80) && (data & 0x80))
			t.last_control = 0xf8;   // (a_device_reset's)
		return;
	}
	a_control_do(data, diff);
}

// ---- the master's banks (leland_m.cpp) ----
static void maps(void);
static void maps_m(void);
static void maps_s(void);
static void update_master_bank(void)
{
	static const uint32_t redline_l[4] = { 0x10000, 0x18000, 0x02000, 0x02000 };
	static const uint32_t viper_l[4] = { 0x02000, 0x10000, 0x18000, 0x02000 };
	static const uint32_t offroad_l[8] = { 0x02000, 0x02000, 0x10000, 0x18000, 0x20000, 0x28000, 0x30000, 0x38000 };
	switch (s_bk) {
	case BK_CERB:
		break;
	case BK_MAYHEM:
		t.batt_view = (t.spb & 0x24) == 0;
		t.mbank = !(t.spb & 4) ? 0x10000 : 0x1c000;
		break;
	case BK_DANGERZ:
		t.batt_view = (t.top_bank >> 7) & 1;
		t.mbank = !(t.alt_bank & 1) ? 0x02000 : 0x12000;
		break;
	case BK_BASEBAL2:
		t.batt_view = (t.top_bank >> 7) & 1;
		if (!t.batt_view)
			t.mbank = !(t.spb & 4) ? 0x10000 : 0x1c000;
		else
			t.mbank = !(t.top_bank & 0x40) ? 0x28000 : 0x30000;
		break;
	case BK_REDLINE:
		t.batt_view = (t.alt_bank & 3) == 1;
		t.mbank = redline_l[t.alt_bank & 3];
		break;
	case BK_VIPER:
		t.batt_view = (t.alt_bank >> 2) & 1;
		t.mbank = viper_l[t.alt_bank & 3];
		if (t.mbank >= s_mrom_size)
			t.mbank = viper_l[0];
		break;
	case BK_OFFROAD:
		t.batt_view = (t.alt_bank & 7) == 1;
		t.mbank = offroad_l[t.alt_bank & 7];
		if (t.mbank >= s_mrom_size)
			t.mbank = offroad_l[0];
		break;
	case BK_ATAXX: {
		static const uint32_t l[16] = { 0x02000, 0x18000, 0x20000, 0x28000, 0x30000, 0x38000, 0x40000, 0x48000,
		                                0x50000, 0x58000, 0x60000, 0x68000, 0x70000, 0x78000, 0x80000, 0x88000 };
		t.mbank = l[t.master_bank & 0x0f];
		if (t.mbank >= s_mrom_size)
			t.mbank = l[0];
		t.batt_view = (t.master_bank & 0x30) == 0x10 ? 1 : (t.master_bank & 0x30) == 0x20 ? 2 : 0;
		t.pal_view = (t.master_bank & 0x30) == 0x30;
		break;
	}
	}
	maps_m();
}

// ---- video (leland_v.cpp) ----
static void gfx_port_w(uint8_t data)
{
	if (t.gfxbank != data) {
		update_now();
		t.gfxbank = data;
	}
}
static void sound_port_w(uint8_t data)
{
	gfx_port_w(data);
	t.gfx_control = data;
	t.dac_control = data & 3;
	t.spb = data & 0x24;
	update_master_bank();
}
static void scroll_w(int offset, uint8_t data)
{
	update_now();
	switch (offset) {
	case 0: t.xscroll = (uint16_t)((t.xscroll & 0xff00) | data); break;
	case 1: t.xscroll = (uint16_t)((t.xscroll & 0x00ff) | (data << 8)); break;
	case 2: t.yscroll = (uint16_t)((t.yscroll & 0xff00) | data); break;
	case 3: t.yscroll = (uint16_t)((t.yscroll & 0x00ff) | (data << 8)); break;
	}
}
static void video_addr_w(int offset, uint8_t data, int num)
{
	if (!offset)
		t.vs[num].addr = (uint16_t)((t.vs[num].addr & 0xfe00) | ((data << 1) & 0x01fe));
	else {
		t.vs[num].addr = (uint16_t)(((data << 9) & 0xfe00) | (t.vs[num].addr & 0x01fe));
		t.vs[num].buffer = (data >> 7) & 1;
	}
}
static uint8_t vram_port_r(int offset, int num)
{
	uint16_t addr = t.vs[num].addr;
	const int inc = (offset >> 2) & 2;
	uint8_t ret;
	switch (offset & 7) {
	case 3:
		ret = s_vram[addr];
		addr = (uint16_t)(addr + (inc & (addr << 1)));
		addr ^= 1;
		break;
	case 5:
		ret = s_vram[addr | 1];
		addr = (uint16_t)(addr + inc);
		break;
	case 6:
		ret = s_vram[addr & ~1];
		addr = (uint16_t)(addr + inc);
		break;
	default:
		ret = 0;
		break;
	}
	t.vs[num].addr = addr;
	return ret;
}
static void vram_port_w(int offset, uint8_t data, int num)
{
	uint16_t addr = t.vs[num].addr;
	const int inc = (offset >> 2) & 2;
	const int trans = (offset >> 4) & num;
	update_now();
	switch (offset & 7) {
	case 1:
		s_vram[addr & ~1] = t.vs[num].latch[0];
		s_vram[addr | 1] = data;
		addr = (uint16_t)(addr + inc);
		break;
	case 2:
		s_vram[addr & ~1] = data;
		s_vram[addr | 1] = t.vs[num].latch[1];
		addr = (uint16_t)(addr + inc);
		break;
	case 3:
		if (trans) {
			if (!(data & 0xf0)) data |= s_vram[addr] & 0xf0;
			if (!(data & 0x0f)) data |= s_vram[addr] & 0x0f;
		}
		s_vram[addr] = data;
		addr = (uint16_t)(addr + (inc & (addr << 1)));
		addr ^= 1;
		break;
	case 5:
		t.vs[num].latch[1] = data;
		if (trans) {
			if (!(data & 0xf0)) data |= s_vram[addr | 1] & 0xf0;
			if (!(data & 0x0f)) data |= s_vram[addr | 1] & 0x0f;
		}
		s_vram[addr | 1] = data;
		addr = (uint16_t)(addr + inc);
		break;
	case 6:
		t.vs[num].latch[0] = data;
		if (trans) {
			if (!(data & 0xf0)) data |= s_vram[addr & ~1] & 0xf0;
			if (!(data & 0x0f)) data |= s_vram[addr & ~1] & 0x0f;
		}
		s_vram[addr & ~1] = data;
		addr = (uint16_t)(addr + inc);
		break;
	default:
		break;
	}
	t.vs[num].addr = addr;
}
static inline int ataxx_vport(int offset) { return ((offset >> 1) & 0x07) | ((offset << 3) & 0x08) | (offset & 0x10); }

static void pal_set(int i)
{
	int r, g, b;
	if (!s_ataxx) {   // BGR_233
		const uint8_t v = t.pal[i];
		r = v & 7; g = (v >> 3) & 7; b = v >> 6;
		r = (r << 5) | (r << 2) | (r >> 1);
		g = (g << 5) | (g << 2) | (g >> 1);
		b = b * 0x55;
	} else {          // xRGB_444 (little-endian words)
		const int v = t.pal[i * 2] | t.pal[i * 2 + 1] << 8;
		r = ((v >> 8) & 15) * 0x11; g = ((v >> 4) & 15) * 0x11; b = (v & 15) * 0x11;
	}
	s_rgb[i] = (uint32_t)(r << 16 | g << 8 | b);
}
// a bitmap byte's two pixels (high nibble left) as pen bits 6-9, the left one in the low half (little-endian pairs)
static uint32_t s_fg2[256];
// a tile code within the tiles (a mask for a power of two count: rbx_wrap's modulo is a division call on the ARM)
static inline uint32_t tile_wrap(uint32_t v)
{
	return !(s_ntiles & (s_ntiles - 1)) ? v & (s_ntiles - 1) : rbx_wrap(v, s_ntiles);
}
// the Ataxx board's tile codes for line y with this scroll
static void ataxx_codes(uint16_t *code, int y, uint16_t xs, uint16_t ys)
{
	const int ox = xs & 7, nt = (VIS_W + ox + 7) >> 3;
	const int ty = (y + ys) & 1023, row = ty >> 3;
	const int rbits = ((row & 0x3f) << 8) | ((row & 0x40) << 9);
	for (int k = 0; k < nt; k++) {
		const int idx = ((((xs & ~7) + k * 8) & 2047) >> 3) | rbits;
		code[k] = (uint16_t)tile_wrap((uint32_t)(s_qram[idx] | (s_qram[0x4000 | idx] & 0x7f) << 8));
	}
}
// line y into d from fg (the bitmap's row), the scroll, the bank and (Ataxx) the tile codes
static void compose(uint16_t *d, const uint8_t *fg, int y, uint16_t xs, uint16_t ys, uint8_t gfxbank, const uint16_t *codes)
{
	// the tilemap's row: the tiles under the line from the one at x = 0, 8 pixels each (color | pixel: the tiles' pixels
	// are below the color's bits), then the bitmap's pens ORed in two at a time
	uint8_t bgl[VIS_W + 16];
	const int ox = xs & 7, nt = (VIS_W + ox + 7) >> 3;
	if (!s_ataxx) {
		const int ty = (y + ys) & 2047, row = ty >> 3, fy = (ty & 7) * 8;
		const int char_bank = ((gfxbank >> 4) & 3) << 10, prom_bank = ((gfxbank >> 3) & 1) << 13;
		const int rbits = ((row & 0x1f) << 8) | ((row & 0xe0) << 9);
		for (int k = 0; k < nt; k++) {
			const int idx = ((((xs & ~7) + k * 8) & 2047) >> 3) | rbits;
			const uint8_t pv = s_prom[(uint32_t)(prom_bank | idx) & (s_prom_size - 1)];
			const uint32_t code = tile_wrap((uint32_t)(pv | ((idx >> 7) & 0x300) | char_bank));
			uint64_t g;
			memcpy(&g, s_gfx + code * 64 + (uint32_t)fy, 8);
			g |= (uint64_t)(pv >> 5) * 0x0808080808080808ull;   // (3-bit pixels: + is |)
			memcpy(bgl + k * 8, &g, 8);
		}
	} else {
		const int fy = ((y + ys) & 7) * 8;
		uint16_t cbuf[LL_NT];
		if (!codes) {
			ataxx_codes(cbuf, y, xs, ys);
			codes = cbuf;
		}
		for (int k = 0; k < nt; k++)
			memcpy(bgl + k * 8, s_gfx + (uint32_t)codes[k] * 64 + (uint32_t)fy, 8);   // (6-bit pixels)
	}
	const uint8_t *b = bgl + ox;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	if (s_opt & OPT_NEONDRAW) {   // (16 pixels at a time: the same pens)
		for (int x = 0; x < VIS_W; x += 16) {
			const uint8x16_t bg = vld1q_u8(b + x);
			const uint8x8_t f = vld1_u8(fg + (x >> 1));
			const uint8x8x2_t z = vzip_u8(vshr_n_u8(f, 4), vand_u8(f, vdup_n_u8(15)));   // (high nibble left)
			vst1q_u16(d + x, vorrq_u16(vmovl_u8(vget_low_u8(bg)), vshlq_n_u16(vmovl_u8(z.val[0]), 6)));
			vst1q_u16(d + x + 8, vorrq_u16(vmovl_u8(vget_high_u8(bg)), vshlq_n_u16(vmovl_u8(z.val[1]), 6)));
		}
		return;
	}
#endif
	for (int x = 0; x < VIS_W; x += 2) {
		const uint32_t v = ((uint32_t)b[x] | (uint32_t)b[x + 1] << 16) | s_fg2[fg[x >> 1]];
		memcpy(d + x, &v, 4);
	}
}
static void draw_line(int y)
{
	if (s_ll) {   // (kept for lel_render)
		lline_t *l = &s_ll[y];
		memcpy(l->fg, s_vram + (y << 8), sizeof(l->fg));
		l->xs = t.xscroll;
		l->ys = t.yscroll;
		l->gfxbank = t.gfxbank;
		l->valid = 1;
		if (s_ataxx)
			ataxx_codes(l->code, y, t.xscroll, t.yscroll);
		return;
	}
	compose(s_fb + y * VIS_W, s_vram + (y << 8), y, t.xscroll, t.yscroll, t.gfxbank, NULL);
}
// update_partial(vpos() - 1): first a test without the division for the usual case, nothing to draw yet (the lines
// from vblank: vpos() = 240 + u for u < 16, u - 16 after, u the lines since vblank; vpos() - 1 >= last_scan from
// u = last_scan + 17 on, and always for u < 16 while lines are left)
static void update_now(void)
{
	if (s_opt & OPT_UPDFAST) {
		if (t.last_scan >= VIS_H)
			return;
		const int64_t d = now() - t.vbl_start + PIX_AS / 2;
		if (d >= 16 * SCAN_AS && d < (int64_t)(t.last_scan + 17) * SCAN_AS)
			return;
	}
	update_partial(vpos() - 1);
}
static void update_partial(int scanline)
{
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 3);
	if (scanline > VIS_H - 1)
		scanline = VIS_H - 1;
	for (; t.last_scan <= scanline; t.last_scan++)
		draw_line(t.last_scan);
	rbx_prof_leave(pa);
}

// ---- inputs (leland_m.cpp) ----
static uint8_t port_rd(int port) { return port >= 0 ? (uint8_t)rbx_port_read(port) : 0; }
static int64_t eep_now(void) { return t.frame * 108544 + rbx_div64(now(), PIX_AS); }
// the custom bits (vblank, the EEPROM's DO) set only on the port they are on as it is read: no other reader sees them
// (IN3 on the Leland board, IN1 / IN2 on the Ataxx board; the extra ports by name are others)
static uint8_t in_port(int i)
{
	if (!s_ataxx) {
		if (i == 3) {
			rbx_port_custom(s_port_in[3], 0x02, vpos() >= 240 ? 0x02 : 0);
			rbx_port_custom(s_port_in[3], 0x01, eepser_do_read_93cxx(&s_eep, eep_now()) ? 0x01 : 0);
		}
	} else if (i == 1)
		rbx_port_custom(s_port_in[1], 0x02, vpos() >= 240 ? 0x02 : 0);
	else if (i == 2)
		rbx_port_custom(s_port_in[2], 0x01, eepser_do_read_93cxx(&s_eep, eep_now()) ? 0x01 : 0);
	return port_rd(s_port_in[i]);
}
static uint8_t an_port(int i) { return i < 6 ? port_rd(s_port_an[i]) : 0; }
static int dial_compute_value(int new_val, int indx)
{
	int delta = new_val - (int)t.dial_in[indx];
	uint8_t result = t.dial_res[indx] & 0x80;
	t.dial_in[indx] = (uint8_t)new_val;
	if (delta > 0x80)
		delta -= 0x100;
	else if (delta < -0x80)
		delta += 0x100;
	if (delta < 0) {
		result = 0x80;
		delta = -delta;
	} else if (delta > 0)
		result = 0x00;
	if (delta > 0x1f)
		delta = 0x1f;
	result |= (t.dial_res[indx] + delta) & 0x1f;
	t.dial_res[indx] = result;
	return result;
}
static void update_dangerz_xy(void)
{
	const uint8_t newy = an_port(0), newx = an_port(1);
	int dy = newy - t.dial_in[0], dx = newx - t.dial_in[1];
	if (dy <= -128) dy += 256; else if (dy >= 128) dy -= 256;
	if (dx <= -128) dx += 256; else if (dx >= 128) dx -= 256;
	t.dz_y += dy;
	t.dz_x += dx;
	if (t.dz_y < 0) t.dz_y = 0; else if (t.dz_y > 1023) t.dz_y = 1023;
	if (t.dz_x < 0) t.dz_x = 0; else if (t.dz_x > 1023) t.dz_x = 1023;
	t.dial_in[0] = newy;
	t.dial_in[1] = newx;
}
static uint8_t keycard_r(void)
{
	uint8_t result = 0;
	if (t.kc_state & 0x80) {
		if (t.kc_bit == 1)
			t.kc_shift = 0xff;   // (no keycard)
		result = (uint8_t)((~t.kc_shift & 1) << ((t.kc_state >> 4) & 3));
	}
	return result;
}
static void keycard_w(uint8_t data)
{
	const uint8_t new_state = data & 0xb0;
	const uint8_t new_clock = (data >> 6) & 1;
	if (!t.kc_state && new_state)
		t.kc_cmd[0] = t.kc_cmd[1] = t.kc_cmd[2] = 0;
	else if (t.kc_state && !new_state)
		t.kc_cmd[0] = t.kc_cmd[1] = t.kc_cmd[2] = 0;
	else if (t.kc_state == new_state) {
		if (!new_clock && t.kc_clock) {
			t.kc_shift >>= 1;
			t.kc_bit = (t.kc_bit + 1) & 7;
		} else if (!new_clock && !t.kc_clock && !(data & 0x80)) {
			t.kc_shift &= 0x7f;
			if ((data >> ((new_state >> 4) & 3)) & 1)
				t.kc_shift |= 0x80;
			if (t.kc_bit == 7) {
				t.kc_cmd[0] = t.kc_cmd[1];
				t.kc_cmd[1] = t.kc_cmd[2];
				t.kc_cmd[2] = t.kc_shift;
			}
		}
	}
	t.kc_state = new_state;
	t.kc_clock = new_clock;
}
static void eeprom_w(uint8_t data)
{
	const int64_t n = eep_now();
	eepser_di_write(&s_eep, (data >> 4) & 1);
	eepser_clk_write(&s_eep, (data >> 5) & 1, n);
	eepser_cs_write(&s_eep, (data >> 6) & 1, n);
}

// ---- the master's I/O ----
static uint8_t master_input_r(int offset)
{
	uint8_t result = 0xff;
	switch (offset) {
	case 0x00: result = in_port(0); break;
	case 0x01:
		result = in_port(1);
		if (s_zs.halted)
			result ^= 0x01;
		break;
	case 0x02:
	case 0x12:
		sync_ev(EV_MNMI, 0);
		break;
	case 0x03:
	case 0x13:
		result &= ay8910_data_r(&s_ay);
		break;
	case 0x10: result = in_port(2); break;
	case 0x11: result = in_port(3); break;
	}
	return result;
}
static void master_output_w(int offset, uint8_t data)
{
	switch (offset) {
	case 0x09:   // /MCONT
		sync_ev(EV_SRESET, (data & 1) ? 0 : 1);
		if (t.pal_view != ((data >> 1) & 1)) {
			t.pal_view = (data >> 1) & 1;
			maps_m();
		}
		sync_ev(EV_SNMI, (data & 4) ? 0 : 1);
		sync_ev(EV_SIRQ, (data & 8) ? 0 : 1);
		eeprom_w(data);
		break;
	case 0x0a:
	case 0x0b:
		if (s_lpar)
			ay_par_now();
		else {
			snd_now();
			ay_flush();
		}
		ay8910_write(&s_ay, offset - 0x0a, data);
		break;
	case 0x0c: case 0x0d: case 0x0e: case 0x0f:
		scroll_w(offset - 0x0c, data);
		break;
	}
}
static uint8_t akey_r(int offset)
{
	switch (offset) {
	case 0: return t.analog_result;
	case 1: return 0;
	case 2: return keycard_r() & 0x7f;
	}
	return 0;
}
static void akey_w(int offset, uint8_t data)
{
	switch (offset) {
	case 1:
		t.analog_result = an_port(data & 0x0f);
		t.top_bank = data & 0xc0;
		update_master_bank();
		break;
	case 2:
		keycard_w(data);
		break;
	}
}
static uint8_t response_r(void)
{
	// (MAME's retry_access: the master's access is done again once the other CPUs have caught up with it)
	const int64_t T = now();
	const int saved_exec = s_exec, saved_break = z80_break;
	const unsigned long saved_start = s_run_start;
	const unsigned long saved_end = s_run_end;
	const int64_t saved_local = t.cpu[0].local;
	if (!s_catch) {
		s_catch = 1;
		s_exec = -1;
		z80_break = 0;
		t.cpu[0].local = T;   // (the master stays where it is)
		lel_catch_up(T);
		if (s_lpar) {   // (the worker's 80186 up to T too)
			par_wait(T, PQ_CATCH);
			s_ps_catch++;
		}
		t.cpu[0].local = saved_local;
		s_exec = saved_exec;
		s_run_start = saved_start;
		s_run_end = saved_end;
		z80_break = 1;   // (retry_access aborts the master's timeslice)
		(void)saved_break;
		s_catch = 0;
	}
	return (uint8_t)t.response;
}
// the master's vblank waits: IN A,(port) / AND 2 / JR Z|NZ back to the IN, 30 cycles a turn, the vblank bit (a function
// of the time) the only input that matters. From within the IN the turns up to the bit's next change or the timeslice's
// end are done at once: the cycles and R moved on (3 instructions a turn), the rest of the state is the same each turn.
// Only while nothing else could act at the instruction boundaries (no break, no pending NMI / interrupt, no EI delay)
static uint8_t mbyte(uint16_t a)
{
	const uint8_t *p = s_mmap[a >> 8];
	return p ? p[a & 0xff] : 0;
}
static void master_wait_skip(uint8_t port, uint8_t v)
{
	z80 *const z = &s_zm;
	if (s_exec != 0 || s_in_cb || z80_break || z->iff_delay || z->nmi_pending || (t.cpu[0].irq && z->iff1) ||
	    z->op_rom)
		return;
	const uint16_t pc = z->pc;   // (past the IN)
	const uint8_t jr = mbyte((uint16_t)(pc + 2));
	int per;   // (a turn's cycles: IN 11, AND 7, JR taken 12 / JP 10)
	if (mbyte((uint16_t)(pc - 2)) != 0xdb || mbyte((uint16_t)(pc - 1)) != port || mbyte(pc) != 0xe6 ||
	    mbyte((uint16_t)(pc + 1)) != 0x02 || !s_mmap[(uint16_t)(pc - 2) >> 8] || !s_mmap[(uint16_t)(pc + 4) >> 8])
		return;
	if ((jr == 0x28 || jr == 0x20) && mbyte((uint16_t)(pc + 3)) == 0xfa)
		per = 30;
	else if ((jr == 0xca || jr == 0xc2) &&
	         (mbyte((uint16_t)(pc + 3)) | mbyte((uint16_t)(pc + 4)) << 8) == (uint16_t)(pc - 2))
		per = 28;
	else
		return;
	if ((jr == 0x28 || jr == 0xca) != !(v & 2))   // (the loop goes on)
		return;
	const int64_t n0 = now();
	const int64_t d0 = n0 - t.vbl_start + PIX_AS / 2;
	if (d0 < 0)
		return;
	// (vpos() >= 240 while the line count since vblank, mod 256, is below 16: the next line where that changes)
	const int64_t u0 = rbx_div64(d0, SCAN_AS);
	const int64_t uf = (u0 & 255) < 16 ? (u0 & ~(int64_t)255) + 16 : (u0 & ~(int64_t)255) + 256;
	const int64_t tf = t.vbl_start - PIX_AS / 2 + uf * SCAN_AS;
	int64_t k = rbx_div64(tf - n0 - 1, per * Z80_AS);   // (the turns whose IN reads before it)
	const long room = (long)(s_run_end - z->cyc) + 10;   // (turn k's IN starts before the timeslice's end)
	if (room < per)
		return;
	if (k > room / per)
		k = room / per;
	if (k < 1)
		return;
	z->cyc += (unsigned long)(per * k);
	z->r = (uint8_t)((z->r & 0x80) | ((z->r + 3 * k) & 0x7f));
}
static uint8_t m_in(z80 *z, uint8_t port)
{
	(void)z;
	const int p = s_rp[port];
	switch (s_rk[port]) {
	case RK_MVRAM: return vram_port_r(p, 0);
	case RK_INPUT: {
		const uint8_t v = master_input_r(p);
		if (p == 0x11)   // (IN3: the vblank bit)
			master_wait_skip(port, v);
		return v;
	}
	case RK_AKEY: return akey_r(p);
	case RK_RESP: return response_r();
	case RK_CDIAL1: {
		const uint8_t o = in_port(0), m = (uint8_t)dial_compute_value(an_port(0), 0);
		return (uint8_t)((o & 0xc0) | ((m & 0x80) >> 2) | (m & 0x1f));
	}
	case RK_CDIAL2: {
		const uint8_t o = in_port(2), m = (uint8_t)dial_compute_value(an_port(1), 1);
		return (uint8_t)((o & 0xc0) | ((m & 0x80) >> 2) | (m & 0x1f));
	}
	case RK_DZU: update_dangerz_xy(); return (uint8_t)(((t.dz_y >> 2) & 0xc0) | ((t.dz_x >> 8) & 0x03));
	case RK_DZY: update_dangerz_xy(); return (uint8_t)t.dz_y;
	case RK_DZX: update_dangerz_xy(); return (uint8_t)t.dz_x;
	case RK_PED1:
	case RK_PED2: {
		static const uint8_t pv[8] = { 0xf0, 0xe0, 0xc0, 0xd0, 0x90, 0xb0, 0x30, 0x70 };
		return pv[in_port(s_rk[port] == RK_PED1 ? 0 : 2) >> 5] | 0x0f;
	}
	case RK_RWH1: return (uint8_t)dial_compute_value(an_port(0), 0);
	case RK_RWH2: return (uint8_t)dial_compute_value(an_port(1), 1);
	case RK_OWH1: return (uint8_t)dial_compute_value(an_port(3), 0);
	case RK_OWH2: return (uint8_t)dial_compute_value(an_port(4), 1);
	case RK_OWH3: return (uint8_t)dial_compute_value(an_port(5), 2);
	case RK_PORT: return port_rd(s_port_x[p]);
	case RK_TRACK: return (uint8_t)dial_compute_value(an_port(p), p);
	case RK_INDY:
		return p == 1 ? t.analog_result : (p == 3) ? 0xff : 0;
	case RK_EEP: return in_port(2);
	case RK_AXIN:
		if (p == 6)
			return in_port(0);
		if (p == 7) {
			uint8_t r = in_port(1);
			if (s_zs.halted)
				r ^= 0x01;
			master_wait_skip(port, r);   // (IN1: the vblank bit)
			return r;
		}
		return 0xff;
	}
	return 0;
}
static void m_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	const int p = s_wp[port];
	switch (s_wk[port]) {
	case WK_MVRAM: sync_ev(EV_MVRAM, p << 8 | v); break;
	case WK_OUTPUT: master_output_w(p, v); break;
	case WK_ALT:
	case WK_ALTCTL:
		t.alt_bank = v & 0x0f;
		update_master_bank();
		if (s_wk[port] == WK_ALTCTL)
			a_control_w(v);
		break;
	case WK_CMDLO:
		if (s_lpar) {
			s_mcmd = (uint16_t)((s_mcmd & 0xff00) | v);
			par_post(now(), PQ_CMD, 0, 0, s_mcmd);
			break;
		}
		set_command((uint16_t)((t.command & 0xff00) | v));
		sync_ev(EV_LATCH, t.command);
		break;
	case WK_CMDHI:
		if (s_lpar) {
			s_mcmd = (uint16_t)((s_mcmd & 0x00ff) | v << 8);
			par_post(now(), PQ_CMD, 0, 0, s_mcmd);
			break;
		}
		set_command((uint16_t)((t.command & 0x00ff) | v << 8));
		sync_ev(EV_LATCH, t.command);
		break;
	case WK_AKEY: akey_w(p, v); break;
	case WK_AXCTL:
		a_control_w((uint8_t)(((v & 1) << 7) | ((v & 2) << 5) | ((v & 4) << 3) | ((v & 8) << 1)));
		break;
	case WK_EEP: eeprom_w(v); break;
	case WK_INDY:
		if (p == 3)
			t.analog_result = an_port(3 + v);
		break;
	case WK_AXOUT:
		switch (p) {
		case 0: case 1: case 2: case 3: scroll_w(p, v); break;
		case 4:
			t.master_bank = v;
			update_master_bank();
			break;
		case 5:
			sync_ev(EV_SIRQ, (v & 1) ? 0 : 1);
			sync_ev(EV_SNMI, (v & 4) ? 0 : 1);
			sync_ev(EV_SRESET, (v & 0x10) ? 0 : 1);
			break;
		case 8: {
			const uint8_t sl = (uint8_t)(v + 1);
			tm_adjust(T_MINT, now() + time_until_pos(sl), sl);
			break;
		}
		}
		break;
	}
}

// ---- the master's memory ----
static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_mmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (s_ataxx) {
		if (a >= 0xfffc && !t.pal_view) {
			const int off = a & 3, slot = (off >> 1) & 1;
			const uint32_t w = ((uint32_t)slot << 16) | t.xrom_addr[slot];
			const uint16_t v = 2 * w + 1 < s_xrom_size ? (uint16_t)(s_xrom[2 * w] | s_xrom[2 * w + 1] << 8) : 0xffff;
			return (uint8_t)(v >> ((off & 1) << 3));
		}
		if (a >= 0xf800 && a < 0xfffc)
			return t.tram[a - 0xf800];
	}
	return 0;
}
static int s_alley_len;
static void m_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_ataxx) {
		if (t.pal_view && a >= 0xf800) {
			t.pal[a - 0xf800] = v;
			pal_set((a - 0xf800) >> 1);
			return;
		}
		if (a >= 0xa000 && a < 0xe000) {
			if (t.batt_view == 1)
				t.batt[a - 0xa000] = v;
			else if (t.batt_view == 2) {
				update_now();
				s_qram[((t.master_bank & 0xc0) << 8) | (a - 0xa000)] = v;
			}
		} else if (a >= 0xe000 && a < 0xf800)
			t.mram[a - 0xe000] = v;
		else if (a == 0xfff8 || a == 0xfff9)
			video_addr_w(a & 1, v, 0);
		else if (a >= 0xfffc) {
			const int off = a & 3, slot = (off >> 1) & 1, shift = (off & 1) << 3;
			t.xrom_addr[slot] = (uint16_t)((t.xrom_addr[slot] & ~(0xff << shift)) | (v << shift));
		} else if (a >= 0xf800)
			t.tram[a - 0xf800] = v;
		return;
	}
	if (a >= 0xa000 && a < 0xe000) {
		if (t.batt_view)
			t.batt[a - 0xa000] = v;
	} else if (a >= 0xe000 && a < 0xf000) {
		if (a == 0xe0ca && s_init_alley) {   // alleymas_joystick_kludge_w
			t.mram[0xca] = (s_zm.pc == (uint16_t)(0x1827 + s_alley_len)) ? 1 : v;
			if (t.batt[0] == 0) {
				t.batt[0] = 'C';
				t.batt[1] = 'I';
				t.batt[2] = 'N';
			}
		} else
			t.mram[a - 0xe000] = v;
	} else if (a >= 0xf000 && a < 0xf400) {
		if (t.pal_view) {
			t.pal[a - 0xf000] = v;
			pal_set(a - 0xf000);
		}
	} else if (a == 0xf800 || a == 0xf801)
		video_addr_w(a & 1, v, 0);
}

// ---- the slave ----
static void slave_bank_w(uint8_t data)
{
	uint32_t b;
	if (s_sl == SL_SMALL) {
		b = 0x10000 + 0xc000 * (data & 1);
		if (b >= s_srom_size)
			b = 0x10000;
	} else if (s_sl == SL_LARGE) {
		b = 0x10000 + 0x8000 * (uint32_t)(data & 0x0f);
		if (b >= s_srom_size)
			b = 0x10000;
	} else {
		const int bank = data & 0x0f;
		if (!bank)
			b = 0x2000;
		else {
			b = 0x10000 * (uint32_t)bank + 0x8000 * (uint32_t)((data >> 4) & 1);
			if (s_srom_size > 0x100000)
				b += 0x100000 * (uint32_t)((data >> 5) & 1);
		}
		if (b >= s_srom_size)
			b = 0x2000;
	}
	t.sbank = b;
	maps_s();
}
static uint8_t s_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_smap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (s_sl <= SL_LARGE) {
		if (a == 0xf802)
			return (uint8_t)vpos();
	} else if (a == 0xfffe)
		return (uint8_t)vpos();
	else if (s_sl == SL_ASYLUM && a >= 0xf000 && a < 0xfffc)
		return t.sram2[a - 0xf000];
	return 0;
}
static void s_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000 && a < 0xf000) {
		t.sram[a - 0xe000] = v;
		return;
	}
	if (s_sl <= SL_LARGE) {
		if (a == 0xf800 || a == 0xf801)
			video_addr_w(a & 1, v, 1);
		else if ((s_sl == SL_SMALL && a == 0xf803) || (s_sl == SL_LARGE && a == 0xc000))
			slave_bank_w(v);
	} else {
		if (a == 0xfffc || a == 0xfffd)
			video_addr_w(a & 1, v, 1);
		else if (a == 0xffff)
			slave_bank_w(v);
		else if (s_sl == SL_ASYLUM && a >= 0xf000 && a < 0xfffc)
			t.sram2[a - 0xf000] = v;
	}
}
static uint8_t s_in(z80 *z, uint8_t port)
{
	(void)z;
	if (!s_ataxx) {
		if ((port & 0xbf) < 0x20)
			return vram_port_r(port & 0x1f, 1);
	} else if (port >= 0x60 && port < 0x80)
		return vram_port_r(ataxx_vport(port - 0x60), 1);
	return 0;
}
static void s_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (!s_ataxx) {
		if ((port & 0xbf) < 0x20)
			vram_port_w(port & 0x1f, v, 1);
	} else if (port >= 0x60 && port < 0x80)
		vram_port_w(ataxx_vport(port - 0x60), v, 1);
}

// the master's map from its banks (kept while they stay the same: the bank ports are written often with the same values)
static uint32_t s_mkey = 0xffffffffu;
static void maps_m(void)
{
	const uint32_t key = t.mbank | (uint32_t)t.batt_view << 24 | (uint32_t)t.pal_view << 26 |
	                     (uint32_t)(t.master_bank & 0xc0) << 24;
	if (key == s_mkey)
		return;
	s_mkey = key;
	if (s_opt & OPT_MAPCACHE)
		for (int k = 0; k < s_mcache_n; k++)
			if (s_mcache_key[k] == key) {
				s_mmap = s_mcache[k];
				s_zm.read_map = (const uint8_t *const *)s_mmap;
				return;
			}
	const int slot = s_mcache_next;
	s_mcache_next = (s_mcache_next + 1) & 7;
	if (s_mcache_n < 8)
		s_mcache_n++;
	s_mcache_key[slot] = key;
	s_mmap = s_mcache[slot];
	s_zm.read_map = (const uint8_t *const *)s_mmap;
	for (int p = 0; p < 256; p++) {
		const uint32_t a = (uint32_t)p << 8;
		uint8_t *m = NULL;
		if (a < 0x2000)
			m = s_mrom + a;
		else if (!s_ataxx && s_cfg == CFG_LELAND && a < 0xe000) {
			if (a >= 0xa000 && t.batt_view)
				m = t.batt + (a - 0xa000);
			else if (t.mbank + (a - 0x2000) + 0x100 <= s_mrom_size)
				m = s_mrom + t.mbank + (a - 0x2000);
		} else if (a < 0xa000) {
			if (t.mbank + (a - 0x2000) + 0x100 <= s_mrom_size)
				m = s_mrom + t.mbank + (a - 0x2000);
		} else if (a < 0xe000) {
			if (t.batt_view == 1)
				m = t.batt + (a - 0xa000);
			else if (t.batt_view == 2)
				m = s_qram + ((t.master_bank & 0xc0) << 8) + (a - 0xa000);
			else if (a + 0x100 <= s_mrom_size)
				m = s_mrom + a;
		} else if (!s_ataxx) {
			if (a < 0xf000)
				m = t.mram + (a - 0xe000);
			else if (a < 0xf400 && t.pal_view)
				m = t.pal + (a - 0xf000);
		} else {
			if (t.pal_view && a >= 0xf800)
				m = t.pal + (a - 0xf800);
			else if (a < 0xf800)
				m = t.mram + (a - 0xe000);
			else if (a < 0xff00)
				m = t.tram + (a - 0xf800);
		}
		s_mmap[p] = m;
	}
}
static uint32_t s_skey = 0xffffffffu;
// (OPT_SMAPCACHE) the slave's maps by bank (its bank port is written a dozen times a frame)
static uint8_t *s_scache[8][256];
static uint32_t s_scache_key[8];
static int s_scache_n, s_scache_next;
static void maps_s(void)
{
	if (t.sbank == s_skey)
		return;
	s_skey = t.sbank;
	if (s_opt & OPT_SMAPCACHE) {   // (the maps made before, by bank: copied back)
		for (int k = 0; k < s_scache_n; k++)
			if (s_scache_key[k] == t.sbank) {
				memcpy(s_smap, s_scache[k], sizeof(s_smap));
				return;
			}
	}
	for (int p = 0; p < 256; p++) {
		const uint32_t a = (uint32_t)p << 8;
		uint8_t *m = NULL;
		if (a < 0x2000)
			m = s_srom + a;
		else if (s_sl == SL_SMALL) {
			if (a < 0xe000 && t.sbank + (a - 0x2000) + 0x100 <= s_srom_size)
				m = s_srom + t.sbank + (a - 0x2000);
		} else if (s_sl == SL_LARGE) {
			if (a >= 0x4000 && a < 0xc000 && t.sbank + (a - 0x4000) + 0x100 <= s_srom_size)
				m = s_srom + t.sbank + (a - 0x4000);
		} else {
			if (a < 0xa000) {
				if (t.sbank + (a - 0x2000) + 0x100 <= s_srom_size)
					m = s_srom + t.sbank + (a - 0x2000);
			} else if (a < 0xe000) {
				if (a + 0x100 <= s_srom_size)
					m = s_srom + a;
			}
		}
		if (a >= 0xe000 && a < 0xf000)
			m = t.sram + (a - 0xe000);
		s_smap[p] = m;
	}
	if (s_opt & OPT_SMAPCACHE) {
		const int slot = s_scache_next;
		s_scache_next = (s_scache_next + 1) & 7;
		if (s_scache_n < 8)
			s_scache_n++;
		s_scache_key[slot] = t.sbank;
		memcpy(s_scache[slot], s_smap, sizeof(s_smap));
	}
}
static void maps(void)
{
	s_mkey = s_skey = 0xffffffffu;
	s_mcache_n = s_mcache_next = 0;
	s_scache_n = s_scache_next = 0;
	zl_clear();
	maps_m();
	maps_s();
}

// ---- timers ----
static void slave_reset(void)
{
	const unsigned long c = s_zs.cyc;
	z80_init(&s_zs);
	s_zs.read_byte = s_read;
	s_zs.write_byte = s_write;
	s_zs.port_in = s_in;
	s_zs.port_out = s_out;
	s_zs.read_map = (const uint8_t *const *)s_smap;
	s_zs.cyc = c;
}
// the 80186 board's timers and events (with s_lpar on the worker)
static void a_fire(int i)
{
	const int param = t.tm[i].param;
	if (i >= T_SYNC) {
		switch (t.tm[i].ev) {
		case EV_AINT: i186_set_irq(&s_a, param); break;
		case EV_ARESET:
			if (param)
				t.cpu[2].nsusp = 1;
			else if (t.cpu[2].nsusp) {
				i186_reset(&s_a);
				s_a.cpu.total = 0;
				t.cpu[2].nsusp = 0;
			}
			break;
		case EV_ATEST: i186_set_test(&s_a, param); break;
		case EV_LATCH: set_command((uint16_t)param); break;
		}
		return;
	}
	if (i < T_PIT)
		i186_timer_elapsed(&s_a, i - T_I86);
	else {
		const int chip = (i - T_PIT) / 3;
		pit8253_update(&s_pit[chip], a_now());
		pit_timers(chip);
	}
}
static void fire(int i)
{
	const int param = t.tm[i].param;
#ifdef LEL_PCSTAT
	s_nfire[i >= T_SYNC ? T_SYNC + t.tm[i].ev : i]++;
#endif
	if (i >= T_SYNC) {
		switch (t.tm[i].ev) {
		case EV_MNMI:
			if (!t.cpu[0].nmi && param)
				z80_gen_nmi(&s_zm);
			t.cpu[0].nmi = (uint8_t)param;
			break;
		case EV_MIRQ: t.cpu[0].irq = 1; break;
		case EV_SIRQ: t.cpu[1].irq = param; break;
		case EV_SNMI:
			if (!t.cpu[1].nmi && param)
				z80_gen_nmi(&s_zs);
			t.cpu[1].nmi = (uint8_t)param;
			break;
		case EV_SRESET:
			if (param)
				t.cpu[1].nsusp = 1;
			else if (t.cpu[1].nsusp) {
				slave_reset();
				t.cpu[1].nsusp = 0;
			}
			break;
		case EV_AINT:
		case EV_ARESET:
		case EV_ATEST:
		case EV_LATCH: a_fire(i); break;
		case EV_MVRAM: vram_port_w((param >> 8) & 0xff, (uint8_t)param, 0); break;
		}
		return;
	}
	switch (i) {
	case T_VBLANK:
		t.vbl_start = now();
		if (!s_ataxx && (in_port(1) & 0x0e) != 0x0e)   // (leland_master_interrupt: the coins)
			sync_ev(EV_MNMI, 1);
		update_partial(VIS_H - 1);
		rbx_video_wait_idle();
		if (s_ll)
			memcpy(s_snap->ll, s_ll, sizeof(s_snap->ll));
		else
			memcpy(s_snap->fb, s_fb, sizeof(s_snap->fb));
		memcpy(s_snap->pal, s_rgb, sizeof(s_rgb));
		rbx_video_frame_done();
		tm_adjust(T_VBLANK, now() + time_until_pos(240), 0);
		s_frame_done = 1;
		break;
	case T_SCAN0:
		t.last_scan = 0;
		tm_adjust(T_SCAN0, now() + time_until_pos(0), 0);
		break;
	case T_MINT:
		sync_ev(EV_MIRQ, 1);
		if (!s_ataxx) {
			const uint8_t sl = (uint8_t)(param + 16);
			tm_adjust(T_MINT, now() + time_until_pos(sl), sl);
		} else
			tm_adjust(T_MINT, now() + time_until_pos(param), param);
		break;
	case T_DAC: {   // (scanline_callback: the gen 1 DACs from the bitmap)
		const uint8_t last = (uint8_t)(param - 1);
		uint8_t d0 = t.g1dac[0], d1 = t.g1dac[1];
		if (!(t.dac_control & 1))
			d0 = s_vram[last << 8 | 0xa0];
		if (!(t.dac_control & 2))
			d1 = s_vram[last << 8 | 0xa1];
		if (s_lpar) {   // (the worker's mixer: sent with the time)
			if (d0 != s_mg1[0] || d1 != s_mg1[1]) {
				s_mg1[0] = d0;
				s_mg1[1] = d1;
				par_post(now(), PQ_G1, d0, d1, 0);
			}
		} else if (d0 != t.g1dac[0] || d1 != t.g1dac[1]) {
			snd_now();
			t.g1dac[0] = d0;
			t.g1dac[1] = d1;
			snd_level();
		}
		const uint8_t sl = (uint8_t)(param + 1);
		tm_adjust(T_DAC, now() + time_until_pos(sl), sl);
		break;
	}
	default:
		if (i >= T_I86 && i < T_PIT + 9)
			a_fire(i);
		break;
	}
}
static void execute_timers(void)
{
	for (;;) {
		const int h = head();
		if (h < 0 || t.tm[h].expire > t.base)
			break;
		const int saved = s_in_cb;
		const int64_t saved_t = s_cb_time;
		s_in_cb = 1;
		s_cb_time = t.tm[h].expire;
		t.tm[h].en = 0;
		t.tm[h].expire = NEVER;
		live_set(h, 0);
		s_head = s_head2 ? s_next : -2;   // (h was the head: the others' head follows)
		s_next = -2;
		fire(h);
		s_in_cb = saved;
		s_cb_time = saved_t;
	}
}

// ---- the Z80s' RAM wait loops, run from a model (OPT_ZLOOP) ----
// The timeslices here are short (the PITs' and the 80186's timers: 1000 - 2000 a frame), so a CPU waiting in a loop
// for its interrupt handler to change a RAM byte spends its timeslices in it, a turn or two each. Within a
// timeslice nothing else writes the CPU's RAM and its interrupt lines stay as they are, so the loop's instructions do
// the same each turn: at a timeslice's start inside a known loop, its instructions are stepped here with the
// interpreter's effects (registers, flags, WZ, R, cycles, the INT line latch), the whole turns in closed form, up to
// the slice's end or the instruction that leaves the loop (left to the interpreter). Only while no interrupt can be
// taken (no NMI pending, no EI delay, INT off or IFF1 0), the code and the byte read through the read map.
//  T1 (offroad 637e, asylum b9a2, pigout c6fc, viper 3d14): L: ld a,(nn) / or a / ret p / dec|inc bc / ld a,b /
//     or c / ld a,n / call z,mm / jr L
//  T2 (redlin2p 1c85): L: inc hl / ld a,(nn) / cp b / jr z,L
//  T3 (ataxx 2060): L: ld a,(nn) / and a|or a / jr z|nz,L
enum { ZK_LDA_NN, ZK_ORA, ZK_ANDA, ZK_RETP, ZK_BC, ZK_LDAB, ZK_ORC, ZK_LDAN, ZK_CALLZ, ZK_JR, ZK_INCHL, ZK_CPB, ZK_JRZ,
       ZK_JRNZ };
typedef struct {
	uint8_t type, ni, len, n;       // (type 0: none)
	uint16_t L, nn, mm;
	int8_t bcd;                     // (T1: dec -1 / inc +1)
	uint8_t kind[9], off[9], cyc[9];
	uint16_t per;                   // (a turn's cycles)
	const uint8_t *pg[2];           // (the code's pages when found: a bank switch is a different loop)
	uint8_t code[15];               // (its bytes: checked again each time, the code may be in RAM)
} zloop_t;
static zloop_t s_zl[2];
static uint32_t s_zl_miss[2][1024];   // (addresses without a loop, with their page's low bits + 1: 0 = none)
#ifdef LEL_PCSTAT
static uint64_t s_zl_turns[2], s_zl_steps[2], s_zl_runs[2];
#endif
static void zl_clear(void)
{
	memset(s_zl, 0, sizeof(s_zl));
	memset(s_zl_miss, 0, sizeof(s_zl_miss));
}
static inline uint8_t zl_rd(const uint8_t *const *map, uint16_t a, int *ok)
{
	const uint8_t *p = map[a >> 8];
	if (!p) {
		*ok = 0;
		return 0;
	}
	return p[a & 0xff];
}
static const uint32_t s_par[8] = { 0x69969669, 0x96696996, 0x96696996, 0x69969669, 0x96696996, 0x69969669, 0x69969669,
                                   0x96696996 };
static inline void zl_logic(z80 *z, uint8_t v, int h)   // (or / and: the core's lor / land flags)
{
	z->sf = v >> 7;
	z->zf = v == 0;
	z->hf = h;
	z->pf = (s_par[v >> 5] >> (v & 31)) & 1;
	z->nf = 0;
	z->cf = 0;
	z->xf = (v >> 3) & 1;
	z->yf = (v >> 5) & 1;
}
static inline void zl_cp(z80 *z, uint8_t a, uint8_t b)   // (the core's cp: subb = addb(a, ~b, 1), cf hf inverted)
{
	const uint8_t nb = (uint8_t)~b;
	const int32_t res = a + nb + 1;
	const int32_t cr = res ^ a ^ nb;
	const uint8_t r8 = (uint8_t)res;
	z->sf = r8 >> 7;
	z->zf = r8 == 0;
	z->hf = !((cr >> 4) & 1);
	z->pf = ((cr >> 7) & 1) != ((cr >> 8) & 1);
	z->cf = !((cr >> 8) & 1);
	z->nf = 1;
	z->yf = (b >> 5) & 1;
	z->xf = (b >> 3) & 1;
}
// the loop whose instruction is at pc (0: none)
static int zl_find(const uint8_t *const *map, uint16_t pc, zloop_t *l)
{
	static const uint8_t t1o[9] = { 0, 3, 4, 5, 6, 7, 8, 10, 13 }, t1c[9] = { 13, 4, 5, 6, 4, 4, 7, 10, 12 };
	static const uint8_t t1k[9] = { ZK_LDA_NN, ZK_ORA, ZK_RETP, ZK_BC, ZK_LDAB, ZK_ORC, ZK_LDAN, ZK_CALLZ, ZK_JR };
	static const uint8_t t2o[4] = { 0, 1, 4, 5 }, t2c[4] = { 6, 13, 4, 12 };
	static const uint8_t t2k[4] = { ZK_INCHL, ZK_LDA_NN, ZK_CPB, ZK_JRZ };
	static const uint8_t t3o[3] = { 0, 3, 4 }, t3c[3] = { 13, 4, 12 };
	// the opcodes at those offsets (0 = either of two: dec / inc bc, and / or a, jr z / nz): first the byte at pc
	static const uint8_t t1p[9] = { 0x3a, 0xb7, 0xf0, 0, 0x78, 0xb1, 0x3e, 0xcc, 0x18 }, t2p[4] = { 0x23, 0x3a, 0xb8, 0x28 };
	static const uint8_t t3p[3] = { 0x3a, 0, 0 };
	if (!map[pc >> 8])
		return 0;
	const uint8_t op = map[pc >> 8][pc & 0xff];
	for (int type = 1; type <= 3; type++) {
		const uint8_t *o = type == 1 ? t1o : type == 2 ? t2o : t3o, *p = type == 1 ? t1p : type == 2 ? t2p : t3p;
		const int ni = type == 1 ? 9 : type == 2 ? 4 : 3, len = type == 1 ? 15 : type == 2 ? 7 : 6;
		for (int i = 0; i < ni; i++) {
			if (p[i] ? op != p[i] :
			    type == 1 ? op != 0x0b && op != 0x03 : i == 1 ? op != 0xa7 && op != 0xb7 : op != 0x28 && op != 0x20)
				continue;
			const uint16_t L = (uint16_t)(pc - o[i]);
			if ((uint16_t)(L + len - 1) < L || !map[L >> 8] || !map[(uint16_t)(L + len - 1) >> 8])
				continue;
			uint8_t b[15];
			int ok = 1;
			for (int k = 0; k < len; k++)
				b[k] = zl_rd(map, (uint16_t)(L + k), &ok);
			memset(l, 0, sizeof(*l));
			if (type == 1) {
				if (b[0] != 0x3a || b[3] != 0xb7 || b[4] != 0xf0 || (b[5] != 0x0b && b[5] != 0x03) || b[6] != 0x78 ||
				    b[7] != 0xb1 || b[8] != 0x3e || b[10] != 0xcc || b[13] != 0x18 || b[14] != 0xf1)
					continue;
				l->bcd = b[5] == 0x0b ? -1 : 1;
				l->n = b[9];
				l->mm = (uint16_t)(b[11] | b[12] << 8);
				memcpy(l->kind, t1k, 9);
				memcpy(l->cyc, t1c, 9);
			} else if (type == 2) {
				if (b[0] != 0x23 || b[1] != 0x3a || b[4] != 0xb8 || b[5] != 0x28 || b[6] != 0xf9)
					continue;
				memcpy(l->kind, t2k, 4);
				memcpy(l->cyc, t2c, 4);
			} else {
				if (b[0] != 0x3a || (b[3] != 0xa7 && b[3] != 0xb7) || (b[4] != 0x28 && b[4] != 0x20) || b[5] != 0xfa)
					continue;
				l->kind[0] = ZK_LDA_NN;
				l->kind[1] = b[3] == 0xa7 ? ZK_ANDA : ZK_ORA;
				l->kind[2] = b[4] == 0x28 ? ZK_JRZ : ZK_JRNZ;
				memcpy(l->cyc, t3c, 3);
			}
			l->nn = type == 2 ? (uint16_t)(b[2] | b[3] << 8) : (uint16_t)(b[1] | b[2] << 8);
			if (!map[l->nn >> 8])
				continue;
			l->type = (uint8_t)type;
			l->ni = (uint8_t)ni;
			l->len = (uint8_t)len;
			l->L = L;
			memcpy(l->off, o, (size_t)ni);
			l->per = 0;
			for (int k = 0; k < ni; k++)
				l->per = (uint16_t)(l->per + l->cyc[k]);
			l->pg[0] = map[L >> 8];
			l->pg[1] = map[(uint16_t)(L + len - 1) >> 8];
			memcpy(l->code, b, (size_t)len);
			return 1;
		}
	}
	return 0;
}
// steps the loop from the timeslice's start (see above); returns with z at an instruction boundary
static void zl_run(z80 *z, int cpu, unsigned long end)
{
	const uint8_t *const *map = cpu ? (const uint8_t *const *)s_smap : (const uint8_t *const *)s_mmap;
	if (z->halted || z->iff_delay || z->nmi_pending || (t.cpu[cpu].irq && z->iff1) || z->op_rom || z80_m1_read ||
	    z80_break || (long)(z->cyc - end) >= 0)
		return;
	zloop_t *l = &s_zl[cpu];
	if ((long)(end - z->cyc) < 3 * (l->type ? l->per : 29))   // (a short timeslice: the interpreter is as quick)
		return;
	const uint16_t pc0 = z->pc;
	int same = l->type && (uint16_t)(pc0 - l->L) < l->len && map[l->L >> 8] == l->pg[0] &&
	           map[(uint16_t)(l->L + l->len - 1) >> 8] == l->pg[1] && map[l->nn >> 8];
	if (same) {
		if (!((l->L ^ (l->L + l->len - 1)) >> 8))   // (on one page)
			same = !memcmp(l->pg[0] + (l->L & 0xff), l->code, l->len);
		else
			for (int k = 0; same && k < l->len; k++) {
				const uint16_t a = (uint16_t)(l->L + k);
				same = map[a >> 8][a & 0xff] == l->code[k];
			}
	}
	if (!same) {   // (the loop found last is kept for when the code comes back to it)
		const uint32_t key = (uint32_t)pc0 | (uint32_t)((uintptr_t)map[pc0 >> 8] & 0xffff) << 16;
		if (key + 1 == s_zl_miss[cpu][pc0 & 1023])
			return;
		zloop_t nl;
		if (!zl_find(map, pc0, &nl)) {
			s_zl_miss[cpu][pc0 & 1023] = key + 1;
			return;
		}
		*l = nl;
	}
	int i = 0;
	while (i < l->ni && (uint16_t)(l->L + l->off[i]) != pc0)
		i++;
	if (i == l->ni)
		return;   // (inside an instruction's bytes: not a boundary of this loop)
	const uint8_t m = map[l->nn >> 8][l->nn & 0xff];
	int stepped = 0, turns = 0, from_l = i == 0;   // (turns: whole ones stepped from L, the exits checked with m)
	for (;;) {
		if ((long)(z->cyc - end) >= 0)
			break;
		if (i == 0 && turns) {   // (at L after a whole turn: the next turns in closed form)
			unsigned long k = (end - 1 - z->cyc) / l->per;
			if (l->type == 1) {
				const uint16_t bc = (uint16_t)(z->b << 8 | z->c);
				const unsigned long lim = (l->bcd < 0 ? (bc ? bc : 65536u) : 65536u - bc) - 1;
				if (k > lim)
					k = lim;
				if (k) {
					const uint16_t nbc = (uint16_t)(bc + (int)l->bcd * (int)k);
					z->b = (uint8_t)(nbc >> 8);
					z->c = (uint8_t)nbc;
					zl_logic(z, (uint8_t)(z->b | z->c), 0);   // (or c, then ld a,n)
				}
			} else if (l->type == 2 && k) {
				const uint16_t hl = (uint16_t)((z->h << 8 | z->l) + k);
				z->h = (uint8_t)(hl >> 8);
				z->l = (uint8_t)hl;
			}
			if (k) {
				z->cyc += k * l->per;
				z->r = (uint8_t)((z->r & 0x80) | ((z->r + l->ni * k) & 0x7f));
#ifdef LEL_PCSTAT
				s_zl_turns[cpu] += k;
#endif
				turns += (int)k;
				if ((long)(z->cyc - end) >= 0)
					break;
			}
		}
		// one instruction (its start: pc = L + off[i]); the leaving ones are left to the interpreter
		const uint8_t kd = l->kind[i];
		if ((kd == ZK_RETP && !z->sf) || (kd == ZK_CALLZ && z->zf) || (kd == ZK_JRZ && !z->zf) || (kd == ZK_JRNZ && z->zf))
			break;
		z->cyc += l->cyc[i];
		z->r = (uint8_t)((z->r & 0x80) | ((z->r + 1) & 0x7f));
		switch (kd) {
		case ZK_LDA_NN: z->a = m; z->mem_ptr = (uint16_t)(l->nn + 1); break;
		case ZK_ORA: zl_logic(z, z->a, 0); break;
		case ZK_ANDA: zl_logic(z, z->a, 1); break;
		case ZK_RETP: break;
		case ZK_BC: {
			const uint16_t bc = (uint16_t)((z->b << 8 | z->c) + l->bcd);
			z->b = (uint8_t)(bc >> 8);
			z->c = (uint8_t)bc;
			break;
		}
		case ZK_LDAB: z->a = z->b; break;
		case ZK_ORC: z->a |= z->c; zl_logic(z, z->a, 0); break;
		case ZK_LDAN: z->a = l->n; break;
		case ZK_CALLZ: z->mem_ptr = l->mm; break;
		case ZK_INCHL: {
			const uint16_t hl = (uint16_t)((z->h << 8 | z->l) + 1);
			z->h = (uint8_t)(hl >> 8);
			z->l = (uint8_t)hl;
			break;
		}
		case ZK_CPB: zl_cp(z, z->a, z->b); break;
		case ZK_JR: break;   // (the core's jr leaves WZ, its jr cc sets it)
		case ZK_JRZ: case ZK_JRNZ: z->mem_ptr = l->L; break;
		}
		stepped = 1;
#ifdef LEL_PCSTAT
		s_zl_steps[cpu]++;
#endif
		if (++i == l->ni) {
			i = 0;
			turns += from_l;
			from_l = 1;
		}
		z->pc = (uint16_t)(l->L + l->off[i]);
	}
	if (stepped)
		z->int_pending = t.cpu[cpu].irq ? 1 : 0;   // (as z80_run sets it before each instruction)
#ifdef LEL_PCSTAT
	s_zl_runs[cpu]++;
#endif
}
#ifdef LEL_PCSTAT   // (testing: the cycles each CPU spends at each address, written to /tmp/lelpc_<set>.txt at the exit)
static uint64_t s_pcs[2][65536];
#define PCS86_N 4096
static struct { uint32_t pc; uint64_t cyc, n; } s_pcs86[PCS86_N];
static uint64_t s_pcn[2][65536];
static uint32_t s_pcs86_last = ~0u;
static int s_pcs86_ic;
void i186_pcstat(uint32_t pc, int icount);
void i186_pcstat(uint32_t pc, int icount)
{
	if (s_pcs86_last != ~0u) {
		const int d = s_pcs86_ic - (pc == ~0u ? 0 : icount);
		uint32_t h = (s_pcs86_last * 2654435761u) >> 20;
		while (s_pcs86[h].cyc && s_pcs86[h].pc != s_pcs86_last)
			h = (h + 1) & (PCS86_N - 1);
		s_pcs86[h].pc = s_pcs86_last;
		s_pcs86[h].cyc += (uint64_t)(d > 0 ? d : 1);
		s_pcs86[h].n++;
	}
	s_pcs86_last = pc;
	s_pcs86_ic = icount;
}
static void pcstat_dump(void)
{
	char fn[128];
	snprintf(fn, sizeof(fn), "/tmp/lelpc_%s.txt", s_set);
	FILE *f = fopen(fn, "w");
	if (!f)
		return;
	uint64_t tot[3] = { 0, 0, 0 }, nt[3] = { 0, 0, 0 };
	for (int i = 0; i < 2; i++)
		for (int a = 0; a < 65536; a++) {
			tot[i] += s_pcs[i][a];
			nt[i] += s_pcn[i][a];
		}
	for (int a = 0; a < PCS86_N; a++) {
		tot[2] += s_pcs86[a].cyc;
		nt[2] += s_pcs86[a].n;
	}
	fprintf(f, "cycles master %llu slave %llu a86 %llu; instructions %llu %llu %llu\n", (unsigned long long)tot[0],
	        (unsigned long long)tot[1], (unsigned long long)tot[2], (unsigned long long)nt[0], (unsigned long long)nt[1],
	        (unsigned long long)nt[2]);
	fprintf(f, "slices %llu runs %llu %llu %llu fires", (unsigned long long)s_nslice, (unsigned long long)s_nrun[0],
	        (unsigned long long)s_nrun[1], (unsigned long long)s_nrun[2]);
	for (int i = 0; i < T_COUNT + 16; i++)
		if (s_nfire[i])
			fprintf(f, " %d:%llu", i, (unsigned long long)s_nfire[i]);
	fprintf(f, "\n");
	for (int i = 0; i < 2; i++)
		fprintf(f, "zloop %c: runs %llu steps %llu turns %llu\n", i ? 'S' : 'M', (unsigned long long)s_zl_runs[i],
		        (unsigned long long)s_zl_steps[i], (unsigned long long)s_zl_turns[i]);
	memset(s_zl_runs, 0, sizeof(s_zl_runs));
	memset(s_zl_steps, 0, sizeof(s_zl_steps));
	memset(s_zl_turns, 0, sizeof(s_zl_turns));
	s_nslice = s_nrun[0] = s_nrun[1] = s_nrun[2] = 0;
	memset(s_nfire, 0, sizeof(s_nfire));
	{
		extern unsigned long long i186_spinstat[16];
		fprintf(f, "spin");
		for (int i = 0; i < 16; i++)
			fprintf(f, " %d:%llu", i, i186_spinstat[i]);
		fprintf(f, "\n");
		memset(i186_spinstat, 0, sizeof(i186_spinstat));
	}
	fprintf(f, "ay");
	for (int i = 0; i < 16; i++)
		fprintf(f, " %02x", s_ay.regs[i]);
	fprintf(f, "\n");
	for (int i = 0; i < 2; i++)
		for (int a = 0; a < 65536; a++)
			if (s_pcn[i][a] * 200 > nt[i])
				fprintf(f, "%c %04x %6.2f%% cyc %6.2f%%\n", i ? 'S' : 'M', a, 100.0 * s_pcn[i][a] / nt[i],
				        100.0 * s_pcs[i][a] / tot[i]);
	for (int a = 0; a < PCS86_N; a++)
		if (s_pcs86[a].n * 200 > nt[2])
			fprintf(f, "A %04x:%04x %6.2f%% cyc %6.2f%%\n", s_pcs86[a].pc >> 16, s_pcs86[a].pc & 0xffff,
			        100.0 * s_pcs86[a].n / nt[2], 100.0 * s_pcs86[a].cyc / tot[2]);
	fclose(f);
	for (int i = 0; i < 3; i++) {   // (the address spaces as mapped now: the master's, the slave's, the 80186's)
		snprintf(fn, sizeof(fn), "/tmp/lelmem_%s_%c.bin", s_set, "msa"[i]);
		if (!(f = fopen(fn, "wb")))
			continue;
		const uint32_t n = i < 2 ? 0x10000 : 0x100000;
		for (uint32_t a = 0; a < n; a++) {
			uint8_t v;
			if (i == 0)
				v = m_read(NULL, (uint16_t)a);
			else if (i == 1)
				v = s_smap[a >> 8] ? s_smap[a >> 8][a & 0xff] : 0;
			else
				v = s_a.cpu.rpage[a >> 12] ? s_a.cpu.rpage[a >> 12][a & 0xfff] : 0;
			fputc(v, f);
		}
		fclose(f);
	}
	memset(s_pcs, 0, sizeof(s_pcs));
	memset(s_pcn, 0, sizeof(s_pcn));
	memset(s_pcs86, 0, sizeof(s_pcs86));
}
#endif
// one timeslice (MAME device_scheduler::timeslice's loop body) up to target; skip: a CPU left out (the master while
// the others catch up with it)
static int run_cpu(int i, int n)
{
	s_exec = i;
	int ran;
#ifdef LEL_PCSTAT
	s_nrun[i]++;
#endif
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + (unsigned)i);
	if (i < 2) {
		z80 *z = i ? &s_zs : &s_zm;
		s_run_start = z->cyc;
		s_run_end = s_run_start + (unsigned long)n;
		if (s_opt & OPT_ZLOOP) {
#ifdef LEL_ZLCHECK   // (testing: the model's state against the interpreter's at the same cycle)
			const z80 z0 = *z;
			zl_run(z, i, s_run_end);
			if (z->cyc != z0.cyc) {
				const z80 zm = *z;
				*z = z0;
				const int irq = t.cpu[i].irq;
				z80_run(z, zm.cyc, &t.cpu[i].irq, i == 0);
				t.cpu[i].irq = irq;
				if (memcmp(z, &zm, sizeof(zm))) {
					static int nbad;
					if (nbad++ < 20)
						fprintf(stderr, "zl %d L %04x pc %04x->%04x/%04x cyc %lu/%lu a %02x/%02x f %d%d%d%d%d%d%d%d/%d%d%d%d%d%d%d%d bc %02x%02x/%02x%02x r %02x/%02x wz %04x/%04x ip %d/%d\n",
						        i, s_zl[i].L, z0.pc, z->pc, zm.pc, z->cyc, zm.cyc, z->a, zm.a, z->sf, z->zf, z->yf, z->hf, z->xf,
						        z->pf, z->nf, z->cf, zm.sf, zm.zf, zm.yf, zm.hf, zm.xf, zm.pf, zm.nf, zm.cf, z->b, z->c, zm.b,
						        zm.c, z->r, zm.r, z->mem_ptr, zm.mem_ptr, z->int_pending, zm.int_pending);
				}
				z80_break = 0;
			}
#else
			zl_run(z, i, s_run_end);
#endif
		}
#ifdef LEL_PCSTAT
		while ((long)(z->cyc - s_run_end) < 0 && !z80_break) {
			const uint16_t pc = z->pc;
			const unsigned long c0 = z->cyc;
			z80_run(z, z->cyc + 1, &t.cpu[i].irq, i == 0);
			s_pcs[i][pc] += z->cyc - c0;
			s_pcn[i][pc]++;
		}
#else
		if (s_opt & OPT_ZPLAIN)
			z80_run_plain(z, s_run_start + (unsigned long)n, &t.cpu[i].irq, i == 0);
		else
			z80_run(z, s_run_start + (unsigned long)n, &t.cpu[i].irq, i == 0);
#endif
		z80_break = 0;
		ran = (int)(z->cyc - s_run_start);
	} else {
		s_run_n = n;
		ran = i186_execute(&s_a, n);
	}
	rbx_prof_leave(pa);
	s_exec = -1;
	return ran;
}
// u / d rounded down, as rbx_div64 (a multiply by the reciprocal, then corrected: no VFP division on ARM)
static inline int slice_cycles(uint64_t u, uint32_t d, double inv)
{
	if (u >> 52)
		return (int)rbx_div64((int64_t)u, (int64_t)d);
	const double dq = ((double)(uint32_t)(u >> 32) * 4294967296.0 + (double)(uint32_t)u) * inv;
	if (!(dq < 2147483000.0))
		return (int)rbx_div64((int64_t)u, (int64_t)d);
	int64_t q = (int32_t)dq;
	int64_t r = (int64_t)u - q * (int64_t)d;
	while (r < 0) {
		q--;
		r += d;
	}
	while (r >= (int64_t)d) {
		q++;
		r -= d;
	}
	return (int)q;
}
// (s_lpar, OPT_PAREARLY) the master has run its part of a timeslice: the worker's limit moved up to it at once, not
// after the slave's part and the timers. Everything sent before it is queued: the master sends at its own time and
// sends nothing more before it; the only timer that sends (T_DAC) expires at or after the timeslice's end, and the
// events the master's writes synchronize() send nothing. The slave runs meanwhile: the last timeslice of the frame
// no longer all left for the frame's end
static int s_parearly;
static void par_early(int64_t target)
{
	const int64_t lim = t.cpu[0].local < target ? t.cpu[0].local : target;
	__atomic_store_n(&s_par_lim, lim, __ATOMIC_RELEASE);
	rbx_aux2_kick();
}
static void slice(int64_t target, int skip)
{
	static const int64_t aps[3] = { Z80_AS, Z80_AS, A86_AS };
	static const int shift[3] = { Z80_SHIFT, Z80_SHIFT, A86_SHIFT };
	static const uint64_t div[3] = { Z80_DIV, Z80_DIV, A86_DIV };
	static const double inv[3] = { 1.0 / Z80_DIV, 1.0 / Z80_DIV, 1.0 / A86_DIV };
	const int ncpu = s_ncpu;
#ifdef LEL_PCSTAT
	s_nslice++;
#endif
	int order[3], n = 0;
	unsigned sm = 0;
	for (int i = 0; i < ncpu; i++)
		sm |= (unsigned)(t.cpu[i].susp = t.cpu[i].nsusp) << i;
	if (!sm && s_sched) {   // (OPT_SCHED: none suspended, in order; the cycles without a division)
		for (int i = 0; i < ncpu; i++) {
			if (i == skip)
				continue;
			const int64_t delta = target - t.cpu[i].local;
			if (delta < aps[i])
				continue;
			const int ran = run_cpu(i, slice_cycles((uint64_t)delta >> shift[i], (uint32_t)div[i], inv[i]));
			t.cpu[i].local += (int64_t)ran * aps[i];
			if (t.cpu[i].local < target)
				target = t.cpu[i].local > t.base ? t.cpu[i].local : t.base;
			if (i == 0 && s_parearly)
				par_early(target);
		}
		t.base = target;
		return;
	}
	for (int i = 0; i < ncpu; i++)
		if (!t.cpu[i].susp)
			order[n++] = i;
	for (int i = 0; i < ncpu; i++)
		if (t.cpu[i].susp)
			order[n++] = i;
	for (int k = 0; k < n; k++) {
		const int i = order[k];
		if (i == skip)
			continue;
		const int64_t delta = target - t.cpu[i].local;
		if (delta < aps[i])
			continue;
		const int cyc = (int)rbx_div64((int64_t)((uint64_t)delta >> shift[i]), (int64_t)div[i]);
		const int ran = t.cpu[i].susp ? cyc : run_cpu(i, cyc);
		t.cpu[i].local += (int64_t)ran * aps[i];
		if (t.cpu[i].local < target)
			target = t.cpu[i].local > t.base ? t.cpu[i].local : t.base;
		if (i == 0 && s_parearly)
			par_early(target);
	}
	t.base = target;
}
// ---- (s_lpar) the worker's scheduler: the 80186 alone in timeslices up to its own timers, as slice() runs it ----
static void a_fire_due(void)
{
	for (;;) {
		const int h = a_head();
		if (h < 0 || t.tm[h].expire > s_abase)
			break;
		s_ain_cb = 1;
		s_acb_time = t.tm[h].expire;
		t.tm[h].en = 0;
		t.tm[h].expire = NEVER;
		s_alive &= ~(1ull << h);
		s_ahead = s_anext;   // (the rest's head, before all the others)
		s_anext = -2;
		a_fire(h);
		s_ain_cb = 0;
	}
}
static void a_slice(int64_t target)
{
	t.cpu[2].susp = t.cpu[2].nsusp;
	const int64_t delta = target - t.cpu[2].local;
	if (delta >= A86_AS) {
		const int cyc = slice_cycles((uint64_t)delta >> A86_SHIFT, (uint32_t)A86_DIV, 1.0 / A86_DIV);
		int ran = cyc;
		if (!t.cpu[2].susp) {
			s_arun_n = cyc;
			s_aexec = 1;
			ran = i186_execute(&s_a, cyc);
			s_aexec = 0;
		}
		t.cpu[2].local += (int64_t)ran * A86_AS;
		if (t.cpu[2].local < target)
			target = t.cpu[2].local > s_abase ? t.cpu[2].local : s_abase;
	}
	s_abase = target;
}
// up to T: the timers before it fired, the 80186 at T (those at T are left)
// (OPT_PARGRID) the worker's timeslices also end at every 32nd of a frame (the frame's times, from its vblank): the
// worker may then go up to the last of these before the limit instead of only to its last timer before it, which on
// wsf left it a third of a frame behind (its 80186 timers far apart) and that third run after the Z80s' frame. Always
// cut, whatever the limit (also in a catch-up and at the frame's end), so the timeslices do not depend on the threads.
// s_agrid: the next one after s_abase (NEVER without the bit). Off by default: the 80186 is not quite the same cut at
// other times (deterministic, but other results than before it); OPT_PAREARLY gets most of its gain without that
#define PAR_GRID_AS (FRAME_AS / 32)
static int64_t s_agrid = NEVER;
static void agrid_set(void)
{
	if (!(s_opt & OPT_PARGRID)) {
		s_agrid = NEVER;
		return;
	}
	const int64_t x = s_abase;
	const int64_t k = x >= 0 ? rbx_div64(x, PAR_GRID_AS) : -rbx_div64(PAR_GRID_AS - 1 - x, PAR_GRID_AS);   // (floor)
	s_agrid = (k + 1) * PAR_GRID_AS;
}
static void a_advance(int64_t T)
{
	while (s_abase < T) {
		const int h = a_head();
		const int64_t he = h < 0 ? NEVER : t.tm[h].expire;
		if (s_abase >= he) {
			a_fire_due();
			continue;
		}
		int64_t target = s_abase + QUANT_AS;
		if (he < target)
			target = he;
		if (s_agrid < target)
			target = s_agrid;
		if (T < target)
			target = T;
		a_slice(target);
		while (s_abase >= s_agrid)
			s_agrid += PAR_GRID_AS;
	}
}
static void par_do(const par_msg *m)
{
	a_advance(m->time);
	switch (m->kind) {
	case PQ_CMD: set_command(m->v); break;
	case PQ_CTL: a_control_do(m->a, m->b); break;
	case PQ_G1:
		if (m->a != t.g1dac[0] || m->b != t.g1dac[1]) {
			snd_now();
			t.g1dac[0] = m->a;
			t.g1dac[1] = m->b;
			snd_level();
		}
		break;
	case PQ_FRAME: a_fire_due(); break;   // (as execute_timers at the frame's end)
	}
}
// the worker's job: what is queued, then the 80186's timeslices up to its timers before the Z80s' time (the limit read
// before the queue: all sent before it is there). PAR_CLOSED: the queue only (from the frame's end to the next frame's
// start, a reset, a state: the worker framework may run the job once more after a sync, while this thread changes
// the state)
#define PAR_CLOSED INT64_MIN
#ifdef LEL_PARTIME   // (testing: the job's thread CPU time, printed at the exit)
#include <time.h>
static uint64_t s_pt_ns, s_pt_calls, s_pt_frames;
static uint64_t pt_now(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}
static void par_job_(void);
static void par_job(void)
{
	const uint64_t t0 = pt_now();
	par_job_();
	s_pt_ns += pt_now() - t0;
	s_pt_calls++;
}
#define par_job par_job_
#endif
static void par_job(void)
{
	for (;;) {
		const int64_t lim = __atomic_load_n(&s_par_lim, __ATOMIC_ACQUIRE);
		if (s_pq_out != __atomic_load_n(&s_pq_in, __ATOMIC_ACQUIRE)) {
			par_do(&s_pq[s_pq_out & (PQ_N - 1)]);
			__atomic_store_n(&s_pq_out, s_pq_out + 1, __ATOMIC_RELEASE);
			continue;
		}
		if (lim == PAR_CLOSED)
			return;
		const int h = a_head();
		const int64_t he = h < 0 ? NEVER : t.tm[h].expire;
		if (s_abase >= he) {
			a_fire_due();
			continue;
		}
		const int64_t to = s_agrid < he ? s_agrid : he;   // (OPT_PARGRID: or the next grid time)
		if (to >= lim)
			return;
		a_advance(to);
	}
}
#ifdef LEL_PARTIME
#undef par_job
#endif
// the Z80s' side has passed the time: the worker may go up to it. The base, or the master's time when it is behind it
// (a CPU left less than a cycle short of a timeslice's end is not run: it sends from there next time)
static void par_lim(void)
{
	const int64_t lim = t.cpu[0].local < t.base ? t.cpu[0].local : t.base;
	__atomic_store_n(&s_par_lim, lim, __ATOMIC_RELEASE);
	rbx_aux2_kick();
	s_ps_lims++;
}
// the worker idle and kept so (PAR_CLOSED): this thread may change its state
static void par_close(void)
{
	__atomic_store_n(&s_par_lim, PAR_CLOSED, __ATOMIC_RELEASE);
	rbx_aux2_sync();
}
// a frame's start, the worker idle: the AY's samples counted from here, the worker's limit
static void par_frame_start(void)
{
	s_ay_next0 = t.snd_next;
	s_ay_done = 0;
	agrid_set();
	__atomic_store_n(&s_par_lim, t.cpu[0].local < t.base ? t.cpu[0].local : t.base, __ATOMIC_RELEASE);
}
// the worker's side from the state (a reset's end, a state load: at a frame's start, the worker idle). Its events
// moved to its slots (a state saved without s_lpar may have them in the others, and the others' in its); its order
// numbers above all of its timers' (the order between them is all that matters)
static void par_sync_state(void)
{
	for (int i = T_SYNC; i < T_COUNT; i++) {
		if (!t.tm[i].en || t.tm[i].expire == NEVER || par_ev(t.tm[i].ev) == (i >= PAR_SYNC0))
			continue;
		const int lo = par_ev(t.tm[i].ev) ? PAR_SYNC0 : T_SYNC, hi = par_ev(t.tm[i].ev) ? T_COUNT : PAR_SYNC0;
		for (int j = lo; j < hi; j++)
			if (!t.tm[j].en || t.tm[j].expire == NEVER) {
				t.tm[j] = t.tm[i];
				t.tm[i].en = 0;
				t.tm[i].expire = NEVER;
				break;
			}
	}
	s_head = -2;
	live_rebuild();
	s_aseq = 0;
	for (int i = 0; i < T_COUNT; i++)
		if (par_owned(i) && t.tm[i].seq > s_aseq)
			s_aseq = t.tm[i].seq;
	s_abase = t.base;
	s_aexec = s_ain_cb = 0;
	s_mcmd = t.command;
	s_mg1[0] = t.g1dac[0];
	s_mg1[1] = t.g1dac[1];
	par_frame_start();
}
static void lel_catch_up(int64_t T)
{
	while (t.base < T) {
		const int64_t h = head_expire();
		if (t.base >= h) {
			execute_timers();
			continue;
		}
		int64_t target = t.base + QUANT_AS;
		if (h < target)
			target = h;
		if (T < target)
			target = T;
		slice(target, 0);
	}
}

// (s_lpar, profiling log every 300 frames: the worker's lag at the frame's end (the board's ms: average, largest), the
// frame end's wall time for it, the limits posted and the response reads waited for a frame)
static int64_t s_ps_lag, s_ps_lagmax, s_ps_llag;
static uint64_t s_ps_us;
static unsigned s_ps_n;
static void par_stat(int64_t lag, int64_t llag, uint64_t us)
{
	s_ps_lag += lag;
	s_ps_llag += llag;
	if (lag > s_ps_lagmax)
		s_ps_lagmax = lag;
	s_ps_us += us;
	if (++s_ps_n < 300)
		return;
	const double ms = 1000.0 / (double)AS_SEC;
	rbx_log("leland par: worker behind %.2f ms (max %.2f, its limit %.2f) at the frame end, its rest %.2f ms wall; "
	        "limits %.1f, response waits %.2f a frame\n", (double)s_ps_lag * ms / s_ps_n, (double)s_ps_lagmax * ms,
	        (double)s_ps_llag * ms / s_ps_n, (double)s_ps_us / 1000.0 / s_ps_n, (double)s_ps_lims / s_ps_n,
	        (double)s_ps_catch / s_ps_n);
	s_ps_lag = s_ps_lagmax = s_ps_llag = 0;
	s_ps_us = 0;
	s_ps_n = s_ps_lims = s_ps_catch = 0;
}
static void lel_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	s_frame_done = 0;
	while (!s_frame_done) {
		for (;;) {
			const int64_t h = head_expire();
			if (t.base >= h)
				break;
			int64_t target = t.base + QUANT_AS;
			if (h < target)
				target = h;
			slice(target, -1);
		}
		execute_timers();
		if (s_lpar)
			par_lim();
	}
	if (s_lpar) {   // (the worker's frame done: then its state is this thread's until the next par_lim)
		const int64_t llag = t.base - s_par_lim;
		par_close();
		// (profiling log: how far behind the worker was at the frame's end, in the board's time, and the wall time
		// the rest took; with the frame's wait line: the worker's speed against the board's work)
		const int64_t lag = t.base - s_abase;
		const uint64_t c0 = rbx_clock_us();
		par_wait(t.base, PQ_FRAME);
		par_stat(lag, llag, rbx_clock_us() - c0);
		snd_to(t.base);
		if (s_ay_on) {
			ay_par_to(s_mix_n);
			for (int i = 0; i < s_mix_n; i++)
				s_mix[i] = (s_mix[i] + s_aymix[i]) / 2;
		}
		s_abase -= t.vbl_start;
	} else {
		snd_to(t.base);
		ay_flush();
	}
	// the next frame's times from its vblank
	const int64_t r = t.vbl_start;
	t.base -= r;
	t.vbl_start = 0;
	for (int i = 0; i < 3; i++)
		t.cpu[i].local -= r;
	for (int i = 0; i < T_COUNT; i++)
		if (t.tm[i].expire != NEVER)
			t.tm[i].expire -= r;
	for (int k = 0; k < s_npit; k++)
		for (int i = 0; i < 3; i++) {
			s_pit[k].c[i].last_updated -= r;
			if (s_pit[k].c[i].next_update != NEVER)
				s_pit[k].c[i].next_update -= r;
		}
	t.snd_pos -= r;
	t.snd_next -= r;
	t.frame++;
#ifdef LEL_PARTIME
	s_pt_frames++;
#endif
	if (s_ym_on)   // (the YM2151's samples made on the worker, added to the DACs' as rbx_ym_advance would have)
		rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
	if (s_lpar)
		par_frame_start();
}

static void lel_render(void)
{
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
	if (s_ll) {   // (the lines drawn here, on the render thread when there is one)
		for (int y = 0; y < VIS_H; y++) {
			const lline_t *l = &s_snap->ll[y];
			uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
			if (l->valid)
				compose(d, l->fg, y, l->xs, l->ys, l->gfxbank, l->code);
			else
				memset(d, 0, VIS_W * 2);
		}
		return;
	}
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->fb + y * VIS_W, VIS_W * 2);
}

// ---- reset ----
static void cpus(void)
{
	z80_init(&s_zm);
	s_zm.read_byte = m_read;
	s_zm.write_byte = m_write;
	s_zm.port_in = m_in;
	s_zm.port_out = m_out;
	s_zm.read_map = (const uint8_t *const *)s_mmap;
	slave_reset();
	s_zs.cyc = 0;
	i186_init(&s_a);
	s_a.spin.opt = (uint8_t)(((s_opt & OPT_SPINKEY) ? I186_SPIN_KEY : 0) | ((s_opt & OPT_SPINRS) ? I186_SPIN_RESTART : 0) |
	                         ((s_opt & OPT_SPINPAT) ? I186_SPIN_PAT : 0) | ((s_opt & OPT_SPINLOOP) ? I186_SPIN_LOOP : 0) |
	                         ((s_opt & OPT_SPINCALL) ? I186_SPIN_CALL : 0));
	s_a.spin.key = a_status();
	s_a.cpu.ctx = NULL;
	s_a.read16 = a_read16;
	s_a.write16 = a_write16;
	s_a.in16 = a_in16;
	s_a.out16 = a_out16;
	s_a.int_line = a_int_line;
	s_a.timer_set = a_timer_set;
	s_a.timer_enabled = a_timer_enabled;
	s_a.timer_remaining = a_timer_remaining;
	s_a.tmrout = a_tmrout;
	s_a.chip_select = a_chip_select;
}
static void lel_reset(void)
{
	rbx_video_wait_idle();
	if (s_lpar) {   // (the worker idle, its time from 0)
		par_close();
		s_abase = 0;
		s_aseq = 0;
		s_aexec = s_ain_cb = 0;
	}
	s_mkey = s_skey = 0xffffffffu;   // (the maps built again)
	s_mcache_n = s_mcache_next = 0;
	s_scache_n = s_scache_next = 0;
	// (the battery RAM is kept: MAME's nvram)
	uint8_t *batt = malloc(sizeof(t.batt));
	if (batt)
		memcpy(batt, t.batt, sizeof(t.batt));
	memset(s_p, 0, sizeof(*s_p));
	if (batt) {
		memcpy(t.batt, batt, sizeof(t.batt));
		free(batt);
	}
	memset(s_vram, 0, 0x10000);
	memset(s_qram, 0, 0x10000);
	memset(s_fb, 0, sizeof(uint16_t) * VIS_W * VIS_H);
	if (s_ll)
		memset(s_ll, 0, sizeof(lline_t) * VIS_H);
	for (int i = 0; i < 1024; i++)
		pal_set(i);
	for (int i = 0; i < T_COUNT; i++)
		t.tm[i].expire = NEVER;
	s_head = -2;
	live_rebuild();
	cpus();
	if (s_snd != SND_NONE) {
		a_pages();
		i186_reset(&s_a);
	}
	s_exec = -1;
	s_in_cb = 0;
	s_catch = 0;
	// the screen's timers, the video's, the machine's (MAME's order)
	tm_adjust(T_VBLANK, time_until_pos(240), 0);
	tm_adjust(T_SCAN0, time_until_pos(0), 0);
	if (!s_ataxx)
		tm_adjust(T_DAC, time_until_pos(0), 0);
	for (int i = 0; i < s_npit; i++) {
		pit8253_reset(&s_pit[i], 0);
		pit_timers(i);
	}
	tm_adjust(T_MINT, time_until_pos(8), 8);
	t.last_control = 0xf8;
	if (s_snd == SND_WSF)
		t.dacvol[3] = 0xff;
	t.analog_result = 0xff;
	ay_flush();
	if (s_ay_on)
		ay8910_reset(&s_ay);
	if (s_ym_on)
		rbx_ym_reset(0);
	if (!s_ataxx) {
		t.dz_x = t.dz_y = 512;
		t.mbank = 0x2000;   // (init_cerberus; the others' banks are set below)
		sound_port_w(0);
		t.pal_view = 0;
	} else
		update_master_bank();
	update_master_bank();
	t.sbank = 0x2000;
	if (s_srom_size > 0x10000)
		t.sbank = 0x10000;
	maps();
	t.snd_pos = 0;
	t.snd_next = s_sp;
	t.snd_acc = 0;
	snd_level();
	s_mix_n = 0;
	t.last_scan = 0;
	if (s_lpar)
		par_sync_state();
}

// ---- init ----
static void rotate_memory(uint8_t *ram, uint32_t size)
{
	uint8_t temp[0x2000];
	if (size <= 0x10000)
		return;
	const int banks = (int)((size - 0x10000) / 0x8000);
	uint32_t start = 0x10000;
	for (int i = 0; i < banks; i++) {
		memmove(temp, ram + start, 0x2000);
		memmove(ram + start, ram + start + 0x2000, 0x6000);
		memmove(ram + start + 0x6000, temp, 0x2000);
		start += 0x8000;
	}
}
static void io_r(int a, int b, int kind, int param_base)
{
	for (int p = a; p <= b; p++) {
		s_rk[p] = (uint8_t)kind;
		s_rp[p] = (uint8_t)(param_base + (p - a));
	}
}
static void io_w(int a, int b, int kind, int param_base)
{
	for (int p = a; p <= b; p++) {
		s_wk[p] = (uint8_t)kind;
		s_wp[p] = (uint8_t)(param_base + (p - a));
	}
}
static void init_master_ports(int mvram_base, int io_base)
{
	io_r(mvram_base, mvram_base + 0x1f, RK_MVRAM, 0);
	io_w(mvram_base, mvram_base + 0x1f, WK_MVRAM, 0);
	io_r(io_base, io_base + 0x1f, RK_INPUT, 0);
	io_w(io_base, io_base + 0x0f, WK_OUTPUT, 0);
}
static void port1(int port, int kind) { io_r(port, port, kind, 0); }
static void portx(int port, int idx, const char *tag)
{
	s_port_x[idx] = rbx_port_find(tag);
	io_r(port, port, RK_PORT, idx);
}

static void lel_exit(void)
{
	rbx_video_wait_idle();
	if (s_lpar) {
		par_close();
#ifdef LEL_PARTIME
		fprintf(stderr, "lel par job: %.3f ms/frame, %.1f calls/frame\n",
		        s_pt_frames ? s_pt_ns / 1e6 / (double)s_pt_frames : 0.0,
		        s_pt_frames ? (double)s_pt_calls / (double)s_pt_frames : 0.0);
		s_pt_ns = s_pt_calls = s_pt_frames = 0;
#endif
		rbx_aux2_set_job(NULL);
	}
	s_lpar = 0;
	s_esync_hi = ~0u;
#ifdef LEL_PCSTAT
	pcstat_dump();
#endif
	if (s_p) {
		eepser_nv_save(&s_eep);
		if (s_batt_path[0])
			rbx_file_put_now(s_batt_path, t.batt, sizeof(t.batt));
	}
	s_batt_path[0] = 0;
	if (s_ym_on)
		rbx_ym_exit(0);
	s_ym_on = 0;
	ay8910_fast_silent = 1;
	free(s_p); s_p = NULL;
	free(s_vram); s_vram = NULL;
	free(s_qram); s_qram = NULL;
	free(s_gfx); s_gfx = NULL;
	free(s_fb); s_fb = NULL;
	free(s_ll); s_ll = NULL;
	free(s_snap); s_snap = NULL;
}

static int lel_init(const rbx_game *g)
{
	char cfg[32], ini[32];
	// (default: all but OPT_PARGRID, which changes the RBX_LEL_PAR results; RBX_LEL_OPT=-1 turns it on too)
	s_opt = getenv("RBX_LEL_OPT") ? (int)strtol(getenv("RBX_LEL_OPT"), NULL, 0) : ~OPT_PARGRID;
	ay8910_fast_silent = (s_opt & OPT_AYSILENT) != 0;
	s_sched = (s_opt & OPT_SCHED) != 0;
	s_head2 = (s_opt & OPT_HEAD2) != 0;
	s_amemo = (s_opt & OPT_AHEAD) != 0;
	const char *c = strchr(g->machine, ':');
	if (!c || (size_t)(c - g->machine) >= sizeof(cfg)) {
		rbx_fail("%s: machine %s", g->set, g->machine);
		return -1;
	}
	memcpy(cfg, g->machine, (size_t)(c - g->machine));
	cfg[c - g->machine] = 0;
	snprintf(ini, sizeof(ini), "%s", c + 1);
	static const char *const cfgs[7] = { "leland", "redline", "quarterb", "lelandi", "ataxx", "wsf", "asylum" };
	s_cfg = -1;
	for (int i = 0; i < 7; i++)
		if (!strcmp(cfg, cfgs[i]))
			s_cfg = i;
	if (s_cfg < 0) {
		rbx_fail("%s: machine %s", g->set, g->machine);
		return -1;
	}
	s_set = g->set;
	s_ataxx = s_cfg >= CFG_ATAXX;
	s_snd = s_cfg == CFG_LELAND ? SND_NONE : s_cfg == CFG_REDLINE ? SND_REDLINE : s_cfg <= CFG_LELANDI ? SND_LELAND :
	        s_cfg == CFG_ATAXX ? SND_ATAXX : SND_WSF;
	s_ndac = s_snd == SND_LELAND ? 6 : s_snd == SND_REDLINE ? 8 : s_snd == SND_NONE ? 0 : 4;
	s_sl = s_cfg <= CFG_QUARTERB ? SL_SMALL : s_cfg == CFG_LELANDI ? SL_LARGE : s_cfg == CFG_ASYLUM ? SL_ASYLUM : SL_ATAXX;
	// (RBX_LEL_PAR=1: the 80186 board in its own time on the rbx_aux2 worker; approximate, off by default)
	{	// (ADR-408: on by default on the Vita, where the board's serial time is over its 15.16 ms frame; RBX_LEL_PAR=0 off.
		// The PC harness keeps the serial path by default: its hashes are MAME's order)
		const char *e = getenv("RBX_LEL_PAR");
#ifdef __vita__
		s_lpar = s_snd != SND_NONE && (!e || atoi(e) > 0);
#else
		s_lpar = s_snd != SND_NONE && e && atoi(e) > 0;
#endif
	}
	s_ncpu = s_snd != SND_NONE && !s_lpar ? 3 : 2;
	s_parearly = s_lpar && (s_opt & OPT_PAREARLY);
	s_esync_hi = s_lpar ? (1u << (PAR_SYNC0 - 32)) - 1u : ~0u;
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_vram = calloc(1, 0x10000)) || !(s_qram = calloc(1, 0x10000)) ||
	    !(s_fb = calloc(VIS_W * VIS_H, sizeof(uint16_t))) || !(s_snap = calloc(1, sizeof(*s_snap)))) {
		rbx_fail("%s: out of memory", g->set);
		lel_exit();
		return -1;
	}
	if ((s_opt & OPT_LINEREC) && !(s_ll = calloc(VIS_H, sizeof(lline_t)))) {
		rbx_fail("%s: out of memory", g->set);
		lel_exit();
		return -1;
	}
	uint32_t gs;
	s_mrom = rbx_region("master", &s_mrom_size);
	s_srom = rbx_region("slave", &s_srom_size);
	const uint8_t *gfx = rbx_region("bg_gfx", &gs);
	s_eeprom_rgn = rbx_region_opt("eeprom", &s_eeprom_size);
	if (!s_mrom || !s_srom || !gfx) {
		rbx_fail("%s: ROM regions missing", g->set);
		lel_exit();
		return -1;
	}
	s_prom = NULL;
	s_xrom = s_ext = s_arom = NULL;
	s_prom_size = s_xrom_size = s_ext_size = s_arom_size = 0;
	if (!s_ataxx && !(s_prom = rbx_region("bg_prom", &s_prom_size))) {
		lel_exit();
		return -1;
	}
	if (s_snd != SND_NONE && !(s_arom = rbx_region("custom:audiocpu", &s_arom_size))) {
		lel_exit();
		return -1;
	}
	if (s_ataxx)
		s_xrom = rbx_region_opt("xrom", &s_xrom_size);
	if (s_snd == SND_WSF)
		s_ext = rbx_region_opt("custom:ext", &s_ext_size);
	for (int i = 0; i < 256; i++)
		s_fg2[i] = (uint32_t)(i >> 4) << 6 | (uint32_t)(i & 15) << 22;
	// tiles: leland 3 planes (the first region third the high bit), ataxx 6 (the last sixth the high bit)
	const int planes = s_ataxx ? 6 : 3;
	const uint32_t part = gs / (uint32_t)planes;
	s_ntiles = part / 8;
	if (!s_ntiles || !(s_gfx = malloc((size_t)s_ntiles * 64))) {
		rbx_fail("%s: out of memory", g->set);
		lel_exit();
		return -1;
	}
	for (uint32_t n = 0; n < s_ntiles; n++)
		for (int y = 0; y < 8; y++)
			for (int pl = 0; pl < planes; pl++) {
				const uint8_t b = gfx[part * (uint32_t)pl + n * 8 + (uint32_t)y];
				const int bit = s_ataxx ? pl : planes - 1 - pl;
				for (int x = 0; x < 8; x++) {
					uint8_t *d = &s_gfx[n * 64 + (uint32_t)(y * 8 + x)];
					if (!pl)
						*d = 0;
					*d |= (uint8_t)(((b >> (7 - x)) & 1) << bit);
				}
			}
	// the game's init: banks, I/O handlers, memory rotation
	memset(s_rk, 0, sizeof(s_rk));
	memset(s_wk, 0, sizeof(s_wk));
	memset(s_rp, 0, sizeof(s_rp));
	memset(s_wp, 0, sizeof(s_wp));
	for (int i = 0; i < 8; i++)
		s_port_x[i] = -1;
	s_init_alley = 0;
	if (!s_ataxx) {
		if (s_cfg == CFG_LELAND) {
			io_w(0xf0, 0xf0, WK_ALT, 0);
		} else {
			io_w(0xf0, 0xf0, WK_ALTCTL, 0);
			port1(0xf2, RK_RESP);
			io_w(0xf2, 0xf2, WK_CMDLO, 0);
			io_w(0xf4, 0xf4, WK_CMDHI, 0);
		}
		io_r(0xfd, 0xff, RK_AKEY, 0);
		io_w(0xfd, 0xff, WK_AKEY, 0);
		int rot_m = 0, rot_s = 0;
		if (!strcmp(ini, "cerberus")) {
			s_bk = BK_CERB;
			init_master_ports(0x40, 0x80);
			port1(0x80, RK_CDIAL1);
			port1(0x90, RK_CDIAL2);
		} else if (!strcmp(ini, "mayhem") || !strcmp(ini, "upyoural") || !strcmp(ini, "alleymas")) {
			s_bk = BK_MAYHEM;
			init_master_ports(0x00, 0xc0);
			s_init_alley = !strcmp(ini, "alleymas");
		} else if (!strcmp(ini, "powrplay") || !strcmp(ini, "wseries")) {
			s_bk = BK_MAYHEM;
			init_master_ports(0x40, 0x80);
		} else if (!strcmp(ini, "dangerz")) {
			s_bk = BK_DANGERZ;
			init_master_ports(0x40, 0x80);
			port1(0xf4, RK_DZU);
			port1(0xf8, RK_DZY);
			port1(0xfc, RK_DZX);
		} else if (!strcmp(ini, "basebal2")) {
			s_bk = BK_BASEBAL2;
			init_master_ports(0x00, 0xc0);
		} else if (!strcmp(ini, "dblplay")) {
			s_bk = BK_BASEBAL2;
			init_master_ports(0x80, 0x40);
		} else if (!strcmp(ini, "strkzone")) {
			s_bk = BK_BASEBAL2;
			init_master_ports(0x00, 0x40);
		} else if (!strcmp(ini, "redlin2p")) {
			s_bk = BK_REDLINE;
			rot_m = 1;
			init_master_ports(0x00, 0xc0);
			port1(0xc0, RK_PED1);
			port1(0xd0, RK_PED2);
			port1(0xf8, RK_RWH2);
			port1(0xfb, RK_RWH1);
		} else if (!strcmp(ini, "quarterb")) {
			s_bk = BK_VIPER;
			rot_m = 1;
			init_master_ports(0x40, 0x80);
		} else if (!strcmp(ini, "viper")) {
			s_bk = BK_VIPER;
			rot_m = 1;
			rot_s = 2;
			init_master_ports(0x00, 0xc0);
			port1(0xa4, RK_DZU);
			port1(0xb8, RK_DZY);
			port1(0xbc, RK_DZX);
		} else if (!strcmp(ini, "teamqb") || !strcmp(ini, "aafb") || !strcmp(ini, "aafbb") || !strcmp(ini, "aafbd2p")) {
			s_bk = BK_VIPER;
			rot_m = 1;
			rot_s = 2;
			if (!strcmp(ini, "teamqb"))
				init_master_ports(0x40, 0x80);
			else if (!strcmp(ini, "aafb"))
				init_master_ports(0x00, 0xc0);
			else if (!strcmp(ini, "aafbb"))
				init_master_ports(0x80, 0x40);
			else
				init_master_ports(0x00, 0x40);
			portx(0x7c, 0, "IN4");
			portx(0x7f, 1, "IN5");
		} else if (!strcmp(ini, "offroad") || !strcmp(ini, "offroadt")) {
			s_bk = BK_OFFROAD;
			rot_m = 1;
			rot_s = 2;
			if (!strcmp(ini, "offroad")) {
				init_master_ports(0x00, 0xc0);
				init_master_ports(0x40, 0x80);
			} else
				init_master_ports(0x80, 0x40);
			port1(0xf8, RK_OWH3);
			port1(0xf9, RK_OWH1);
			port1(0xfb, RK_OWH2);
		} else if (!strcmp(ini, "pigout")) {
			s_bk = BK_OFFROAD;
			rot_m = 1;
			rot_s = 2;
			init_master_ports(0x00, 0x40);
			portx(0x7f, 0, "IN4");
		} else {
			rbx_fail("%s: init %s", g->set, ini);
			lel_exit();
			return -1;
		}
		if (rot_m)
			rotate_memory(s_mrom, s_mrom_size);
		for (int i = 0; i < rot_s; i++)
			rotate_memory(s_srom, s_srom_size);
	} else {
		s_bk = BK_ATAXX;
		rotate_memory(s_mrom, s_mrom_size);
		rotate_memory(s_srom, s_srom_size);
		port1(0x04, RK_RESP);
		io_w(0x05, 0x05, WK_CMDHI, 0);
		io_w(0x06, 0x06, WK_CMDLO, 0);
		io_w(0x0c, 0x0c, WK_AXCTL, 0);
		port1(0x20, RK_EEP);
		io_w(0x20, 0x20, WK_EEP, 0);
		for (int p = 0; p < 0x20; p++) {
			s_rk[0xd0 + p] = RK_MVRAM;
			s_rp[0xd0 + p] = (uint8_t)ataxx_vport(p);
			s_wk[0xd0 + p] = WK_MVRAM;
			s_wp[0xd0 + p] = (uint8_t)ataxx_vport(p);
		}
		io_r(0xf0, 0xff, RK_AXIN, 0);
		io_w(0xf0, 0xff, WK_AXOUT, 0);
		if (!strcmp(ini, "ataxx"))
			io_r(0x00, 0x03, RK_TRACK, 0);
		else if (!strcmp(ini, "wsf")) {
			portx(0x0d, 0, "P1_P2");
			portx(0x0e, 1, "P3_P4");
			portx(0x0f, 2, "BUTTONS");
		} else if (!strcmp(ini, "indyheat")) {
			io_r(0x00, 0x02, RK_TRACK, 0);
			io_r(0x08, 0x0b, RK_INDY, 0);
			portx(0x0d, 0, "P1");
			portx(0x0e, 1, "P2");
			portx(0x0f, 2, "P3");
			io_w(0x08, 0x0b, WK_INDY, 0);
		} else if (!strcmp(ini, "brutforc") || !strcmp(ini, "asylum")) {
			portx(0x0d, 0, "P2");
			portx(0x0e, 1, "P1");
			portx(0x0f, 2, "P3");
		} else {
			rbx_fail("%s: init %s", g->set, ini);
			lel_exit();
			return -1;
		}
	}
	if (s_init_alley) {   // (the length of the instruction at 0x1827 that clears 0xe0ca)
		const uint8_t op = s_mrom[0x1827];
		s_alley_len = op == 0x32 ? 3 : (op == 0xdd || op == 0xfd || op == 0xed) ? 4 : op == 0x36 ? 2 : 1;
	}
	static const char *const in_n[6] = { "IN0", "IN1", "IN2", "IN3", "IN4", "IN5" };
	static const char *const an_n[6] = { "AN0", "AN1", "AN2", "AN3", "AN4", "AN5" };
	for (int i = 0; i < 6; i++) {
		s_port_in[i] = rbx_port_find(in_n[i]);
		s_port_an[i] = rbx_port_find(an_n[i]);
	}
	// sound
	s_ay_on = !s_ataxx;
	s_ym_on = 0;
	s_npit = s_snd == SND_NONE ? 0 : s_snd == SND_REDLINE ? 3 : s_snd == SND_LELAND ? 2 : 1;
	for (int i = 0; i < s_npit; i++) {
		const int64_t per = s_snd == SND_REDLINE ? AS_SEC / 7000000 : AS_SEC / 4000000;
		pit8253_init(&s_pit[i], per, per, per);
		s_pit[i].out = pit_out;
		s_pit[i].ctx = (void *)(intptr_t)i;
	}
	uint32_t rate;
	if (s_ay_on) {
		ay8910_init(&s_ay, AY8910_TYPE_AY8910, 10000000 / 6, AY8910_SINGLE_OUTPUT, 64, 4, 0);   // (0.25)
		ay8910_set_res_loads(&s_ay, 1000, 0, 0);
		s_ay.port_a_read = ay_port_r;
		s_ay.port_a_write = ay_port_w;
		s_ay_clk = 32;
		rate = ay8910_rate(&s_ay);
		s_sp = (AS_SEC / (10000000 / 6)) * 32;
	} else if (s_snd == SND_WSF) {
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM2151;
		yc.clock = 4000000;
		yc.gain[0] = yc.gain[1] = 102;   // (0.40)
		if (rbx_ym_init(0, &yc)) {
			lel_exit();
			return -1;
		}
		s_ym_on = 1;
		rbx_ym_set_async(0, 1);
		rate = 62500;
		s_sp = AS_SEC / 62500;
	} else {
		rate = 62500;
		s_sp = AS_SEC / 62500;
	}
	eepser_init(&s_eep, EEPSER_93CXX, s_ataxx ? 128 : 64, 16, 7159090);
	if (s_ataxx) {
		s_eep.cmd_address_bits = 8;
		s_eep.streaming = 1;
	}
	if (s_eeprom_rgn)
		eepser_default(&s_eep, s_eeprom_rgn, s_eeprom_size);
	eepser_nv_load(&s_eep, g->set);
	static const char *const prof_names[5] = { "lel master", "lel slave", "lel 80186", "lel draw", "lel sound" };
	rbx_prof_name(RBX_PA_DRV, prof_names, 5);
	if (rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 1024)) {
		lel_exit();
		return -1;
	}
	lel_reset();
	if (s_lpar) {   // (on the Vita: CPU3, a core of its own; below the render thread on CPU2 the board fell behind, ADR-408)
		rbx_aux2_set_job(par_job);
		rbx_aux2_set_alone(1);
		// (after a job the worker looks for the next limit this long before it sleeps; RBX_LEL_SPIN=us: the device's A/B)
		const char *sp = getenv("RBX_LEL_SPIN");
		rbx_aux2_set_spin(sp ? atoi(sp) : 300);
	}
	// the battery RAM (MAME's nvram "battery", zeros by default)
	s_batt_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_batt_path, sizeof(s_batt_path), "%s%s.bat", dir, g->set);
			FILE *f = fopen(s_batt_path, "rb");
			if (f) {
				if (fread(t.batt, 1, sizeof(t.batt), f) != sizeof(t.batt))
					memset(t.batt, 0, sizeof(t.batt));
				fclose(f);
			}
		}
	}
	return 0;
}

// the AY's port A (sound_port_r / sound_port_w): called by ay8910_write
static uint8_t ay_port_r(void *u) { (void)u; return t.gfx_control; }
static void ay_port_w(void *u, uint8_t data) { (void)u; sound_port_w(data); }

static int lel_state(void *ctx, int load)
{
	ay_flush();   // (none left at a frame's end)
	if (s_lpar)
		par_close();   // (idle at a frame's end)
	s_head = -2;
	z80 zm = s_zm, zs = s_zs;
	int rc = 0;
	rc |= rbx_state_io(ctx, "z80m", &zm, sizeof(zm));
	rc |= rbx_state_io(ctx, "z80s", &zs, sizeof(zs));
	rc |= rbx_state_io(ctx, "lel", s_p, sizeof(*s_p));
	rc |= rbx_state_io(ctx, "vram", s_vram, 0x10000);
	if (s_ataxx)
		rc |= rbx_state_io(ctx, "qram", s_qram, 0x10000);
	if (s_snd != SND_NONE) {
		rc |= rbx_state_io(ctx, "a86", &s_a.cpu, I86_STATE_SIZE);
		rc |= rbx_state_io(ctx, "a186", (uint8_t *)&s_a + I186_PERIPH_OFFSET, I186_PERIPH_SIZE);
		for (int i = 0; i < s_npit; i++) {
			char tag[16];
			snprintf(tag, sizeof(tag), "pit%d", i);
			rc |= rbx_state_io(ctx, tag, s_pit[i].c, sizeof(s_pit[i].c));
		}
	}
	if (s_ay_on)
		rc |= rbx_state_io(ctx, "ay", &s_ay, (uint32_t)AY8910_STATE_END);
	if (s_ym_on)
		rc |= rbx_ym_state(0, ctx, load);
	rc |= eepser_state(&s_eep, ctx, load, "eeprom");
	live_rebuild();
	if (!rc && load) {
		zm.read_byte = m_read; zm.write_byte = m_write; zm.port_in = m_in; zm.port_out = m_out;
		zm.read_map = (const uint8_t *const *)s_mmap; zm.userdata = NULL;
		zs.read_byte = s_read; zs.write_byte = s_write; zs.port_in = s_in; zs.port_out = s_out;
		zs.read_map = (const uint8_t *const *)s_smap; zs.userdata = NULL;
		s_zm = zm;
		s_zs = zs;
		maps();
		if (s_snd != SND_NONE) {
			a_pages();
			i186_spin_reset(&s_a);
			s_a.spin.key = a_status();
		}
		for (int i = 0; i < 1024; i++)
			pal_set(i);
		snd_level();
		if (s_lpar)
			par_sync_state();
	} else if (s_lpar)
		par_frame_start();   // (open again)
	return rc ? -1 : 0;
}
static int lel_save(void *ctx) { return lel_state(ctx, 0); }
static int lel_load(void *ctx) { return lel_state(ctx, 1); }
static int lel_supported(const char *machine)
{
	static const char *const cfgs[7] = { "leland:", "redline:", "quarterb:", "lelandi:", "ataxx:", "wsf:", "asylum:" };
	for (int i = 0; i < 7; i++)
		if (!strncmp(machine, cfgs[i], strlen(cfgs[i])))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_leland = { "Cinematronics / Leland", lel_init, lel_exit, lel_reset, lel_frame, lel_save,
                                    lel_load, lel_supported, lel_render, NULL };
