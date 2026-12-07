/*  Incredible Technologies / Strata 32-bit blitter system (Time Killers, BloodStorm, Hard Yardage, Pairs, Hot Memory,
    World Class Bowling, Street Fighter: The Movie, Shuffleshot, Golden Tee 3D / '97 / '98 / '99 / 2K / Classic, Must
    Shoot TV, Power Up Baseball). Ported from MAME 0.289 src/mame/itech/itech32.cpp, itech32_v.cpp, itech32.h
    (BSD-3-Clause, copyright-holders: Aaron Giles, Brian Troha), with the parts of src/devices/machine/6522via.cpp
    (BSD-3-Clause, copyright-holders: Peter Trauner, Mathis Rosenhauer; the timers and the interrupt flags, as in
    itech8.c) and machine/timekpr.cpp (M48T02, BSD-3-Clause, copyright-holders: Aaron Giles; its RAM) the boards use.
    The ES5506 is sound/es5506.c.
    This file is part of ReBOX. GPL-2.0-or-later.

    Main board: a 68000 at 12 MHz (Time Killers, BloodStorm and the other 3-tier boards) or a 68EC020 at 25 MHz (the
    P/N 1064 and 1083 boards), the IT42 blitter drawing from the GROMs into two 16-bit planes of VRAM (raw with scaling
    and skew, RLE, the shift register copy, a CPU transfer), the palette RAM. Interrupts: level 1 at vblank (held until
    acknowledged), 2 when a blit ends, 3 at the programmed scanline. Sound board: a 68B09E at 2 MHz with an ES5506
    (16 MHz), a 6522 VIA (the 3-tier boards) or a 240 Hz FIRQ and a second latch (the 68EC020 boards).
    The blitter is instant (as in MAME); the screen is copied at vblank (MAME updates it there and nowhere else) into
    one of two snapshots the render thread draws from.
    Not done: Driver's Edge (its two TMS320C31s), the M48T02's clock (its RAM only, a fixed date), the tickets and the
    coin counters, the PIC16C54s (MAME does not run them either).
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k_idle.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/es5506.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

// time in ticks of 1200 MHz (the least common multiple of the board's clocks)
#define U_68K 100                     // the 68000 at 12 MHz
#define U_020 48                      // the 68EC020 at 25 MHz
#define U_SND 600                     // the 68B09E at 2 MHz (16 MHz / 8), its VIA at the same clock
#define U_PIX 150                     // the pixel clock, 8 MHz
#define ES_PER_SND 8                  // the ES5506's 16 MHz clocks a sound CPU cycle
#define OUT_PERIOD 512                // the output: 16 MHz / 512 = 31250 Hz (the ES5506's rate with 32 voices)
#define PERIODIC_T 5000000            // the sound board's 240 Hz FIRQ (68EC020 boards)
#define NEVER INT64_MAX
#define VRAM_WIDTH 512
#define MAXW 512                      // (the bitmap: the visible area the registers can give, clamped)
#define MAXH 320
#define CHUNK 64                      // (the sound CPU's run stops this often to see the events it scheduled itself)

enum { M_TIMEKILL, M_BLOODSTM, M_SFTM, M_TOURNY, M_PUBBALL, M_SHOOTTV };
static const char *const s_mnames[] = { "timekill", "bloodstm", "sftm", "tourny", "pubball", "shoottv" };
#define N_MACHINES 6

enum { I_NONE, I_TIMEKILL, I_HARDYARD, I_BLOODSTM, I_WCBOWL, I_WCBOWLJ, I_WCBOWLN, I_SHUFSHOT, I_WCBOWLT, I_SFTM,
       I_SFTM110, I_AAMA, I_AAMAT, I_GT3D, I_GT3DL, I_S_VER, I_GT2KP, I_GTCLASSCP, I_PUBBALL, I_COUNT };
static const char *const s_inames[I_COUNT] = { "", "timekill", "hardyard", "bloodstm", "wcbowl", "wcbowlj", "wcbowln",
	"shufshot", "wcbowlt", "sftm", "sftm110", "aama", "aamat", "gt3d", "gt3dl", "s_ver", "gt2kp", "gtclasscp", "pubball" };

// the trackball handlers the inits install
enum { TB_NONE, TB_WCBOWL, TB_WCBOWLJ, TB_4BIT, TB_8BIT, TB_COMBINED, TB_SVER };

static int s_mach, s_init;
static int s_is020;                   // (68EC020 main CPU)
static int s_snd2;                    // (the rev 2 sound board: no VIA, a second latch, the 240 Hz FIRQ)
static int s_planes, s_vram_height, s_tb, s_color_swap, s_pens;
static uint32_t s_prot_addr, s_prot_fixed;   // (itech020_prot_result_r's RAM address; gt2kp / gtclasscp's value)
static uint32_t s_vram_mask, s_vram_ymask;
static uint8_t *s_rom, *s_srom, *s_grom;
static uint32_t s_rom_size, s_srom_size, s_grom_size;
static const uint8_t *s_es_rom[4];
static uint32_t s_es_size[4];
static int s_p[5], s_dips, s_extra, s_system, s_trackx[2], s_tracky[2], s_gunx[2], s_guny[2];
static uint32_t s_vbl_mask, s_spec_mask;   // (the DIPS port's custom bits: the vblank line, special_port_r)
static char s_nv_path[512];

// the 6522 VIA (the parts the sound board uses; itech8.c's)
typedef struct {
	uint8_t out_a, ddr_a, out_b, ddr_b, in_a, in_b, pcr, acr, ier, ifr;
	uint8_t t1ll, t1lh, t2ll, t2lh, t2cl, t2ch, t1_active, t2_active, t1_pb7, sr;
	int64_t t1_end, t2_end, time1, time2;   // (sound CPU cycles)
} via_t;

typedef struct { int min_x, max_x, min_y, max_y; } rect_t;

static struct i32_state {
	uint16_t video[256];              // (m_video: the blitter's and the screen's registers)
	int64_t now, frame_start, main_cycles;
	int line;                         // (the line about to run)
	int ht, vt, vis_w, vis_h;         // (the screen as the registers configure it)
	uint8_t vint, xint, qint, vblank, scan_armed;
	uint8_t special_result, sound_return;
	int32_t effx[2], effy[2];
	uint8_t lastresult[2];
	int64_t lasttime[2];
	uint16_t xfer_xcount, xfer_ycount, xfer_xcur, xfer_ycur;
	rect_t clip, sclip, clip_save;
	uint32_t grom_bank;
	uint16_t color_latch[2];
	uint8_t enable_latch[2];
	float intensity;                  // (Time Killers: the pens' contrast)
	uint32_t pal_serial;              // (bumped by each palette write)
	// sound board
	uint8_t latch[2], latch_pending[2], snd_bank, firq_periodic, via_irq;
	int nq;
	int64_t q_t[32];
	uint8_t q_v[32], q_w[32];
	int64_t periodic_t;
	via_t via;
	int64_t es_clk, es_next, out_next;   // (ES5506 clocks: done, its next sample's, the next output sample's)
	int32_t es_l, es_r;
	uint8_t snd_ram[0x2000];
	uint8_t state_end;
} *b;

static uint8_t *s_ram;                // the main RAM (68000: nvram16 at 0; 68EC020: main_ram32 at 0), host words
static uint32_t s_ram_size;
static uint8_t *s_nvram32;            // (68EC020: 0x20000 at 0x600000, host words)
static uint8_t *s_palram;             // host words
static uint32_t s_palram_size;
static uint32_t *s_pal;               // (the pens, 0x00RRGGBB)
static uint8_t s_tk[0x800];           // (the M48T02's RAM: tournament sets)
static uint16_t *s_vram_alloc, *s_plane[2];
static uint32_t s_vram_words;
static const uint8_t s_zero_page[256];

typedef struct {
	int w, h, planes;
	uint32_t pal_serial;
	float intensity;
	uint16_t p[2][MAXH][MAXW];
	uint32_t pal[32768];
} snap_t;
static snap_t *s_snaps;               // [2]
static int s_snap_w;
static const snap_t *s_snap_r;
static uint32_t s_render_serial;      // (the palette the render last copied; 0 = none)
static float s_render_intensity;

static m6809_t s_snd;
static es5506_t s_es;
static m68k_idle_t *s_idle;           // (the main CPU's idle rounds skipped: m68k_idle; RBX_I32_NOIDLE=1 off)
static int s_m68k_running;
static int64_t s_snd_stop;
static int s_snd_brk;
// the sound board as the worker's job (rbx_aux; RBX_I32_NOSNDTHREAD=1 off): each line's end queues the sound board's
// run to its target (snd_run_to, as the serial order did there); the worker runs them behind the main CPU, which
// waits for them all (snd_sync) before it touches the sound side (the latch, its pending flag) and at the frame's end
// (the frame's sound). The same order of everything the two sides see as the serial one. No profile marks there then
#define SND_RING 1024
static int s_snd_thread;
static int64_t s_snd_ring[SND_RING];
static unsigned s_snd_head, s_snd_tail;   // (the main CPU's and the job's)
static unsigned long s_n_dips, s_n_sndw;   // (RBX_I32_IDLESTAT: the syncs)
static inline unsigned snd_prof_enter(unsigned id) { return s_snd_thread ? 0 : rbx_prof_enter(id); }
static inline void snd_prof_leave(unsigned pa)
{
	if (!s_snd_thread)
		rbx_prof_leave(pa);
}
static inline void snd_sync(void)
{
	if (s_snd_thread)
		rbx_aux_sync();
}

static void update_irqs(void);

// ---- time ----
static inline int64_t main_unit(void) { return s_is020 ? U_020 : U_68K; }
static inline int64_t main_cycles(void) { return b->main_cycles + (s_m68k_running ? m68k_cycles_run() : 0); }
static inline int64_t main_time(void) { return main_cycles() * main_unit(); }
static inline int64_t line_ticks(void) { return (int64_t)b->ht * U_PIX; }
// x / d for a constant d < 2^16 (the Cortex-A9 has no divider: a 64-bit division is a slow library call; four 32-bit
// ones by a constant are multiplications)
static inline __attribute__((always_inline)) uint64_t udiv_k(uint64_t x, uint32_t d)
{
	uint32_t r = 0;
	uint64_t q = 0;
	for (int s = 48; s >= 0; s -= 16) {
		const uint32_t cur = r << 16 | ((uint32_t)(x >> s) & 0xffff);
		q = q << 16 | cur / d;
		r = cur % d;
	}
	return q;
}
// ceil(t / d) of a time t >= 0 (the units above)
static inline int64_t snd_ceil(int64_t t) { return (int64_t)udiv_k((uint64_t)t + U_SND - 1, U_SND); }
static inline int64_t main_ceil(int64_t t)
{
	return s_is020 ? (int64_t)udiv_k((uint64_t)t + U_020 - 1, U_020) : (int64_t)udiv_k((uint64_t)t + U_68K - 1, U_68K);
}

// ---- palette ----
static void pal_update(uint32_t entry)
{
	const uint16_t *w = (const uint16_t *)s_palram + entry * 2;
	uint32_t r, g, bl;
	if (s_mach == M_TIMEKILL) {   // GRBx_888, big-endian words
		const uint32_t e = (uint32_t)w[0] << 16 | w[1];
		g = e >> 24; r = (e >> 16) & 0xff; bl = (e >> 8) & 0xff;
	} else if (s_mach == M_BLOODSTM) {   // xBGR_888, little-endian words
		const uint32_t e = (uint32_t)w[0] | (uint32_t)w[1] << 16;
		r = e & 0xff; g = (e >> 8) & 0xff; bl = (e >> 16) & 0xff;
	} else {   // xRGB_888
		const uint32_t e = (uint32_t)w[0] << 16 | w[1];
		r = (e >> 16) & 0xff; g = (e >> 8) & 0xff; bl = e & 0xff;
	}
	s_pal[entry] = r << 16 | g << 8 | bl;
	b->pal_serial++;
}
static void pal_write16(uint32_t offset, uint16_t data, uint16_t mask)   // (offset in words)
{
	if (offset * 2 >= s_palram_size)
		return;
	if (s_mach == M_BLOODSTM && !(mask & 0x00ff) && (offset & 1)) {   // bloodstm_paletteram_w
		data >>= 8;
		mask >>= 8;
	}
	uint16_t *w = (uint16_t *)s_palram + offset;
	*w = (uint16_t)((*w & ~mask) | (data & mask));
	pal_update(offset >> 1);
}

// ---- interrupts ----
static void update_irqs(void)
{
	const int scan = (b->video[1] & b->video[5] & 0x0004) != 0;   // VIDEO_INTSTATE & VIDEO_INTENABLE
	const int blit = (b->video[1] & b->video[5] & 0x0040) != 0;
	b->xint = (uint8_t)blit;
	b->qint = (uint8_t)scan;
	m68k_bus_set_line(1, s_mach != M_SHOOTTV && b->vint);
	m68k_bus_set_line(2, b->xint);
	m68k_bus_set_line(3, b->qint);
}

// ---- the blitter (itech32_v.cpp) ----
#define V(o) b->video[(o) / 2]
#define VIDEO_TRANSFER_FLAGS V(0x06)
#define VIDEO_COMMAND V(0x08)
#define VIDEO_TRANSFER_HEIGHT V(0x0c)
#define VIDEO_TRANSFER_WIDTH V(0x0e)
#define VIDEO_TRANSFER_ADDRLO V(0x10)
#define VIDEO_TRANSFER_X V(0x12)
#define VIDEO_TRANSFER_Y V(0x14)
#define VIDEO_SRC_YSTEP V(0x16)
#define VIDEO_SRC_XSTEP V(0x18)
#define VIDEO_DST_XSTEP V(0x1a)
#define VIDEO_DST_YSTEP V(0x1c)
#define VIDEO_YSTEP_PER_X V(0x1e)
#define VIDEO_XSTEP_PER_Y V(0x20)
#define VIDEO_TRANSFER_ADDRHI V(0x2e)
#define XF_TRANSPARENT 0x0001
#define XF_XFLIP 0x0002
#define XF_YFLIP 0x0004
#define XF_DSTXSCALE 0x0008
#define XF_DYDXSIGN 0x0010
#define XF_DXDYSIGN 0x0020
#define XF_CLIP 0x0400
#define XF_WIDTHPIX 0x8000
#define ADJUSTED_HEIGHT(x) ((((x) >> 1) & 0x100) | ((x) & 0xff))

static inline uint32_t safe_addr(int x, int y)
{
	return ((uint32_t)y & s_vram_ymask) * 512u + ((uint32_t)x & (VRAM_WIDTH - 1));
}

// a blit's copy of what drawing reads (ADR-400): the blits are drawn from it, on the second worker (in order, the
// emulation thread waiting for them before it reads or writes VRAM itself: blit_sync) or right away. The drawing
// functions below see it as b (#define b bl)
typedef struct {
	uint16_t video[0x20];             // (the registers 0x00..0x3e)
	rect_t clip, sclip, clip_save;
	uint32_t grom_bank;
	uint16_t color_latch[2];
	uint8_t enable_latch[2];
} blit_t;
static blit_t *bl;                    // (the blit being drawn: one thread draws at a time)
#define b bl
static void disable_clipping(void)
{
	b->clip_save = b->clip;
	b->clip.min_x = 0; b->clip.max_x = 0xfff; b->clip.min_y = 0; b->clip.max_y = 0xfff;
	b->sclip.min_x = 0; b->sclip.max_x = 0xfff << 8; b->sclip.min_y = 0; b->sclip.max_y = 0xfff << 8;
}
static void enable_clipping(void)
{
	b->clip = b->clip_save;
	b->sclip.min_x = b->clip.min_x << 8;
	b->sclip.max_x = b->clip.max_x << 8;
	b->sclip.min_y = b->clip.min_y << 8;
	b->sclip.max_y = b->clip.max_y << 8;
}
static inline uint32_t grom_base(void)
{
	return b->grom_bank | ((uint32_t)(VIDEO_TRANSFER_ADDRHI & 0xff) << 16) | VIDEO_TRANSFER_ADDRLO;
}

// draw_raw / draw_raw_widthpix (widthpix: the width counts destination pixels). The GROM offset of a row is reduced
// once (MAME: % grom_length a pixel); a row's pixels then wrap at most once
static void draw_raw(uint16_t *base, uint16_t color, int widthpix)
{
	const uint8_t *src = s_grom;
	const uint32_t len = s_grom_size;
	const uint32_t gb = grom_base();
	const int flags = VIDEO_TRANSFER_FLAGS;
	const int transparent = (flags & XF_TRANSPARENT) ? 0xff : -1;
	const int width = VIDEO_TRANSFER_WIDTH << 8;
	const int height = ADJUSTED_HEIGHT(VIDEO_TRANSFER_HEIGHT) << 8;
	const int xsrcstep = VIDEO_SRC_XSTEP, ysrcstep = VIDEO_SRC_YSTEP;
	int sy = (VIDEO_TRANSFER_Y & 0xfff) << 8;
	int startx = (VIDEO_TRANSFER_X & 0xfff) << 8;
	int xdststep = 0x100, ydststep = VIDEO_DST_YSTEP;
	const int ystep_per_x = VIDEO_YSTEP_PER_X, xstep_per_y = VIDEO_XSTEP_PER_Y;
	if (ysrcstep <= 0 && height > 0)   // (MAME would not come back)
		return;
	if (!(flags & XF_CLIP))
		disable_clipping();
	if (flags & XF_DSTXSCALE)
		xdststep = VIDEO_DST_XSTEP;
	if (flags & XF_XFLIP)
		xdststep = -xdststep;
	if (flags & XF_YFLIP)
		ydststep = -ydststep;
	const rect_t c = b->sclip;
	for (int y = 0; y < height; y += ysrcstep, sy += ydststep) {
		const uint32_t row_base = (uint32_t)(y >> 8) * (uint32_t)(width >> 8);
		const uint64_t ro = (uint64_t)gb + row_base;
		const uint32_t rb = ro < len ? (uint32_t)ro : ro < 2ull * len ? (uint32_t)(ro - len) : (uint32_t)(ro % len);
		const uint8_t *row = src + rb;
		const uint32_t room = len - rb;   // (pixels before the wrap)
#define RAWPIX(xs) ((uint32_t)(xs) < room ? row[(xs)] : src[(uint32_t)(xs) - room])
		int x = 0, px = 0, sx;
		if (xsrcstep == 0 && xdststep == 0 && !widthpix)
			goto skew;
		if (ystep_per_x == 0) {
			if (sy >= c.min_y && sy < c.max_y) {
				uint32_t dstoffs;
				sx = startx;
				if (xdststep > 0) {
					if (widthpix) {
						for (; px < width && sx < c.min_x; x += xsrcstep, px += 0x100, sx += xdststep) ;
					} else {
						for (; x < width && sx < c.min_x; x += xsrcstep, sx += xdststep) ;
					}
					dstoffs = safe_addr(sx >> 8, sy >> 8) - (uint32_t)(sx >> 8);
					if (widthpix) {
						for (; px < width && sx < c.max_x; x += xsrcstep, px += 0x100, sx += xdststep) {
							const int pixel = RAWPIX(x >> 8);
							if (pixel != transparent)
								base[(dstoffs + (uint32_t)(sx >> 8)) & s_vram_mask] = (uint16_t)(pixel | color);
						}
					} else {
						for (; x < width && sx < c.max_x; x += xsrcstep, sx += xdststep) {
							const int pixel = RAWPIX(x >> 8);
							if (pixel != transparent)
								base[(dstoffs + (uint32_t)(sx >> 8)) & s_vram_mask] = (uint16_t)(pixel | color);
						}
					}
				} else {
					if (widthpix) {
						for (; px < width && sx >= c.max_x; x += xsrcstep, px += 0x100, sx += xdststep) ;
					} else {
						for (; x < width && sx >= c.max_x; x += xsrcstep, sx += xdststep) ;
					}
					dstoffs = safe_addr(sx >> 8, sy >> 8) - (uint32_t)(sx >> 8);
					if (widthpix) {
						for (; px < width && sx >= c.min_x; x += xsrcstep, px += 0x100, sx += xdststep) {
							const int pixel = RAWPIX(x >> 8);
							if (pixel != transparent)
								base[(dstoffs + (uint32_t)(sx >> 8)) & s_vram_mask] = (uint16_t)(pixel | color);
						}
					} else {
						for (; x < width && sx >= c.min_x; x += xsrcstep, sx += xdststep) {
							const int pixel = RAWPIX(x >> 8);
							if (pixel != transparent)
								base[(dstoffs + (uint32_t)(sx >> 8)) & s_vram_mask] = (uint16_t)(pixel | color);
						}
					}
				}
			}
		} else {
			const int ystep = (flags & XF_DYDXSIGN) ? -ystep_per_x : ystep_per_x;
			int ty = sy;
			sx = startx;
			if (widthpix) {
				for (; px < width && sx < c.max_x; x += xsrcstep, px += 0x100, sx += xdststep, ty += ystep)
					if (sx >= c.min_x && sx <= c.max_x && ty >= c.min_y && ty <= c.max_y) {
						const int pixel = RAWPIX(x >> 8);
						if (pixel != transparent)
							base[safe_addr(sx >> 8, ty >> 8)] = (uint16_t)(pixel | color);
					}
			} else {
				for (; x < width && sx < c.max_x; x += xsrcstep, sx += xdststep, ty += ystep)
					if (sx >= c.min_x && sx <= c.max_x && ty >= c.min_y && ty <= c.max_y) {
						const int pixel = RAWPIX(x >> 8);
						if (pixel != transparent)
							base[safe_addr(sx >> 8, ty >> 8)] = (uint16_t)(pixel | color);
					}
			}
		}
#undef RAWPIX
	skew:
		if (flags & XF_DXDYSIGN)
			startx += xstep_per_y;
		else
			startx -= xstep_per_y;
	}
	if (!(flags & XF_CLIP))
		enable_clipping();
}

// the RLE stream: reads past the GROM's end give 0 (MAME's would read past its region)
typedef struct { const uint8_t *p, *end; int count, val; } rle_t;
static inline int rle_byte(rle_t *r) { const int v = r->p < r->end ? *r->p : 0; r->p++; return v; }
// GET_NEXT_RUN: the next run's part up to xleft
static inline int rle_run(rle_t *r, int *xleft)
{
	if (!r->count) {
		r->count = rle_byte(r);
		r->val = (r->count & 0x80) ? -1 : rle_byte(r);
		r->count &= 0x7f;
	}
	const int inner = (*xleft > r->count) ? r->count : *xleft;
	r->count -= inner;
	*xleft -= inner;
	return inner;
}
static void rle_skip(rle_t *r, int skip)
{
	for (int xleft = skip; xleft > 0;) {
		const int inner = rle_run(r, &xleft);
		if (r->val == -1)
			r->p += inner;
	}
}
static void rle_init(rle_t *r)
{
	r->p = s_grom + grom_base() % s_grom_size;
	r->end = s_grom + s_grom_size;
	r->count = r->val = 0;
}

static void draw_rle_fast(uint16_t *base, uint16_t color, int xflip)
{
	rle_t r;
	rle_init(&r);
	const int transparent = (VIDEO_TRANSFER_FLAGS & XF_TRANSPARENT) ? 0xff : -1;
	int width = VIDEO_TRANSFER_WIDTH;
	const int height = ADJUSTED_HEIGHT(VIDEO_TRANSFER_HEIGHT);
	int sx = VIDEO_TRANSFER_X & 0xfff;
	int sy = (VIDEO_TRANSFER_Y & 0xfff) << 8;
	int ydststep = VIDEO_DST_YSTEP;
	int lclip, rclip;
	if (!xflip) {
		lclip = b->clip.min_x - sx;
		if (lclip < 0) lclip = 0;
		rclip = sx + width - b->clip.max_x;
		if (rclip < 0) rclip = 0;
		width -= lclip + rclip;
		sx += lclip;
	} else {
		lclip = sx - b->clip.max_x;
		if (lclip < 0) lclip = 0;
		rclip = b->clip.min_x - (sx - width);
		if (rclip < 0) rclip = 0;
		width -= lclip + rclip;
		sx -= lclip;
	}
	const int dir = xflip ? -1 : 1;
	if (VIDEO_TRANSFER_FLAGS & XF_YFLIP)
		ydststep = -ydststep;
	for (int y = 0; y < height; y++, sy += ydststep) {
		if (sy < b->sclip.min_y || sy >= b->sclip.max_y) {
			rle_skip(&r, width + lclip + rclip);
			continue;
		}
		uint32_t dstoffs = safe_addr(sx, sy >> 8);
		rle_skip(&r, lclip);
		for (int xleft = width; xleft > 0;) {
			int inner = rle_run(&r, &xleft);
#ifdef I32_BLITSTAT
			{
				extern unsigned long long i32_runs[2][3][2];
				const int lk = inner < 8 ? 0 : inner < 32 ? 1 : 2;
				i32_runs[r.val == -1 ? 0 : r.val == transparent ? 1 : 1][lk][0]++;
				i32_runs[r.val == -1 ? 0 : 1][lk][1] += (unsigned)inner;
			}
#endif
			// a run within the GROM and without the VRAM's wrap: straight through
			const uint32_t d0 = dstoffs & s_vram_mask;
			if (inner > 0 && (dir > 0 ? d0 + (uint32_t)inner <= s_vram_mask + 1 : d0 + 1 >= (uint32_t)inner)) {
				uint16_t *d = base + d0;
				if (r.val == -1) {
					const uint8_t *p = r.p;
					if (r.end - p >= inner) {
						int i = 0;
#ifdef __ARM_NEON
						// 8 pixels at a time: a transparent one keeps the word there (read and written back)
						const uint16x8_t vc = vdupq_n_u16(color);
						const uint8x8_t vt = vdup_n_u8(transparent < 0 ? 0 : 0xff), ff = vdup_n_u8(0xff);
						if (dir > 0)
							for (; i + 8 <= inner; i += 8) {
								const uint8x8_t s = vld1_u8(p + i);
								const uint16x8_t keep = vreinterpretq_u16_s16(vmovl_s8(vreinterpret_s8_u8(vand_u8(vceq_u8(s, ff), vt))));
								vst1q_u16(d + i, vbslq_u16(keep, vld1q_u16(d + i), vorrq_u16(vmovl_u8(s), vc)));
							}
						else
							for (; i + 8 <= inner; i += 8) {
								const uint8x8_t s = vrev64_u8(vld1_u8(p + i));   // (d - i - 7 .. d - i)
								const uint16x8_t keep = vreinterpretq_u16_s16(vmovl_s8(vreinterpret_s8_u8(vand_u8(vceq_u8(s, ff), vt))));
								vst1q_u16(d - i - 7, vbslq_u16(keep, vld1q_u16(d - i - 7), vorrq_u16(vmovl_u8(s), vc)));
							}
#endif
						if (dir > 0) {
							for (; i < inner; i++)
								if (p[i] != transparent)
									d[i] = (uint16_t)(color | p[i]);
						} else {
							for (; i < inner; i++)
								if (p[i] != transparent)
									d[-i] = (uint16_t)(color | p[i]);
						}
						r.p = p + inner;
						dstoffs += (uint32_t)(dir * inner);
						continue;
					}
				} else {
					if (r.val != transparent) {
						const uint16_t v = (uint16_t)(r.val | color);
						r.val |= color;
						if (dir > 0)
							for (int i = 0; i < inner; i++)
								d[i] = v;
						else
							for (int i = 0; i < inner; i++)
								d[-i] = v;
					}
					dstoffs += (uint32_t)(dir * inner);
					continue;
				}
			}
			if (r.val == -1) {
				while (inner--) {
					const int pixel = rle_byte(&r);
					if (pixel != transparent)
						base[dstoffs & s_vram_mask] = (uint16_t)(color | pixel);
					dstoffs += (uint32_t)dir;
				}
			} else if (r.val != transparent) {
				const uint16_t v = (uint16_t)(r.val | color);
				r.val |= color;
				while (inner--) {
					base[dstoffs & s_vram_mask] = v;
					dstoffs += (uint32_t)dir;
				}
			} else
				dstoffs += (uint32_t)(dir * inner);
		}
		rle_skip(&r, rclip);
	}
}

static void draw_rle_slow(uint16_t *base, uint16_t color)
{
	rle_t r;
	rle_init(&r);
	const int flags = VIDEO_TRANSFER_FLAGS;
	const int transparent = (flags & XF_TRANSPARENT) ? 0xff : -1;
	const int width = VIDEO_TRANSFER_WIDTH;
	const int height = ADJUSTED_HEIGHT(VIDEO_TRANSFER_HEIGHT);
	int sy = (VIDEO_TRANSFER_Y & 0xfff) << 8;
	int xdststep = 0x100, ydststep = VIDEO_DST_YSTEP;
	int startx = (VIDEO_TRANSFER_X & 0xfff) << 8;
	if (flags & XF_DSTXSCALE)
		xdststep = VIDEO_DST_XSTEP;
	if (flags & XF_XFLIP)
		xdststep = -xdststep;
	if (flags & XF_YFLIP)
		ydststep = -ydststep;
	const rect_t c = b->sclip;
	for (int y = 0; y < height; y++, sy += ydststep) {
		if (sy < c.min_y || sy >= c.max_y) {
			rle_skip(&r, width);
			continue;
		}
		int sx = startx;
		const uint32_t dstoffs = safe_addr(b->clip.min_x, sy >> 8) - (uint32_t)b->clip.min_x;
		for (int xleft = width; xleft > 0;) {
			int inner = rle_run(&r, &xleft);
			if (r.val == -1) {
				for (; inner--; sx += xdststep) {
					const int pixel = rle_byte(&r);
					if (pixel != transparent && sx >= c.min_x && sx < c.max_x)
						base[(dstoffs + (uint32_t)(sx >> 8)) & s_vram_mask] = (uint16_t)(color | pixel);
				}
			} else if (r.val != transparent) {
				r.val |= color;
				const uint16_t v = (uint16_t)r.val;
				for (; inner--; sx += xdststep)
					if (sx >= c.min_x && sx < c.max_x)
						base[(dstoffs + (uint32_t)(sx >> 8)) & s_vram_mask] = v;
			} else
				sx += xdststep * inner;
		}
		if (flags & XF_DXDYSIGN)
			startx += VIDEO_XSTEP_PER_Y;
		else
			startx -= VIDEO_XSTEP_PER_Y;
	}
}

static void draw_rle(uint16_t *base, uint16_t color)
{
	const int flags = VIDEO_TRANSFER_FLAGS;
	if (!(flags & XF_CLIP))
		disable_clipping();
	if (((flags & XF_DSTXSCALE) && VIDEO_DST_XSTEP != 0x100) || VIDEO_XSTEP_PER_Y)
		draw_rle_slow(base, color);
	else
		draw_rle_fast(base, color, (flags & XF_XFLIP) != 0);
	if (!(flags & XF_CLIP))
		enable_clipping();
}

static void shiftreg_clear(uint16_t *base)
{
	const int ydir = (VIDEO_TRANSFER_FLAGS & XF_YFLIP) ? -1 : 1;
	const int height = ADJUSTED_HEIGHT(VIDEO_TRANSFER_HEIGHT);
	const int sx = VIDEO_TRANSFER_X & 0xfff;
	int sy = VIDEO_TRANSFER_Y & 0xfff;
	const uint16_t *src = &base[safe_addr(sx, sy)];
	sy += ydir;
	for (int y = 1; y < height; y++) {
		uint16_t *dst = &base[safe_addr(sx, sy)];
		if (dst != src)
			memmove(dst, src, 512 * 2);
		sy += ydir;
	}
}

static void blit_draw(blit_t *j)
{
	bl = j;
	switch (j->video[0x08 / 2]) {
	case 1:   // blit raw
		for (int p = 0; p < 2; p++)
			if (b->enable_latch[p])
				draw_raw(s_plane[p], b->color_latch[p], (VIDEO_TRANSFER_FLAGS & XF_WIDTHPIX) != 0);
		break;
	case 2:   // blit RLE
		for (int p = 0; p < 2; p++)
			if (b->enable_latch[p])
				draw_rle(s_plane[p], b->color_latch[p]);
		break;
	case 6:   // the shift register copy
		for (int p = 0; p < 2; p++)
			if (b->enable_latch[p])
				shiftreg_clear(s_plane[p]);
		break;
	default:
		break;
	}
}
#undef b

// the queue to the second worker (RBX_I32_NOBLITTHREAD=1: drawn at the command)
#define BQ 64
static blit_t s_bq[BQ];
static unsigned s_bq_head, s_bq_tail;   // (the emulation thread's, the job's)
static int s_blit_async;
static void blit_job(void)
{
	const unsigned head = __atomic_load_n(&s_bq_head, __ATOMIC_ACQUIRE);
	for (unsigned t = s_bq_tail; t != head; t++) {
		blit_draw(&s_bq[t % BQ]);
		__atomic_store_n(&s_bq_tail, t + 1, __ATOMIC_RELEASE);
	}
}
static inline void blit_sync(void)   // (the blits queued drawn)
{
	if (s_bq_head != __atomic_load_n(&s_bq_tail, __ATOMIC_ACQUIRE)) {
		const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 3);
		rbx_aux2_sync();
		rbx_prof_leave(pa);
	}
}

#ifdef I32_BLITSTAT   // (debug: the blits' areas by kind, printed at exit)
static unsigned long long s_bs[8][2];
static const char *const s_bs_names[8] = { "raw", "raw scaled", "raw skew", "rle fast", "rle slow", "shiftreg", "xfer", "?" };
static void bs_count(void)
{
	const int f = VIDEO_TRANSFER_FLAGS, w = VIDEO_TRANSFER_WIDTH, h = ADJUSTED_HEIGHT(VIDEO_TRANSFER_HEIGHT);
	const int np = b->enable_latch[0] + b->enable_latch[1];
	int k = 7;
	if (VIDEO_COMMAND == 1)
		k = (VIDEO_YSTEP_PER_X || VIDEO_XSTEP_PER_Y) ? 2 : (VIDEO_SRC_XSTEP != 0x100 || (f & XF_DSTXSCALE)) ? 1 : 0;
	else if (VIDEO_COMMAND == 2)
		k = (((f & XF_DSTXSCALE) && VIDEO_DST_XSTEP != 0x100) || VIDEO_XSTEP_PER_Y) ? 4 : 3;
	else if (VIDEO_COMMAND == 6)
		k = 5;
	else if (VIDEO_COMMAND == 3)
		k = 6;
	s_bs[k][0] += (unsigned)np;
	s_bs[k][1] += (unsigned long long)np * (unsigned)w * (unsigned)h * (k == 5 ? 512u / (w ? (unsigned)w : 1u) : 1u);
}
unsigned long long i32_runs[2][3][2];
static void bs_dump(void)
{
	for (int t = 0; t < 2; t++)
		for (int l = 0; l < 3; l++)
			fprintf(stderr, "blit runs %s len %s: %llu runs %llu pixels\n", t ? "fill" : "literal",
			        l == 0 ? "<8" : l == 1 ? "8-31" : ">=32", i32_runs[t][l][0], i32_runs[t][l][1]);
	for (int k = 0; k < 8; k++)
		if (s_bs[k][0])
			fprintf(stderr, "blit %-10s %8llu blits %12llu pixels\n", s_bs_names[k], s_bs[k][0], s_bs[k][1]);
}
#endif

#ifdef I32_MAINPC
static uint64_t dbg_ns(void);
static uint64_t s_f_blits, s_f_blit_ns;
#endif
static inline void vram_wait(void);
static void handle_video_command(void)
{
#ifdef I32_BLITSTAT
	bs_count();
#endif
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 3);
#ifdef I32_MAINPC
	const uint64_t t0 = dbg_ns();
#endif
	const int cmd = VIDEO_COMMAND;
	if (cmd == 1 || cmd == 2 || cmd == 6) {   // (blit raw, blit RLE, the shift register copy)
		vram_wait();
		if (s_blit_async && s_bq_head - __atomic_load_n(&s_bq_tail, __ATOMIC_ACQUIRE) >= BQ)
			rbx_aux2_sync();
		blit_t *j = s_blit_async ? &s_bq[s_bq_head % BQ] : &s_bq[0];
		memcpy(j->video, b->video, sizeof(j->video));
		j->clip = b->clip;
		j->sclip = b->sclip;
		j->clip_save = b->clip_save;
		j->grom_bank = b->grom_bank;
		j->color_latch[0] = b->color_latch[0];
		j->color_latch[1] = b->color_latch[1];
		j->enable_latch[0] = b->enable_latch[0];
		j->enable_latch[1] = b->enable_latch[1];
		// (what drawing leaves in the board's state: disable_clipping / enable_clipping around a blit without
		// XF_CLIP, when a plane is drawn and draw_raw does not return first)
		const int flags = VIDEO_TRANSFER_FLAGS;
		if (cmd != 6 && !(flags & XF_CLIP) && (b->enable_latch[0] || b->enable_latch[1]) &&
		    !(cmd == 1 && VIDEO_SRC_YSTEP <= 0 && ADJUSTED_HEIGHT(VIDEO_TRANSFER_HEIGHT) > 0)) {
			b->clip_save = b->clip;
			b->sclip.min_x = b->clip.min_x << 8;
			b->sclip.max_x = b->clip.max_x << 8;
			b->sclip.min_y = b->clip.min_y << 8;
			b->sclip.max_y = b->clip.max_y << 8;
		}
		if (s_blit_async) {
			__atomic_store_n(&s_bq_head, s_bq_head + 1, __ATOMIC_RELEASE);
			rbx_aux2_kick();
		} else
			blit_draw(j);
	} else if (cmd == 3) {   // set up a raw transfer
		b->xfer_xcount = VIDEO_TRANSFER_WIDTH;
		b->xfer_ycount = (uint16_t)ADJUSTED_HEIGHT(VIDEO_TRANSFER_HEIGHT);
		b->xfer_xcur = VIDEO_TRANSFER_X & 0xfff;
		b->xfer_ycur = VIDEO_TRANSFER_Y & 0xfff;
	}
#ifdef I32_MAINPC
	s_f_blit_ns += dbg_ns() - t0;
	s_f_blits++;
#endif
	rbx_prof_leave(pa);
	V(0x02) |= 0x0040;   // VIDEOINT_BLITTER
	update_irqs();
}

static void video_w(int offset, uint16_t data, uint16_t mask)
{
	offset &= 0xff;
	const uint16_t old = b->video[offset];
	b->video[offset] = (uint16_t)((old & ~mask) | (data & mask));
	switch (offset) {
	case 0x02 / 2:   // VIDEO_INTACK
		V(0x02) = (uint16_t)(old & ~data);
		update_irqs();
		break;
	case 0x04 / 2:   // VIDEO_TRANSFER
		if (VIDEO_COMMAND == 3 && b->xfer_ycount) {
			vram_wait();
			blit_sync();
			const uint32_t addr = safe_addr(b->xfer_xcur, b->xfer_ycur);
			for (int p = 0; p < 2; p++)
				if (b->enable_latch[p]) {
					V(0x04) = s_plane[p][addr];
					s_plane[p][addr] = (uint16_t)((data & 0xff) | b->color_latch[p]);
				}
			if (--b->xfer_xcount)
				b->xfer_xcur++;
			else if (--b->xfer_ycount) {
				b->xfer_xcur = VIDEO_TRANSFER_X;
				b->xfer_xcount = VIDEO_TRANSFER_WIDTH;
				b->xfer_ycur++;
			}
		}
		break;
	case 0x08 / 2: handle_video_command(); break;
	case 0x0a / 2: update_irqs(); break;
	case 0x24 / 2: b->clip.min_x = V(0x24); b->sclip.min_x = V(0x24) << 8; break;
	case 0x26 / 2: b->clip.max_x = V(0x26); b->sclip.max_x = V(0x26) << 8; break;
	case 0x28 / 2: b->clip.min_y = V(0x28); b->sclip.min_y = V(0x28) << 8; break;
	case 0x2a / 2: b->clip.max_y = V(0x2a); b->sclip.max_y = V(0x2a) << 8; break;
	case 0x2c / 2: b->scan_armed = 1; break;   // VIDEO_INTSCANLINE: the timer from the next time the beam is there
	case 0x32 / 2: case 0x36 / 2: case 0x38 / 2: case 0x3a / 2: case 0x3e / 2: case 0x40 / 2: {
		const int vtotal = V(0x32), vbs = V(0x36), vbe = V(0x38), htotal = V(0x3a), hbs = V(0x3e), hbe = V(0x40);
		if (htotal > 0 && vtotal > 0 && vbs != vbe && hbs != hbe && hbs < htotal && hbe < htotal && vbs < vtotal &&
			vbe < vtotal) {
			const int max_x = hbs > hbe ? hbs - hbe - 1 : htotal - hbe + hbs - 1;
			const int max_y = vbs > vbe ? vbs - vbe - 1 : vtotal - vbe + vbs - 1;
			b->ht = htotal;
			b->vt = vtotal;
			b->vis_w = max_x + 1;
			b->vis_h = max_y + 1;
		}
		break;
	}
	default:
		break;
	}
}

static uint16_t video_r(int offset)
{
	offset &= 0xff;
	if (offset == 0)
		return (uint16_t)((b->video[0] & ~0x08) | 0x04 | 0x01);
	if (offset == 3)
		return 0xef;
	return b->video[offset];
}

// ---- the screen ----
static void vblank_capture(void)
{
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 4);
	snap_t *s = &s_snaps[s_snap_w];
	int w = b->vis_w, h = b->vis_h;
	if (w > MAXW) w = MAXW;
	if (h > MAXH) h = MAXH;
	if (w < 1) w = 1;
	if (h < 1) h = 1;
	s->w = w;
	s->h = h;
	s->planes = s_planes;
	for (int y = 0; y < h; y++) {
		memcpy(s->p[0][y], &s_plane[0][safe_addr(V(0x4c), V(0x44) + y)], (size_t)w * 2);
		if (s_planes > 1)
			memcpy(s->p[1][y], &s_plane[1][safe_addr(V(0x4e) + V(0x50), V(0x46) + V(0x48) + y)], (size_t)w * 2);
	}
	if (s->pal_serial != b->pal_serial) {
		memcpy(s->pal, s_pal, sizeof(uint32_t) * (size_t)s_pens);
		s->pal_serial = b->pal_serial;
	}
	s->intensity = b->intensity;
	rbx_prof_leave(pa);
	rbx_video_wait_idle();
	s_snap_r = s;
	s_snap_w ^= 1;
	rbx_video_frame_done();
}

// the screen drawn straight from VRAM (ADR-400; RBX_I32_SNAPCOPY=1: copied at vblank as before): the vblank keeps the
// planes' offsets and the palette, and the bitmap is drawn in bands by the render thread and the emulation thread:
// the emulation thread draws the bands left before it next writes VRAM (vram_wait), so the frame is VRAM as it was
// at vblank, as the copy was. (No frontend helper: one on CPU3, preempted in a band, would hold the emulation there)
#define BANDS 8
static int s_direct;
static struct { int w, h, planes; int a0x, a0y, a1x, a1y; } s_dv;
static int s_band_next = BANDS, s_band_left, s_vram_busy;

static void draw_band(int band)
{
	const int y0 = s_dv.h * band / BANDS, y1 = s_dv.h * (band + 1) / BANDS, w = s_dv.w;
	for (int y = y0; y < y1; y++) {
		uint16_t *d = rbx_video.bitmap + (size_t)y * rbx_video.pitch;
		const uint16_t *a = &s_plane[0][safe_addr(s_dv.a0x, s_dv.a0y + y)];
		if (s_dv.planes > 1) {
			const uint16_t *c = &s_plane[1][safe_addr(s_dv.a1x, s_dv.a1y + y)];
			for (int x = 0; x < w; x++) {
				const uint16_t p = a[x];
				d[x] = (p & 0xff) == 0xff ? c[x] : p;
			}
		} else
			memcpy(d, a, (size_t)w * 2);
	}
}

static int run_bands(int one)
{
	int did = 0;
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= BANDS)
			break;
		draw_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
		did = 1;
		if (one)
			break;
	}
	return did;
}

static void vblank_direct(void)
{
	rbx_video_wait_idle();   // (the last frame drawn and out)
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 4);
	snap_t *s = &s_snaps[s_snap_w];
	int w = b->vis_w, h = b->vis_h;
	if (w > MAXW) w = MAXW;
	if (h > MAXH) h = MAXH;
	if (w < 1) w = 1;
	if (h < 1) h = 1;
	s->w = w;
	s->h = h;
	s->planes = s_planes;
	if (s->pal_serial != b->pal_serial) {
		memcpy(s->pal, s_pal, sizeof(uint32_t) * (size_t)s_pens);
		s->pal_serial = b->pal_serial;
	}
	s->intensity = b->intensity;
	s_dv.w = w;
	s_dv.h = h;
	s_dv.planes = s_planes;
	s_dv.a0x = V(0x4c);
	s_dv.a0y = V(0x44);
	s_dv.a1x = V(0x4e) + V(0x50);
	s_dv.a1y = V(0x46) + V(0x48);
	s_vram_busy = 1;
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);   // (the bands open)
	rbx_prof_leave(pa);
	s_snap_r = s;
	s_snap_w ^= 1;
	rbx_video_frame_done();
}

// before the emulation thread writes VRAM: this frame's bands drawn (those left drawn here)
static void vram_wait_bands(void)
{
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 4);
	run_bands(0);
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	s_vram_busy = 0;
	rbx_prof_leave(pa);
}
static inline void vram_wait(void)
{
	if (s_vram_busy)
		vram_wait_bands();
}


static void i32_render(void)
{
	const snap_t *s = s_snap_r;
	if (!s)
		return;
	if (s->pal_serial != s_render_serial || s->intensity != s_render_intensity) {
		if (s_mach == M_TIMEKILL && s->intensity != 1.0f) {   // set_pen_contrast: each component times it, clamped
			const float c = s->intensity;
			for (int i = 0; i < s_pens; i++) {
				const uint32_t p = s->pal[i];
				int r = (int)((float)(p >> 16) * c), g = (int)((float)((p >> 8) & 0xff) * c), bl = (int)((float)(p & 0xff) * c);
				if (r > 255) r = 255;
				if (g > 255) g = 255;
				if (bl > 255) bl = 255;
				rbx_video.palette[i] = (uint32_t)(r << 16 | g << 8 | bl);
			}
		} else
			memcpy(rbx_video.palette, s->pal, sizeof(uint32_t) * (size_t)s_pens);
		s_render_serial = s->pal_serial;
		s_render_intensity = s->intensity;
	}
	rbx_video.width = s->w;
	rbx_video.height = s->h;
	if (s_direct) {
		run_bands(0);
		while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)   // (a band another thread is drawing)
			;
		return;
	}
	for (int y = 0; y < s->h; y++) {
		uint16_t *d = rbx_video.bitmap + (size_t)y * rbx_video.pitch;
		const uint16_t *a = s->p[0][y];
		if (s->planes > 1) {
			const uint16_t *c = s->p[1][y];
			for (int x = 0; x < s->w; x++) {
				const uint16_t p = a[x];
				d[x] = (p & 0xff) == 0xff ? c[x] : p;
			}
		} else
			memcpy(d, a, (size_t)s->w * 2);
	}
}

static int latch_pending_main(int which);

// ---- inputs ----
// (MAME: the bits no field of the port defines read 0; the core's ports give 1 there)
#define MAX_PORTS 32
static uint32_t s_pmask[MAX_PORTS];
static uint32_t port(int p)
{
	if (p < 0)
		return 0xffffffffu;
	return rbx_port_read(p) & (p < MAX_PORTS ? s_pmask[p] : 0xffffffffu);
}
static uint32_t dips_read(void)
{
	if (s_dips >= 0) {
		s_n_dips++;
		snd_sync();
		if (latch_pending_main(0))   // special_port_r: toggles while the sound CPU has not read the latch
			b->special_result ^= 1;
		rbx_port_custom(s_dips, s_vbl_mask, b->vblank ? s_vbl_mask : 0);
		rbx_port_custom(s_dips, s_spec_mask, b->special_result ? s_spec_mask : 0);
	}
	return port(s_dips);
}
static uint8_t trackball_r(int which)
{
	const uint32_t lower = port(s_trackx[which]), upper = port(s_tracky[which]);
	return (uint8_t)((lower & 15) | ((upper & 15) << 4));
}
static uint32_t trackball32_4bit_r(int which)
{
	const int64_t now = main_time();
	if (now - b->lasttime[which] > line_ticks()) {
		const int32_t curx = (int32_t)(port(s_trackx[which]) & 0xff), cury = (int32_t)(port(s_tracky[which]) & 0xff);
		int dx = curx - b->effx[which];
		if (dx < -0x80) dx += 0x100;
		else if (dx > 0x80) dx -= 0x100;
		if (dx > 7) dx = 7;
		else if (dx < -7) dx = -7;
		b->effx[which] = (b->effx[which] + dx) & 0xff;
		int dy = cury - b->effy[which];
		if (dy < -0x80) dy += 0x100;
		else if (dy > 0x80) dy -= 0x100;
		if (dy > 7) dy = 7;
		else if (dy < -7) dy = -7;
		b->effy[which] = (b->effy[which] + dy) & 0xff;
		b->lastresult[which] = (uint8_t)((b->effx[which] & 15) | ((b->effy[which] & 15) << 4));
	}
	b->lasttime[which] = now;
	return b->lastresult[which] | ((uint32_t)b->lastresult[which] << 16);
}

// ---- the sound latch (main side) ----
static int latch_pending_main(int which)
{
	if (b->latch_pending[which])
		return 1;
	for (int i = 0; i < b->nq; i++)
		if (b->q_w[i] == which)
			return 1;
	return 0;
}
static void sound_data_w(uint8_t data)
{
	s_n_sndw++;
	snd_sync();
	const int which = (s_snd2 && latch_pending_main(0)) ? 1 : 0;
	if (b->nq >= 32) {   // (the oldest goes straight in)
		b->latch[b->q_w[0]] = b->q_v[0];
		b->latch_pending[b->q_w[0]] = 1;
		b->nq--;
		memmove(b->q_t, b->q_t + 1, sizeof(b->q_t[0]) * (size_t)b->nq);
		memmove(b->q_v, b->q_v + 1, (size_t)b->nq);
		memmove(b->q_w, b->q_w + 1, (size_t)b->nq);
	}
	b->q_t[b->nq] = main_time();
	b->q_v[b->nq] = data;
	b->q_w[b->nq] = (uint8_t)which;
	b->nq++;
}

// ---- the 68000 boards' bus (16-bit) ----
static uint16_t dev_read16(uint32_t a)   // (a even; one call an access)
{
	a &= 0xfffffe;
	if (s_mach == M_TIMEKILL) {
		switch (a) {
		case 0x040000: return (uint16_t)port(s_p[0]);
		case 0x048000: return (uint16_t)port(s_p[1]);
		case 0x050000: return (uint16_t)port(s_system);
		case 0x058000: return (uint16_t)dips_read();
		}
		if (a >= 0x080000 && a < 0x080080) return video_r((int)((a - 0x080000) >> 1));
		return 0;
	}
	switch (a) {
	case 0x080000: return (uint16_t)port(s_p[0]);
	case 0x100000: return (uint16_t)port(s_p[1]);
	case 0x180000: return (uint16_t)port(s_p[2]);
	case 0x200000: return (uint16_t)port(s_p[3]);
	case 0x280000: return (uint16_t)dips_read();
	case 0x780000: return (uint16_t)port(s_extra);
	}
	if (a >= 0x500000 && a < 0x500100) return video_r((int)((a - 0x500000) >> 2));
	if (s_init == I_WCBOWL || s_init == I_WCBOWLJ) {
		if (a == 0x680000) return trackball_r(0);
		if (a == 0x680040 && s_init == I_WCBOWLJ) return trackball_r(1);
		if (a == 0x680080) return m68k_word(s_ram, 0x111c);   // wcbowl_prot_result_r: nvram16[0x111d / 2]
	}
	return 0;
}
static void dev_write16(uint32_t a, uint16_t d, uint16_t mask)
{
	a &= 0xfffffe;
	if (s_mach == M_TIMEKILL) {
		if (a == 0x050000 && (mask & 0xff)) {   // timekill_intensity_w
			b->intensity = (float)((double)(d & 0xff) / (double)0x60);
			b->pal_serial++;
		} else if (a == 0x060000 || a == 0x060002) {   // timekill_colora_w (each byte lane, the upper one first)
			for (int sh = 8; sh >= 0; sh -= 8)
				if (mask & (0xff << sh)) {
					const uint8_t v = (uint8_t)(d >> sh);
					b->enable_latch[0] = (uint8_t)((~v >> 5) & 1);
					b->enable_latch[1] = (uint8_t)((~v >> 7) & 1);
					b->color_latch[0] = (uint16_t)((v & 0x0f) << 8);
				}
		} else if (a == 0x068000 || a == 0x068002) {   // timekill_colorbc_w
			for (int sh = 8; sh >= 0; sh -= 8)
				if (mask & (0xff << sh))
					b->color_latch[1] = (uint16_t)((((d >> sh) & 0xf0) << 4) | 0x1000);
		} else if (a == 0x078000 && (mask & 0xff))
			sound_data_w((uint8_t)d);
		else if (a >= 0x080000 && a < 0x080080)
			video_w((int)((a - 0x080000) >> 1), d, mask);
		else if (a == 0x0a0000) {
			b->vint = 0;
			update_irqs();
		} else if (a >= 0x0c0000 && a < 0x0c8000)
			pal_write16((a - 0x0c0000) >> 1, d, mask);
		return;
	}
	if (a == 0x080000) {
		b->vint = 0;
		update_irqs();
	} else if (a == 0x300000 && (mask & 0xff))
		b->color_latch[0] = (uint16_t)((d & 0x7f) << 8);
	else if (a == 0x380000 && (mask & 0xff))
		b->color_latch[1] = (uint16_t)((d & 0x7f) << 8);
	else if (a == 0x480000 && (mask & 0xff))
		sound_data_w((uint8_t)d);
	else if (a >= 0x500000 && a < 0x500100)
		video_w((int)((a - 0x500000) >> 2), d, mask);
	else if (a >= 0x580000 && a < 0x5a0000)
		pal_write16((a - 0x580000) >> 1, d, mask);
	else if (a == 0x700000 && (mask & 0xff)) {   // bloodstm_plane_w
		b->enable_latch[0] = (uint8_t)((~d >> 1) & 1);
		b->enable_latch[1] = (uint8_t)((~d >> 2) & 1);
	}
}
static uint8_t m16_read8(uint32_t a)
{
	const uint16_t v = dev_read16(a);
	return (uint8_t)((a & 1) ? v : v >> 8);
}
static uint16_t m16_read16(uint32_t a) { return dev_read16(a); }
static void m16_write8(uint32_t a, uint8_t v)
{
	dev_write16(a, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00);
}
static void m16_write16(uint32_t a, uint16_t v) { dev_write16(a, v, 0xffff); }

// ---- the 68EC020 boards' bus (32-bit; the Musashi bus gives 16-bit halves, read32 whole reads) ----
static uint8_t tk_read(uint32_t o)
{
	return s_tk[o & 0x7ff];
}
static uint32_t dev_read32(uint32_t a)   // (a a multiple of 4; one call an access)
{
	a &= 0xfffffc;
	if (s_mach == M_SHOOTTV) {
		switch (a) {
		case 0x080000: return port(s_p[0]) << 16;
		case 0x100000: return port(s_p[1]) << 16;
		case 0x180000: return port(s_p[2]) << 16;
		case 0x183000: m68k_bus_set_line(6, 0); return 0;
		case 0x190000: return (port(s_gunx[0]) & 0xff) << 16;
		case 0x190800: return (port(s_gunx[0]) & 0xff00) << 8;
		case 0x191000: return (port(s_guny[0]) & 0xff) << 16;
		case 0x192000: return (port(s_gunx[1]) & 0xff) << 16;
		case 0x192800: return (port(s_gunx[1]) & 0xff00) << 8;
		case 0x193000: return (port(s_guny[1]) & 0xff) << 16;
		case 0x200000: return 0xffffffffu;
		case 0x280000: return dips_read() << 16;
		case 0x680000: return 0x00002000;   // (the security PIC's answer)
		}
		if (a >= 0x183800 && a < 0x188004) {
			m68k_bus_set_line(5, 0);
			return 0;
		}
		if (a >= 0x190000 && a < 0x193804)
			return 0;
	}
	if (s_tb == TB_4BIT) {
		if (a == 0x180800) return trackball32_4bit_r(0);
		if (a == 0x181000) return trackball32_4bit_r(1);
	} else if (s_tb == TB_8BIT && a == 0x200000) {   // trackball_8bit_r on the lower word
		return (port(s_trackx[0]) & 0xff) | (port(s_tracky[0]) & 0xff) << 8;
	} else if (s_tb == TB_COMBINED && a == 0x200000) {
		return trackball32_4bit_r(0) | (trackball32_4bit_r(1) << 8);
	} else if (s_tb == TB_SVER && a == 0x200200)
		return trackball32_4bit_r(0);
	switch (a) {
	case 0x080000: return port(s_p[0]);
	case 0x100000: return port(s_p[1]);
	case 0x180000: return port(s_p[2]);
	case 0x200000: return port(s_p[3]);
	case 0x280000: return dips_read();
	case 0x680000: {
		if (s_prot_fixed)
			return s_prot_fixed;
		// itech020_prot_result_r on byte 2
		const uint32_t pa = s_prot_addr;
		const uint8_t v = s_ram[(pa & 0x7fff) ^ M68K_BYTE_XOR];
		return (uint32_t)v << 8;
	}
	}
	if (a >= 0x500000 && a < 0x500100) {
		const uint16_t v = video_r((int)((a - 0x500000) >> 2));
		return (uint32_t)v << 16 | v;
	}
	if ((s_mach == M_TOURNY) && a >= 0x681000 && a < 0x681800)
		return (uint32_t)tk_read(a - 0x681000) << 24 | (uint32_t)tk_read(a - 0x681000 + 1) << 16 |
		       (uint32_t)tk_read(a - 0x681000 + 2) << 8 | tk_read(a - 0x681000 + 3);
	return 0;
}
static void color_w(int layer, uint8_t d) { b->color_latch[layer] = (uint16_t)((d & 0x7f) << 8); }
static void dev_write32(uint32_t a, uint32_t d, uint32_t mask)   // (a a multiple of 4; mask: the byte lanes written)
{
	a &= 0xfffffc;
	if (a == 0x080000) {   // int1_ack_w
		if (s_mach != M_SHOOTTV) {
			b->vint = 0;
			update_irqs();
		}
		return;
	}
	if (a == 0x300000 || a == 0x380000) {
		const int hi = a == 0x380000;
		if (mask & 0xff)   // (byte 3: color_w<1> / <0> in the map, <0> / <1> where the init installs its own)
			color_w(s_color_swap ? hi : !hi, (uint8_t)d);
		return;
	}
	if (a == 0x480000) {
		if (mask & 0x00ff0000)
			sound_data_w((uint8_t)(d >> 16));
		return;
	}
	if (a >= 0x500000 && a < 0x500100) {   // a 16-bit device on the 32-bit bus: each half, the upper first
		const int reg = (int)((a - 0x500000) >> 2);
		if (mask & 0xffff0000)
			video_w(reg, (uint16_t)(d >> 16), (uint16_t)(mask >> 16));
		if (mask & 0x0000ffff)
			video_w(reg, (uint16_t)d, (uint16_t)mask);
		return;
	}
	if (a >= 0x580000 && a < 0x5a0000) {
		const uint32_t w = (a - 0x580000) >> 1;
		if (mask & 0xffff0000)
			pal_write16(w, (uint16_t)(d >> 16), (uint16_t)(mask >> 16));
		if (mask & 0x0000ffff)
			pal_write16(w + 1, (uint16_t)d, (uint16_t)mask);
		return;
	}
	if (a == 0x700000) {
		if (mask & 0x0000ff00) {   // itech020_plane_w
			const uint8_t v = (uint8_t)(d >> 8);
			b->enable_latch[0] = (uint8_t)((~v >> 1) & 1);
			b->enable_latch[1] = (uint8_t)((~v >> 2) & 1);
			uint32_t m = s_grom_size >> 24;
			if (m == 2)
				m = 3;
			b->grom_bank = ((uint32_t)(v >> 6) & m) << 24;
		}
		return;
	}
	if (s_mach == M_TOURNY && a >= 0x681000 && a < 0x681800) {
		for (int l = 0; l < 4; l++)
			if (mask & (0xffu << (24 - 8 * l)))
				s_tk[(a - 0x681000 + (uint32_t)l) & 0x7ff] = (uint8_t)(d >> (24 - 8 * l));
		return;
	}
}
static uint8_t m32_read8(uint32_t a)
{
	const uint32_t v = dev_read32(a);
	return (uint8_t)(v >> (24 - 8 * (a & 3)));
}
static uint16_t m32_read16(uint32_t a)
{
	const uint32_t v = dev_read32(a);
	return (uint16_t)((a & 2) ? v : v >> 16);
}
static uint32_t m32_read32(uint32_t a)
{
	if (a & 3)
		return (uint32_t)m32_read16(a) << 16 | m32_read16(a + 2);
	return dev_read32(a);
}
static void m32_write8(uint32_t a, uint8_t v)
{
	const int sh = 24 - 8 * (int)(a & 3);
	dev_write32(a, (uint32_t)v << sh, 0xffu << sh);
}
static void m32_write16(uint32_t a, uint16_t v)
{
	if (a & 2)
		dev_write32(a, v, 0xffff);
	else
		dev_write32(a, (uint32_t)v << 16, 0xffff0000u);
}

static void main_map(void)
{
	m68k_init();
	m68k_set_cpu_type(s_is020 ? M68K_CPU_TYPE_68EC020 : M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	switch (s_mach) {
	case M_TIMEKILL:
		m68k_bus_map(0x000000, 0x003fff, s_ram, 0x4000, 1, 1);
		m68k_bus_map(0x0c0000, 0x0c7fff, s_palram, 0x8000, 1, 0);
		m68k_bus_map(0x100000, 0x17ffff, s_rom, s_rom_size, 1, 0);
		break;
	case M_BLOODSTM:
		m68k_bus_map(0x000000, 0x00ffff, s_ram, 0x10000, 1, 1);
		m68k_bus_map(0x580000, 0x59ffff, s_palram, 0x20000, 1, 0);
		m68k_bus_map(0x800000, 0xffffff, s_rom, s_rom_size, 1, 0);
		break;
	default:
		m68k_bus_map(0x000000, 0x007fff, s_ram, 0x8000, 1, 1);
		m68k_bus_map(0x580000, 0x59ffff, s_palram, 0x20000, 1, 0);
		m68k_bus_map(0x600000, 0x61ffff, s_nvram32, 0x20000, 1, 1);
		m68k_bus_map(0x800000, 0xbfffff, s_rom, s_rom_size, 1, 0);
		break;
	}
	if (s_is020) {
		m68k_bus.read8 = m32_read8;
		m68k_bus.read16 = m32_read16;
		m68k_bus.read32 = m32_read32;
		m68k_bus.write8 = m32_write8;
		m68k_bus.write16 = m32_write16;
	} else {
		m68k_bus.read8 = m16_read8;
		m68k_bus.read16 = m16_read16;
		m68k_bus.write8 = m16_write8;
		m68k_bus.write16 = m16_write16;
	}
}

// ---- the sound board ----
static void snd_irq_update(void)
{
	m6809_set_irq(&s_snd, b->latch_pending[0] || (s_snd2 && b->latch_pending[1]));
}
static void snd_firq_update(void)
{
	m6809_set_firq(&s_snd, s_snd2 ? b->firq_periodic : b->via_irq);
}

// the VIA (6522via.cpp, as itech8.c): the timers in sound CPU cycles
#define VIA_IFR_DELAY 3
static void via_output_irq(void)
{
	via_t *v = &b->via;
	if (v->ier & v->ifr & 0x7f) {
		if (!(v->ifr & 0x80)) {
			v->ifr |= 0x80;
			b->via_irq = 1;
			snd_firq_update();
		}
	} else if (v->ifr & 0x80) {
		v->ifr &= 0x7f;
		b->via_irq = 0;
		snd_firq_update();
	}
}
static void via_set_int(uint8_t f)
{
	if (!(b->via.ifr & f)) {
		b->via.ifr |= f;
		via_output_irq();
	}
}
static void via_clear_int(uint8_t f)
{
	if (b->via.ifr & f) {
		b->via.ifr &= (uint8_t)~f;
		via_output_irq();
	}
}
static void via_schedule(void)
{
	if (b->via.t1_active && b->via.t1_end < s_snd_stop)
		s_snd_brk = 1;
	if (b->via.t2_active && b->via.t2_end < s_snd_stop)
		s_snd_brk = 1;
}
static uint16_t via_counter1(int64_t now)
{
	const via_t *v = &b->via;
	if (v->t1_active)
		return (uint16_t)(v->t1_end - now - VIA_IFR_DELAY);
	return (uint16_t)(0xffff - (now - v->time1));
}
static void via_reset(void)
{
	via_t *v = &b->via;
	memset(v, 0, sizeof(*v));
	v->in_a = v->in_b = 0xff;
	v->t1_pb7 = 1;
	v->t1_end = v->t2_end = NEVER;
}
static uint8_t via_read(int offset, int64_t now)
{
	via_t *v = &b->via;
	switch (offset & 15) {
	case 0: {
		uint8_t pb = (uint8_t)((v->in_b & ~v->ddr_b) | (v->out_b & v->ddr_b));
		if (v->acr & 0x80)
			pb = (uint8_t)((pb & 0x7f) | (v->t1_pb7 << 7));
		via_clear_int((uint8_t)(0x10 | (((v->pcr & 0xa0) == 0x20) ? 0 : 0x08)));
		return pb;
	}
	case 1:
		via_clear_int((uint8_t)(0x02 | (((v->pcr & 0x0a) == 0x02) ? 0 : 0x01)));
		return (uint8_t)((v->out_a | ~v->ddr_a) & v->in_a);
	case 15: return (uint8_t)((v->out_a | ~v->ddr_a) & v->in_a);
	case 2: return v->ddr_b;
	case 3: return v->ddr_a;
	case 4: via_clear_int(0x40); return (uint8_t)via_counter1(now);
	case 5: return (uint8_t)(via_counter1(now) >> 8);
	case 6: return v->t1ll;
	case 7: return v->t1lh;
	case 8:
		via_clear_int(0x20);
		if (v->t2_active)
			return (uint8_t)(v->t2_end - now);
		return (uint8_t)((0x10000 - ((now - v->time2) & 0xffff) - 1) & 0xff);
	case 9:
		if (v->t2_active)
			return (uint8_t)((v->t2_end - now) >> 8);
		return (uint8_t)((0x10000 - ((now - v->time2) & 0xffff) - 1) >> 8);
	case 10: via_clear_int(0x04); return v->sr;
	case 11: return v->acr;
	case 12: return v->pcr;
	case 13: return v->ifr;
	default: return (uint8_t)(v->ier | 0x80);
	}
}
static void via_write(int offset, uint8_t data, int64_t now)
{
	via_t *v = &b->via;
	switch (offset & 15) {
	case 0:
		v->out_b = data;
		via_clear_int((uint8_t)(0x10 | (((v->pcr & 0xa0) == 0x20) ? 0 : 0x08)));
		break;
	case 1:
		v->out_a = data;
		via_clear_int((uint8_t)(0x02 | (((v->pcr & 0x0a) == 0x02) ? 0 : 0x01)));
		break;
	case 15: v->out_a = data; break;
	case 2: v->ddr_b = data; break;
	case 3: v->ddr_a = data; break;
	case 4: case 6: v->t1ll = data; break;
	case 7: v->t1lh = data; via_clear_int(0x40); break;
	case 5:
		v->t1lh = data;
		via_clear_int(0x40);
		v->t1_pb7 = 0;
		v->t1_end = now + (v->t1ll + (v->t1lh << 8)) + VIA_IFR_DELAY;
		v->t1_active = 1;
		break;
	case 8: v->t2ll = data; break;
	case 9:
		v->t2ch = v->t2lh = data;
		v->t2cl = v->t2ll;
		via_clear_int(0x20);
		if (!(v->acr & 0x20)) {
			v->t2_end = now + (v->t2ll + (v->t2lh << 8)) + VIA_IFR_DELAY;
			v->t2_active = 1;
		} else {
			v->t2_active = 1;
			v->time2 = now;
		}
		break;
	case 10: v->sr = data; via_clear_int(0x04); break;
	case 11: {
		const uint16_t counter1 = via_counter1(now);
		v->acr = data;
		if (v->acr & 0x40) {
			v->t1_end = now + counter1 + VIA_IFR_DELAY;
			v->t1_active = 1;
		}
		break;
	}
	case 12: v->pcr = data; break;
	case 13: via_clear_int(data & 0x7f); break;
	default:
		if (data & 0x80)
			v->ier |= data & 0x7f;
		else
			v->ier &= (uint8_t)~(data & 0x7f);
		via_output_irq();
		break;
	}
	via_schedule();
}
static int64_t via_next(void)
{
	int64_t t = NEVER;
	if (s_snd2)
		return t;
	if (b->via.t1_active)
		t = b->via.t1_end;
	if (b->via.t2_active && b->via.t2_end < t)
		t = b->via.t2_end;
	return t;
}
static void via_events(int64_t now)
{
	via_t *v = &b->via;
	for (;;) {
		const int t1 = v->t1_active && v->t1_end <= now;
		const int t2 = v->t2_active && v->t2_end <= now;
		if (!t1 && !t2)
			break;
		if (t1 && (!t2 || v->t1_end <= v->t2_end)) {
			const int64_t at = v->t1_end;
			if (v->acr & 0x40) {
				if (v->t1ll + (v->t1lh << 8) > 0)
					v->t1_pb7 = !v->t1_pb7;
				v->t1_end = at + (v->t1ll + (v->t1lh << 8)) + VIA_IFR_DELAY;
			} else {
				v->t1_pb7 = 1;
				v->t1_active = 0;
				v->time1 = at;
			}
			via_set_int(0x40);
		} else {
			v->t2_active = 0;
			v->time2 = v->t2_end;
			via_set_int(0x20);
		}
	}
}

// the ES5506 up to the sound CPU's time, and the output samples (each the chip's latest)
static void es_run(void)
{
	const int64_t target = s_snd.cycles * ES_PER_SND;
	const unsigned pa = snd_prof_enter(RBX_PA_DRV + 2);
	while (b->es_next <= target) {
		int32_t out[12];
		es5506_sample(&s_es, out);
		b->es_l = out[0];
		b->es_r = out[1];
		b->es_next += es5506_sample_clocks(&s_es);
		while (b->out_next < b->es_next) {
			// 20-bit samples (1 << 19 = 1.0) at 1.6, output 0 to the right speaker (swapped stereo)
			rbx_audio_put_stereo((b->es_r * 1638) >> 14, (b->es_l * 1638) >> 14);
			b->out_next += OUT_PERIOD;
		}
	}
	snd_prof_leave(pa);
	b->es_clk = target;
}

static void snd_set_bank(void)
{
	const uint32_t off = 0x10000 + (uint32_t)b->snd_bank * 0x4000;
	for (uint32_t p = 0; p < 0x40; p++)
		s_snd.rpage[0x40 + p] = off + 0x4000 <= s_srom_size ? s_srom + off + p * 256 : s_zero_page;
}

static uint8_t snd_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if ((a & 0xff40) == 0x0800 || (a & 0xff40) == 0x0880) {   // (0x0800 - 0x083f mirror 0x80)
		es_run();
		return es5506_read(&s_es, a & 0x3f);
	}
	if (!s_snd2) {
		if (a == 0x0400) {
			b->latch_pending[0] = 0;
			snd_irq_update();
			return b->latch[0];
		}
		if (a >= 0x1400 && a < 0x1410)
			return via_read(a & 15, s_snd.cycles);
		return 0;
	}
	if (a == 0x0000 || a == 0x0400) {
		const int w = a == 0x0400;
		b->latch_pending[w] = 0;
		snd_irq_update();
		return b->latch[w];
	}
	if (a == 0x1800)
		return (uint8_t)(b->latch_pending[0] << 7);
	return 0;
}
static void snd_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if ((a & 0xff40) == 0x0800 || (a & 0xff40) == 0x0880) {
		es_run();
		es5506_write(&s_es, a & 0x3f, v);
		return;
	}
	if (a == 0x0c00) {
		b->snd_bank = v;
		snd_set_bank();
		return;
	}
	if (!s_snd2) {
		if (a == 0x0000)
			b->sound_return = v;
		else if (a >= 0x1400 && a < 0x1410)
			via_write(a & 15, v, s_snd.cycles);
		return;
	}
	if (a == 0x1400) {
		b->firq_periodic = 0;
		snd_firq_update();
	}
}

static void snd_map(void)
{
	memset(s_snd.rpage, 0, sizeof(s_snd.rpage));
	memset(s_snd.wpage, 0, sizeof(s_snd.wpage));
	for (uint32_t p = 0; p < 0x20; p++)
		s_snd.rpage[0x20 + p] = s_snd.wpage[0x20 + p] = b->snd_ram + p * 256;
	for (uint32_t p = 0x80; p < 0x100; p++)
		s_snd.rpage[p] = p * 256 + 256 <= s_srom_size ? s_srom + p * 256 : s_zero_page;
	snd_set_bank();
	s_snd.read = snd_read;
	s_snd.write = snd_write;
	s_snd.read_op = NULL;
	s_snd.ctx = NULL;
}

// ---- the sound program's idle loop (exact; RBX_I32_NOSNDIDLE=1 off) ----
// The 6809 programs of the 68EC020 boards wait for their FIRQ / IRQ handlers in
//   L: jsr R ; lda <a ; cmpa <b ; beq L
// R stepping a random number generator in <r1 <r2 <r3:
//   R: lda <r3 ; rola x4 ; eora <r3 ; rola ; ror <r1 ; ror <r2 ; ror <r3 ; lda <r3 ; sta $xxxx ; rts
// (the store: an address where a write does nothing). Up to the run's stop (the next event: a latch write, the
// periodic FIRQ, the line's end) nothing else changes <a or <b, so once a round has run (its cycles, the registers it
// leaves, the stack's return address) the rounds that fit before the stop differ only in the generator's bytes:
// stepped here.
// The 68000 boards' programs (Time Killers, BloodStorm ...; RBX_I32_NOSNDIDLE68K=1 off) count the rounds:
//   L: jsr R ; inc <c ; lda <a ; cmpa <b ; beq L        R: as above, with or without the store
// Their runs stop every CHUNK cycles, but nothing happens at those stops before the next event (a latch write, a VIA
// timer: snd_next_event) or the run's target: the CPU is wherever its instructions end first at or after that time,
// whichever stops came between. So the rounds that end before that time are skipped (not only the chunk's)
static uint16_t s_sl_pc;             // (L; 0: none found)
static uint8_t s_sl_a, s_sl_b, s_sl_r1, s_sl_r2, s_sl_r3, s_sl_c;
static int s_sl_count;               // (the 68000 boards' form: <c counts the rounds)
static int s_sl_n;                   // (a round's cycles; 0: not known yet)
static int s_sl_in;
static int64_t s_sl_skipped;   // (RBX_I32_IDLESTAT)
static int64_t s_snd_target;   // (snd_run_to's, in sound CPU cycles)
static int64_t snd_next_event(void);

static void sl_find(void)
{
	static const uint8_t pat[21] = { 0x96, 0, 0x49, 0x49, 0x49, 0x49, 0x98, 0, 0x49, 0x06, 0, 0x06, 0, 0x06, 0, 0x96, 0,
	                                 0xb7, 0, 0, 0x39 };
	s_sl_pc = 0;
	s_sl_count = 0;
	s_sl_n = 0;
	if (getenv("RBX_I32_NOSNDIDLE"))
		return;
	const uint8_t *m = s_srom;   // (0x8000 - 0xffff: the address is the offset)
	if (!s_snd2) {
		if (getenv("RBX_I32_NOSNDIDLE68K") || s_srom_size < 0x10000)
			return;
		for (uint32_t l = 0x8000; l + 11 <= 0x10000; l++) {
			if (m[l] != 0xbd || m[l + 3] != 0x0c || m[l + 5] != 0x96 || m[l + 7] != 0x91 || m[l + 9] != 0x27 ||
			    m[l + 10] != 0xf5)
				continue;
			const uint32_t rp = (uint32_t)m[l + 1] << 8 | m[l + 2];
			if (rp < 0x8000 || rp + 18 > 0x10000)
				continue;
			const uint8_t *r = m + rp;
			int ok = 1;
			for (int i = 0; i < 17; i++)
				if (pat[i] && r[i] != pat[i])
					ok = 0;
			const uint8_t r1 = r[10], r2 = r[12], r3 = r[1], cc = m[l + 4], a = m[l + 6], bb = m[l + 8];
			if (!ok || r[7] != r3 || r[14] != r3 || r[16] != r3)
				continue;
			if (r[17] != 0x39) {   // (or the store as on the 68EC020 boards: BloodStorm)
				if (rp + 21 > 0x10000)
					continue;
				const uint32_t w = (uint32_t)r[18] << 8 | r[19];
				if (r[17] != 0xb7 || r[20] != 0x39 || w == 0x0000 || (w & 0xff40) == 0x0800 ||
				    (w & 0xff40) == 0x0880 || w == 0x0c00 || (w >= 0x1400 && w < 0x1410) || (w >= 0x2000 && w < 0x4000))
					continue;
			}
			const uint8_t v[6] = { r1, r2, r3, cc, a, bb };   // (all different)
			for (int i = 0; i < 6; i++)
				for (int j = i + 1; j < 6; j++)
					if (v[i] == v[j])
						ok = 0;
			if (!ok)
				continue;
			s_sl_pc = (uint16_t)l;
			s_sl_a = a;
			s_sl_b = bb;
			s_sl_c = cc;
			s_sl_r1 = r1;
			s_sl_r2 = r2;
			s_sl_r3 = r3;
			s_sl_count = 1;
			return;
		}
		return;
	}
	for (uint32_t l = 0x8000; l + 9 <= 0x10000; l++) {
		if (m[l] != 0xbd || m[l + 3] != 0x96 || m[l + 5] != 0x91 || m[l + 7] != 0x27 || m[l + 8] != 0xf7)
			continue;
		const uint32_t rp = (uint32_t)m[l + 1] << 8 | m[l + 2];
		if (rp < 0x8000 || rp + 21 > 0x10000)
			continue;
		const uint8_t *r = m + rp;
		int ok = 1;
		for (int i = 0; i < 21; i++)
			if (pat[i] && r[i] != pat[i])
				ok = 0;
		const uint8_t r1 = r[10], r2 = r[12], r3 = r[1], a = m[l + 4], bb = m[l + 6];
		const uint32_t w = (uint32_t)r[18] << 8 | r[19];
		if (!ok || r[7] != r3 || r[14] != r3 || r[16] != r3 || r1 == r2 || r1 == r3 || r2 == r3 || a == bb ||
		    a == r1 || a == r2 || a == r3 || bb == r1 || bb == r2 || bb == r3)
			continue;
		// (snd_write: no ES5506, bank, FIRQ clear, RAM or VIA there)
		if ((w & 0xff40) == 0x0800 || (w & 0xff40) == 0x0880 || w == 0x0c00 || w == 0x1400 || (w >= 0x2000 && w < 0x4000))
			continue;
		s_sl_pc = (uint16_t)l;
		s_sl_a = a;
		s_sl_b = bb;
		s_sl_r1 = r1;
		s_sl_r2 = r2;
		s_sl_r3 = r3;
		return;
	}
}

static void sl_hook(m6809_t *c)
{
	if (s_sl_in || c->pc != s_sl_pc)
		return;
	if (c->nmi_asserted || (!(c->cc & 0x40) && c->firq_line) || (!(c->cc & 0x10) && c->irq_line))
		return;
	uint8_t *dp = c->wpage[c->dp];
	if (!dp || (const uint8_t *)dp != c->rpage[c->dp] || dp[s_sl_a] != dp[s_sl_b] ||
	    !c->wpage[(uint16_t)(c->s - 2) >> 8] || !c->wpage[(uint16_t)(c->s - 1) >> 8])
		return;
	int64_t lim = s_snd_stop;   // (the rounds skipped end before it)
	if (s_sl_count) {   // (the 68000 boards: the next event or the target, past the chunk's stop)
		lim = snd_next_event();
		if (s_snd_target < lim)
			lim = s_snd_target;
	}
	if (lim - c->cycles <= s_sl_n)
		return;
	if (!s_sl_n || (c->cc & 0x01)) {
		// one round by the CPU: its length (the same every round: direct and extended modes only), and the carry
		// the generator starts from cleared (the compare's). Its instructions all start before lim: as the run
		// would do them (nothing happens before lim)
		const int64_t c0 = c->cycles;
		s_sl_in = 1;
		for (int i = 0; i < 24 && (i == 0 || c->pc != s_sl_pc) && c->cycles < lim; i++)
			m6809_step(c);
		s_sl_in = 0;
		const int64_t n = c->cycles - c0;
		if (c->pc != s_sl_pc || n <= 0 || n >= 256 || dp[s_sl_a] != dp[s_sl_b] || (c->cc & 0x01))
			return;
		s_sl_n = (int)n;
	}
	// the rounds from carry clear: the generator stepped, <c counted, A = <a, the compare's flags (equal: N V C
	// clear, Z set), the return address on the stack; the last one ends before lim (the jsr at L starts before it)
	const int64_t n = s_sl_n;
	const int64_t room = lim - c->cycles - 1;
	if (room < n)
		return;
	const int64_t k = room < 0x7fffffff ? (int64_t)((uint32_t)room / (uint32_t)n) : room / n;
	if (k <= 0)
		return;
	if (s_sl_count)
		dp[s_sl_c] = (uint8_t)(dp[s_sl_c] + (uint8_t)k);
	const uint16_t ret = (uint16_t)(s_sl_pc + 3);
	c->wpage[(uint16_t)(c->s - 2) >> 8][(uint8_t)(c->s - 2)] = (uint8_t)(ret >> 8);
	c->wpage[(uint16_t)(c->s - 1) >> 8][(uint8_t)(c->s - 1)] = (uint8_t)ret;
	c->a = dp[s_sl_a];
	c->cc = (uint8_t)((c->cc & 0xf0) | 0x04);
	uint8_t r1 = dp[s_sl_r1], r2 = dp[s_sl_r2], r3 = dp[s_sl_r3];
	for (int64_t i = 0; i < k; i++) {
		uint8_t a = r3, cf = 0, o;
		for (int j = 0; j < 4; j++) {
			o = a >> 7;
			a = (uint8_t)(a << 1 | cf);
			cf = o;
		}
		a ^= r3;
		cf = a >> 7;
		o = r1 & 1;
		r1 = (uint8_t)(cf << 7 | r1 >> 1);
		cf = o;
		o = r2 & 1;
		r2 = (uint8_t)(cf << 7 | r2 >> 1);
		cf = o;
		r3 = (uint8_t)(cf << 7 | r3 >> 1);
	}
	dp[s_sl_r1] = r1;
	dp[s_sl_r2] = r2;
	dp[s_sl_r3] = r3;
	c->cycles += k * n;
	s_sl_skipped += k * n;
}

static int64_t snd_next_event(void)   // (in sound CPU cycles)
{
	int64_t t = NEVER;
	if (b->nq)
		t = snd_ceil(b->q_t[0]);
	if (s_snd2) {
		const int64_t p = snd_ceil(b->periodic_t);
		if (p < t)
			t = p;
	}
	const int64_t v = via_next();
	return v < t ? v : t;
}

static void snd_events(void)
{
	const int64_t now = s_snd.cycles;
	const int64_t tnow = now * U_SND;
	while (b->nq && b->q_t[0] <= tnow) {
		b->latch[b->q_w[0]] = b->q_v[0];
		b->latch_pending[b->q_w[0]] = 1;
		b->nq--;
		memmove(b->q_t, b->q_t + 1, sizeof(b->q_t[0]) * (size_t)b->nq);
		memmove(b->q_v, b->q_v + 1, (size_t)b->nq);
		memmove(b->q_w, b->q_w + 1, (size_t)b->nq);
		snd_irq_update();
	}
	if (s_snd2)
		while (b->periodic_t <= tnow) {
			b->periodic_t += PERIODIC_T;
			b->firq_periodic = 1;   // irq1_line_assert
			snd_firq_update();
		}
	else
		via_events(now);
}

#ifdef I32_SNDPC
static uint64_t s_sndpc[65536];
static void sndpc_dump(void)
{
	FILE *f = fopen("/tmp/i32snd.txt", "w");
	if (!f)
		return;
	for (int i = 0; i < 65536; i++)
		if (s_sndpc[i])
			fprintf(f, "%04x %llu\n", i, (unsigned long long)s_sndpc[i]);
	fclose(f);
}
#endif

static void snd_run_to(int64_t t)
{
	const int64_t target = snd_ceil(t);
	s_snd_target = target;
	for (;;) {
		snd_events();
		if (s_snd.cycles >= target)
			break;
		int64_t stop = snd_next_event();
		if (stop > target)
			stop = target;
		if (!s_snd2 && stop > s_snd.cycles + CHUNK)   // (the VIA's timers the CPU starts: no other board schedules)
			stop = s_snd.cycles + CHUNK;
		if (stop <= s_snd.cycles)
			stop = s_snd.cycles + 1;
		s_snd_stop = stop;
		s_snd_brk = 0;
		const unsigned pa = snd_prof_enter(RBX_PA_DRV + 1);
#ifdef I32_SNDPC   // (debug: the sound CPU's cycles by pc into /tmp/i32snd.txt at exit)
		while (s_snd.cycles < stop && !s_snd.wait) {
			const uint16_t pc = s_snd.pc;
			const int64_t c0 = s_snd.cycles;
			m6809_step(&s_snd);
			s_sndpc[pc] += (uint64_t)(s_snd.cycles - c0);
		}
#endif
		m6809_run_until(&s_snd, stop);
		snd_prof_leave(pa);
	}
	es_run();
}
// the worker's job: the runs queued (a sync runs the job again: nothing then, as the serial order, where the sound
// board runs only at the lines' ends)
static void snd_job(void)
{
	const unsigned head = __atomic_load_n(&s_snd_head, __ATOMIC_ACQUIRE);
	for (unsigned t = s_snd_tail; t != head; t++) {
		snd_run_to(s_snd_ring[t % SND_RING]);
		__atomic_store_n(&s_snd_tail, t + 1, __ATOMIC_RELEASE);
	}
}

// ---- the frame ----
// the next line from l on whose start does something (line_start: an interrupt line, the screen), or the frame's end
static int next_event_line(int l)
{
	if (l >= b->vt)
		return l;
	int r = b->vt;
	if (b->vis_h >= l && b->vis_h < r)
		r = b->vis_h;
	if (b->scan_armed) {
		const int scan = (int)(V(0x2c) % (unsigned)b->vt);
		if (scan >= l && scan < r)
			r = scan;
	}
	if (s_mach == M_SHOOTTV && ((l + 15) & ~15) < r)
		r = (l + 15) & ~15;
	return r;
}
// m68k_idle's limit: the main CPU's cycles from this slice's start to the next such line (nothing sees the CPU
// before it: the sound board does not read it, no interrupt comes)
static int idle_ext(void)
{
	const int64_t u = main_unit();
	const int e = next_event_line(b->line + 1);
	const int64_t te = b->now + (int64_t)(e - b->line) * line_ticks();
	const int64_t c = main_ceil(te) - b->main_cycles;
	return c > (1 << 30) ? 1 << 30 : (int)c;
}
// the device accesses an idle round may make (m68k_idle): reads without side effects whose value only the main CPU
// or the next frame changes (the video registers, the player ports), the writes that do nothing (the watchdog)
static int idle_pure(uint32_t a, int size, int write)
{
	(void)size;
	a &= 0xffffff;
	if (s_mach == M_TIMEKILL) {
		if (write)
			return (a & ~1u) == 0x058000 || (a & ~1u) == 0x070000;
		return (a >= 0x080000 && a < 0x080080) || (a & ~1u) == 0x040000 || (a & ~1u) == 0x048000 ||
		       (a & ~1u) == 0x050000;
	}
	if (!s_is020) {
		if (write)
			return (a & ~1u) == 0x400000 || (a & ~1u) == 0x200000;
		if (a >= 0x500000 && a < 0x500100)
			return 1;
		a &= ~1u;
		return a == 0x080000 || a == 0x100000 || a == 0x180000 || a == 0x200000 || a == 0x780000;
	}
	if (write)
		return (a & ~3u) == 0x400000;
	if (a >= 0x500000 && a < 0x500100)
		return 1;
	if (s_mach == M_SHOOTTV)
		return 0;
	a &= ~3u;
	return a == 0x080000 || a == 0x100000 || a == 0x180000 || (a == 0x200000 && s_tb != TB_COMBINED);
}

#ifdef I32_MAINPC
// (debug: the main CPU's cycles by pc for the frames I32_PCF=from,to into /tmp/i32main.txt at exit, run an
// instruction at a time without the idle skip in those frames; every frame's executed main CPU cycles, blits and
// host time of the blits into /tmp/i32frames.txt)
#include <time.h>
#define MPC_SLOTS (1u << 23)
static uint64_t *s_mainpc;
static int s_dbg_frame, s_pcf_from = -1, s_pcf_to = -1;
static uint64_t s_f_cyc;
static FILE *s_ff;
static uint64_t dbg_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}
static void mainpc_dump(void)
{
	if (s_ff)
		fclose(s_ff);
	s_ff = NULL;
	if (!s_mainpc)
		return;
	FILE *f = fopen("/tmp/i32main.txt", "w");
	for (uint32_t i = 0; f && i < MPC_SLOTS; i++)
		if (s_mainpc[i])
			fprintf(f, "%06x %llu\n", i * 2, (unsigned long long)s_mainpc[i]);
	if (f)
		fclose(f);
	f = fopen("/tmp/i32rom.bin", "wb");   // (the program ROM, big-endian, for a disassembler)
	for (uint32_t i = 0; f && i + 1 < s_rom_size; i += 2) {
		const uint16_t w = *(const uint16_t *)(s_rom + i);
		fputc(w >> 8, f);
		fputc(w & 0xff, f);
	}
	if (f)
		fclose(f);
	free(s_mainpc);
	s_mainpc = NULL;
}
#endif

static void main_run_to(int64_t t)
{
	const int64_t u = main_unit();
	const int64_t tc = main_ceil(t);
	const int64_t n = tc - b->main_cycles;
#ifdef I32_MAINPC
	if (s_pcf_from < 0) {
		const char *e = getenv("I32_PCF");
		s_pcf_from = 0;
		if (e)
			sscanf(e, "%d,%d", &s_pcf_from, &s_pcf_to);
		s_mainpc = calloc(MPC_SLOTS, sizeof(uint64_t));
	}
	if (n > 0 && s_dbg_frame >= s_pcf_from && s_dbg_frame < s_pcf_to) {
		s_m68k_running = 1;
		int64_t done = 0;
		while (done < n) {
			const uint32_t pc = m68k_get_reg(NULL, M68K_REG_PC);
			const int d = m68k_execute(1);
			b->main_cycles += d;
			done += d;
			s_mainpc[(pc >> 1) & (MPC_SLOTS - 1)] += (uint64_t)d;
		}
		s_f_cyc += (uint64_t)done;
		s_m68k_running = 0;
		return;
	}
	if (n > 0 && s_idle) {
		long long sk0, a0, sk1, a1;
		unsigned x, y;
		m68k_idle_stats(s_idle, &sk0, &a0, &x, &y);
		s_m68k_running = 1;
		const int done = m68k_idle_execute(s_idle, (int)n, idle_ext);
		s_m68k_running = 0;
		b->main_cycles += done;
		m68k_idle_stats(s_idle, &sk1, &a1, &x, &y);
		s_f_cyc += (uint64_t)(done - (sk1 - sk0));
		return;
	}
#endif
	if (n > 0) {
		s_m68k_running = 1;
		rbx_prof_set(RBX_PA_DRV + 0);
		const int done = s_idle ? m68k_idle_execute(s_idle, (int)n, idle_ext) : m68k_execute((int)n);
		rbx_prof_set(RBX_PA_DRIVER);
		s_m68k_running = 0;
		b->main_cycles += done;
	}
}

static void line_start(void)
{
	const int line = b->line;
	if (line == b->vis_h) {   // vblank: the screen (VIDEO_UPDATE_BEFORE_VBLANK), then INT1
		b->vblank = 1;
		blit_sync();
		if (s_direct)
			vblank_direct();
		else
			vblank_capture();
		if (s_mach != M_SHOOTTV) {
			b->vint = 1;
			update_irqs();
		}
	}
	if (b->scan_armed && b->vt > 0 && line == (int)(V(0x2c) % (unsigned)b->vt)) {
		V(0x02) |= 0x0004;   // VIDEOINT_SCANLINE
		update_irqs();
	}
	if (s_mach == M_SHOOTTV) {   // gun_interrupt
		if ((line & 0x1f) == 0)
			m68k_bus_set_line(5, 1);
		if ((line & 0x1f) == 16)
			m68k_bus_set_line(6, 1);
	}
}

static void i32_frame(void)
{
	for (;;) {
		if (b->line >= b->vt) {   // (the frame's end: the next one from line 0)
			b->line = 0;
			b->vblank = 0;
			b->frame_start = b->now;
			break;
		}
		line_start();
		const int64_t t = b->now + line_ticks();
		main_run_to(t);
		// the sound board to the line's end; when the main CPU went round an idle loop to the next event line, to that
		// line (the main CPU reads nothing from it before then, and the sound board sees nothing of the lines)
		int64_t ts = t;
		if (s_idle) {
			const int64_t te = b->now + (int64_t)(next_event_line(b->line + 1) - b->line) * line_ticks();
			if (b->main_cycles * main_unit() >= te)
				ts = te;
		}
		if (s_snd_thread) {   // (queued for the worker, which runs it beside the main CPU's next lines)
			if (s_snd_head - __atomic_load_n(&s_snd_tail, __ATOMIC_ACQUIRE) >= SND_RING)
				rbx_aux_sync();
			s_snd_ring[s_snd_head % SND_RING] = ts;
			__atomic_store_n(&s_snd_head, s_snd_head + 1, __ATOMIC_RELEASE);
			rbx_aux_kick();
		} else
			snd_run_to(ts);
		b->now = t;
		b->line++;
	}
	snd_sync();   // (the frame's sound all out)
#ifdef I32_MAINPC
	if (!s_ff)
		s_ff = fopen("/tmp/i32frames.txt", "w");
	if (s_ff)
		fprintf(s_ff, "%d %llu %llu %llu\n", s_dbg_frame + 1, (unsigned long long)s_f_cyc, (unsigned long long)s_f_blits,
		        (unsigned long long)(s_f_blit_ns / 1000));
	s_f_cyc = s_f_blits = s_f_blit_ns = 0;
	s_dbg_frame++;
#endif
	rbx_audio.frame_mhz = (uint32_t)(8000000ull * 1000u / ((uint64_t)b->ht * (uint64_t)b->vt));
}

// ---- init ----
static uint32_t s_rand_seed;
static uint8_t mame_rand8(void)   // (running_machine::rand)
{
	s_rand_seed = 1664525u * s_rand_seed + 1013904223u;
	return (uint8_t)((s_rand_seed >> 16) | (s_rand_seed << 16));
}

static uint32_t nv_size(void) { return s_is020 ? 0x20000 : s_ram_size; }
static uint8_t *nv_base(void) { return s_is020 ? s_nvram32 : s_ram; }

static void i32_reset(void)
{
	snd_sync();
	blit_sync();
	rbx_video_wait_idle();
	memset(b, 0, offsetof(struct i32_state, state_end));
	b->ht = 508;
	b->vt = 262;
	b->vis_w = 384;
	b->vis_h = 240;
	b->intensity = 1.0f;
	b->enable_latch[0] = 1;
	b->enable_latch[1] = s_planes > 1;
	b->periodic_t = PERIODIC_T;
	vram_wait();
	for (uint32_t i = 0; i < s_vram_words; i++)
		s_vram_alloc[i] = 0xff;
	if (s_is020)
		memset(s_ram, 0, s_ram_size);
	memcpy(s_ram, s_rom, 0x80);   // init_program_rom: the vectors (host words both)
	memset(s_palram, 0, s_palram_size);
	for (int i = 0; i < s_pens; i++)
		s_pal[i] = 0;
	b->pal_serial = 1;
	main_map();
	m68k_idle_clear(s_idle);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	m6809_init(&s_snd);
	snd_map();
	m6809_reset(&s_snd);
	if (s_sl_pc) {
		s_snd.idle_pc[0] = s_snd.idle_pc[1] = s_sl_pc;
		s_snd.idle_hook = sl_hook;
	}
	es5506_init(&s_es, 1);
	for (int i = 0; i < 4; i++)
		es5506_set_bank(&s_es, i, s_es_rom[i], s_es_rom[i] ? s_es_size[i] : 0);
	via_reset();
	s_snap_w = 0;
	s_snap_r = NULL;
	s_render_serial = 0;
	s_render_intensity = 1.0f;
}

static int parse_machine(const char *machine, int *m, int *init)
{
	const char *c = strchr(machine, ':');
	const size_t l = c ? (size_t)(c - machine) : strlen(machine);
	*m = -1;
	*init = I_NONE;
	for (int i = 0; i < N_MACHINES; i++)
		if (strlen(s_mnames[i]) == l && !strncmp(machine, s_mnames[i], l))
			*m = i;
	if (c) {
		*init = -1;
		for (int i = 1; i < I_COUNT; i++)
			if (!strcmp(c + 1, s_inames[i]))
				*init = i;
	}
	return *m >= 0 && *init >= 0 && (*init != I_NONE || *m == M_SHOOTTV);
}
static int i32_supported(const char *machine)
{
	int m, i;
	return parse_machine(machine, &m, &i);
}

static void nv_save(void)
{
	if (s_nv_path[0] && b) {
		if (s_mach == M_TOURNY) {   // (the M48T02's RAM after the NVRAM)
			uint8_t *buf = (uint8_t *)malloc(nv_size() + sizeof(s_tk));
			if (buf) {
				memcpy(buf, nv_base(), nv_size());
				memcpy(buf + nv_size(), s_tk, sizeof(s_tk));
				rbx_file_put_now(s_nv_path, buf, nv_size() + (uint32_t)sizeof(s_tk));
				free(buf);
			}
		} else
			rbx_file_put_now(s_nv_path, nv_base(), nv_size());
	}
	s_nv_path[0] = 0;
}

static void i32_exit(void)
{
	if (s_snd_thread)
		rbx_aux_set_job(NULL);   // (syncs first)
	if (s_blit_async)
		rbx_aux2_set_job(NULL);   // (syncs first)
	s_blit_async = 0;
	s_snd_thread = 0;
	rbx_video_wait_idle();
	nv_save();
#ifdef I32_SNDPC
	sndpc_dump();
#endif
#ifdef I32_MAINPC
	mainpc_dump();
#endif
#ifdef I32_BLITSTAT
	bs_dump();
#endif
	if (s_idle && getenv("RBX_I32_IDLESTAT")) {
		long long sk, all;
		unsigned nr, nf;
		m68k_idle_stats(s_idle, &sk, &all, &nr, &nf);
		rbx_log("itech32 idle: %lld of %lld main CPU cycles skipped (%.1f%%), %u recordings, %u failed\n", sk, all,
		        all ? 100.0 * (double)sk / (double)all : 0.0, nr, nf);
		rbx_log("itech32 sound idle at %04x: %lld of %lld sound CPU cycles skipped\n", s_sl_pc, (long long)s_sl_skipped,
		        (long long)s_snd.cycles);
		rbx_log("itech32 sound syncs: %lu (DIPS reads), %lu (latch writes)\n", s_n_dips, s_n_sndw);
	}
	m68k_idle_free(s_idle);
	s_idle = NULL;
	free(s_snaps);
	s_snaps = NULL;
	s_snap_r = NULL;
	free(s_vram_alloc);
	s_vram_alloc = NULL;
	s_plane[0] = s_plane[1] = NULL;
	free(s_ram);
	free(s_nvram32);
	free(s_palram);
	free(s_pal);
	s_ram = s_nvram32 = s_palram = NULL;
	s_pal = NULL;
	free(b);
	b = NULL;
}

static int i32_init(const rbx_game *g)
{
	int m, init;
	if (!parse_machine(g->machine, &m, &init)) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	static const char *const prof_names[5] = { "68000/68EC020", "6809", "ES5506", "blitter", "vblank copy" };
	rbx_prof_name(RBX_PA_DRV, prof_names, 5);
	s_mach = m;
	s_init = init;
	s_is020 = m >= M_SFTM;
	s_snd2 = s_is020;
	s_pens = m == M_TIMEKILL ? 8192 : 32768;
	// the inits: the VRAM, the planes, the protection, the handlers they install
	s_vram_height = m == M_TIMEKILL ? 512 : 1024;
	s_planes = 1;
	s_tb = TB_NONE;
	s_color_swap = 0;
	s_prot_addr = 0;
	s_prot_fixed = 0;
	switch (init) {
	case I_TIMEKILL: s_planes = 2; break;
	case I_WCBOWL: s_tb = TB_WCBOWL; break;
	case I_WCBOWLJ: s_tb = TB_WCBOWLJ; break;
	case I_SFTM: s_prot_addr = 0x7a6a; s_color_swap = 1; break;
	case I_SFTM110: s_prot_addr = 0x7a66; s_color_swap = 1; break;
	case I_SHUFSHOT: case I_WCBOWLT: s_prot_addr = 0x111a; s_color_swap = 1; s_tb = TB_4BIT; break;
	case I_WCBOWLN: s_prot_addr = 0x1116; s_color_swap = 1; s_tb = TB_4BIT; break;
	case I_AAMA: case I_AAMAT: s_prot_addr = 0x112f; s_planes = 2; s_tb = TB_4BIT; break;
	case I_GT2KP: s_prot_addr = 0x112f; s_planes = 2; s_tb = TB_4BIT; s_prot_fixed = 0x00010000; break;
	case I_GTCLASSCP: s_prot_addr = 0x112f; s_planes = 2; s_tb = TB_4BIT; s_prot_fixed = 0x00008000; break;
	case I_GT3D: s_prot_addr = 0x112f; s_planes = 2; s_tb = TB_8BIT; break;
	case I_GT3DL: s_prot_addr = 0x112f; s_planes = 2; s_tb = TB_COMBINED; break;
	case I_S_VER: s_prot_addr = 0x112f; s_planes = 2; s_tb = TB_SVER; break;
	case I_PUBBALL: s_planes = 2; s_color_swap = 1; s_tb = TB_4BIT; break;
	default: break;
	}
	if (m == M_SHOOTTV) {   // (shoottv_map: color_w<0> at 0x300003, <1> at 0x380003)
		s_planes = 2;
		s_color_swap = 1;
	}
	s_vram_mask = (uint32_t)(VRAM_WIDTH * s_vram_height - 1);
	s_vram_ymask = (uint32_t)(s_vram_height - 1);
	s_rom = rbx_region("maindata", &s_rom_size);
	s_srom = rbx_region("soundcpu", &s_srom_size);
	s_grom = rbx_region("grom", &s_grom_size);
	if (!s_rom || s_rom_size < 0x80 || !s_srom || s_srom_size < 0x10000 || !s_grom || !s_grom_size) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const char *const esn[4] = { "ensoniq.0", "ensoniq.1", "ensoniq.2", "ensoniq.3" };
	for (int i = 0; i < 4; i++)
		s_es_rom[i] = rbx_region_opt(esn[i], &s_es_size[i]);
	b = calloc(1, sizeof(*b));
	s_vram_words = (uint32_t)VRAM_WIDTH * (uint32_t)(s_vram_height + 16) * 2;
	s_vram_alloc = (uint16_t *)malloc(s_vram_words * 2);
	s_ram_size = m == M_TIMEKILL ? 0x4000 : m == M_BLOODSTM ? 0x10000 : 0x8000;
	s_ram = (uint8_t *)calloc(1, s_ram_size);
	s_nvram32 = s_is020 ? (uint8_t *)calloc(1, 0x20000) : NULL;
	s_palram_size = m == M_TIMEKILL ? 0x8000 : 0x20000;
	s_palram = (uint8_t *)calloc(1, s_palram_size);
	s_pal = (uint32_t *)calloc(32768, sizeof(uint32_t));
	s_snaps = (snap_t *)calloc(2, sizeof(snap_t));
	if (!b || !s_vram_alloc || !s_ram || (s_is020 && !s_nvram32) || !s_palram || !s_pal || !s_snaps) {
		rbx_fail("%s: out of memory", g->set);
		i32_exit();
		return -1;
	}
	s_plane[0] = s_vram_alloc + 8 * VRAM_WIDTH;
	s_plane[1] = s_vram_alloc + (uint32_t)VRAM_WIDTH * (uint32_t)(s_vram_height + 16) + 8 * VRAM_WIDTH;
	if (rbx_audio_setup_stereo(16000000 / OUT_PERIOD) || rbx_video_setup(MAXW, MAXH, s_pens)) {
		rbx_fail("%s: out of memory", g->set);
		i32_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);   // (the main CPU's ROM in host words)
	if (!getenv("RBX_I32_NOIDLE")) {
		s_idle = m68k_idle_new(idle_pure);
		if (s_idle)   // (the program ROM: left mapped while a round is recorded)
			m68k_idle_const(s_idle, m == M_TIMEKILL ? 0x100000 : 0x800000, m == M_TIMEKILL ? 0x17ffff : 0xffffff);
	}
	// ports
	static const char *const pn[4] = { "P1", "P2", "P3", "P4" };
	for (int i = 0; i < 4; i++)
		s_p[i] = rbx_port_find(pn[i]);
	s_p[4] = -1;
	for (int i = 0; i < MAX_PORTS; i++)
		s_pmask[i] = 0xffffffffu;
	if (g->ports && g->fields)
		for (int i = 0; i < MAX_PORTS && g->ports[i].tag; i++) {
			const int p = rbx_port_find(g->ports[i].tag);
			if (p < 0 || p >= MAX_PORTS)
				continue;
			uint32_t m = 0;
			for (int f = 0; f < g->ports[i].count; f++)
				m |= g->fields[g->ports[i].first + f].mask;
			s_pmask[p] = m;
		}
	s_dips = rbx_port_find("DIPS");
	s_extra = rbx_port_find("EXTRA");
	s_system = rbx_port_find("SYSTEM");
	s_trackx[0] = rbx_port_find("TRACKX1");
	s_trackx[1] = rbx_port_find("TRACKX2");
	s_tracky[0] = rbx_port_find("TRACKY1");
	s_tracky[1] = rbx_port_find("TRACKY2");
	s_gunx[0] = rbx_port_find("GUNX1");
	s_gunx[1] = rbx_port_find("GUNX2");
	s_guny[0] = rbx_port_find("GUNY1");
	s_guny[1] = rbx_port_find("GUNY2");
	if (s_is020 && m != M_SHOOTTV) {
		s_vbl_mask = 0x00040000;
		s_spec_mask = 0x00080000;
	} else {
		s_vbl_mask = 0x0004;
		s_spec_mask = 0x0008;
	}
	// the NVRAM: the file, else nvram_init's random bytes (the 68000's from 0x80: its vectors come from the ROM)
	s_rand_seed = 0x9d14abd7u;
	memset(s_tk, 0, sizeof(s_tk));
	{
		uint8_t *nv = nv_base();
		for (uint32_t i = s_is020 ? 0 : 0x80; i < nv_size(); i++)
			nv[i ^ M68K_BYTE_XOR] = mame_rand8();
		// (the M48T02's clock registers: a fixed date, 2000-01-01 00:00:00, a Saturday)
		s_tk[0x7f9] = 0x00; s_tk[0x7fa] = 0x00; s_tk[0x7fb] = 0x00; s_tk[0x7fc] = 0x07;
		s_tk[0x7fd] = 0x01; s_tk[0x7fe] = 0x01; s_tk[0x7ff] = 0x00;
	}
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t *buf = (uint8_t *)malloc(nv_size() + sizeof(s_tk));
				if (buf) {
					const size_t n = fread(buf, 1, nv_size() + sizeof(s_tk), f);
					if (n >= nv_size()) {
						memcpy(nv_base(), buf, nv_size());
						if (n == nv_size() + sizeof(s_tk))
							memcpy(s_tk, buf + nv_size(), sizeof(s_tk));
					}
					free(buf);
				}
				fclose(f);
			}
		}
	}
	sl_find();
	// (the 68000's RAM is the NVRAM: i32_reset puts the vectors back over it, as init_program_rom before the load)
	i32_reset();
	s_direct = !getenv("RBX_I32_SNAPCOPY");
	s_band_next = BANDS;
	s_band_left = 0;
	s_vram_busy = 0;
	s_bq_head = s_bq_tail = 0;
	s_blit_async = !getenv("RBX_I32_NOBLITTHREAD");
	if (s_blit_async) {   // (CPU2 on the Vita, below the light render thread: CPU1 has the sound board's worker)
		rbx_aux2_set_job(blit_job);
		rbx_aux2_set_alone(RBX_AUX2_BY_RENDER);
		rbx_aux2_set_spin(200);   // (a frame's blits come in bursts)
	}
	s_snd_thread = !getenv("RBX_I32_NOSNDTHREAD");
	if (s_snd_thread) {
		rbx_aux_set_job(snd_job);
		rbx_aux_set_spin(300);   // (a job a line)
	}
	return 0;
}

// ---- save state ----
static int i32_state(void *ctx, int load)
{
	snd_sync();
	blit_sync();
	int rc = 0;
	if (load) {
		rbx_video_wait_idle();
		vram_wait();
	}
	rc |= rbx_state_io(ctx, "itech32", b, (uint32_t)offsetof(struct i32_state, state_end));
	rc |= rbx_state_io(ctx, "i32_vram", s_vram_alloc, s_vram_words * 2);
	rc |= rbx_state_io(ctx, "i32_ram", s_ram, s_ram_size);
	if (s_nvram32)
		rc |= rbx_state_io(ctx, "i32_nv", s_nvram32, 0x20000);
	rc |= rbx_state_io(ctx, "i32_pal", s_palram, s_palram_size);
	rc |= rbx_state_io(ctx, "i32_tk", s_tk, sizeof(s_tk));
	{
		const uint32_t csize = m68k_context_size();
		uint8_t *cpu = (uint8_t *)malloc(csize);
		if (!cpu)
			return -1;
		if (!load)
			m68k_get_context(cpu);
		uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
		rc |= rbx_state_io(ctx, "i32_m68k", cpu, csize);
		rc |= rbx_state_io(ctx, "i32_irq", irq, sizeof(irq));
		if (!rc && load) {
			m68k_set_context(cpu);
			m68k_bus_set_irq_pending(irq[0]);
			m68k_bus_cur->irq_asserted = irq[1];
			m68k_bus_update_irq();
		}
		free(cpu);
	}
	rc |= rbx_state_io(ctx, "i32_snd", &s_snd, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "i32_es", &s_es, ES5506_STATE_SIZE);
	es5506_state_loaded(&s_es);   // (after a save too: harmless)
	if (rc)
		return -1;
	if (load) {
		for (uint32_t i = 0; i < (uint32_t)s_pens; i++)
			pal_update(i);
		snd_map();
		s_snap_r = NULL;
		s_render_serial = 0;
		m68k_idle_clear(s_idle);
	}
	return 0;
}
static int i32_save(void *ctx) { return i32_state(ctx, 0); }
static int i32_load(void *ctx) { return i32_state(ctx, 1); }

const rbx_driver rbx_drv_itech32 = { "Incredible Technologies 32-bit", i32_init, i32_exit, i32_reset, i32_frame,
                                     i32_save, i32_load, i32_supported, i32_render, NULL };
