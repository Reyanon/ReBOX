/*  Incredible Technologies / Strata 8-bit blitter system (Wheel of Fortune, Grudge Match, Strata Bowling, Golden Tee
    Golf I / II, Golden Par Golf, Poker Dice, Hot Shots Tennis, Arlington Horse Racing, Peggle, Neck-N-Neck, Rim
    Rockin' Basketball, Ninja Clowns). Ported from MAME 0.289 src/mame/itech/itech8.cpp, itech8_v.cpp, itech8.h
    (BSD-3-Clause, copyright-holders: Aaron Giles), with the parts of src/devices/video/tms34061.cpp (BSD-3-Clause,
    copyright-holders: Zsolt Vasvari, Aaron Giles), video/tlc34076.cpp (BSD-3-Clause, copyright-holders: Philip
    Bennett), machine/6522via.cpp (BSD-3-Clause, copyright-holders: Peter Trauner, Mathis Rosenhauer; the ports, the
    timers and the interrupt flags) and machine/ticket.cpp (BSD-3-Clause, copyright-holders: Aaron Giles) the boards
    use. The 6821 PIA is machine/pia6821.c.
    This file is part of ReBOX. GPL-2.0-or-later.

    Main board: a 68B09 at 2 MHz (Rim Rockin' Basketball: an HD63C09 at 3 MHz, Ninja Clowns: a 68000 at 12 MHz), a
    TMS34061 video controller over 256 KB of VRAM and as much latch RAM (the upper nibble of a write), the ITV4400
    blitter drawing from the GROMs (RLE, flips, nibble shift, transparency), a 6-bit RAMDAC (TLC34076; Grudge Match:
    two 16-colour TMS34070s loaded from VRAM). NMI at vblank, IRQ from the TMS34061's line interrupt, FIRQ when a
    blit ends. Sound board: a 68B09 at 2 MHz with a YM2203 + OKI (Wheel of Fortune style), a YM2608B (Grudge Match),
    a YM3812 + OKI + 6821 PIA (Hot Shots Tennis style) or a YM3812 + OKI + 6522 VIA (the separate sound board).
    The screen is captured line by line as MAME's partial updates draw it (page flips and the TMS34061's display
    registers during the frame), into one of two snapshots the render thread draws from.
    Not done: the Slick Shot / Dyno Bop / Super Strike Bowling sensor boards (their Z80 and the puck model), the
    ticket and coin counters' outputs.
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"
#include "../../cpu/hd6309/hd6309.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/pia6821.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// time in 12 MHz ticks
#define FRAME 200000                  // set_refresh_hz(60)
#define HTOTAL 512                    // set_size(512, 263)
#define VTOTAL 263
#define VIS_LINES 240                 // visible lines 0..239, vblank from line 240
#define SLICE 760                     // the CPUs' lockstep: about a line
#define U_SND 6                       // the sound 68B09 at 2 MHz (8 MHz XTAL / 4), its VIA at the same clock
#define U_TICKET 2400000              // the ticket dispenser's 200 ms
#define OKI_CLOCK 1000000
#define NEVER INT64_MAX
#define VRAM_SIZE 0x40000
#define VRAM_MASK (VRAM_SIZE - 1)
#define VPAD 256                      // (MAME allocates the VRAM with 256 bytes either side)
#define PAL_BLACK 256                 // (a pen past the RAMDAC's: a blanked line)
#define CHUNK 16                      // (a CPU's run stops this often to see events it scheduled itself)

enum { CPU_6809, CPU_6309, CPU_68K };
enum { MAP_HI, MAP_LO, MAP_GRMATCH, MAP_RIMROCKN, MAP_GTG2, MAP_NINCLOWN };
enum { SND_2203, SND_2608, SND_3812, SND_3812EXT };
enum { SCR_2LAYER, SCR_2PAGE, SCR_2PAGE_LARGE, SCR_GRMATCH };

typedef struct {
	const char *name;
	uint8_t cpu, map, snd, scr;
	int16_t min_x, max_x;
} machine_t;
static const machine_t s_machines[] = {
	{ "wfortune", CPU_6809, MAP_HI, SND_2203, SCR_2LAYER, 0, 255 },
	{ "grmatch", CPU_6809, MAP_GRMATCH, SND_2608, SCR_GRMATCH, 0, 399 },
	{ "stratab_hi", CPU_6809, MAP_HI, SND_2203, SCR_2LAYER, 0, 255 },
	{ "stratab_lo", CPU_6809, MAP_LO, SND_2203, SCR_2LAYER, 0, 255 },
	{ "slikshot_lo_noz80", CPU_6809, MAP_LO, SND_2203, SCR_2PAGE, 0, 255 },
	{ "hstennis_hi", CPU_6809, MAP_HI, SND_3812, SCR_2PAGE_LARGE, 0, 399 },
	{ "hstennis_lo", CPU_6809, MAP_LO, SND_3812, SCR_2PAGE_LARGE, 0, 399 },
	{ "rimrockn", CPU_6309, MAP_RIMROCKN, SND_3812EXT, SCR_2PAGE_LARGE, 24, 375 },
	{ "ninclown", CPU_68K, MAP_NINCLOWN, SND_3812EXT, SCR_2PAGE_LARGE, 64, 423 },
	{ "gtg2", CPU_6809, MAP_GTG2, SND_3812EXT, SCR_2LAYER, 0, 255 },
};
#define N_MACHINES ((int)(sizeof(s_machines) / sizeof(s_machines[0])))
// the driver inits: the CPU bank inverted, the visible area (machine_reset)
static const struct { const char *name; uint8_t invbank; int16_t min_x, max_x; } s_inits[] = {
	{ "invbank", 1, -1, -1 }, { "hstennis", 0, 0, 375 }, { "arligntn", 1, 16, 389 }, { "peggle", 0, 18, 367 },
	{ "neckneck", 0, 8, 375 },
};
#define N_INITS ((int)(sizeof(s_inits) / sizeof(s_inits[0])))

static const machine_t *s_mach;
static int s_bankxor, s_min_x, s_vis_w;
static uint8_t *s_rom, *s_srom, *s_grom, *s_oki_rom;
static uint32_t s_rom_size, s_srom_size, s_grom_size, s_oki_size;
static int s_port40, s_port60, s_port80, s_port16x[5], s_port_p1, s_port_p2, s_port_an[4];
static int s_special_port;
static uint32_t s_special_mask;
static char s_nv_path[512];

// TMS34061 registers
enum {
	T_HORENDSYNC, T_HORENDBLNK, T_HORSTARTBLNK, T_HORTOTAL, T_VERENDSYNC, T_VERENDBLNK, T_VERSTARTBLNK, T_VERTOTAL,
	T_DISPUPDATE, T_DISPSTART, T_VERINT, T_CONTROL1, T_CONTROL2, T_STATUS, T_XYOFFSET, T_XYADDRESS, T_DISPADDRESS,
	T_VERCOUNTER, T_REGCOUNT
};

// the 6522 VIA (the parts the sound board uses)
typedef struct {
	uint8_t out_a, ddr_a, out_b, ddr_b, in_a, in_b, pcr, acr, ier, ifr;
	uint8_t t1ll, t1lh, t2ll, t2lh, t2cl, t2ch, t1_active, t2_active, t1_pb7, sr;
	int64_t t1_end, t2_end, time1, time2;   // (sound CPU cycles)
} via_t;

static struct it_state {
	uint8_t nvram[0x4000];            // (6809: 0x2000 bytes at 0x2000; 68000: 0x4000 at 0)
	uint8_t snd_ram[0x800];
	// main board
	int64_t now, frame_start;
	int64_t nmi_off_t, tms_t, blit_t, pal_t;
	uint8_t bank, grom_bank, blitter_int, tms34061_int, periodic_int, pia_porta_data, pia_portb_data;
	uint8_t blitter_data[16], blit_in_progress, page_select;
	uint32_t fetch_offset;
	uint8_t fetch_rle_count, fetch_rle_value, fetch_rle_literal;
	uint8_t palcontrol, xscroll;
	uint32_t gpal[32];                // (Grudge Match: the TMS34070s, latched each line)
	int64_t m68k_cycles;              // (the 68000's clocks before the run in progress)
	// TMS34061
	uint16_t regs[T_REGCOUNT], xmask;
	uint8_t yshift, latchdata;
	uint32_t shiftreg;                // (offset in VRAM)
	// TLC34076
	uint8_t tlc_regs[16], tlc_pal[3][256], tlc_data[3], tlc_readindex, tlc_writeindex;
	// ticket dispenser
	uint8_t ticket_power;
	int64_t ticket_on;
	// sound board
	int64_t snd_base;                 // (the sound CPU's cycle 0 in ticks)
	int64_t ym_done;                  // (sound CPU cycles the YM has been given)
	uint8_t latch, latch_pending, ym_irq, via_irq;
	int nq;
	int64_t q_t[16];
	uint8_t q_v[16];
	via_t via;
	pia6821_t pia;
	// partial updates
	int drawn;                        // (the lines captured into the snapshot this frame)
	uint32_t oki_acc;
	int32_t oki_hold;
	uint8_t state_end;
} *b;

static uint8_t *s_vram_alloc, *s_latch_alloc;
static uint8_t *s_vram, *s_latchram;   // (VPAD bytes in)

// a snapshot: the bytes of each visible line its screen mode reads, and the palette
typedef struct {
	uint8_t blank[VIS_LINES];
	uint8_t a[VIS_LINES][256], c[VIS_LINES][256];
	uint32_t pal[256];
	uint32_t gpal[32];                // (Grudge Match: the two TMS34070s)
} snap_t;
static snap_t *s_snaps;               // [2]
static int s_snap_w;                  // (the one the emulation fills; the render draws the other)
static const snap_t *s_snap_r;

static m6809_t s_m09, s_snd;
static hd6309_t s_h09;
static okim6295_t s_oki;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int s_brk;                     // (an event was scheduled before the end of the running CPU's run)
static int s_m68k_running;            // (inside m68k_execute: its cycles count)
static int64_t s_run_stop;

static void main_update_irq_lines(int periodic, int tms, int blitter);

// ---- time ----
static inline int64_t main_unit(void) { return s_mach->cpu == CPU_6809 ? 6 : s_mach->cpu == CPU_6309 ? 4 : 1; }
static inline int64_t main_cycles(void)
{
	switch (s_mach->cpu) {
	case CPU_6809: return s_m09.cycles;
	case CPU_6309: return s_h09.cycles;
	default: return b->m68k_cycles + (s_m68k_running ? m68k_cycles_run() : 0);
	}
}
static inline int64_t main_time(void) { return main_cycles() * main_unit(); }
static inline int64_t snd_time(void) { return b->snd_base + s_snd.cycles * U_SND; }

// the position (v, h) of the frame starting at fs, in ticks: (v * 512 + h) * 200000 / 134656
static inline int64_t pos_time(int v, int h) { return ((int64_t)v * HTOTAL + h) * 3125 / 2104; }
static int vpos_at(int64_t t)
{
	int64_t d = t - b->frame_start;
	if (d < 0)
		d = 0;
	int v = (int)(d * VTOTAL / FRAME);
	return v < VTOTAL ? v : VTOTAL - 1;
}
// screen_device::time_until_pos: the next time the beam is at (v, h)
static int64_t next_pos_time(int64_t now, int v, int h)
{
	v %= VTOTAL;
	int64_t t = b->frame_start + pos_time(v, h);
	while (t <= now)
		t += FRAME;
	while (t - FRAME > now)
		t -= FRAME;
	return t;
}
static void main_schedule(int64_t *slot, int64_t t)
{
	*slot = t;
	if (t < s_run_stop) {
		s_brk = 1;
		if (s_mach->cpu == CPU_68K)
			m68k_end_timeslice();
	}
}

// ---- TLC34076 ----
static inline uint8_t pal6(uint8_t v) { v &= 0x3f; return (uint8_t)((v << 2) | (v >> 4)); }
static void tlc_reset(void)
{
	static const uint8_t init[16] = { 0, 0, 0xff, 0, 0, 0, 0, 0, 0x03, 0x00, 0x3f, 0x2d, 0x00, 0, 0x00, 0x00 };
	memcpy(b->tlc_regs, init, sizeof(init));
}
static uint32_t tlc_pen(int i)
{
	if ((i & b->tlc_regs[2]) != i)
		return 0;
	return (uint32_t)pal6(b->tlc_pal[0][i]) << 16 | (uint32_t)pal6(b->tlc_pal[1][i]) << 8 | pal6(b->tlc_pal[2][i]);
}
static uint8_t tlc_read(int offset)
{
	offset &= 0x0f;
	uint8_t result = b->tlc_regs[offset];
	if (offset == 1) {
		if (b->tlc_readindex == 0)
			for (int i = 0; i < 3; i++)
				b->tlc_data[i] = b->tlc_pal[i][b->tlc_regs[3]];
		result = b->tlc_data[b->tlc_readindex++];
		if (b->tlc_readindex == 3) {
			b->tlc_readindex = 0;
			b->tlc_regs[3]++;
		}
	}
	return result;
}
static void tlc_write(int offset, uint8_t data)
{
	offset &= 0x0f;
	b->tlc_regs[offset] = data;
	switch (offset) {
	case 0: b->tlc_writeindex = 0; break;
	case 1:
		b->tlc_data[b->tlc_writeindex++] = data;
		if (b->tlc_writeindex == 3) {
			for (int i = 0; i < 3; i++)
				b->tlc_pal[i][b->tlc_regs[0]] = b->tlc_data[i];
			b->tlc_writeindex = 0;
			b->tlc_regs[0]++;
		}
		break;
	case 3: b->tlc_readindex = 0; break;
	case 15: tlc_reset(); break;
	}
}

// ---- the screen, captured as MAME's partial updates draw it ----
// grmatch_state::palette_update: a timer at the start of every line
static void grmatch_palette(void)
{
	if (!(b->palcontrol & 0x80))
		return;
	const uint32_t page_offset = (((uint32_t)b->regs[T_DISPSTART] << 6) & VRAM_MASK & 0x0ffff) | b->xscroll;
	for (int page = 0; page < 2; page++) {
		const uint8_t *base = &s_vram[(page * 0x20000 + page_offset) & VRAM_MASK];
		for (int x = 0; x < 16; x++) {
			const uint8_t d0 = base[x * 2], d1 = base[x * 2 + 1];
			b->gpal[page * 16 + x] = (uint32_t)((d0 & 15) * 0x11) << 16 | (uint32_t)(((d1 >> 4) & 15) * 0x11) << 8 |
			                         (uint32_t)((d1 & 15) * 0x11);
		}
	}
}

static void capture_lines(int y1)   // (lines drawn up to y1, excluded)
{
	if (y1 > VIS_LINES)
		y1 = VIS_LINES;
	if (b->drawn >= y1)
		return;
	snap_t *s = &s_snaps[s_snap_w];
	const int blanked = (~b->regs[T_CONTROL2] >> 13) & 1;
	const uint32_t dispstart = ((uint32_t)b->regs[T_DISPSTART] << 6) & VRAM_MASK;
	for (int y = b->drawn; y < y1; y++) {
		s->blank[y] = (uint8_t)blanked;
		if (blanked)
			continue;
		switch (s_mach->scr) {
		case SCR_2LAYER: {
			const uint32_t po = dispstart & 0x0ffff;
			memcpy(s->a[y], &s_vram[(0x00000 + po + (uint32_t)y * 256) & VRAM_MASK], 256);
			memcpy(s->c[y], &s_vram[(0x20000 + po + (uint32_t)y * 256) & VRAM_MASK], 256);
			break;
		}
		case SCR_2PAGE: {
			const uint32_t po = ((uint32_t)(b->page_select & 0x80) << 10) | (dispstart & 0x0ffff);
			memcpy(s->a[y], &s_vram[(po + (uint32_t)y * 256) & VRAM_MASK], 256);
			break;
		}
		case SCR_2PAGE_LARGE: {
			const uint32_t po = ((uint32_t)(~b->page_select & 0x80) << 10) | (dispstart & 0x0ffff);
			const uint32_t o = (po + (uint32_t)y * 256) & VRAM_MASK;
			memcpy(s->a[y], &s_vram[o], 256);
			memcpy(s->c[y], &s_latchram[o], 256);
			break;
		}
		default: {   // grmatch
			const uint32_t po = (dispstart & 0x0ffff) | b->xscroll;
			const uint32_t o = (po + (uint32_t)y * 256) & 0xffff;
			memcpy(s->a[y], &s_vram[0x00000 + o], 256);
			memcpy(s->c[y], &s_vram[0x20000 + o], 256);
			break;
		}
		}
	}
	b->drawn = y1;
}

// screen().update_partial(screen().vpos()): the lines up to the beam's, included
static void update_partial(void)
{
	const int v = vpos_at(main_time());
	if (v < VIS_LINES)
		capture_lines(v + 1);
}

static void vblank_capture(void)
{
	capture_lines(VIS_LINES);
	snap_t *s = &s_snaps[s_snap_w];
	for (int i = 0; i < 256; i++)
		s->pal[i] = tlc_pen(i);
	memcpy(s->gpal, b->gpal, sizeof(s->gpal));
	rbx_video_wait_idle();
	s_snap_r = s;
	s_snap_w ^= 1;
	rbx_video_frame_done();
}

static void it_render(void)
{
	const snap_t *s = s_snap_r;
	if (!s)
		return;
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = s->pal[i];
	for (int i = 0; i < 32; i++)
		rbx_video.palette[257 + i] = s->gpal[i];
	rbx_video.palette[PAL_BLACK] = 0;
	const int x0 = s_min_x, w = s_vis_w;
	for (int y = 0; y < VIS_LINES; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		if (s->blank[y]) {
			for (int x = 0; x < w; x++)
				d[x] = PAL_BLACK;
			continue;
		}
		const uint8_t *a = s->a[y], *c = s->c[y];
		switch (s_mach->scr) {
		case SCR_2LAYER:
			for (int x = 0; x < w; x++) {
				const uint8_t p0 = a[x0 + x] & 0x0f;
				d[x] = p0 ? p0 : c[x0 + x];
			}
			break;
		case SCR_2PAGE:
			for (int x = 0; x < w; x++)
				d[x] = a[x0 + x];
			break;
		case SCR_2PAGE_LARGE:   // (x0 even on every board)
			for (int x = 0; x < w; x += 2) {
				const uint8_t l = c[(x0 + x) >> 1], v = a[(x0 + x) >> 1];
				d[x] = (uint16_t)((l & 0xf0) | (v >> 4));
				if (x + 1 < w)
					d[x + 1] = (uint16_t)(((l << 4) & 0xf0) | (v & 0x0f));
			}
			break;
		default:
			for (int x = 0; x < w; x += 2) {
				const uint8_t p0 = a[(x0 + x) >> 1], p2 = c[(x0 + x) >> 1];
				d[x] = (uint16_t)(257 + ((p0 & 0xf0) ? (p0 >> 4) : 16 + (p2 >> 4)));
				if (x + 1 < w)
					d[x + 1] = (uint16_t)(257 + ((p0 & 0x0f) ? (p0 & 0x0f) : 16 + (p2 & 0x0f)));
			}
			break;
		}
	}
}

// ---- TMS34061 ----
static void tms_update_interrupts(void)
{
	const int state = (b->regs[T_STATUS] & 1) && (b->regs[T_CONTROL1] & 0x0400);
	main_update_irq_lines(-1, state, -1);
}

static void tms_register_w(int offset, uint8_t data)
{
	const int regnum = offset >> 2;
	if (regnum <= T_DISPSTART || regnum == T_CONTROL2)
		update_partial();
	if (regnum < T_REGCOUNT) {
		if (offset & 2)
			b->regs[regnum] = (uint16_t)((b->regs[regnum] & 0x00ff) | (data << 8));
		else
			b->regs[regnum] = (uint16_t)((b->regs[regnum] & 0xff00) | data);
	}
	switch (regnum) {
	case T_VERINT: {
		int scanline = (int)b->regs[T_VERINT] - (int)b->regs[T_VERENDBLNK];
		if (scanline < 0)
			scanline += b->regs[T_VERTOTAL];
		if (scanline < 0)
			scanline = 0;
		main_schedule(&b->tms_t, next_pos_time(main_time(), scanline, b->regs[T_HORSTARTBLNK]));
		break;
	}
	case T_XYOFFSET:
		switch (b->regs[T_XYOFFSET] & 0xff) {
		case 0x01: b->yshift = 2; break;
		case 0x02: b->yshift = 3; break;
		case 0x04: b->yshift = 4; break;
		case 0x08: b->yshift = 5; break;
		case 0x10: b->yshift = 6; break;
		case 0x20: b->yshift = 7; break;
		case 0x40: b->yshift = 8; break;
		case 0x80: b->yshift = 9; break;
		}
		b->xmask = (uint16_t)((1 << b->yshift) - 1);
		break;
	case T_CONTROL1:
		tms_update_interrupts();
		break;
	}
}

static uint8_t tms_register_r(int offset)
{
	const int regnum = offset >> 2;
	uint16_t result = regnum < T_REGCOUNT ? b->regs[regnum] : 0xffff;
	if (regnum == T_STATUS) {
		b->regs[T_STATUS] = 0;
		tms_update_interrupts();
	} else if (regnum == T_VERCOUNTER) {
		const int vt = b->regs[T_VERTOTAL] ? b->regs[T_VERTOTAL] : 1;
		result = (uint16_t)((vpos_at(main_time()) + b->regs[T_VERENDBLNK]) % vt);
	}
	return (uint8_t)((offset & 2) ? (result >> 8) : result);
}

static void tms_adjust_xyaddress(int offset)
{
	uint16_t *xy = &b->regs[T_XYADDRESS];
	const uint16_t xm = b->xmask, ys = (uint16_t)(1u << b->yshift);
	switch (offset & 0x1e) {
	case 0x00: break;
	case 0x02: (*xy)++; break;
	case 0x04: (*xy)--; break;
	case 0x06: *xy &= (uint16_t)~xm; break;
	case 0x08: *xy += ys; break;
	case 0x0a: *xy = (uint16_t)((*xy & ~xm) | ((*xy + 1) & xm)); *xy += ys; break;
	case 0x0c: *xy = (uint16_t)((*xy & ~xm) | ((*xy - 1) & xm)); *xy += ys; break;
	case 0x0e: *xy &= (uint16_t)~xm; *xy += ys; break;
	case 0x10: *xy -= ys; break;
	case 0x12: *xy = (uint16_t)((*xy & ~xm) | ((*xy + 1) & xm)); *xy -= ys; break;
	case 0x14: *xy = (uint16_t)((*xy & ~xm) | ((*xy - 1) & xm)); *xy -= ys; break;
	case 0x16: *xy &= (uint16_t)~xm; *xy -= ys; break;
	case 0x18: *xy &= xm; break;
	case 0x1a: (*xy)++; *xy &= xm; break;
	case 0x1c: (*xy)--; *xy &= xm; break;
	case 0x1e: *xy = 0; break;
	}
}

static uint32_t tms_xy_offs(int offset)
{
	uint32_t pixeloffs = b->regs[T_XYADDRESS];
	if (offset)
		tms_adjust_xyaddress(offset);
	pixeloffs |= (uint32_t)(b->regs[T_XYOFFSET] & 0x0f00) << 8;
	return pixeloffs & VRAM_MASK;
}

static uint32_t tms_row_offs(int col)
{
	uint32_t offs = (uint32_t)col << 8;
	if (b->regs[T_CONTROL2] & 0x0040)
		offs |= (uint32_t)(b->regs[T_CONTROL2] & 3) << 16;
	return offs & VRAM_MASK;
}

static void tms_write(int col, int func, uint8_t data)
{
	switch (func) {
	case 0: case 2: tms_register_w(col, data); break;
	case 1: {
		const uint32_t o = tms_xy_offs(col);
		s_vram[o] = data;
		s_latchram[o] = b->latchdata;
		break;
	}
	case 3: {
		uint32_t offs = ((0xffu << 8) | (uint32_t)col) & VRAM_MASK;
		if (b->regs[T_CONTROL2] & 0x0040)
			offs |= (uint32_t)(b->regs[T_CONTROL2] & 3) << 16;
		s_vram[offs] = data;
		s_latchram[offs] = b->latchdata;
		break;
	}
	case 4: {
		const uint32_t offs = tms_row_offs(col);
		memmove(&s_vram[offs], &s_vram[b->shiftreg], 256);
		memset(&s_latchram[offs], b->latchdata, 256);
		break;
	}
	case 5: b->shiftreg = tms_row_offs(col); break;
	}
}

static uint8_t tms_read(int col, int func)
{
	switch (func) {
	case 0: case 2: return tms_register_r(col);
	case 1: return s_vram[tms_xy_offs(col)];
	case 3: return s_vram[((0xffu << 8) | (uint32_t)col) & VRAM_MASK];
	case 4: {
		const uint32_t offs = tms_row_offs(col);
		memmove(&s_vram[offs], &s_vram[b->shiftreg], 256);
		memset(&s_latchram[offs], b->latchdata, 256);
		return 0;
	}
	case 5: b->shiftreg = tms_row_offs(col); return 0;
	}
	return 0;
}

// itech8_state::tms34061_w / _r: the column on A0-A7 (A1 inverted for the registers), the function on A9-A11
static void board_tms_w(uint32_t offset, uint8_t data)
{
	const int func = (int)(offset >> 9) & 7;
	int col = (int)(offset & 0xff);
	if (func == 0 || func == 2)
		col ^= 2;
	tms_write(col, func, data);
}
static uint8_t board_tms_r(uint32_t offset)
{
	const int func = (int)(offset >> 9) & 7;
	int col = (int)(offset & 0xff);
	if (func == 0 || func == 2)
		col ^= 2;
	return tms_read(col, func);
}

// ---- the blitter ----
#define BLITTER_FLAGS b->blitter_data[2]
#define BLITTER_WIDTH b->blitter_data[4]
#define BLITTER_HEIGHT b->blitter_data[5]
#define BLITTER_MASK b->blitter_data[6]
#define BLITTER_OUTPUT b->blitter_data[7]
#define BLITTER_XSTART b->blitter_data[8]
#define BLITTER_YCOUNT b->blitter_data[9]
#define BLITTER_XSTOP b->blitter_data[10]
#define BLITTER_YSKIP b->blitter_data[11]

// (the fetch offset starts below the GROM's size and grows by less than it in a blit: one wrap at most)
static inline uint8_t grom_at(uint32_t o) { return s_grom[o < s_grom_size ? o : o - s_grom_size]; }
static inline uint8_t fetch_next_raw(void) { return grom_at(b->fetch_offset++); }
static inline uint8_t fetch_next_rle(void)
{
	if (b->fetch_rle_count == 0) {
		b->fetch_rle_count = grom_at(b->fetch_offset++);
		b->fetch_rle_literal = b->fetch_rle_count & 0x80;
		b->fetch_rle_count &= 0x7f;
		if (!b->fetch_rle_literal)
			b->fetch_rle_value = grom_at(b->fetch_offset++);
	}
	b->fetch_rle_count--;
	if (b->fetch_rle_literal)
		b->fetch_rle_value = grom_at(b->fetch_offset++);
	return b->fetch_rle_value;
}
static void consume_rle(int count)
{
	while (count) {
		if (b->fetch_rle_count == 0) {
			b->fetch_rle_count = grom_at(b->fetch_offset++);
			b->fetch_rle_literal = b->fetch_rle_count & 0x80;
			b->fetch_rle_count &= 0x7f;
			if (!b->fetch_rle_literal)
				b->fetch_rle_value = grom_at(b->fetch_offset++);
		}
		const int n = count < b->fetch_rle_count ? count : b->fetch_rle_count;
		count -= n;
		b->fetch_rle_count = (uint8_t)(b->fetch_rle_count - n);
		if (b->fetch_rle_literal)
			b->fetch_offset += (uint32_t)n;
	}
}
static inline void consume(int rle, int count)
{
	if (rle)
		consume_rle(count);
	else
		b->fetch_offset += (uint32_t)count;
}

// a VRAM byte the blitter writes (MAME's buffers have 256 bytes either side: the first pixel of a row is not masked)
#define VRAM_OK(a) ((int32_t)(a) >= -VPAD && (int32_t)(a) < VRAM_SIZE + VPAD)

static void perform_blit(void)
{
	uint32_t addr = b->regs[T_XYADDRESS] | ((uint32_t)(b->regs[T_XYOFFSET] & 0x300) << 8);
	const int shift = (BLITTER_FLAGS & 0x01) ? 4 : 0;
	const int transparent = BLITTER_FLAGS & 0x10;
	const int ydir = (BLITTER_FLAGS & 0x04) ? -1 : 1;
	int xdir = (BLITTER_FLAGS & 0x02) ? -1 : 1;
	const int xflip = BLITTER_FLAGS & 0x02;
	const int rle = BLITTER_FLAGS & 0x08;
	const int color = b->latchdata;
	int width = BLITTER_WIDTH, height = BLITTER_HEIGHT;
	const uint8_t mask = BLITTER_MASK;
	uint8_t transmaskhi, transmasklo;
	uint8_t skip[3];

	b->fetch_offset = ((uint32_t)b->grom_bank << 16) | ((uint32_t)b->blitter_data[0] << 8) | b->blitter_data[1];
	if (b->fetch_offset >= s_grom_size)
		b->fetch_offset %= s_grom_size;
	b->fetch_rle_count = 0;
	if (rle)
		b->fetch_offset += 2;
	if (BLITTER_OUTPUT & 0x40)
		transmaskhi = 0xf0, transmasklo = 0x0f;
	else
		transmaskhi = transmasklo = 0xff;

	skip[0] = BLITTER_XSTART;
	skip[1] = (uint8_t)((width <= BLITTER_XSTOP) ? 0 : width - 1 - BLITTER_XSTOP);
	if (xdir == -1) {
		const uint8_t t = skip[0];
		skip[0] = skip[1];
		skip[1] = t;
	}
	width -= skip[0] + skip[1];

	if (ydir == 1) {
		skip[2] = (uint8_t)((height <= BLITTER_YCOUNT) ? 0 : height - BLITTER_YCOUNT);
		if (BLITTER_YSKIP > 1)
			height -= BLITTER_YSKIP - 1;
	} else {
		skip[2] = (uint8_t)((height <= BLITTER_YSKIP) ? 0 : height - BLITTER_YSKIP);
		if (BLITTER_YCOUNT > 1)
			height -= BLITTER_YCOUNT - 1;
	}

	for (int y = 0; y < skip[2]; y++) {
		addr += (uint32_t)(xdir * (width + skip[0] + skip[1]));
		consume(rle, width + skip[0] + skip[1]);
		addr -= (uint32_t)xdir;
		addr += (uint32_t)(ydir * 256);
		addr &= VRAM_MASK;
		xdir = -xdir;
	}

	const uint8_t keep_hi = (uint8_t)(0x0f << shift), keep_lo = (uint8_t)(0xf0 >> shift);
	const uint8_t col_hi = (uint8_t)((color & 0xf0) >> shift), col_lo = (uint8_t)((color & 0x0f) << shift);
	for (int y = skip[2]; y < height; y++) {
		addr += (uint32_t)(xdir * skip[y & 1]);
		consume(rle, skip[y & 1]);
		for (int x = 0; x < width; x++) {
			uint8_t pix = rle ? fetch_next_rle() : fetch_next_raw();
			if (xflip && transmaskhi != 0xff)
				pix = (uint8_t)((pix >> 4) | (pix << 4));
			pix &= mask;
			if (!transparent || (pix & transmaskhi)) {
				if (VRAM_OK(addr)) {
					uint8_t *v = &s_vram[(int32_t)addr], *l = &s_latchram[(int32_t)addr];
					*v = (uint8_t)((*v & keep_hi) | ((pix & 0xf0) >> shift));
					*l = (uint8_t)((*l & keep_hi) | col_hi);
				}
			}
			if (!transparent || (pix & transmasklo)) {
				const uint32_t a1 = addr + (uint32_t)(shift / 4);
				if (VRAM_OK(a1)) {
					uint8_t *v = &s_vram[(int32_t)a1], *l = &s_latchram[(int32_t)a1];
					*v = (uint8_t)((*v & keep_lo) | ((pix & 0x0f) << shift));
					*l = (uint8_t)((*l & keep_lo) | col_lo);
				}
			}
			addr += (uint32_t)xdir;
			addr &= VRAM_MASK;
		}
		addr += (uint32_t)(xdir * skip[~y & 1]);
		consume(rle, skip[~y & 1]);
		addr -= (uint32_t)xdir;
		addr += (uint32_t)(ydir * 256);
		addr &= VRAM_MASK;
		xdir = -xdir;
	}
}

static uint8_t blitter_r(uint32_t offset)
{
	uint8_t result = b->blitter_data[(offset / 2) & 15];
	offset /= 2;
	if (offset == 3) {
		main_update_irq_lines(-1, -1, 0);
		if (b->blit_in_progress)
			result |= 0x80;
		else
			result &= 0x7f;
	}
	if (offset >= 12 && offset <= 15) {
		const int p = s_port_an[offset - 12];
		result = p >= 0 ? (uint8_t)rbx_port_read(p) : 0;
	}
	return result;
}

static void blitter_w(uint32_t offset, uint8_t data)
{
	offset = (offset / 2) & 15;
	b->blitter_data[offset] = data;
	if (offset == 3) {
		perform_blit();
		b->blit_in_progress = 1;
		main_schedule(&b->blit_t, main_time() + 4 * ((int64_t)BLITTER_WIDTH * BLITTER_HEIGHT + 12));
	}
}

// ---- main board ----
static void set_bank(void);

static void main_update_irq_lines(int periodic, int tms, int blitter)
{
	if (periodic != -1) b->periodic_int = (uint8_t)periodic;
	if (tms != -1) b->tms34061_int = (uint8_t)tms;
	if (blitter != -1) b->blitter_int = (uint8_t)blitter;
	switch (s_mach->cpu) {
	case CPU_6809:
		if (periodic != -1) m6809_set_nmi(&s_m09, periodic);
		if (tms != -1) m6809_set_irq(&s_m09, tms);
		if (blitter != -1) m6809_set_firq(&s_m09, blitter);
		break;
	case CPU_6309:
		if (periodic != -1) hd6309_set_nmi(&s_h09, periodic);
		if (tms != -1) hd6309_set_irq(&s_h09, tms);
		if (blitter != -1) hd6309_set_firq(&s_h09, blitter);
		break;
	default:   // (the 68000: lines 2 and 3 set again; a CLEAR_LINE drops a held level too)
		m68k_bus_set_line(2, b->blitter_int);
		if (!b->periodic_int)
			m68k_bus_clear_irq(3);
		m68k_bus_set_line(3, b->periodic_int);
		break;
	}
}

static void page_w(uint8_t data)
{
	update_partial();
	b->page_select = data;
}

static void soundlatch_w(uint8_t data)
{
	// (generic_latch_8_device::write: the sound CPU sees it at the main CPU's time)
	if (b->nq < 16) {
		b->q_t[b->nq] = main_time();
		b->q_v[b->nq] = data;
		b->nq++;
	}
}

static uint8_t port_rd(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t read_port(int p)
{
	if (p >= 0 && p == s_special_port)
		rbx_port_custom(p, s_special_mask, (b->pia_portb_data & 1) ? s_special_mask : 0);
	if (p >= 0 && p == s_port60 && s_port_p1 >= 0 && s_port_p2 >= 0)   // (gtg_mux)
		rbx_port_custom(p, 0x1f, rbx_port_read(s_port_p1) & rbx_port_read(s_port_p2) & 0x1f);
	return port_rd(p);
}

static void blitter_bank_w(uint32_t offset, uint8_t data)
{
	if (offset / 2 == 7) {
		b->bank = (uint8_t)(((data >> 5) & 1) ^ s_bankxor);
		set_bank();
	}
	blitter_w(offset, data);
}

static uint8_t gtg2_swizzle(uint8_t data)
{
	return (uint8_t)(((data & 0x80) >> 7) | ((data & 0x5d) << 1) | ((data & 0x20) >> 3) | ((data & 0x02) << 5));
}

// the I/O page of the 6809 boards (0x0100-0x01ff, or 0x1100-0x11ff on the "lo" ones)
static uint8_t io_read(uint32_t r)
{
	switch (s_mach->map) {
	case MAP_GTG2:
		if (r == 0x00) return read_port(s_port40);
		if (r == 0x20) return read_port(s_port60);
		if (r == 0x40) return read_port(s_port80);
		if (r >= 0x80 && r < 0xa0) return blitter_r(r - 0x80);
		return 0;
	case MAP_RIMROCKN:
		if (r >= 0x61 && r <= 0x65) return read_port(s_port16x[r - 0x61]);
		break;
	}
	if (r == 0x40) return read_port(s_port40);
	if (r == 0x60) return read_port(s_port60);
	if (r == 0x80) return read_port(s_port80);
	if (r >= 0xc0 && r < 0xe0) return blitter_r(r - 0xc0);
	return 0;
}

static void io_write(uint32_t r, uint8_t v)
{
	switch (s_mach->map) {
	case MAP_GTG2:
		if (r == 0x20) page_w(v);
		else if (r >= 0x40 && r < 0x60) tlc_write((int)(r - 0x40) / 2, v);
		else if (r == 0x60) b->grom_bank = v;
		else if (r >= 0x80 && r < 0xa0) blitter_bank_w(r - 0x80, v);
		else if (r == 0xc0) soundlatch_w(gtg2_swizzle(v));
		else if (r == 0xe0) b->latchdata = v;
		return;
	case MAP_GRMATCH:
		if (r == 0x60) { b->palcontrol = v; return; }
		if (r == 0x80) { update_partial(); b->xscroll = v; return; }
		if (r >= 0xe0) return;
		break;
	case MAP_RIMROCKN:
		if (r == 0xa0) { b->bank = v & 3; set_bank(); return; }
		if (r >= 0xc0 && r < 0xe0) { blitter_w(r - 0xc0, v); return; }
		break;
	}
	if (r == 0x20) soundlatch_w(v);
	else if (r == 0x40) b->grom_bank = v;
	else if (r == 0x60) page_w(v);
	else if (r == 0x80) b->latchdata = v;
	else if (r >= 0xc0 && r < 0xe0) blitter_bank_w(r - 0xc0, v);
	else if (r >= 0xe0) tlc_write((int)(r - 0xe0) / 2, v);
}

static uint8_t main_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (s_mach->map == MAP_LO) {
		if (a < 0x1000) return board_tms_r(a);
		if (a >= 0x1100 && a < 0x1200) return io_read(a - 0x1100u);
	} else {
		if (a >= 0x1000 && a < 0x2000) return board_tms_r(a - 0x1000u);
		if (a >= 0x0100 && a < 0x0200) return io_read(a - 0x0100u);
	}
	return 0;
}

static void main_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (s_mach->map == MAP_LO) {
		if (a < 0x1000) board_tms_w(a, v);
		else if (a >= 0x1100 && a < 0x1200) io_write(a - 0x1100u, v);
	} else {
		if (a >= 0x1000 && a < 0x2000) board_tms_w(a - 0x1000u, v);
		else if (a >= 0x0100 && a < 0x0200) io_write(a - 0x0100u, v);
	}
}

static void set_bank(void)
{
	if (s_mach->cpu == CPU_68K)
		return;
	const uint8_t *base = s_rom + 0x4000u * (s_rom_size > 0x10000 ? (b->bank & 3) : (b->bank & 1));
	const uint8_t **rp = s_mach->cpu == CPU_6309 ? s_h09.rpage : s_m09.rpage;
	for (int p = 0x40; p < 0x80; p++)
		rp[p] = base + (p - 0x40) * 256;
}

static void main_map(void)
{
	const uint8_t **rp;
	uint8_t **wp;
	if (s_mach->cpu == CPU_68K)
		return;
	if (s_mach->cpu == CPU_6309) {
		rp = s_h09.rpage;
		wp = s_h09.wpage;
		s_h09.read = main_read;
		s_h09.write = main_write;
		s_h09.ctx = NULL;
	} else {
		rp = s_m09.rpage;
		wp = s_m09.wpage;
		s_m09.read = main_read;
		s_m09.write = main_write;
		s_m09.read_op = NULL;
		s_m09.ctx = NULL;
	}
	memset(rp, 0, sizeof(s_m09.rpage));
	memset(wp, 0, sizeof(s_m09.wpage));
	for (int p = 0x20; p < 0x40; p++)
		rp[p] = wp[p] = b->nvram + (p - 0x20) * 256;
	const uint8_t *fixed = s_rom + s_rom_size - 0x8000;
	for (int p = 0x80; p < 0x100; p++)
		rp[p] = fixed + (p - 0x80) * 256;
	set_bank();
}

// ---- Ninja Clowns' 68000 ----
static uint16_t nc_port16(int p) { return p >= 0 ? (uint16_t)rbx_port_read(p) : 0xffff; }

static uint8_t nc_read8(uint32_t a)
{
	a &= 0xffffff;
	if (a < 0x1000) {
		if (a < 8)
			return s_rom[a ^ M68K_BYTE_XOR];   // (host words)
		return b->nvram[a ^ M68K_BYTE_XOR];
	}
	if (a >= 0x040000 && a < 0x080000) return (a & 1) ? 0x40 : 0xd8;
	if (a == 0x100100 || a == 0x100101) { const uint16_t v = nc_port16(s_port40); return (uint8_t)(a & 1 ? v : v >> 8); }
	if (a == 0x100180 || a == 0x100181) { const uint16_t v = nc_port16(s_port60); return (uint8_t)(a & 1 ? v : v >> 8); }
	if (a == 0x100280 || a == 0x100281) { const uint16_t v = nc_port16(s_port80); return (uint8_t)(a & 1 ? v : v >> 8); }
	if (a >= 0x100300 && a < 0x100320) return blitter_r(a - 0x100300);
	if (a >= 0x100380 && a < 0x100400) return (a & 1) ? 0 : tlc_read((int)((a - 0x100380) >> 5));
	if (a >= 0x110000 && a < 0x111000) return board_tms_r(a - 0x110000);
	return 0;
}
static uint16_t nc_read16(uint32_t a)
{
	a &= 0xfffffe;
	if (a < 0x1000) {
		if (a < 8)
			return m68k_word(s_rom, a);
		return m68k_word(b->nvram, a);
	}
	if (a >= 0x040000 && a < 0x080000) return 0xd840;
	if (a == 0x100100) return nc_port16(s_port40);
	if (a == 0x100180) return nc_port16(s_port60);
	if (a == 0x100280) return nc_port16(s_port80);
	return (uint16_t)(nc_read8(a) << 8 | nc_read8(a + 1));
}
static void nc_write8(uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	if (a < 0x1000) {
		if (a >= 8)
			b->nvram[a ^ M68K_BYTE_XOR] = v;
		return;
	}
	if (a == 0x100080) soundlatch_w(v);
	else if (a == 0x100100) b->grom_bank = v;
	else if (a == 0x100180) page_w((uint8_t)~v);
	else if (a == 0x100240) b->latchdata = v;
	else if (a >= 0x100300 && a < 0x100320) blitter_w(a - 0x100300, v);
	else if (a >= 0x100380 && a < 0x100400) { if (!(a & 1)) tlc_write((int)((a - 0x100380) >> 5), v); }
	else if (a >= 0x110000 && a < 0x111000) board_tms_w(a - 0x110000, v);
}
static void nc_write16(uint32_t a, uint16_t v)
{
	a &= 0xfffffe;
	nc_write8(a, (uint8_t)(v >> 8));
	// (the byte-wide registers on the upper lane take the upper byte only; the blitter and the TMS34061 both)
	if ((a >= 0x100300 && a < 0x100320) || (a >= 0x110000 && a < 0x111000) || a < 0x1000)
		nc_write8(a + 1, (uint8_t)v);
}

static void nc_map(void)
{
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x001000, 0x003fff, b->nvram + 0x1000, 0x3000, 1, 1);
	m68k_bus_map(0x004000, 0x03ffff, s_rom + 0x4000, 0x3c000, 1, 0);
	m68k_bus.read8 = nc_read8;
	m68k_bus.read16 = nc_read16;
	m68k_bus.write8 = nc_write8;
	m68k_bus.write16 = nc_write16;
}

// ---- sound board ----
static void snd_firq_update(void)
{
	m6809_set_firq(&s_snd, b->ym_irq || b->via_irq);
}
static void ym_irq(int state)
{
	b->ym_irq = (uint8_t)(state != 0);
	snd_firq_update();
}

static int ticket_line(void)
{
	if (!b->ticket_power)
		return 0;   // (the status is cleared when the motor starts and kept when it stops: off here until it runs)
	const int64_t n = (snd_time() - b->ticket_on) / U_TICKET;
	return (int)(n & 1);
}
static void portb_out(uint8_t data)   // pia_portb_out / ym2203_portb_out (the ticket motor's bit: 4 or 7)
{
	b->pia_portb_data = data;
}
static void ticket_motor(int state)
{
	if (state && !b->ticket_power) {
		b->ticket_power = 1;
		b->ticket_on = snd_time();
	} else if (!state && b->ticket_power)
		b->ticket_power = 0;
}
static void ym_portb_w(uint8_t data)
{
	portb_out(data);
	ticket_motor((data >> 7) & 1);
}
static void pia_b_out(void *ctx, uint8_t data)
{
	(void)ctx;
	portb_out(data);
	ticket_motor((data >> 4) & 1);
}
static void pia_a_out(void *ctx, uint8_t data) { (void)ctx; b->pia_porta_data = data; }
static uint8_t pia_b_in(void *ctx) { (void)ctx; return ticket_line() ? 0xfe : 0xff; }

// the VIA (6522via.cpp): the timers in sound CPU cycles (both at 2 MHz)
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
static uint8_t via_pb(void)
{
	const via_t *v = &b->via;
	uint8_t pb = (uint8_t)((v->out_b & v->ddr_b) | ~v->ddr_b);
	if (v->acr & 0x80)
		pb = (uint8_t)((pb & 0x7f) | (v->t1_pb7 << 7));
	return pb;
}
static void via_output_pb(void) { pia_b_out(NULL, via_pb()); }
static void snd_schedule(void)
{
	if (b->via.t1_active && b->via.t1_end < s_run_stop)
		s_brk = 1;
	if (b->via.t2_active && b->via.t2_end < s_run_stop)
		s_brk = 1;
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
	via_output_pb();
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
		if (v->ddr_b)
			via_output_pb();
		via_clear_int((uint8_t)(0x10 | (((v->pcr & 0xa0) == 0x20) ? 0 : 0x08)));
		break;
	case 1:
		v->out_a = data;
		via_clear_int((uint8_t)(0x02 | (((v->pcr & 0x0a) == 0x02) ? 0 : 0x01)));
		break;
	case 15: v->out_a = data; break;
	case 2:
		if (data != v->ddr_b) {
			v->ddr_b = data;
			via_output_pb();
		}
		break;
	case 3: v->ddr_a = data; break;
	case 4: case 6: v->t1ll = data; break;
	case 7: v->t1lh = data; via_clear_int(0x40); break;
	case 5:
		v->t1lh = data;
		via_clear_int(0x40);
		v->t1_pb7 = 0;
		if (v->acr & 0x80)
			via_output_pb();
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
		via_output_pb();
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
	snd_schedule();
}
static int64_t via_next(void)
{
	int64_t t = NEVER;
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
			if (v->acr & 0x80)
				via_output_pb();
			via_set_int(0x40);
		} else {
			v->t2_active = 0;
			v->time2 = v->t2_end;
			via_set_int(0x20);
		}
	}
}

static uint8_t snd_read(void *ctx, uint16_t a)
{
	(void)ctx;
	switch (s_mach->snd) {
	case SND_2608:
		if (a == 0x2000) { b->latch_pending = 0; m6809_set_irq(&s_snd, 0); return b->latch; }
		if (a >= 0x4000 && a < 0x4004) return rbx_ym_read(0, a & 3);
		return 0;
	default:
		if (a == 0x1000) { b->latch_pending = 0; m6809_set_irq(&s_snd, 0); return b->latch; }
		if (a >= 0x2000 && a < (s_mach->snd == SND_2203 ? 0x2004 : 0x2002)) return rbx_ym_read(0, a & 1);
		if (a == 0x4000) return oki_read(&s_oki);
		if (s_mach->snd == SND_3812 && a >= 0x5000 && a < 0x5004) return pia6821_read(&b->pia, a & 3);
		if (s_mach->snd == SND_3812EXT && a >= 0x5000 && a < 0x5010) return via_read(a & 15, s_snd.cycles);
		return 0;
	}
}
static void snd_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	switch (s_mach->snd) {
	case SND_2608:
		if (a >= 0x4000 && a < 0x4004) rbx_ym_write(0, a & 3, v);
		return;
	default:
		if (a >= 0x2000 && a < (s_mach->snd == SND_2203 ? 0x2004 : 0x2002)) rbx_ym_write(0, a & 1, v);
		else if (a == 0x4000) oki_write(&s_oki, v);
		else if (s_mach->snd == SND_3812 && a >= 0x5000 && a < 0x5004) pia6821_write(&b->pia, a & 3, v);
		else if (s_mach->snd == SND_3812EXT && a >= 0x5000 && a < 0x5010) via_write(a & 15, v, s_snd.cycles);
		return;
	}
}

static void snd_map(void)
{
	memset(s_snd.rpage, 0, sizeof(s_snd.rpage));
	memset(s_snd.wpage, 0, sizeof(s_snd.wpage));
	const uint32_t ram = s_mach->snd == SND_2608 ? 0x60 : 0x30;
	for (uint32_t p = 0; p < 8; p++)
		s_snd.rpage[ram + p] = s_snd.wpage[ram + p] = b->snd_ram + p * 256;
	for (uint32_t p = 0x80; p < 0x100; p++)
		if (p * 256 + 256 <= s_srom_size)
			s_snd.rpage[p] = s_srom + p * 256;
	s_snd.read = snd_read;
	s_snd.write = snd_write;
	s_snd.read_op = NULL;
	s_snd.ctx = NULL;
}

// the YM (its timers) and the OKI up to the sound CPU's time
static void snd_chips(void)
{
	const int64_t c = s_snd.cycles;
	if (c <= b->ym_done)
		return;
	const uint32_t clocks = (uint32_t)(c - b->ym_done) * (s_mach->snd == SND_2608 ? 4u : 2u);
	b->ym_done = c;
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	if (s_mach->snd != SND_2608) {
		const uint32_t yr = rbx_ym_rate(0);
		for (int i = 0; i < n; i++) {
			b->oki_acc += s_oki.rate;
			while (b->oki_acc >= yr) {
				b->oki_acc -= yr;
				b->oki_hold = oki_sample(&s_oki);
			}
			s_mix[s_mix_n + i] += b->oki_hold;
		}
	}
	s_mix_n += n;
}

static int64_t snd_next_event(void)
{
	int64_t t = NEVER;
	if (b->nq) {   // (the latch's writes, in ticks: to the sound CPU's cycles, rounded up)
		const int64_t d = b->q_t[0] - b->snd_base;
		t = d <= 0 ? 0 : (d + U_SND - 1) / U_SND;
	}
	const int64_t v = via_next();
	return v < t ? v : t;
}

static void snd_events(void)
{
	const int64_t now = s_snd.cycles;
	while (b->nq && b->q_t[0] - b->snd_base <= now * U_SND) {
		b->latch = b->q_v[0];
		b->latch_pending = 1;
		m6809_set_irq(&s_snd, 1);
		b->nq--;
		memmove(b->q_t, b->q_t + 1, sizeof(b->q_t[0]) * (size_t)b->nq);
		memmove(b->q_v, b->q_v + 1, (size_t)b->nq);
	}
	via_events(now);
}

static void snd_run_to(int64_t t)
{
	const int64_t target = (t - b->snd_base + U_SND - 1) / U_SND;
	for (;;) {
		snd_events();
		if (s_snd.cycles >= target)
			break;
		int64_t stop = snd_next_event();
		if (stop > target)
			stop = target;
		if (stop > s_snd.cycles + CHUNK)
			stop = s_snd.cycles + CHUNK;
		if (stop <= s_snd.cycles)
			stop = s_snd.cycles + 1;
		s_run_stop = stop;
		s_brk = 0;
		m6809_run_until(&s_snd, stop);
		snd_chips();
	}
	snd_chips();
}

// ---- main CPU run ----
static int64_t main_next_event(void)
{
	int64_t t = b->nmi_off_t;
	if (b->tms_t < t) t = b->tms_t;
	if (b->blit_t < t) t = b->blit_t;
	if (b->pal_t < t) t = b->pal_t;
	return t;
}

static void main_events(int64_t now)
{
	for (;;) {
		const int64_t e = main_next_event();
		if (e > now)
			break;
		if (e == b->nmi_off_t) {
			b->nmi_off_t = NEVER;
			main_update_irq_lines(0, -1, -1);
		} else if (e == b->pal_t) {
			grmatch_palette();
			b->pal_t = next_pos_time(e, vpos_at(e) + 1, 0);
		} else if (e == b->blit_t) {
			b->blit_t = NEVER;
			b->blit_in_progress = 0;
			main_update_irq_lines(-1, -1, 1);
		} else {
			b->tms_t = e + FRAME;
			b->regs[T_STATUS] |= 1;
			tms_update_interrupts();
		}
	}
}

static void main_run_cpu(int64_t stop_t)
{
	const int64_t u = main_unit();
	const int64_t tc = (stop_t + u - 1) / u;
	s_run_stop = stop_t;
	s_brk = 0;
	switch (s_mach->cpu) {
	case CPU_6809:
		while (s_m09.cycles < tc && !s_brk) {
			int64_t c = s_m09.cycles + CHUNK;
			m6809_run_until(&s_m09, c < tc ? c : tc);
		}
		break;
	case CPU_6309:
		while (s_h09.cycles < tc && !s_brk) {
			int64_t c = s_h09.cycles + CHUNK;
			hd6309_run_until(&s_h09, c < tc ? c : tc);
		}
		break;
	default: {
		const int64_t n = tc - b->m68k_cycles;
		if (n > 0) {
			s_m68k_running = 1;
			const int done = m68k_execute((int)n);
			s_m68k_running = 0;
			b->m68k_cycles += done;
		}
		break;
	}
	}
}

static void main_run_to(int64_t target)
{
	for (;;) {
		const int64_t now = main_time();
		main_events(now);
		if (now >= target)
			break;
		int64_t stop = main_next_event();
		if (stop > target)
			stop = target;
		main_run_cpu(stop);
	}
}

static void run_to(int64_t target)
{
	while (b->now < target) {
		int64_t t = b->now + SLICE;
		if (t > target)
			t = target;
		main_run_to(t);
		snd_run_to(t);
		b->now = t;
	}
}

static void it_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	const int64_t fs = b->frame_start;
	run_to(fs + pos_time(VIS_LINES, 0));
	// vblank: the screen first (VIDEO_UPDATE_BEFORE_VBLANK), then the NMI (1 us) or Ninja Clowns' IRQ 3
	vblank_capture();
	if (s_mach->cpu == CPU_68K)
		m68k_bus_hold_irq(3);
	else {
		main_update_irq_lines(1, -1, -1);
		b->nmi_off_t = main_time() + 12;
	}
	run_to(fs + FRAME);
	b->frame_start = fs + FRAME;
	b->drawn = 0;
	// sound out
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

// ---- init ----
static void it_reset(void)
{
	rbx_video_wait_idle();
	uint8_t nv[0x4000];
	memcpy(nv, b->nvram, sizeof(nv));
	const uint8_t portb = b->pia_portb_data;
	memset(b, 0, offsetof(struct it_state, state_end));
	memcpy(b->nvram, nv, sizeof(nv));
	b->pia_portb_data = portb;   // (MAME's driver variable: not cleared by a reset)
	memset(s_vram_alloc, 0, VRAM_SIZE + 2 * VPAD);
	memset(s_latch_alloc, 0, VRAM_SIZE + 2 * VPAD);
	b->nmi_off_t = b->tms_t = b->blit_t = b->pal_t = NEVER;
	if (s_mach->scr == SCR_GRMATCH)
		b->pal_t = pos_time(1, 0);
	b->page_select = 0xc0;
	// TMS34061 defaults (device_start; its reset does nothing)
	static const uint16_t regs[T_REGCOUNT] = { 0x0010, 0x0020, 0x01f0, 0x0200, 0x0004, 0x0010, 0x00f0, 0x0100, 0, 0, 0,
	                                           0x7000, 0x0600, 0, 0x0010, 0, 0, 0 };
	memcpy(b->regs, regs, sizeof(regs));
	tlc_reset();
	b->bank = (uint8_t)s_bankxor;
	switch (s_mach->cpu) {
	case CPU_6809:
		m6809_init(&s_m09);
		main_map();
		m6809_reset(&s_m09);
		break;
	case CPU_6309:
		hd6309_init(&s_h09);
		main_map();
		hd6309_reset(&s_h09);
		break;
	default:
		nc_map();
		m68k_bus_irq_reset();
		m68k_pulse_reset();
		break;
	}
	// sound board
	m6809_init(&s_snd);
	snd_map();
	m6809_reset(&s_snd);
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	pia6821_config(&b->pia);
	b->pia.out_a_cb = pia_a_out;
	b->pia.out_b_cb = pia_b_out;
	b->pia.in_b_cb = pia_b_in;
	pia6821_reset(&b->pia);
	if (s_mach->snd == SND_3812EXT)
		via_reset();
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_cap);
	s_mix_n = 0;
	s_snap_w = 0;
	s_snap_r = NULL;
	memset(s_snaps, 0, 2 * sizeof(*s_snaps));
}

static int parse_machine(const char *machine, int *m, int *init)
{
	const char *c = strchr(machine, ':');
	const size_t l = c ? (size_t)(c - machine) : strlen(machine);
	*m = *init = -1;
	for (int i = 0; i < N_MACHINES; i++)
		if (strlen(s_machines[i].name) == l && !strncmp(machine, s_machines[i].name, l))
			*m = i;
	if (c)
		for (int i = 0; i < N_INITS; i++)
			if (!strcmp(c + 1, s_inits[i].name))
				*init = i;
	return *m >= 0 && (!c || *init >= 0);
}
static int it_supported(const char *machine)
{
	int m, i;
	return parse_machine(machine, &m, &i);
}

static uint32_t nv_size(void) { return s_mach->cpu == CPU_68K ? 0x4000 : 0x2000; }

static void nv_save(void)
{
	if (s_nv_path[0] && b)
		rbx_file_put_now(s_nv_path, b->nvram, nv_size());
	s_nv_path[0] = 0;
}

static void it_exit(void)
{
	rbx_video_wait_idle();
	nv_save();
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	free(s_snaps);
	s_snaps = NULL;
	s_snap_r = NULL;
	free(s_vram_alloc);
	free(s_latch_alloc);
	s_vram_alloc = s_latch_alloc = NULL;
	s_vram = s_latchram = NULL;
	free(b);
	b = NULL;
}

static int it_init(const rbx_game *g)
{
	int m, init;
	if (!parse_machine(g->machine, &m, &init)) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_mach = &s_machines[m];
	s_bankxor = init >= 0 ? s_inits[init].invbank : 0;
	int min_x = s_mach->min_x, max_x = s_mach->max_x;
	if (init >= 0 && s_inits[init].min_x >= 0) {
		min_x = s_inits[init].min_x;
		max_x = s_inits[init].max_x;
	}
	s_min_x = min_x;
	s_vis_w = max_x - min_x + 1;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("soundcpu", &s_srom_size);
	s_grom = rbx_region("grom", &s_grom_size);
	s_oki_rom = rbx_region_opt("oki", &s_oki_size);
	if (!s_rom || s_rom_size < 0x8000 || !s_srom || s_srom_size < 0x10000 || !s_grom || !s_grom_size) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	b = calloc(1, sizeof(*b));
	s_vram_alloc = calloc(1, VRAM_SIZE + 2 * VPAD);
	s_latch_alloc = calloc(1, VRAM_SIZE + 2 * VPAD);
	s_snaps = calloc(2, sizeof(*s_snaps));
	if (!b || !s_vram_alloc || !s_latch_alloc || !s_snaps) {
		rbx_fail("%s: out of memory", g->set);
		it_exit();
		return -1;
	}
	s_vram = s_vram_alloc + VPAD;
	s_latchram = s_latch_alloc + VPAD;
	// sound chips
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.irq = ym_irq;
	switch (s_mach->snd) {
	case SND_2203:   // (routes: SSG 0.07 each, FM 0.75)
		yc.type = RBX_YM2203;
		yc.clock = 4000000;
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 18;
		yc.gain[3] = 192;
		yc.port_b_write = ym_portb_w;
		break;
	case SND_2608:   // (all outputs 0.75)
		yc.type = RBX_YM2608;
		yc.clock = 8000000;
		yc.adpcma = rbx_region_opt("ymsnd:internal", &yc.adpcma_size);
		yc.adpcmb = rbx_region_opt("ymsnd", &yc.adpcmb_size);
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 192;
		yc.port_b_write = ym_portb_w;
		break;
	default:
		yc.type = RBX_YM3812;
		yc.clock = 4000000;
		yc.gain[0] = 192;
		break;
	}
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		it_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(s_vis_w, VIS_LINES, 257 + 32)) {
		rbx_fail("%s: out of memory", g->set);
		it_exit();
		return -1;
	}
	if (s_oki_rom)
		oki_init(&s_oki, OKI_CLOCK, 1, s_oki_rom, s_oki_size, 192);
	else
		oki_init(&s_oki, OKI_CLOCK, 1, NULL, 0, 0);
	if (s_mach->cpu == CPU_68K)
		m68k_bus_swap16(s_rom, s_rom_size);   // (the 68000's ROM in host words; the vectors are read from it)
	// ports
	s_port40 = rbx_port_find("40");
	s_port60 = rbx_port_find("60");
	s_port80 = rbx_port_find("80");
	static const char *const p16x[5] = { "161", "162", "163", "164", "165" };
	for (int i = 0; i < 5; i++)
		s_port16x[i] = rbx_port_find(p16x[i]);
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	static const char *const an[4] = { "AN_C", "AN_D", "AN_E", "AN_F" };
	for (int i = 0; i < 4; i++)
		s_port_an[i] = rbx_port_find(an[i]);
	s_special_port = -1;
	s_special_mask = 0;
	if (s_mach->map == MAP_RIMROCKN) {
		s_special_port = s_port60;
		s_special_mask = 0x80;
	} else if (s_port40 >= 0 && rbx_port_has(s_port40, RBX_IPT_CUSTOM)) {
		s_special_port = s_port40;
		s_special_mask = 0x01;
	}
	// the NVRAM (all 0xff without a file)
	memset(b->nvram, 0xff, sizeof(b->nvram));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t buf[0x4000];
				if (fread(buf, 1, nv_size(), f) == nv_size())
					memcpy(b->nvram, buf, nv_size());
				fclose(f);
			}
		}
	}
	b->pia_portb_data = 0;
	it_reset();
	return 0;
}

// ---- save state ----
static int it_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "itech8", b, (uint32_t)offsetof(struct it_state, state_end));
	rc |= rbx_state_io(ctx, "it_vram", s_vram_alloc, VRAM_SIZE + 2 * VPAD);
	rc |= rbx_state_io(ctx, "it_latch", s_latch_alloc, VRAM_SIZE + 2 * VPAD);
	rc |= rbx_state_io(ctx, "it_snap", &s_snaps[s_snap_w], sizeof(snap_t));
	switch (s_mach->cpu) {
	case CPU_6809: rc |= rbx_state_io(ctx, "it_main", &s_m09, M6809_STATE_SIZE); break;
	case CPU_6309: rc |= rbx_state_io(ctx, "it_main", &s_h09, HD6309_STATE_SIZE); break;
	default: {
		const uint32_t csize = m68k_context_size();
		uint8_t *cpu = (uint8_t *)malloc(csize);
		if (!cpu)
			return -1;
		if (!load)
			m68k_get_context(cpu);
		uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
		rc |= rbx_state_io(ctx, "it_m68k", cpu, csize);
		rc |= rbx_state_io(ctx, "it_irq", irq, sizeof(irq));
		if (!rc && load) {
			m68k_set_context(cpu);
			m68k_bus_set_irq_pending(irq[0]);
			m68k_bus_cur->irq_asserted = irq[1];
			m68k_bus_update_irq();
		}
		free(cpu);
		break;
	}
	}
	rc |= rbx_state_io(ctx, "it_snd", &s_snd, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "it_oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	rc |= rbx_ym_state(0, ctx, load);
	if (rc)
		return -1;
	if (load) {
		main_map();
		snd_map();
		b->pia.out_a_cb = pia_a_out;
		b->pia.out_b_cb = pia_b_out;
		b->pia.in_b_cb = pia_b_in;
		s_snap_r = NULL;
	}
	return 0;
}
static int it_save(void *ctx) { return it_state(ctx, 0); }
static int it_load(void *ctx) { return it_state(ctx, 1); }

const rbx_driver rbx_drv_itech8 = { "Incredible Technologies 8-bit", it_init, it_exit, it_reset, it_frame, it_save,
                                    it_load, it_supported, it_render, NULL };
