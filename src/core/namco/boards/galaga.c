/*  Namco Galaga / Xevious / Dig Dug / Bosconian: three Z80 (3.072 MHz) sharing the video and work RAM, the 06XX bus
    interface(s) with the customs running their internal ROMs on the MB88xx core (51XX I/O and coins: MB8843, 50XX
    scores: MB8842, 53XX I/O: MB8843, 54XX noise effects: MB8844), the 3-voice Namco WSG, 288 x 224 at 60.6 Hz.
    Galaga: the 05XX starfield, a 36 x 28 tilemap of 8x8 2bpp characters and 64 16x16 2bpp sprites.
    Xevious: two 64 x 32 scrolling tilemaps (2bpp background, 1bpp foreground), 3bpp sprites, the background map ROMs
    read through the 9B logic.
    Dig Dug: the playfield tilemap from a ROM, the text tilemap, 2bpp sprites, the ER2055 EAROM.
    Bosconian: a second 06XX on the sub CPU (a second 50XX), the scrolling playfield and the 8 x 32 radar tilemap,
    six sprites, the radar dots, the 05XX starfield scrolling in X and Y.
    Ported from MAME 0.289 src/mame/namco/galaga.cpp, galaga.h, galaga_v.cpp, xevious.cpp, xevious.h, digdug.cpp,
    digdug.h, bosco.cpp, bosco.h (BSD-3-Clause, copyright-holders: Nicola Salmoria), namco06.cpp (BSD-3-Clause,
    copyright-holders: Nicola Salmoria), namco50.cpp, namco51.cpp (BSD-3-Clause, copyright-holders: Mike Harris, Aaron
    Giles), namco53.cpp (BSD-3-Clause, copyright-holders: Aaron Giles), namco54.cpp (BSD-3-Clause, copyright-holders:
    Nicola Salmoria, Aaron Giles), starfield_05xx.cpp (BSD-3-Clause, copyright-holders: Robert Hildinger),
    src/devices/machine/74259.cpp (BSD-3-Clause, copyright-holders: AJR), src/devices/machine/er2055.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles), the tilemap scroll / flip rules of src/emu/tilemap.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles) and MAME's compute_resistor_weights / combine_weights
    (src/lib/util/resnet.cpp, resnet.h, BSD-3-Clause, copyright-holders: Couriersud).
    This file is part of ReBOX. GPL-2.0-or-later.

    Machines: galaga (galaga, galagao, galagamw, galagamk, galagamf), xevious (xevious, xeviousa-d, sxevious,
    sxeviousj; xevios / battles2 too: the same machine), digdug (digdug, digdug1, digdugat, digdugat1, digsid), bosco
    (bosco, bosco3, bosco1, bosco1o, boscomd, boscomdo).
    Not supported: the bootlegs with a fourth Z80 (galagab, gatsbee, battles, dzigzag).

    Not done: the discrete sound circuits (galaga_discrete / bosco_discrete: the 54XX's explosion noises, the 52XX's
    speech in Bosconian; the 54XX runs and its O / R1 outputs are kept, the 52XX, whose outputs only feed that
    circuit, is not run), the watchdog, the LEDs and coin counters / lockout, the EAROM's contents kept across
    sessions (it starts all 0xff, as MAME without an .nv file).

    Timing as MAME's: the screen starts at its vblank (vpos at the vblank's start at time 0, the first vblank one frame
    on); the Z80s take an interrupt before their next instruction; the 06XX's clock edges on its own grid from the
    control write's memory cycle.

    The 05XX starfield: MAME steps its 16-bit LFSR through the whole frame inside screen_update (65 535 states,
    a fixed count a frame); here the LFSR is kept as its index in the sequence and the stars are the sequence's hits,
    found once at init, so a frame's stars are the hits within its visible part (the same pixels).
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/mb88xx/mb88xx.h"
#include "../../sound/namco_wsg.h"

#include <stdlib.h>
#include <string.h>

#define VIS_W 288
#define VIS_H 224
#define LINES 264
#define LINE_CYCLES 192          // 18.432 MHz / 6 a 384-pixel line (18.432 MHz / 3)
#define FRAME_CYCLES (LINES * LINE_CYCLES)
#define FRAME_MHZ 60606          // 18.432 MHz / 3 / (384 x 264)
#define CPU_CLOCK 3072000
#define SND_RATE 48000
#define SND_DIV (CPU_CLOCK / SND_RATE)   // (64 Z80 clocks a sample)
#define QUANTUM 512              // (set_maximum_quantum 6000 Hz)
#define MCU_DIV 12               // (the MB88xx's cycle: 1.536 MHz / 6, 12 Z80 clocks)
#define MAX_PENS 1152
#define RAM_SIZE 0x4000

// galaga / bosco palette: 64 x 4 + 64 x 4 + 4 + 64, then the palette's black pen
#define GG_NPENS 581
#define GG_BLACK 580
// (the 05XX device draws at STARS_COLOR_BASE 64 x 4 + 64 x 4 in both: Bosconian's star pens are set 4 further on,
// after its bullets, so its stars' colours are 4 entries off, as in MAME)
#define GG_STARS_BASE (64 * 4 + 64 * 4)
// xevious palette: 128 x 4 (background) + 64 x 8 (sprites) + 64 x 2 (foreground)
#define XV_NPENS (128 * 4 + 64 * 8 + 64 * 2)
// digdug palette: 16 x 2 (text) + 64 x 4 (sprites) + 64 x 4 (playfield)
#define DD_NPENS (16 * 2 + 64 * 4 + 64 * 4)

// starfield_05xx.cpp
#define LFSR_HIT_MASK 0xFA14
#define LFSR_HIT_VALUE 0x7800
#define LFSR_SEED 0x7FFF
#define SF_MAX_HITS 1024

enum { M_GALAGA, M_XEVIOUS, M_DIGDUG, M_BOSCO };
enum { CPU_MAIN, CPU_SUB, CPU_SUB2, NZ80 };
enum { C50, C51, C53, C54 };     // (the custom MCUs' kinds)
#define MAX_MCU 4
#define NDEV (NZ80 + MAX_MCU)

// ---- the set's configuration ----
static int s_m;
static int s_vbl;                 // (the vblank's first line: 224, Bosconian 240)
static int s_y0;                  // (the visible area's first line: 0, Bosconian 16)
static uint8_t *s_rom[3], *s_proms, *s_wave, *s_gfx3, *s_gfx4;
static uint32_t s_gfx4_size;
static uint8_t *s_chr, *s_bgchr, *s_spr;   // decoded, a byte a pixel
static uint32_t s_chr_n, s_bgchr_n, s_spr_n;
static int s_npens;
static uint32_t s_pal[MAX_PENS];
static uint8_t s_ind[MAX_PENS];   // (pen_indirect)
static int s_port_in0, s_port_in1, s_port_dswa, s_port_dswb;

static int s_nmcu;
static int s_mcu_kind[MAX_MCU];
static uint8_t s_mcu_q3[MAX_MCU]; // (reset by the misclatch's Q3; else by Bosconian's videolatch Q7)
static const uint8_t *s_mcurom[MAX_MCU];
static int s_n06;                 // (the 06XX count)
static int s_ch[2][4];            // (each 06XX's channels: the MCU on each, -1 none)
static int s_n06_cpu[2];          // (the CPU each 06XX's NMI goes to)
static int s_n06_tick[2];         // (each 06XX's clock in Z80 clocks: 18.432 MHz / 6 / 64, Bosconian's second / 512)
static int s_mcu51;               // (the 51XX: its timer pin on the vblank)

static z80 s_z80[3];
static mb88 s_mcu[MAX_MCU];
static uint8_t *s_ram;            // (the shared RAM, RAM_SIZE, saved)
static uint8_t *s_page[256];      // (the RAM pages, read and written directly)
static const uint8_t *s_rmap[3][256];
static namco_wsg_t s_wsg;
static int32_t s_mix[16];

// the starfield's LFSR sequence from the seed: its length and its hits (index, star set, colour)
static uint32_t s_lfsr_n;
static struct { uint32_t idx; uint8_t set, color; } s_hits[SF_MAX_HITS];
static int s_nhits;

// ---- the board's state (saved) ----
typedef struct {
	uint8_t ctrl, state, stretch, on, nmi_line;
	int64_t next, period;
} n06_t;

static struct {
	uint8_t misc, video;      // (the LS259s' outputs: misclatch, videolatch)
	uint8_t main_irq_mask, sub_irq_mask, sub2_nmi_mask;
	uint8_t in_reset[NDEV];   // (RESET held: the device's time runs on, it does not execute)
	int32_t irq_line[3];      // (the Z80s' IRQ lines as z80_run reads them)
	n06_t n06[2];
	// the customs' glue (namco_5xxx_device: m_cmd, m_portO, m_rw; the 54XX's outputs)
	struct { uint8_t cmd, porto, rw, o, r1; } mc[MAX_MCU];
	// 05XX starfield
	uint8_t sf_enable, sf_set_a, sf_set_b;
	uint16_t sf_pre, sf_post;
	uint32_t sf_idx;          // (the LFSR: its index in the sequence)
	// xevious: the CRTC latches (bg scroll x, fg scroll x, bg scroll y, fg scroll y), flip, the 9B BS latches
	uint16_t xv_scroll[4];
	uint8_t xv_flip;
	int32_t xv_bs[2];
	// digdug: the ER2055
	uint8_t er_ctrl, er_addr, er_data;
	uint8_t earom[0x40];
	// bosco: the radar attributes, the playfield's scroll, the star control, _STARCLR
	uint8_t bs_radarattr[0x10];
	uint8_t bs_scrollx, bs_scrolly, bs_starcontrol, bs_starclr;
	int64_t t;                // (the scheduler's base time, Z80 clocks)
	int64_t cpu_t[NDEV];      // (each device's time, Z80 clocks)
	uint64_t snd_frac;
} b;

// ---- the drawing's copy ----
typedef struct {
	uint8_t ram[RAM_SIZE];
	uint8_t flip, video, sf_on, sf_a, sf_b;
	uint16_t scroll[4];
	uint8_t radarattr[0x10];
	uint32_t sf_start;
} snap_t;
static snap_t *s_snap;

// ---- the synced changes (MAME's synchronize / set_input_line from a CPU: applied at the end of the timeslice) ----
enum { P_IRQ_CLEAR, P_RESET, P_N06_CTRL, P_N06_DATA };
static struct { uint8_t kind, a, v; int64_t t; } s_pend[32];
static int s_npend;
static int64_t s_now;   // (the time of the running CPU's memory access, for post)

static void post(int kind, int a, int v)
{
	if (s_npend < (int)(sizeof(s_pend) / sizeof(s_pend[0]))) {
		s_pend[s_npend].kind = (uint8_t)kind;
		s_pend[s_npend].a = (uint8_t)a;
		s_pend[s_npend].v = (uint8_t)v;
		s_pend[s_npend].t = s_now;
		s_npend++;
	}
	z80_break = 1;
}

// ---- 06XX ----
static void set_nmi(int n, int state)
{
	const int cpu = s_n06_cpu[n];
	if (b.in_reset[cpu])   // (not while the CPU is held in reset)
		return;
	if (state && !b.n06[n].nmi_line)
		z80_gen_nmi(&s_z80[cpu]);
	b.n06[n].nmi_line = (uint8_t)(state != 0);
}

static void n06_rw(int n, int ch, int state)   // (the 50XX / 51XX: rw_sync)
{
	const int m = s_ch[n][ch];
	if (m >= 0 && (s_mcu_kind[m] == C50 || s_mcu_kind[m] == C51))
		b.mc[m].rw = (uint8_t)state;
}

static void n06_chipsel(int n, int ch, int state)   // (namco_5xxx_device::chip_select)
{
	const int m = s_ch[n][ch];
	if (m >= 0)
		mb88_set_irq(&s_mcu[m], state);
}

static void n06_edge(int n)   // nmi_generate
{
	n06_t *x = &b.n06[n];
	const uint8_t c = x->ctrl;
	x->state ^= 1;
	if (x->state)
		for (int ch = 0; ch < 4; ch++)
			n06_rw(n, ch, (c >> 4) & 1);
	set_nmi(n, x->state && !x->stretch);
	x->stretch = 0;
	for (int ch = 0; ch < 4; ch++)
		n06_chipsel(n, ch, ((c >> ch) & 1) && x->state);
	x->next += x->period;
}

static void n06_ctrl_sync(int n, uint8_t data, int64_t now)
{
	n06_t *x = &b.n06[n];
	const int tick = s_n06_tick[n];
	x->ctrl = data;
	if ((data & 0xe0) == 0) {
		x->on = 0;
		x->state = 0;
		set_nmi(n, 0);
		for (int ch = 0; ch < 4; ch++)
			n06_chipsel(n, ch, 0);
	} else {
		if (data & 0x10) {   // (NMI cleared at once on a read, the next pulse suppressed)
			set_nmi(n, 0);
			x->stretch = 1;
		} else
			x->stretch = 0;
		x->period = (int64_t)(tick / 2) << ((data & 0xe0) >> 5);
		// (the next clock edge: as_ticks(now) + 1; MAME's time of a CPU clock on the tick grid is a hair before the
		// tick (the clock's attoseconds truncated), so a write right on a tick has its edge at once)
		x->next = (now + tick - 1) / tick * tick;
		x->on = 1;
	}
}

static void n06_data_sync(int n, uint8_t data)
{
	const n06_t *x = &b.n06[n];
	if (x->ctrl & 0x10)   // (write in read mode)
		return;
	for (int ch = 0; ch < 4; ch++) {
		const int m = s_ch[n][ch];
		if (!((x->ctrl >> ch) & 1) || m < 0)
			continue;
		if (s_mcu_kind[m] == C51)
			b.mc[m].porto = data;   // (namco_51xx_device::write_sync)
		else if (s_mcu_kind[m] == C50 || s_mcu_kind[m] == C54)
			b.mc[m].cmd = data;
	}
}

static uint8_t n06_data_r(int n)
{
	const n06_t *x = &b.n06[n];
	if (!(x->ctrl & 0x10))   // (read in write mode)
		return 0;
	uint8_t r = 0xff;
	for (int ch = 0; ch < 4; ch++) {
		const int m = s_ch[n][ch];
		if (((x->ctrl >> ch) & 1) && m >= 0 && s_mcu_kind[m] != C54)
			r &= b.mc[m].porto;
	}
	return r;
}

// ---- the custom MCUs' pins ----
static uint8_t mcu_k(void *u)
{
	const int m = (int)(intptr_t)u;
	switch (s_mcu_kind[m]) {
	case C51: return (uint8_t)((b.mc[m].rw << 3) | (b.mc[m].porto & 7));
	case C53:   // (the misclatch's MOD bits Q7 / Q6 / Q5 on K3 / K2 / K1)
		return (uint8_t)((((b.misc >> 7) & 1) << 3) | (((b.misc >> 6) & 1) << 2) | (((b.misc >> 5) & 1) << 1));
	default: return (uint8_t)(b.mc[m].cmd >> 4);
	}
}

static uint8_t mcu_r(void *u, int port)
{
	const int m = (int)(intptr_t)u;
	switch (s_mcu_kind[m]) {
	case C51: {
		const uint32_t v = rbx_port_read(port < 2 ? s_port_in0 : s_port_in1);
		return (uint8_t)((port & 1 ? v >> 4 : v) & 0x0f);
	}
	case C53: {
		const uint32_t v = rbx_port_read(port < 2 ? s_port_dswa : s_port_dswb);
		return (uint8_t)((port & 1 ? v >> 4 : v) & 0x0f);
	}
	case C50:
		return port == 0 ? (uint8_t)(b.mc[m].cmd & 0x0f) : port == 2 ? (uint8_t)(b.mc[m].rw & 1) : 0;
	default:
		return port == 0 ? (uint8_t)(b.mc[m].cmd & 0x0f) : 0;
	}
}

static void mcu_o(void *u, uint8_t v, uint8_t mask)
{
	const int m = (int)(intptr_t)u;
	(void)mask;
	if (s_mcu_kind[m] == C54)
		b.mc[m].o = v;   // (to the discrete sound)
	else
		b.mc[m].porto = v;
}

static void mcu_rw(void *u, int port, uint8_t v)
{
	const int m = (int)(intptr_t)u;
	if (s_mcu_kind[m] == C54 && port == 1)
		b.mc[m].r1 = v;
}

// ---- the LS259s ----
static void misclatch_w(int bit, int d)
{
	if (((b.misc >> bit) & 1) == d)
		return;
	b.misc = (uint8_t)(b.misc ^ (1 << bit));
	switch (bit) {
	case 0:   // irq1_clear_w
		b.main_irq_mask = (uint8_t)d;
		if (!d)
			post(P_IRQ_CLEAR, CPU_MAIN, 0);
		break;
	case 1:   // irq2_clear_w
		b.sub_irq_mask = (uint8_t)d;
		if (!d)
			post(P_IRQ_CLEAR, CPU_SUB, 0);
		break;
	case 2:   // nmion_w
		b.sub2_nmi_mask = (uint8_t)!d;
		break;
	case 3:   // the sub CPUs' and the customs' RESET (inverted)
		post(P_RESET, CPU_SUB, !d);
		post(P_RESET, CPU_SUB2, !d);
		for (int m = 0; m < s_nmcu; m++)
			if (s_mcu_q3[m])
				post(P_RESET, NZ80 + m, !d);
		break;
	default:
		break;
	}
}

static void videolatch_w(int bit, int d)
{
	if (((b.video >> bit) & 1) == d)
		return;
	b.video = (uint8_t)(b.video ^ (1 << bit));
	if (s_m == M_BOSCO && bit == 7)   // (the second 50XX's (and the 52XX's) RESET, active low)
		for (int m = 0; m < s_nmcu; m++)
			if (!s_mcu_q3[m])
				post(P_RESET, NZ80 + m, !d);
}

// ---- xevious: the 9B logic (xevious_bb_r) ----
static uint8_t xevious_bb_r(int offset)
{
	const uint8_t *rom2a = s_gfx4, *rom2b = rom2a + 0x1000, *rom2c = rom2a + 0x3000;
	int dat1, dat2;
	const int adr_2b = ((b.xv_bs[1] & 0x7e) << 6) | ((b.xv_bs[0] & 0xfe) >> 1);
	if (adr_2b & 1)
		dat1 = ((rom2a[adr_2b >> 1] & 0xf0) << 4) | rom2b[adr_2b];   // high bits select
	else
		dat1 = ((rom2a[adr_2b >> 1] & 0x0f) << 8) | rom2b[adr_2b];   // low bits select
	int adr_2c = ((dat1 & 0x1ff) << 2) | ((b.xv_bs[1] & 1) << 1) | (b.xv_bs[0] & 1);
	if (dat1 & 0x400) adr_2c ^= 1;
	if (dat1 & 0x200) adr_2c ^= 2;
	if (offset & 1)
		dat2 = rom2c[adr_2c | 0x800];   // BB1
	else {
		dat2 = rom2c[adr_2c];   // BB0, bits 6 / 7 swapped, flipped x / y
		dat2 = (dat2 & 0x3f) | ((dat2 & 0x40) << 1) | ((dat2 & 0x80) >> 1);
		if (dat1 & 0x400) dat2 ^= 0x40;
		if (dat1 & 0x200) dat2 ^= 0x80;
	}
	return (uint8_t)dat2;
}

static void xevious_vh_latch_w(int offset, uint8_t data)
{
	const int scroll = data + ((offset & 0x01) << 8);   // A0 -> D8
	const int reg = (offset & 0xf0) >> 4;
	if (reg < 4)
		b.xv_scroll[reg] = (uint16_t)scroll;
	else if (reg == 7)
		b.xv_flip = (uint8_t)(scroll & 1);
}

// ---- digdug: the ER2055 ----
#define ER_CK 0x01
#define ER_C1 0x02
#define ER_C2 0x04
#define ER_CS1 0x08
#define ER_CS2 0x10

static void er_update(void)
{
	switch (b.er_ctrl & (ER_C1 | ER_C2)) {
	case 0: b.earom[b.er_addr] &= b.er_data; break;   // write (erasing required: an AND)
	case ER_C2: b.earom[b.er_addr] = 0xff; break;      // erase
	default: break;
	}
}

static void earom_control_w(uint8_t data)   // CK = DB0, C1 = /DB1, C2 = DB2, CS1 = DB3, /CS2 = GND
{
	const uint8_t old = b.er_ctrl;
	b.er_ctrl = (uint8_t)((old & ER_CK) | (!((data >> 1) & 1) ? ER_C1 : 0) | ((data >> 2) & 1 ? ER_C2 : 0) |
	                      ((data >> 3) & 1 ? ER_CS1 : 0) | ER_CS2);
	if ((b.er_ctrl & (ER_CS1 | ER_CS2)) == (ER_CS1 | ER_CS2) && b.er_ctrl != old)
		er_update();
	const uint8_t old2 = b.er_ctrl;   // set_clk
	if (data & 1)
		b.er_ctrl |= ER_CK;
	else
		b.er_ctrl &= (uint8_t)~ER_CK;
	if ((b.er_ctrl & (ER_CS1 | ER_CS2)) == (ER_CS1 | ER_CS2) && b.er_ctrl != old2 && !(data & 1)) {
		if (b.er_ctrl & ER_C1)
			b.er_data = b.earom[b.er_addr];
		er_update();
	}
}

// ---- the CPUs' maps (galaga_map, xevious_map, digdug_map, bosco_map: the same for the three CPUs) ----
static uint8_t mem_r(void *ctx, uint16_t a)
{
	const int cpu = (int)(intptr_t)ctx;
	if (a < 0x4000) return s_rom[cpu][a];
	const uint8_t *p = s_page[a >> 8];
	if (p) return p[a & 0xff];
	if (a >= 0x6800 && a < 0x6808 && s_m != M_DIGDUG) {   // bosco_dsw_r
		const int o = a & 7;
		return (uint8_t)(((rbx_port_read(s_port_dswb) >> o) & 1) | (((rbx_port_read(s_port_dswa) >> o) & 1) << 1));
	}
	if (a >= 0x7000 && a < 0x7100) return n06_data_r(0);
	if (a == 0x7100) return b.n06[0].ctrl;
	if (s_m == M_BOSCO) {
		if (a >= 0x9000 && a < 0x9100) return n06_data_r(1);
		if (a == 0x9100) return b.n06[1].ctrl;
	}
	if (s_m == M_XEVIOUS && a >= 0xf000) return xevious_bb_r(a & 1);
	if (s_m == M_DIGDUG && a >= 0xb800 && a < 0xb840) return b.er_data;
	return 0;
}

static void n06_ctrl_w(void *ctx, int n, uint8_t v)
{
	// (MAME's time of the write: the start of its memory cycle, 3 clocks before this core's instruction end)
	const int cpu = (int)(intptr_t)ctx;
	s_now = b.cpu_t[cpu] + (long)(s_z80[cpu].cyc - (unsigned long)b.cpu_t[cpu]) - 3;
	post(P_N06_CTRL, n, v);
}

static void mem_w(void *ctx, uint16_t a, uint8_t v)
{
	if (a < 0x4000)
		return;
	uint8_t *p = s_page[a >> 8];
	if (p) {
		p[a & 0xff] = v;
		return;
	}
	if (a >= 0x6800 && a < 0x6820) namco_wsg_pacman_sound_w(&s_wsg, a & 0x1f, v);
	else if (a >= 0x6820 && a < 0x6828) misclatch_w(a & 7, v & 1);
	else if (a >= 0x7000 && a < 0x7100) post(P_N06_DATA, 0, v);
	else if (a == 0x7100) n06_ctrl_w(ctx, 0, v);
	else if (s_m == M_XEVIOUS) {
		if (a >= 0xd000 && a < 0xd080) xevious_vh_latch_w(a & 0x7f, v);
		else if (a >= 0xf000) b.xv_bs[a & 1] = v;
	} else if (s_m == M_BOSCO) {
		if (a >= 0x9000 && a < 0x9100) post(P_N06_DATA, 1, v);
		else if (a == 0x9100) n06_ctrl_w(ctx, 1, v);
		else if (a >= 0x9800 && a < 0x9810) b.bs_radarattr[a & 0x0f] = v;
		else if (a == 0x9810) b.bs_scrollx = v;
		else if (a == 0x9820) b.bs_scrolly = v;
		else if (a == 0x9830) b.bs_starcontrol = v;
		else if (a == 0x9840) b.bs_starclr = 0;   // (on any write, the starfield on)
		else if (a >= 0x9870 && a < 0x9878) videolatch_w(a & 7, v & 1);
	} else if (a >= 0xa000 && a < 0xa008) {   // videolatch (write_d0)
		videolatch_w(a & 7, v & 1);
	} else if (s_m == M_DIGDUG) {
		if (a >= 0xb800 && a < 0xb840) {   // earom_write
			b.er_addr = a & 0x3f;
			b.er_data = v;
		} else if (a == 0xb840)
			earom_control_w(v);
	}
	// (0x6830: the watchdog)
}

// ---- the 05XX starfield ----
static uint16_t lfsr_next(uint16_t lfsr)
{
	const uint16_t bit = (uint16_t)((lfsr >> 0) ^ (lfsr >> 3) ^ (lfsr >> 5) ^ (lfsr >> 10));
	return (uint16_t)((lfsr >> 1) | (bit << 15));
}

static void lfsr_build(void)
{
	uint16_t l = LFSR_SEED;
	uint32_t i = 0;
	s_nhits = 0;
	do {
		if ((l & LFSR_HIT_MASK) == LFSR_HIT_VALUE && s_nhits < SF_MAX_HITS) {
			uint8_t color = (uint8_t)((l >> 5) & 0x7);
			color |= (uint8_t)((l << 3) & 0x18);
			color |= (uint8_t)((l << 2) & 0x20);
			s_hits[s_nhits].idx = i;
			s_hits[s_nhits].set = (uint8_t)(((l >> 10) & 1) << 1 | ((l >> 8) & 1));   // bitswap<2>(lfsr, 10, 8)
			s_hits[s_nhits].color = (uint8_t)(~color & 0x3f);
			s_nhits++;
		}
		l = lfsr_next(l);
		i++;
	} while (l != LFSR_SEED && i < 0x10000);
	s_lfsr_n = i;
}

static uint32_t lfsr_adv(uint32_t idx, uint32_t n) { return (uint32_t)(((uint64_t)idx + n) % s_lfsr_n); }

// set_scroll_speed / set_active_starfield_sets / enable_starfield, at the vblank's falling edge (screen_vblank_galaga:
// X only, SCROLL_Y tied to ground; screen_vblank_bosco: X and Y from the star control)
static void starfield_latch(void)
{
	static const int speed_x[8] = { 0, 1, 2, 3, -4, -3, -2, -1 };
	static const int pre[8] = { 22, 23, 22, 23, 19, 20, 20, 22 }, post_[8] = { 10, 10, 12, 12, 9, 9, 10, 9 };
	int ix, iy, on;
	if (s_m == M_BOSCO) {
		ix = b.bs_starcontrol & 0x07;
		iy = (b.bs_starcontrol & 0x38) >> 3;
		b.sf_set_a = (b.video >> 4) & 1;
		b.sf_set_b = (uint8_t)(((b.video >> 5) & 1) | 2);
		on = !b.bs_starclr;
	} else {
		ix = b.video & 7;
		iy = 0;
		b.sf_set_a = (b.video >> 3) & 1;
		b.sf_set_b = (uint8_t)(((b.video >> 4) & 1) | 2);
		on = (b.video >> 5) & 1;
	}
	b.sf_pre = (uint16_t)(pre[iy] * 256 + speed_x[ix]);
	b.sf_post = (uint16_t)(post_[iy] * 256);
	if (!on)
		b.sf_idx = 0;   // (LFSR_SEED)
	b.sf_enable = (uint8_t)on;
}

// ---- drawing ----
static inline int scan36(int c, int r)   // (36 x 28 from the 32 x 32 RAM)
{
	const int row = r + 2, col = c - 2;
	return (col & 0x20) ? row + ((col & 0x1f) << 5) : col + (row << 5);
}

// one 8x8 tile of a 36 x 28 tilemap at its screen place; flip: the screen flipped (the place mirrored, the glyph's
// flips toggled); trans_pen: the pen value left out (transparent_pen, -1 none); ind_trans: the pens whose indirect
// colour is that left out (configure_groups, -1 none)
static void tile36(uint16_t *bm, int pitch, int c, int r, int flip, const uint8_t *glyph, int fx, int fy, int base,
                   int trans_pen, int ind_trans)
{
	const int x0 = flip ? VIS_W - 8 - c * 8 : c * 8, y0 = flip ? VIS_H - 8 - r * 8 : r * 8;
	fx ^= flip;
	fy ^= flip;
	for (int y = 0; y < 8; y++) {
		const uint8_t *s = glyph + (fy ? 7 - y : y) * 8;
		uint16_t *d = bm + (y0 + y) * pitch + x0;
		for (int x = 0; x < 8; x++) {
			const int p = s[fx ? 7 - x : x];
			if (p == trans_pen || (ind_trans >= 0 && s_ind[base + p] == ind_trans))
				continue;
			d[x] = (uint16_t)(base + p);
		}
	}
}

// drawgfx transmask of a 16x16 sprite (pens whose indirect colour is trans_ind left out), clipped to x cx0 .. cx1 - 1
static void draw_sprite(uint16_t *bm, int pitch, uint32_t code, int base, int trans_ind, int fx, int fy, int sx, int sy,
                        int cx0, int cx1)
{
	const uint8_t *src = s_spr + rbx_wrap(code, s_spr_n) * 256;
	const int x0 = sx < cx0 ? cx0 - sx : 0, x1 = sx + 16 > cx1 ? cx1 - sx : 16;
	const int y0 = sy < 0 ? -sy : 0, y1 = sy + 16 > VIS_H ? VIS_H - sy : 16;
	for (int j = y0; j < y1; j++) {
		const uint8_t *s = src + (fy ? 15 - j : j) * 16;
		uint16_t *d = bm + (sy + j) * pitch + sx;
		for (int i = x0; i < x1; i++) {
			const int p = s[fx ? 15 - i : i];
			if (s_ind[base + p] != trans_ind)
				d[i] = (uint16_t)(base + p);
		}
	}
}

static void fill_black(uint16_t *bm, int pitch)
{
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = GG_BLACK;
	}
}

// draw_starfield: the frame's hits (offset x / y, the X limit, flip: 64 pixels on), clipped to x cx0 .. cx1 - 1
static void draw_stars(const snap_t *sn, uint16_t *bm, int pitch, int off_x, int off_y, int lim_x, int flip, int cx0,
                       int cx1)
{
	if (!sn->sf_on)
		return;
	for (int k = 0; k < s_nhits; k++) {
		const uint32_t d = (s_hits[k].idx + s_lfsr_n - sn->sf_start) % s_lfsr_n;
		if (d >= VIS_H * 256)
			continue;
		const int set = s_hits[k].set;
		if (set != sn->sf_a && set != sn->sf_b)
			continue;
		const int x = off_x + (int)(d & 255), y = off_y + (int)(d >> 8) - s_y0;
		if (x >= lim_x)
			continue;
		const int dx = flip ? x + 64 : x;
		if (dx >= cx0 && dx < cx1 && y >= 0 && y < VIS_H)
			bm[y * pitch + dx] = (uint16_t)(GG_STARS_BASE + s_hits[k].color);
	}
}

// -- galaga --
static void gg_render(const snap_t *sn, uint16_t *bm, int pitch)
{
	static const int gfx_offs[2][2] = { { 0, 1 }, { 2, 3 } };
	fill_black(bm, pitch);
	draw_stars(sn, bm, pitch, 16, 0, 256 + 16, 0, 0, VIS_W);
	const uint8_t *s1 = sn->ram + 0x0800 + 0x380, *s2 = sn->ram + 0x0c00 + 0x380, *s3 = sn->ram + 0x1000 + 0x380;
	for (int offs = 0; offs < 0x80; offs += 2) {
		const int sprite = s1[offs] & 0x7f;
		const int color = s1[offs + 1] & 0x3f;
		const int sx = s2[offs + 1] - 40 + 0x100 * (s3[offs + 1] & 3);
		int sy = 256 - s2[offs] + 1;   // sprites are buffered and delayed by one scanline
		int flipx = s3[offs] & 0x01, flipy = (s3[offs] & 0x02) >> 1;
		const int sizex = (s3[offs] & 0x04) >> 2, sizey = (s3[offs] & 0x08) >> 3;
		sy -= 16 * sizey;
		sy = (sy & 0xff) - 32;   // fix wraparound
		if (sn->flip) {
			flipx ^= 1;
			flipy ^= 1;
		}
		for (int y = 0; y <= sizey; y++)
			for (int x = 0; x <= sizex; x++)
				draw_sprite(bm, pitch, (uint32_t)(sprite + gfx_offs[y ^ (sizey * flipy)][x ^ (sizex * flipx)]),
				            256 + color * 4, 0x0f, flipx, flipy, sx + 16 * x, sy + 16 * y, 0, VIS_W);
	}
	const int flip = sn->flip;
	for (int r = 0; r < 28; r++)
		for (int c = 0; c < 36; c++) {
			const int idx = scan36(c, r);
			const int color = sn->ram[idx + 0x400] & 0x3f;
			const int code = (sn->ram[idx] & 0x7f) | (flip ? 0x80 : 0);
			// (flipped: the x-flipped character set with TILE_FLIPX, so the glyph only flipped in Y)
			tile36(bm, pitch, c, r, flip, s_chr + code * 64, flip, 0, color * 4, -1, 0x1f);
		}
}

// -- xevious --
// a 64 x 32 tilemap (TILEMAP_SCAN_ROWS) scrolled and flipped as MAME's tilemap: dx / dy, dx / dy when flipped
static void xv_draw_layer(const snap_t *sn, uint16_t *bm, int pitch, int fg)
{
	static const int dx[2] = { -20, -32 }, dxf[2] = { 288 + 27, 288 + 32 }, dy[2] = { -16, -18 }, dyf[2] = { -16, -10 };
	const int flip = sn->flip;
	const uint8_t *vram = sn->ram + (fg ? 0x3000 : 0x3800), *cram = sn->ram + (fg ? 0x2000 : 0x2800);
	const int sx = sn->scroll[fg ? 1 : 0], sy = sn->scroll[fg ? 3 : 2];
	for (int y = 0; y < VIS_H; y++) {
		const int m = ((flip ? VIS_H - 1 - y - dyf[fg] : y - dy[fg]) + sy) & 255;
		const int row = m >> 3;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int l = ((flip ? VIS_W - 1 - x - dxf[fg] : x - dx[fg]) + sx) & 511;
			const int idx = row * 64 + (l >> 3);
			const uint8_t attr = cram[idx];
			int fx = (attr >> 6) & 1, fy = (attr >> 7) & 1;
			const uint8_t *glyph;
			int base;
			if (fg) {
				const int color = ((attr & 0x03) << 4) | ((attr & 0x3c) >> 2);
				glyph = s_chr + (uint32_t)(vram[idx] | (flip ? 0x100 : 0)) * 64;
				fx ^= flip;   // (the x-flipped character set)
				base = 128 * 4 + 64 * 8 + color * 2;
			} else {
				const uint8_t code = vram[idx];
				const int color = ((attr & 0x3c) >> 2) | ((code & 0x80) >> 3) | ((attr & 0x03) << 5);
				glyph = s_bgchr + (uint32_t)(code + ((attr & 0x01) << 8)) * 64;
				base = color * 4;
			}
			fx ^= flip;
			fy ^= flip;
			const int p = glyph[(fy ? 7 - (m & 7) : (m & 7)) * 8 + (fx ? 7 - (l & 7) : (l & 7))];
			if (fg && p == 0)   // (set_transparent_pen(0))
				continue;
			d[x] = (uint16_t)(base + p);
		}
	}
}

static void xv_render(const snap_t *sn, uint16_t *bm, int pitch)
{
	xv_draw_layer(sn, bm, pitch, 0);
	const uint8_t *spriteram = sn->ram + 0x1800 + 0x780, *spriteram_2 = sn->ram + 0x0800 + 0x780;
	const uint8_t *spriteram_3 = sn->ram + 0x1000 + 0x780;
	for (int offs = 0; offs < 0x80; offs += 2) {
		if (spriteram[offs + 1] & 0x40)   // (I'm not sure about this one)
			continue;
		int code = (spriteram_3[offs] & 0x80) ? (spriteram[offs] & 0x3f) + 0x100 : spriteram[offs];
		const int color = (spriteram[offs + 1] & 0x7f) % 64;
		int flipx = (spriteram_3[offs] & 4) != 0, flipy = (spriteram_3[offs] & 8) != 0;
		const int sx = spriteram_2[offs + 1] - 40 + 0x100 * (spriteram_3[offs + 1] & 1);
		const int sy = 28 * 8 - spriteram_2[offs] - 1;
		if (sn->flip) {
			flipx = !flipx;
			flipy = !flipy;
		}
		const int base = 128 * 4 + color * 8;
#define XS(c, x, y) draw_sprite(bm, pitch, (uint32_t)(c), base, 0x80, flipx, flipy, (x), (y), 0, VIS_W)
		if (spriteram_3[offs] & 2) {   // double height (?)
			if (spriteram_3[offs] & 1) {   // double width, double height
				code &= ~3;
				XS(code + 3, flipx ? sx : sx + 16, flipy ? sy - 16 : sy);
				XS(code + 1, flipx ? sx : sx + 16, flipy ? sy : sy - 16);
			}
			code &= ~2;
			XS(code + 2, flipx ? sx + 16 : sx, flipy ? sy - 16 : sy);
			XS(code, flipx ? sx + 16 : sx, flipy ? sy : sy - 16);
		} else if (spriteram_3[offs] & 1) {   // double width
			code &= ~1;
			XS(code, flipx ? sx + 16 : sx, flipy ? sy - 16 : sy);
			XS(code + 1, flipx ? sx : sx + 16, flipy ? sy - 16 : sy);
		} else
			XS(code, sx, sy);
#undef XS
	}
	xv_draw_layer(sn, bm, pitch, 1);
}

// -- digdug --
static void dd_render(const snap_t *sn, uint16_t *bm, int pitch)
{
	static const int gfx_offs[2][2] = { { 0, 1 }, { 2, 3 } };
	const int flip = sn->flip;
	const int bg_select = sn->video & 0x03, bg_color_bank = sn->video & 0x30;
	const int tx_color_mode = (sn->video >> 2) & 1, bg_disable = (sn->video >> 3) & 1;
	for (int r = 0; r < 28; r++)
		for (int c = 0; c < 36; c++) {
			const int idx = scan36(c, r);
			const int code = s_gfx4[(idx | (bg_select << 10)) & (s_gfx4_size - 1)];
			const int color = (bg_disable ? 0xf : (code >> 4)) | bg_color_bank;
			tile36(bm, pitch, c, r, flip, s_bgchr + (uint32_t)code * 64, 0, 0, 16 * 2 + 64 * 4 + color * 4, -1, -1);
		}
	for (int r = 0; r < 28; r++)
		for (int c = 0; c < 36; c++) {
			const uint8_t code = sn->ram[scan36(c, r)];
			const int color = tx_color_mode ? (code & 0x0f) : (((code >> 4) & 0x0e) | ((code >> 3) & 2));
			tile36(bm, pitch, c, r, flip, s_chr + (uint32_t)((code & 0x7f) | (flip ? 0x80 : 0)) * 64, flip, 0, color * 2, 0,
			       -1);
		}
	const uint8_t *s1 = sn->ram + 0x0800 + 0x380, *s2 = sn->ram + 0x0c00 + 0x380, *s3 = sn->ram + 0x1000 + 0x380;
	for (int offs = 0; offs < 0x80; offs += 2) {
		int sprite = s1[offs];
		const int color = s1[offs + 1] & 0x3f;
		const int sx = s2[offs + 1] - 40 + 1;
		int sy = 256 - s2[offs] + 1;   // sprites are buffered and delayed by one scanline
		int flipx = s3[offs] & 0x01, flipy = (s3[offs] & 0x02) >> 1;
		const int size = (sprite & 0x80) >> 7;
		if (size)
			sprite = (sprite & 0xc0) | ((sprite & ~0xc0) << 2);
		sy -= 16 * size;
		sy = (sy & 0xff) - 32;   // fix wraparound
		if (flip) {
			flipx ^= 1;
			flipy ^= 1;
		}
		for (int y = 0; y <= size; y++)
			for (int x = 0; x <= size; x++) {   // (the upper and lower columns masked; the wraparound copy)
				const uint32_t code = (uint32_t)(sprite + gfx_offs[y ^ (size * flipy)][x ^ (size * flipx)]);
				draw_sprite(bm, pitch, code, 16 * 2 + color * 4, 0x1f, flipx, flipy, (sx + 16 * x) & 0xff, sy + 16 * y,
				            2 * 8, 34 * 8);
				draw_sprite(bm, pitch, code, 16 * 2 + color * 4, 0x1f, flipx, flipy, ((sx + 16 * x) & 0xff) + 0x100,
				            sy + 16 * y, 2 * 8, 34 * 8);
			}
	}
}

// -- bosco --
// the playfield (32 x 32, TILEMAP_SCAN_ROWS, scrolled) or the radar (8 x 32), configure_groups 0x1f, clipped to x
// cx0 .. cx1 - 1; the screen's lines 16 - 239 (the tilemap flip about the visible area's centre)
static void bs_draw_layer(const snap_t *sn, uint16_t *bm, int pitch, int fg, int cx0, int cx1)
{
	const int flip = sn->flip, w = fg ? 64 : 256;
	const int sx = fg ? 0 : sn->scroll[0], sy = fg ? 0 : sn->scroll[1];
	const uint8_t *vram = sn->ram + 0x0800 + (fg ? 0 : 0x400);
	for (int r = 0; r < VIS_H; r++) {
		const int ys = r + 16;
		const int m = ((flip ? 255 - ys : ys) + sy) & 255;
		uint16_t *d = bm + r * pitch;
		for (int x = cx0; x < cx1; x++) {
			const int l = ((flip ? VIS_W - 1 - x : x) + sx) & (w - 1);
			const int idx = (m >> 3) * 32 + (l >> 3);
			const uint8_t attr = vram[idx + 0x800];
			const int color = attr & 0x3f;
			const int fx = (((attr >> 6) & 1) ^ 1) ^ flip, fy = ((attr >> 7) & 1) ^ flip;   // (TILE_FLIPYX ^ TILE_FLIPX)
			const int p = s_chr[(uint32_t)vram[idx] * 64 + (uint32_t)((fy ? 7 - (m & 7) : (m & 7)) * 8 + (fx ? 7 - (l & 7) : (l & 7)))];
			if (s_ind[color * 4 + p] == 0x1f)
				continue;
			d[x] = (uint16_t)(color * 4 + p);
		}
	}
}

static void bs_render(const snap_t *sn, uint16_t *bm, int pitch)
{
	const int flip = sn->flip;
	const int bg0 = flip ? 8 * 8 : 0, bg1 = flip ? VIS_W : 28 * 8;
	const int fg0 = flip ? 0 : 28 * 8, fg1 = flip ? 8 * 8 : VIS_W;
	fill_black(bm, pitch);
	draw_stars(sn, bm, pitch, 0, 16, 224, flip, bg0, bg1);
	const uint8_t *spriteram = sn->ram + 0x0800 + 0x3d4, *spriteram_2 = spriteram + 0x800;
	for (int offs = 0; offs < 0x0c; offs += 2) {
		int sx = spriteram[offs + 1] - 2;
		const int sy = 240 - spriteram_2[offs];
		const int color = spriteram_2[offs + 1] & 0x3f;
		if (flip)
			sx += 32 - 1;
		draw_sprite(bm, pitch, (uint32_t)((spriteram[offs] & 0xfc) >> 2), 256 + color * 4, 0x0f, spriteram[offs] & 1,
		            (spriteram[offs] & 2) != 0, sx, sy - 16, bg0, bg1);
	}
	bs_draw_layer(sn, bm, pitch, 0, bg0, bg1);
	bs_draw_layer(sn, bm, pitch, 1, fg0, fg1);
	const uint8_t *radarx = sn->ram + 0x0800 + 0x3f0, *radary = radarx + 0x800;
	for (int offs = 4; offs < 0x10; offs++) {   // draw_bullets: the 4x4 dots (dotlayout, pens 4-7 transparent)
		int x = radarx[offs] + ((~sn->radarattr[offs] & 0x01) << 8) - 2;
		int y = 251 - radary[offs];
		if (flip) {
			x -= 1;
			y += 2;
		}
		const uint8_t *dot = s_gfx3 + (((sn->radarattr[offs] & 0x0e) >> 1) ^ 0x07) * 16;
		for (int j = 0; j < 4; j++)
			for (int i = 0; i < 4; i++) {
				const int px = x + i, py = y + j - 16;
				if (px < 0 || px >= VIS_W || py < 0 || py >= VIS_H)
					continue;
				const int p = dot[(flip ? j : 3 - j) * 4 + (flip ? i : 3 - i)] & 7;   // (flipx, flipy = !flip)
				if (p < 4)
					bm[py * pitch + px] = (uint16_t)(64 * 4 + 64 * 4 + p);
			}
	}
	// It looks like H offsets 221-223 are skipped over, moving the radar tilemap (including the 'bullets' on it)
	// 3 pixels to the left
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		if (flip)
			for (int x = 63; x >= 0; x--) {
				d[x + 3] = d[x];
				d[x] = GG_BLACK;
			}
		else
			for (int x = 224; x < 288; x++) {
				d[x - 3] = d[x];
				d[x] = GG_BLACK;
			}
	}
}

static void gg_render_frame(void)
{
	const snap_t *sn = s_snap;
	memcpy(rbx_video.palette, s_pal, (size_t)s_npens * sizeof(s_pal[0]));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	switch (s_m) {
	case M_GALAGA: gg_render(sn, bm, pitch); break;
	case M_XEVIOUS: xv_render(sn, bm, pitch); break;
	case M_DIGDUG: dd_render(sn, bm, pitch); break;
	default: bs_render(sn, bm, pitch); break;
	}
}

// the screen update at the vblank's start: the copy for drawing, the starfield's LFSR run through the frame
static void vblank_capture(void)
{
	rbx_video_wait_idle();
	snap_t *sn = s_snap;
	memcpy(sn->ram, s_ram, RAM_SIZE);
	sn->video = b.video;
	if (s_m == M_XEVIOUS) {
		sn->flip = b.xv_flip;
		memcpy(sn->scroll, b.xv_scroll, sizeof(sn->scroll));
	} else if (s_m == M_BOSCO) {
		sn->flip = !(b.video & 1);   // (flip_screen_set, inverted)
		sn->scroll[0] = b.bs_scrollx;
		sn->scroll[1] = b.bs_scrolly;
		memcpy(sn->radarattr, b.bs_radarattr, sizeof(sn->radarattr));
	} else
		sn->flip = (b.video >> 7) & 1;
	sn->sf_on = 0;
	if (s_m == M_GALAGA || s_m == M_BOSCO) {
		sn->sf_on = b.sf_enable;
		sn->sf_a = b.sf_set_a;
		sn->sf_b = b.sf_set_b;
		if (b.sf_enable) {   // (do { } while (--count): a count of 0 runs 65536 times)
			const uint32_t start = lfsr_adv(b.sf_idx, b.sf_pre ? b.sf_pre : 0x10000u);
			sn->sf_start = start;
			b.sf_idx = lfsr_adv(start, VIS_H * 256 + (uint32_t)(b.sf_post ? b.sf_post : 0x10000u));
		}
	}
	rbx_video_frame_done();
}

// ---- scheduling ----
// MAME's: timeslices of the 6 kHz quantum, cut by the timers (the 06XXs' clock edges, the sub2 NMI lines, the
// vblank); a synced change (the 06XXs' control / data writes, the IRQ clears, the RESET lines) ends the running CPU's
// timeslice where it happens, the later devices then run only up to that time, and the change applies at the end of
// the timeslice. The devices run in MAME's order: main, sub, sub2, then the customs. A device held in reset eats its
// time.
static void z80_reset_cpu(int i)
{
	z80 *z = &s_z80[i];
	const unsigned long cyc = (unsigned long)b.cpu_t[i];
	z80_init(z);
	z->read_byte = mem_r;
	z->write_byte = mem_w;
	z->userdata = (void *)(intptr_t)i;
	z->read_map = s_rmap[i];
	z->int_data = 0xff;   // (no IRQ acknowledge callback: the bus reads 0xff)
	z->cyc = cyc;
}

static void apply_pending(void)
{
	for (int k = 0; k < s_npend; k++) {
		const int a = s_pend[k].a, v = s_pend[k].v;
		switch (s_pend[k].kind) {
		case P_IRQ_CLEAR:
			b.irq_line[a] = 0;
			break;
		case P_RESET:
			if (v)
				b.in_reset[a] = 1;
			else if (b.in_reset[a]) {   // (the line released: the device reset, then it runs again)
				if (b.cpu_t[a] < b.t)
					b.cpu_t[a] = b.t;
				if (a < NZ80)
					z80_reset_cpu(a);
				else
					mb88_reset(&s_mcu[a - NZ80]);
				b.in_reset[a] = 0;
			}
			break;
		case P_N06_CTRL:
			n06_ctrl_sync(a, (uint8_t)v, s_pend[k].t < b.t ? s_pend[k].t : b.t);
			break;
		case P_N06_DATA:
			n06_data_sync(a, (uint8_t)v);
			break;
		}
	}
	s_npend = 0;
}

static void run_z80(int i, int64_t target)
{
	z80 *z = &s_z80[i];
	if (b.in_reset[i]) {
		b.cpu_t[i] = target;
		z->cyc = (unsigned long)target;
		return;
	}
	z80_break = 0;
	z80_check_interrupts(z, b.irq_line[i]);   // (MAME takes the interrupts before the next instruction)
	z80_run(z, (unsigned long)target, &b.irq_line[i], 0);
	b.cpu_t[i] += (long)(z->cyc - (unsigned long)b.cpu_t[i]);
	z80_break = 0;
}

static void run_mcu(int i, int64_t target)
{
	if (b.in_reset[i]) {
		b.cpu_t[i] = target;
		return;
	}
	const int64_t d = target - b.cpu_t[i];
	if (d <= 0)
		return;
	const int used = mb88_execute(&s_mcu[i - NZ80], (int)((d + MCU_DIV - 1) / MCU_DIV));
	b.cpu_t[i] += (int64_t)used * MCU_DIV;
}

static void timeslice(int64_t target)
{
	for (int i = CPU_MAIN; i < NZ80; i++) {
		if (b.cpu_t[i] >= target)
			continue;
		run_z80(i, target);
		if (b.cpu_t[i] < target)   // (a sync point)
			target = b.cpu_t[i] > b.t ? b.cpu_t[i] : b.t;
	}
	for (int m = 0; m < s_nmcu; m++)
		run_mcu(NZ80 + m, target);
	b.snd_frac += (uint64_t)(target - b.t);
	b.t = target;
	const int k = (int)(b.snd_frac / SND_DIV);
	if (k > 0) {
		b.snd_frac -= (uint64_t)k * SND_DIV;
		memset(s_mix, 0, (size_t)k * sizeof(s_mix[0]));
		namco_wsg_render(&s_wsg, s_mix, NULL, k, SND_RATE);
		for (int i = 0; i < k; i++)
			rbx_audio_put(s_mix[i]);
	}
	apply_pending();
}

static void gg_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// MAME's screen starts at its vblank's start (vpos at the vblank at time 0, the first vblank one frame on): a frame
	// here runs from a vblank's start to the next; the vblank's end 40 lines on, cpu3_interrupt_callback at lines 64
	// and 192
	const int64_t start = b.t, end = start + FRAME_CYCLES;
	const int64_t ev[3] = { start + (LINES - s_vbl + s_y0) * LINE_CYCLES, start + (LINES - s_vbl + 64) * LINE_CYCLES,
	                        start + (LINES - s_vbl + 192) * LINE_CYCLES };
	while (b.t < end) {
		int64_t target = b.t + QUANTUM;
		if (end < target)
			target = end;
		for (int k = 0; k < 3; k++)
			if (ev[k] > b.t && ev[k] < target)
				target = ev[k];
		for (int n = 0; n < s_n06; n++)
			if (b.n06[n].on && b.n06[n].next < target)
				target = b.n06[n].next > b.t ? b.n06[n].next : b.t;
		timeslice(target);
		for (int n = 0; n < s_n06; n++)
			if (b.n06[n].on && b.n06[n].next <= b.t)
				n06_edge(n);
		if (b.t == ev[0]) {   // the vblank's end: screen_vblank_galaga / _bosco, the 51XX's timer pin
			if (s_m == M_GALAGA || s_m == M_BOSCO)
				starfield_latch();
			mb88_set_tc(&s_mcu[s_mcu51], 1);
		}
		if ((b.t == ev[1] || b.t == ev[2]) && b.sub2_nmi_mask && !b.in_reset[CPU_SUB2])
			z80_gen_nmi(&s_z80[CPU_SUB2]);   // (pulse_input_line NMI)
	}
	// the vblank's start: the frame drawn, vblank_irq, the 51XX's timer pin
	vblank_capture();
	if (b.main_irq_mask)
		b.irq_line[CPU_MAIN] = 1;
	if (b.sub_irq_mask)
		b.irq_line[CPU_SUB] = 1;
	mb88_set_tc(&s_mcu[s_mcu51], 0);
}

// ---- init / reset ----
static void gg_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_ram, 0, RAM_SIZE);
	s_npend = 0;
	z80_break = 0;
	for (int i = 0; i < 3; i++)
		z80_reset_cpu(i);
	static const int types[4] = { MB88_MB8842, MB88_MB8843, MB88_MB8843, MB88_MB8844 };   // (C50, C51, C53, C54)
	for (int m = 0; m < s_nmcu; m++) {
		mb88 *c = &s_mcu[m];
		mb88_init(c, types[s_mcu_kind[m]]);
		c->rom = s_mcurom[m];
		c->rom_size = s_mcu_kind[m] == C50 ? 0x800 : 0x400;
		c->userdata = (void *)(intptr_t)m;
		c->read_k = mcu_k;
		c->read_r = mcu_r;
		c->write_o = mcu_o;
		c->write_r = mcu_rw;
		mb88_reset(c);
	}
	// the LS259s cleared at reset (from 0xff): the IRQ masks off, the sub2 NMI on (nmion_w(0)), the sub CPUs and the
	// customs held in reset
	b.misc = b.video = 0;
	b.sub2_nmi_mask = 1;
	b.in_reset[CPU_SUB] = b.in_reset[CPU_SUB2] = 1;
	for (int m = 0; m < s_nmcu; m++)
		b.in_reset[NZ80 + m] = 1;
	b.sf_idx = 0;
	b.bs_starclr = 1;   // (video_start)
	memset(b.earom, 0xff, sizeof(b.earom));   // (nvram_default)
	if (s_m == M_DIGDUG)
		earom_control_w(0);   // (machine_start)
	namco_wsg_init(&s_wsg, NAMCO_WSG_TYPE_WSG, CPU_CLOCK / 32, 0, s_wave, 144);   // (route 0.90 x 10 / 16)
}

static void gg_exit(void);

// MAME compute_resistor_weights(0, 255, -1.0, ...) for three networks (resistors, pull-downs): all scaled so that the
// network with the greatest output gives 255
static void res_weights(const int *cnt, const int *const *res, double *const *w, const int *pd)
{
	double max = 0.0;
	for (int i = 0; i < 3; i++) {
		double sum = 0.0;
		for (int n = 0; n < cnt[i]; n++) {
			double r0 = pd[i] == 0 ? 1.0 / 1e12 : 1.0 / pd[i];
			double r1 = 1.0 / 1e12;
			for (int j = 0; j < cnt[i]; j++) {
				if (j == n)
					r1 += 1.0 / res[i][j];
				else
					r0 += 1.0 / res[i][j];
			}
			r0 = 1.0 / r0;
			r1 = 1.0 / r1;
			double v = 255.0 * r0 / (r1 + r0);
			if (v < 0)
				v = 0;
			if (v > 255)
				v = 255;
			w[i][n] = v;
			sum += v;
		}
		if (sum > max)
			max = sum;
	}
	const double scale = 255.0 / max;
	for (int i = 0; i < 3; i++)
		for (int n = 0; n < cnt[i]; n++)
			w[i][n] *= scale;
}

static int combine(const double *w, int n, int v)
{
	double s = 0;
	for (int k = 0; k < n; k++)
		s += w[k] * ((v >> k) & 1);
	return (int)(s + 0.5);
}

// the 32 PROM colours through the 1k / 470 / 220 network (galaga, digdug, bosco palettes); with the stars' 64 colours
static void rgb_prom32(uint32_t *ind, int stars)
{
	static const int r3[3] = { 1000, 470, 220 }, r2[2] = { 470, 220 };
	{
		double rw[3], gw[3], bw[2];
		const int cnt[3] = { 3, 3, 2 }, pd[3] = { 0, 0, 0 };
		const int *const res[3] = { r3, r3, r2 };
		double *const w[3] = { rw, gw, bw };
		res_weights(cnt, res, w, pd);
		for (int i = 0; i < 32; i++) {
			const int v = s_proms[i];
			ind[i] = (uint32_t)combine(rw, 3, v) << 16 | (uint32_t)combine(gw, 3, v >> 3) << 8 | (uint32_t)combine(bw, 2, v >> 6);
		}
	}
	if (stars) {   // the stars: r/g low bit is n/c and effectively becomes a pulldown
		double rw[2], gw[2], bw[2];
		const int cnt[3] = { 2, 2, 2 }, pd[3] = { 1000, 1000, 0 };
		const int *const res[3] = { r2, r2, r2 };
		double *const w[3] = { rw, gw, bw };
		res_weights(cnt, res, w, pd);
		for (int i = 0; i < 64; i++)
			ind[32 + i] = (uint32_t)combine(rw, 2, i) << 16 | (uint32_t)combine(gw, 2, i >> 2) << 8 | (uint32_t)combine(bw, 2, i >> 4);
	}
}

static void build_palette(void)
{
	uint32_t ind[129];
	memset(ind, 0, sizeof(ind));
	memset(s_ind, 0, sizeof(s_ind));
	if (s_m == M_GALAGA || s_m == M_BOSCO) {   // galaga_palette, bosco_palette
		rgb_prom32(ind, 1);
		const uint8_t *lut = s_proms + 0x20;
		for (int i = 0; i < 64 * 4; i++) {   // characters, sprites
			s_ind[i] = (uint8_t)((lut[i] & 0x0f) | 0x10);
			s_ind[256 + i] = (uint8_t)((s_m == M_GALAGA ? lut[256 + i] : lut[i]) & 0x0f);
		}
		if (s_m == M_GALAGA)
			for (int i = 0; i < 64; i++)   // the stars (pens 512 on)
				s_ind[512 + i] = (uint8_t)(32 + i);
		else {
			for (int i = 0; i < 4; i++)    // the bullets: colours 28-31 (PAL 5A)
				s_ind[512 + i] = (uint8_t)(31 - i);
			for (int i = 0; i < 64; i++)   // the stars (pens 516 on)
				s_ind[516 + i] = (uint8_t)(32 + i);
		}
		for (int i = 0; i < GG_NPENS; i++)
			s_pal[i] = i == GG_BLACK ? 0 : ind[s_ind[i]];
	} else if (s_m == M_XEVIOUS) {   // xevious_palette
		for (int i = 0; i < 128; i++) {
			int c[3];
			for (int k = 0; k < 3; k++) {
				const int v = s_proms[i + k * 256];
				c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
			}
			ind[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
		}
		ind[0x80] = 0;   // color 0x80 is used by sprites to mark transparency
		const uint8_t *lut = s_proms + 0x300;
		for (int i = 0; i < 128 * 4; i++)   // background tiles
			s_ind[i] = (uint8_t)((lut[i] & 0x0f) | ((lut[i + 512] & 0x0f) << 4));
		for (int i = 0; i < 64 * 8; i++) {   // sprites
			const int c = (lut[0x400 + i] & 0x0f) | ((lut[0x400 + i + 512] & 0x0f) << 4);
			s_ind[512 + i] = (uint8_t)((c & 0x80) ? (c & 0x7f) : 0x80);
		}
		for (int i = 0; i < 64 * 2; i++)   // foreground characters
			s_ind[1024 + i] = (uint8_t)((i & 1) ? (i >> 1) : 0x80);
		for (int i = 0; i < XV_NPENS; i++)
			s_pal[i] = ind[s_ind[i]];
	} else {   // digdug_palette
		rgb_prom32(ind, 0);
		for (int i = 0; i < 16; i++) {   // characters - direct mapping
			s_ind[i * 2] = 0;
			s_ind[i * 2 + 1] = (uint8_t)i;
		}
		for (int i = 0; i < 0x100; i++)   // sprites
			s_ind[32 + i] = (uint8_t)((s_proms[0x20 + i] & 0x0f) | 0x10);
		for (int i = 0; i < 0x100; i++)   // bg_select
			s_ind[32 + 256 + i] = (uint8_t)(s_proms[0x120 + i] & 0x0f);
		for (int i = 0; i < DD_NPENS; i++)
			s_pal[i] = ind[s_ind[i]];
	}
}

// charlayout_2bpp (galaga's, bosco's characters, digdug's playfield): 8x8, planes at bits 0 / 4, pixels 0-3 from byte 8
static void decode_char2(uint8_t *dst, const uint8_t *rom, uint32_t n)
{
	for (uint32_t t = 0; t < n; t++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint8_t v = rom[t * 16 + (uint32_t)((x < 4 ? 8 : 0) + y)];
				const int k = x & 3;
				dst[t * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)((((v >> (7 - k)) & 1) << 1) | ((v >> (3 - k)) & 1));
			}
}

// spritelayout_galaga (galaga, digdug; bosco: the columns' bytes 8 / 16 / 24 / 0): 4-pixel columns of 8 bytes, rows
// 8-15 32 bytes on
static void decode_spr2(uint8_t *dst, const uint8_t *rom, uint32_t n, int bosco)
{
	static const int col_g[4] = { 0, 8, 16, 24 }, col_b[4] = { 8, 16, 24, 0 };
	const int *col = bosco ? col_b : col_g;
	for (uint32_t t = 0; t < n; t++)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				const uint8_t v = rom[t * 64 + (uint32_t)(col[x >> 2] + (y & 7) + (y >> 3) * 32)];
				const int k = x & 3;
				dst[t * 256 + (uint32_t)(y * 16 + x)] = (uint8_t)((((v >> (7 - k)) & 1) << 1) | ((v >> (3 - k)) & 1));
			}
}

static int find_machine(const char *m)
{
	return !strcmp(m, "galaga") ? M_GALAGA : !strcmp(m, "xevious") ? M_XEVIOUS : !strcmp(m, "digdug") ? M_DIGDUG
	     : !strcmp(m, "bosco") ? M_BOSCO : -1;
}

static int gg_init(const rbx_game *g)
{
	uint32_t sz[3], gfx1_size, gfx2_size, gfx3_size = 0, proms_size, wave_size;
	s_m = find_machine(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine not supported", g->set);
		return -1;
	}
	s_vbl = s_m == M_BOSCO ? 240 : 224;
	s_y0 = s_m == M_BOSCO ? 16 : 0;
	static const char *const cpus[3] = { "maincpu", "sub", "sub2" };
	for (int i = 0; i < 3; i++)
		s_rom[i] = rbx_region(cpus[i], &sz[i]);
	uint8_t *gfx1 = rbx_region("gfx1", &gfx1_size);
	uint8_t *gfx2 = rbx_region("gfx2", &gfx2_size);
	s_gfx3 = s_m != M_GALAGA ? rbx_region("gfx3", &gfx3_size) : NULL;
	s_gfx4 = s_m == M_XEVIOUS || s_m == M_DIGDUG ? rbx_region("gfx4", &s_gfx4_size) : NULL;
	s_proms = rbx_region("proms", &proms_size);
	s_wave = rbx_region("namco", &wave_size);
	// the customs, in MAME's device order (their execution order), on the 06XXs' channels
	memset(s_ch, 0xff, sizeof(s_ch));
	memset(s_mcu_q3, 1, sizeof(s_mcu_q3));
	s_n06 = 1;
	s_n06_cpu[0] = CPU_MAIN;
	s_n06_tick[0] = s_n06_tick[1] = 64;
	if (s_m == M_GALAGA) {
		s_nmcu = 2;
		s_mcu_kind[0] = C51; s_mcu_kind[1] = C54;
		s_ch[0][0] = 0; s_ch[0][3] = 1;
	} else if (s_m == M_XEVIOUS) {
		s_nmcu = 3;
		s_mcu_kind[0] = C50; s_mcu_kind[1] = C51; s_mcu_kind[2] = C54;
		s_ch[0][0] = 1; s_ch[0][2] = 0; s_ch[0][3] = 2;
	} else if (s_m == M_DIGDUG) {
		s_nmcu = 2;
		s_mcu_kind[0] = C51; s_mcu_kind[1] = C53;
		s_ch[0][0] = 0; s_ch[0][1] = 1;
	} else {   // 50xx_1, 50xx_2, 51xx, (52xx), 54xx; the second 06XX on the sub CPU, clocked at 18.432 MHz / 6 / 512
		s_nmcu = 4;
		s_mcu_kind[0] = C50; s_mcu_kind[1] = C50; s_mcu_kind[2] = C51; s_mcu_kind[3] = C54;
		s_mcu_q3[1] = 0;
		s_ch[0][0] = 2; s_ch[0][2] = 0; s_ch[0][3] = 3;
		s_ch[1][0] = 1;
		s_n06 = 2;
		s_n06_cpu[1] = CPU_SUB;
		s_n06_tick[1] = 512;
	}
	s_mcu51 = 0;
	for (int m = 0; m < s_nmcu; m++)
		if (s_mcu_kind[m] == C51)
			s_mcu51 = m;
	int ok = 1;
	for (int m = 0; m < s_nmcu; m++) {
		static const char *const regs[4] = { "50xx:mcu", "51xx:mcu", "53xx:mcu", "54xx:mcu" };
		uint32_t n = 0;
		s_mcurom[m] = rbx_region(regs[s_mcu_kind[m]], &n);
		if (!s_mcurom[m] || n < (s_mcu_kind[m] == C50 ? 0x800u : 0x400u))
			ok = 0;
	}
	for (int i = 0; i < 3; i++)
		if (!s_rom[i] || sz[i] < 0x4000)
			ok = 0;
	if (!gfx1 || gfx1_size < 0x1000 || !gfx2 || !s_proms || !s_wave || wave_size < 0x100)
		ok = 0;
	if (s_m == M_GALAGA && (gfx2_size < 0x2000 || proms_size < 0x220))
		ok = 0;
	if (s_m == M_XEVIOUS && (gfx2_size < 0x2000 || !s_gfx3 || gfx3_size < 0xa000 || !s_gfx4 || s_gfx4_size < 0x4000 ||
	                         proms_size < 0xb00))
		ok = 0;
	if (s_m == M_DIGDUG && (gfx2_size < 0x4000 || !s_gfx3 || gfx3_size < 0x1000 || !s_gfx4 || s_gfx4_size < 0x1000 ||
	                        proms_size < 0x220))
		ok = 0;
	if (s_m == M_BOSCO && (gfx2_size < 0x1000 || !s_gfx3 || gfx3_size < 0x80 || proms_size < 0x120))
		ok = 0;
	if (!ok) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_chr_n = s_m == M_GALAGA || s_m == M_BOSCO ? 256 : 512;
	s_bgchr_n = s_m == M_XEVIOUS ? 512 : s_m == M_DIGDUG ? 256 : 0;
	s_spr_n = s_m == M_GALAGA ? 128 : s_m == M_XEVIOUS ? 320 : s_m == M_DIGDUG ? 256 : 64;
	s_npens = s_m == M_XEVIOUS ? XV_NPENS : s_m == M_DIGDUG ? DD_NPENS : GG_NPENS;
	s_chr = (uint8_t *)malloc(s_chr_n * 64);
	s_bgchr = s_bgchr_n ? (uint8_t *)malloc(s_bgchr_n * 64) : NULL;
	s_spr = (uint8_t *)malloc(s_spr_n * 256);
	s_snap = (snap_t *)calloc(1, sizeof(snap_t));
	s_ram = (uint8_t *)calloc(1, RAM_SIZE);
	if (!s_chr || (s_bgchr_n && !s_bgchr) || !s_spr || !s_snap || !s_ram) {
		gg_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	if (s_m == M_GALAGA) {
		uint8_t rom[0x1000];   // init_galaga: the flipped characters' bytes swapped (on a copy)
		memcpy(rom, gfx1, sizeof(rom));
		for (int i = 0; i < 0x1000; i++)
			if ((i & 0x0808) == 0x0800) {
				const uint8_t t = rom[i];
				rom[i] = rom[i + 8];
				rom[i + 8] = t;
			}
		decode_char2(s_chr, rom, 256);
		decode_spr2(s_spr, gfx2, 128, 0);
	} else if (s_m == M_BOSCO) {
		decode_char2(s_chr, gfx1, 256);
		decode_spr2(s_spr, gfx2, 64, 1);
	} else if (s_m == M_XEVIOUS) {
		for (uint32_t t = 0; t < 512; t++)   // gfx_8x8x1
			for (int y = 0; y < 8; y++)
				for (int x = 0; x < 8; x++)
					s_chr[t * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)((gfx1[t * 8 + (uint32_t)y] >> (7 - x)) & 1);
		for (uint32_t t = 0; t < 512; t++)   // bgcharlayout: the planes in the two halves
			for (int y = 0; y < 8; y++)
				for (int x = 0; x < 8; x++) {
					const int p0 = (gfx2[t * 8 + (uint32_t)y] >> (7 - x)) & 1, p1 = (gfx2[0x1000 + t * 8 + (uint32_t)y] >> (7 - x)) & 1;
					s_bgchr[t * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)(p0 << 1 | p1);
				}
		uint8_t *rom = (uint8_t *)malloc(0xa000);   // init_xevious: 0x7000-0x8fff unpacked from 0x5000-0x6fff
		if (!rom) {
			gg_exit();
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		memcpy(rom, s_gfx3, 0xa000);
		for (int i = 0; i < 0x2000; i++)
			rom[0x5000 + i + 0x2000] = (uint8_t)(rom[0x5000 + i] >> 4);
		for (uint32_t t = 0; t < 320; t++)   // spritelayout_xevious: planes at 0x5000 + bit 4, bit 0, bit 4
			for (int y = 0; y < 16; y++)
				for (int x = 0; x < 16; x++) {
					const uint32_t o = t * 64 + (uint32_t)((x >> 2) * 8 + (y & 7) + (y >> 3) * 32);
					const int k = x & 3;
					const int p0 = (rom[0x5000 + o] >> (3 - k)) & 1, p1 = (rom[o] >> (7 - k)) & 1, p2 = (rom[o] >> (3 - k)) & 1;
					s_spr[t * 256 + (uint32_t)(y * 16 + x)] = (uint8_t)(p0 << 2 | p1 << 1 | p2);
				}
		free(rom);
	} else {
		for (uint32_t t = 0; t < 512; t++)   // charlayout_digdug: 1bpp, the low bit first
			for (int y = 0; y < 8; y++)
				for (int x = 0; x < 8; x++)
					s_chr[t * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)((gfx1[t * 8 + (uint32_t)y] >> x) & 1);
		decode_spr2(s_spr, gfx2, 256, 0);
		decode_char2(s_bgchr, s_gfx3, 256);
	}
	build_palette();
	if (s_m == M_GALAGA || s_m == M_BOSCO)
		lfsr_build();
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dswa = rbx_port_find("DSWA");
	s_port_dswb = rbx_port_find("DSWB");
	// the RAM pages
	for (int p = 0; p < 256; p++)
		s_page[p] = NULL;
	if (s_m == M_GALAGA || s_m == M_DIGDUG) {
		// galaga: videoram 0x8000, galaga_ram1 0x8800, galaga_ram2 0x9000, galaga_ram3 0x9800;
		// digdug: videoram 0x8000, share1 0x8400, objram 0x8800, posram 0x9000, flpram 0x9800
		for (int p = 0; p < 8; p++)
			s_page[0x80 + p] = s_ram + p * 256;
		for (int p = 0; p < 4; p++) {
			s_page[0x88 + p] = s_ram + 0x0800 + p * 256;
			s_page[0x90 + p] = s_ram + 0x0c00 + p * 256;
			s_page[0x98 + p] = s_ram + 0x1000 + p * 256;
		}
	} else if (s_m == M_XEVIOUS) {   // share1 0x7800, sr1 0x8000, sr2 0x9000, sr3 0xa000, fg / bg colour, fg / bg video
		static const uint8_t at[8] = { 0x78, 0x80, 0x90, 0xa0, 0xb0, 0xb8, 0xc0, 0xc8 };
		for (int k = 0; k < 8; k++)
			for (int p = 0; p < 8; p++)
				s_page[at[k] + p] = s_ram + k * 0x800 + p * 256;
	} else {   // share1 0x7800, videoram 0x8000-0x8fff
		for (int p = 0; p < 8; p++)
			s_page[0x78 + p] = s_ram + p * 256;
		for (int p = 0; p < 16; p++)
			s_page[0x80 + p] = s_ram + 0x0800 + p * 256;
	}
	for (int i = 0; i < 3; i++)
		for (int p = 0; p < 256; p++)
			s_rmap[i][p] = p < 0x40 ? s_rom[i] + p * 256 : s_page[p];
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, s_npens)) {
		gg_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	gg_reset();
	return 0;
}

static void gg_exit(void)
{
	rbx_video_wait_idle();
	free(s_chr);
	free(s_bgchr);
	free(s_spr);
	free(s_snap);
	free(s_ram);
	s_chr = s_bgchr = s_spr = s_ram = NULL;
	s_snap = NULL;
}

// ---- save states ----
static int gg_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "gg", &b, sizeof(b));
	rc |= rbx_state_io(ctx, "gg_ram", s_ram, RAM_SIZE);
	z80 c[3];
	static const char *const tags[3] = { "gg_z80a", "gg_z80b", "gg_z80c" };
	for (int i = 0; i < 3; i++) {
		c[i] = s_z80[i];
		rc |= rbx_state_io(ctx, tags[i], &c[i], sizeof(c[i]));
	}
	static const char *const mtags[MAX_MCU] = { "gg_mcu0", "gg_mcu1", "gg_mcu2", "gg_mcu3" };
	for (int m = 0; m < s_nmcu; m++)
		rc |= rbx_state_io(ctx, mtags[m], (uint8_t *)&s_mcu[m] + MB88_STATE_OFFSET, (uint32_t)MB88_STATE_SIZE);
	rc |= rbx_state_io(ctx, "gg_wsg", &s_wsg, (uint32_t)NAMCO_WSG_STATE_SIZE);
	if (!rc && load) {
		for (int i = 0; i < 3; i++) {
			c[i].read_byte = mem_r;
			c[i].write_byte = mem_w;
			c[i].port_in = NULL;
			c[i].port_out = NULL;
			c[i].userdata = (void *)(intptr_t)i;
			c[i].read_map = s_rmap[i];
			c[i].op_rom = NULL;
			s_z80[i] = c[i];
		}
		s_npend = 0;
	}
	return rc ? -1 : 0;
}

static int gg_save(void *ctx) { return gg_state(ctx, 0); }
static int gg_load(void *ctx) { return gg_state(ctx, 1); }
static int gg_supported(const char *machine) { return find_machine(machine) >= 0; }

const rbx_driver rbx_drv_galaga = { "Namco Galaga", gg_init, gg_exit, gg_reset, gg_frame, gg_save, gg_load,
                                    gg_supported, gg_render_frame, NULL };
