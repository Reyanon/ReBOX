/*  Bally Astrocade-based arcade hardware (Sea Wolf II, Extra Bases, Space Zap, Wizard of Wor, Gorf, Robby Roto,
    Professor Pac-Man, Demons & Dragons), ported to C from MAME src/mame/bally/astrocde.cpp, astrocde.h,
    astrocde_v.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria, Mike Coates, Frank Palazzolo, Aaron Giles),
    the samples routing of src/devices/sound/samples.cpp, the RC filter of src/devices/sound/flt_rc.cpp and the
    resistor network weights of src/devices/video/resnet.cpp (BSD-3-Clause, copyright-holders: Aaron Giles,
    Derrick Renaud, Couriersud).
    Main CPU: Z80 at 1.789773 MHz. Video: the Astrocade "data chip" (4-color 160x102 / 320x204 bitmap with a color
    split, a function generator and a pattern-transfer board; Wizard of Wor / Gorf: the sparkle / star circuit) or the
    16-color screen RAM board of Professor Pac-Man / Demons & Dragons. Sound: one or two Astrocade I/O chips
    (sound/astrocde), the Votrax SC-01 speech of Wizard of Wor / Gorf (sound/votrax), Sea Wolf II's samples
    (samples/seawolf.zip; silent without it, as MAME).
    Timing: the 455 x 262 raw screen (pixel clock 7.159 MHz): the scanline callback at each line's start (the
    data chip's scanline and light pen interrupts), each line drawn at its end, the frame shown at line 240.
    Ten Pin Deluxe (MAME: not working, its sound board) is left out.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/astrocde.h"
#include "../../sound/votrax.h"
#include "../../sound/samples.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ---- machine configurations ----
enum { G_SEAWOLF2, G_EBASES, G_SPACEZAP, G_WOW, G_GORF, G_ROBBY, G_PROFPAC, G_DEMNDRGN };
static const struct { const char *machine; uint8_t g; } s_cfgs[] = {
	{ "seawolf2", G_SEAWOLF2 }, { "ebases", G_EBASES }, { "spacezap", G_SPACEZAP }, { "wow", G_WOW },
	{ "gorf", G_GORF }, { "robby", G_ROBBY }, { "profpac", G_PROFPAC }, { "demndrgn", G_DEMNDRGN },
};

#define AC_SOUND_PRESENT 0x01
#define AC_LIGHTPEN_INTS 0x02
#define AC_STARS         0x04
#define AC_MONITOR_BW    0x08

#define PIX_CLOCK    7159090u            // (MAME: the XTAL / 2 and / 8 as integer device clocks)
#define CPU_CLOCK    1789772u
#define H_TOTAL      455
#define V_TOTAL      262
#define VIS_W        352
#define VIS_H        240
#define VERT_OFFSET  22
#define HORZ_OFFSET  16
#define RNG_PERIOD   ((1 << 17) - 1)
#define OUT_DIV      40                  // CPU clocks a sound sample
#define OUT_RATE     (CPU_CLOCK / OUT_DIV)
#define NSAMP_CH     10

static int s_g;                  // G_*
static uint8_t s_video_config;
static int s_16col;              // the 16-color boards (Professor Pac-Man, Demons & Dragons)
static int s_nchips;             // Astrocade I/O chips making sound (0 .. 2)
static int s_has_votrax, s_stereo;
static int s_watchdog_on;

// ROM
static uint8_t *s_rom;           // maincpu
static uint32_t s_rom_size;
static uint8_t *s_banks, *s_eprom;   // "banks" (0x20000), "epromboard" (Professor Pac-Man)
static uint32_t s_banks_size, s_eprom_size;
static uint8_t s_zero[256];

// memory
static uint8_t s_videoram[0x4000];
static uint8_t s_hiram[0x4000];  // 0xc000-0xffff (RAM, NVRAM)
static uint8_t s_prot[0x40];     // protected RAM (Space Zap, Wizard of Wor, Gorf)
static uint16_t *s_pvram;        // the 16-color screen RAM (4 pages of 0x4000 words)
static uint8_t *s_sparklestar;   // RNG_PERIOD entries
static const uint8_t *s_rpage[256];   // read pages (NULL: handler)
static uint8_t s_wram[256];      // 1: a plain RAM page of s_hiram

// chips
static z80 s_main;
static astrocade_snd_t s_astro[2];
static votrax_t s_vox;
static const uint8_t *s_vox_rom;

// palette
static uint32_t *s_pal;          // 512 (Astrocade) or 4096 (16-color) entries
static int s_npal;

// ports
enum { P_H1, P_H2, P_H3, P_H4, P_FAKE, P_TX1, P_TY1, P_TX2, P_TY2, P_MOVEX, P_MOVEY, P_FIREX, P_FIREY, P_COUNT };
static int s_port[P_COUNT];

// samples (Sea Wolf II)
static int16_t *s_samp[5];
static uint32_t s_samp_len[5];

// machine state (saved)
typedef struct {
	int64_t cyc_base;            // (the Z80's count is 32 bits on the Vita: time = base + cyc)
	int64_t snd_time;            // sound made up to here (CPU clocks)
	uint64_t lines;              // lines run since the start (the current line's end: lines x 455 pixel clocks)
	uint64_t vfrac;              // the Votrax's ticks: fraction (x XTAL)
	uint32_t frame_number, vblanks, acc[2];
	int32_t watchdog;
	int irq_line;
	int16_t intoff_line, line;
	uint8_t started, snd_phase, pad0_[2];
	int32_t pend_line;           // the visible line drawn once the time passes its end (-1: none)
	int16_t ev_line;             // the line whose start events ran early, within the instruction crossing it (-1: none)
	uint8_t irq_check, irq_hold, irq_early, pad3_;   // (the INT line raised: checked before the next instruction)
	uint64_t pend_lines;         // (its end: lines x 455 pixel clocks)
	// data chip
	uint8_t colors[8], colorsplit, bgdata, vblank, video_mode;
	uint8_t funcgen_expand_color[2], funcgen_control, funcgen_expand_count, funcgen_rotate_count;
	uint8_t funcgen_rotate_data[4], funcgen_shift_prev_data, funcgen_intercept;
	uint8_t interrupt_enabl, interrupt_vector, interrupt_scanline, vertical_feedback, horizontal_feedback;
	uint8_t pattern_mode, pattern_skip, pattern_width, pattern_height;
	uint16_t pattern_source, pattern_dest;
	uint8_t sparkle[4], ram_write_enable, input_select, outlatch, lamplatch;
	uint8_t bank4000, bank8000, port_1_last, port_2_last, trackball_last, gorf_switch;
	// 16-color board
	uint16_t pp_palette[16], pp_writemask;
	uint8_t pp_colormap[4], pp_intercept, pp_vispage, pp_readpage, pp_readshift, pp_writepage, pp_writemode, pp_vw;
	// inputs
	uint8_t track[4], move[2], scope[2];
	int16_t scope_sub[2];
	// samples
	int8_t ch_idx[NSAMP_CH];
	uint8_t pad1_[2];
	uint32_t ch_pos[NSAMP_CH];
	float ch_vol[NSAMP_CH];
	// the Votrax's RC filters (Wizard of Wor)
	double rc[4];
	float gain_astro0, gain_vox;
} mstate_t;
static mstate_t S;

// frames: two line buffers (the emulation draws one while render shows the other)
static uint16_t *s_fb[2];
static int s_cur;
static char s_nv_path[512];

static inline int64_t main_now(void) { return S.cyc_base + (int64_t)s_main.cyc; }
static inline uint8_t rport(int p) { return s_port[p] >= 0 ? (uint8_t)rbx_port_read(s_port[p]) : 0; }

// ---- palettes ----
static void astrocade_palette(void)
{
	// 32 colors around the YUV color space (the first 8 grays) x 16 luminances (the sparkle's 4 bits)
	for (int color = 0; color < 32; color++) {
		const double angle = (color / 32.0) * (2.0 * M_PI);
		const float ry = color ? (float)(0.75 * sin(angle)) : 0;
		const float by = color ? (float)(1.15 * cos(angle)) : 0;
		for (int luma = 0; luma < 16; luma++) {
			const float y = (float)(luma / 15.0);
			int r = (int)((ry + y) * 255);
			int g = (int)(((y - 0.299f * (ry + y) - 0.114f * (by + y)) / 0.587f) * 255);
			int b = (int)((by + y) * 255);
			r = r < 0 ? 0 : r > 255 ? 255 : r;
			g = g < 0 ? 0 : g > 255 ? 255 : g;
			b = b < 0 ? 0 : b > 255 ? 255 : b;
			s_pal[color * 16 + luma] = (uint32_t)(r << 16 | g << 8 | b);
		}
	}
}

static void profpac_palette(void)
{
	// compute_resistor_weights(0, 255, -1.0, 4 x {6200, 3000, 1500, 750}, pull-down 1500): the same network thrice
	static const int res[4] = { 6200, 3000, 1500, 750 };
	double w[4], sum = 0;
	for (int n = 0; n < 4; n++) {
		double r0 = 1.0 / 1500, r1 = 1.0 / 1e12;
		for (int i = 0; i < 4; i++) {
			if (i == n)
				r1 += 1.0 / res[i];
			else
				r0 += 1.0 / res[i];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		double v = 255.0 * r0 / (r1 + r0);
		w[n] = v < 0 ? 0 : v > 255 ? 255 : v;
		sum += w[n];
	}
	const double scale = 255.0 / sum;
	for (int n = 0; n < 4; n++)
		w[n] *= scale;
	for (int i = 0; i < 4096; i++) {
		int c[3];
		for (int k = 0; k < 3; k++) {
			const int v = i >> (4 * k);
			c[k] = (int)(w[0] * (v & 1) + w[1] * ((v >> 1) & 1) + w[2] * ((v >> 2) & 1) + w[3] * ((v >> 3) & 1) + 0.5);
		}
		s_pal[i] = (uint32_t)(c[2] << 16 | c[1] << 8 | c[0]);   // (bits 8-11 red, 4-7 green, 0-3 blue)
	}
}

// ---- sound ----
static void snd_emit(void)
{
	const double a0 = s_nchips > 0 ? S.acc[0] / (double)(OUT_DIV * 60) : 0;
	const double a1 = s_nchips > 1 ? S.acc[1] / (double)(OUT_DIV * 60) : 0;
	S.acc[0] = S.acc[1] = 0;
	double l = 0, r = 0;
	switch (s_g) {
	case G_SEAWOLF2: {
		for (int c = 0; c < NSAMP_CH; c++) {
			const int idx = S.ch_idx[c];
			if (idx < 0)
				continue;
			const double s = s_samp[idx][S.ch_pos[c]] / 32768.0 * S.ch_vol[c] * 0.25;
			if (c < 5)
				l += s;
			else
				r += s;
			if (++S.ch_pos[c] >= s_samp_len[idx])
				S.ch_idx[c] = -1;
		}
		break;
	}
	case G_EBASES: case G_SPACEZAP: case G_DEMNDRGN:
		l = r = a0 * 0.5;
		break;
	case G_WOW: {
		// the Votrax through four RC low-pass filters (110k, 560p) to the center speaker
		double v = votrax_take(&s_vox) * 0.65;
		const double k = 1.0 - exp(-1.0 / (110e3 * 560e-12) / OUT_RATE);
		for (int i = 0; i < 4; i++) {
			S.rc[i] += (v - S.rc[i]) * k;
			v = S.rc[i];
		}
		l = a0 * 0.35 + v;
		r = a1 * 0.35 + v;
		break;
	}
	case G_GORF: {
		// the upper speaker (the first chip or the Votrax, by the latch) and the lower one, both in the center
		const double v = votrax_take(&s_vox) * 0.45 * S.gain_vox;
		l = r = a0 * 0.35 * S.gain_astro0 + v + a1 * 0.35;
		break;
	}
	default:   // (Robby Roto, Professor Pac-Man: a chip a side)
		l = a0 * 0.35;
		r = a1 * 0.35;
		break;
	}
	if (s_stereo)
		rbx_audio_put_stereo((int32_t)(l * 32767.0), (int32_t)(r * 32767.0));
	else
		rbx_audio_put((int32_t)(l * 32767.0));
}

static void snd_advance(int64_t target)
{
	while (S.snd_time < target) {
		uint32_t n = (uint32_t)(OUT_DIV - S.snd_phase);
		if ((int64_t)n > target - S.snd_time)
			n = (uint32_t)(target - S.snd_time);
		for (int c = 0; c < s_nchips; c++)
			S.acc[c] += astrocade_snd_run(&s_astro[c], n);
		if (s_has_votrax) {
			S.vfrac += (uint64_t)n * s_vox.mainclock;
			const uint32_t t = (uint32_t)(S.vfrac / CPU_CLOCK);
			S.vfrac -= (uint64_t)t * CPU_CLOCK;
			votrax_run(&s_vox, t);
		}
		S.snd_phase = (uint8_t)(S.snd_phase + n);
		S.snd_time += n;
		if (S.snd_phase == OUT_DIV) {
			S.snd_phase = 0;
			snd_emit();
		}
	}
}

static inline void snd_sync(void) { snd_advance(main_now()); }

static void samp_start(int ch, int idx)
{
	if (!s_samp[idx])
		return;
	S.ch_idx[ch] = (int8_t)idx;
	S.ch_pos[ch] = 0;
}

// ---- interrupts ----
// the INT line asserted with a vector: held until taken (hold) or for one cycle (MAME's 1-cycle pulse); taken (or
// not) before the next instruction, by irq_check
static void irq_assert(uint8_t vector, int hold)
{
	s_main.int_data = vector;
	if (S.irq_early) {
		// (raised within an instruction: held, the Z80 takes it after the instruction (z80_run's check); a pulse
		// is over before the instruction ends)
		S.irq_line = hold;
		s_main.int_pending = (bool)hold;
		S.irq_check = 0;
		return;
	}
	S.irq_line = 1;
	S.irq_check = 1;
	S.irq_hold = (uint8_t)hold;
}

// the INT line raised at a line's start (MAME's timer). A pulse lasts one clock: taken only when the CPU waits right
// at the line's start (not ahead of it, MAME's scheduler runs it no earlier than its own time; not right after an EI).
// A held line is checked when the CPU next runs (cpu_irq_check): the events of the lines it is ahead of (a long
// pattern board transfer) may clear it first, as MAME's timers do
static void irq_check(void)
{
	if (!S.irq_check)
		return;
	S.irq_check = 0;
	if (!S.irq_line || S.irq_hold)
		return;
	if ((uint64_t)main_now() * PIX_CLOCK < S.lines * H_TOTAL * CPU_CLOCK + PIX_CLOCK && !z80_after_ei(&s_main))
		z80_check_interrupts(&s_main, 1);
	S.irq_line = 0;
	s_main.int_pending = 0;
}

// before the CPU runs: MAME checks the line before the next instruction (not right after an EI)
static void cpu_irq_check(void)
{
	if (S.irq_line && !z80_after_ei(&s_main)) {
		z80_check_interrupts(&s_main, 1);
		if (!s_main.int_pending)   // (HOLD_LINE: cleared once taken)
			S.irq_line = 0;
	}
}

static inline int astro_vpos(int scanline)
{
	scanline -= VERT_OFFSET;
	return scanline < 0 ? scanline + V_TOTAL : scanline;
}

static void trigger_lightpen(uint8_t vfeedback, uint8_t hfeedback)
{
	if ((S.interrupt_enabl & 0x12) == 0)
		return;
	if ((S.interrupt_enabl & 0x01) == 0) {   // mode 0: asserted until acknowledged
		irq_assert(S.interrupt_vector & 0xf0, 1);
		S.intoff_line = vfeedback;
	} else {                                  // mode 1: asserted for one instruction
		irq_assert(S.interrupt_vector & 0xf0, 0);
		S.intoff_line = -1;
	}
	S.vertical_feedback = vfeedback;
	S.horizontal_feedback = hfeedback;
}

static void scanline_callback(int scanline)
{
	const int astro_line = astro_vpos(scanline);
	if (astro_line == S.interrupt_scanline && (S.interrupt_enabl & 0x08) != 0) {
		if ((S.interrupt_enabl & 0x04) == 0) {   // mode 0: asserted until acknowledged (or the vblank's end)
			irq_assert(S.interrupt_vector, 1);
			S.intoff_line = 0;
		} else {
			irq_assert(S.interrupt_vector, 0);
			S.intoff_line = -1;
		}
	} else if (s_video_config & AC_LIGHTPEN_INTS)   // (the horizontal drive on the light pen input)
		trigger_lightpen((uint8_t)astro_line, 8);
}

// ---- data chip ----
static uint8_t video_register_r(uint16_t offset)
{
	uint8_t result = 0xff;
	switch (offset & 0xff) {
	case 0x08:
		result = S.funcgen_intercept;
		S.funcgen_intercept = 0;
		break;
	case 0x0e: result = S.vertical_feedback; break;
	case 0x0f: result = S.horizontal_feedback; break;
	}
	return result;
}

static void render_line(int y);

// a write at CPU time t (the access within its instruction, as MAME's Z80 makes it): the line being shown is drawn
// first when its end is past (MAME draws a line at the next line's start, with the state up to then)
static void line_events(int line);

static void render_sync(int64_t t)
{
	if ((uint64_t)t * PIX_CLOCK < S.lines * H_TOTAL * CPU_CLOCK)
		return;
	if (S.pend_line >= 0) {
		render_line(S.pend_line);
		S.pend_line = -1;
	}
	// (the next line's start: its scanline callback, MAME's timer while the CPU waits within this instruction)
	if (S.ev_line < 0) {
		const int next = (S.line + 1) % V_TOTAL;
		S.ev_line = (int16_t)next;
		S.irq_early = 1;
		line_events(next);
	}
}

static void video_register_w(uint16_t offset, uint8_t data)
{
	switch (offset & 0xff) {
	case 0x00: case 0x01: case 0x02: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07:
		S.colors[offset & 7] = data;
		break;
	case 0x08: S.video_mode = data & 1; break;
	case 0x09:
		S.colorsplit = (uint8_t)(2 * (data & 0x3f));
		S.bgdata = (uint8_t)(((data & 0xc0) >> 6) * 0x55);
		break;
	case 0x0a: S.vblank = data; break;
	case 0x0b: S.colors[(offset >> 8) & 7] = data; break;   // (color block transfer)
	case 0x0c:
		S.funcgen_control = data;
		S.funcgen_expand_count = 0;
		S.funcgen_rotate_count = 0;
		S.funcgen_shift_prev_data = 0;
		break;
	case 0x0d: S.interrupt_vector = data; S.irq_line = 0; s_main.int_pending = 0; break;
	case 0x0e: S.interrupt_enabl = data; S.irq_line = 0; s_main.int_pending = 0; break;
	case 0x0f: S.interrupt_scanline = data; S.irq_line = 0; s_main.int_pending = 0; break;
	}
}

static uint8_t main_rd(void *u, uint16_t a);
static void main_wr(void *u, uint16_t a, uint8_t v);

static void funcgen_w(uint16_t offset, uint8_t data)
{
	// control: bits 0-1 shift, 2 rotate, 3 expand, 4 OR, 5 XOR, 6 flop
	if (S.funcgen_control & 0x08) {
		S.funcgen_expand_count ^= 1;
		data >>= 4 * S.funcgen_expand_count;
		data = (uint8_t)((S.funcgen_expand_color[(data >> 3) & 1] << 6) | (S.funcgen_expand_color[(data >> 2) & 1] << 4) |
		                 (S.funcgen_expand_color[(data >> 1) & 1] << 2) | (S.funcgen_expand_color[(data >> 0) & 1] << 0));
	}
	const uint8_t prev_data = S.funcgen_shift_prev_data;
	S.funcgen_shift_prev_data = data;
	if (S.funcgen_control & 0x04) {   // rotate: 4 writes gather, 4 write
		if ((S.funcgen_rotate_count & 4) == 0) {
			S.funcgen_rotate_data[S.funcgen_rotate_count++ & 3] = data;
			return;
		}
		const uint8_t shift = (uint8_t)(2 * (~S.funcgen_rotate_count++ & 3));
		data = (uint8_t)((((S.funcgen_rotate_data[3] >> shift) & 3) << 6) | (((S.funcgen_rotate_data[2] >> shift) & 3) << 4) |
		                 (((S.funcgen_rotate_data[1] >> shift) & 3) << 2) | (((S.funcgen_rotate_data[0] >> shift) & 3) << 0));
	} else {
		const int shift = 2 * (S.funcgen_control & 0x03);
		data = (uint8_t)((data >> shift) | (prev_data << (8 - shift)));
	}
	if (S.funcgen_control & 0x40)   // flop
		data = (uint8_t)((data >> 6) | ((data >> 2) & 0x0c) | ((data << 2) & 0x30) | (data << 6));
	if (S.funcgen_control & 0x30) {   // OR / XOR, the intercepts
		const uint8_t olddata = main_rd(NULL, (uint16_t)(0x4000 + offset));
		S.funcgen_intercept &= 0x0f;
		if ((olddata & 0xc0) && (data & 0xc0)) S.funcgen_intercept |= 0x11;
		if ((olddata & 0x30) && (data & 0x30)) S.funcgen_intercept |= 0x22;
		if ((olddata & 0x0c) && (data & 0x0c)) S.funcgen_intercept |= 0x44;
		if ((olddata & 0x03) && (data & 0x03)) S.funcgen_intercept |= 0x88;
		if (S.funcgen_control & 0x10)
			data |= olddata;
		else if (S.funcgen_control & 0x20)
			data ^= olddata;
	}
	main_wr(NULL, (uint16_t)(0x4000 + offset), data);
}

static void expand_register_w(uint8_t data)
{
	S.funcgen_expand_color[0] = data & 0x03;
	S.funcgen_expand_color[1] = (data >> 2) & 0x03;
}

// ---- pattern board ----
static inline void increment_source(uint8_t curwidth, uint8_t *u13ff)
{
	if (*u13ff && (S.pattern_mode & 0x04) != 0 && (curwidth != 0 || (S.pattern_mode & 0x08) == 0))
		S.pattern_source++;
	if ((S.pattern_mode & 0x02) != 0)
		*u13ff ^= 1;
}

static inline void increment_dest(uint8_t curwidth)
{
	if (curwidth != 0) {
		if ((S.pattern_mode & 0x20) != 0)
			S.pattern_dest++;
		else
			S.pattern_dest--;
	}
}

static void execute_blit(void)
{
	int cycles = 0;
	uint8_t u13ff = (S.pattern_mode & 0x02) == 0 ? 1 : 0;   // (cleared at the start, preset when mode.d1 is 0)
	do {
		uint8_t curwidth = S.pattern_width;
		do {
			uint16_t busaddr = (S.pattern_mode & 0x01) == 0 ? S.pattern_source : S.pattern_dest;
			uint8_t busdata;
			if (curwidth == 0 && (S.pattern_mode & 0x08) != 0)
				busdata = 0;
			else
				busdata = main_rd(NULL, busaddr);
			if ((S.pattern_mode & 0x01) == 0)
				increment_source(curwidth, &u13ff);
			else
				increment_dest(curwidth);
			busaddr = (S.pattern_mode & 0x01) != 0 ? S.pattern_source : S.pattern_dest;
			main_wr(NULL, busaddr, busdata);
			if ((S.pattern_mode & 0x01) == 0)
				increment_dest(curwidth);
			else
				increment_source(curwidth, &u13ff);
			cycles += 4;
		} while (curwidth-- != 0);
		// the skip added to the dest at each row's end; the carry into the top byte by mode.d4
		const uint16_t carry = (uint16_t)(((S.pattern_dest & 0xff) + S.pattern_skip) & 0x100);
		S.pattern_dest = (uint16_t)((S.pattern_dest & 0xff00) | ((S.pattern_dest + S.pattern_skip) & 0xff));
		if ((S.pattern_mode & 0x10) == 0)
			S.pattern_dest = (uint16_t)(S.pattern_dest + carry);
		else
			S.pattern_dest = (uint16_t)(S.pattern_dest - (carry ^ 0x100));
	} while (S.pattern_height-- != 0);
	s_main.cyc += (unsigned long)cycles;   // (the bus time)
}

static void pattern_board_w(int offset, uint8_t data)
{
	switch (offset) {
	case 0: S.pattern_source = (uint16_t)((S.pattern_source & 0xff00) | data); break;
	case 1: S.pattern_source = (uint16_t)((S.pattern_source & 0x00ff) | (data << 8)); break;
	case 2: S.pattern_mode = data & 0x3f; S.pattern_dest &= 0xff00; break;
	case 3: S.pattern_skip = data; break;
	case 4: S.pattern_dest = (uint16_t)(((S.pattern_dest + S.pattern_skip) & 0xff) | (data << 8)); break;
	case 5: S.pattern_width = data; break;
	case 6: S.pattern_height = data; execute_blit(); break;
	}
}

// ---- 16-color board ----
static void profpac_page_select_w(uint8_t data)
{
	S.pp_readpage = data & 3;
	S.pp_writepage = (data >> 2) & 3;
	S.pp_vispage = (data >> 4) & 3;
}

static void profpac_screenram_ctrl_w(int offset, uint8_t data)
{
	switch (offset) {
	case 0: S.pp_palette[data >> 4] = (uint16_t)((S.pp_palette[data >> 4] & ~0xf00) | ((data & 0x0f) << 8)); break;
	case 1: S.pp_palette[data >> 4] = (uint16_t)((S.pp_palette[data >> 4] & ~0x0f0) | ((data & 0x0f) << 4)); break;
	case 2: S.pp_palette[data >> 4] = (uint16_t)((S.pp_palette[data >> 4] & ~0x00f) | ((data & 0x0f) << 0)); break;
	case 3:
		S.pp_colormap[(data >> 4) & 3] = data & 0x0f;
		S.pp_intercept = 0x00;
		break;
	case 4:
		S.pp_vw = data & 0x0f;
		S.pp_readshift = (uint8_t)(2 * ((data >> 4) & 1));
		break;
	case 5:
		S.pp_writemask = (uint16_t)(((data & 0x0f) << 12) | ((data & 0x0f) << 8) | ((data & 0x0f) << 4) | (data & 0x0f));
		S.pp_writemode = (data >> 4) & 0x03;
		break;
	}
}

static uint8_t profpac_videoram_r(uint16_t offset)
{
	const uint16_t temp = (uint16_t)(s_pvram[S.pp_readpage * 0x4000 + offset] >> S.pp_readshift);
	return (uint8_t)(((temp >> 6) & 0xc0) | ((temp >> 4) & 0x30) | ((temp >> 2) & 0x0c) | (temp & 0x03));
}

static void profpac_videoram_w(uint16_t offset, uint8_t data)
{
	const uint16_t oldbits = s_pvram[S.pp_writepage * 0x4000 + offset];
	const uint16_t newbits = (uint16_t)((S.pp_colormap[(data >> 6) & 3] << 12) | (S.pp_colormap[(data >> 4) & 3] << 8) |
	                                    (S.pp_colormap[(data >> 2) & 3] << 4) | (S.pp_colormap[data & 3] << 0));
	uint16_t result = 0;
	switch (S.pp_writemode) {
	case 0: result = newbits; break;
	case 1: result = newbits ^ oldbits; break;
	case 2:   // overlay
		for (int s = 0; s < 16; s += 4) {
			const uint16_t m = (uint16_t)(0xf << s);
			result |= (newbits & m) == 0 ? (oldbits & m) : (newbits & m);
		}
		break;
	case 3:   // underlay
		for (int s = 0; s < 16; s += 4) {
			const uint16_t m = (uint16_t)(0xf << s);
			result |= (oldbits & m) != 0 ? (oldbits & m) : (newbits & m);
		}
		break;
	}
	result = (uint16_t)((result & S.pp_writemask) | (oldbits & ~S.pp_writemask));
	s_pvram[S.pp_writepage * 0x4000 + offset] = result;
	// the intercepts (the PLA at U39)
	if (((oldbits & 0xf000) == 0x2000 && (newbits & 0x8000) == 0x8000) ||
	    ((oldbits & 0xf000) == 0x3000 && (newbits & 0xc000) == 0x4000) ||
	    ((oldbits & 0x0f00) == 0x0200 && (newbits & 0x0800) == 0x0800) ||
	    ((oldbits & 0x0f00) == 0x0300 && (newbits & 0x0c00) == 0x0400) ||
	    ((oldbits & 0x00f0) == 0x0020 && (newbits & 0x0080) == 0x0080) ||
	    ((oldbits & 0x00f0) == 0x0030 && (newbits & 0x00c0) == 0x0040) ||
	    ((oldbits & 0x000f) == 0x0002 && (newbits & 0x0008) == 0x0008) ||
	    ((oldbits & 0x000f) == 0x0003 && (newbits & 0x000c) == 0x0004))
		S.pp_intercept |= 0x01;
	if (((newbits & 0xf000) != 0x0000 && (oldbits & 0xc000) == 0x4000) ||
	    ((newbits & 0x0f00) != 0x0000 && (oldbits & 0x0c00) == 0x0400) ||
	    ((newbits & 0x00f0) != 0x0000 && (oldbits & 0x00c0) == 0x0040) ||
	    ((newbits & 0x000f) != 0x0000 && (oldbits & 0x000c) == 0x0004))
		S.pp_intercept |= 0x02;
	if (((newbits & 0xf000) != 0x0000 && (oldbits & 0x8000) == 0x8000) ||
	    ((newbits & 0x0f00) != 0x0000 && (oldbits & 0x0800) == 0x0800) ||
	    ((newbits & 0x00f0) != 0x0000 && (oldbits & 0x0080) == 0x0080) ||
	    ((newbits & 0x000f) != 0x0000 && (oldbits & 0x0008) == 0x0008))
		S.pp_intercept |= 0x04;
}

// ---- memory ----
static const uint8_t *rom_page(uint32_t a)   // (a maincpu ROM page; unmapped reads give 0)
{
	return a + 0x100 <= s_rom_size ? s_rom + a : s_zero;
}

static const uint8_t *bank4000_page(int bank, uint32_t off)   // (NULL: the screen RAM read)
{
	if (bank == 0)
		return NULL;
	if (bank < 4)
		return s_banks + 0x8000u * (uint32_t)bank + off;
	if (s_eprom && bank < 4 + 0x28)
		return s_eprom + 0x4000u * (uint32_t)(bank - 4) + off;
	return s_zero;
}

static void map_main(void)
{
	for (int p = 0; p < 256; p++) {
		const uint32_t a = (uint32_t)p << 8;
		const uint8_t *r = s_zero;
		s_wram[p] = 0;
		if (a < 0x4000)
			r = rom_page(a);
		else if (a < 0x8000)
			r = s_16col ? bank4000_page(S.bank4000, a - 0x4000) : s_videoram + (a - 0x4000);
		else if (a < 0xc000) {
			if (s_16col)
				r = s_banks + 0x4000 + 0x8000u * S.bank8000 + (a - 0x8000);
			else if ((s_g == G_WOW || s_g == G_GORF || s_g == G_ROBBY))
				r = rom_page(a);
		} else {
			const int ram = (s_g == G_SEAWOLF2 && a < 0xc400) || ((s_g == G_SPACEZAP) && a >= 0xd000 && a < 0xd800) ||
			                ((s_g == G_WOW || s_g == G_GORF) && a >= 0xd000 && a < 0xe000) ||
			                ((s_g == G_ROBBY || s_16col) && a >= 0xe000);
			if ((s_g == G_WOW || s_g == G_GORF) && a < 0xd000)
				r = rom_page(a);
			else if ((s_g == G_ROBBY || s_16col) && a < 0xe000)
				r = rom_page(a);
			else if (ram) {
				r = s_hiram + (a - 0xc000);
				s_wram[p] = 1;
			}
		}
		// (handlers: the protected RAM pages)
		if (((s_g == G_SPACEZAP || s_g == G_WOW || s_g == G_GORF) && p == 0xd0) ||
		    ((s_g == G_ROBBY || s_g == G_PROFPAC) && (p >= 0xe0 && p < 0xe2))) {
			r = NULL;
			s_wram[p] = 0;
		}
		s_rpage[p] = r;
	}
	s_main.read_map = s_rpage;
}

static uint8_t protected_ram_r(uint16_t a)
{
	S.ram_write_enable = 0;
	if (s_g == G_SPACEZAP || s_g == G_WOW || s_g == G_GORF)
		return (a & 0xff) < 0x40 ? s_prot[a & 0x3f] : s_hiram[a - 0xc000];
	return s_hiram[a - 0xc000];
}

static void protected_ram_w(uint16_t a, uint8_t v)
{
	if (S.ram_write_enable) {
		if (s_g == G_SPACEZAP || s_g == G_WOW || s_g == G_GORF)
			s_prot[a & 0x3f] = v;
		else
			s_hiram[a - 0xc000] = v;
	}
	S.ram_write_enable = 0;
}

static uint8_t main_rd(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_rpage[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a >= 0x4000 && a < 0x8000)
		return profpac_videoram_r(a & 0x3fff);
	if ((s_g == G_SPACEZAP || s_g == G_WOW || s_g == G_GORF) && a >= 0xd000 && a < 0xd040)
		return protected_ram_r(a);
	if ((s_g == G_SPACEZAP || s_g == G_WOW || s_g == G_GORF) && a >= 0xd040 && a < 0xd100)
		return s_hiram[a - 0xc000];   // (the rest of the protected RAM's page: plain RAM)
	return protected_ram_r(a);       // (Robby Roto, Professor Pac-Man: 0xe000-0xe1ff)
}

static void main_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000)
		render_sync(main_now() - 2);   // (a memory write: its cycle's start, two clocks before the end)
	if (a < 0x4000) {
		funcgen_w(a, v);
		return;
	}
	if (a < 0x8000) {
		if (s_16col)
			profpac_videoram_w(a & 0x3fff, v);
		else
			s_videoram[a - 0x4000] = v;
		return;
	}
	const int p = a >> 8;
	if (s_wram[p]) {
		s_hiram[a - 0xc000] = v;
		return;
	}
	if ((s_g == G_SPACEZAP || s_g == G_WOW || s_g == G_GORF) && p == 0xd0) {
		if ((a & 0xff) < 0x40)
			protected_ram_w(a, v);
		else
			s_hiram[a - 0xc000] = v;
	} else if ((s_g == G_ROBBY || s_g == G_PROFPAC) && p >= 0xe0 && p < 0xe2)
		protected_ram_w(a, v);
}

// ---- I/O ----
static void watchdog_reset(void) { S.watchdog = 0; }

static void outlatch_cd4099(uint8_t data)   // (write_nibble_d0: Q[(data >> 1) & 7] = data & 1)
{
	const int q = (data >> 1) & 7, v = data & 1;
	const uint8_t old = S.outlatch;
	S.outlatch = (uint8_t)((S.outlatch & ~(1 << q)) | (v << q));
	if (old == S.outlatch)
		return;
	if (q >= 2 && q <= 5)
		S.sparkle[q - 2] = (uint8_t)v;
	if (q == 6 && s_g == G_GORF) {   // (the upper speaker: the first chip or the Votrax)
		snd_sync();
		S.gain_astro0 = v ? 0.0f : 1.0f;
		S.gain_vox = v ? 1.0f : 0.0f;
	}
}

static void votrax_speech_w(uint8_t data)
{
	snd_sync();
	votrax_set_clock(&s_vox, data & 0x40 ? 782000 : 756000);   // (the change is smooth on the board)
	votrax_inflection_w(&s_vox, data & 0x80 ? 0 : 2);
	votrax_write(&s_vox, data & 0x3f);
}

static uint8_t input_mux_r(int offset)
{
	const int i = offset & 3;
	uint8_t v = rport(P_H1 + i);
	if (s_g == G_SEAWOLF2 && i < 2)   // (the periscopes: P1HANDLE player 2, P2HANDLE player 1)
		v = (uint8_t)((v & ~0x3f) | S.scope[i]);
	if (i == 2 && (s_g == G_WOW || s_g == G_GORF)) {   // (the speech status)
		snd_sync();
		v = (uint8_t)((v & 0x7f) | (votrax_request(&s_vox) ? 0x80 : 0));
	}
	if (s_g == G_EBASES && i == 3)
		v = (uint8_t)(S.track[S.input_select] - S.trackball_last);
	if (s_g == G_DEMNDRGN && i == 1)
		v = (uint8_t)(S.move[S.input_select & 1] - S.trackball_last);
	return v;
}

static uint8_t astrocade_io_r(uint16_t offset)
{
	if ((offset & 0x0f) < 0x08) {
		const int so = offset & 7;
		const uint8_t data = (uint8_t)(offset >> 8);
		switch (so) {   // (the SO strobes, data = the upper address byte)
		case 0:
			if (s_g == G_SPACEZAP || s_g == G_WOW || s_g == G_GORF || s_g == G_ROBBY || s_g == G_PROFPAC)
				watchdog_reset();
			break;
		case 1:
			if (s_g == G_EBASES)
				watchdog_reset();
			break;
		case 4:
			if (s_g == G_DEMNDRGN) {   // (the output latch: bit 4 selects the trackball axis; then its reset)
				S.input_select = (data >> 4) & 1;
				S.trackball_last = S.move[S.input_select & 1];
			}
			break;
		case 5:
			if (s_g == G_WOW || s_g == G_GORF || s_g == G_ROBBY) {
				render_sync(main_now() - 3);   // (the sparkle bits)
				outlatch_cd4099(data);
			}
			break;
		case 6:
			if (s_g == G_GORF) {
				const int q = (data >> 1) & 7;
				S.lamplatch = (uint8_t)((S.lamplatch & ~(1 << q)) | ((data & 1) << q));
			}
			break;
		case 7:
			if (s_g == G_WOW || s_g == G_GORF)
				votrax_speech_w(data);
			break;
		}
		return input_mux_r(offset & 7);
	}
	if ((offset & 0x0f) >= 0x0c) {
		if (s_g == G_DEMNDRGN && (offset & 3) < 2)
			return rport((offset & 3) ? P_FIREY : P_FIREX);
		return 0;
	}
	return 0xff;
}

static void astrocade_io_w(int chip, uint16_t offset, uint8_t data)
{
	snd_sync();
	astrocade_snd_write(&s_astro[chip], offset, data);
}

static void seawolf2_sound_1_w(uint8_t data)   // port 0x40
{
	const uint8_t rising = data & ~S.port_1_last;
	S.port_1_last = data;
	snd_sync();
	if (rising & 0x01) samp_start(1, 1);   // left torpedo
	if (rising & 0x02) samp_start(0, 0);   // left ship hit
	if (rising & 0x04) samp_start(4, 4);   // left mine hit
	if (rising & 0x08) samp_start(6, 1);   // right torpedo
	if (rising & 0x10) samp_start(5, 0);   // right ship hit
	if (rising & 0x20) samp_start(9, 4);   // right mine hit
}

static void seawolf2_sound_2_w(uint8_t data)   // port 0x41
{
	const uint8_t rising = data & ~S.port_2_last;
	S.port_2_last = data;
	snd_sync();
	static const int vch[8] = { 0, 1, 3, 4, 5, 6, 8, 9 };
	for (int i = 0; i < 8; i++)
		S.ch_vol[vch[i]] = (data & 0x80) ? 1.0f : 0.0f;
	S.ch_vol[2] = (float)(~data & 0x07) / 7.0f;   // (the dive's panning)
	S.ch_vol[7] = (float)(data & 0x07) / 7.0f;
	if (rising & 0x08) {
		samp_start(2, 2);
		samp_start(7, 2);
	}
	if (rising & 0x10) samp_start(8, 3);   // right sonar
	if (rising & 0x20) samp_start(3, 3);   // left sonar
}

static void demndrgn_banksw_w(uint8_t data)
{
	const int bank = (data >> 5) & 3;
	S.bank4000 = (uint8_t)bank;
	S.bank8000 = (uint8_t)bank;
}

static void profpac_banksw_w(uint8_t data)
{
	demndrgn_banksw_w(data);
	if (data & 0x80) {   // (a jumper could make the base 0xa8)
		const int bank = data - 0x80;
		S.bank4000 = (uint8_t)(bank < 0x28 ? 4 + bank : 4 + 0x28);
	}
}

static uint8_t io_read(z80 *z, uint8_t port)
{
	const uint16_t a = z->mem_ptr;
	const int lo = a & 0xff;
	if (s_g == G_SEAWOLF2) {   // (global mask 0xff)
		if (lo < 0x10)
			return video_register_r((uint16_t)lo);
		if (lo >= 0x10 && lo <= 0x13)
			return input_mux_r(lo - 0x10);
		return 0;
	}
	if (lo < 0x10)
		return video_register_r(a);
	if (lo < 0x20) {
		if (s_16col && s_g != G_PROFPAC && s_g != G_DEMNDRGN)
			return 0;
		return astrocade_io_r((uint16_t)((a & 0xff00) | (lo - 0x10)));
	}
	if (s_16col && lo == 0xc3)
		return S.pp_intercept;
	(void)port;
	return 0;
}

static uint8_t main_in(z80 *z, uint8_t port)
{
	render_sync(main_now() - 3);   // (an I/O read: three clocks before the end)
	return io_read(z, port);
}

static void main_out(z80 *z, uint8_t port, uint8_t v)
{
	render_sync(main_now() - 3);   // (an I/O write: three clocks before the end)
	const uint16_t a = z->mem_ptr;
	const int lo = a & 0xff;
	(void)port;
	if (s_g == G_SEAWOLF2) {
		if (lo < 0x10)
			video_register_w((uint16_t)lo, v);
		else if (lo == 0x19)
			expand_register_w(v);
		else if ((lo & ~0x18) == 0x40)
			seawolf2_sound_1_w(v);
		else if ((lo & ~0x18) == 0x41)
			seawolf2_sound_2_w(v);
		return;   // (0x42 / 0x43: the lamps)
	}
	if (lo < 0x10) {
		video_register_w(a, v);
		return;
	}
	if (lo <= 0x18) {
		if (s_g != G_DEMNDRGN)
			astrocade_io_w(0, (uint16_t)((a & 0xff00) | (lo - 0x10)), v);
		return;
	}
	if (lo == 0x19) {
		expand_register_w(v);
		return;
	}
	if (s_g == G_EBASES) {
		if ((lo & 0xf8) == 0x20)
			;   // (the coin counter)
		else if ((lo & 0xf8) == 0x28) {
			S.input_select = v & 3;
			S.trackball_last = S.track[S.input_select];
		}
		return;
	}
	if (a == 0xa55b) {
		S.ram_write_enable = 1;
		return;
	}
	if (lo >= 0x78 && lo <= 0x7e) {
		pattern_board_w(lo - 0x78, v);
		return;
	}
	if (lo >= 0x50 && lo <= 0x58 && s_nchips > 1) {
		astrocade_io_w(1, (uint16_t)((a & 0xff00) | (lo - 0x50)), v);
		return;
	}
	if (s_16col) {
		if (lo == 0xbf)
			profpac_page_select_w(v);
		else if (lo >= 0xc0 && lo <= 0xc5)
			profpac_screenram_ctrl_w(lo - 0xc0, v);
		else if (lo == 0xf3) {
			if (s_g == G_PROFPAC)
				profpac_banksw_w(v);
			else
				demndrgn_banksw_w(v);
			map_main();
		}
	}
}

// ---- video ----
static void render_line(int y)
{
	uint16_t *dest = s_fb[s_cur] + y * VIS_W;
	const int effy = astro_vpos(y);
	if (s_16col) {
		uint16_t offset = (uint16_t)(S.pp_vispage * 0x4000 + effy * 80);
		for (int x = 0; x < VIS_W / 4; x++) {
			const int effx = x - HORZ_OFFSET / 4;
			const uint16_t data = (effx >= 0 && effx < 80 && effy < S.vblank) ? s_pvram[offset++] : 0;
			*dest++ = S.pp_palette[(data >> 12) & 0x0f];
			*dest++ = S.pp_palette[(data >> 8) & 0x0f];
			*dest++ = S.pp_palette[(data >> 4) & 0x0f];
			*dest++ = S.pp_palette[data & 0x0f];
		}
		return;
	}
	const int bw = (s_video_config & AC_MONITOR_BW) && !(s_port[P_FAKE] >= 0 && (rport(P_FAKE) & 1));
	const int colormask = bw ? 0 : 0x1f0;
	const int xystep = 2 - S.video_mode;
	const int stars = s_video_config & AC_STARS;
	uint16_t offset = (uint16_t)((effy / xystep) * (80 / xystep));
	uint32_t sparkleoffs = 0, staroffs = 0;
	if (stars) {
		const uint32_t sparklebase = (uint32_t)(((uint64_t)S.frame_number * (H_TOTAL * V_TOTAL)) % RNG_PERIOD);
		staroffs = (uint32_t)effy * H_TOTAL;
		sparkleoffs = sparklebase + (uint32_t)y * H_TOTAL;
		if (sparkleoffs >= RNG_PERIOD)
			sparkleoffs -= RNG_PERIOD;
	}
	for (int x = 0; x < VIS_W / 4; x += xystep) {
		const int effx = x - HORZ_OFFSET / 4;
		const uint8_t *colorbase = &S.colors[(effx < S.colorsplit) ? 4 : 0];
		uint8_t data = (effx >= 0 && effx < 80 && effy < S.vblank) ? s_videoram[offset++ & 0x3fff] : S.bgdata;
		for (int xx = 0; xx < 4; xx++) {
			const int pixdata = (data >> 6) & 3;
			int colordata = colorbase[pixdata] << 1;
			int luma = colordata & 0x0f;
			if (stars) {
				if (S.sparkle[pixdata] == 0) {
					if (pixdata != 0 || (s_sparklestar[staroffs] & 0x10))
						luma = s_sparklestar[sparkleoffs] & 0x0f;
					else
						colordata = luma = 0;
				}
				staroffs++;
				if (++sparkleoffs >= RNG_PERIOD)
					sparkleoffs = 0;
			}
			const uint16_t color = (uint16_t)((colordata & colormask) | luma);
			*dest++ = color;
			if (xystep == 2)
				*dest++ = color;
			data <<= 2;
		}
	}
}

static void init_sparklestar(void)
{
	uint32_t shiftreg = 0;
	for (int i = 0; i < RNG_PERIOD; i++) {
		const uint32_t newbit = ((shiftreg >> 12) ^ ~shiftreg) & 1;
		shiftreg = (shiftreg >> 1) | (newbit << 16);
		s_sparklestar[i] = (uint8_t)((((shiftreg >> 4) & 1) << 3) | (((shiftreg >> 12) & 1) << 2) |
		                             (((shiftreg >> 16) & 1) << 1) | (((shiftreg >> 8) & 1) << 0));
		if ((shiftreg & 0xff) == 0xfe)
			s_sparklestar[i] |= 0x10;
	}
}

static void ac_render(void)
{
	const uint16_t *src = s_fb[s_cur ^ 1];
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, src + y * VIS_W, VIS_W * sizeof(uint16_t));
	memcpy(rbx_video.palette, s_pal, (size_t)s_npal * sizeof(uint32_t));
}

static void present(void)
{
	rbx_video_wait_idle();
	s_cur ^= 1;
	rbx_video_frame_done();
}

// ---- inputs ----
static void inputs_frame(void)
{
	if (s_g == G_SEAWOLF2) {
		for (int i = 0; i < 2; i++) {   // (P1HANDLE: player 2's periscope, P2HANDLE player 1's; 64 positions)
			const int player = 2 - i;
			int d = rbx_analog(player, RBX_IPT_POSITIONAL);
			if (!d) {
				const uint32_t in = rbx_input(player);
				d = (in & RBX_IN_LEFT) ? -4 : (in & RBX_IN_RIGHT) ? 4 : 0;
			}
			S.scope_sub[i] = (int16_t)(S.scope_sub[i] + d);
		}
	}
	if (s_g == G_EBASES) {   // TRACKX1 / TRACKY1 (player 1), TRACKX2 / TRACKY2 (player 2): order X2 Y2 X1 Y1
		S.track[2] = (uint8_t)(S.track[2] + rbx_analog_dpad(1, RBX_IPT_TRACKBALL_X, 5));
		S.track[3] = (uint8_t)(S.track[3] + rbx_analog_dpad(1, RBX_IPT_TRACKBALL_Y, 5));
		S.track[0] = (uint8_t)(S.track[0] + rbx_analog_dpad(2, RBX_IPT_TRACKBALL_X, 5));
		S.track[1] = (uint8_t)(S.track[1] + rbx_analog_dpad(2, RBX_IPT_TRACKBALL_Y, 5));
	}
	if (s_g == G_DEMNDRGN) {
		S.move[0] = (uint8_t)(S.move[0] + rbx_analog_dpad(1, RBX_IPT_TRACKBALL_X, 2));
		S.move[1] = (uint8_t)(S.move[1] + rbx_analog_dpad(1, RBX_IPT_TRACKBALL_Y, 2));
	}
}

// the seawolf2 periscope table (PORT_REMAP_TABLE): the raw position 0..63 to the encoder's code
static const uint8_t s_controller_table[64] = {
	0x20, 0x21, 0x23, 0x22, 0x26, 0x27, 0x25, 0x24, 0x2c, 0x2d, 0x2f, 0x2e, 0x2a, 0x2b, 0x29, 0x28,
	0x38, 0x39, 0x3b, 0x3a, 0x3e, 0x3f, 0x3d, 0x3c, 0x34, 0x35, 0x37, 0x36, 0x32, 0x33, 0x31, 0x30,
	0x10, 0x11, 0x13, 0x12, 0x16, 0x17, 0x15, 0x14, 0x1c, 0x1d, 0x1f, 0x1e, 0x1a, 0x1b, 0x19, 0x18,
	0x08, 0x09, 0x0b, 0x0a, 0x0e, 0x0f, 0x0d, 0x0c, 0x04, 0x05, 0x07, 0x06, 0x02, 0x03, 0x01, 0x00
};
static uint8_t s_scope_raw[2];   // (state: in S.scope as the remapped code; the raw position here, rebuilt on load)

static void scope_update(void)
{
	for (int i = 0; i < 2; i++) {
		int pos = s_scope_raw[i];
		while (S.scope_sub[i] >= 8) { S.scope_sub[i] -= 8; pos++; }
		while (S.scope_sub[i] <= -8) { S.scope_sub[i] += 8; pos--; }
		pos = pos < 0 ? 0 : pos > 63 ? 63 : pos;
		s_scope_raw[i] = (uint8_t)pos;
		S.scope[i] = s_controller_table[pos];
	}
}

// ---- machine ----
static void run_main(int64_t end)
{
	if (s_main.cyc > 0x40000000ul) {
		s_main.cyc -= 0x40000000ul;
		S.cyc_base += 0x40000000;
	}
	if (main_now() < end)
		cpu_irq_check(), z80_run(&s_main, (unsigned long)(end - S.cyc_base), &S.irq_line, 1);
}

static void cpu_reset(void)
{
	const unsigned long cyc = s_main.cyc;
	z80_init(&s_main);
	s_main.ix = s_main.iy = 0xffff;   // (MAME z80: IX and IY are FFFF after a reset)
	s_main.read_byte = main_rd;
	s_main.write_byte = main_wr;
	s_main.port_in = main_in;
	s_main.port_out = main_out;
	s_main.cyc = cyc;
	S.irq_line = 0;
}

static void soft_reset(void)   // (the watchdog)
{
	cpu_reset();
	for (int c = 0; c < 2; c++)
		astrocade_snd_reset(&s_astro[c]);
	S.bank4000 = S.bank8000 = 0;
	S.outlatch = S.lamplatch = 0;
	S.watchdog = 0;
	map_main();
}

static void ac_reset(void)
{
	rbx_video_wait_idle();
	memset(&S, 0, sizeof(S));
	S.intoff_line = -1;
	S.pend_line = -1;
	S.ev_line = -1;
	S.interrupt_scanline = 0xff;
	S.port_1_last = S.port_2_last = 0xff;
	S.gain_astro0 = S.gain_vox = 1.0f;
	for (int c = 0; c < NSAMP_CH; c++) {
		S.ch_idx[c] = -1;
		S.ch_vol[c] = 1.0f;
	}
	s_scope_raw[0] = s_scope_raw[1] = 0x1f;
	scope_update();
	memset(s_videoram, 0, sizeof(s_videoram));
	memset(s_prot, 0, sizeof(s_prot));
	if (!s_16col && s_g != G_ROBBY)
		memset(s_hiram, 0, sizeof(s_hiram));
	else
		memset(s_hiram + 0x2800, 0, sizeof(s_hiram) - 0x2800);   // (the NVRAM 0xe000-0xe7ff kept)
	if (s_pvram)
		memset(s_pvram, 0, 0x4000 * 4 * sizeof(uint16_t));
	for (int c = 0; c < 2; c++)
		astrocade_snd_reset(&s_astro[c]);
	if (s_has_votrax) {
		votrax_init(&s_vox, s_vox_rom, 756000);
		votrax_reset(&s_vox);
	}
	s_main.cyc = 0;
	cpu_reset();
	map_main();
	for (int i = 0; i < 2; i++)
		memset(s_fb[i], 0, VIS_W * VIS_H * sizeof(uint16_t));
}

static void ac_exit(void);

static int find_cfg(const char *machine)
{
	char name[64];
	snprintf(name, sizeof(name), "%s", machine);
	char *colon = strchr(name, ':');
	if (colon)
		*colon = 0;
	for (size_t i = 0; i < sizeof(s_cfgs) / sizeof(s_cfgs[0]); i++)
		if (!strcmp(s_cfgs[i].machine, name))
			return s_cfgs[i].g;
	return -1;
}

static int ac_init(const rbx_game *g)
{
	s_g = find_cfg(g->machine);
	if (s_g < 0) {
		rbx_fail("%s: machine %s is not emulated", g->set, g->machine);
		return -1;
	}
	s_16col = s_g == G_PROFPAC || s_g == G_DEMNDRGN;
	static const uint8_t vcfg[] = { 0, AC_SOUND_PRESENT | AC_MONITOR_BW, AC_SOUND_PRESENT | AC_MONITOR_BW,
	                                AC_SOUND_PRESENT | AC_LIGHTPEN_INTS | AC_STARS, AC_SOUND_PRESENT | AC_LIGHTPEN_INTS | AC_STARS,
	                                AC_SOUND_PRESENT, AC_SOUND_PRESENT, 0 };
	s_video_config = vcfg[s_g];
	s_nchips = (s_g == G_SEAWOLF2 || s_g == G_DEMNDRGN) ? 0 :
	           (s_g == G_EBASES || s_g == G_SPACEZAP) ? 1 : 2;
	s_has_votrax = s_g == G_WOW || s_g == G_GORF;
	s_stereo = s_g == G_SEAWOLF2 || s_g == G_WOW || s_g == G_ROBBY || s_g == G_PROFPAC;
	s_watchdog_on = s_g != G_SEAWOLF2 && s_g != G_DEMNDRGN;
	s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_banks = s_eprom = NULL;
	s_banks_size = s_eprom_size = 0;
	if (s_16col) {
		s_banks = rbx_region("banks", &s_banks_size);
		if (!s_banks || s_banks_size < 0x20000) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		if (s_g == G_PROFPAC) {
			s_eprom = rbx_region("epromboard", &s_eprom_size);
			if (!s_eprom || s_eprom_size < 0xa0000) {
				rbx_fail("%s: ROM regions missing", g->set);
				return -1;
			}
		}
	}
	s_vox_rom = NULL;
	if (s_has_votrax) {
		uint32_t vs = 0;
		s_vox_rom = rbx_region("votrax", &vs);
		if (!s_vox_rom || vs < 0x200) {
			rbx_fail("%s: Votrax SC-01 ROM (sc01.bin) missing", g->set);
			return -1;
		}
	}
	memset(s_zero, 0, sizeof(s_zero));
	s_npal = s_16col ? 4096 : 512;
	s_pal = (uint32_t *)calloc((size_t)s_npal, sizeof(uint32_t));
	s_fb[0] = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_fb[1] = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_pvram = s_16col ? (uint16_t *)calloc(0x4000 * 4, sizeof(uint16_t)) : NULL;
	s_sparklestar = (s_video_config & AC_STARS) ? (uint8_t *)calloc(RNG_PERIOD, 1) : NULL;
	if (!s_pal || !s_fb[0] || !s_fb[1] || (s_16col && !s_pvram) || ((s_video_config & AC_STARS) && !s_sparklestar)) {
		rbx_fail("%s: out of memory", g->set);
		ac_exit();
		return -1;
	}
	if (s_16col)
		profpac_palette();
	else
		astrocade_palette();
	if (s_sparklestar)
		init_sparklestar();
	s_cur = 0;
	// samples (Sea Wolf II: samples/seawolf.zip)
	memset(s_samp, 0, sizeof(s_samp));
	if (s_g == G_SEAWOLF2) {
		static const char *const names[5] = { "shiphit", "torpedo", "dive", "sonar", "minehit" };
		rbx_zip *z = rbx_samples_open("seawolf");
		for (int i = 0; i < 5; i++)
			s_samp[i] = z ? rbx_sample_load(z, names[i], OUT_RATE, &s_samp_len[i]) : NULL;
		if (z)
			rbx_zip_close(z);
	}
	static const char *const tags[P_COUNT] = { "P1HANDLE", "P2HANDLE", "P3HANDLE", "P4HANDLE", "FAKE", "TRACKX1",
	                                           "TRACKY1", "TRACKX2", "TRACKY2", "MOVEX", "MOVEY", "FIREX", "FIREY" };
	for (int i = 0; i < P_COUNT; i++)
		s_port[i] = rbx_port_find(tags[i]);
	// NVRAM (Robby Roto, Professor Pac-Man, Demons & Dragons: 0xe000-0xe7ff, all 0 at first)
	memset(s_hiram, 0, sizeof(s_hiram));
	s_nv_path[0] = 0;
	if (s_g == G_ROBBY || s_16col) {
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(s_hiram + 0x2000, 1, 0x800, f) != 0x800)
					memset(s_hiram + 0x2000, 0, 0x800);
				fclose(f);
			}
		}
	}
	if ((s_stereo ? rbx_audio_setup_stereo(OUT_RATE) : rbx_audio_setup(OUT_RATE)) ||
	    rbx_video_setup(VIS_W, VIS_H, s_npal)) {
		rbx_fail("%s: out of memory", g->set);
		ac_exit();
		return -1;
	}
	z80_outi_mame = 1;
	ac_reset();
	return 0;
}

static void ac_exit(void)
{
	rbx_video_wait_idle();
	if (s_nv_path[0]) {
		rbx_file_put_now(s_nv_path, s_hiram + 0x2000, 0x800);
		s_nv_path[0] = 0;
	}
	z80_outi_mame = 0;
	for (int i = 0; i < 5; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_pal);
	free(s_fb[0]);
	free(s_fb[1]);
	free(s_pvram);
	free(s_sparklestar);
	s_pal = NULL;
	s_fb[0] = s_fb[1] = NULL;
	s_pvram = NULL;
	s_sparklestar = NULL;
}

static void line_events(int line)
{
	if (line == 0 && S.vblanks)   // (the vblank's end: MAME's frame number, from the first vblank's on)
		S.frame_number++;
	if (S.intoff_line == line) {   // (the interrupt-off timer)
		S.irq_line = 0;
		S.intoff_line = -1;
	}
	if (line == 1)   // (MAME's first scanline callback is line 1's)
		S.started = 1;
	if (S.started)
		scanline_callback(line);
}

static void ac_frame(void)
{
	rbx_audio.frame_mhz = 60054;   // (7.159 MHz / (455 x 262))
	inputs_frame();
	if (s_g == G_SEAWOLF2)
		scope_update();
	// a frame from the vblank's start (MAME's screen starts there: line 240) to the last visible line
	for (int i = 0; i < V_TOTAL; i++) {
		const int line = (i + VIS_H) % V_TOTAL;
		S.line = (int16_t)line;
		if (S.ev_line != line)
			line_events(line);
		S.ev_line = -1;
		irq_check();
		S.irq_early = 0;
		// (MAME's scheduler: the CPU runs the whole clocks that fit before the line's end, about 113.75 a line, and
		// the instructions that start within them)
		S.lines++;
		if (line < VIS_H) {
			S.pend_line = line;
			S.pend_lines = S.lines;
		}
		run_main((int64_t)(S.lines * H_TOTAL * CPU_CLOCK / PIX_CLOCK));
		if (S.pend_line >= 0) {
			render_line(S.pend_line);
			S.pend_line = -1;
		}
	}
	present();
	S.vblanks++;
	if (s_watchdog_on && ++S.watchdog >= 128)   // (the vblank count)
		soft_reset();
	snd_advance(main_now());
}

// ---- save states ----
static int ac_state(void *ctx, int load)
{
	int rc = 0;
	rc |= rbx_state_io(ctx, "ac", &S, sizeof(S));
	rc |= rbx_state_io(ctx, "ac_main", &s_main, sizeof(s_main));
	rc |= rbx_state_io(ctx, "ac_vram", s_videoram, sizeof(s_videoram));
	rc |= rbx_state_io(ctx, "ac_ram", s_hiram, sizeof(s_hiram));
	rc |= rbx_state_io(ctx, "ac_prot", s_prot, sizeof(s_prot));
	rc |= rbx_state_io(ctx, "ac_snd", s_astro, sizeof(s_astro));
	rc |= rbx_state_io(ctx, "ac_scope", s_scope_raw, sizeof(s_scope_raw));
	if (s_has_votrax)
		rc |= rbx_state_io(ctx, "ac_vox", &s_vox, sizeof(s_vox));
	if (s_pvram)
		rc |= rbx_state_io(ctx, "ac_pvram", s_pvram, 0x4000 * 4 * sizeof(uint16_t));
	if (rc)
		return -1;
	if (load) {
		s_main.read_byte = main_rd;
		s_main.write_byte = main_wr;
		s_main.port_in = main_in;
		s_main.port_out = main_out;
		map_main();
	}
	return 0;
}

static int ac_save(void *ctx) { return ac_state(ctx, 0); }
static int ac_load(void *ctx) { return ac_state(ctx, 1); }
static int ac_supported(const char *machine) { return find_cfg(machine) >= 0; }

const rbx_driver rbx_drv_astrocde = { "Midway Astrocade", ac_init, ac_exit, ac_reset, ac_frame, ac_save, ac_load,
                                      ac_supported, ac_render, NULL };
