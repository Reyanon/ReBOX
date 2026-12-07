/*  Dynax / Nakanihon "ddenlovr" boards (the NAKANIHON NL-00x blitter games). Ported from MAME 0.289
    src/mame/dynax/ddenlovr.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria, Luca Elia), with
    src/devices/machine/msm6242.cpp (BSD-3-Clause, copyright-holders: Nathan Woods) for the RTC and
    src/devices/cpu/z80/tmpz84c015.cpp (BSD-3-Clause, copyright-holders: hap) for the TMPZ84C015's daisy chain.
    The blitter draws at once into 4 (Monkey Mole Panic: 8) 512 x 512 byte layers; the mixer lays them over a
    background pen in one of 24 orders, each with a palette base / mask and a transparent pen / mask.
    Boards:
    - 68000 at 12 MHz (Don Den Lover, Quiz 365, Nettoh Quiz Champion, Ultra Champion, Akamaru): IRQ 1 at vblank and
      from the blitter (enabled by a LS259 output); YM2413, YMZ284 / YM2149, OKI M6295 (banked), RTC 72421 / 62421.
    - TMPZ84C015 (Z80 with CTC, SIO, PIO) at 8 MHz (Quiz Channel Question, Rong Rong, Super Hana Paradise, The First
      Funky Fighter): IM 2
      through the internal daisy chain (vblank on PIO strobe A or CTC trigger 0, blitter on CTC triggers 0 / 1, RTC
      on CTC trigger 2 / 1); YM2413, OKI M6295, MSM6242.
    - Z80 at 8 MHz with a sound Z80 (Monkey Mole Panic, Animal Land Jr.): IM 0, RST 08 at vblank, RST 18 from the
      blitter and the RTC; the sound Z80 has a YM2413 and an AY-3-8910, its NMI from the sound latch.
    The RTC starts at 2000-01-01 00:00:00 (MAME: the host's clock). The SIO is not emulated (nothing uses it).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/z80ctc.h"
#include "../../machine/z80pio.h"
#include "../../sound/ay8910.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"

#include <stddef.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define DD_NEON 1
#endif
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum {
	M_DDENLOVR, M_DDENLOVJ, M_DDENLOVRK, M_AKAMARU, M_QUIZ365, M_NETTOQC, M_ULTRCHMP,   // 68000
	M_QUIZCHQ, M_RONGRONG, M_HPARADIS, M_FUNKYFIG,                                    // TMPZ84C015
	M_MMPANIC,                                                                        // Z80 + sound Z80
	M_COUNT
};
static const char *const s_mnames[M_COUNT] = {
	"ddenlovr", "ddenlovj", "ddenlovrk", "akamaru", "quiz365", "nettoqc", "ultrchmp",
	"quizchq", "rongrong", "hparadis", "funkyfig", "mmpanic",
};
#define IS_68K(m) ((m) <= M_ULTRCHMP)
#define IS_TMPZ(m) ((m) >= M_QUIZCHQ && (m) <= M_FUNKYFIG)
#define QUIZCHQ_SOUND(m) ((m) == M_QUIZCHQ || (m) == M_RONGRONG || (m) == M_HPARADIS)   // (YM2413 + OKI only)

#define VIS_W 336
#define VIS_Y0 5
#define VIS_H 240
#define VBL_LINE 245
#define FRAME_MHZ 60000
#define PAL_N 0x200
#define XTAL_28M 28636363u
#define XTAL_14M 14318181u

enum { BLIT_NEXT = 0, BLIT_LINE, BLIT_COPY, BLIT_SKIP, BLIT_CHANGE_NUM, BLIT_CHANGE_PEN, BLIT_UNKNOWN, BLIT_STOP };
static const uint8_t k_ddenlovr_commands[8] = { BLIT_NEXT, BLIT_LINE, BLIT_COPY, BLIT_SKIP,
                                                BLIT_UNKNOWN, BLIT_CHANGE_NUM, BLIT_CHANGE_PEN, BLIT_STOP };
static const uint8_t k_mjflove_commands[8] = { BLIT_STOP, BLIT_CHANGE_PEN, BLIT_CHANGE_NUM, BLIT_UNKNOWN,
                                               BLIT_SKIP, BLIT_COPY, BLIT_LINE, BLIT_NEXT };

// ---- configuration (set at init) ----
static int s_m, s_lines, s_layers;
static uint32_t s_cpu_clock;
static const uint8_t *s_blit_commands;
static uint8_t *s_rom, *s_srom, *s_gfx, *s_oki_rom;
static uint32_t s_rom_size, s_srom_size, s_gfx_size, s_oki_size, s_oki_banks;
static uint8_t *s_pix[8];
// the drawing side's copies of the layers (s_copy), brought up to date at the vblank: only the rows the blitter
// wrote since (s_dirty), the rest as they were
static uint8_t *s_copy[8];
static uint8_t s_dirty[8][512];
static int s_port_p1, s_port_p2, s_port_sys, s_port_dsw[3], s_port_in[3], s_port_key[10];
static okim6295_t s_oki;
static ay8910_t s_ay;
static int s_has_ay;
static z80 s_main, s_snd;
static z80ctc_t s_ctc;
static z80pio_t s_pio;
static const uint8_t *s_zmap[256], *s_smap[256];
static int32_t *s_mix, *s_ayb;
static int s_mix_cap, s_ay_cap;
static int s_live_line;

typedef struct {
	uint8_t reg[3], irq_flag, irq_type, out;
	uint16_t tick, pulse;
	uint8_t sec, min, hour, day, month, year, wday;   // (wday 1 = Sunday .. 7)
} rtc_t;

static struct dd_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];      // 68000 0xff0000-0xffffff
	uint8_t zram[0x2000];      // Z80 0x6000-0x7fff (0x7000: Monkey Mole Panic's plain RAM)
	uint8_t bankram[0x8000];   // Z80 0x7000-0x7fff banked (8 x 0x1000, in the ROM region on the board)
	uint8_t sram[0x800];       // sound Z80 0x6000-0x66ff
	// blitter / mixer
	uint32_t blit_address;
	int32_t blit_x, blit_y, rect_width, rect_height, clip_width, clip_height, line_length, clip_x, clip_y;
	int32_t scroll[16];
	uint16_t dest_layer, palette_base[8];
	uint8_t blit_flip, blit_pen, blit_pen_mode, blit_pen_mask, irq_flag, irq_enable, clip_ctrl;
	uint8_t priority, priority2, bgcolor, bgcolor2, layer_enable, layer_enable2, blit_regs[2];
	uint8_t palette_mask[8], trans_pen[8], trans_mask[8];
	uint8_t palram[0x200];
	uint32_t pens[PAL_N];
	// machine
	uint8_t input_sel, dsw_sel, latch259, okibank, bank1, bank2, irq_prio;
	uint8_t soundlatch, soundlatch_pending, funkyfig_lockout, wdtmr, keyb;
	uint16_t prot_16, quiz365_prot[2], protection1[2], protection2;
	rtc_t rtc;
	// CPUs
	uint8_t main_line, main_vector, snd_line, irq_line;
	int64_t cyc_base, ctc_time;
	uint64_t cpu_frac, snd_frac, ym_frac, ay_frac, rtc_frac;
	uint32_t oki_acc;
	int32_t oki_out;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

// the drawing snapshot (taken at the vblank on the emulation thread, mixed by dd_render, the render thread on the Vita):
// each shown layer's visible pixels (its rows and columns at the frame's scroll, unwrapped) and its mixing values
static struct {
	int order[8], n;   // (the layers to mix, back to front: their copies s_copy at their scroll)
	int sx[8], sy[8];
	int penmask[8], palbase[8], transmask[8], transpen[8];
	uint16_t bg;
	uint32_t pens[PAL_N];
} *s_snap;

// =====================================================================================================================
// RTC (MSM6242 / RTC 62421 / 72421)
// =====================================================================================================================
static void rtc_out(int state);

static void rtc_set_irq(int active)
{
	if (active)
		b.rtc.reg[0] |= 0x04;
	else
		b.rtc.reg[0] &= 0x0b;
	b.rtc.out = (uint8_t)active;
	rtc_out(active);
	if (active && !(b.rtc.reg[1] & 2))   // pulsed: cleared after 7.8125 ms
		b.rtc.pulse = 256;
}

static void rtc_irq(int type)
{
	if (b.rtc.irq_flag == 1 && b.rtc.irq_type == type)
		rtc_set_irq(1);
}

static int rtc_days_in_month(int month, int year)
{
	static const uint8_t d[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
	if (month == 2 && (year % 4) == 0)
		return 29;
	return d[(month - 1) % 12];
}

static void rtc_advance(uint32_t n)
{
	rtc_t *r = &b.rtc;
	if (!n)
		return;
	if (r->pulse) {
		if (r->pulse <= n) {
			r->pulse = 0;
			rtc_set_irq(0);
		} else
			r->pulse = (uint16_t)(r->pulse - n);
	}
	if ((r->tick / 0x200) != (r->tick + n) / 0x200)
		rtc_irq(0);
	const uint32_t t = r->tick + n;
	r->tick = (uint16_t)(t & 0x7fff);
	if (t < 0x8000)
		return;
	rtc_irq(1);
	if (++r->sec < 60)
		return;
	r->sec = 0;
	rtc_irq(2);
	if (++r->min < 60)
		return;
	r->min = 0;
	rtc_irq(3);
	if (++r->hour < 24)
		return;
	r->hour = 0;
	r->wday = (uint8_t)(r->wday % 7 + 1);
	if (++r->day <= rtc_days_in_month(r->month, r->year))
		return;
	r->day = 1;
	if (++r->month <= 12)
		return;
	r->month = 1;
	r->year = (uint8_t)((r->year + 1) % 100);
}

static void rtc_reset(void)
{
	rtc_t *r = &b.rtc;
	memset(r, 0, sizeof(*r));
	r->reg[1] = 6;
	r->reg[2] = 4;
	r->day = 1;
	r->month = 1;
	r->year = 0;
	r->wday = 7;   // (2000-01-01: a Saturday)
}

static uint8_t rtc_read(int offset)
{
	const rtc_t *r = &b.rtc;
	switch (offset & 15) {
	case 0: return r->sec % 10;
	case 1: return r->sec / 10;
	case 2: return r->min % 10;
	case 3: return r->min / 10;
	case 4: case 5: {
		int hour = r->hour, pm = 0;
		if (!(r->reg[2] & 0x04)) {
			if (hour >= 12)
				pm = 1;
			hour %= 12;
			if (!hour)
				hour = 12;
		}
		return (uint8_t)((offset & 15) == 4 ? hour % 10 : (hour / 10) | (pm << 2));
	}
	case 6: return r->day % 10;
	case 7: return r->day / 10;
	case 8: return r->month % 10;
	case 9: return r->month / 10;
	case 10: return r->year % 10;
	case 11: return r->year / 10 % 10;
	case 12: return (uint8_t)(r->wday - 1);
	case 13: case 14: case 15: return r->reg[(offset & 15) - 13];
	}
	return 0;
}

static void rtc_write(int offset, uint8_t data)
{
	rtc_t *r = &b.rtc;
	switch (offset & 15) {
	case 13:
		if (!(data & 4) && (r->reg[0] & 4)) {
			rtc_set_irq(0);
			r->pulse = 0;
		}
		r->reg[0] = (uint8_t)((data & 0x09) | (r->reg[0] & 0x06));
		break;
	case 14:
		r->reg[1] = data & 0x0f;
		if (!(data & 1)) {
			r->irq_flag = 1;
			r->irq_type = (uint8_t)((data & 0x0c) >> 2);
		} else {
			r->irq_flag = 0;
			rtc_set_irq(0);
		}
		break;
	case 15:
		if (!(data & 1) && (r->reg[2] & 1))
			r->reg[2] = (uint8_t)((r->reg[2] & ~0x04) | (data & 0x04));
		else
			r->reg[2] = (uint8_t)((data & 0x0b) | (r->reg[2] & 4));
		break;
	}
}

// =====================================================================================================================
// blitter
// =====================================================================================================================
static void blitter_irq(int state);
static void dd_ctc_trg(int ch, int state);
static void mm_irq(uint8_t vector);

// the layers a blit draws to (b.dest_layer), listed at the blit's start (plot_prep)
static uint8_t *s_dst[8], *s_dstd[8];
static int s_ndst;
static void plot_prep(void)
{
	s_ndst = 0;
	for (int l = 0; l < 4; l++)
		if (b.dest_layer & (1 << l)) {
			s_dstd[s_ndst] = s_dirty[l];
			s_dst[s_ndst++] = s_pix[l];
		}
	if (s_layers > 4)
		for (int l = 0; l < 4; l++)
			if (b.dest_layer & (0x100 << l)) {
				s_dstd[s_ndst] = s_dirty[4 + l];
				s_dst[s_ndst++] = s_pix[4 + l];
			}
}

static inline void do_plot(int x, int y, int pen)
{
	y &= 0x1ff;
	x &= 0x1ff;
	if (b.blit_flip & 0x10) {   // swap x & y
		const int t = x;
		x = y;
		y = t;
	}
	const int xclip = (x < b.clip_x) || (x > b.clip_width);
	const int yclip = (y < b.clip_y) || (y > b.clip_height);
	if (!(b.clip_ctrl & 1) && xclip) return;
	if (!(b.clip_ctrl & 2) && !xclip) return;
	if (!(b.clip_ctrl & 4) && yclip) return;
	if (!(b.clip_ctrl & 8) && !yclip) return;
	const int addr = 512 * y + x;
	for (int k = 0; k < s_ndst; k++) {
		s_dst[k][addr] = (uint8_t)pen;
		s_dstd[k][y] = 1;
	}
}

// a run of a blit's row without the x / y swap: the y clip once, then each x (the same pixels as do_plot). The row's
// dirty flags once (RBX_DD_SLOWPLOT=1: do_plot for every pixel)
static int s_dd_slowplot;
static uint8_t *s_row[8];
static int s_row_x_in, s_row_x_out;   // (a pixel inside / outside the x clip drawn)
static inline int row_prep(int y)
{
	y &= 0x1ff;
	const int yclip = (y < b.clip_y) || (y > b.clip_height);
	if (!(b.clip_ctrl & 4) && yclip) return 0;
	if (!(b.clip_ctrl & 8) && !yclip) return 0;
	for (int k = 0; k < s_ndst; k++)
		s_row[k] = s_dst[k] + 512 * y;
	s_row_x_in = (b.clip_ctrl & 2) != 0;
	s_row_x_out = (b.clip_ctrl & 1) != 0;
	return 1;
}
static inline int row_plot(int x, int pen)   // (1: drawn)
{
	x &= 0x1ff;
	const int xclip = (x < b.clip_x) || (x > b.clip_width);
	if (xclip ? !s_row_x_out : !s_row_x_in)
		return 0;
	for (int k = 0; k < s_ndst; k++)
		s_row[k][x] = (uint8_t)pen;
	return 1;
}
static inline void row_dirty(int y)
{
	for (int k = 0; k < s_ndst; k++)
		s_dstd[k][y & 0x1ff] = 1;
}

static inline int fetch_bit(int *bit_addr)
{
	const int baddr = *bit_addr & 0x7ffffff;
	*bit_addr = (baddr + 1) & 0x7ffffff;
	if ((uint32_t)(baddr / 8) >= s_gfx_size)
		return 1;
	return (s_gfx[baddr / 8] >> (7 - (baddr & 7))) & 1;
}

static inline int fetch_word(int *bit_addr, int len)
{
	const uint32_t baddr = (uint32_t)*bit_addr & 0x7ffffff;
	if (baddr + (uint32_t)len <= 0x7ffffff && (baddr >> 3) + 3 < s_gfx_size) {   // (in the ROM, no wrap: 4 bytes read
		const uint8_t *p = s_gfx + (baddr >> 3);                                  // at once, len <= 16)
		const uint32_t w = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
		*bit_addr = (int)((baddr + (uint32_t)len) & 0x7ffffff);
		return (int)((w << (baddr & 7)) >> (32 - len));
	}
	int res = 0;
	while (len--)
		res = (res << 1) | fetch_bit(bit_addr);
	return res;
}

static inline int rd_word(uint64_t *acc, int *nacc, uint32_t *bp, int len)
{
	while (*nacc < len) {
		const uint32_t i = *bp & 0xffffff;
		*acc |= (uint64_t)(i < s_gfx_size ? s_gfx[i] : 0xff) << (56 - *nacc);
		*bp = (i + 1) & 0xffffff;
		*nacc += 8;
	}
	const int r = (int)(*acc >> (64 - len));
	*acc <<= len;
	*nacc -= len;
	return r;
}

static uint32_t blit_draw(uint32_t src, int sx)
{
	const int rom_bits = 8;
	int bit_addr = (int)(src & 0xffffff) * rom_bits;
	// (the bits read through a 64-bit reservoir a byte at a time: the same bits as fetch_word, which reads 1s past the
	// ROM and wraps the address at 2^27 bits; RBX_DD_SLOWPLOT=1 fetch_word itself)
	uint64_t acc = 0;
	int nacc = 0;
	uint32_t bp = (uint32_t)(src & 0xffffff);   // (the next byte; bit_addr = bp * 8 - nacc)
	const int slow = s_dd_slowplot;
#define RD_WORD(len) (slow ? fetch_word(&bit_addr, (len)) : rd_word(&acc, &nacc, &bp, (len)))
	const int xinc = (b.blit_flip & 1) ? -1 : 1;
	const int yinc = (b.blit_flip & 2) ? -1 : 1;
	int pen_size = RD_WORD(4) + 1;
	int arg_size = RD_WORD(4) + 1;
	if (pen_size == 16 && arg_size == 16)   // (sryudens game bug)
		return src;
	plot_prep();
	int x = sx;
	for (;;) {
		const int cmd = RD_WORD(3);
		switch (s_blit_commands[cmd]) {
		case BLIT_NEXT:
			b.blit_y += yinc;
			x = sx;
			break;
		case BLIT_LINE: {
			int length = RD_WORD(arg_size);
			int pen = RD_WORD(pen_size);
			if (b.blit_pen_mode)
				pen = b.blit_pen & 0x0f;
			pen |= b.blit_pen & 0xf0;
			if (!(b.blit_flip & 0x10) && !s_dd_slowplot) {
				if (row_prep(b.blit_y)) {
					int any = 0;
					while (length-- >= 0) {
						any |= row_plot(x, pen);
						x += xinc;
					}
					if (any)
						row_dirty(b.blit_y);
				} else
					x += xinc * (length + 1);
				break;
			}
			while (length-- >= 0) {
				do_plot(x, b.blit_y, pen);
				x += xinc;
			}
			break;
		}
		case BLIT_COPY: {
			int length = RD_WORD(arg_size);
			if (!(b.blit_flip & 0x10) && !s_dd_slowplot) {
				const int row = row_prep(b.blit_y), hi = b.blit_pen & 0xf0, lo = b.blit_pen & 0x0f, pm = b.blit_pen_mode;
				int any = 0;
				while (length-- >= 0) {
					int pen = RD_WORD(pen_size);
					if (pm)
						pen = lo;
					if (row)
						any |= row_plot(x, pen | hi);
					x += xinc;
				}
				if (any)
					row_dirty(b.blit_y);
				break;
			}
			while (length-- >= 0) {
				int pen = RD_WORD(pen_size);
				if (b.blit_pen_mode)
					pen = b.blit_pen & 0x0f;
				pen |= b.blit_pen & 0xf0;
				do_plot(x, b.blit_y, pen);
				x += xinc;
			}
			break;
		}
		case BLIT_SKIP:
			x += xinc * RD_WORD(arg_size);
			break;
		case BLIT_CHANGE_NUM:
			arg_size = RD_WORD(4) + 1;
			break;
		case BLIT_CHANGE_PEN:
			pen_size = RD_WORD(3) + 1;
			break;
		default:   // (BLIT_UNKNOWN, BLIT_STOP)
			if (!slow)
				bit_addr = (int)((bp * 8u - (uint32_t)nacc) & 0x7ffffff);
			return (uint32_t)((bit_addr + rom_bits - 1) / rom_bits) & 0xffffff;
		}
	}
}
#undef RD_WORD

static void blit_rect_xywh(void)
{
	plot_prep();
	for (int y = 0; y <= b.rect_height; y++)
		for (int x = 0; x <= b.rect_width; x++)
			do_plot(x + b.blit_x, y + b.blit_y, b.blit_pen);
}

static void fill_layer(int l, int start, int length)
{
	memset(s_pix[l] + start, b.blit_pen, (size_t)length);
	memset(s_dirty[l] + start / 512, 1, (size_t)((start + length - 1) / 512 - start / 512 + 1));
}
static void fill_layers(int start, int length)
{
	for (int l = 0; l < 4; l++)
		if (b.dest_layer & (1 << l))
			fill_layer(l, start, length);
	if (s_layers > 4)
		for (int l = 0; l < 4; l++)
			if (b.dest_layer & (0x100 << l))
				fill_layer(4 + l, start, length);
}

static void blit_rect_yh(void)
{
	const int start = 512 * b.blit_y;
	int length = 512 * (b.rect_height + 1);
	if (start < 512 * 512 && start >= 0) {
		if (start + length > 512 * 512)
			length = 512 * 512 - start;
		if (length > 0)
			fill_layers(start, length);
	}
}

static void blit_fill_xy(int x, int y)
{
	const int start = 512 * y + x;
	if (start >= 0 && start < 512 * 512)
		fill_layers(start, 512 * 512 - start);
}

static void blit_horiz_line(void)
{
	plot_prep();
	for (int i = 0; i <= b.line_length; i++)
		do_plot(b.blit_x++, b.blit_y, b.blit_pen);
}

static void blit_vert_line(void)
{
	plot_prep();
	for (int i = 0; i <= b.line_length; i++)
		do_plot(b.blit_x, b.blit_y++, b.blit_pen);
}

// MAME blitter_w (funky: blitter_w_funkyfig)
static void blitter_w_(int blitter, int offset, uint8_t data, int funky);
static void blitter_w(int blitter, int offset, uint8_t data, int funky)
{
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 4);
	blitter_w_(blitter, offset, data, funky);
	rbx_prof_leave(pa);
}
static void blitter_w_(int blitter, int offset, uint8_t data, int funky)
{
	if (!(offset & 1)) {
		b.blit_regs[blitter] = data;
		return;
	}
	const int hi_bits = (b.blit_regs[blitter] & 0xc0) << 2;
	const int reg = b.blit_regs[blitter] & 0x3f;
	switch (reg) {
	case 0x00:
		if (blitter)
			b.dest_layer = (uint16_t)((b.dest_layer & 0x00ff) | (data << 8));
		else
			b.dest_layer = (uint16_t)((b.dest_layer & 0xff00) | data);
		break;
	case 0x02: b.blit_y = data | hi_bits; break;
	case 0x03: b.blit_flip = data; break;
	case 0x04: b.blit_pen = data; break;
	case 0x05: b.blit_pen_mask = data; break;
	case 0x06: b.blit_pen_mode = data; break;
	case 0x0a: b.rect_width = data | hi_bits; break;
	case 0x0b: b.rect_height = data | hi_bits; break;
	case 0x0c: b.line_length = data | hi_bits; break;
	case 0x0d: b.blit_address = (b.blit_address & 0xffff00) | data; break;
	case 0x0e: b.blit_address = (b.blit_address & 0xff00ff) | ((uint32_t)data << 8); break;
	case 0x0f: b.blit_address = (b.blit_address & 0x00ffff) | ((uint32_t)data << 16); break;
	case 0x14: b.blit_x = data | hi_bits; break;
	case 0x16: b.clip_x = data | hi_bits; break;
	case 0x17: b.clip_y = data | hi_bits; break;
	case 0x18: case 0x19: case 0x1a: case 0x1b: case 0x1c: case 0x1d: case 0x1e: case 0x1f:
		b.scroll[blitter * 8 + (b.blit_regs[blitter] & 7)] = data | hi_bits;
		break;
	case 0x20: b.clip_ctrl = data; break;
	case 0x24:
		if (!funky) {
			switch (data) {
			case 0x04: blit_fill_xy(0, 0); break;
			case 0x14: blit_fill_xy(b.blit_x, b.blit_y); break;
			case 0x10: b.blit_address = blit_draw(b.blit_address, b.blit_x); break;
			case 0x13: blit_horiz_line(); break;
			case 0x1b: blit_vert_line(); break;
			case 0x1c: blit_rect_xywh(); break;
			case 0x8c: blit_rect_yh(); break;
			}
		} else {
			switch (data) {
			case 0x84: case 0x04: blit_fill_xy(0, 0); break;
			case 0x00: b.blit_address = blit_draw(b.blit_address, b.blit_x); break;
			case 0x0b: case 0x03: blit_horiz_line(); break;
			case 0x0c: blit_rect_xywh(); break;
			case 0x8c: blit_rect_yh(); break;
			}
		}
		blitter_irq(0);
		blitter_irq(1);
		break;
	}
}

static uint8_t gfxrom_r(void)
{
	uint32_t address = b.blit_address;
	if (address >= s_gfx_size)
		address %= s_gfx_size;
	b.blit_address = (b.blit_address + 1) & 0xffffff;
	return s_gfx[address];
}

static inline uint32_t pal5(int v) { return (uint32_t)((v << 3) | (v >> 2)); }

static void palette_w(int offset, uint8_t data)
{
	offset &= 0x1ff;
	b.palram[offset] = data;
	const int indx = ((offset & 0x1e0) >> 1) | (offset & 0x00f);
	const int d1 = b.palram[offset & ~0x10], d2 = b.palram[offset | 0x10];
	const int r = d1 & 0x1f, g = d2 & 0x1f, bl = ((d1 & 0xe0) >> 5) | ((d2 & 0xc0) >> 3);
	b.pens[indx] = pal5(r) << 16 | pal5(g) << 8 | pal5(bl);
}

// the layer registers of the video chip (MAME ddenlovr_palette_base_w ... layer_enable_w), reg 0..0x16, group 0 / 1
static void layer_reg_w(int group, int reg, uint8_t data)
{
	const int base = group * 4;
	if (reg < 4) b.palette_base[base + reg] = data;
	else if (reg < 8) b.palette_mask[base + reg - 4] = data;
	else if (reg < 12) b.trans_pen[base + reg - 8] = data;
	else if (reg < 16) b.trans_mask[base + reg - 12] = data;
	else if (reg == 0x14) { if (group) b.bgcolor2 = data; else b.bgcolor = data; }
	else if (reg == 0x15) { if (group) b.priority2 = data; else b.priority = data; }
	else if (reg == 0x16) { if (group) b.layer_enable2 = data; else b.layer_enable = data; }
}

// =====================================================================================================================
// mixer (at vblank, into the snapshot)
// =====================================================================================================================
static const uint8_t k_order[24][4] = {
	{ 3,2,1,0 }, { 2,3,1,0 }, { 3,1,2,0 }, { 1,3,2,0 }, { 2,1,3,0 }, { 1,2,3,0 },
	{ 3,2,0,1 }, { 2,3,0,1 }, { 3,0,2,1 }, { 0,3,2,1 }, { 2,0,3,1 }, { 0,2,3,1 },
	{ 3,1,0,2 }, { 1,3,0,2 }, { 3,0,1,2 }, { 0,3,1,2 }, { 1,0,3,2 }, { 0,1,3,2 },
	{ 2,1,0,3 }, { 1,2,0,3 }, { 2,0,1,3 }, { 0,2,1,3 }, { 1,0,2,3 }, { 0,1,2,3 }
};

// a layer's visible pixels into the snapshot (MAME's copylayer reads the same pixels at the same scroll)
static void snap_layer(int layer)
{
	if (!((((b.layer_enable2 << 4) | b.layer_enable) >> layer) & 1))
		return;
	const int k = s_snap->n++;
	const int scrollx = b.scroll[layer / 4 * 8 + (layer % 4) + 0];
	const int scrolly = b.scroll[layer / 4 * 8 + (layer % 4) + 4];
	s_snap->order[k] = layer;
	s_snap->penmask[k] = b.palette_mask[layer];
	s_snap->palbase[k] = b.palette_base[layer] & ~b.palette_mask[layer];
	s_snap->transmask[k] = b.trans_mask[layer];
	s_snap->transpen[k] = b.trans_pen[layer] & b.trans_mask[layer];
	s_snap->sx[k] = scrollx & 0x1ff;
	s_snap->sy[k] = scrolly;
	uint8_t *dirty = s_dirty[layer];
	for (int y = 0; y < 512; y++)
		if (dirty[y]) {
			memcpy(s_copy[layer] + y * 512, s_pix[layer] + y * 512, 512);
			dirty[y] = 0;
		}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	s_snap->n = 0;
	s_snap->bg = (uint16_t)(b.bgcolor & (PAL_N - 1));
	int pri = b.priority >= 24 ? 0 : b.priority;
	for (int i = 0; i < 4; i++)
		snap_layer(k_order[pri][i]);
	if (s_layers > 4) {
		pri = b.priority2 >= 24 ? 0 : b.priority2;
		for (int i = 0; i < 4; i++)
			snap_layer(k_order[pri][i] + 4);
	}
	memcpy(s_snap->pens, b.pens, sizeof(b.pens));
	rbx_video_frame_done();
}

// the layers mixed over the background pen into the output (the pens: the palette), a band of rows at a time: the
// render thread's, and the helpers' (dd_render_help) at the same time
#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	for (int y = y0; y < y1; y++) {
		uint16_t *d = (uint16_t *)(rbx_video.bitmap + (size_t)y * (size_t)rbx_video.pitch);
		for (int x = 0; x < VIS_W; x++)
			d[x] = s_snap->bg;
		for (int k = 0; k < s_snap->n; k++) {
			const uint8_t *row = s_copy[s_snap->order[k]] + 512 * ((y + VIS_Y0 + s_snap->sy[k]) & 0x1ff);
			const int penmask = s_snap->penmask[k], palbase = s_snap->palbase[k];
			const int transmask = s_snap->transmask[k], transpen = s_snap->transpen[k];
			const int x0 = s_snap->sx[k], n0 = 512 - x0 < VIS_W ? 512 - x0 : VIS_W;   // (the columns before the wrap)
			for (int part = 0; part < 2; part++) {   // (the columns before the wrap, then after it)
				const uint8_t *src = part ? row : row + x0;
				uint16_t *dd = part ? d + n0 : d;
				const int len = part ? VIS_W - n0 : n0;
				int x = 0;
#ifdef DD_NEON   // (8 pixels at a time: the same pens as the loop below)
				const uint16x8_t vtm = vdupq_n_u16((uint16_t)transmask), vtp = vdupq_n_u16((uint16_t)transpen);
				const uint16x8_t vpm = vdupq_n_u16((uint16_t)penmask), vpb = vdupq_n_u16((uint16_t)palbase);
				const uint16x8_t vpn = vdupq_n_u16(PAL_N - 1);
				for (; x + 8 <= len; x += 8) {
					const uint16x8_t p = vmovl_u8(vld1_u8(src + x));
					const uint16x8_t keep = vceqq_u16(vandq_u16(p, vtm), vtp);   // (transparent: the pixel kept)
					const uint16x8_t v = vandq_u16(vaddq_u16(vpb, vandq_u16(p, vpm)), vpn);
					vst1q_u16(dd + x, vbslq_u16(keep, vld1q_u16(dd + x), v));
				}
#endif
				for (; x < len; x++) {
					const int pen = src[x];
					if ((pen & transmask) != transpen)
						dd[x] = (uint16_t)((palbase + (pen & penmask)) & (PAL_N - 1));
				}
			}
		}
	}
}

static void dd_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= BANDS)
			break;
		run_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int dd_render_help(int helper)
{
	const int one = helper & 0x100;
	helper &= 0xff;
	if (helper < 1 || helper > 2 || !__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		for (;;) {
			const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
			if (bnd >= BANDS)
				break;
			run_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

// =====================================================================================================================
// sound helpers
// =====================================================================================================================
static void oki_set_bank(int bank)
{
	b.okibank = (uint8_t)bank;
	s_oki.bank = (uint32_t)(s_oki_banks ? (uint32_t)bank % s_oki_banks : 0) * 0x40000;
}

// =====================================================================================================================
// 68000 boards
// =====================================================================================================================
static void latch259_w(int bit, int state)
{
	const uint8_t old = b.latch259;
	b.latch259 = (uint8_t)((b.latch259 & ~(1 << bit)) | ((state & 1) << bit));
	if (old == b.latch259)
		return;
	int irq_bit = 1;
	if (s_m == M_DDENLOVJ || s_m == M_NETTOQC || s_m == M_QUIZ365)
		irq_bit = 5;
	if (bit == irq_bit) {   // ddenlovr_blitter_irq_ack_w
		if (state & 1)
			b.irq_enable = 1;
		else {
			b.irq_enable = 0;
			b.irq_flag = 0;
		}
	}
	if (s_m == M_QUIZ365) {
		if (bit == 1)
			oki_set_bank((b.okibank & 2) | (state & 1));
		else if (bit == 6)
			oki_set_bank((b.okibank & 1) | ((state & 1) << 1));
	}
	if (s_m == M_AKAMARU) {
		if (bit == 2)
			b.dsw_sel = (uint8_t)((b.dsw_sel & 1) | ((state & 1) << 1));
		else if (bit == 3)
			b.dsw_sel = (uint8_t)((b.dsw_sel & 2) | (state & 1));
	}
}

static uint32_t port_val(int port) { return port >= 0 ? rbx_port_read(port) : 0xff; }

static void update_custom(void)
{
	if (s_port_sys < 0)
		return;
	switch (s_m) {
	case M_DDENLOVR: case M_DDENLOVRK: case M_ULTRCHMP: case M_QUIZ365:
		rbx_port_custom(s_port_sys, 0x40, b.irq_flag ? 0x40 : 0);
		break;
	case M_DDENLOVJ: case M_NETTOQC:
		rbx_port_custom(s_port_sys, 0x60, b.irq_flag ? 0x60 : 0);
		break;
	}
}

static uint8_t quiz365_input_r(void *u)
{
	(void)u;
	if (!(b.dsw_sel & 1)) return (uint8_t)port_val(s_port_dsw[0]);
	if (!(b.dsw_sel & 2)) return (uint8_t)port_val(s_port_dsw[1]);
	if (!(b.dsw_sel & 4)) return (uint8_t)port_val(s_port_dsw[2]);
	return 0xff;
}
static void quiz365_select_w(void *u, uint8_t v) { (void)u; b.dsw_sel = v; }

// the base of the video chip's registers, the palette RAM
static uint32_t vid_base(void)
{
	switch (s_m) {
	case M_QUIZ365: return 0x300200;
	case M_DDENLOVJ: case M_NETTOQC: return 0x300000;
	default: return 0xe00000;
	}
}
static uint32_t pal_base(void)
{
	switch (s_m) {
	case M_QUIZ365: case M_DDENLOVJ: case M_NETTOQC: return 0x200000;
	default: return 0xd00000;
	}
}

// 16-bit reads (a even); -1 = not a word register
static int io_r16(uint32_t a)
{
	switch (s_m) {
	case M_DDENLOVRK:
		if (a == 0x100000) return b.protection1[0] == 0x007e ? 0x00aa : b.protection1[0];
		if (a == 0x200000) return b.protection1[0] == 0 ? b.protection2 : 0x80;
		break;
	case M_ULTRCHMP:
		if (a == 0x224680) return b.protection2 == 5 ? 0x0f : b.protection2 == 0x0a ? 0x07 : b.protection2;
		if (a == 0xd00c02) return (b.protection1[0] & 0xff) == 0x3a ? 0x51 : 0x88;
		break;
	case M_NETTOQC:
		if (a == 0x200c02) return (b.protection1[0] & 0xff) == 0x3a ? 0x51 : 0x88;
		break;
	case M_QUIZ365:
		if (a == 0x200c02) return b.quiz365_prot[0] == 0x3a ? 0x51 : 0x88;
		if (a == 0x300204 || a == 0x300206)
			switch (b.input_sel) {
			case 0x10: return (int)port_val(s_port_p1);
			case 0x11: return (int)port_val(s_port_p2);
			case 0x12: update_custom(); return (int)port_val(s_port_sys);
			default: return 0xff;
			}
		break;
	case M_AKAMARU:
		if (a == 0x624680) return (b.prot_16 & 0x0008) ? 1 : 0;
		if (a == 0xe00106) return 0x55;
		if (a == 0xe0010c) return 0xffff;
		if (a == 0xe00200) {
			int dsw = 0;
			if (b.dsw_sel & 1) dsw |= (int)port_val(s_port_dsw[0]);
			if (b.dsw_sel & 2) dsw |= (int)port_val(s_port_dsw[1]);
			return dsw;
		}
		if (a == 0xe00204) return b.irq_flag << 6;
		break;
	}
	if (s_m == M_DDENLOVJ || s_m == M_NETTOQC) {
		switch (a) {
		case 0x300180: return (int)port_val(s_port_p1);
		case 0x300182: return (int)port_val(s_port_p2);
		case 0x300184: update_custom(); return (int)port_val(s_port_sys);
		case 0x300186:
			if (s_m == M_DDENLOVJ) {
				int dsw = 0;
				if (~b.dsw_sel & 1) dsw |= (int)port_val(s_port_dsw[0]);
				if (~b.dsw_sel & 2) dsw |= (int)port_val(s_port_dsw[1]);
				if (~b.dsw_sel & 4) dsw |= (int)port_val(s_port_dsw[2]);
				return dsw;
			}
			if (!(b.dsw_sel & 1)) return (int)port_val(s_port_dsw[0]);
			if (!(b.dsw_sel & 2)) return (int)port_val(s_port_dsw[1]);
			if (!(b.dsw_sel & 4)) return (int)port_val(s_port_dsw[2]);
			return 0xffff;
		}
	} else if (s_m != M_QUIZ365) {
		switch (a) {
		case 0xe00100: return (int)port_val(s_port_p1);
		case 0xe00102: return (int)port_val(s_port_p2);
		case 0xe00104: update_custom(); return (int)port_val(s_port_sys);
		case 0xe00200: return (int)port_val(s_port_dsw[0]);
		}
	}
	return -1;
}

// byte reads of the 8-bit devices (odd addresses)
static uint8_t io_r8(uint32_t a)
{
	const uint32_t vb = vid_base();
	if (a == vb + 0x71) return 0x78;
	if (a == vb + 0x87) return gfxrom_r();
	switch (s_m) {
	case M_QUIZ365:
		if (a == 0x3002c1) return oki_read(&s_oki);
		if (a >= 0x300340 && a <= 0x30035f && (a & 1)) return rtc_read((int)(a - 0x300340) >> 1);
		if (a == 0x300385) return ay8910_data_r(&s_ay);
		break;
	case M_DDENLOVJ: case M_NETTOQC:
		if (a == 0x300241) return oki_read(&s_oki);
		if (a >= 0x300100 && a <= 0x30011f && (a & 1)) return rtc_read((int)(a - 0x300100) >> 1);
		break;
	default:
		if (a == 0xe00701) return oki_read(&s_oki);
		if (a >= 0xe00500 && a <= 0xe0051f && (a & 1)) return rtc_read((int)(a - 0xe00500) >> 1);
		if (a == 0xe00605) return ay8910_data_r(&s_ay);
		break;
	}
	return 0;
}

static uint16_t r16(uint32_t a)
{
	a &= 0xfffffe;
	const int w = io_r16(a);
	if (w >= 0)
		return (uint16_t)w;
	return (uint16_t)(io_r8(a) << 8 | io_r8(a | 1));
}
static uint8_t r8(uint32_t a)
{
	a &= 0xffffff;
	const int w = io_r16(a & ~1u);
	if (w >= 0)
		return (a & 1) ? (uint8_t)w : (uint8_t)(w >> 8);
	return io_r8(a);
}

// 16-bit writes; 1 = handled (a word register)
static int io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	switch (s_m) {
	case M_DDENLOVRK:
		if (a == 0x100000) { b.protection1[0] = (uint16_t)((b.protection1[0] & ~mask) | (data & mask)); return 1; }
		if (a == 0x200000) {
			b.protection2 = (uint16_t)((b.protection2 & ~mask) | (data & mask));
			oki_set_bank(b.protection2 & 7);
			return 1;
		}
		break;
	case M_ULTRCHMP:
		if (a == 0x224680) { b.protection2 = (uint16_t)((b.protection2 & ~mask) | (data & mask)); return 1; }
		if (a == 0x313570) { oki_set_bank(data & 0xf); return 1; }
		if (a == 0xd00e0a || a == 0xd00e0c) {
			uint16_t *p = &b.protection1[(a - 0xd00e0a) >> 1];
			*p = (uint16_t)((*p & ~mask) | (data & mask));
			return 1;
		}
		break;
	case M_NETTOQC:
		if (a == 0x200e0a || a == 0x200e0c) {
			uint16_t *p = &b.protection1[(a - 0x200e0a) >> 1];
			*p = (uint16_t)((*p & ~mask) | (data & mask));
			return 1;
		}
		break;
	case M_QUIZ365:
		if (a == 0x200e0a || a == 0x200e0c) {
			uint16_t *p = &b.quiz365_prot[(a - 0x200e0a) >> 1];
			*p = (uint16_t)((*p & ~mask) | (data & mask));
			return 1;
		}
		break;
	case M_AKAMARU:
		if (a == 0x213570) {
			b.prot_16 = (uint16_t)((b.prot_16 & ~mask) | (data & mask));
			oki_set_bank((((b.prot_16 >> 4) & 0x0f) % 10) * 10 + ((b.prot_16 & 0x0f) % 10));
			return 1;
		}
		break;
	}
	return 0;
}

static void io_w8(uint32_t a, uint8_t v)
{
	if (!(a & 1))
		return;   // (the 8-bit devices are on the low byte)
	const uint32_t pb = pal_base();
	if (a >= pb && a < pb + 0x400) {
		palette_w((int)(a - pb) >> 1, v);
		return;
	}
	const uint32_t vb = vid_base();
	if (a >= vb + 0x40 && a < vb + 0x60) {
		layer_reg_w(0, (int)(a - vb - 0x40) >> 1, v);
		return;
	}
	if (a == vb + 0x69) { b.bgcolor = v; return; }
	if (a == vb + 0x6b) { b.priority = v; return; }
	if (a == vb + 0x6d) {
		if (s_m == M_AKAMARU)
			b.bgcolor = v;
		else
			b.layer_enable = v;
		return;
	}
	if (a >= vb + 0x80 && a <= vb + 0x83) {
		blitter_w(0, (int)(a - vb - 0x80) >> 1, v, 0);
		return;
	}
	switch (s_m) {
	case M_QUIZ365:
		if (a == 0x300201) { b.input_sel = v; return; }
		if (a == 0x3002c1) { oki_write(&s_oki, v); return; }
		if (a >= 0x300300 && a <= 0x300303) { rbx_ym_write(0, (a - 0x300300) >> 1, v); return; }
		if (a >= 0x300340 && a <= 0x30035f) { rtc_write((int)(a - 0x300340) >> 1, v); return; }
		if (a >= 0x300380 && a <= 0x300383) { ay8910_write(&s_ay, (int)(a - 0x300380) >> 1, v); return; }
		if (a >= 0x3003c0 && a <= 0x3003cf) { latch259_w((int)(a - 0x3003c0) >> 1, v); return; }
		return;
	case M_DDENLOVJ: case M_NETTOQC:
		if (a >= 0x3000c0 && a <= 0x3000c3) { rbx_ym_write(0, (a - 0x3000c0) >> 1, v); return; }
		if (a >= 0x300100 && a <= 0x30011f) { rtc_write((int)(a - 0x300100) >> 1, v); return; }
		if (a >= 0x300140 && a <= 0x300143) { ay8910_write(&s_ay, (int)(a - 0x300140) >> 1, v); return; }
		if (a == 0x30018b) { b.dsw_sel = v; return; }
		if (a == 0x30018d) { oki_set_bank(s_m == M_NETTOQC ? (v & 3) : (v & 7)); return; }
		if (a >= 0x3001c0 && a <= 0x3001cf) { latch259_w((int)(a - 0x3001c0) >> 1, v); return; }
		if (a == 0x300241) { oki_write(&s_oki, v); return; }
		return;
	default:
		if (a == 0x300001 && s_m == M_DDENLOVR) { oki_set_bank(v & 7); return; }
		if (a >= 0xe00300 && a <= 0xe0030f) { latch259_w((int)(a - 0xe00300) >> 1, v); return; }
		if (a >= 0xe00400 && a <= 0xe00403) { rbx_ym_write(0, (a - 0xe00400) >> 1, v); return; }
		if (a >= 0xe00500 && a <= 0xe0051f) { rtc_write((int)(a - 0xe00500) >> 1, v); return; }
		if (a >= 0xe00600 && a <= 0xe00603) { ay8910_write(&s_ay, (int)(a - 0xe00600) >> 1, v); return; }
		if (a == 0xe00701) { oki_write(&s_oki, v); return; }
		return;
	}
}

static void w16(uint32_t a, uint16_t v)
{
	a &= 0xfffffe;
	if (io_w16(a, v, 0xffff))
		return;
	io_w8(a | 1, (uint8_t)v);
}
static void w8(uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	if (io_w16(a & ~1u, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00))
		return;
	io_w8(a, v);
}

static void map68k(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	uint32_t top = s_m == M_AKAMARU ? 0x200000 : (s_m == M_QUIZ365 || s_m == M_NETTOQC || s_m == M_ULTRCHMP) ? 0x180000
	                                                                                                     : 0x080000;
	if (top > s_rom_size)
		top = s_rom_size;
	m68k_bus_map(0x000000, top - 1, s_rom, top, 1, 0);
	m68k_bus_map(0xff0000, 0xffffff, b.ram, sizeof(b.ram), 1, 1);
}

static void blitter_irq(int state)
{
	if (IS_68K(s_m)) {
		if (state && b.irq_enable) {
			b.irq_flag = 1;
			m68k_bus_hold_irq(1);
		}
		return;
	}
	if (IS_TMPZ(s_m)) {
		if (s_m == M_FUNKYFIG)
			return;   // (MAME: not connected)
		dd_ctc_trg(0, state);
		dd_ctc_trg(1, state);
		return;
	}
	if (state)   // Monkey Mole Panic: RST 18
		mm_irq(0xdf);
}

// =====================================================================================================================
// Z80 boards
// =====================================================================================================================
static int64_t main_now(void) { return b.cyc_base + (int64_t)s_main.cyc; }

static void ctc_sync(void)
{
	const int64_t now = main_now();
	if (now > b.ctc_time) {
		z80ctc_advance(&s_ctc, (int32_t)(now - b.ctc_time));
		b.ctc_time = now;
	}
}

static const uint8_t k_prio[6][3] = { { 0, 1, 2 }, { 1, 0, 2 }, { 0, 2, 1 }, { 2, 1, 0 }, { 2, 0, 1 }, { 1, 2, 0 } };

static int dev_state(int d)
{
	if (d == 0) return z80ctc_irq_state(&s_ctc);
	if (d == 2) return z80pio_irq_state(&s_pio);
	return 0;   // (SIO)
}

static void daisy_update(void)
{
	int line = 0;
	uint8_t vector = 0xff;
	for (int i = 0; i < 3; i++) {
		const int d = k_prio[b.irq_prio][i], st = dev_state(d);
		if (st & 1) {
			line = 1;
			vector = d == 0 ? z80ctc_irq_vector(&s_ctc) : z80pio_irq_vector(&s_pio);
			break;
		}
		if (st & 2)
			break;
	}
	b.irq_line = (uint8_t)line;
	s_live_line = line;
	// (z80_run's HOLD clears its line when the instruction leaves no request pending: a change made by the instruction
	// itself is the request's own state)
	s_main.int_pending = line != 0;
	s_main.int_data = vector;
}

// Monkey Mole Panic: an IM 0 request (HOLD_LINE with that vector)
static void mm_irq(uint8_t vector)
{
	b.main_line = 1;
	b.main_vector = vector;
	s_live_line = 1;
	s_main.int_pending = 1;
	s_main.int_data = vector;
}

static void daisy_intr(void *u, int state)
{
	(void)u;
	(void)state;
	daisy_update();
}

// the interrupt taken by the CPU (z80_run's HOLD cleared its line): the daisy chain's acknowledge
static void check_ack(void)
{
	if (b.irq_line && !s_live_line) {
		for (int i = 0; i < 3; i++) {
			const int d = k_prio[b.irq_prio][i];
			if (dev_state(d) & 1) {
				if (d == 0)
					z80ctc_irq_ack(&s_ctc);
				else if (d == 2)
					z80pio_irq_ack(&s_pio);
				break;
			}
		}
		daisy_update();
	}
}

static void main_reti(z80 *z)
{
	if (z != &s_main)
		return;
	check_ack();
	ctc_sync();
	for (int i = 0; i < 3; i++) {
		const int d = k_prio[b.irq_prio][i];
		if (dev_state(d) & 2) {
			if (d == 0)
				z80ctc_irq_reti(&s_ctc);
			else if (d == 2)
				z80pio_irq_reti(&s_pio);
			break;
		}
	}
	daisy_update();
	z80_break = 1;
}

static void dd_ctc_trg(int ch, int state)
{
	ctc_sync();
	z80ctc_trg(&s_ctc, ch, state);
}

static void rtc_out(int state)
{
	switch (s_m) {
	case M_QUIZCHQ: case M_RONGRONG: dd_ctc_trg(2, !state); break;
	case M_FUNKYFIG: dd_ctc_trg(1, !state); break;
	case M_MMPANIC:
		if (state)
			mm_irq(0xdf);
		break;
	}
}

static void set_banks(void)
{
	const uint32_t bank1_base = 0x10000;
	const int n1 = s_m == M_RONGRONG || s_m == M_QUIZCHQ ? 0x20 : s_m == M_FUNKYFIG ? 0x10 : 8;   // (hparadis: 8)
	const uint32_t off = bank1_base + (uint32_t)(b.bank1 % n1) * 0x8000;
	for (int p = 0x80; p < 0x100; p++) {
		const uint32_t o = off + (uint32_t)(p - 0x80) * 0x100;
		s_zmap[p] = o + 0x100 <= s_rom_size ? s_rom + o : NULL;
	}
	for (int p = 0x60; p < 0x70; p++)
		s_zmap[p] = b.zram + (p - 0x60) * 0x100;
	if (s_m == M_MMPANIC)
		for (int p = 0x70; p < 0x80; p++)
			s_zmap[p] = b.zram + (p - 0x60) * 0x100;
	else
		for (int p = 0x70; p < 0x80; p++)
			s_zmap[p] = b.bankram + (b.bank2 & 7) * 0x1000 + (p - 0x70) * 0x100;
	if (s_m == M_RONGRONG)
		s_zmap[0x60] = NULL;   // (init_rongrong: 0x60d4 reads 0)
	if (s_m == M_MMPANIC)
		s_zmap[0x00] = NULL;   // (0x0051 reads 1)
}

static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000) {
		if (s_m == M_MMPANIC && a == 0x0051)
			return 0x01;
		return a < s_rom_size ? s_rom[a] : 0xff;
	}
	if (a < 0x7000) {
		if (s_m == M_RONGRONG && a == 0x60d4)
			return 0;
		return b.zram[a - 0x6000];
	}
	const uint8_t *p = s_zmap[a >> 8];
	return p ? p[a & 0xff] : 0xff;
}

static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x6000)
		return;
	if (a < 0x7000) {
		b.zram[a - 0x6000] = v;
		return;
	}
	if (a < 0x8000) {
		if (s_m == M_MMPANIC)
			b.zram[a - 0x6000] = v;
		else
			b.bankram[(b.bank2 & 7) * 0x1000 + (a - 0x7000)] = v;
		return;
	}
	if (s_m == M_RONGRONG) {
		if (a >= 0xf000 && a < 0xf200)
			palette_w(a - 0xf000, v);
	} else if (s_m == M_HPARADIS) {
		if (a >= 0xc000 && a < 0xc200)
			palette_w(a - 0xc000, v);
	} else if (a < 0x8200)
		palette_w(a - 0x8000, v);
}

static uint8_t hparadis_dsw_r(void *u)
{
	(void)u;
	if (!(b.dsw_sel & 0x01)) return (uint8_t)port_val(s_port_dsw[0]);
	if (!(b.dsw_sel & 0x02)) return (uint8_t)port_val(s_port_dsw[1]);
	if (!(b.dsw_sel & 0x04)) return 0xff;
	if (!(b.dsw_sel & 0x08)) return 0xff;
	if (!(b.dsw_sel & 0x10)) return (uint8_t)port_val(s_port_dsw[2]);
	return 0xff;
}
static void hparadis_select_w(void *u, uint8_t v)
{
	(void)u;
	b.dsw_sel = v;
	b.keyb = 0;
	b.bank1 = v & 0x07;
	b.bank2 = (uint8_t)((v & 0xe0) >> 5);
	set_banks();
}
static uint8_t hparadis_input_r(void)
{
	switch (b.input_sel) {
	case 0x00: return (uint8_t)port_val(s_port_p1);
	case 0x01: return (uint8_t)port_val(s_port_p2);
	case 0x02: return (uint8_t)port_val(s_port_sys);
	case 0x0d: return 0x00;
	case 0x80: case 0x81: {   // the hanafuda keys (KEY0-4 / KEY5-9, one a read)
		const int k = b.keyb++;
		return k < 5 ? (uint8_t)port_val(s_port_key[(b.input_sel & 1) * 5 + k]) : 0xff;
	}
	}
	return 0xff;
}

static uint8_t rongrong_input_r(void *u)
{
	(void)u;
	if (!(b.dsw_sel & 0x01)) return (uint8_t)port_val(s_port_dsw[0]);
	if (!(b.dsw_sel & 0x02)) return (uint8_t)port_val(s_port_dsw[1]);
	if (!(b.dsw_sel & 0x04)) return 0xff;
	if (!(b.dsw_sel & 0x08)) return 0xff;
	if (!(b.dsw_sel & 0x10)) return (uint8_t)port_val(s_port_dsw[2]);
	return 0xff;
}
static void rongrong_select_w(void *u, uint8_t v)
{
	(void)u;
	b.bank1 = v & 0x1f;
	b.dsw_sel = v;
	b.bank2 = (uint8_t)((v & 0xe0) >> 5);
	set_banks();
}
static uint8_t funkyfig_dsw_r(void *u)
{
	(void)u;
	if (!(b.dsw_sel & 0x01)) return (uint8_t)port_val(s_port_dsw[0]);
	if (!(b.dsw_sel & 0x02)) return (uint8_t)port_val(s_port_dsw[1]);
	if (!(b.dsw_sel & 0x04)) return (uint8_t)port_val(s_port_dsw[2]);
	return 0xff;
}
static void funkyfig_rombank_w(void *u, uint8_t v)
{
	(void)u;
	b.dsw_sel = v;
	b.bank1 = v & 0x0f;
	b.bank2 = (uint8_t)((v & 0xe0) >> 5);
	set_banks();
}

static uint8_t rongrong_input2_r(void)
{
	switch (b.input_sel) {
	case 0x00: return (uint8_t)port_val(s_port_p1);
	case 0x01: return (uint8_t)port_val(s_port_p2);
	case 0x02: return (uint8_t)port_val(s_port_sys);
	}
	return 0xff;
}

static void soundlatch_w(uint8_t v)
{
	b.soundlatch = v;
	if (!b.soundlatch_pending) {
		b.soundlatch_pending = 1;
		z80_gen_nmi(&s_snd);
	}
}

// the TMPZ84C015's own ports; 1 = handled
static int tmpz_in(uint8_t port, uint8_t *v)
{
	if (port >= 0x10 && port <= 0x13) {
		check_ack();
		ctc_sync();
		*v = z80ctc_read(&s_ctc, port & 3);
		return 1;
	}
	if (port >= 0x18 && port <= 0x1b) {
		*v = 0;
		return 1;
	}
	if (port >= 0x1c && port <= 0x1f) {
		check_ack();
		const int o = port & 3;
		*v = z80pio_read(&s_pio, ((o & 1) << 1) | (o >> 1));
		daisy_update();
		return 1;
	}
	if (port == 0xf0) {
		*v = b.wdtmr;
		return 1;
	}
	return 0;
}
static int tmpz_out(uint8_t port, uint8_t v)
{
	if (port >= 0x10 && port <= 0x13) {
		check_ack();
		ctc_sync();
		z80ctc_write(&s_ctc, port & 3, v);
		daisy_update();
		return 1;
	}
	if (port >= 0x18 && port <= 0x1b)
		return 1;
	if (port >= 0x1c && port <= 0x1f) {
		check_ack();
		const int o = port & 3;
		z80pio_write(&s_pio, ((o & 1) << 1) | (o >> 1), v);
		daisy_update();
		return 1;
	}
	if (port == 0xf0) {
		b.wdtmr = v;
		return 1;
	}
	if (port == 0xf1)
		return 1;
	if (port == 0xf4) {
		check_ack();
		v &= 7;
		if (v >= 6)
			v &= 3;
		b.irq_prio = v;
		daisy_update();
		return 1;
	}
	return 0;
}

static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	uint8_t v = 0;
	if (IS_TMPZ(s_m) && tmpz_in(port, &v))
		return v;
	switch (s_m) {
	case M_QUIZCHQ:
		if (port == 0x03) return gfxrom_r();
		if (port == 0x22 || port == 0x23) return rongrong_input2_r();
		if (port == 0x40) return oki_read(&s_oki);
		if (port == 0x98) return 0x78;
		if (port >= 0xa0 && port <= 0xaf) return rtc_read(port & 15);
		break;
	case M_RONGRONG:
		if (port == 0x03) return gfxrom_r();
		if (port >= 0x20 && port <= 0x2f) return rtc_read(port & 15);
		if (port == 0x40) return oki_read(&s_oki);
		if (port == 0x98) return 0x78;
		if (port == 0xa2 || port == 0xa3) return rongrong_input2_r();
		break;
	case M_HPARADIS:
		if (port == 0x03) return gfxrom_r();
		if (port == 0x40) return oki_read(&s_oki);
		if (port == 0x98) return 0x78;
		if (port == 0xa2 || port == 0xa3) return hparadis_input_r();
		break;
	case M_FUNKYFIG:
		if (port == 0x00) return oki_read(&s_oki);
		if (port == 0x04) return 0x00;
		if (port == 0x23) return gfxrom_r();
		if (port >= 0x40 && port <= 0x4f) return rtc_read(port & 15);
		if (port == 0x78) return 0x78;
		if (port == 0x82) {
			if (b.input_sel == 0x22) return (uint8_t)port_val(s_port_in[2]);
			if (b.input_sel == 0x23) return b.funkyfig_lockout;
			return 0xff;
		}
		if (port == 0x83) {
			if (b.input_sel == 0x20) return (uint8_t)port_val(s_port_in[0]);
			if (b.input_sel == 0x21) return (uint8_t)port_val(s_port_in[1]);
			return 0xff;
		}
		break;
	case M_MMPANIC:
		if (port <= 0x0f) return rtc_read(port & 15);
		if (port == 0x38 || port == 0x58) return 0x78;
		if (port == 0x63) return gfxrom_r();
		if (port == 0x6a) return (uint8_t)port_val(s_port_in[0]);
		if (port == 0x6b) return (uint8_t)port_val(s_port_in[1]);
		if (port == 0x6c || port == 0x6d) return 0xff;
		if (port == 0x7c) return oki_read(&s_oki);
		if (port == 0x94) return (uint8_t)port_val(s_port_dsw[0]);
		if (port == 0x98) return (uint8_t)port_val(s_port_dsw[1]);
		if (port == 0x9c) return (uint8_t)port_val(s_port_dsw[2]);
		break;
	}
	return 0;
}

static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (IS_TMPZ(s_m) && tmpz_out(port, v))
		return;
	switch (s_m) {
	case M_QUIZCHQ: case M_RONGRONG: case M_HPARADIS:
		if (port <= 0x01) { blitter_w(0, port, v, 0); return; }
		if (port == 0x40) { oki_write(&s_oki, v); return; }
		if (port == 0x60 || port == 0x61) { rbx_ym_write(0, port & 1, v); return; }
		if (port >= 0x80 && port <= 0x96) { layer_reg_w(0, port - 0x80, v); return; }
		if (s_m == M_QUIZCHQ) {
			if (port == 0x20) { b.input_sel = v; return; }
			if (port >= 0xa0 && port <= 0xaf) { rtc_write(port & 15, v); return; }
			if (port == 0xc0) { oki_set_bank(v & 1); return; }
		} else if (s_m == M_HPARADIS) {
			if (port == 0xa0) { b.input_sel = v; b.keyb = 0; return; }
		} else {
			if (port >= 0x20 && port <= 0x2f) { rtc_write(port & 15, v); return; }
			if (port == 0xa0) { b.input_sel = v; return; }
		}
		return;
	case M_FUNKYFIG:
		if (port == 0x00) { oki_write(&s_oki, v); return; }
		if (port == 0x02) { soundlatch_w(v); return; }
		if (port == 0x20 || port == 0x21) { blitter_w(0, port & 1, v, 1); return; }
		if (port >= 0x40 && port <= 0x4f) { rtc_write(port & 15, v); return; }
		if (port >= 0x60 && port <= 0x76) { layer_reg_w(0, port - 0x60, v); return; }
		if (port == 0x80) { b.input_sel = v; return; }
		if (port == 0x81) {
			if (b.input_sel == 0x2c)
				b.funkyfig_lockout = v;
			return;
		}
		return;
	case M_MMPANIC:
		if (port <= 0x0f) { rtc_write(port & 15, v); return; }
		if (port >= 0x20 && port <= 0x36) { layer_reg_w(0, port - 0x20, v); return; }
		if (port >= 0x40 && port <= 0x56) { layer_reg_w(1, port - 0x40, v); return; }
		if (port == 0x60 || port == 0x61) { blitter_w(0, port & 1, v, 0); return; }
		if (port == 0x64 || port == 0x65) { blitter_w(1, port & 1, v, 0); return; }
		if (port == 0x68) { b.dsw_sel = v; return; }
		if (port == 0x74) { b.bank1 = v & 7; set_banks(); return; }
		if (port == 0x7c) { oki_write(&s_oki, v); return; }
		if (port == 0x8c) { soundlatch_w(v); return; }
		return;
	}
}

// ---- the sound Z80 (Monkey Mole Panic, Funky Fighter) ----
static uint8_t s_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x6000 && a < 0x6700)
		return b.sram[a - 0x6000];
	if (a < 0x6000 || a >= 0x8000)
		return a < s_srom_size ? s_srom[a] : 0xff;
	return 0;
}
static void s_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x6000 && a < 0x6700)
		b.sram[a - 0x6000] = v;
}
static uint8_t s_in(z80 *z, uint8_t port)
{
	(void)z;
	if ((s_m == M_MMPANIC && port == 0x00) || (s_m == M_FUNKYFIG && port == 0x02)) {
		b.soundlatch_pending = 0;
		return b.soundlatch;
	}
	return 0;
}
static void s_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x08: case 0x09: rbx_ym_write(0, port & 1, v); break;
	case 0x0c: ay8910_data_w(&s_ay, v); break;
	case 0x0e: ay8910_address_w(&s_ay, v); break;
	}
}

static void z80_setup(z80 *z, int sound)
{
	if (sound) {
		z->read_byte = s_read;
		z->write_byte = s_write;
		z->port_in = s_in;
		z->port_out = s_out;
		z->read_map = s_smap;
	} else {
		z->read_byte = z_read;
		z->write_byte = z_write;
		z->port_in = z_in;
		z->port_out = z_out;
		z->read_map = s_zmap;
	}
	z->op_rom = NULL;
}

static void run_main(int64_t end)
{
	if (s_main.cyc > 0x40000000ul) {
		s_main.cyc -= 0x40000000ul;
		b.cyc_base += 0x40000000;
	}
	if (!IS_TMPZ(s_m)) {
		s_live_line = b.main_line;
		s_main.int_data = b.main_vector;
		while (main_now() < end) {
			z80_break = 0;
			z80_run(&s_main, (unsigned long)(end - b.cyc_base), &s_live_line, 1);
		}
		z80_break = 0;
		b.main_line = (uint8_t)s_live_line;
		return;
	}
	while (main_now() < end) {
		ctc_sync();
		int64_t stop = end;
		const int32_t nx = z80ctc_next(&s_ctc);
		if (nx != INT32_MAX && main_now() + nx < stop)
			stop = main_now() + nx;
		if (stop <= main_now())
			stop = main_now() + 1;
		daisy_update();
		z80_break = 0;
		z80_run(&s_main, (unsigned long)(stop - b.cyc_base), &s_live_line, 1);
		z80_break = 0;
		check_ack();
	}
	ctc_sync();
}

// =====================================================================================================================
// frame
// =====================================================================================================================
static void vblank(void)
{
	vblank_capture();
	switch (s_m) {
	case M_QUIZCHQ: case M_RONGRONG: case M_HPARADIS:   // PIO strobe A (inverted vblank: 0 then 1 at once)
		check_ack();
		z80pio_strobe(&s_pio, 0, 0);
		z80pio_strobe(&s_pio, 0, 1);
		daisy_update();
		break;
	case M_FUNKYFIG:
		dd_ctc_trg(0, 1);
		dd_ctc_trg(0, 0);
		daisy_update();
		b.snd_line = 1;
		break;
	case M_MMPANIC:
		b.main_line = 1;
		b.main_vector = 0xcf;
		b.snd_line = 1;
		break;
	default:
		m68k_bus_hold_irq(1);
		break;
	}
}

static void audio_line(int *n, uint32_t ym_clock)
{
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, ym_clock, FRAME_MHZ, s_lines);
	int k = rbx_ym_advance(0, clocks, s_mix + *n, s_mix_cap - *n);
	if (k > s_mix_cap - *n)
		k = s_mix_cap - *n;
	const uint32_t rate = rbx_ym_rate(0);
	for (int i = 0; i < k; i++) {   // (the OKI held to the YM2413's samples)
		b.oki_acc += s_oki.rate;
		while (b.oki_acc >= rate) {
			b.oki_acc -= rate;
			b.oki_out = oki_sample(&s_oki);
		}
		s_mix[*n + i] += b.oki_out;
	}
	*n += k;
}

static void dd_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int n = 0, na = 0;
	const uint32_t ay_clock = s_m == M_MMPANIC || s_m == M_FUNKYFIG ? XTAL_14M / 8 : XTAL_28M / 16;
	const uint32_t ym_clock = s_m == M_MMPANIC || s_m == M_FUNKYFIG ? XTAL_14M / 4 : XTAL_28M / 8;
	for (int line = 0; line < s_lines; line++) {
		if (line == VBL_LINE) {
			rbx_prof_set(RBX_PA_DRV + 5);
			vblank();
		}
		const int cyc = rbx_line_cycles(&b.cpu_frac, s_cpu_clock, FRAME_MHZ, s_lines);
		rbx_prof_set(RBX_PA_DRV + 0);
		if (IS_68K(s_m))
			m68k_execute(cyc);
		else
			run_main(main_now() + cyc);
		if (s_m == M_MMPANIC || s_m == M_FUNKYFIG) {
			rbx_prof_set(RBX_PA_DRV + 1);
			const int sc = rbx_line_cycles(&b.snd_frac, XTAL_14M / 4, FRAME_MHZ, s_lines);
			int line_s = b.snd_line;
			s_snd.int_data = 0xff;
			z80_run(&s_snd, s_snd.cyc + (unsigned long)sc, &line_s, 1);
			b.snd_line = (uint8_t)line_s;
			if (s_snd.cyc > 0x40000000ul)
				s_snd.cyc -= 0x40000000ul;
		}
		rbx_prof_set(RBX_PA_DRV + 2);
		rtc_advance((uint32_t)rbx_line_cycles(&b.rtc_frac, 32768, FRAME_MHZ, s_lines));
		audio_line(&n, ym_clock);
		if (s_has_ay) {
			rbx_prof_set(RBX_PA_DRV + 3);
			const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, ay_clock, FRAME_MHZ, s_lines);
			na += ay8910_render(&s_ay, ac, s_ayb + na, s_ay_cap - na);
		}
	}
	rbx_prof_set(RBX_PA_DRIVER);
	rbx_ym_async_take(0, s_mix, n);
	if (s_has_ay && na > 0 && n > 0) {   // (the AY's samples averaged onto the YM2413's)
		for (int i = 0; i < n; i++) {
			int j0 = (int)((int64_t)i * na / n), j1 = (int)((int64_t)(i + 1) * na / n);
			if (j1 <= j0)
				j1 = j0 + 1;
			if (j1 > na)
				j1 = na;
			int32_t s = 0;
			for (int j = j0; j < j1; j++)
				s += s_ayb[j];
			s_mix[i] += s / (j1 - j0);
		}
		memset(s_ayb, 0, sizeof(int32_t) * (size_t)na);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

// =====================================================================================================================
// init / reset / exit
// =====================================================================================================================
static void dd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int l = 0; l < s_layers; l++)
		memset(s_pix[l], 0, 512 * 512);
	memset(s_dirty, 1, sizeof(s_dirty));
	// VIDEO_START
	b.clip_ctrl = 0x0f;
	b.layer_enable = b.layer_enable2 = 0x0f;
	b.blit_pen_mask = 0xff;
	b.clip_width = 0x400;
	b.clip_height = 0x400;
	rtc_reset();
	b.wdtmr = 0xfb;
	if (IS_TMPZ(s_m)) {   // (the "RAM" bank in the ROM region)
		const uint32_t off = s_m == M_FUNKYFIG ? 0x90000 : s_m == M_HPARADIS ? 0x50000 : 0x110000;
		for (uint32_t i = 0; i < 0x8000; i++)
			b.bankram[i] = off + i < s_rom_size ? s_rom[off + i] : 0;
	}
	oki_reset(&s_oki);
	oki_set_bank(0);
	rbx_ym_reset(0);
	if (s_has_ay)
		ay8910_reset(&s_ay);
	if (IS_68K(s_m)) {
		map68k();
		m68k_bus_irq_reset();
		m68k_pulse_reset();
	} else {
		z80_init(&s_main);
		z80_setup(&s_main, 0);
		set_banks();
		s_live_line = 0;
		if (IS_TMPZ(s_m)) {
			memset(&s_ctc, 0, Z80CTC_STATE_OFFSET);
			s_ctc.intr = daisy_intr;
			z80ctc_reset(&s_ctc);
			memset(&s_pio, 0, Z80PIO_STATE_OFFSET);
			s_pio.out_int = daisy_intr;
			if (s_m == M_FUNKYFIG) {
				s_pio.in_p[0] = funkyfig_dsw_r;
				s_pio.out_p[1] = funkyfig_rombank_w;
			} else if (s_m == M_HPARADIS) {
				s_pio.in_p[0] = hparadis_dsw_r;
				s_pio.out_p[1] = hparadis_select_w;
			} else {
				s_pio.in_p[0] = rongrong_input_r;
				s_pio.out_p[1] = rongrong_select_w;
			}
			z80pio_reset(&s_pio);
			set_banks();
			daisy_update();
		}
		if (s_m == M_MMPANIC || s_m == M_FUNKYFIG) {
			z80_init(&s_snd);
			z80_setup(&s_snd, 1);
		}
	}
	// MACHINE_RESET: blitter_irq_handler(1); the RTC's line cleared
	rtc_set_irq(0);
	blitter_irq(1);
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int dd_supported(const char *machine) { return machine_of(machine) >= 0; }

static void dd_exit(void)
{
	rbx_video_wait_idle();
	if (z80_reti_hook == main_reti)
		z80_reti_hook = NULL;
	rbx_ym_exit(0);
	for (int l = 0; l < 8; l++) {
		free(s_pix[l]);
		s_pix[l] = NULL;
		free(s_copy[l]);
		s_copy[l] = NULL;
	}
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_ayb);
	s_ayb = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int dd_init(const rbx_game *g)
{
	s_dd_slowplot = getenv("RBX_DD_SLOWPLOT") != NULL;
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!(s_bp = (struct dd_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_layers = s_m == M_MMPANIC ? 8 : 4;
	s_blit_commands = s_m == M_ULTRCHMP ? k_mjflove_commands : k_ddenlovr_commands;
	s_lines = IS_68K(s_m) ? 256 : 278;
	s_cpu_clock = IS_68K(s_m) ? 12000000 : 8000000;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("blitter", &s_gfx_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	s_srom = NULL;
	s_srom_size = 0;
	if (s_m == M_MMPANIC || s_m == M_FUNKYFIG)
		s_srom = rbx_region("soundcpu", &s_srom_size);
	if (!s_rom || !s_gfx || !s_oki_rom || ((s_m == M_MMPANIC || s_m == M_FUNKYFIG) && !s_srom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		dd_exit();
		return -1;
	}
	if (IS_68K(s_m))
		m68k_bus_swap16(s_rom, s_rom_size);
	s_oki_banks = (s_oki_size + 0x3ffff) / 0x40000;
	for (int l = 0; l < 8; l++)
		s_pix[l] = s_copy[l] = NULL;
	memset(s_dirty, 1, sizeof(s_dirty));
	for (int l = 0; l < s_layers; l++)
		if (!(s_pix[l] = (uint8_t *)calloc(512 * 512, 1)) || !(s_copy[l] = (uint8_t *)calloc(512 * 512, 1))) {
			rbx_fail("%s: out of memory", g->set);
			dd_exit();
			return -1;
		}
	// ports
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw[0] = rbx_port_find("DSW1");
	if (s_port_dsw[0] < 0)
		s_port_dsw[0] = rbx_port_find("DSW");
	s_port_dsw[1] = rbx_port_find("DSW2");
	s_port_dsw[2] = rbx_port_find("DSW3");
	s_port_in[0] = rbx_port_find("IN0");
	s_port_in[1] = rbx_port_find("IN1");
	s_port_in[2] = rbx_port_find("IN2");
	for (int i = 0; i < 10; i++) {
		char name[8] = "KEY0";
		name[3] = (char)('0' + i);
		s_port_key[i] = rbx_port_find(name);
	}
	// sound
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2413;
	const int mm = s_m == M_MMPANIC || s_m == M_FUNKYFIG;
	yc.clock = mm ? XTAL_14M / 4 : XTAL_28M / 8;
	const int ym_gain = QUIZCHQ_SOUND(s_m) ? 384 : 205;   // (1.50 / 0.80)
	yc.gain[0] = yc.gain[1] = ym_gain;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {   // (its samples made on the aux worker)
		rbx_fail("%s: out of memory", g->set);
		dd_exit();
		return -1;
	}
	const int oki_gain = QUIZCHQ_SOUND(s_m) ? 256 : 205;
	oki_init(&s_oki, mm ? XTAL_14M / 14 : XTAL_28M / 28, 1, s_oki_rom, s_oki_size, oki_gain);
	s_has_ay = !QUIZCHQ_SOUND(s_m);
	if (s_has_ay) {
		if (mm)
			ay8910_init(&s_ay, AY8910_TYPE_AY8910, XTAL_14M / 8, AY8910_LEGACY_OUTPUT, 77, 4, 0);
		else if (s_m == M_QUIZ365)
			ay8910_init(&s_ay, AY8910_TYPE_YM2149, XTAL_28M / 16, AY8910_LEGACY_OUTPUT, 77, 4, 0);
		else   // (YMZ284: a YM2149 with one output)
			ay8910_init(&s_ay, AY8910_TYPE_YM2149, XTAL_28M / 16, AY8910_LEGACY_OUTPUT | AY8910_SINGLE_OUTPUT, 77, 4, 0);
		if (s_m == M_QUIZ365) {
			s_ay.port_a_read = quiz365_input_r;
			s_ay.port_b_write = quiz365_select_w;
		}
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_ay_cap = s_has_ay ? (int)(ay8910_rate(&s_ay) / 50) + 256 : 0;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_ayb = (int32_t *)calloc((size_t)(s_ay_cap ? s_ay_cap : 1), sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_ayb || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N)) {
		rbx_fail("%s: out of memory", g->set);
		dd_exit();
		return -1;
	}
	static const char *const prof_names[6] = { "dd cpu", "dd sound cpu", "dd ym oki", "dd ay", "dd blitter", "dd vblank" };
	rbx_prof_name(RBX_PA_DRV, prof_names, 6);
	if (IS_68K(s_m)) {
		m68k_init();
		m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	} else {
		memset(s_zmap, 0, sizeof(s_zmap));
		for (int p = 0; p < 0x60; p++)
			s_zmap[p] = (uint32_t)p * 0x100 + 0x100 <= s_rom_size ? s_rom + p * 0x100 : NULL;
		memset(s_smap, 0, sizeof(s_smap));
		if (s_srom)
			for (int p = 0; p < 0x100; p++)
				if ((p < 0x60 || p >= 0x80) && (uint32_t)p * 0x100 + 0x100 <= s_srom_size)
					s_smap[p] = s_srom + p * 0x100;
		if (IS_TMPZ(s_m))
			z80_reti_hook = main_reti;
	}
	dd_reset();
	return 0;
}

// =====================================================================================================================
// save state
// =====================================================================================================================
static int dd_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "ddenlovr", &b, (uint32_t)offsetof(struct dd_state, state_end));
	static const char *const names[8] = { "pix0", "pix1", "pix2", "pix3", "pix4", "pix5", "pix6", "pix7" };
	for (int l = 0; l < s_layers; l++)
		rc |= rbx_state_io(ctx, names[l], s_pix[l], 512 * 512);
	if (load)
		memset(s_dirty, 1, sizeof(s_dirty));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	if (s_has_ay)
		rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	if (IS_68K(s_m)) {
		const uint32_t csize = m68k_context_size();
		uint8_t *cpu = (uint8_t *)malloc(csize);
		if (!cpu)
			return -1;
		if (!load)
			m68k_get_context(cpu);
		uint32_t irq = m68k_bus_irq_pending();
		rc |= rbx_state_io(ctx, "m68k", cpu, csize);
		rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
		if (!rc && load) {
			m68k_set_context(cpu);
			m68k_bus_set_irq_pending(irq);
			m68k_bus_update_irq();
		}
		free(cpu);
	} else {
		z80 z = s_main, zs = s_snd;
		int live = s_live_line;
		rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
		rc |= rbx_state_io(ctx, "live", &live, sizeof(live));
		if (s_m == M_MMPANIC || s_m == M_FUNKYFIG)
			rc |= rbx_state_io(ctx, "z80s", &zs, sizeof(zs));
		if (IS_TMPZ(s_m)) {
			rc |= rbx_state_io(ctx, "ctc", (uint8_t *)&s_ctc + Z80CTC_STATE_OFFSET, (uint32_t)Z80CTC_STATE_SIZE);
			rc |= rbx_state_io(ctx, "pio", (uint8_t *)&s_pio + Z80PIO_STATE_OFFSET, (uint32_t)Z80PIO_STATE_SIZE);
		}
		if (!rc && load) {
			z80_setup(&z, 0);
			s_main = z;
			if (s_m == M_MMPANIC || s_m == M_FUNKYFIG) {
				z80_setup(&zs, 1);
				s_snd = zs;
			}
			s_live_line = live;
			set_banks();
		}
	}
	if (!rc && load)
		oki_set_bank(b.okibank);
	return rc ? -1 : 0;
}

static int dd_save(void *ctx) { return dd_state(ctx, 0); }
static int dd_load(void *ctx) { return dd_state(ctx, 1); }

const rbx_driver rbx_drv_ddenlovr = { "Dynax / Nakanihon", dd_init, dd_exit, dd_reset, dd_frame, dd_save, dd_load,
                                      dd_supported, dd_render, dd_render_help };
