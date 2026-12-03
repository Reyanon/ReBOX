/*  Nichibutsu Armed F family. Ported from MAME src/mame/nichibutsu/armedf.cpp, armedf.h, armedf_v.cpp (BSD-3-Clause,
    copyright-holders: David Haywood, Phil Stroffolino, Carlos A. Lozano) and nb1414m4.cpp (LGPL-2.1+, copyright-holders:
    Angelo Salese; used here under the GPL as the LGPL allows).
    Terra Force, Kozure Ookami, Crazy Climber 2, Legion, Armed F, Sky Robo / Tatakae! Big Fighter: 68000 at 8 MHz, the
    vblank IRQ (1, Legion / Crazy Climber 2: 2) held until acknowledged; a 1024x512 background and foreground of 16x16,
    a 512x256 text layer of 8x8 (two priority categories) written by the NB1414M4 "text MCU" (simulated as MAME does)
    on the Nichibutsu boards; 16x16 sprites through a colour lookup RAM, buffered at vblank. Sound: Z80 at 4 MHz
    (interrupt at 7812.5 Hz), YM3812 (Legion / Crazy Climber 2: YM3526) and two 8-bit DACs behind their Sallen-Key low
    passes. Terra Force bootleg: an extra Z80 writes the text layer; Big Fighter: an i8751 shares RAM with the 68000.
    Screen: 8 MHz pixel clock, 531 x 255, 320x240 visible (Legion / Crazy Climber 2: 288x224).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 59082          // set_raw(16 MHz / 2, 531, ..., 255, ...)
#define LINES 255
#define CPU_CLOCK 8000000
#define Z80_CLOCK 4000000
#define YM_CLOCK 4000000
#define MCU_CYCLES (8000000 / 12)
#define SND_IRQ_CYCLES 512       // (8 MHz / 2 / 512 Hz at 4 MHz)

enum { M_TERRAF, M_TERRAFB, M_TERRAFJB, M_KOZURE, M_CCLIMBR2, M_LEGION, M_LEGIONJB, M_LEGIONJB2, M_ARMEDF, M_BIGFGHTR };

typedef struct { float b0, b1, b2, a1, a2, x1, x2, y1, y2; } biquad;

// ---- configuration ----
static int s_m, s_scroll_type, s_irq_level, s_nb, s_vis_x0, s_vis_y0, s_vis_w, s_vis_h, s_vblank_line, s_sprite_offy;
static int s_snd_small;          // the Crazy Climber 2 / Legion sound map (ROM to 0xbfff, RAM 0xc000-0xffff)
static uint32_t s_base;          // the 68000 RAM block (0x60000, Big Fighter 0x80000)
static uint32_t s_spr, s_pal, s_clut, s_fg, s_bg;   // their offsets in the block (bytes)
static uint32_t s_text_base, s_io_base, s_port_base;
static uint8_t *s_rom, *s_zrom, *s_xrom, *s_nbdata, *s_mcurom;
static uint32_t s_rom_size, s_zrom_size, s_xrom_size, s_nb_size, s_mcu_size;
static rbx_gfx s_gtx, s_gfg, s_gbg, s_gspr;
static int s_port[4];
static z80 s_snd, s_x;
static const uint8_t *s_zmap[256], *s_xmap[256];
static mcs51_t s_mcu;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

// ---- state ----
static struct {
	uint16_t ram[0xc000 / 2 + 0x10000 / 2];   // the RAM block (host words), 0x18000 bytes for the Nichibutsu maps
	uint8_t text[0x1000];
	uint8_t zram[0x4000];
	uint8_t xram[0x1800];                     // terrafjb's extra Z80: 0x5000-0x5fff, 0x8000-0x87ff
	uint16_t vreg, fg_scrollx, fg_scrolly, bg_scrollx, bg_scrolly, scroll_msb;
	uint16_t sprbuf[0x300];
	uint8_t legion_cmd[4], waiting_msb, latch, dac[2];
	int snd_irq, x_irq, mcu_int0;
	uint32_t frame;
	uint16_t nb_prev_cmd;
	uint32_t nb_prev_frame;
	uint8_t nb_in_game;
	uint64_t cpu_frac, z_frac, ym_frac, x_frac, mcu_frac;
	unsigned long snd_next_irq;
	biquad filt[3];
	uint8_t state_end;
} *t;

static struct {
	uint16_t pal[0x800], clut[0x800], fg[0x800], bg[0x800], spr[0x300];
	uint8_t text[0x1000];
	uint16_t vreg, fgx, fgy, bgx, bgy;
} *s_snap;
static uint8_t *s_pri;

#define RAMW(off) (t->ram[(off) >> 1])

static uint8_t z_in_none(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out_none(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- NB1414M4 (nb1414m4.cpp) ----
static uint8_t nbd(uint32_t a) { return a < s_nb_size ? s_nbdata[a] : 0; }

static void nb_dma(uint16_t src, uint16_t dst, uint16_t size, uint8_t condition, uint8_t *vram)
{
	for (int i = 0; i < size; i++) {
		if (i + dst < 18)   // (avoid param overwrite)
			continue;
		vram[(i + dst) & 0xfff] = condition ? nbd((uint32_t)(i + src)) : 0x20;
		vram[(i + dst + 0x400) & 0xfff] = condition ? nbd((uint32_t)(i + size + src)) : nbd(0x13);
	}
}

static void nb_fill(uint16_t dst, uint8_t tile, uint8_t pal, uint8_t *vram)
{
	for (int i = 0; i < 0x400; i++) {
		if (i + dst < 18)
			continue;
		vram[(i + dst) & 0xfff] = tile;
		vram[(i + dst + 0x400) & 0xfff] = pal;
	}
}

static uint16_t nb_addr(uint32_t a) { return (uint16_t)(((nbd(a) << 8) | nbd(a + 1)) & 0x3fff); }

static void nb_insert_coin_msg(uint8_t *vram)
{
	if (t->nb_in_game)
		return;
	const int credit_count = vram[0xf];
	const uint8_t fl_cond = t->frame & 0x10;   // (insert coin flickering)
	if (credit_count == 0)
		nb_dma(0x0003, nb_addr(0x01), 0x10, fl_cond, vram);
	else
		nb_dma(0x004b, nb_addr(0x49), 0x18, 1, vram);
}

static void nb_credit_msg(uint8_t *vram)
{
	const int credit_count = vram[0xf];
	const uint8_t fl_cond = t->frame & 0x10;
	nb_dma(0x0025, nb_addr(0x23), 0x10, 1, vram);   // credit
	const uint16_t dst = nb_addr(0x45);              // credit num
	vram[dst & 0xfff] = (credit_count & 0xf0) ? (uint8_t)(((credit_count & 0xf0) >> 4) + 0x30) : 0x20;
	vram[(dst + 0x400) & 0xfff] = nbd(0x47);
	vram[(dst + 1) & 0xfff] = (uint8_t)((credit_count & 0x0f) + 0x30);
	vram[(dst + 0x401) & 0xfff] = nbd(0x48);
	if (t->nb_in_game)
		return;
	if (credit_count == 1)   // ONE PLAYER ONLY
		nb_dma(0x007d, nb_addr(0x7b), 0x18, fl_cond, vram);
	else if (credit_count > 1)   // ONE OR TWO PLAYERS
		nb_dma(0x00af, nb_addr(0xad), 0x18, fl_cond, vram);
}

static void nb_kozure_score_msg(uint16_t dst, uint8_t src_base, uint8_t *vram)
{
	uint8_t first_digit = 0;
	for (int i = 0; i < 6; i++) {
		const uint8_t res = (uint8_t)((vram[(i / 2) + 5 + src_base * 3] >> (!(i & 1) * 4)) & 0xf);
		if (first_digit || res) {
			vram[(i + dst) & 0xfff] = (uint8_t)(res + 0x30);
			first_digit = 1;
		} else
			vram[(i + dst) & 0xfff] = 0x20;
		vram[(i + dst + 0x400) & 0xfff] = nbd((uint32_t)(0x10f + src_base * 0x1c + i));
	}
	vram[(6 + dst) & 0xfff] = vram[(5 + dst) & 0xfff] == 0x20 ? 0x20 : 0x30;
	vram[(6 + dst + 0x400) & 0xfff] = nbd((uint32_t)(0x10f + src_base * 0x1c + 6));
	vram[(7 + dst) & 0xfff] = 0x30;
	vram[(7 + dst + 0x400) & 0xfff] = nbd((uint32_t)(0x10f + src_base * 0x1c + 7));
}

static void nb_0200(uint16_t cmd, uint8_t *vram)
{
	t->nb_in_game = (cmd & 0x80) != 0;
	if (t->nb_prev_cmd == cmd && t->frame - t->nb_prev_frame <= 1)   // (the same command again within a frame: ignored)
		return;
	const uint16_t dst = nb_addr(0x330 + (uint32_t)(cmd & 0xf) * 2);
	if (dst & 0x7ff)   // fill
		nb_fill(0x0000, nbd(dst), nbd((uint32_t)dst + 1), vram);
	else   // src -> dst
		nb_dma(dst, 0x0000, 0x400, 1, vram);
	t->nb_prev_cmd = cmd;
	t->nb_prev_frame = t->frame;
}

static void nb_0600(uint8_t is2p, uint8_t *vram)
{
	uint16_t dst = nb_addr(0x1f5);
	vram[dst & 0xfff] = (uint8_t)((vram[7] & 0x7) + 0x30);
	nb_dma((uint16_t)(0x1fa + ((vram[7] & 0x30) >> 4) * 0x18), nb_addr(0x1f8), 12, 1, vram);
	nb_dma((uint16_t)(0x264 + ((vram[7] & 0x80) >> 7) * 0x18), nb_addr(0x262), 12, 1, vram);
	nb_dma((uint16_t)(0x296 + ((vram[7] & 0x40) >> 6) * 0x18), nb_addr(0x294), 12, 1, vram);
	vram[nb_addr(0x2c6) & 0xfff] = (uint8_t)(((vram[0xf] & 0xf0) >> 4) + 0x30);
	vram[nb_addr(0x2c9) & 0xfff] = (uint8_t)((vram[0xf] & 0x0f) + 0x30);
	vram[nb_addr(0x2cc) & 0xfff] = (uint8_t)(((vram[0x10] & 0xf0) >> 4) + 0x30);
	vram[nb_addr(0x2cf) & 0xfff] = (uint8_t)((vram[0x10] & 0x0f) + 0x30);
	dst = nb_addr(0x2d2);
	vram[dst & 0xfff] = (uint8_t)(((vram[0x11] & 0xf0) >> 4) + 0x30);
	vram[(dst + 1) & 0xfff] = (uint8_t)((vram[0x11] & 0x0f) + 0x30);
	nb_dma((uint16_t)(0x2d8 + is2p * 0x18), nb_addr(0x2d6), 12, 1, vram);   // 1p / 2p string
	dst = nb_addr(0x308);
	for (int i = 0; i < 5; i++)   // system inputs
		nb_dma((uint16_t)(0x310 + ((vram[0x04] >> (4 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
	dst = nb_addr(0x30a);
	for (int i = 0; i < 7; i++)   // 1p / 2p inputs
		nb_dma((uint16_t)(0x310 + ((vram[0x02 + is2p] >> (6 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
	dst = nb_addr(0x30c);
	for (int i = 0; i < 8; i++)   // dips
		nb_dma((uint16_t)(0x310 + ((vram[0x05] >> (7 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
	dst = nb_addr(0x30e);
	for (int i = 0; i < 8; i++)
		nb_dma((uint16_t)(0x310 + ((vram[0x06] >> (7 - i)) & 1) * 6), (uint16_t)(dst + i * 0x20), 3, 1, vram);
}

static void nb_0e00(uint16_t cmd, uint8_t *vram)
{
	nb_dma(0x00e1, nb_addr(0xdf), 8, 1, vram);                 // hi-score
	nb_dma(0x00fd, nb_addr(0xfb), 8, !(cmd & 1), vram);        // 1p-msg
	nb_kozure_score_msg(nb_addr(0x10d), 0, vram);              // 1p score
	if (cmd & 0x80) {
		nb_dma(0x0119, nb_addr(0x117), 8, !(cmd & 2), vram);   // 2p-msg
		nb_kozure_score_msg(nb_addr(0x129), 1, vram);          // 2p score
	}
	if (!(cmd & 0x04)) {
		nb_dma(0x0135, nb_addr(0x133), 0x10, 1, vram);         // game over
		nb_insert_coin_msg(vram);
		if (!(cmd & 0x18))
			nb_credit_msg(vram);
	}
}

static void nb_exec(void)
{
	uint8_t *vram = t->text;
	const uint16_t cmd = (uint16_t)(vram[0] << 8 | vram[1]);
	t->fg_scrollx = (uint16_t)(vram[0x0d] | vram[0x0e] << 8);   // (the fg scroll latched)
	t->fg_scrolly = (uint16_t)(vram[0x0b] | vram[0x0c] << 8);
	switch (cmd & 0xff00) {
	case 0x0000: nb_insert_coin_msg(vram); nb_credit_msg(vram); break;   // title / continue screens
	case 0x0200: nb_0200(cmd & 0x87, vram); break;                       // direct DMA / fill
	case 0x0600: nb_0600(cmd & 1, vram); break;                          // service mode
	case 0x0e00: nb_0e00(cmd & 0xff, vram); break;                       // gameplay
	default: break;
	}
}

// ---- sound ----
static void biquad_sk_lowpass(biquad *f, double r1, double r2, double c1, double c2, double rate)
{	// flt_biquad opamp_sk_lowpass_setup with unity gain (r3 open, r4 shorted): MAME's bilinear form
	const double fc = 1.0 / (2 * M_PI * sqrt(r1 * r2 * c1 * c2));
	const double q = sqrt(r1 * r2 * c1 * c2) / (c2 * (r1 + r2));
	const double k = tan(M_PI * fc / rate), norm = 1.0 / (1.0 + k / q + k * k);
	f->b0 = (float)(k * k * norm);
	f->b1 = 2.0f * f->b0;
	f->b2 = f->b0;
	f->a1 = (float)(2.0 * (k * k - 1.0) * norm);
	f->a2 = (float)((1.0 - k / q + k * k) * norm);
	f->x1 = f->x2 = f->y1 = f->y2 = 0;
}
static inline float biquad_step(biquad *f, float x)
{
	const float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
	f->x2 = f->x1;
	f->x1 = x;
	f->y2 = f->y1;
	f->y1 = y;
	return y;
}

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	const uint16_t rom_end = s_snd_small ? 0xc000 : 0xf800;
	if (a < rom_end) return a < s_zrom_size ? s_zrom[a] : 0;
	return t->zram[(a - rom_end) & 0x3fff];
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	const uint16_t rom_end = s_snd_small ? 0xc000 : 0xf800;
	if (a >= rom_end) t->zram[(a - rom_end) & 0x3fff] = v;
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 4) {   // soundlatch_clear_r
		t->latch = 0;
		return 0;
	}
	if (port == 6) return t->latch;
	return 0xff;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port <= 1) rbx_ym_write(0, port, v);
	else if (port == 2 || port == 3) t->dac[port - 2] = v;
}

static void sound_line(void)
{
	const int cs = rbx_line_cycles(&t->z_frac, Z80_CLOCK, FRAME_MHZ, LINES);
	const unsigned long end = s_snd.cyc + (unsigned long)cs;
	while ((long)(s_snd.cyc - end) < 0) {   // (the periodic interrupt every 512 cycles, held until taken)
		if ((long)(s_snd.cyc - t->snd_next_irq) >= 0) {
			t->snd_irq = 1;
			t->snd_next_irq += SND_IRQ_CYCLES;
		}
		const unsigned long stop = (long)(t->snd_next_irq - end) < 0 ? t->snd_next_irq : end;
		z80_run(&s_snd, stop, &t->snd_irq, 1);
	}
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
	static int32_t tmp[512];
	memset(tmp, 0, sizeof(tmp));   // (rbx_ym_advance adds to it)
	int n = rbx_ym_advance(0, clocks, tmp, 512);
	if (s_mix_n + n > s_mix_cap)
		n = s_mix_cap - s_mix_n;
	// YM 0.2 through its low pass, each DAC 0.4 through its own (centred: 0x80 is silence)
	const float d1 = (float)((int)t->dac[0] - 0x80) * 256.0f * 0.4f, d2 = (float)((int)t->dac[1] - 0x80) * 256.0f * 0.4f;
	for (int i = 0; i < n; i++) {
		const float y = biquad_step(&t->filt[0], (float)tmp[i]) + biquad_step(&t->filt[1], d1) + biquad_step(&t->filt[2], d2);
		s_mix[s_mix_n + i] = (int32_t)y;
	}
	s_mix_n += n;
}

// ---- the terrafjb extra Z80 ----
static uint8_t x_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_xrom_size ? s_xrom[a] : 0;
	if (a < 0x5000) return t->text[a - 0x4000];
	if (a < 0x6000) return t->xram[a - 0x5000];
	if (a >= 0x8000 && a < 0x8800) return t->xram[0x1000 + a - 0x8000];
	return 0;
}
static void x_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x5000) t->text[a - 0x4000] = v;
	else if (a >= 0x5000 && a < 0x6000) t->xram[a - 0x5000] = v;
	else if (a >= 0x8000 && a < 0x8800) t->xram[0x1000 + a - 0x8000] = v;
}
static void x_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port == 0) t->fg_scrollx = (uint16_t)(v | (t->fg_scrollx & 0x300));
	else if (port == 1) t->fg_scrolly = (uint16_t)(v | (t->fg_scrolly & 0x300));
	else if (port == 2) {
		t->fg_scrolly = (uint16_t)(((v & 0x03) << 8) | (t->fg_scrolly & 0xff));
		t->fg_scrollx = (uint16_t)((((v & 0x0c) >> 2) << 8) | (t->fg_scrollx & 0xff));
	}
}

// ---- Big Fighter's i8751 ----
static uint8_t mcu_port_in(void *u, int port) { (void)u; return port == 1 ? 0xdf : 0xff; }
static uint8_t mcu_xr(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x600 && a < 0x4000) return ((const uint8_t *)t->ram)[a ^ 1];
	return 0;
}
static void mcu_xw(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x600 && a < 0x4000) ((uint8_t *)t->ram)[a ^ 1] = v;   // (0x0000-0x05ff: the sprite list, not seen used)
}

// ---- 68000 bus ----
static void io_w(uint16_t v, uint16_t mask)   // terraf_io_w / terrafjb_io_w / armedf_io_w
{
	if ((v & mask & 0x4000) && !(t->vreg & 0x4000)) {   // (0 -> 1)
		if (s_nb)
			nb_exec();
		else if (s_m == M_TERRAFJB)
			t->x_irq = 1;
	}
	t->vreg = (uint16_t)((t->vreg & ~mask) | (v & mask));
}

static void legionjb_fg_scroll_w(uint32_t offset, uint8_t v)
{
	if (offset >= 0xb && offset < 0xf)
		t->legion_cmd[offset - 0xb] = v;
	t->fg_scrollx = (uint16_t)(t->legion_cmd[2] | (t->legion_cmd[3] & 3) << 8);
	t->fg_scrolly = (uint16_t)(t->legion_cmd[0] | (t->legion_cmd[1] & 3) << 8);
}

static uint16_t m_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= s_text_base && a < s_text_base + 0x2000)
		return t->text[(a - s_text_base) >> 1];
	if (a >= s_port_base && a < s_port_base + 8)
		return (uint16_t)rbx_port_read(s_port[(a - s_port_base) >> 1]);
	if (s_m == M_ARMEDF && a >= 0x6c008 && a < 0x6c800)   // (the RAM under the ports)
		return RAMW(a - s_base);
	if (s_m == M_BIGFGHTR && a == 0x400000) {   // latch_r: the MCU's INT0 (HOLD_LINE)
		mcs51_set_input(&s_mcu, MCS51_INT0_LINE, 1);
		t->mcu_int0 = 1;
		return 0;
	}
	return 0;
}
static uint8_t m_read8(uint32_t a)
{
	const uint16_t v = m_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void m_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	if (a >= s_text_base && a < s_text_base + 0x2000) {
		if (mask & 0xff)
			t->text[(a - s_text_base) >> 1] = (uint8_t)v;
		return;
	}
	if (s_m == M_ARMEDF && a >= 0x6c000 && a < 0x6c800) {
		uint16_t *p = &RAMW(a - s_base);
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (s_m == M_LEGIONJB && a >= 0x40000 && a < 0x40040) {
		if (mask & 0xff) legionjb_fg_scroll_w((a - 0x40000) >> 1, (uint8_t)v);
		return;
	}
	if (s_m == M_LEGIONJB2 && a < 0x40) {
		if (mask & 0xff) legionjb_fg_scroll_w(a >> 1, (uint8_t)v);
		return;
	}
	if (s_m == M_TERRAFB && a == 0xc0000) {   // terrafb_fg_scroll_msb_arm_w
		if (mask & 0xff00) t->waiting_msb = 0;
		return;
	}
	if (a < s_io_base || a >= s_io_base + 0x10)
		return;
	uint16_t *r = NULL;
	switch (a - s_io_base) {
	case 0x0: io_w(v, mask); return;
	case 0x2: r = &t->bg_scrollx; break;
	case 0x4: r = &t->bg_scrolly; break;
	case 0x6:
		if (s_m == M_TERRAFB) {   // terrafb_fg_scrolly_w (the high lane)
			if (mask & 0xff00) {
				t->fg_scrolly = (uint16_t)((v >> 8) | (t->fg_scrolly & 0x300));
				t->waiting_msb = 1;
			}
			return;
		}
		if (s_m == M_ARMEDF || s_m == M_BIGFGHTR) r = &t->fg_scrollx;
		break;
	case 0x8:
		if (s_m == M_TERRAFB) {   // terrafb_fg_scrollx_w
			if (mask & 0xff00) {
				const uint8_t d = (uint8_t)(v >> 8);
				if (t->waiting_msb) {
					t->scroll_msb = d;
					t->fg_scrollx = (uint16_t)((t->fg_scrollx & 0xff) | (((t->scroll_msb >> 4) & 3) << 8));
					t->fg_scrolly = (uint16_t)((t->fg_scrolly & 0xff) | ((t->scroll_msb & 3) << 8));
				} else
					t->fg_scrollx = (uint16_t)(d | (t->fg_scrollx & 0x300));
			}
			return;
		}
		if (s_m == M_ARMEDF || s_m == M_BIGFGHTR) r = &t->fg_scrolly;
		break;
	case 0xa:   // sound_command_w (0x..b, the low lane)
		if (mask & 0xff) t->latch = (uint8_t)(((v & 0x7f) << 1) | 1);
		return;
	case 0xe:   // irq_lv1 / lv2 ack
		m68k_bus_set_line(s_irq_level, 0);
		return;
	}
	if (r)
		*r = (uint16_t)((*r & ~mask) | (v & mask));
}
static void m_write16(uint32_t a, uint16_t v) { m_write16m(a, v, 0xffff); }
static void m_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	m_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static inline uint32_t pal4(uint32_t v) { return (v & 15) * 17; }

// the text layer's tile at tilemap column / row: code, color, category; 0 = nothing (code -1)
static inline void tx_tile(int col, int row, uint32_t *code, uint32_t *color, int *cat)
{
	uint32_t idx;
	uint8_t num, attr;
	const uint8_t *tv = s_snap->text;
	if (s_scroll_type == 1) {   // armedf: armedf_scan_type1, attributes at + 0x800
		idx = (uint32_t)(col * 32 + row);
		num = tv[idx];
		attr = tv[idx + 0x800];
	} else {
		idx = s_scroll_type == 2 ? (uint32_t)(32 * (col & 0x1f) + row + 0x800 * (col / 32))
		                         : (uint32_t)(32 * (31 - row) + (col & 0x1f) + 0x800 * (col / 32));
		num = tv[idx & 0xfff];
		attr = tv[(idx + 0x400) & 0xfff];
		if (idx < 0x12)   // (the NB1414M4 parameters not drawn)
			num = attr = 0;
	}
	*cat = (attr >> 3) & 1;
	*code = (uint32_t)num + 256u * (attr & 3);
	*color = attr >> 4;
}

static void draw_tx(int category, uint8_t pri)
{
	const int ox = s_scroll_type == 1 ? 0 : -128;
	for (int vy = 0; vy < s_vis_h; vy++) {
		const int y = vy + s_vis_y0, ty = y & 255;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		uint8_t *p = s_pri + vy * s_vis_w;
		int vx = 0;
		while (vx < s_vis_w) {
			const int tx = (vx + s_vis_x0 + ox) & 511;
			int n = 8 - (tx & 7);
			if (n > s_vis_w - vx)
				n = s_vis_w - vx;
			uint32_t code, color;
			int cat;
			tx_tile(tx >> 3, ty >> 3, &code, &color, &cat);
			if (cat == category) {
				const uint8_t *src = s_gtx.pix + rbx_wrap(code, s_gtx.count) * 64 + (ty & 7) * 8 + (tx & 7);
				const uint16_t base = (uint16_t)(16 * color);
				for (int i = 0; i < n; i++)
					if (src[i] != 15) {
						d[vx + i] = (uint16_t)(base + src[i]);
						p[vx + i] |= pri;
					}
			}
			vx += n;
		}
	}
}

static void draw_layer(const rbx_gfx *g, const uint16_t *vram, uint32_t codemask, uint16_t colorbase, uint32_t sx, uint32_t sy,
                       uint8_t pri)
{
	for (int vy = 0; vy < s_vis_h; vy++) {
		const uint32_t ty = (uint32_t)(vy + s_vis_y0) + sy;
		const uint32_t row = (ty >> 4) & 31, py = ty & 15;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		uint8_t *p = s_pri + vy * s_vis_w;
		int vx = 0;
		while (vx < s_vis_w) {
			const uint32_t tx = ((uint32_t)(vx + s_vis_x0) + sx) & 1023;
			int n = 16 - (int)(tx & 15);
			if (n > s_vis_w - vx)
				n = s_vis_w - vx;
			const uint16_t data = vram[(tx >> 4) * 32 + row];   // TILEMAP_SCAN_COLS 64 x 32
			const uint8_t *src = g->pix + rbx_wrap(data & codemask, g->count) * 256 + py * 16 + (tx & 15);
			const uint16_t base = (uint16_t)(colorbase + 16 * (data >> 11));
			for (int i = 0; i < n; i++)
				if (src[i] != 15) {
					d[vx + i] = (uint16_t)(base + src[i]);
					p[vx + i] |= pri;
				}
			vx += n;
		}
	}
}

// armedf_drawgfx: the pens through the colour lookup RAM
static void spr_blit(uint32_t code, uint32_t color, uint32_t clut, int fx, int fy, int sx, int sy, uint32_t pmask)
{
	pmask |= 1u << 31;
	int x0 = sx < 0 ? -sx : 0, x1 = sx + 16 > s_vis_w ? s_vis_w - sx : 16;
	int y0 = sy < 0 ? -sy : 0, y1 = sy + 16 > s_vis_h ? s_vis_h - sy : 16;
	if (x0 >= x1 || y0 >= y1)
		return;
	const uint8_t *g = s_gspr.pix + rbx_wrap(code, s_gspr.count) * 256;
	const uint16_t *lut = s_snap->clut + (clut & 0x7f) * 16;
	const uint16_t base = (uint16_t)(512 + 16 * (color % 32));
	for (int y = y0; y < y1; y++) {
		const uint8_t *row = g + (fy ? 15 - y : y) * 16;
		uint16_t *d = rbx_video.bitmap + (sy + y) * rbx_video.pitch + sx;
		uint8_t *p = s_pri + (sy + y) * s_vis_w + sx;
		for (int x = x0; x < x1; x++) {
			const uint8_t c = (uint8_t)(lut[row[fx ? 15 - x : x] & 15] & 15);
			if (c == 15)
				continue;
			if (!((1u << (p[x] & 31)) & pmask))
				d[x] = (uint16_t)(base + c);
			p[x] = 31;
		}
	}
}

static void draw_sprites(void)
{
	const uint16_t *spr = s_snap->spr;
	for (int offs = 0x300 - 4; offs >= 0; offs -= 4) {
		const uint32_t code = spr[offs + 1];
		const int fx = (code & 0x2000) != 0, fy = (code & 0x1000) != 0;
		const uint32_t color = (spr[offs + 2] >> 8) & 0x1f, clut = spr[offs + 2] & 0x7f;
		const int sx = spr[offs + 3];
		const int sy = s_sprite_offy + 240 - (spr[offs] & 0x1ff);
		const int pri = (spr[offs] & 0x3000) >> 12;
		if (pri == 3)
			continue;
		uint32_t pmask = 0;
		if (pri >= 1) pmask |= 0xf0f0;
		if (pri >= 2) pmask |= 0xcccc;
		spr_blit(code & 0xfff, color, clut, fx, fy, sx - s_vis_x0, sy - s_vis_y0, pmask);
	}
}

static void flip_bitmap(void)
{
	for (int y = 0; y < s_vis_h / 2; y++) {
		uint16_t *a = rbx_video.bitmap + y * rbx_video.pitch, *b = rbx_video.bitmap + (s_vis_h - 1 - y) * rbx_video.pitch;
		for (int x = 0; x < s_vis_w; x++) {
			const uint16_t v = a[x];
			a[x] = b[s_vis_w - 1 - x];
			b[s_vis_w - 1 - x] = v;
		}
	}
}

static void af_render(void)
{
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < 0x800; i++) {   // xRGB_444
		const uint32_t e = s_snap->pal[i];
		pal[i] = pal4(e >> 8) << 16 | pal4(e >> 4) << 8 | pal4(e);
	}
	for (int y = 0; y < s_vis_h; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < s_vis_w; x++)
			d[x] = 0xff;
	}
	memset(s_pri, 0, (size_t)s_vis_w * (size_t)s_vis_h);
	const uint16_t vreg = s_snap->vreg;
	if (vreg & 0x100)
		draw_tx(1, 1);
	if (vreg & 0x800)
		draw_layer(&s_gbg, s_snap->bg, 0x3ff, 96 * 16, s_snap->bgx, s_snap->bgy, 1);
	if (vreg & 0x400)
		draw_layer(&s_gfg, s_snap->fg, 0x7ff, 64 * 16, s_snap->fgx, s_snap->fgy, 2);
	if (vreg & 0x100)
		draw_tx(0, 4);
	if (vreg & 0x200)
		draw_sprites();
	if (vreg & 0x1000)
		flip_bitmap();
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	const uint8_t *r = (const uint8_t *)t->ram;
	memcpy(s_snap->pal, r + s_pal, sizeof(s_snap->pal));
	memcpy(s_snap->clut, r + s_clut, sizeof(s_snap->clut));
	memcpy(s_snap->fg, r + s_fg, sizeof(s_snap->fg));
	memcpy(s_snap->bg, r + s_bg, sizeof(s_snap->bg));
	memcpy(s_snap->spr, t->sprbuf, sizeof(s_snap->spr));
	memcpy(s_snap->text, t->text, sizeof(s_snap->text));
	s_snap->vreg = t->vreg;
	s_snap->fgx = t->fg_scrollx;
	s_snap->fgy = t->fg_scrolly;
	s_snap->bgx = t->bg_scrollx;
	s_snap->bgy = t->bg_scrolly;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t),
                    uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t), const uint8_t **map)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = in;
	z->port_out = out;
	z->read_map = map;
	z->int_data = 0xff;
}

static void set_filters(void)
{
	const double rate = rbx_ym_rate(0);
	biquad_sk_lowpass(&t->filt[0], 4700, 4700, 3.3e-9, 1.0e-9, rate);   // R17, R16, C82, C68
	biquad_sk_lowpass(&t->filt[1], 10000, 10000, 10e-9, 4.7e-9, rate);  // R15, R10, C81, C60
	biquad_sk_lowpass(&t->filt[2], 10000, 10000, 10e-9, 4.7e-9, rate);  // R13, R9, C66, C61
}

static void af_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->nb_prev_cmd = 0xffff;
	t->dac[0] = t->dac[1] = 0x80;
	set_filters();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z_setup(&s_snd, snd_read, snd_write, snd_in, snd_out, s_zmap);
	t->snd_next_irq = SND_IRQ_CYCLES;
	if (s_m == M_TERRAFJB)
		z_setup(&s_x, x_read, x_write, z_in_none, x_out, s_xmap);
	if (s_m == M_BIGFGHTR)
		mcs51_reset(&s_mcu);
	rbx_ym_reset(0);
	s_mix_n = 0;
}

static void af_exit(void);

static int af_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	s_m = !strcmp(mach, "terrafb") ? M_TERRAFB : !strcmp(mach, "terrafjb") ? M_TERRAFJB : !strcmp(mach, "kozure") ? M_KOZURE :
	      !strcmp(mach, "cclimbr2") ? M_CCLIMBR2 : !strcmp(mach, "legion") ? M_LEGION : !strcmp(mach, "legionjb") ? M_LEGIONJB :
	      !strcmp(mach, "legionjb2") ? M_LEGIONJB2 : !strcmp(mach, "armedf") ? M_ARMEDF : !strcmp(mach, "bigfghtr") ? M_BIGFGHTR :
	      M_TERRAF;
	s_scroll_type = !strcmp(init, "armedf") ? 1 : (!strcmp(init, "legion") || !strcmp(init, "legionjb")) ? 2 :
	                !strcmp(init, "cclimbr2") ? 3 : 0;
	s_nb = s_m == M_TERRAF || s_m == M_KOZURE || s_m == M_CCLIMBR2 || s_m == M_LEGION;
	const int legion_video = s_m == M_CCLIMBR2 || s_m == M_LEGION || s_m == M_LEGIONJB || s_m == M_LEGIONJB2;
	s_irq_level = legion_video ? 2 : 1;
	s_vis_x0 = legion_video ? 112 : 96;
	s_vis_w = legion_video ? 288 : 320;
	s_vis_y0 = legion_video ? 16 : 8;
	s_vis_h = legion_video ? 224 : 240;
	s_vblank_line = s_vis_y0 + s_vis_h;
	s_sprite_offy = (s_scroll_type & 2) ? 0 : 128;
	s_snd_small = legion_video;
	const int ym3526 = s_m == M_CCLIMBR2 || s_m == M_LEGION;
	if (s_m == M_ARMEDF || s_m == M_BIGFGHTR) {
		s_base = s_m == M_ARMEDF ? 0x60000 : 0x80000;
		s_spr = 0;
		s_bg = 0x6000;
		s_fg = 0x7000;
		s_pal = 0xa000;
		s_clut = 0xb000;
		s_text_base = s_base + 0x8000;
		s_port_base = s_base + 0xc000;
		s_io_base = s_base + 0xd000;
	} else {
		s_base = 0x60000;
		s_spr = 0;
		s_pal = 0x4000;
		s_clut = 0xc000;
		s_fg = 0x10000;
		s_bg = 0x14000;
		s_text_base = 0x68000;
		s_port_base = 0x78000;
		s_io_base = 0x7c000;
	}

	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint32_t ts, fs, bs, ss;
	const uint8_t *tr = rbx_region("text", &ts), *fr = rbx_region("foreground", &fs), *br = rbx_region("background", &bs),
	              *sr = rbx_region("sprite", &ss);
	s_nbdata = s_nb ? rbx_region("nb1414m4", &s_nb_size) : NULL;
	s_xrom = s_m == M_TERRAFJB ? rbx_region("extra", &s_xrom_size) : NULL;
	s_mcurom = s_m == M_BIGFGHTR ? rbx_region("mcu", &s_mcu_size) : NULL;
	if (!s_rom || s_rom_size < 0x40000 || !s_zrom || !tr || !fr || !br || !sr || (s_nb && !s_nbdata) ||
	    (s_m == M_TERRAFJB && !s_xrom) || (s_m == M_BIGFGHTR && !s_mcurom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (!strcmp(init, "kozure")) {   // init_kozure: the "time over" bug and the POST ROM check patched out
		((uint16_t *)s_rom)[0x1016c / 2] = 0x4e71;
		((uint16_t *)s_rom)[0x04fc6 / 2] = 0x4e71;
	}
	{	// gfx_8x8x4_packed_lsb, gfx_16x16x4_packed_lsb
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static uint32_t x8[8], y8[8], x16[16], y16[16];
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)((i ^ 1) * 4);
			y8[i] = (uint32_t)i * 32;
		}
		for (int i = 0; i < 16; i++) {
			x16[i] = (uint32_t)((i ^ 1) * 4);
			y16[i] = (uint32_t)i * 64;
		}
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 8 * 32 }, l16 = { 16, 16, 4, pl, x16, y16, 16 * 64 };
		if (rbx_gfx_decode(&s_gtx, &l8, tr, ts) || rbx_gfx_decode(&s_gfg, &l16, fr, fs) || rbx_gfx_decode(&s_gbg, &l16, br, bs) ||
		    rbx_gfx_decode(&s_gspr, &l16, sr, ss)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			af_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	s_pri = (uint8_t *)calloc(320 * 240, 1);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = ym3526 ? RBX_YM3526 : RBX_YM3812;
	yc.clock = YM_CLOCK;
	yc.gain[0] = 51;   // (0.2 into its filter)
	if (!s_snap || !s_pri || rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		af_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(s_vis_w, s_vis_h, 2048)) {
		rbx_fail("%s: out of memory", g->set);
		af_exit();
		return -1;
	}
	memset(s_zmap, 0, sizeof(s_zmap));
	const uint32_t zrom_end = s_snd_small ? 0xc000 : 0xf800;
	for (uint32_t p = 0; p * 256 < zrom_end && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (uint32_t p = zrom_end >> 8; p < 0x100; p++)
		s_zmap[p] = t->zram + (p * 256 - zrom_end);
	if (s_m == M_TERRAFJB) {
		memset(s_xmap, 0, sizeof(s_xmap));
		for (uint32_t p = 0; p < 0x40 && p * 256 + 256 <= s_xrom_size; p++)
			s_xmap[p] = s_xrom + p * 256;
	}
	if (s_m == M_BIGFGHTR) {
		mcs51_init(&s_mcu, s_mcurom, s_mcu_size < 0x1000 ? s_mcu_size : 0x1000);
		s_mcu.port_in = mcu_port_in;
		s_mcu.xdata_r = mcu_xr;
		s_mcu.xdata_w = mcu_xw;
	}
	static const char *const names[4] = { "P1", "P2", "DSW1", "DSW2" };
	static const char *const names_bf[4] = { "P1", "P2", "DSW0", "DSW1" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(s_m == M_BIGFGHTR ? names_bf[i] : names[i]);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	m68k_bus_map(0, s_rom_size - 1, s_rom, s_rom_size, 1, 0);
	uint8_t *ram = (uint8_t *)t->ram;
	if (s_m == M_ARMEDF) {
		m68k_bus_map(0x60000, 0x67fff, ram, 0x8000, 1, 1);
		m68k_bus_map(0x6a000, 0x6bfff, ram + 0xa000, 0x2000, 1, 1);
	} else if (s_m == M_BIGFGHTR) {
		m68k_bus_map(0x80000, 0x87fff, ram, 0x8000, 1, 1);
		m68k_bus_map(0x8a000, 0x8bfff, ram + 0xa000, 0x2000, 1, 1);
	} else {
		m68k_bus_map(0x60000, 0x64fff, ram, 0x5000, 1, 1);
		m68k_bus_map(0x6a000, 0x6a9ff, ram + 0xa000, 0xa00, 1, 1);
		m68k_bus_map(0x6c000, 0x6cfff, ram + 0xc000, 0x1000, 1, 1);
		m68k_bus_map(0x70000, 0x70fff, ram + 0x10000, 0x1000, 1, 1);
		m68k_bus_map(0x74000, 0x74fff, ram + 0x14000, 0x1000, 1, 1);
	}
	m68k_bus.read8 = m_read8;
	m68k_bus.read16 = m_read16;
	m68k_bus.write8 = m_write8;
	m68k_bus.write16 = m_write16;
	af_reset();
	return 0;
}

static void af_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gtx);
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(t);
	t = NULL;
}

static void af_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == s_vblank_line) {
			memcpy(t->sprbuf, (const uint8_t *)t->ram + s_spr, sizeof(t->sprbuf));   // (buffered sprite RAM)
			vblank_capture();
			m68k_bus_set_line(s_irq_level, 1);   // (irqN_line_assert)
			t->frame++;
		}
		m68k_execute(rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		if (s_m == M_TERRAFJB)
			z80_run(&s_x, s_x.cyc + (unsigned long)rbx_line_cycles(&t->x_frac, 4000000, FRAME_MHZ, LINES), &t->x_irq, 1);
		if (s_m == M_BIGFGHTR) {
			mcs51_execute(&s_mcu, rbx_line_cycles(&t->mcu_frac, MCU_CYCLES, FRAME_MHZ, LINES));
			if (t->mcu_int0 && (s_mcu.st.irq_active || (s_mcu.st.tcon & 1))) {   // (HOLD_LINE: dropped once taken)
				mcs51_set_input(&s_mcu, MCS51_INT0_LINE, 0);
				t->mcu_int0 = 0;
			}
		}
		sound_line();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t),
                   const uint8_t **map)
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = in;
		c.port_out = out;
		c.userdata = NULL;
		c.read_map = map;
		c.op_rom = NULL;
		*z = c;
	}
	return rc;
}

static int af_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "af", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	rc |= rbx_state_io(ctx, "af_m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "af_irq", irq, sizeof(irq));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	rc |= z_state(ctx, "af_snd", &s_snd, load, snd_read, snd_write, snd_in, snd_out, s_zmap);
	if (s_m == M_TERRAFJB)
		rc |= z_state(ctx, "af_x", &s_x, load, x_read, x_write, z_in_none, x_out, s_xmap);
	if (s_m == M_BIGFGHTR)
		rc |= rbx_state_io(ctx, "af_mcu", &s_mcu.st, sizeof(s_mcu.st));
	rc |= rbx_ym_state(0, ctx, load);
	return rc ? -1 : 0;
}

static int af_save(void *ctx) { return af_state(ctx, 0); }
static int af_load(void *ctx) { return af_state(ctx, 1); }
static int af_supported(const char *machine)
{
	static const char *const ok[] = { "terraf", "terrafb", "terrafjb", "kozure", "cclimbr2", "legion", "legionjb",
	                                  "legionjb2", "armedf", "bigfghtr" };
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_armedf = { "Nichibutsu Armed F", af_init, af_exit, af_reset, af_frame, af_save, af_load,
                                    af_supported, af_render, NULL };
