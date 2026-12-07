/*  Tehkan Senjyo / Star Force hardware (Senjyo, Star Force and its encrypted sets, Mega Force, Baluba-louk no Densetsu).
    Ported from MAME 0.289 src/mame/tecmo/senjyo.cpp (BSD-3-Clause, copyright-holders: Mirko Buffoni).
    A Z80 at 4 MHz (Sega 315-5015 / 315-5018 encrypted on some sets; IRQ 0 asserted at vblank, cleared by a write to
    d002), a sound Z80 at 2 MHz with a Z80 CTC and a Z80 PIO on its daisy chain (the PIO's port A: the sound latch,
    strobed by the latch's data pending line), three SN76489A and an 8-bit DAC playing a 32-byte waveform PROM at the
    CTC's channel 2 rate. Video: a 256-colour IIBBGGRR palette RAM, a gradient background of stripes, three 16 x 16
    background tilemaps, a column-scrolled 8 x 8 foreground, 16 x 16 and 32 x 32 sprites at four priorities, the radar
    bitmap (Senjyo).
    Not done: the screen flip's tilemap scroll is MAME's flip of the whole layers (cocktail only).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"
#include "../../machine/z80ctc.h"
#include "../../machine/z80pio.h"
#include "../../machine/segacrpt.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_CLOCK 4000000
#define SND_CLOCK 2000000
#define FPS_MHZ 59186            // (6 MHz / (384 x 264))
#define VTOTAL 264
#define VBSTART 240
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define MAIN_LINE 256            // (cycles a line: 384 pixels at 6 MHz)
#define SND_LINE 128
#define PAL_RADAR 512
#define MAX_DAC_EV 64

enum { V_SENJYO, V_STARFORC, V_STARFORE, V_STARFORB, V_STARFORA };

static int s_v, s_is_senjyo, s_scrollhack;
static uint8_t *s_rom, *s_srom, *s_dacprom;
static uint32_t s_rom_size, s_srom_size;
static uint8_t *s_ops;
static rbx_gfx s_gfx[6];         // fg, bg1, bg2, bg3, sprites 16, sprites 32
static int s_port[5];
static z80 s_m, s_s;
static const uint8_t *s_map_m[256], *s_map_s[256];
static z80ctc_t s_ctc;
static z80pio_t s_pio;
static sn76496_t s_sn[3];
static int32_t *s_mix;
static int s_mix_cap;
static uint32_t s_rate;
static int s_live;
static int64_t s_run_base;

static struct {
	uint8_t ram[0x1000];
	uint8_t fgv[0x400], fgc[0x400], spr[0x80], pal[0x200];
	uint8_t r9e[0x40], rfe[0x40];
	uint8_t bgv[3][0x800];
	uint8_t radar[0x400];
	uint8_t sram[0x400], sram_f[0x1000];
	uint8_t flip, latch, latch_pending, dac_clock, dac_val, dac_en, dac_vol;
	int irq_m, snd_line;
	int64_t mclk, sclk, ctc_time;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t fgv[0x400], fgc[0x400], spr[0x80], pal[0x200];
	uint8_t bgv[3][0x800];
	uint8_t radar[0x400];
	uint8_t fgscroll[32], scrolly[3][2], scrollx[3], stripes, flip;
} *s_snap;

// (the DAC's writes of the current line: sound CPU cycle within the line, value)
static struct { int32_t at; uint8_t v; } s_dev[MAX_DAC_EV];
static int s_ndev;
static int64_t s_line_t0;

// ---- the sound board: CTC + PIO daisy chain (CTC first) ----
static int daisy_line(void)
{
	const int c = z80ctc_irq_state(&s_ctc);
	if (c & Z80CTC_DAISY_INT) return 1;
	if (c & Z80CTC_DAISY_IEO) return 0;
	return (z80pio_irq_state(&s_pio) & 1) != 0;
}
static uint8_t daisy_vector(void)
{
	const int c = z80ctc_irq_state(&s_ctc);
	if (c & Z80CTC_DAISY_INT) return z80ctc_irq_vector(&s_ctc);
	if (c & Z80CTC_DAISY_IEO) return 0xff;
	return z80pio_irq_vector(&s_pio);
}
static void daisy_ack(void)
{
	const int c = z80ctc_irq_state(&s_ctc);
	if (c & Z80CTC_DAISY_INT) { z80ctc_irq_ack(&s_ctc); return; }
	if (c & Z80CTC_DAISY_IEO) return;
	if (z80pio_irq_state(&s_pio) & 1) z80pio_irq_ack(&s_pio);
}
static void daisy_reti(void)
{
	if (z80ctc_irq_state(&s_ctc) & Z80CTC_DAISY_IEO) { z80ctc_irq_reti(&s_ctc); return; }
	if (z80pio_irq_state(&s_pio) & 2) z80pio_irq_reti(&s_pio);
}
static void daisy_ack(void);
static void update_line(void)
{
	if (t->snd_line && !s_live) {   // (the CPU took the interrupt since: hold cleared the line; acknowledge it first)
		t->snd_line = 0;
		daisy_ack();
	}
	t->snd_line = daisy_line();
	s_live = t->snd_line;
	s_s.int_pending = s_live != 0;
	s_s.int_data = daisy_vector();
}
static void dev_intr(void *u, int state) { (void)u; (void)state; update_line(); }

static void ctc_advance_to(int64_t when)
{
	if (when > t->ctc_time) {
		z80ctc_advance(&s_ctc, (int32_t)(when - t->ctc_time));
		t->ctc_time = when;
	}
}

static void check_ack(void)
{
	if (t->snd_line && !s_live) {   // (the CPU took the interrupt: hold cleared the line)
		daisy_ack();
		update_line();
	}
}

static void snd_reti(z80 *z)
{
	if (z != &s_s)
		return;
	check_ack();
	ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
	daisy_reti();
	update_line();
	z80_break = 1;
}

static void dac_clock(void *u, int state)   // (CTC channel 2's ZC/TO: the next waveform PROM byte)
{
	(void)u;
	if (!state)
		return;
	t->dac_val = s_dacprom[t->dac_clock++ & 0xf];
	if (s_ndev < MAX_DAC_EV) {
		s_dev[s_ndev].at = (int32_t)(t->ctc_time - s_line_t0);
		s_dev[s_ndev].v = t->dac_val;
		s_ndev++;
	}
}
static void ctc_zc0(void *u, int state) { (void)u; z80ctc_trg(&s_ctc, 1, state); }

static uint8_t pio_in_a(void *u) { (void)u; t->latch_pending = 0; return t->latch; }

static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0x4000 && a < 0x4400) return t->sram[a - 0x4000];
	if (a >= 0xf000 && s_v == V_STARFORB) return t->sram_f[a - 0xf000];
	return 0;
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4400) t->sram[a - 0x4000] = v;
	else if (a == 0x8000) sn76496_write(&s_sn[0], v);
	else if (a == 0x9000) sn76496_write(&s_sn[1], v);
	else if (a == 0xa000) sn76496_write(&s_sn[2], v);
	else if (a == 0xd000) t->dac_vol = v & 0xf;
	else if (a == 0xe000) t->dac_en = v & 1;
	else if (a >= 0xf000 && s_v == V_STARFORB) t->sram_f[a - 0xf000] = v;
}
static uint8_t s_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port < 4)   // (read_alt: A1 = port B, A0 = control)
		return z80pio_read(&s_pio, ((port >> 1) & 1) | ((port & 1) << 1));
	if (port >= 8 && port < 12) {
		ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
		return z80ctc_read(&s_ctc, port & 3);
	}
	return 0xff;
}
static void s_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port < 4)
		z80pio_write(&s_pio, ((port >> 1) & 1) | ((port & 1) << 1), v);
	else if (port >= 8 && port < 12) {
		ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
		z80ctc_write(&s_ctc, port & 3, v);
	}
}

static void latch_w(uint8_t v)   // (generic_latch_8 with its data pending line inverted on the PIO's strobe A)
{
	t->latch = v;
	t->latch_pending = 1;
	z80pio_strobe(&s_pio, Z80PIO_PORT_A, 0);   // (reads the latch: pending cleared, strobe back up)
	z80pio_strobe(&s_pio, Z80PIO_PORT_A, 1);
	s_pio.port[0].stb = 0;   // (MAME: the outer strobe's low level is kept)
	update_line();
}

// ---- main CPU ----
static uint8_t *io_reg(uint16_t a)   // (the register RAM: 9e00-9e3f, the bootleg's fe00-fe3f too)
{
	if (a >= 0x9e00 && a < 0x9e40) return &t->r9e[a - 0x9e00];
	if (a >= 0xfe00 && a < 0xfe40 && s_v == V_STARFORB) return &t->rfe[a - 0xfe00];
	return NULL;
}

static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x9000) return t->ram[a - 0x8000];
	if (a < 0x9400) return t->fgv[a - 0x9000];
	if (a < 0x9800) return t->fgc[a - 0x9400];
	if (a < 0x9880) return t->spr[a - 0x9800];
	if (a >= 0x9c00 && a < 0x9e00) return t->pal[a - 0x9c00];
	if (a >= 0xa000 && a < 0xb800) return t->bgv[2 - ((a - 0xa000) >> 11)][a & 0x7ff];
	if (a >= 0xb800 && a < 0xbc00) return t->radar[a - 0xb800];
	if (a >= 0xd000 && a < 0xd006) {
		switch (a & 7) {
		case 0: return (uint8_t)rbx_port_read(s_port[0]);
		case 1: return (uint8_t)rbx_port_read(s_port[1]);
		case 2: return (uint8_t)rbx_port_read(s_port[2]);
		case 4: return (uint8_t)rbx_port_read(s_port[3]);
		case 5: return (uint8_t)rbx_port_read(s_port[4]);
		default: return 0;
		}
	}
	const uint8_t *r = io_reg(a);
	return r ? *r : 0;
}
static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0x9000) { t->ram[a - 0x8000] = v; return; }
	if (a < 0x9400) { t->fgv[a - 0x9000] = v; return; }
	if (a < 0x9800) { t->fgc[a - 0x9400] = v; return; }
	if (a < 0x9880) { t->spr[a - 0x9800] = v; return; }
	if (a >= 0x9c00 && a < 0x9e00) { t->pal[a - 0x9c00] = v; return; }
	if (a >= 0xa000 && a < 0xb800) { t->bgv[2 - ((a - 0xa000) >> 11)][a & 0x7ff] = v; return; }
	if (a >= 0xb800 && a < 0xbc00) { t->radar[a - 0xb800] = v; return; }
	if (a == 0xd000) { t->flip = v != 0; return; }
	if (a == 0xd002) { t->irq_m = 0; return; }   // (irq_ctrl_w: the IRQ acknowledged)
	if (a == 0xd004) { latch_w(v); return; }
	uint8_t *r = io_reg(a);
	if (!r)
		return;
	*r = v;
	if (s_v == V_STARFORB) {   // (starforb_scrolly2 / scrollx2: the first layer's registers too)
		if (a == 0x9e30 || a == 0x9e31) t->rfe[0x28 + (a - 0x9e30)] = v;
		else if (a == 0x9e35) t->rfe[0x2d] = v;
	}
}
static uint8_t m_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void m_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

static void cpu_setup(void)
{
	z80_init(&s_m);
	s_m.read_byte = m_rd;
	s_m.write_byte = m_wr;
	s_m.port_in = m_in;
	s_m.port_out = m_out;
	s_m.read_map = s_map_m;
	s_m.op_rom = s_ops;
	z80_init(&s_s);
	s_s.read_byte = s_rd;
	s_s.write_byte = s_wr;
	s_s.port_in = s_in;
	s_s.port_out = s_out;
	s_s.read_map = s_map_s;
}

// ---- video ----
static uint32_t pal_rgb(uint8_t raw)   // IIBBGGRR
{
	const int i = (raw >> 6) & 3, r = (raw << 2) & 0x0c, g = raw & 0x0c, b = (raw >> 2) & 0x0c;
	const int R = r ? (r | i) : 0, G = g ? (g | i) : 0, B = b ? (b | i) : 0;
	return (uint32_t)((R * 17) << 16 | (G * 17) << 8 | (B * 17));
}

static void draw_layer(uint16_t *bm, const rbx_gfx *g, const uint8_t *vram, int rows, int which, int sx, int sy)
{
	const int h = rows * 16;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = bm + (y - VIS_Y0) * rbx_video.pitch;
		const int ty = (int)(((unsigned)(y + sy)) % (unsigned)h);
		const uint8_t *row = vram + (ty >> 4) * 16;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = (x + sx) & 255;
			const uint8_t code = row[tx >> 4];
			int color;
			if (which == 0)
				color = s_is_senjyo ? (code & 0x70) >> 4 : (((code >> 5) & 3) << 1) | ((code >> 7) & 1);
			else
				color = (code & 0xe0) >> 5;
			const uint8_t p = g->pix[(size_t)(code % g->count) * 256 + (ty & 15) * 16 + (tx & 15)];
			if (p)
				d[x] = (uint16_t)(64 * (which + 1) + color * 8 + p);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pri)
{
	const uint8_t *sp = s_snap->spr;
	for (int offs = 0x80 - 4; offs >= 0; offs -= 4) {
		if (((sp[offs + 1] & 0x30) >> 4) != pri)
			continue;
		const int big = s_is_senjyo ? (sp[offs] & 0x80) : ((sp[offs] & 0xc0) == 0xc0);
		int sy = big ? 224 - sp[offs + 2] : 240 - sp[offs + 2];
		int sx = sp[offs + 3];
		int flipx = sp[offs + 1] & 0x40, flipy = sp[offs + 1] & 0x80;
		if (s_snap->flip) {
			flipx = !flipx;
			flipy = !flipy;
			if (big) { sx = 224 - sx; sy = 226 - sy; }
			else { sx = 240 - sx; sy = 242 - sy; }
		}
		const rbx_gfx *g = &s_gfx[big ? 5 : 4];
		const int n = g->width;
		const uint8_t *src = g->pix + (size_t)(sp[offs] % g->count) * n * n;
		const uint16_t base = (uint16_t)(320 + (sp[offs + 1] & 7) * 8);
		for (int yy = 0; yy < n; yy++) {
			const int y = sy + yy;
			if (y < VIS_Y0 || y >= VIS_Y0 + VIS_H)
				continue;
			const uint8_t *s = src + (flipy ? n - 1 - yy : yy) * n;
			uint16_t *d = bm + (y - VIS_Y0) * rbx_video.pitch;
			for (int xx = 0; xx < n; xx++) {
				const int x = sx + xx;
				if (x < 0 || x >= VIS_W)
					continue;
				const uint8_t p = s[flipx ? n - 1 - xx : xx];
				if (p)
					d[x] = (uint16_t)(base + p);
			}
		}
	}
}

static void sj_render(void)
{
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < 0x200; i++)
		pal[i] = pal_rgb(s_snap->pal[i]);
	pal[PAL_RADAR] = 0xff0000;
	pal[PAL_RADAR + 1] = 0xffff00;
	uint16_t *bm = rbx_video.bitmap;
	const int flip = s_snap->flip;
	// the stripes
	const uint8_t stripe_width = (uint8_t)(s_snap->stripes + 1);
	uint16_t col[256];
	if (stripe_width == 0) {
		for (int x = 0; x < 256; x++)
			col[x] = 0;
	} else {
		int pen = 0, count = 0, strwid = stripe_width;
		if (flip) strwid ^= 0xff;
		for (int x = 0; x < 256; x++) {
			col[flip ? 255 - x : x] = (uint16_t)(384 + pen);
			count += 0x10;
			if (count >= strwid) {
				pen = (pen + 1) & 0x0f;
				count -= strwid;
			}
		}
	}
	for (int y = 0; y < VIS_H; y++)
		memcpy(bm + y * rbx_video.pitch, col, sizeof(col));
	// the layers (scroll as screen_update; the flip mirrors the finished picture of the layers, see the header)
	int sx[3], sy[3];
	for (int i = 0; i < 3; i++) {
		int k = i;
		if (i == 1 && s_scrollhack)
			k = 0;
		sx[i] = s_snap->scrollx[k];
		sy[i] = s_snap->scrolly[k][0] + 256 * s_snap->scrolly[k][1];
	}
	const int rows1 = 32, rows2 = s_is_senjyo ? 48 : 32, rows3 = s_is_senjyo ? 56 : 32;
	draw_sprites(bm, 0);
	draw_layer(bm, &s_gfx[3], s_snap->bgv[2], rows3, 2, sx[2], sy[2]);
	draw_sprites(bm, 1);
	draw_layer(bm, &s_gfx[2], s_snap->bgv[1], rows2, 1, sx[1], sy[1]);
	draw_sprites(bm, 2);
	draw_layer(bm, &s_gfx[1], s_snap->bgv[0], rows1, 0, sx[0], sy[0]);
	draw_sprites(bm, 3);
	// the foreground: 32 columns scrolled vertically each
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = bm + (y - VIS_Y0) * rbx_video.pitch;
		for (int c = 0; c < 32; c++) {
			const int ty = (y + s_snap->fgscroll[c]) & 255;
			const int idx = (ty >> 3) * 32 + c;
			const uint8_t attr = s_snap->fgc[idx];
			const int code = s_snap->fgv[idx] + ((attr & 0x10) << 4);
			const int ry = attr & 0x80 ? 7 - (ty & 7) : ty & 7;
			const uint8_t *src = s_gfx[0].pix + (size_t)(code % s_gfx[0].count) * 64 + ry * 8;
			const uint16_t base = (uint16_t)((attr & 7) * 8);
			const int opaque = s_is_senjyo && c >= 24;
			for (int x = 0; x < 8; x++)
				if (src[x] || opaque)
					d[c * 8 + x] = (uint16_t)(base + src[x]);
		}
	}
	// the radar
	for (int offs = 0; offs < 0x400; offs++) {
		const uint8_t v = s_snap->radar[offs];
		if (!v)
			continue;
		for (int x = 0; x < 8; x++)
			if (v & (1 << x)) {
				int px = 8 * (offs % 8) + x + 256 - 64, py = (offs & 0x1ff) / 8 + 96;
				if (flip) { px = 255 - px; py = 255 - py; }
				if (px >= 0 && px < VIS_W && py >= VIS_Y0 && py < VIS_Y0 + VIS_H)
					bm[(py - VIS_Y0) * rbx_video.pitch + px] = (uint16_t)(PAL_RADAR + (offs < 0x200 ? 0 : 1));
			}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fgv, t->fgv, sizeof(t->fgv));
	memcpy(s_snap->fgc, t->fgc, sizeof(t->fgc));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->pal, t->pal, sizeof(t->pal));
	memcpy(s_snap->bgv, t->bgv, sizeof(t->bgv));
	memcpy(s_snap->radar, t->radar, sizeof(t->radar));
	const uint8_t *r = t->r9e;
	if (s_v == V_STARFORB) {
		memcpy(s_snap->fgscroll, t->rfe, 32);
		s_snap->stripes = t->rfe[0x27];
		s_snap->scrolly[0][0] = t->rfe[0x28]; s_snap->scrolly[0][1] = t->rfe[0x29]; s_snap->scrollx[0] = t->rfe[0x2d];
	} else {
		memcpy(s_snap->fgscroll, r, 32);
		s_snap->stripes = r[0x27];
		s_snap->scrolly[0][0] = r[0x30]; s_snap->scrolly[0][1] = r[0x31]; s_snap->scrollx[0] = r[0x35];
	}
	if (s_v == V_STARFORB) {
		s_snap->scrolly[1][0] = r[0x30]; s_snap->scrolly[1][1] = r[0x31]; s_snap->scrollx[1] = r[0x35];
	} else {
		s_snap->scrolly[1][0] = r[0x28]; s_snap->scrolly[1][1] = r[0x29]; s_snap->scrollx[1] = r[0x2d];
	}
	s_snap->scrolly[2][0] = r[0x20]; s_snap->scrolly[2][1] = r[0x21]; s_snap->scrollx[2] = r[0x25];
	s_snap->flip = t->flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void run_main(void)
{
	if ((long)(s_m.cyc - (unsigned long)t->mclk) >= 0)
		return;
	z80_run(&s_m, (unsigned long)t->mclk, &t->irq_m, 0);
}

static void run_sound(void)
{
	if (s_s.cyc > 0x40000000ul) {
		s_s.cyc -= 0x40000000ul;
		s_run_base += 0x40000000;
	}
	while (s_run_base + (int64_t)s_s.cyc < t->sclk) {
		ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
		int64_t stop = t->sclk;
		const int32_t nx = z80ctc_next(&s_ctc);
		if (nx != INT32_MAX && t->ctc_time + nx < stop)
			stop = t->ctc_time + nx;
		if (stop <= t->ctc_time)
			stop = t->ctc_time + 1;
		s_live = t->snd_line;
		s_s.int_data = daisy_vector();
		z80_break = 0;
		z80_run(&s_s, (unsigned long)(stop - s_run_base), &s_live, 1);
		z80_break = 0;
		check_ack();
	}
	ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
}

static void sj_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	z80_reti_hook = snd_reti;
	int n = 0;
	int16_t dacbuf[64];
	for (int line = 0; line < VTOTAL; line++) {
		if (line == VBSTART) {
			vblank_capture();
			t->irq_m = 1;   // (irq0_line_assert)
			s_m.int_data = 0xff;
		}
		t->mclk += MAIN_LINE;
		run_main();
		s_line_t0 = t->sclk;
		s_ndev = 0;
		const uint8_t dac0 = t->dac_val;
		t->sclk += SND_LINE;
		run_sound();
		// the PSGs, then the DAC held between its writes at the samples' times
		int k = 0;
		for (int c = 0; c < 3; c++) {
			const int kk = sn76496_render(&s_sn[c], SND_LINE, s_mix + n, s_mix_cap - n);
			if (kk > k) k = kk;
		}
		if (k > 64) k = 64;
		uint8_t dv = dac0;
		int e = 0;
		for (int i = 0; i < k; i++) {
			const int32_t at = (int32_t)((2 * i + 1) * SND_LINE / (2 * k));
			while (e < s_ndev && s_dev[e].at <= at)
				dv = s_dev[e++].v;
			dacbuf[i] = dv;
		}
		const int32_t g = t->dac_en ? (int32_t)t->dac_vol : 0;   // (0.05 x volume / 15 of -1 .. 1)
		for (int i = 0; i < k; i++)
			s_mix[n + i] += (int32_t)(((int64_t)(2 * dacbuf[i] - 255) * 1638 * g) / (255 * 15));
		n += k;
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

// ---- init ----
static void sj_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->dac_en = 1;
	t->dac_vol = 15;
	cpu_setup();
	z80ctc_reset(&s_ctc);
	z80pio_reset(&s_pio);
	for (int i = 0; i < 3; i++)
		sn76496_reset(&s_sn[i]);
	s_run_base = 0;
	s_live = 0;
	update_line();
}

static int variant_of(const char *machine)
{
	if (!strcmp(machine, "senjyo:senjyo")) return V_SENJYO;
	if (!strcmp(machine, "senjyo:starforc")) return V_STARFORC;
	if (!strcmp(machine, "senjyox_e:starfore")) return V_STARFORE;
	if (!strcmp(machine, "starforb:starfore")) return V_STARFORB;
	if (!strcmp(machine, "senjyox_a:starfora")) return V_STARFORA;
	return -1;
}
static int sj_supported(const char *machine) { return variant_of(machine) >= 0; }

static void sj_exit(void)
{
	rbx_video_wait_idle();
	z80_reti_hook = NULL;
	for (int i = 0; i < 6; i++)
		rbx_gfx_free(&s_gfx[i]);
	free(s_mix);
	s_mix = NULL;
	free(s_ops);
	s_ops = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int decode(rbx_gfx *g, const uint8_t *rom, uint32_t size, int w, const uint32_t *xo, const uint32_t *yo, uint32_t inc)
{
	const uint32_t third = size / 3;
	const uint32_t planes[3] = { 0, third * 8, third * 16 };
	const rbx_gfx_layout l = { w, w, 3, planes, xo, yo, inc };
	return rbx_gfx_decode(g, &l, rom, third);
}

static int sj_init(const rbx_game *g)
{
	s_v = variant_of(g->machine);
	if (s_v < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_is_senjyo = s_v == V_SENJYO;
	s_scrollhack = s_v == V_STARFORC || s_v == V_STARFORA;
	free(t);
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!t || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		sj_exit();
		return -1;
	}
	uint32_t sz[5], dsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sub", &s_srom_size);
	const uint8_t *fg = rbx_region("fgtiles", &sz[0]), *b1 = rbx_region("bgtiles1", &sz[1]);
	const uint8_t *b2 = rbx_region("bgtiles2", &sz[2]), *b3 = rbx_region("bgtiles3", &sz[3]);
	const uint8_t *sp = rbx_region("sprites", &sz[4]);
	s_dacprom = rbx_region("dac", &dsz);
	if (!s_rom || !s_srom || !fg || !b1 || !b2 || !b3 || !sp || !s_dacprom || dsz < 16 || s_rom_size < 0x8000) {
		rbx_fail("%s: ROM regions missing", g->set);
		sj_exit();
		return -1;
	}
	int rc = 0;
	if (s_v == V_STARFORE || s_v == V_STARFORB || s_v == V_STARFORA) {
		s_ops = calloc(1, 0x10000);
		if (!s_ops || segacrpt_decode(s_v == V_STARFORA ? "315-5018" : "315-5015", s_rom, s_ops))
			rc = -1;
	}
	// gfx (MAME's layouts: three planes RGN_FRAC(0 / 1 / 2, 3), MSB first)
	uint32_t xo8[8], yo8[8], xo16[16], yo16[16], xo32[32], yo32[32];
	for (int i = 0; i < 8; i++) {
		xo8[i] = (uint32_t)i;
		yo8[i] = (uint32_t)i * 8;
	}
	for (int i = 0; i < 16; i++) {
		xo16[i] = (uint32_t)((i & 7) + (i & 8) * 8);
		yo16[i] = (uint32_t)((i & 7) * 8 + (i & 8) * 16);
	}
	for (int i = 0; i < 32; i++) {
		xo32[i] = (uint32_t)((i & 7) + (i & 8) * 8 + (i & 16) * 16);
		yo32[i] = (uint32_t)((i & 7) * 8 + (i & 8) * 16 + (i & 16) * 32);
	}
	if (!rc) rc = decode(&s_gfx[0], fg, sz[0], 8, xo8, yo8, 64);
	if (!rc) rc = decode(&s_gfx[1], b1, sz[1], 16, xo16, yo16, 256);
	if (!rc) rc = decode(&s_gfx[2], b2, sz[2], 16, xo16, yo16, 256);
	if (!rc) rc = decode(&s_gfx[3], b3, sz[3], 16, xo16, yo16, 256);
	if (!rc) rc = decode(&s_gfx[4], sp, sz[4], 16, xo16, yo16, 256);
	if (!rc) rc = decode(&s_gfx[5], sp, sz[4], 32, xo32, yo32, 1024);
	for (int i = 0; i < 3; i++)
		sn76496_init(&s_sn[i], SND_CLOCK, SN76489A_CONFIG, 128, 20, 0);   // (0.5 each)
	s_rate = sn76496_rate(&s_sn[0]);
	s_mix_cap = (int)(s_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (rc || !s_mix || rbx_audio_setup(s_rate) || rbx_video_setup(VIS_W, VIS_H, PAL_RADAR + 2)) {
		rbx_fail("%s: out of memory", g->set);
		sj_exit();
		return -1;
	}
	memset(s_map_m, 0, sizeof(s_map_m));
	memset(s_map_s, 0, sizeof(s_map_s));
	for (int p = 0; p < 0x80; p++)
		s_map_m[p] = s_rom + p * 256;
	for (uint32_t p = 0; p < 0x20; p++)
		if (p * 256 + 256 <= s_srom_size)
			s_map_s[p] = s_srom + p * 256;
	memset(&s_ctc, 0, sizeof(s_ctc));
	s_ctc.intr = dev_intr;
	s_ctc.zc[0] = ctc_zc0;
	s_ctc.zc[2] = dac_clock;
	memset(&s_pio, 0, sizeof(s_pio));
	s_pio.out_int = dev_intr;
	s_pio.in_p[0] = pio_in_a;
	static const char *const names[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	sj_reset();
	return 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int load)
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = z->read_byte;
		c.write_byte = z->write_byte;
		c.port_in = z->port_in;
		c.port_out = z->port_out;
		c.userdata = NULL;
		c.read_map = z->read_map;
		c.op_rom = z->op_rom;
		*z = c;
	}
	return rc;
}

static int sj_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "senjyo", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "sj_main", &s_m, load);
	rc |= z_state(ctx, "sj_snd", &s_s, load);
	rc |= rbx_state_io(ctx, "sj_base", &s_run_base, sizeof(s_run_base));
	rc |= rbx_state_io(ctx, "sj_ctc", (uint8_t *)&s_ctc + Z80CTC_STATE_OFFSET, (uint32_t)Z80CTC_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sj_pio", (uint8_t *)&s_pio + Z80PIO_STATE_OFFSET, (uint32_t)Z80PIO_STATE_SIZE);
	for (int i = 0; i < 3; i++) {
		char tag[8] = { 's', 'j', '_', 's', 'n', (char)('0' + i), 0 };
		rc |= rbx_state_io(ctx, tag, &s_sn[i], (uint32_t)SN76496_STATE_END);
	}
	if (!rc && load)
		s_live = t->snd_line;
	return rc ? -1 : 0;
}

static int sj_save(void *ctx) { return sj_state(ctx, 0); }
static int sj_load(void *ctx) { return sj_state(ctx, 1); }

const rbx_driver rbx_drv_senjyo = { "Tehkan Senjyo", sj_init, sj_exit, sj_reset, sj_frame, sj_save, sj_load,
                                    sj_supported, sj_render, NULL };
