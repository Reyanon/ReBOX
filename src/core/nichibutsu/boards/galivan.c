/*  Nichibutsu Galivan hardware. Ported from MAME src/mame/nichibutsu/galivan.cpp (BSD-3-Clause, copyright-holders:
    Luca Elia, Olivier Galibert), with the NB1414M4 text MCU of nb1414m4.cpp (machine/nb1414m4.c) and the NB1412M2 of
    nb1412m2.cpp (machine/nb1412m2.c).
    Cosmo Police Galivan, Ufo Robo Dangar, Ninja Emaki / Youma Ninpou Chou: a Z80 at 6 MHz (IRQ at vblank, asserted
    until acknowledged by a port write), ROM banks at 0xc000; a background of 16x16 tiles whose map is in ROM, a 256x256
    text layer of 8x8 tiles (Ninja Emaki: written by the NB1414M4), 16x16 sprites buffered at vblank, all coloured
    through PROM lookup tables. Sound: a Z80 at 4 MHz (interrupt at 7812.5 Hz), a YM3526 and two 8-bit DACs behind
    their Sallen-Key low passes. Screen: 6 MHz pixel clock, 384 x 263, 256x224 visible.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../machine/nb1412m2.h"
#include "../machine/nb1414m4.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 59406           // set_raw(12 MHz / 2, 384, ..., 263, ...)
#define LINES 263
#define LINE_CYCLES 384           // the main Z80 at the pixel clock
#define SND_LINE_CYCLES 256       // the sound Z80 at 4 MHz
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define VBLANK_LINE 240
#define YM_CLOCK 4000000
#define SND_IRQ_CYCLES 512        // (8 MHz / 2 / 512 at 4 MHz)

enum { M_GALIVAN, M_DANGARJ, M_NINJEMAK, M_YOUMAB };

typedef struct { float b0, b1, b2, a1, a2, x1, x2, y1, y2; } biquad;

// ---- configuration ----
static int s_m, s_ninja_video, s_ninja_tiles, s_prot, s_nb, s_nbanks;
static uint32_t s_spr_len, s_spr_base, s_bg_base, s_npens;
static uint8_t *s_rom, *s_zrom, *s_bgrom, *s_prom, *s_sprpal, *s_protrom, *s_nbrom, *s_xrom;
static uint32_t s_rom_size, s_zrom_size, s_bgrom_size, s_prom_size, s_sprpal_size, s_protrom_size, s_nbrom_size, s_xrom_size;
static rbx_gfx s_gch, s_gbg, s_gspr;
static uint32_t s_pal[0x1200];
static int s_port[6];
static z80 s_main, s_snd;
static const uint8_t *s_mmap[256], *s_zmap[256];
static float *s_mix;
static int s_mix_n, s_mix_cap;
static const uint8_t s_zero_page[256];

// ---- state ----
static struct {
	uint8_t ram[0x2000];        // e000-ffff (sprite RAM at e000)
	uint8_t vram[0x800];        // d800-dfff (write only: reads see the ROM bank)
	uint8_t zram[0x800];
	uint8_t sprbuf[0x200];
	uint8_t scrollx[2], scrolly[2], layers;   // galivan
	uint16_t nscrollx, nscrolly;               // ninjemak (from the NB1414M4) / youmab (serial)
	uint8_t dispdisable, flip, bank, xbank, latch, dac[2];
	uint8_t shift_scroll;
	uint32_t shift_val, rand;
	int main_irq, snd_irq;
	uint32_t frame;
	nb1412m2_t prot;
	nb1414m4_t nb;
	unsigned long main_end, z_end, snd_next_irq;
	biquad filt[3];   // YM, DAC 1, DAC 2
	uint8_t state_end;
} *t;

static struct {
	uint8_t vram[0x800], spr[0x200];
	uint16_t sx, sy;
	uint8_t layers, dispdisable, flip;
} *s_snap;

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
	if (a < 0xc000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0xc800) return t->zram[a - 0xc000];
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800) t->zram[a - 0xc000] = v;
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 4) {   // soundlatch_clear_r
		t->latch = 0;
		return 0;
	}
	if (port == 6) return t->latch;
	return 0;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port <= 1) rbx_ym_write(0, port, v);
	else if (port == 2 || port == 3) t->dac[port - 2] = v;
}

static void sound_line(void)
{
	t->z_end += SND_LINE_CYCLES;   // (an absolute target: no drift from the overshoot)
	while ((long)(s_snd.cyc - t->z_end) < 0) {   // (the periodic interrupt every 512 cycles, held until taken)
		if ((long)(s_snd.cyc - t->snd_next_irq) >= 0) {
			t->snd_irq = 1;
			t->snd_next_irq += SND_IRQ_CYCLES;
		}
		const unsigned long stop = (long)(t->snd_next_irq - t->z_end) < 0 ? t->snd_next_irq : t->z_end;
		z80_run(&s_snd, stop, &t->snd_irq, 1);
	}
	static int32_t tmp[64];
	memset(tmp, 0, sizeof(tmp));   // (rbx_ym_advance adds to it)
	int n = rbx_ym_advance(0, SND_LINE_CYCLES, tmp, 64);
	if (s_mix_n + n > s_mix_cap)
		n = s_mix_cap - s_mix_n;
	// YM 0.4922, DAC 1 0.2095, DAC 2 0.2983 (8-bit R2R, 0x80 the middle), each through its low pass
	const float d1 = (float)((int)t->dac[0] - 0x80) * 256.0f * 0.2095f, d2 = (float)((int)t->dac[1] - 0x80) * 256.0f * 0.2983f;
	for (int i = 0; i < n; i++)
		s_mix[s_mix_n + i] = biquad_step(&t->filt[0], (float)tmp[i] * 0.4922f) + biquad_step(&t->filt[1], d1) +
		                     biquad_step(&t->filt[2], d2);
	s_mix_n += n;
}

// ---- main CPU ----
static void set_banks(void)
{
	const uint8_t *b = s_rom + 0x10000 + (uint32_t)t->bank * 0x2000;
	for (int p = 0; p < 0x20; p++)
		s_mmap[0xc0 + p] = b + p * 256;
	if (s_m == M_YOUMAB)
		for (int p = 0; p < 0x40; p++)
			s_mmap[0x80 + p] = s_xrom + (uint32_t)t->xbank * 0x4000 + p * 256;
}

static void build_map(void)
{
	memset(s_mmap, 0, sizeof(s_mmap));
	for (int p = 0; p < 0xc0; p++)
		s_mmap[p] = s_rom + p * 256;
	for (int p = 0; p < 0x20; p++)
		s_mmap[0xe0 + p] = t->ram + p * 256;
	set_banks();
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_mmap[a >> 8];
	return p ? p[a & 0xff] : 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000)
		t->ram[a - 0xe000] = v;
	else if (a >= 0xd800 && a < 0xe000 && !(s_m == M_YOUMAB && a < 0xd820))
		t->vram[a - 0xd800] = v;
}

static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0; }

static uint8_t main_in(z80 *z, uint8_t p)
{
	(void)z;
	if (s_ninja_video && s_m != M_GALIVAN) {   // ninjemak io_map (youmab: and 0x8a)
		if (p >= 0x80 && p <= 0x85)
			return port(p - 0x80);
		if (s_m == M_YOUMAB && p == 0x8a) {   // (machine().rand(): any value)
			t->rand = t->rand * 1103515245u + 12345u;
			return (uint8_t)(t->rand >> 16);
		}
		return 0;
	}
	if (p <= 4)
		return port(p);
	if (p == 0xc0)   // io_port_c0_r (dangar resets if it differs)
		return 0x58;
	if (s_prot && p == 0x80)
		return nb1412m2_data_r(&t->prot, s_protrom, s_protrom_size);
	return 0;
}

static void main_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_ninja_video && s_m != M_GALIVAN) {
		switch (p) {
		case 0x80:   // gfxbank_w: flip, background disable, ROM bank
			t->flip = (v & 0x04) != 0;
			t->dispdisable = v & 0x10;
			t->bank = (uint8_t)(((v & 0xc0) >> 6) % s_nbanks);
			set_banks();
			break;
		case 0x81: break;
		case 0x82:   // youmab extra_bank_w
			if (s_m == M_YOUMAB && (v == 0xff || v == 0x00)) {
				t->xbank = v ? 1 : 0;
				set_banks();
			}
			break;
		case 0x84:   // youmab: the scroll through a serial port
			if (s_m == M_YOUMAB && t->shift_scroll < 32) {
				t->shift_val &= ~(1u << t->shift_scroll);
				t->shift_val |= (uint32_t)((v & 0x80) >> 7) << t->shift_scroll;
				t->shift_scroll++;
			}
			break;
		case 0x85: t->latch = (uint8_t)(((v & 0x7f) << 1) | 1); break;   // sound_command_w
		case 0x86:
			if (s_m == M_YOUMAB) {   // _86_w: latch the scroll
				t->nscrolly = (uint16_t)(t->shift_val & 0x0003ff);
				t->nscrollx = (uint16_t)((t->shift_val & 0x7ffc00) >> 10);
				t->shift_val = 0;
				t->shift_scroll = 0;
			} else if (s_nb)   // blit_trigger_w
				nb1414m4_exec(&t->nb, (uint16_t)(t->vram[0] << 8 | t->vram[1]), t->vram, 0x7ff, s_nbrom, s_nbrom_size, t->frame,
				              &t->nscrollx, &t->nscrolly);
			break;
		case 0x87: t->main_irq = 0; break;   // vblank_ack_w
		default: break;
		}
		return;
	}
	switch (p) {
	case 0x40:   // gfxbank_w: flip, ROM bank
		t->flip = (v & 0x04) != 0;
		t->bank = (uint8_t)((v & 0x80) >> 7);
		set_banks();
		break;
	case 0x41: case 0x42:   // scrollx_w
		if (p == 0x42)
			t->layers = v & 0xe0;
		t->scrollx[p - 0x41] = v;
		break;
	case 0x43: case 0x44: t->scrolly[p - 0x43] = v; break;
	case 0x45: t->latch = (uint8_t)(((v & 0x7f) << 1) | 1); break;
	case 0x47: t->main_irq = 0; break;
	case 0x80: if (s_prot) nb1412m2_data_w(&t->prot, v); break;
	case 0x81: if (s_prot) nb1412m2_command_w(&t->prot, v); break;
	default: break;
	}
}

// ---- video ----
static void make_palette(void)
{
	uint32_t rgb[256];
	for (int i = 0; i < 256; i++) {
		const uint32_t r = (s_prom[i] & 15) * 17, g = (s_prom[i + 0x100] & 15) * 17, b = (s_prom[i + 0x200] & 15) * 17;
		rgb[i] = r << 16 | g << 8 | b;
	}
	const uint8_t *lut = s_prom + 0x300;
	if (!s_ninja_video)   // galivan palette (ninjemat too): characters 0-0x3f in banks
		for (int i = 0; i < 0x100; i++)
			s_pal[i] = rgb[(i & 0x0f) | ((i >> ((i & 0x08) ? 2 : 0)) & 0x30)];
	else
		for (int i = 0; i < 0x80; i++)
			s_pal[i] = rgb[i];
	for (int i = 0; i < 0x100; i++)   // background tiles: 0xc0-0xff in four banks
		s_pal[s_bg_base + i] = rgb[0xc0 | (i & 0x0f) | ((i >> ((i & 0x08) ? 2 : 0)) & 0x30)];
	for (int i = 0; i < 0x1000; i++) {   // sprites: 0x80-0xbf through the lookup PROM
		const int i_swapped = ((i & 0x0f) << 8) | ((i & 0xff0) >> 4);
		s_pal[s_spr_base + i_swapped] = rgb[0x80 | ((i << ((i & 0x80) ? 2 : 4)) & 0x30) | (lut[i >> 4] & 0x0f)];
	}
}

static void fill(uint16_t pen)
{
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = pen;
	}
}

static void draw_bg(void)
{
	const uint32_t sx = s_snap->sx, sy = s_snap->sy;
	const uint32_t wmask = s_ninja_tiles ? 8191 : 2047, hmask = s_ninja_tiles ? 511 : 2047;
	for (int vy = 0; vy < VIS_H; vy++) {
		const uint32_t ty = ((uint32_t)(vy + VIS_Y0) + sy) & hmask, row = ty >> 4, py = ty & 15;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		int vx = 0;
		while (vx < VIS_W) {
			const uint32_t tx = ((uint32_t)vx + sx) & wmask;
			int n = 16 - (int)(tx & 15);
			if (n > VIS_W - vx)
				n = VIS_W - vx;
			uint32_t idx, color;
			uint8_t attr;
			if (s_ninja_tiles) {   // TILEMAP_SCAN_COLS 512 x 32
				idx = (tx >> 4) * 32 + row;
				attr = s_bgrom[(idx + 0x4000) % s_bgrom_size];
				color = (uint32_t)(((attr & 0x60) >> 3) | ((attr & 0x0c) >> 2));
			} else {   // TILEMAP_SCAN_ROWS 128 x 128
				idx = row * 128 + (tx >> 4);
				attr = s_bgrom[(idx + 0x4000) % s_bgrom_size];
				color = (uint32_t)((attr & 0x78) >> 3);
			}
			const uint32_t code = s_bgrom[idx % s_bgrom_size] | (uint32_t)(attr & 0x03) << 8;
			const uint8_t *src = s_gbg.pix + rbx_wrap(code, s_gbg.count) * 256 + py * 16 + (tx & 15);
			const uint16_t base = (uint16_t)(s_bg_base + 16 * color);
			for (int i = 0; i < n; i++)
				d[vx + i] = (uint16_t)(base + src[i]);
			vx += n;
		}
	}
}

static void draw_tx(void)
{
	const uint8_t *v = s_snap->vram;
	for (int vy = 0; vy < VIS_H; vy++) {
		const int ty = vy + VIS_Y0;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		for (int col = 0; col < 32; col++) {
			uint32_t idx = (uint32_t)(col * 32 + (ty >> 3)), code, color;   // TILEMAP_SCAN_COLS 32 x 32
			if (s_ninja_tiles) {
				if (idx < 0x12)   // (the NB1414M4 parameters not drawn: tile 0x12 instead)
					idx = 0x12;
				const uint8_t attr = v[idx + 0x400];
				code = v[idx] | (uint32_t)(attr & 0x03) << 8;
				color = (uint32_t)((attr & 0x1c) >> 2);
			} else {
				const uint8_t attr = v[idx + 0x400];
				code = v[idx] | (uint32_t)(attr & 0x01) << 8;
				color = (uint32_t)((attr & 0x78) >> 3);
			}
			const uint8_t *src = s_gch.pix + rbx_wrap(code, s_gch.count) * 64 + (ty & 7) * 8;
			const uint16_t base = (uint16_t)(16 * color);
			for (int i = 0; i < 8; i++)
				if (src[i] != 15)
					d[col * 8 + i] = (uint16_t)(base + src[i]);
		}
	}
}

static void draw_sprites(void)
{
	const uint8_t *spr = s_snap->spr;
	for (uint32_t offs = 0; offs < s_spr_len; offs += 4) {
		const int attr = spr[offs + 2];
		const int color = (attr & 0x3c) >> 2;
		const int flipx = (attr & 0x40) != 0, flipy = (attr & 0x80) != 0;
		const int sx = (spr[offs + 3] - 0x80) + 256 * (attr & 0x01);
		const int sy = 240 - spr[offs] - VIS_Y0;
		const uint32_t code = spr[offs + 1] + (uint32_t)((attr & 0x06) << 7);
		const uint32_t c = (uint32_t)(color + 16 * (s_sprpal[(code >> 2) % s_sprpal_size] & 0x0f)) & 0xff;
		const int x0 = sx < 0 ? -sx : 0, x1 = sx + 16 > VIS_W ? VIS_W - sx : 16;
		const int y0 = sy < 0 ? -sy : 0, y1 = sy + 16 > VIS_H ? VIS_H - sy : 16;
		if (x0 >= x1 || y0 >= y1)
			continue;
		const uint8_t *g = s_gspr.pix + rbx_wrap(code, s_gspr.count) * 256;
		const uint16_t base = (uint16_t)(s_spr_base + 16 * c);
		for (int y = y0; y < y1; y++) {
			const uint8_t *row = g + (flipy ? 15 - y : y) * 16;
			uint16_t *d = rbx_video.bitmap + (sy + y) * rbx_video.pitch + sx;
			for (int x = x0; x < x1; x++) {
				const uint8_t px = row[flipx ? 15 - x : x];
				if (px != 15)
					d[x] = (uint16_t)(base + px);
			}
		}
	}
}

static void flip_bitmap(void)
{
	for (int y = 0; y < VIS_H / 2; y++) {
		uint16_t *a = rbx_video.bitmap + y * rbx_video.pitch, *b = rbx_video.bitmap + (VIS_H - 1 - y) * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t v = a[x];
			a[x] = b[VIS_W - 1 - x];
			b[VIS_W - 1 - x] = v;
		}
	}
}

static void gv_render(void)
{
	memcpy(rbx_video.palette, s_pal, s_npens * sizeof(uint32_t));
	if (s_ninja_video) {   // ninjemak screen_update
		if (s_snap->dispdisable)
			fill(0);
		else
			draw_bg();
		draw_sprites();
		draw_tx();
	} else {   // galivan screen_update (ninjemat: with the Ninja Emaki tilemaps)
		const uint8_t layers = s_snap->layers;
		if (layers & 0x40)
			fill(0);
		else
			draw_bg();
		if (layers & 0x20) {
			if (!(layers & 0x80))
				draw_tx();
			draw_sprites();
		} else {
			draw_sprites();
			if (!(layers & 0x80))
				draw_tx();
		}
	}
	if (s_snap->flip)   // (flip_screen: the whole 256 x 256 screen turned, the visible area is centred)
		flip_bitmap();
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->vram, sizeof(s_snap->vram));
	memcpy(s_snap->spr, t->sprbuf, sizeof(s_snap->spr));
	if (s_ninja_video) {
		s_snap->sx = t->nscrollx;
		s_snap->sy = t->nscrolly;
	} else {
		s_snap->sx = (uint16_t)(t->scrollx[0] + 256 * (t->scrollx[1] & 0x07));
		s_snap->sy = (uint16_t)(t->scrolly[0] + 256 * (t->scrolly[1] & 0x07));
	}
	s_snap->layers = t->layers;
	s_snap->dispdisable = t->dispdisable;
	s_snap->flip = t->flip;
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

static void gv_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->dac[0] = t->dac[1] = 0x80;
	t->rand = 0x1234567;
	t->frame = 0xffffffffu;   // (MAME's first vblank end is in the second frame: frame k counts k - 1 from its line 16)
	const double rate = rbx_ym_rate(0);
	biquad_sk_lowpass(&t->filt[0], 4700, 4700, 3.3e-9, 1.0e-9, rate);   // R15, R14, C9, C11
	biquad_sk_lowpass(&t->filt[1], 10000, 10000, 10e-9, 4.7e-9, rate);  // R11, R10, C7, C17
	biquad_sk_lowpass(&t->filt[2], 10000, 10000, 10e-9, 4.7e-9, rate);  // R13, R12, C8, C18
	nb1412m2_reset(&t->prot);
	nb1414m4_reset(&t->nb);
	build_map();
	z_setup(&s_main, main_read, main_write, main_in, main_out, s_mmap);
	z_setup(&s_snd, snd_read, snd_write, snd_in, snd_out, s_zmap);
	t->snd_next_irq = SND_IRQ_CYCLES;
	rbx_ym_reset(0);
	s_mix_n = 0;
}

static void gv_exit(void);

static int gv_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_m = !strcmp(g->machine, "dangarj") ? M_DANGARJ : !strcmp(g->machine, "ninjemak") ? M_NINJEMAK :
	      !strcmp(g->machine, "youmab") ? M_YOUMAB : M_GALIVAN;
	s_ninja_video = s_m == M_NINJEMAK || s_m == M_YOUMAB;
	// ninjemat: the galivan machine with the ninjemak_state class (its tilemaps and four ROM banks)
	s_ninja_tiles = s_ninja_video || !strcmp(g->set, "ninjemat");
	s_prot = s_m == M_DANGARJ;
	s_nb = s_m == M_NINJEMAK;
	s_nbanks = s_ninja_tiles ? 4 : 2;
	s_spr_len = s_ninja_video ? 0x200 : 0x100;
	s_bg_base = s_ninja_video ? 0x80 : 0x100;
	s_spr_base = s_ninja_video ? 0x180 : 0x200;
	s_npens = s_spr_base + 0x1000;

	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_bgrom = rbx_region("bgtiles", &s_bgrom_size);
	s_prom = rbx_region("proms", &s_prom_size);
	s_sprpal = rbx_region("sprpalbank_prom", &s_sprpal_size);
	s_protrom = s_prot ? rbx_region("prot_chip", &s_protrom_size) : NULL;
	s_nbrom = s_nb ? rbx_region("nb1414m4", &s_nbrom_size) : NULL;
	s_xrom = s_m == M_YOUMAB ? rbx_region("extra_banked_rom", &s_xrom_size) : NULL;
	uint32_t cs, ts, ss;
	const uint8_t *cr = rbx_region("chars", &cs), *tr = rbx_region("tiles", &ts), *sr = rbx_region("sprites", &ss);
	if (!s_rom || s_rom_size < 0x10000 + (uint32_t)s_nbanks * 0x2000 || !s_zrom || !s_bgrom || !s_bgrom_size || !s_prom ||
	    s_prom_size < 0x400 || !s_sprpal || !s_sprpal_size || (s_prot && !s_protrom) || (s_nb && !s_nbrom) ||
	    (s_m == M_YOUMAB && (!s_xrom || s_xrom_size < 0x8000)) || !cr || !tr || !sr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	{
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static uint32_t x8[8], y8[8], x16[16], y16[16], xs[16], ys[16];
		for (int i = 0; i < 8; i++) {   // gfx_8x8x4_packed_lsb
			x8[i] = (uint32_t)((i ^ 1) * 4);
			y8[i] = (uint32_t)i * 32;
		}
		for (int i = 0; i < 16; i++) {   // gfx_16x16x4_packed_lsb, spritelayout (RGN_FRAC(1, 2) halves)
			x16[i] = (uint32_t)((i ^ 1) * 4);
			y16[i] = (uint32_t)i * 64;
			xs[i] = (uint32_t)(((i >> 2) * 8) + ((i & 1) ? 0 : 4)) + ((i & 2) ? ss / 2 * 8 : 0);
			ys[i] = (uint32_t)i * 32;
		}
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 8 * 32 }, l16 = { 16, 16, 4, pl, x16, y16, 16 * 64 };
		const rbx_gfx_layout ls = { 16, 16, 4, pl, xs, ys, 64 * 8 };
		if (rbx_gfx_decode(&s_gch, &l8, cr, cs) || rbx_gfx_decode(&s_gbg, &l16, tr, ts) || rbx_gfx_decode(&s_gspr, &ls, sr, ss / 2)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			gv_exit();
			return -1;
		}
	}
	make_palette();
	s_snap = calloc(1, sizeof(*s_snap));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3526;
	yc.clock = YM_CLOCK;
	yc.gain[0] = 256;   // (the board mixes the raw output)
	if (!s_snap || rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		gv_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (float *)calloc((size_t)s_mix_cap, sizeof(float));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, (int)s_npens)) {
		rbx_fail("%s: out of memory", g->set);
		gv_exit();
		return -1;
	}
	memset(s_zmap, 0, sizeof(s_zmap));
	for (uint32_t p = 0; p < 0xc0 && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (uint32_t p = 0xc0; p < 0xc8; p++)
		s_zmap[p] = t->zram + (p * 256 - 0xc000);
	for (uint32_t p = 0xc8; p < 0x100; p++)   // (unmapped: 0)
		s_zmap[p] = s_zero_page;
	static const char *const names[6] = { "P1", "P2", "SYSTEM", "SERVICE", "DSW1", "DSW2" };
	static const char *const names_gv[6] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2", "" };
	const int ninja_io = s_ninja_video;
	for (int i = 0; i < 6; i++) {
		const char *n = ninja_io ? names[i] : names_gv[i];
		s_port[i] = n[0] ? rbx_port_find(n) : -1;
	}
	gv_reset();
	return 0;
}

static void gv_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gch);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static void gv_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			vblank_capture();   // (the screen is drawn before the vblank callbacks: the sprites of the last copy)
			memcpy(t->sprbuf, t->ram, s_spr_len);   // (buffered sprite RAM, vblank_copy_rising)
			t->main_irq = 1;   // irq0_line_assert
		}
		if (line == VIS_Y0)   // (the screen's frame number counts at the end of vblank: the first visible line)
			t->frame++;
		t->main_end += LINE_CYCLES;   // (an absolute target: no drift from the overshoot)
		z80_run(&s_main, t->main_end, &t->main_irq, 0);
		if (s_prot)
			nb1412m2_advance(&t->prot, SND_LINE_CYCLES);   // (the chip at 8 MHz / 2)
		sound_line();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put((int32_t)s_mix[i]);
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

static int gv_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "gv", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "gv_main", &s_main, load, main_read, main_write, main_in, main_out, s_mmap);
	rc |= z_state(ctx, "gv_snd", &s_snd, load, snd_read, snd_write, snd_in, snd_out, s_zmap);
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load)
		build_map();   // (the banks' pages)
	return rc ? -1 : 0;
}

static int gv_save(void *ctx) { return gv_state(ctx, 0); }
static int gv_load(void *ctx) { return gv_state(ctx, 1); }
static int gv_supported(const char *machine)
{
	return !strcmp(machine, "galivan") || !strcmp(machine, "dangarj") || !strcmp(machine, "ninjemak") ||
	       !strcmp(machine, "youmab");
}

const rbx_driver rbx_drv_galivan = { "Nichibutsu Galivan", gv_init, gv_exit, gv_reset, gv_frame, gv_save, gv_load,
                                     gv_supported, gv_render, NULL };
