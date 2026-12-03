/*  Nichibutsu Crazy Climber hardware and its relatives. Ported from MAME src/mame/nichibutsu/cclimber.cpp
    (BSD-3-Clause, copyright-holders: Nicola Salmoria), with the sample player of src/mame/shared/cclimber_a.cpp
    (sound/cclimber_snd.h) and MAME's compute_resistor_weights (src/lib/util/resnet.cpp, BSD-3-Clause, Couriersud).
    Crazy Climber (opcodes decrypted by a PROM), Crazy Kong / Part II and their bootlegs, River Patrol / Silver Land,
    Cannon Ball bootlegs: a Z80 at 3.072 MHz (NMI at vblank when enabled), a 32 x 32 playfield of 8x8 2 bpp tiles
    with a scroll per column, eight 16x16 sprites, the 128x128 "big sprite" tilemap; sound: an AY-3-8910 at 1.536 MHz
    and the sample player. Swimmer / Guzzler / Au (Tehkan): 3 bpp graphics, a Z80 sound CPU with two AY-3-8910s.
    Yamato (Sega 315-5018 Z80): a colour gradient behind; a Z80 sound CPU with two AYs. Top Roller (315-5018, ROM
    banks): a background tilemap.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/segacrpt.h"
#include "../../sound/ay8910.h"
#include "../../sound/cclimber_snd.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define VIS_Y0 16
#define VIS_H 224
#define VIS_W 256
#define VBLANK_LINE 240

enum { M_CCLIMBER, M_CKONGB, M_RPATROL, M_CANNONB, M_SWIMMER, M_GUZZLER, M_AU, M_YAMATO, M_TOPROLLR };

// ---- configuration ----
static int s_m, s_has_cc, s_has_snd, s_nay, s_bpp3;
static uint32_t s_frame_mhz, s_cpu_clock, s_snd_clock, s_ay_clock, s_rate, s_cc_per_sample;
static uint8_t *s_rom, *s_zrom, *s_samples, *s_ops, *s_user1, *s_user1_ops, *s_gradient;
static uint32_t s_rom_size, s_zrom_size;
static rbx_gfx s_gchar, s_gspr, s_gbig, s_gbg;
static uint32_t s_pal[0x140];
static int s_npal;
static int s_port[5], s_dsw2;
static uint8_t s_cover[5];   // (the bits the port's fields cover: MAME reads the others as 0)
static z80 s_main, s_snd;
static const uint8_t *s_mmap[256], *s_zmap[256];
static ay8910_t s_ay[2];

// ---- state ----
static struct {
	uint8_t ram[0x1000];       // 6000-6bff (Crazy Kong, Yamato 6000-6fff), swimmer 8000-87ff
	uint8_t ram2[0x400];       // 8000-83ff
	uint8_t ram3[0x800];       // guzzler / au c000-c7ff; 8900-8bff
	uint8_t big[0x100];        // 8800-88ff
	uint8_t video[0x400];      // 9000-93ff
	uint8_t r98[0x400];        // 9800-9bff: column scroll, sprites, big sprite control (toprollr: to 99ff)
	uint8_t color[0x400];      // 9c00-9fff
	uint8_t bgv[0x400], bgc[0x400];   // toprollr 8c00-8fff, 9400-97ff
	uint8_t zram[0x400];
	uint8_t au_pal[0x80];
	uint8_t latch, bgcolor, soundlatch, soundlatch2, snd_nmi_line;
	int main_nmi_pending, snd_irq;
	uint8_t bank;
	cc_snd_t cc;
	uint64_t cpu_frac, snd_frac, ay_frac;
	uint32_t snd_nmi_cnt;
	uint8_t state_end;
} *t;

static struct {
	uint8_t big[0x100], video[0x400], r98[0x400], color[0x400], bgv[0x400], bgc[0x400], au_pal[0x80];
	uint8_t latch, bgcolor;
} *s_snap;
static uint8_t s_op64[0x10000];   // the opcode space (decrypted parts)

#define LATCH(n) ((t->latch >> (n)) & 1)

static uint8_t z_in_none(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out_none(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- the main CPU ----
static uint8_t port8(int i)
{
	if (i < 0 || s_port[i] < 0)
		return 0xff;
	uint8_t v = (uint8_t)(rbx_port_read(s_port[i]) & s_cover[i]);
	if (s_m == M_YAMATO && i < 2) {   // (P1 / P2 bits 0-1: PORT_CONDITION on DSW2, read 0 while off)
		const uint32_t d = s_dsw2 >= 0 ? rbx_port_read(s_dsw2) : 0;
		const int sh = i ? 2 : 0;
		if (!((d >> sh) & 1)) v &= (uint8_t)~1;
		if (!((d >> (sh + 1)) & 1)) v &= (uint8_t)~2;
	}
	return v;
}

static void set_bank(void)   // toprollr_rombank_w
{
	const uint8_t b = (t->latch >> 5) & 3;
	if (b > 2)
		return;
	t->bank = b;
	for (int p = 0; p < 0x60; p++)
		s_mmap[p] = s_user1 + b * 0x6000 + p * 256;
	memcpy(s_op64, s_user1_ops + b * 0x6000, 0x6000);
}

static void latch_w(int bit, uint8_t v)   // LS259
{
	const uint8_t old = t->latch;
	t->latch = (uint8_t)((t->latch & ~(1 << bit)) | ((v & 1) << bit));
	if (s_m == M_CANNONB && bit == 1)   // (Q1: both flips)
		t->latch = (uint8_t)((t->latch & ~6) | ((v & 1) ? 6 : 0));
	if (s_has_cc && bit == 4)   // (7J: the sample trigger)
		cc_snd_trigger(&t->cc, v & 1);
	if (s_m == M_TOPROLLR && (bit == 5 || bit == 6) && ((old ^ t->latch) & 0x60))
		set_bank();
}

static int nmi_mask(void) { return LATCH(0) || (s_m == M_CKONGB && LATCH(3)); }

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (s_m == M_SWIMMER || s_m == M_GUZZLER || s_m == M_AU) {
		if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0;
		if (a < 0x8800) return t->ram[a - 0x8000];
		if (a < 0x9000) return t->big[a & 0xff];
		if (a < 0x9800) return t->video[a & 0x3ff];
		if (a < 0x9c00) return t->r98[a & 0x3ff];
		if (a < 0xa000) return t->color[a & 0x3ff];
		if (a < 0xa800) return port8(1);   // P2
		if (a < 0xb000) return port8(0);   // P1
		if (a < 0xb800) return port8(2);
		if (a < 0xc000) return port8(3);
		if (a < 0xc800 && s_m != M_SWIMMER) return t->ram3[a - 0xc000];
		if (a >= 0xe000 && s_m == M_GUZZLER) return a < s_rom_size ? s_rom[a] : 0;
		return 0;
	}
	if (s_m == M_TOPROLLR) {
		if (a < 0x6000) return s_mmap[a >> 8][a & 0xff];
		if (a >= 0xc000) return s_rom[a];
	} else if (a < 0x6000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x6c00 || (s_m == M_YAMATO && a < 0x7000)) return t->ram[a - 0x6000];
	if (s_m == M_YAMATO && a < 0x8000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x8000 && a < 0x8400 && s_m != M_YAMATO && s_m != M_TOPROLLR) return t->ram2[a - 0x8000];
	if (a >= 0x8800 && a < 0x8900) return s_m == M_CANNONB ? 0 : t->big[a & 0xff];
	if (a >= 0x8900 && a < 0x8c00) return t->ram3[a - 0x8900];
	if (s_m == M_TOPROLLR) {
		if (a >= 0x8c00 && a < 0x9000) return t->bgv[a & 0x3ff];
		if (a >= 0x9000 && a < 0x9400) return t->video[a & 0x3ff];
		if (a >= 0x9400 && a < 0x9800) return t->bgc[a & 0x3ff];
	} else if (a >= 0x9000 && a < 0x9800)
		return t->video[a & 0x3ff];
	if (a >= 0x9800 && a < 0x9c00) return t->r98[a & 0x3ff];
	if (a >= 0x9c00 && a < 0xa000) return t->color[a & 0x3ff];
	if (a >= 0xa000 && a < 0xc000) {
		const int mir = s_m == M_YAMATO;
		if (!mir && (a & 0x7ff)) return 0;
		return port8((a - 0xa000) >> 11);   // P1, P2, DSW(1), SYSTEM
	}
	return 0;
}

static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m == M_SWIMMER || s_m == M_GUZZLER || s_m == M_AU) {
		if (a < 0x8000) return;
		if (a < 0x8800) t->ram[a - 0x8000] = v;
		else if (a < 0x9000) t->big[a & 0xff] = v;
		else if (a < 0x9800) t->video[a & 0x3ff] = v;
		else if (a < 0x9c00) t->r98[a & 0x3ff] = v;
		else if (a < 0xa000) {   // (A5 not connected)
			t->color[(a & 0x3ff) & ~0x20] = v;
			t->color[(a & 0x3ff) | 0x20] = v;
		} else if (a < 0xa008) latch_w(a & 7, v);
		else if (a >= 0xa800 && a < 0xb000) {   // the sound latch: the sound CPU's IRQ
			t->soundlatch = v;
			t->snd_irq = 1;
		} else if (a >= 0xb800 && a < 0xc000) {
			if (s_m == M_AU) {
				t->au_pal[a & 0x7f] = v;
			} else
				t->bgcolor = v;
		} else if (a >= 0xc000 && a < 0xc800 && s_m != M_SWIMMER)
			t->ram3[a - 0xc000] = v;
		return;
	}
	if (a < 0x6000) {
		if (s_m == M_CANNONB && a >= 0x5045 && a < 0x5060) return;
		return;
	}
	if (a < 0x6c00 || (s_m == M_YAMATO && a < 0x7000)) { t->ram[a - 0x6000] = v; return; }
	if (a >= 0x8000 && a < 0x8400 && s_m != M_YAMATO && s_m != M_TOPROLLR) { t->ram2[a - 0x8000] = v; return; }
	if (a >= 0x8800 && a < 0x8900) { t->big[a & 0xff] = v; return; }
	if (a >= 0x8900 && a < 0x8c00) { t->ram3[a - 0x8900] = v; return; }
	if (s_m == M_TOPROLLR) {
		if (a >= 0x8c00 && a < 0x9000) { t->bgv[a & 0x3ff] = v; return; }
		if (a >= 0x9000 && a < 0x9400) { t->video[a & 0x3ff] = v; return; }
		if (a >= 0x9400 && a < 0x9800) { t->bgc[a & 0x3ff] = v; return; }
	} else if (a >= 0x9000 && a < 0x9800) { t->video[a & 0x3ff] = v; return; }
	if (a >= 0x9800 && a < 0x9c00) { t->r98[a & 0x3ff] = v; return; }
	if (a >= 0x9c00 && a < 0xa000) {
		t->color[(a & 0x3ff) & ~0x20] = v;
		t->color[(a & 0x3ff) | 0x20] = v;
		return;
	}
	if (a >= 0xa000 && a < 0xa008) { latch_w(a & 7, v); return; }
	if (s_has_cc && a == 0xa800) { cc_snd_rate_w(&t->cc, v); return; }
	if (s_has_cc && a == 0xb000) { cc_snd_volume_w(&t->cc, v); return; }
}

static uint8_t main_in(z80 *z, uint8_t port)
{
	(void)z;
	if (s_m != M_YAMATO && port == 0x0c) return ay8910_data_r(&s_ay[0]);
	return 0xff;
}
static void main_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (s_m == M_YAMATO) {
		if (port == 0x00) t->soundlatch = v;
		else if (port == 0x01) t->soundlatch2 = v;
		return;
	}
	if (port == 0x08 || port == 0x09) ay8910_write(&s_ay[0], port & 1, v);
}

// ---- the sound CPU (swimmer / au, yamato) ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (s_m == M_YAMATO) {
		if (a < 0x0800) return a < s_zrom_size ? s_zrom[a] : 0;
		if (a >= 0x5000 && a < 0x5400) return t->zram[a - 0x5000];
		return 0;
	}
	if (a < 0x1000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a >= 0x2000 && a < 0x3000) return t->zram[a & 0x3ff];
	if (a >= 0x3000 && a < 0x4000) {   // soundlatch_read_and_clear
		const uint8_t r = t->soundlatch;
		t->soundlatch = 0;
		return r;
	}
	if (a >= 0x4000 && a < 0x5000) {   // sound_nmi_clear_r
		t->snd_nmi_line = 0;
		return 0xff;
	}
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m == M_YAMATO) {
		if (a >= 0x5000 && a < 0x5400) t->zram[a - 0x5000] = v;
		return;
	}
	if (a >= 0x2000 && a < 0x3000) t->zram[a & 0x3ff] = v;
	else if (a >= 0x4000 && a < 0x5000) t->snd_nmi_line = 0;
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	if (s_m == M_YAMATO) {
		if (port == 0x04) return t->soundlatch;
		if (port == 0x08) return t->soundlatch2;
	}
	return 0xff;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (s_m == M_YAMATO) {   // address_data_w
		if (port <= 3) ay8910_write(&s_ay[port >> 1], port & 1, v);
		return;
	}
	if (port == 0x00 || port == 0x80) ay8910_data_w(&s_ay[port >> 7], v);      // data_address_w
	else if (port == 0x01 || port == 0x81) ay8910_address_w(&s_ay[port >> 7], v);
}

static void snd_nmi_assert(void)   // (nmi_line_assert: the edge only when the line was low)
{
	if (!t->snd_nmi_line)
		z80_gen_nmi(&s_snd);
	t->snd_nmi_line = 1;
}

static void cc_port_a(void *u, uint8_t v) { (void)u; cc_snd_start_w(&t->cc, v); }
static void cc_port_b(void *u, uint8_t v) { (void)u; cc_snd_loop_w(&t->cc, v); }

// ---- video ----
static uint32_t rgb3(int r, int g, int b) { return (uint32_t)r << 16 | (uint32_t)g << 8 | (uint32_t)b; }

static void res_weights(int n1, const int *r1, double *w1, int n2, const int *r2, double *w2)
{	// compute_resistor_weights(0, 255, -1.0, ...) without pull-ups / -downs
	const int cnt[2] = { n1, n2 };
	const int *rs[2] = { r1, r2 };
	double *ws[2] = { w1, w2 };
	double max = 0.0;
	for (int i = 0; i < 2; i++) {
		double sum = 0.0;
		for (int n = 0; n < cnt[i]; n++) {
			double R0 = 1.0 / 1e12, R1 = 1.0 / 1e12;
			for (int j = 0; j < cnt[i]; j++) {
				if (j == n)
					R1 += 1.0 / rs[i][j];
				else
					R0 += 1.0 / rs[i][j];
			}
			R0 = 1.0 / R0;
			R1 = 1.0 / R1;
			double v = 255.0 * R0 / (R1 + R0);
			if (v < 0) v = 0;
			if (v > 255) v = 255;
			ws[i][n] = v;
			sum += v;
		}
		if (sum > max)
			max = sum;
	}
	const double scale = 255.0 / max;
	for (int i = 0; i < 2; i++)
		for (int n = 0; n < cnt[i]; n++)
			ws[i][n] *= scale;
}

static void build_palette(const uint8_t *prom, uint32_t psize)
{
	memset(s_pal, 0, sizeof(s_pal));
	if (s_m == M_SWIMMER || s_m == M_GUZZLER) {
		for (int i = 0; i < 0x100; i++) {
			const uint8_t a = prom[i], b = prom[0x100 + i];
			const int r = 0x20 * (a & 1) + 0x40 * ((a >> 1) & 1) + 0x80 * ((a >> 2) & 1);
			const int g = 0x20 * ((a >> 3) & 1) + 0x40 * (b & 1) + 0x80 * ((b >> 1) & 1);
			const int bl = 0x40 * ((b >> 2) & 1) + 0x80 * ((b >> 3) & 1);
			s_pal[i] = rgb3(r, g, bl);
		}
		for (int i = 0; i < 0x20; i++) {
			const uint8_t c = prom[0x200 + i];
			const int r = 0x20 * (c & 1) + 0x40 * ((c >> 1) & 1) + 0x80 * ((c >> 2) & 1);
			const int g = 0x20 * ((c >> 3) & 1) + 0x40 * ((c >> 4) & 1) + 0x80 * ((c >> 5) & 1);
			const int bl = 0x40 * ((c >> 6) & 1) + 0x80 * ((c >> 7) & 1);
			s_pal[0x100 + i] = rgb3(r, g, bl);
		}
		s_pal[0x120] = rgb3(0x20, 0x98, 0x79);
		s_npal = 0x121;
	} else if (s_m == M_AU) {
		s_npal = 64;   // (written by the CPU)
	} else if (s_m == M_YAMATO) {
		for (int i = 0; i < 0x40; i++) {
			const uint8_t a = prom[i], b = prom[0x40 + i];
			const int w[4] = { 0x0e, 0x1f, 0x43, 0x8f };
			int r = 0, g = 0, bl = 0;
			for (int k = 0; k < 4; k++) {
				r += w[k] * ((a >> k) & 1);
				g += w[k] * ((a >> (4 + k)) & 1);
				bl += w[k] * ((b >> k) & 1);
			}
			s_pal[i] = rgb3(r, g, bl);
		}
		for (int i = 0; i < 0x20; i++) {
			const uint8_t c = prom[0x80 + i];
			const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
			const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
			const int bl = 0x47 * ((c >> 6) & 1) + 0x97 * ((c >> 7) & 1);
			s_pal[0x40 + i] = rgb3(r, g, bl);
		}
		s_npal = 0x60;
	} else if (s_m == M_TOPROLLR) {
		for (int i = 0; i < 0xa0 && (uint32_t)i < psize; i++) {
			const uint8_t c = prom[i];
			const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
			const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
			const int bl = 0x47 * ((c >> 6) & 1) + 0x97 * ((c >> 7) & 1);
			s_pal[i] = rgb3(r, g, bl);
		}
		s_npal = 0xa0;
	} else {
		static const int rrg[3] = { 1000, 470, 220 }, rb[2] = { 470, 220 };
		double wrg[3], wb[2];
		res_weights(3, rrg, wrg, 2, rb, wb);
		for (int i = 0; i < 0x60 && (uint32_t)i < psize; i++) {
			const uint8_t c = prom[i];
			const int r = (int)(wrg[0] * (c & 1) + wrg[1] * ((c >> 1) & 1) + wrg[2] * ((c >> 2) & 1) + 0.5);
			const int g = (int)(wrg[0] * ((c >> 3) & 1) + wrg[1] * ((c >> 4) & 1) + wrg[2] * ((c >> 5) & 1) + 0.5);
			const int bl = (int)(wb[0] * ((c >> 6) & 1) + wb[1] * ((c >> 7) & 1) + 0.5);
			s_pal[i] = rgb3(r, g, bl);
		}
		s_npal = 0x60;
	}
}

static uint16_t *s_bm;   // the frame being drawn: 256 x 256 (rows 16 .. 239 shown)
static int s_flipx, s_flipy;

static void draw_playfield(void)
{
	const int cscroll = s_m != M_TOPROLLR;
	const int bpp3 = s_bpp3, cmul = bpp3 ? 8 : 4;
	const int palbank = (s_m == M_SWIMMER || s_m == M_GUZZLER) ? LATCH(4) : 0;
	for (int Y = VIS_Y0; Y < VIS_Y0 + VIS_H; Y++) {
		uint16_t *d = s_bm + Y * 256;
		for (int X = 0; X < 256; X++) {
			const int lx = s_flipx ? 255 - X : X, col = lx >> 3;
			const int ly = ((s_flipy ? 255 - Y : Y) + (cscroll ? s_snap->r98[col] : 0)) & 255;
			int ti = (ly >> 3) * 32 + col;
			const uint8_t a0 = s_snap->color[ti];
			int fx = 0, fy = 0;
			if (s_m != M_TOPROLLR) {
				fx = (a0 >> 6) & 1;
				fy = (a0 >> 7) & 1;
				if (fy)
					ti ^= 0x20;
			}
			const uint8_t c = s_snap->color[ti];
			uint32_t code, color;
			if (bpp3) {
				code = (uint32_t)((c & 0x30) << 4 | s_snap->video[ti]);
				color = (uint32_t)(palbank << 4 | (c & 0x0f));
			} else {
				code = (uint32_t)((c & 0x10) << 5 | (c & 0x20) << 3 | s_snap->video[ti]);
				color = c & 0x0f;
			}
			const int px = fx ? 7 - (lx & 7) : (lx & 7), py = fy ? 7 - (ly & 7) : (ly & 7);
			const uint8_t pen = s_gchar.pix[rbx_wrap(code, s_gchar.count) * 64 + py * 8 + px];
			if (pen)
				d[X] = (uint16_t)(cmul * color + pen);
		}
	}
}

static void draw_bigsprite(int x0, int x1)
{
	const uint8_t *ctrl = s_snap->r98 + (s_m == M_TOPROLLR ? 0x1dc : (s_m == M_SWIMMER || s_m == M_GUZZLER || s_m == M_AU) ? 0xfc : 0xdc);
	uint8_t x = (uint8_t)(ctrl[3] - 8), y = ctrl[2];
	int bfx, bfy;
	if (s_m == M_TOPROLLR) {
		if (s_flipx)
			x = (uint8_t)(0x80 - x);
		bfx = s_flipx;
		bfy = s_flipy;
	} else {
		const int fx = (ctrl[1] >> 4) & 1, fy = (ctrl[1] >> 5) & 1;
		if (fx)
			x = (uint8_t)(0x80 - x);
		if (fy)
			y = (uint8_t)(0x80 - y);
		bfx = fx;
		bfy = s_flipy ^ fy;
	}
	const uint32_t code_hi = s_m == M_TOPROLLR ? (uint32_t)((ctrl[1] & 0x18) << 5) : (uint32_t)((ctrl[1] & 0x08) << 5);
	const int color = ctrl[1] & 7;
	const int base = s_bpp3 ? (s_m == M_AU ? 8 * color : 256 + 8 * (color % 4)) : 64 + 4 * color;
	for (int Y = VIS_Y0; Y < VIS_Y0 + VIS_H; Y++) {
		uint16_t *d = s_bm + Y * 256;
		const int ly = ((bfy ? 255 - Y : Y) + y) & 255;
		if (!(ly & 0x80))   // (only the lower right quarter is visible: row >= 16)
			continue;
		for (int X = x0; X <= x1; X++) {
			const int lx = ((bfx ? 255 - X : X) + x) & 255;
			if (!(lx & 0x80))
				continue;
			const int ti = ((ly >> 3) & 0x0f) * 16 + ((lx >> 3) & 0x0f);
			const uint32_t code = code_hi | s_snap->big[ti];
			const uint8_t pen = s_gbig.pix[rbx_wrap(code, s_gbig.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (pen)
				d[X] = (uint16_t)(base + pen);
		}
	}
}

static void spr_blit(uint32_t code, int base, int fx, int fy, int sx, int sy, int x0, int x1)
{
	code = rbx_wrap(code, s_gspr.count);
	if (!s_gspr.used[code])
		return;
	const uint8_t *g = s_gspr.pix + code * 256;
	for (int y = 0; y < 16; y++) {
		const int Y = sy + y;
		if (Y < VIS_Y0 || Y >= VIS_Y0 + VIS_H)
			continue;
		const uint8_t *row = g + (fy ? 15 - y : y) * 16;
		uint16_t *d = s_bm + Y * 256;
		for (int x = 0; x < 16; x++) {
			const int X = sx + x;
			if (X < x0 || X > x1)
				continue;
			const uint8_t pen = row[fx ? 15 - x : x];
			if (pen)
				d[X] = (uint16_t)(base + pen);
		}
	}
}

static void draw_sprites(int x0, int x1)
{
	const uint8_t *spr = s_snap->r98 + 0x80;
	const int n = s_m == M_TOPROLLR ? 0xe0 : 0x20;
	const int tr = s_m == M_TOPROLLR || s_m == M_YAMATO, sw = s_bpp3;
	for (int offs = n - 4; offs >= 0; offs -= 4) {
		const uint8_t *s = spr + offs;
		int x = s[3] + ((tr || sw) ? 0 : 1);
		int y = 240 - s[2];
		uint32_t code;
		int color;
		if (sw) {
			code = (uint32_t)((s[1] & 0x30) << 2 | (s[0] & 0x3f));
			color = ((s_m == M_SWIMMER || s_m == M_GUZZLER) ? LATCH(4) << 4 : 0) | (s[1] & 0x0f);
		} else {
			code = (uint32_t)((s[1] & 0x10) << 3 | (s[1] & 0x20) << 1 | (s[0] & 0x3f));
			color = s[1] & 0x0f;
		}
		int fx = (s[0] >> 6) & 1, fy = (s[0] >> 7) & 1;
		if (s_flipx) {
			x = ((tr || sw) ? 240 : 242) - x;
			fx = !fx;
		}
		if (s_flipy) {
			y = 240 - y;
			fy = !fy;
		}
		spr_blit(code, (sw ? 8 : 4) * color, fx, fy, x, y, x0, x1);
	}
}

static void draw_toprollr_bg(int x0, int x1)
{
	const uint8_t sx = s_snap->bgv[0];
	for (int Y = VIS_Y0; Y < VIS_Y0 + VIS_H; Y++) {
		uint16_t *d = s_bm + Y * 256;
		const int ly = s_flipy ? 255 - Y : Y;
		for (int X = x0; X <= x1; X++) {
			const int lx = ((s_flipx ? 255 - X : X) + sx) & 255;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t c = s_snap->bgc[ti];
			const uint32_t code = (uint32_t)((c & 0x40) << 2 | s_snap->bgv[ti]);
			const uint8_t pen = s_gbg.pix[rbx_wrap(code, s_gbg.count) * 64 + (ly & 7) * 8 + (7 - (lx & 7))];   // (TILE_FLIPX)
			d[X] = (uint16_t)(96 + 4 * (c & 0x0f) + pen);
		}
	}
}

static void cc_render(void)
{
	static uint16_t bm[256 * 256];
	s_bm = bm;
	s_flipx = (s_snap->latch >> 1) & 1;
	s_flipy = (s_snap->latch >> 2) & 1;
	uint32_t *pal = rbx_video.palette;
	memcpy(pal, s_pal, sizeof(uint32_t) * (size_t)s_npal);
	if (s_m == M_AU)
		for (int i = 0; i < 64; i++) {   // xBGR_333_nibble, big-endian
			const uint32_t e = (uint32_t)(s_snap->au_pal[2 * i] << 8 | s_snap->au_pal[2 * i + 1]);
			const uint32_t r = e & 7, g = (e >> 4) & 7, b = (e >> 8) & 7;
			pal[i] = rgb3((int)(r << 5 | r << 2 | r >> 1), (int)(g << 5 | g << 2 | g >> 1), (int)(b << 5 | b << 2 | b >> 1));
		}
	if (s_m == M_SWIMMER) {   // set_background_pen
		const uint8_t c = s_snap->bgcolor;
		pal[0] = rgb3(0x40 * ((c >> 6) & 1) + 0x80 * ((c >> 7) & 1),
		              0x20 * ((c >> 3) & 1) + 0x40 * ((c >> 4) & 1) + 0x80 * ((c >> 5) & 1),
		              0x20 * (c & 1) + 0x40 * ((c >> 1) & 1) + 0x80 * ((c >> 2) & 1));
	}
	const int is_sw = s_m == M_SWIMMER || s_m == M_GUZZLER || s_m == M_AU;
	const uint16_t fill = s_m == M_YAMATO ? 0xff : 0;
	for (int Y = VIS_Y0; Y < VIS_Y0 + VIS_H; Y++) {
		uint16_t *d = bm + Y * 256;
		for (int X = 0; X < 256; X++)
			d[X] = fill;
		if (is_sw && LATCH(3) && s_m != M_AU) {   // (the side panel's background: from 0x18 * 8)
			const int split = 0x18 * 8;
			if (s_flipx)
				for (int X = 0; X <= 0xff - split; X++) d[X] = 0x120;
			else
				for (int X = split; X < 256; X++) d[X] = 0x120;
		}
	}
	const uint8_t ctrl0 = s_snap->r98[s_m == M_TOPROLLR ? 0x1dc : is_sw ? 0xfc : 0xdc];
	const uint8_t ctrl1 = s_snap->r98[(s_m == M_TOPROLLR ? 0x1dc : is_sw ? 0xfc : 0xdc) + 1];
	if (s_m == M_TOPROLLR) {
		const int x0 = (s_flipx ? 3 : 5) * 8, x1 = (s_flipx ? 27 : 29) * 8 - 1;
		draw_toprollr_bg(x0, x1);
		if (ctrl1 & 0x20) {   // (the big sprite over the sprites)
			draw_sprites(x0, x1);
			draw_bigsprite(x0, x1);
		} else {
			draw_bigsprite(x0, x1);
			draw_sprites(x0, x1);
		}
		draw_playfield();
	} else {
		draw_playfield();
		if (ctrl0 & 1) {   // (the big sprite under the sprites)
			draw_bigsprite(0, 255);
			draw_sprites(0, 255);
		} else {
			draw_sprites(0, 255);
			draw_bigsprite(0, 255);
		}
	}
	if (s_m == M_YAMATO) {   // the gradient behind (palette entries 0x60 .. 0xdf)
		const uint8_t l = s_snap->latch;
		const uint32_t bank = (uint32_t)((((l >> 3) & 1) << 2 | ((l >> 5) & 1) << 1 | ((l >> 6) & 1)) << 8) | (s_flipx ? 0x80u : 0);
		for (int i = 0; i < 0x80; i++) {
			const uint8_t d0 = s_gradient[bank | (uint32_t)i], d1 = s_gradient[0x1000 | bank | (uint32_t)i];
			const uint32_t r = d0 & 0x1f, g = (uint32_t)(d0 >> 5 | ((d1 << 3) & 0x18)), b = (uint32_t)(d1 >> 2);
			pal[0x60 + i] = rgb3((int)(r << 3 | r >> 2), (int)(g << 3 | g >> 2), (int)(b << 2 | b >> 4));
		}
		for (int Y = VIS_Y0; Y < VIS_Y0 + VIS_H; Y++)
			for (int X = 0; X < 256; X++)
				if (bm[Y * 256 + X] == 0xff)
					bm[Y * 256 + X] = (uint16_t)(0x60 + (((X + 8) & 0xff) >> 1));
	}
	for (int Y = 0; Y < VIS_H; Y++)
		memcpy(rbx_video.bitmap + Y * rbx_video.pitch, bm + (Y + VIS_Y0) * 256, VIS_W * sizeof(uint16_t));
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->big, t->big, sizeof(t->big));
	memcpy(s_snap->video, t->video, sizeof(t->video));
	memcpy(s_snap->r98, t->r98, sizeof(t->r98));
	memcpy(s_snap->color, t->color, sizeof(t->color));
	memcpy(s_snap->bgv, t->bgv, sizeof(t->bgv));
	memcpy(s_snap->bgc, t->bgc, sizeof(t->bgc));
	memcpy(s_snap->au_pal, t->au_pal, sizeof(t->au_pal));
	s_snap->latch = t->latch;
	s_snap->bgcolor = t->bgcolor;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t),
                    uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t), const uint8_t **map, const uint8_t *op)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = in;
	z->port_out = out;
	z->read_map = map;
	z->op_rom = op;
	z->int_data = 0xff;
}

static void cc_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	if (s_m == M_TOPROLLR)
		set_bank();
	z_setup(&s_main, main_read, main_write, main_in, main_out, s_mmap, s_ops);
	if (s_has_snd)
		z_setup(&s_snd, snd_read, snd_write, snd_in, snd_out, s_zmap, NULL);
	for (int i = 0; i < s_nay; i++)
		ay8910_reset(&s_ay[i]);
}

static void cc_exit(void);

static int gfx_decode_frac(rbx_gfx *g, int w, int bpp, const uint8_t *r, uint32_t size, uint32_t start, uint32_t count)
{	// cclimber / swimmer char (8x8) and sprite (16x16) layouts: planes at RGN_FRAC(k, bpp) of the whole region
	static uint32_t x8[8], y8[8], x16[16], y16[16];
	for (int i = 0; i < 8; i++) {
		x8[i] = (uint32_t)i;
		y8[i] = (uint32_t)i * 8;
		x16[i] = (uint32_t)i;
		x16[8 + i] = (uint32_t)(64 + i);
		y16[i] = (uint32_t)i * 8;
		y16[8 + i] = (uint32_t)(128 + i * 8);
	}
	uint32_t pl[3];
	for (int k = 0; k < bpp; k++)
		pl[k] = (uint32_t)k * (size / (uint32_t)bpp) * 8;
	const uint32_t inc = w == 8 ? 64 : 256;
	if (!count)
		count = size / (uint32_t)bpp * 8 / inc;
	const rbx_gfx_layout l = { w, w, bpp, pl, w == 8 ? x8 : x16, w == 8 ? y8 : y16, inc };
	return rbx_gfx_decode(g, &l, r + start, count * inc / 8);
}

static int cc_init(const rbx_game *g)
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
	s_m = !strcmp(mach, "ckongb") ? M_CKONGB : !strcmp(mach, "rpatrol") ? M_RPATROL : !strcmp(mach, "cannonb") ? M_CANNONB :
	      !strcmp(mach, "swimmer") ? M_SWIMMER : !strcmp(mach, "guzzler") ? M_GUZZLER : !strcmp(mach, "au") ? M_AU :
	      !strcmp(mach, "yamato") ? M_YAMATO : !strcmp(mach, "toprollr") ? M_TOPROLLR : M_CCLIMBER;
	const int sw = s_m == M_SWIMMER || s_m == M_GUZZLER || s_m == M_AU;
	s_bpp3 = sw;
	s_has_cc = s_m == M_CCLIMBER || s_m == M_CKONGB || s_m == M_CANNONB || s_m == M_TOPROLLR;
	s_has_snd = sw || s_m == M_YAMATO;
	s_nay = s_has_snd ? 2 : 1;
	s_frame_mhz = sw ? 60570 : 60000;
	s_cpu_clock = (s_m == M_YAMATO || s_m == M_TOPROLLR) ? 3000000 : 3072000;
	s_snd_clock = s_m == M_AU ? 3072000 : sw ? 2000000 : 1500000;
	s_ay_clock = s_m == M_AU ? 1536000 : sw ? 2000000 : (s_m == M_YAMATO || s_m == M_TOPROLLR) ? 1500000 : 1536000;
	s_rate = s_ay_clock / 8 / 4;
	s_cc_per_sample = s_m == M_TOPROLLR ? (1500000 / 4) / s_rate : (1536000 / 2) / s_rate;

	uint32_t ts, bs, ps, ss = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *tile = rbx_region("tile", &ts), *big = rbx_region("bigsprite", &bs), *prom = rbx_region("proms", &ps);
	s_samples = s_has_cc ? rbx_region_opt("cclimber_audio:samples", &ss) : NULL;
	if (s_samples && ss < 0x2000)
		s_samples = NULL;
	s_zrom = s_has_snd ? rbx_region("audiocpu", &s_zrom_size) : NULL;
	if (!s_rom || !tile || !big || (!prom && s_m != M_AU) || (s_has_snd && !s_zrom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// the inits
	memset(s_op64, 0, sizeof(s_op64));
	s_ops = NULL;
	if (!strcmp(init, "cclimber")) {   // init_cclimber: the opcodes through the PROM
		uint32_t ds;
		const uint8_t *dp = rbx_region("decryption_prom", &ds);
		if (!dp) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		memcpy(s_op64, s_rom, s_rom_size < 0x10000 ? s_rom_size : 0x10000);
		for (int A = 0; A < 0x6000 && (uint32_t)A < s_rom_size; A++) {
			const uint8_t src = s_rom[A];
			const int j = (src & 0x01) | ((src & 0x04) >> 1) | ((src & 0x10) >> 1) | ((src & 0x40) >> 4) | ((A & 1) << 6) |
			              ((src & 0x02) << 3) | ((src & 0x80) >> 2);
			const uint8_t prm = dp[j];
			s_op64[A] = (uint8_t)((src & 0xaa) | (prm & 0x01) | ((prm & 0x02) << 1) | ((prm & 0x04) << 4) | ((prm & 0x08) << 1));
		}
		s_ops = s_op64;
	} else if (!strcmp(init, "ckongb")) {
		for (int A = 0; A < 0x6000 && (uint32_t)A < s_rom_size; A++)
			s_rom[A] ^= 0xf0;
	} else if (!strcmp(init, "dking")) {
		for (int j = 0; j < 0x5000; j += 0x1000) {
			for (int i = 0x0500; i < 0x0800; i++) s_rom[i + j] ^= 0xff;
			for (int i = 0x0d00; i < 0x1000; i++) s_rom[i + j] ^= 0xff;
		}
	} else if (!strcmp(init, "rpatrol")) {
		for (int i = 0; i < 0x5000; i += 2) {
			s_rom[i] ^= 0x79;
			s_rom[i + 1] ^= 0x5b;
		}
	} else if (!strcmp(init, "cannonb") && s_rom_size >= 0x11000) {
		static const uint8_t xor_tab[4] = { 0x92, 0x82, 0x12, 0x10 };
		for (int A = 0; A < 0x1000; A++)
			s_rom[A] = s_rom[A + 0x10000] ^ xor_tab[((A & 0x200) >> 8) | ((A & 0x80) >> 7)];
	}
	if (s_m == M_YAMATO) {   // 315-5018: the data and the opcodes of 0x0000-0x7fff
		static uint8_t buf[0x8000];
		memset(buf, 0, sizeof(buf));
		memcpy(buf, s_rom, s_rom_size < 0x8000 ? s_rom_size : 0x8000);
		segacrpt_decode("315-5018", buf, s_op64);
		memcpy(s_rom, buf, s_rom_size < 0x8000 ? s_rom_size : 0x8000);
		s_ops = s_op64;
	} else if (s_m == M_TOPROLLR) {
		uint32_t us;
		s_user1 = rbx_region("user1", &us);
		if (!s_user1 || us < 0x12000 || s_rom_size < 0x10000) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		free(s_user1_ops);
		s_user1_ops = (uint8_t *)malloc(0x12000);
		if (!s_user1_ops) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		for (int b = 0; b < 3; b++)
			segacrpt_decode_size("315-5018", s_user1 + b * 0x6000, s_user1_ops + b * 0x6000, 0x6000);
		memcpy(s_op64 + 0xc000, s_rom + 0xc000, 0x4000);
		s_ops = s_op64;
	}
	build_palette(prom, ps);
	// graphics
	int rc;
	if (s_m == M_CANNONB) {
		static uint32_t x8[8], y8[8], x16[16], y16[16];
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)i; y8[i] = (uint32_t)i * 8;
			x16[i] = (uint32_t)i; x16[8 + i] = (uint32_t)(64 + i);
			y16[i] = (uint32_t)i * 8; y16[8 + i] = (uint32_t)(128 + i * 8);
		}
		static const uint32_t pl[2] = { 0, 0x2000 * 8 };
		const rbx_gfx_layout lc = { 8, 8, 2, pl, x8, y8, 64 }, ls = { 16, 16, 2, pl, x16, y16, 256 };
		rc = rbx_gfx_decode(&s_gchar, &lc, tile, 512 * 8) || rbx_gfx_decode(&s_gspr, &ls, tile + 0x1000, 64 * 32);
	} else {
		const int bpp = sw ? 3 : 2;
		rc = gfx_decode_frac(&s_gchar, 8, bpp, tile, ts, 0, 0) || gfx_decode_frac(&s_gspr, 16, bpp, tile, ts, 0, 0);
	}
	rc = rc || gfx_decode_frac(&s_gbig, 8, sw ? 3 : 2, big, bs, 0, 0);
	if (s_m == M_YAMATO) {
		uint32_t gs;
		s_gradient = rbx_region("gradient", &gs);
		if (!s_gradient || gs < 0x2000)
			rc = 1;
	}
	if (s_m == M_TOPROLLR) {
		uint32_t g3s;
		const uint8_t *g3 = rbx_region("gfx3", &g3s);
		rc = rc || !g3 || gfx_decode_frac(&s_gbg, 8, 2, g3, g3s, 0, 0);
	}
	if (rc) {
		rbx_fail("%s: graphics", g->set);
		cc_exit();
		return -1;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(s_rate) || rbx_video_setup(VIS_W, VIS_H, 0x140)) {
		rbx_fail("%s: out of memory", g->set);
		cc_exit();
		return -1;
	}
	for (int i = 0; i < s_nay; i++) {
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, s_ay_clock, AY8910_LEGACY_OUTPUT, s_has_snd ? 64 : 128, 4, 0);
	}
	if (s_has_cc) {
		s_ay[0].port_a_write = cc_port_a;
		s_ay[0].port_b_write = cc_port_b;
	}
	memset(s_mmap, 0, sizeof(s_mmap));
	if (s_m != M_TOPROLLR && !sw)
		for (uint32_t p = 0; p < 0x60 && p * 256 + 256 <= s_rom_size; p++)
			s_mmap[p] = s_rom + p * 256;
	if (sw)
		for (uint32_t p = 0; p < 0x80 && p * 256 + 256 <= s_rom_size; p++)
			s_mmap[p] = s_rom + p * 256;
	if (s_m == M_TOPROLLR)
		for (uint32_t p = 0xc0; p < 0x100; p++)
			s_mmap[p] = s_rom + p * 256;
	memset(s_zmap, 0, sizeof(s_zmap));
	if (s_has_snd)
		for (uint32_t p = 0; p < 0x10 && p * 256 + 256 <= s_zrom_size; p++)
			s_zmap[p] = s_zrom + p * 256;
	{
		static const char *const n_cc[5] = { "P1", "P2", "DSW", "SYSTEM", "" };
		static const char *const n_sw[5] = { "P1", "P2", "DSW1", "DSW2", "" };
		static const char *const n_ya[5] = { "P1", "P2", "DSW1", "SYSTEM", "" };
		const char *const *n = sw ? n_sw : s_m == M_YAMATO ? n_ya : n_cc;
		for (int i = 0; i < 5; i++) {
			s_port[i] = n[i][0] ? rbx_port_find(n[i]) : -1;
			s_cover[i] = 0;
			for (int k = 0; g->ports[k].tag; k++)
				if (n[i][0] && !strcmp(g->ports[k].tag, n[i]))
					for (int f = g->ports[k].first; f < g->ports[k].first + g->ports[k].count; f++)
						s_cover[i] |= (uint8_t)g->fields[f].mask;
		}
		s_dsw2 = s_m == M_YAMATO ? rbx_port_find("DSW2") : -1;
	}
	cc_reset();
	return 0;
}

static void cc_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchar);
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gbig);
	rbx_gfx_free(&s_gbg);
	free(s_user1_ops);
	s_user1_ops = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static void sound_line(void)
{
	if (s_has_snd) {
		const int cs = rbx_line_cycles(&t->snd_frac, s_snd_clock, s_frame_mhz, LINES);
		if (s_m == M_SWIMMER || s_m == M_GUZZLER) {   // (the NMI every 0x4000 ticks of 4 MHz)
			t->snd_nmi_cnt += (uint32_t)cs;
			if (t->snd_nmi_cnt >= 8192) {
				t->snd_nmi_cnt -= 8192;
				snd_nmi_assert();
			}
		}
		z80_run(&s_snd, s_snd.cyc + (unsigned long)cs, &t->snd_irq, 1);
	}
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ay_frac, s_ay_clock, s_frame_mhz, LINES);
	int32_t a[64], b[64];
	memset(a, 0, sizeof(a));
	const int n = ay8910_render(&s_ay[0], clocks, a, 64);
	if (s_nay > 1) {
		memset(b, 0, sizeof(b));
		ay8910_render(&s_ay[1], clocks, b, 64);
	}
	for (int i = 0; i < n; i++) {
		int32_t v = a[i] + (s_nay > 1 ? b[i] : 0);
		if (s_has_cc) {
			cc_snd_run(&t->cc, s_samples, s_cc_per_sample);
			v += cc_snd_out(&t->cc);
		}
		rbx_audio_put(v);
	}
}

static void cc_frame(void)
{
	rbx_audio.frame_mhz = s_frame_mhz;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			vblank_capture();
			if (nmi_mask())
				z80_gen_nmi(&s_main);
			if (s_m == M_AU)
				snd_nmi_assert();
		} else if (line == VBLANK_LINE + 1 && s_m == M_AU)
			t->snd_nmi_line = 0;
		int dummy = 0;
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&t->cpu_frac, s_cpu_clock, s_frame_mhz, LINES), &dummy, 0);
		sound_line();
	}
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t),
                   const uint8_t **map, const uint8_t *op)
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
		c.op_rom = op;
		*z = c;
	}
	return rc;
}

static int cc_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "cc", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	if (!rc && load && s_m == M_TOPROLLR) {
		const uint8_t l = t->latch;
		t->latch = (uint8_t)((t->latch & ~0x60) | (uint8_t)(t->bank << 5));
		set_bank();
		t->latch = l;
	}
	rc |= z_state(ctx, "cc_main", &s_main, load, main_read, main_write, main_in, main_out, s_mmap, s_ops);
	if (s_has_snd)
		rc |= z_state(ctx, "cc_snd", &s_snd, load, snd_read, snd_write, snd_in, snd_out, s_zmap, NULL);
	for (int i = 0; i < s_nay; i++)
		rc |= rbx_state_io(ctx, i ? "cc_ay1" : "cc_ay0", &s_ay[i], ay8910_state_size());
	return rc ? -1 : 0;
}

static int cc_save(void *ctx) { return cc_state(ctx, 0); }
static int cc_load(void *ctx) { return cc_state(ctx, 1); }
static int cc_supported(const char *machine)
{
	static const char *const ok[] = { "cclimber", "cclimberx", "ckongb", "rpatrol", "cannonb", "swimmer", "guzzler", "au",
	                                  "yamato", "toprollr" };   // (not bagmanf: MAME's not working; tangramq: the SNK wave chip)
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_cclimber = { "Nichibutsu Crazy Climber", cc_init, cc_exit, cc_reset, cc_frame, cc_save, cc_load,
                                      cc_supported, cc_render, NULL };
