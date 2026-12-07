/*  Lasso / Chameleon / Wai Wai Jockey Gate-In! / Pinbo, ported from MAME src/mame/snk/lasso.cpp (BSD-3-Clause,
    copyright-holders: Phil Stroffolino, Nicola Salmoria, Luca Elia). 6502 main CPU (IRQ at the vblank, NMI on a coin) +
    6502 sound CPU with two SN76489 written through a data latch (Pinbo: a Z80 with two AY-3-8910); Lasso's third 6502
    draws the lasso into a 256 x 256 one-bit bitmap. A 32 x 32 tilemap of 2 (Pinbo 3) bit characters, 16 x 16 sprites
    drawn twice (wrapping), Wai Wai Jockey's 4-bit track tilemap from a ROM. The screen flips (cocktail) are not drawn.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/sn76496.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

enum { K_LASSO, K_CHAM, K_WWJ, K_PINBO };
#define LINES 256
#define VBL_LINE 240
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define NPEN (0x140 + 2)
#define PEN_BLACK 0x140

struct la_state {
	uint8_t ram[0x800];      // main RAM (0x0000; 0x0c00-0x0fff and 0x1080-0x10ff on Chameleon too)
	uint8_t vram[0x400], cram[0x400], spr[0x100], extra[0x400];
	uint8_t share[0x800];    // Lasso: 0x1000 / the blitter's 0x0000
	uint8_t bitmap[0x2000];  // Lasso: the blitter's 0x2000
	uint8_t sram[0x200], zram[0x1000];
	uint8_t latch, pending, back, vidctrl, gfxbank, chip_data, coin_nmi;
	uint8_t last_colors[3], track_scroll[4];
	int32_t zirq;
	uint64_t frac, sfrac, bfrac;
	int64_t mtarget, starget;   // the CPUs' absolute clock targets
	uint8_t state_end;
};
static struct la_state *s_p;
#define t (*s_p)

static int s_k;
static uint8_t *s_rom, *s_arom, *s_brom;
static uint32_t s_rom_size, s_arom_size, s_brom_size;
static const uint8_t *s_trackmap;
static uint8_t *s_chr, *s_sprg, *s_trk;   // decoded
static uint32_t s_nchr, s_nspr, s_ntrk;
static uint32_t s_pal[NPEN];
static m6502_t s_main, s_snd, s_blit;
static z80 s_z;
static uint8_t *s_zmap[256];
static sn76496_t s_sn[2];
static ay8910_t s_ay[2];
static uint32_t s_main_clock, s_snd_clock, s_chip_clock, s_frame_mhz;
static int s_port[4];
static int32_t s_mix[8192];
static int s_mix_n;
static struct la_state *s_snap;

static uint32_t get_color(int d)
{
	const int r = 0x21 * (d & 1) + 0x47 * ((d >> 1) & 1) + 0x97 * ((d >> 2) & 1);
	const int g = 0x21 * ((d >> 3) & 1) + 0x47 * ((d >> 4) & 1) + 0x97 * ((d >> 5) & 1);
	const int b = 0x52 * ((d >> 6) & 1) + 0xad * ((d >> 7) & 1);
	return (uint32_t)(r << 16 | g << 8 | b);
}

// ---- main CPU ----
static uint8_t *main_ram(uint16_t a)
{
	if (s_k == K_WWJ) {
		if (a < 0x800) return &t.ram[a];
		if (a < 0xc00) return &t.vram[a - 0x800];
		if (a < 0x1000) return &t.cram[a - 0xc00];
		if (a < 0x1100) return &t.spr[a - 0x1000];
		return NULL;
	}
	if (a < 0x400) return &t.ram[a];
	if (a < 0x800) return &t.vram[a - 0x400];
	if (a < 0xc00) return &t.cram[a - 0x800];
	if (s_k == K_LASSO) {
		if (a < 0xc80) return &t.spr[a - 0xc00];
		if (a >= 0x1000 && a < 0x1800) return &t.share[a - 0x1000];
		return NULL;
	}
	if (s_k == K_CHAM) {
		if (a < 0x1000) return &t.extra[a - 0xc00];
		if (a < 0x1080) return &t.spr[a - 0x1000];
		if (a < 0x1100) return &t.extra[a - 0x1080 + 0x0];
		return NULL;
	}
	if (a >= 0x1000 && a < 0x1100) return &t.spr[a - 0x1000];   // (Pinbo)
	return NULL;
}
static int main_rom(uint16_t a)   // the ROM offset of an address, -1: not ROM
{
	switch (s_k) {
	case K_LASSO: return a >= 0x8000 ? (a < 0xc000 ? a : a - 0x4000) : -1;
	case K_CHAM: return a >= 0x4000 && a < 0xc000 ? a : a >= 0xe000 ? a - 0x4000 : -1;
	case K_WWJ: return a >= 0x4000 && a < 0xc000 ? a : a >= 0xc000 ? a - 0x4000 : -1;
	default: return (a >= 0x2000 && a < 0x4000) || (a >= 0x6000 && a < 0xc000) ? a : a >= 0xe000 ? a - 0x4000 : -1;
	}
}
static uint8_t main_read(void *ctx, uint16_t a)
{
	(void)ctx;
	uint8_t *p = main_ram(a);
	if (p)
		return *p;
	if (a >= 0x1804 && a <= 0x1807)
		return (uint8_t)rbx_port_read(s_port[a - 0x1804]);
	const int o = main_rom(a);
	return o >= 0 && (uint32_t)o < s_rom_size ? s_rom[o] : 0xff;
}
static void main_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	uint8_t *p = main_ram(a);
	if (p) {
		*p = v;
		return;
	}
	switch (a) {
	case 0x1800:
		t.latch = v;
		t.pending = 1;
		if (s_k == K_PINBO) t.zirq = 1;
		else m6502_set_irq(&s_snd, 1);
		break;
	case 0x1801: t.back = v; break;
	case 0x1802:
		t.vidctrl = v;
		t.gfxbank = s_k == K_WWJ ? (uint8_t)((((~v) >> 2) & 1) | (((v >> 4) & 1) << 1))
		          : s_k == K_PINBO ? (uint8_t)((v & 0x0c) >> 2) : (uint8_t)((v >> 2) & 1);
		break;
	default:
		if (s_k == K_WWJ && a >= 0x1c00 && a <= 0x1c02) t.last_colors[a - 0x1c00] = v;
		else if (s_k == K_WWJ && a >= 0x1c04 && a <= 0x1c07) t.track_scroll[a - 0x1c04] = v;
	}
}

// ---- sound CPU (6502, SN76489s) ----
static uint8_t snd_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x200) return t.sram[a];
	if (a == 0xb004) return 3;   // (sound_status_r: both chips ready)
	if (a == 0xb005) {
		t.pending = 0;
		m6502_set_irq(&s_snd, 0);
		return t.latch;
	}
	int o = -1;
	if (s_k == K_LASSO) o = (a >= 0x5000 && a < 0x8000) ? a : a >= 0xf000 ? a - 0x8000 : -1;
	else if (s_k == K_CHAM) o = (a >= 0x1000 && a < 0x2000) || (a >= 0x6000 && a < 0x8000) ? a : a >= 0xf000 ? a - 0x8000 : -1;
	else o = (a >= 0x4000 && a < 0x8000) ? a : a >= 0xc000 ? a - 0x8000 : -1;
	return o >= 0 && (uint32_t)o < s_arom_size ? s_arom[o] : 0xff;
}
static void snd_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x200)
		t.sram[a] = v;
	else if (a == 0xb000)
		t.chip_data = v;
	else if (a == 0xb001) {   // (sound_select_w: the data's bits reversed to each chip selected low)
		uint8_t d = 0;
		for (int i = 0; i < 8; i++)
			d |= (uint8_t)(((t.chip_data >> i) & 1) << (7 - i));
		for (int i = 0; i < 2; i++)
			if (!((v >> i) & 1))
				sn76496_write(&s_sn[i], d);
	}
}

// ---- Lasso's blitter CPU ----
static uint8_t blit_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x800) return t.share[a];
	if (a >= 0x2000 && a < 0x4000) return t.bitmap[a - 0x2000];
	if (a >= 0x8000) {
		const uint32_t o = 0x8000u + (a & 0xfff);
		return o < s_brom_size ? s_brom[o] : 0xff;
	}
	return 0xff;
}
static void blit_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x800) t.share[a] = v;
	else if (a >= 0x2000 && a < 0x4000) t.bitmap[a - 0x2000] = v;
}

// ---- Pinbo's Z80 ----
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	return p ? p[a & 0xff] : 0xff;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf000)
		t.zram[a - 0xf000] = v;
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x02: return ay8910_data_r(&s_ay[0]);
	case 0x06: return ay8910_data_r(&s_ay[1]);
	case 0x08:
		t.pending = 0;
		t.zirq = 0;
		return t.latch;
	}
	return 0xff;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port == 0x00 || port == 0x01) ay8910_write(&s_ay[0], port & 1, v);
	else if (port == 0x04 || port == 0x05) ay8910_write(&s_ay[1], port & 1, v);
}

static void setup_cpus(void)
{
	m6502_init(&s_main, M6502_NMOS);
	s_main.read = main_read;
	s_main.write = main_write;
	s_main.irq_hold = 1;
	m6502_reset(&s_main);
	if (s_k == K_PINBO) {
		memset(s_zmap, 0, sizeof(s_zmap));
		for (int p = 0; p < 0x20 && (uint32_t)p * 256 + 256 <= s_arom_size; p++)
			s_zmap[p] = s_arom + p * 256;
		for (int p = 0xf0; p < 0x100; p++)
			s_zmap[p] = t.zram + (p - 0xf0) * 256;
		z80_init(&s_z);
		s_z.read_byte = z_read;
		s_z.write_byte = z_write;
		s_z.port_in = z_in;
		s_z.port_out = z_out;
		s_z.read_map = (const uint8_t *const *)s_zmap;
	} else {
		m6502_init(&s_snd, M6502_NMOS);
		s_snd.read = snd_read;
		s_snd.write = snd_write;
		m6502_reset(&s_snd);
	}
	if (s_k == K_LASSO) {
		m6502_init(&s_blit, M6502_NMOS);
		s_blit.read = blit_read;
		s_blit.write = blit_write;
		m6502_reset(&s_blit);
	}
}

// ---- video ----
static void la_render(void)
{
	const struct la_state *v = s_snap;
	uint32_t *pal = rbx_video.palette;
	memcpy(pal, s_pal, sizeof(s_pal));
	if (s_k == K_PINBO) {
		const int r = (v->back & 7) * 0x11, g = ((v->back >> 3) & 7) * 0x11, b = ((v->back >> 4) & 0xc) * 0x11;
		pal[0] = (uint32_t)(r << 16 | g << 8 | b);
	} else if (s_k == K_WWJ) {
		const uint32_t c0 = get_color(v->back);
		// (indirect colours 0 and 0x3d-0x3f: the pens using them)
		uint32_t ind[0x40];
		for (int i = 0; i < 0x40; i++)
			ind[i] = s_pal[i];
		ind[0] = c0;
		for (int i = 0; i < 3; i++)
			ind[0x3d + i] = get_color(v->last_colors[i]);
		for (int i = 0; i < 0x40; i++)
			pal[i] = ind[i];
		for (int i = 0; i < 0x100; i++)
			pal[0x40 + i] = ind[(i & 3) ? ((((i & 0xf0) >> 2) + (i & 3)) & 0x3f) : 0];
	} else
		pal[0] = get_color(v->back);
	pal[PEN_BLACK] = 0;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int bpp = s_k == K_PINBO ? 8 : 4;
	// the background: Wai Wai Jockey's track (or black), else pen 0
	if (s_k == K_WWJ && (v->vidctrl & 8)) {
		const int sx = v->track_scroll[0] + v->track_scroll[1] * 256, sy = v->track_scroll[2] + v->track_scroll[3] * 256;
		for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
			uint16_t *d = bm + (y - VIS_Y0) * pitch;
			const int my = (y + sy) & 1023;
			for (int x = 0; x < VIS_W; x++) {
				const int mx = (x + sx) & 2047;
				const int idx = (my >> 4) * 128 + (mx >> 4);
				const uint32_t code = s_trackmap[idx] % s_ntrk;
				const int color = s_trackmap[idx + 0x2000] & 0x0f;
				d[x] = (uint16_t)(0x40 + color * 16 + s_trk[code * 256 + (uint32_t)((my & 15) * 16 + (mx & 15))]);
			}
		}
	} else {
		const uint16_t fill = s_k == K_WWJ ? PEN_BLACK : 0;
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < VIS_W; x++)
				bm[y * pitch + x] = fill;
	}
	// the character tilemap (pen 0 see-through), before the sprites but on Wai Wai Jockey
	#define DRAW_BG() \
		for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) { \
			uint16_t *d = bm + (y - VIS_Y0) * pitch; \
			for (int x = 0; x < VIS_W; x++) { \
				const int idx = (y >> 3) * 32 + (x >> 3); \
				const int color = v->cram[idx]; \
				const uint32_t code = (uint32_t)(s_k == K_PINBO ? v->vram[idx] + ((color & 0x30) << 4) \
				                                                 : v->vram[idx] | (v->gfxbank << 8)) % s_nchr; \
				const uint8_t px = s_chr[code * 64 + (uint32_t)((y & 7) * 8 + (x & 7))]; \
				if (px) d[x] = (uint16_t)((color & 0x0f) * bpp + px); \
			} \
		}
	if (s_k != K_WWJ)
		DRAW_BG();
	if (s_k == K_LASSO)   // (the lasso: the bitmap's set bits in pen 0x3f)
		for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
			uint16_t *d = bm + (y - VIS_Y0) * pitch;
			for (int xb = 0; xb < 32; xb++) {
				uint8_t data = v->bitmap[y * 32 + xb];
				for (int bit = 0; bit < 8; bit++, data <<= 1)
					if (data & 0x80)
						d[xb * 8 + bit] = 0x3f;
			}
		}
	// sprites (from the last, Wai Wai Jockey from the first), each also 256 to the left
	const int n = s_k == K_LASSO || s_k == K_CHAM ? 0x80 / 4 : 0x100 / 4;
	for (int k = 0; k < n; k++) {
		const uint8_t *s = v->spr + 4 * (s_k == K_WWJ ? k : n - 1 - k);
		const int sx0 = s[3], sy = 240 - s[0];
		const int flipx = s[1] & 0x40, flipy = s[1] & 0x80;
		const uint32_t code = (uint32_t)((s[1] & 0x3f) | (v->gfxbank << 6)) % s_nspr;
		const int base = (s[2] & 0x0f) * bpp;
		const uint8_t *src = s_sprg + code * 256;
		for (int pass = 0; pass < 2; pass++) {
			const int sx = pass ? sx0 - 256 : sx0;
			for (int r = 0; r < 16; r++) {
				const int yy = sy + r;
				if (yy < VIS_Y0 || yy >= VIS_Y0 + VIS_H)
					continue;
				uint16_t *d = bm + (yy - VIS_Y0) * pitch;
				const uint8_t *row = src + (flipy ? 15 - r : r) * 16;
				for (int c = 0; c < 16; c++) {
					const int xx = sx + c;
					const uint8_t px = row[flipx ? 15 - c : c];
					if (px && xx >= 0 && xx < VIS_W)
						d[xx] = (uint16_t)(base + px);
				}
			}
		}
	}
	if (s_k == K_WWJ)
		DRAW_BG();
	#undef DRAW_BG
}

static void la_frame(void)
{
	const int room = (int)(sizeof(s_mix) / sizeof(s_mix[0]));
	// the coins: the main CPU's NMI while one is in
	const int coin = (rbx_port_read(s_port[3]) & 0x30) != 0x30;
	if (coin != t.coin_nmi) {
		t.coin_nmi = (uint8_t)coin;
		m6502_set_nmi(&s_main, coin);
	}
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {
			rbx_video_wait_idle();
			*s_snap = t;
			rbx_video_frame_done();
			m6502_set_irq(&s_main, 1);   // (irq0_line_hold)
		}
		const int mc = rbx_line_cycles(&t.frac, s_main_clock, s_frame_mhz, LINES);
		t.mtarget += mc;
		m6502_run_until(&s_main, t.mtarget);
		const int sc = rbx_line_cycles(&t.sfrac, s_snd_clock, s_frame_mhz, LINES);
		if (s_k == K_LASSO) {
			m6502_run_until(&s_blit, t.mtarget);
		}
		if (s_k == K_PINBO) {
			z80_run(&s_z, s_z.cyc + (unsigned long)sc, &t.zirq, 0);
			const uint32_t ac = (uint32_t)sc / 2;   // (AY 1.5 MHz, the Z80 3 MHz)
			ay8910_render(&s_ay[0], ac, s_mix + s_mix_n, room - s_mix_n);
			s_mix_n += ay8910_render(&s_ay[1], ac, s_mix + s_mix_n, room - s_mix_n);
		} else {
			t.starget += sc;
			m6502_run_until(&s_snd, t.starget);
			const uint32_t cc = (uint32_t)rbx_line_cycles(&t.bfrac, s_chip_clock, s_frame_mhz, LINES);
			sn76496_render(&s_sn[0], cc, s_mix + s_mix_n, room - s_mix_n);
			s_mix_n += sn76496_render(&s_sn[1], cc, s_mix + s_mix_n, room - s_mix_n);
		}
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void la_reset(void)
{
	memset(&t, 0, offsetof(struct la_state, state_end));
	if (s_k == K_PINBO) {
		ay8910_reset(&s_ay[0]);
		ay8910_reset(&s_ay[1]);
	} else {
		sn76496_reset(&s_sn[0]);
		sn76496_reset(&s_sn[1]);
	}
	setup_cpus();
	s_mix_n = 0;
}

static void la_exit(void)
{
	free(s_chr); s_chr = NULL;
	free(s_sprg); s_sprg = NULL;
	free(s_trk); s_trk = NULL;
	free(s_snap); s_snap = NULL;
	free(s_p); s_p = NULL;
}

static int bit_at(const uint8_t *s, uint32_t b) { return (s[b >> 3] >> (7 - (b & 7))) & 1; }
// a MAME layout of up to 4 planes (offsets in bits), x / y offsets in bits
static uint8_t *decode(const uint8_t *src, uint32_t n, int w, int h, int np, const uint32_t *pl, const uint32_t *xo,
                       const uint32_t *yo, uint32_t inc)
{
	uint8_t *out = malloc((size_t)n * (size_t)(w * h));
	if (!out)
		return NULL;
	for (uint32_t c = 0; c < n; c++)
		for (int y = 0; y < h; y++)
			for (int x = 0; x < w; x++) {
				int v = 0;
				for (int p = 0; p < np; p++)
					v = v << 1 | bit_at(src, c * inc + pl[p] + xo[x] + yo[y]);
				out[c * (uint32_t)(w * h) + (uint32_t)(y * w + x)] = (uint8_t)v;
			}
	return out;
}

static int la_init(const rbx_game *g)
{
	s_k = !strcmp(g->machine, "lasso") ? K_LASSO : !strcmp(g->machine, "chameleo") ? K_CHAM
	    : !strcmp(g->machine, "wwjgtin") ? K_WWJ : K_PINBO;
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_snap = calloc(1, sizeof(*s_snap)))) {
		rbx_fail("%s: out of memory", g->set);
		la_exit();
		return -1;
	}
	uint32_t gs, ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_arom = rbx_region("audiocpu", &s_arom_size);
	const uint8_t *gfx = rbx_region("gfx1", &gs), *pr = rbx_region("proms", &ps);
	s_brom = s_k == K_LASSO ? rbx_region("blitter", &s_brom_size) : NULL;
	if (!s_rom || !s_arom || !gfx || !pr || (s_k == K_LASSO && !s_brom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		la_exit();
		return -1;
	}
	uint32_t x8[8], y8[8], x16[16], y16[16];
	for (int i = 0; i < 8; i++) {
		x8[i] = (uint32_t)i; y8[i] = (uint32_t)i * 8;
		x16[i] = (uint32_t)i; x16[i + 8] = 64 + (uint32_t)i;
		y16[i] = (uint32_t)i * 8; y16[i + 8] = 128 + (uint32_t)i * 8;
	}
	const uint32_t bits = gs * 8;
	if (s_k == K_PINBO) {   // (3 bits: the region in sixths)
		const uint32_t s6 = bits / 6;
		const uint32_t cp[3] = { 0, 2 * s6, 4 * s6 }, sp[3] = { s6, 3 * s6, 5 * s6 };
		s_nchr = s6 / 64;
		s_nspr = s6 / 256;
		s_chr = decode(gfx, s_nchr, 8, 8, 3, cp, x8, y8, 64);
		s_sprg = decode(gfx, s_nspr, 16, 16, 3, sp, x16, y16, 256);
	} else {
		const uint32_t q = bits / 4;
		const uint32_t cp[2] = { 0, 2 * q }, sp[2] = { q, 3 * q };
		s_nchr = q / 64;
		s_nspr = q / 256;
		s_chr = decode(gfx, s_nchr, 8, 8, 2, cp, x8, y8, 64);
		s_sprg = decode(gfx, s_nspr, 16, 16, 2, sp, x16, y16, 256);
	}
	if (s_k == K_WWJ) {
		uint32_t ts;
		const uint8_t *trk = rbx_region("gfx2", &ts);
		uint32_t us;
		s_trackmap = rbx_region("user1", &us);
		if (!trk || !s_trackmap || us < 0x4000) {
			rbx_fail("%s: ROM regions missing", g->set);
			la_exit();
			return -1;
		}
		const uint32_t q = ts * 8 / 4;
		const uint32_t tp[4] = { q, 3 * q, 0, 2 * q };
		s_ntrk = q / 256;
		s_trk = decode(trk, s_ntrk, 16, 16, 4, tp, x16, y16, 256);
	}
	if (!s_chr || !s_sprg || (s_k == K_WWJ && !s_trk)) {
		rbx_fail("%s: out of memory", g->set);
		la_exit();
		return -1;
	}
	if (s_k == K_PINBO)   // (RGB_444_PROMS: the weights 0x0e / 0x1f / 0x43 / 0x8f)
		for (int i = 0; i < 256; i++) {
			uint32_t c = 0;
			for (int k = 0; k < 3; k++) {
				const int d = pr[i + k * 0x100];
				c = c << 8 | (uint32_t)(0x0e * (d & 1) + 0x1f * ((d >> 1) & 1) + 0x43 * ((d >> 2) & 1) + 0x8f * ((d >> 3) & 1));
			}
			s_pal[i] = c;
		}
	else
		for (int i = 0; i < 0x40; i++)
			s_pal[i] = get_color(pr[i]);
	static const char *const pn[4] = { "1804", "1805", "1806", "1807" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(pn[i]);
	if (s_k == K_LASSO) {
		s_main_clock = s_snd_clock = 11289000 / 16;
		s_chip_clock = 11289000 / 4;
		s_frame_mhz = 61000;
	} else {
		s_main_clock = 18000000 / 24;
		s_snd_clock = s_k == K_PINBO ? 18000000 / 6 : 18000000 / 24;
		s_chip_clock = 18000000 / 6;
		s_frame_mhz = 59000;
	}
	uint32_t rate;
	if (s_k == K_PINBO) {
		for (int i = 0; i < 2; i++)
			ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, 18000000 / 12, AY8910_LEGACY_OUTPUT, 128, 4, 0);   // (0.5 each)
		rate = ay8910_rate(&s_ay[0]);
	} else {
		for (int i = 0; i < 2; i++)
			sn76496_init(&s_sn[i], s_chip_clock, SN76489_CONFIG, 128, 4, 0);   // (0.5 each)
		rate = sn76496_rate(&s_sn[0]);
	}
	if (rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, NPEN)) {
		la_exit();
		return -1;
	}
	la_reset();
	return 0;
}

static int la_state(void *ctx, int load)
{
	int rc = 0;
	rc |= rbx_state_io(ctx, "la", &t, (uint32_t)offsetof(struct la_state, state_end));
	rc |= rbx_state_io(ctx, "main", &s_main, M6502_STATE_SIZE);
	if (s_k == K_PINBO) {
		z80 z = s_z;
		rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
		rc |= rbx_state_io(ctx, "ay0", &s_ay[0], (uint32_t)AY8910_STATE_END);
		rc |= rbx_state_io(ctx, "ay1", &s_ay[1], (uint32_t)AY8910_STATE_END);
		if (!rc && load) {
			z.read_byte = z_read; z.write_byte = z_write; z.port_in = z_in; z.port_out = z_out;
			z.read_map = (const uint8_t *const *)s_zmap; z.userdata = NULL;
			s_z = z;
		}
	} else {
		rc |= rbx_state_io(ctx, "snd", &s_snd, M6502_STATE_SIZE);
		rc |= rbx_state_io(ctx, "sn0", &s_sn[0], sn76496_state_size());
		rc |= rbx_state_io(ctx, "sn1", &s_sn[1], sn76496_state_size());
	}
	if (s_k == K_LASSO)
		rc |= rbx_state_io(ctx, "blit", &s_blit, M6502_STATE_SIZE);
	return rc ? -1 : 0;
}

static int la_save(void *ctx) { return la_state(ctx, 0); }
static int la_load(void *ctx) { return la_state(ctx, 1); }
static int la_supported(const char *m)
{
	return !strcmp(m, "lasso") || !strcmp(m, "chameleo") || !strcmp(m, "wwjgtin") || !strcmp(m, "pinbo");
}

const rbx_driver rbx_drv_lasso = { "Lasso", la_init, la_exit, la_reset, la_frame, la_save, la_load, la_supported,
                                   la_render };
