/*  Argus / Valtric / Butasan (NMK / Jaleco). Ported from MAME 0.289 src/mame/jaleco/argus.cpp, argus_v.cpp
    (BSD-3-Clause, copyright-holders: Yochizo) and jalblend.cpp (BSD-3-Clause, copyright-holders: David Haywood,
    Angelo Salese, Mariusz Wojcieszek).
    Z80 at 5 MHz (IRQ RST 10h / RST 08h from the scanline timer), banked ROM; sound Z80 at 5 MHz with one (Argus) or
    two YM2203 at 1.5 MHz (the first one's IRQ). Screen 54 Hz, 512 lines, visible 0-255 x 16-239 (Butasan 8-247).
    Video: Argus has a ROM-mapped background (VROM), a RAM background, sprites with a priority bit and an 8x8 text
    layer; Valtric one background (with a mosaic effect); Butasan two backgrounds, paged VRAM and sprites of several
    sizes. The background palette is blended with an intensity register (grey mode too) and the sprites go through the
    Jaleco blend (palette alpha: add / subtract per channel): the picture is RGB, so it is drawn as RGB and the
    frame's colours become pens (a table rebuilt each frame).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define LINES 512
#define LINE_DEN (54 * 512)        // (5 MHz / 54 Hz / 512 lines: cycles per line as a fraction)
#define FRAME_MHZ 54000
#define VIS_W 256
#define MAX_PENS 4096
#define HASH_SIZE 8192

enum { M_ARGUS, M_VALTRIC, M_BUTASAN };

static int s_m, s_vis_y0, s_vis_h;
static uint8_t *s_rom, *s_zrom, *s_vrom0, *s_vrom1;
static uint32_t s_rom_size, s_zrom_size;
static rbx_gfx s_gspr, s_gbg0, s_gbg1, s_gtx;
static int s_port[5];
static z80 s_main, s_snd;
static const uint8_t *s_mmap[256], *s_zmap[256];
static uint8_t s_zero[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t *s_rgb;                    // the frame as 0xRRGGBB (render side)
static uint32_t *s_msrc;                   // (Valtric's mosaic source)
static uint32_t s_hkey[HASH_SIZE];
static uint16_t s_hpen[HASH_SIZE], s_hgen[HASH_SIZE], s_gen;

static struct ar_state {
	uint8_t hi[0x2000];          // e000-ffff (the sprite RAM inside)
	uint8_t pal[0xc00], tx[0x800], bg1[0x800], page[2][0x1000], scroll[12];
	uint8_t zram[0x800];
	uint32_t bgpen[256];         // (the background pens: change_bg_palette, kept like MAME's palette)
	uint16_t intensity;
	uint8_t latch, bank, flip, bg_status, bg1_status, page_latch, mosaic_reg, unknown;
	int mosaic;
	int main_irq, snd_irq;
	uint32_t main_acc, snd_acc, ym_acc;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t spr[0x680], pal[0xc00], tx[0x800], bg0[0x800], bg1[0x800], scroll[12];
	uint32_t bgpen[256];
	uint8_t flip, bg_status, bg1_status;
	int mosaic;
} *s_snap;

static uint8_t z_in_main(z80 *z, uint8_t port) { (void)z; (void)port; return 0; }
static void z_out_main(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- sound ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (s_m == M_BUTASAN) {
		if (a < 0xc000) return a < s_zrom_size ? s_zrom[a] : 0;
		if (a < 0xc800) return t->zram[a - 0xc000];
		if (a == 0xe000) return t->latch;
		return 0;
	}
	if (a < 0x8000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0x8800) return t->zram[a - 0x8000];
	if (a == 0xc000) return t->latch;
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m == M_BUTASAN) {
		if (a >= 0xc000 && a < 0xc800) t->zram[a - 0xc000] = v;
	} else if (a >= 0x8000 && a < 0x8800)
		t->zram[a - 0x8000] = v;
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 0x00 || port == 0x01) return rbx_ym_read(0, port & 1);
	if ((port == 0x80 || port == 0x81) && s_m != M_ARGUS) return rbx_ym_read(1, port & 1);
	return 0;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port == 0x00 || port == 0x01) rbx_ym_write(0, port & 1, v);
	else if ((port == 0x80 || port == 0x81) && s_m != M_ARGUS) rbx_ym_write(1, port & 1, v);   // (Argus: no second chip)
}
static void ym_irq(int state) { t->snd_irq = state; }

// ---- palette ----
static inline uint32_t blend3(uint32_t dest, uint32_t add, int alpha)   // (jaleco_blend_device::func, 3 arguments)
{
	int r = (int)(dest >> 16 & 255), g = (int)(dest >> 8 & 255), b = (int)(dest & 255);
	const int ir = (int)(add >> 16 & 255), ig = (int)(add >> 8 & 255), ib = (int)(add & 255);
	if (alpha & 4) { r -= ir; if (r < 0) r = 0; } else { r += ir; if (r > 255) r = 255; }
	if (alpha & 2) { g -= ig; if (g < 0) g = 0; } else { g += ig; if (g > 255) g = 255; }
	if (alpha & 1) { b -= ib; if (b < 0) b = 0; } else { b += ib; if (b > 255) b = 255; }
	return (uint32_t)(r << 16 | g << 8 | b);
}

static inline uint32_t lohi_rgb(uint8_t lo, uint8_t hi)
{
	return (uint32_t)(lo >> 4) * 0x110000u | (uint32_t)(lo & 15) * 0x1100u | (uint32_t)(hi >> 4) * 0x11u;
}

static void change_bg_palette(int i, int lo_offs, int hi_offs)
{
	const uint16_t in = t->intensity;
	const uint32_t irgb = (uint32_t)((in >> 12) & 15) * 0x110000u | (uint32_t)((in >> 8) & 15) * 0x1100u |
	                      (uint32_t)((in >> 4) & 15) * 0x11u;
	uint32_t c = lohi_rgb(t->pal[lo_offs], t->pal[hi_offs]);
	if (t->bg_status & 2) {
		const uint32_t val = ((c >> 16 & 255) + (c >> 8 & 255) + (c & 255)) / 3;
		c = val * 0x010101u;
	}
	t->bgpen[i] = blend3(c, irgb, in & 15);
}

static void all_bg_palette(void)
{
	if (s_m == M_ARGUS)
		for (int i = 0; i < 256; i++) change_bg_palette(i, 0x400 + i, 0x800 + i);
	else
		for (int i = 0; i < 256; i++) change_bg_palette(i, 0x400 + i * 2, 0x401 + i * 2);
}

static void paletteram_w(uint32_t o, uint8_t v)
{
	t->pal[o] = v;
	if (s_m == M_ARGUS) {
		if (o <= 0xff) {
			if ((o & 0x7f) == 0x7f) {
				t->intensity = (uint16_t)(t->pal[0xff] | t->pal[0x7f] << 8);
				all_bg_palette();
			}
		} else if ((o >= 0x400 && o <= 0x4ff) || (o >= 0x800 && o <= 0x8ff))
			change_bg_palette((int)(o & 0xff), 0x400 | (int)(o & 0xff), 0x800 | (int)(o & 0xff));
	} else if (s_m == M_VALTRIC) {
		if (o == 0x1fe || o == 0x1ff) {
			t->intensity = (uint16_t)(t->pal[0x1ff] | t->pal[0x1fe] << 8);
			all_bg_palette();
		} else if (o >= 0x400 && o <= 0x5ff)
			change_bg_palette((int)((o & 0x1ff) >> 1), (int)(o & ~1u), (int)(o | 1));
	}
	// (the other pens are plain functions of the palette RAM: computed at render)
}

static void bg_status_w(uint8_t v)
{
	if (s_m == M_BUTASAN) { t->bg_status = v; return; }
	if (t->bg_status != v) {
		t->bg_status = v;
		if (v & 2) all_bg_palette();
	}
}

// ---- main ----
static void map_bank(void)
{
	const uint32_t base = 0x10000 + (uint32_t)(t->bank & 7) * 0x4000;
	for (int p = 0; p < 0x40; p++) {
		const uint32_t o = base + (uint32_t)p * 256;
		s_mmap[0x80 + p] = o + 256 <= s_rom_size ? s_rom + o : s_zero;
	}
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return s_mmap[a >> 8][a & 0xff];
	if (a >= 0xe000) return t->hi[a - 0xe000];
	if (a <= 0xc004) return (uint8_t)rbx_port_read(s_port[a - 0xc000]);
	if (s_m == M_BUTASAN) {
		if (a >= 0xc300 && a <= 0xc303) return t->scroll[a - 0xc300];
		if (a >= 0xc308 && a <= 0xc30b) return t->scroll[a - 0xc300];
		if (a >= 0xc400 && a < 0xc800) return t->bg1[a - 0xc400];
		if (a >= 0xc800 && a < 0xd000) return t->pal[a - 0xc800];
		if (a >= 0xd000) {
			const uint32_t o = a - 0xd000u;
			return o <= 0x7ff ? t->page[t->page_latch][o] : t->page[0][o];
		}
		return 0;
	}
	if (a >= 0xc300 && a <= 0xc303 && s_m == M_ARGUS) return t->scroll[a - 0xc300];
	if (a >= 0xc308 && a <= 0xc30b) return t->scroll[a - 0xc300];
	if (a >= 0xc400 && a < 0xd000) return t->pal[a - 0xc400];
	if (a >= 0xd000 && a < 0xd800) return t->tx[a - 0xd000];
	if (a >= 0xd800) return t->bg1[a - 0xd800];
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a >= 0xe000) { t->hi[a - 0xe000] = v; return; }
	switch (a) {
	case 0xc200: t->latch = v; return;
	case 0xc201: t->flip = v & 0x80; return;
	case 0xc202: t->bank = v; map_bank(); return;
	}
	if (s_m == M_BUTASAN) {
		if (a == 0xc100) t->unknown = v;
		else if (a == 0xc203) t->page_latch = v & 1;
		else if ((a >= 0xc300 && a <= 0xc303) || (a >= 0xc308 && a <= 0xc30b)) t->scroll[a - 0xc300] = v;
		else if (a == 0xc304) bg_status_w(v);
		else if (a == 0xc30c) t->bg1_status = v;
		else if (a >= 0xc400 && a < 0xc800) t->bg1[a - 0xc400] = v;
		else if (a >= 0xc800 && a < 0xd000) t->pal[a - 0xc800] = v;
		else if (a >= 0xd000) t->page[t->page_latch][a - 0xd000] = v;
		return;
	}
	if (a >= 0xc300 && a <= 0xc303) {
		if (s_m == M_ARGUS) t->scroll[a - 0xc300] = v;
		else if (a == 0xc300) t->unknown = v;
	} else if (a >= 0xc308 && a <= 0xc30b) t->scroll[a - 0xc300] = v;
	else if (a == 0xc30c) bg_status_w(v);
	else if (a == 0xc30d && s_m == M_VALTRIC) t->mosaic_reg = v;
	else if (a >= 0xc400 && a < 0xd000) paletteram_w(a - 0xc400u, v);
	else if (a >= 0xd000 && a < 0xd800) t->tx[a - 0xd000] = v;
	else if (a >= 0xd800) t->bg1[a - 0xd800] = v;
}

// ---- video ----
static uint16_t pen_of(uint32_t rgb)
{
	uint32_t h = (rgb * 2654435761u) >> 19;   // (13 bits)
	for (;;) {
		if (s_hgen[h] != s_gen) {
			if (rbx_video.palette_used >= MAX_PENS)
				return 0;
			s_hgen[h] = s_gen;
			s_hkey[h] = rgb;
			s_hpen[h] = (uint16_t)rbx_video.palette_used;
			rbx_video.palette[rbx_video.palette_used] = rgb;
			return (uint16_t)rbx_video.palette_used++;
		}
		if (s_hkey[h] == rgb)
			return s_hpen[h];
		h = (h + 1) & (HASH_SIZE - 1);
	}
}

static uint32_t s_pens[896];
static uint8_t s_alpha[256];

// (one 16x16 / 8x8 gfx, pen `trans` transparent, through the blend when the pen's alpha has bit 3)
static void draw_tile(const rbx_gfx *gfx, uint32_t code, int color, int fx, int fy, int sx, int sy, int trans,
                      int size, int blend)
{
	const uint8_t *src = gfx->pix + (code % gfx->count) * (uint32_t)(size * size);
	const int y0 = s_vis_y0, y1 = s_vis_y0 + s_vis_h;
	for (int j = 0; j < size; j++) {
		const int yy = sy + j;
		if (yy < y0 || yy >= y1) continue;
		uint32_t *d = s_rgb + (yy - y0) * VIS_W;
		const uint8_t *r = src + (fy ? size - 1 - j : j) * size;
		for (int i = 0; i < size; i++) {
			const int xx = sx + i;
			if (xx < 0 || xx >= VIS_W) continue;
			const uint8_t p = r[fx ? size - 1 - i : i];
			if (p == trans) continue;
			const int pen = color * 16 + p;
			if (blend && (s_alpha[pen] & 8))
				d[xx] = blend3(d[xx], s_pens[pen], s_alpha[pen]);
			else
				d[xx] = s_pens[pen];
		}
	}
}

// (a 16x16-tile background: the tile at logical (col, row) from get(); pen 15 transparent when `trans`)
typedef uint32_t (*tile_fn)(int col, int row);   // code | color << 16 | flip << 24
static void draw_bg(const rbx_gfx *gfx, tile_fn get, int W, int H, int scx, int scy, int base, int trans)
{
	const int flip = s_snap->flip != 0;
	for (int y = 0; y < s_vis_h; y++) {
		const int sy = y + s_vis_y0;
		const int ly = (flip ? 511 - sy + scy : sy + scy) & (H - 1);
		uint32_t *d = s_rgb + y * VIS_W;
		int x = 0;
		while (x < VIS_W) {
			const int lx = (flip ? 511 - x + scx : x + scx) & (W - 1);
			const uint32_t ti = get(lx >> 4, ly >> 4);
			const uint8_t *src = gfx->pix + ((ti & 0xffff) % gfx->count) * 256;
			const int f = (int)(ti >> 24), color = (int)(ti >> 16 & 255);
			const uint8_t *r = src + ((f & 2) ? 15 - (ly & 15) : (ly & 15)) * 16;
			// the run of pixels in this tile
			int n = flip ? (lx & 15) + 1 : 16 - (lx & 15);
			if (n > VIS_W - x) n = VIS_W - x;
			for (int k = 0; k < n; k++) {
				const int px = flip ? (lx - k) & 15 : (lx + k) & 15;
				const uint8_t p = r[(f & 1) ? 15 - px : px];
				if (!(trans && p == 15))
					d[x + k] = s_pens[base + color * 16 + p];
			}
			x += n;
		}
	}
}

static int s_vrom_offset;
static uint32_t argus_bg0(int col, int row)
{
	int ti = (((s_vrom_offset << 9) + col * 32 + row) & 0x1ffff) << 1;
	const int vo = ti >> 3;
	ti = (s_vrom0[vo & ~1] << 4) | ((s_vrom0[vo | 1] & 7) << 12) | (ti & 0xf);
	const uint8_t lo = s_vrom1[ti], hi = s_vrom1[ti | 1];
	return (uint32_t)(((hi & 0xc0) << 2) | lo) | (uint32_t)(hi & 15) << 16 | (uint32_t)((hi & 0x30) >> 4) << 24;
}
static uint32_t argus_bg1(int col, int row)
{
	const int o = (col * 32 + row) * 2;
	const uint8_t lo = s_snap->bg1[o], hi = s_snap->bg1[o + 1];
	return (uint32_t)lo | (uint32_t)(hi & 15) << 16 | (uint32_t)((hi & 0x30) >> 4) << 24;
}
static uint32_t valtric_bg(int col, int row)
{
	const int o = (col * 32 + row) * 2;
	const uint8_t lo = s_snap->bg1[o], hi = s_snap->bg1[o + 1];
	return (uint32_t)(((hi & 0xc0) << 2) | ((hi & 0x20) << 5) | lo) | (uint32_t)(hi & 15) << 16;
}
static inline int bg_scan(int col, int row) { return (col & 0x0f) | ((row ^ 0x0f) << 4) | ((col & 0x10) << 5); }
static uint32_t butasan_bg0(int col, int row)
{
	const int o = bg_scan(col, row) * 2;
	const uint8_t lo = s_snap->bg0[o], hi = s_snap->bg0[o + 1];
	return (uint32_t)(((hi & 0xc0) << 2) | lo) | (uint32_t)(hi & 15) << 16 | (uint32_t)((hi & 0x30) >> 4) << 24;
}
static uint32_t butasan_bg1(int col, int row)
{
	const int tile = s_snap->bg1[bg_scan(col, row)] | ((s_snap->bg1_status & 2) << 7);
	return (uint32_t)tile | (uint32_t)((tile & 0x80) >> 7) << 16;
}

static void draw_text(int base)
{
	const int flip = s_snap->flip != 0;
	for (int y = 0; y < s_vis_h; y++) {
		const int sy = y + s_vis_y0;
		const int ly = (flip ? 511 - sy : sy) & 255;
		uint32_t *d = s_rgb + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = (flip ? 511 - x : x) & 255;
			const int col = lx >> 3, row = ly >> 3;
			const int o = (s_m == M_BUTASAN ? ((col & 0x1f) | ((row ^ 0x1f) << 5)) : col * 32 + row) * 2;
			const uint8_t lo = s_snap->tx[o], hi = s_snap->tx[o + 1];
			const uint32_t code = (uint32_t)(((hi & 0xc0) << 2) | lo);
			const int px = (hi & 0x10) ? 7 - (lx & 7) : (lx & 7), py = (hi & 0x20) ? 7 - (ly & 7) : (ly & 7);
			const uint8_t p = s_gtx.pix[(code % s_gtx.count) * 64 + py * 8 + px];
			if (p != 15)
				d[x] = s_pens[base + (hi & 15) * 16 + p];
		}
	}
}

static void argus_sprites(int priority)
{
	const uint8_t *spr = s_snap->spr;
	for (int offs = 0; offs < 0x600; offs += 16) {
		const uint8_t *s = spr + offs;
		if (s[15] == 0 && s[11] == 0xf0) continue;
		int sx = s[12], sy = s[11];
		if (s[13] & 1) sx -= 256;
		if (!(s[13] & 2)) sy -= 256;
		const uint32_t tile = (uint32_t)(s[14] | ((s[13] & 0xc0) << 2));
		int fx = (s[13] & 0x10) != 0, fy = (s[13] & 0x20) != 0;
		const int color = s_m == M_ARGUS ? (s[15] & 7) : (s[15] & 15);
		const int pri = (s[15] & 8) >> 3;
		if (s_snap->flip) {
			sx = 240 - sx;
			sy = 240 - sy;
			fx = !fx;
			fy = !fy;
		}
		if (s_m != M_ARGUS || priority != pri)
			draw_tile(&s_gspr, tile, color, fx, fy, sx, sy, 15, 16, 1);
	}
}

static void butasan_sprites(void)
{
	const uint8_t *spr = s_snap->spr;
	for (int offs = 0; offs < 0x680; offs += 16) {
		const uint8_t *s = spr + offs;
		const uint32_t tile = (uint32_t)(s[14] | ((s[15] & 0x0f) << 8));
		int fx = s[8] & 1, fy = (s[8] & 4) != 0;
		const int color = s[9] & 15;
		int sx = s[10], sy = s[12];
		if (s[11] & 1) sx -= 256;
		if (s[13] & 1) sy -= 256;
		sy = 240 - sy;
		if (s_snap->flip) {
			sx = 240 - sx;
			sy = 240 - sy;
			fx = !fx;
			fy = !fy;
		}
		if ((offs >= 0x100 && offs <= 0x2ff) || (offs >= 0x400 && offs <= 0x57f))
			draw_tile(&s_gspr, tile, color, fx, fy, sx, sy, 7, 16, 1);
		else if (offs <= 0x0ff || (offs >= 0x300 && offs <= 0x3ff)) {
			for (int i = 0; i <= 1; i++)
				draw_tile(&s_gspr, tile + (uint32_t)(fx ? 1 - i : i), color, fx, fy, sx + i * 16, sy, 7, 16, 1);
		} else {
			const int n = offs >= 0x620 ? 4 : 2;
			for (int i = 0; i < n; i++)
				for (int j = 0; j < n; j++) {
					const int ri = fy ? n - 1 - i : i, cj = fx ? n - 1 - j : j;
					draw_tile(&s_gspr, tile + (uint32_t)(ri * n + cj), color, fx, fy, sx + j * 16, sy - i * 16, 7, 16, 1);
				}
		}
	}
}

// valtric_state::draw_mosaic on the RGB frame (the screen is 512x512 there: the blocks are aligned to (0, 0))
static void valtric_mosaic(int mosaic)
{
	const int H = 512, Wd = 512;
	int step = mosaic < 0 ? -mosaic : mosaic;
	uint32_t *const src = s_msrc;
	memcpy(src, s_rgb, (size_t)VIS_W * (size_t)s_vis_h * sizeof(uint32_t));
#define MPIX(yy, xx) (((yy) >= s_vis_y0 && (yy) < s_vis_y0 + s_vis_h && (xx) < VIS_W) ? src[((yy) - s_vis_y0) * VIS_W + (xx)] : 0u)
	uint32_t c = 0;
	for (int y = 0; y < Wd + step; y += step)
		for (int x = 0; x < H + step; x += step) {
			if (y < H && x < Wd) c = MPIX(y, x);
			if (mosaic < 0 && y + step - 1 < H && x + step - 1 < Wd) c = MPIX(y + step - 1, x + step - 1);
			for (int yy = 0; yy < step; yy++) {
				const int py = y + yy;
				if (py < s_vis_y0 || py >= s_vis_y0 + s_vis_h) continue;
				uint32_t *d = s_rgb + (py - s_vis_y0) * VIS_W;
				for (int xx = 0; xx < step; xx++)
					if (x + xx < VIS_W) d[x + xx] = c;
			}
		}
#undef MPIX
}

static void ar_render(void)
{
	const uint8_t *pal = s_snap->pal;
	memset(s_alpha, 0, sizeof(s_alpha));
	if (s_m == M_ARGUS) {
		for (int i = 0; i < 128; i++) {
			s_pens[i] = lohi_rgb(pal[i], pal[i + 0x80]);
			s_alpha[i] = pal[i + 0x80] & 15;
		}
		for (int i = 0; i < 256; i++) {
			s_pens[0x80 + i] = s_snap->bgpen[i];
			s_pens[0x180 + i] = lohi_rgb(pal[0x500 + i], pal[0x900 + i]);
			s_pens[0x280 + i] = lohi_rgb(pal[0x700 + i], pal[0xb00 + i]);
		}
	} else if (s_m == M_VALTRIC) {
		for (int i = 0; i < 256; i++) {
			s_pens[i] = lohi_rgb(pal[i * 2], pal[i * 2 + 1]);
			s_alpha[i] = pal[i * 2 + 1] & 15;
			s_pens[0x100 + i] = s_snap->bgpen[i];
			s_pens[0x200 + i] = lohi_rgb(pal[0x600 + i * 2], pal[0x601 + i * 2]);
		}
	} else {
		memset(s_pens, 0, sizeof(s_pens));
		for (int i = 0; i < 256; i++) {
			s_pens[0x100 + i] = lohi_rgb(pal[i * 2], pal[i * 2 + 1]);
			s_pens[0x200 + i] = lohi_rgb(pal[0x600 + i * 2], pal[0x601 + i * 2]);
		}
		for (int i = 0; i < 32; i++) s_pens[0xc0 + i] = lohi_rgb(pal[0x200 + i * 2], pal[0x201 + i * 2]);
		for (int i = 0; i < 16; i++) {
			s_pens[0xe0 + i] = lohi_rgb(pal[0x240 + i * 2], pal[0x241 + i * 2]);
			s_pens[0xf0 + i] = lohi_rgb(pal[0x500 + i * 2], pal[0x501 + i * 2]);
		}
		for (int i = 0; i < 64; i++) {
			s_pens[i] = lohi_rgb(pal[0x400 + i * 2], pal[0x401 + i * 2]);
			s_alpha[i] = pal[0x401 + i * 2] & 15;
		}
		for (int o = 0x480; o < 0x500; o += 2) {
			const int offs = (o & 0x70) | ((o & 0x0f) >> 1);
			const uint32_t c = lohi_rgb(pal[o], pal[o + 1]);
			s_pens[0x40 + offs] = s_pens[0x48 + offs] = c;
			s_alpha[0x40 + offs] = s_alpha[0x48 + offs] = pal[o + 1] & 15;
		}
	}
	const int n = VIS_W * s_vis_h;
	for (int i = 0; i < n; i++)
		s_rgb[i] = 0;
	const uint8_t *sc = s_snap->scroll;
	const int flip = s_snap->flip != 0;
	const int s0x = sc[0] | sc[1] << 8, s0y = sc[2] | sc[3] << 8, s1x = sc[8] | sc[9] << 8, s1y = sc[10] | sc[11] << 8;
	const int b1x = ((flip ? s1x + 256 : s1x) & 0x1ff), b1y = ((flip ? s1y + 256 : s1y) & 0x1ff);
	if (s_m == M_ARGUS) {
		s_vrom_offset = flip ? (sc[1] + 1) & 0xff : sc[1];
		draw_bg(&s_gbg0, argus_bg0, 1024, 512, sc[0], flip ? s0y + 256 : s0y, 0x80, 0);
		argus_sprites(0);
		if (s_snap->bg_status & 1)
			draw_bg(&s_gbg1, argus_bg1, 512, 512, b1x, b1y, 0x180, 1);
		argus_sprites(1);
		draw_text(0x280);
	} else if (s_m == M_VALTRIC) {
		if (s_snap->bg_status & 1) {
			draw_bg(&s_gbg0, valtric_bg, 512, 512, b1x, b1y, 0x100, 0);
			if (s_snap->mosaic)
				valtric_mosaic(s_snap->mosaic);
		}
		argus_sprites(0);
		draw_text(0x200);
	} else {
		if (s_snap->bg_status & 1)
			draw_bg(&s_gbg0, butasan_bg0, 512, 512, flip ? s0x + 256 : s0x, flip ? s0y + 256 : s0y, 0x100, 0);
		if (s_snap->bg1_status & 1)
			draw_bg(&s_gbg1, butasan_bg1, 512, 512, b1x, b1y, 0xc0, 1);
		butasan_sprites();
		draw_text(0x200);
	}
	// the colours to pens
	rbx_video.palette_used = 0;
	if (++s_gen == 0) {
		memset(s_hgen, 0, sizeof(s_hgen));
		s_gen = 1;
	}
	uint32_t last = ~0u;
	uint16_t lastpen = 0;
	for (int y = 0; y < s_vis_h; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint32_t *srow = s_rgb + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			if (srow[x] != last) {
				last = srow[x];
				lastpen = pen_of(last);
			}
			d[x] = lastpen;
		}
	}
	if (!rbx_video.palette_used)
		rbx_video.palette_used = 1;
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	if (s_m == M_VALTRIC && (t->bg_status & 1) && t->mosaic_reg != 0x80) {   // (draw_mosaic's state, at the update)
		t->mosaic = 0x0f - (t->mosaic_reg & 0x0f);
		if (t->mosaic) t->mosaic++;
		if (t->mosaic_reg & 0x80) t->mosaic = -t->mosaic;
	}
	if (s_m == M_BUTASAN) {
		memcpy(s_snap->spr, t->hi + 0x1000, 0x680);
		memcpy(s_snap->bg0, t->page[0], 0x800);
		memcpy(s_snap->tx, t->page[1], 0x800);
		memcpy(s_snap->bg1, t->bg1, 0x400);
		memcpy(s_snap->pal, t->pal, 0x800);
	} else {
		memcpy(s_snap->spr, t->hi + 0x1200, 0x600);
		memcpy(s_snap->tx, t->tx, 0x800);
		memcpy(s_snap->bg1, t->bg1, 0x800);
		memcpy(s_snap->pal, t->pal, 0xc00);
		memcpy(s_snap->bgpen, t->bgpen, sizeof(t->bgpen));
	}
	memcpy(s_snap->scroll, t->scroll, sizeof(t->scroll));
	s_snap->flip = t->flip;
	s_snap->bg_status = t->bg_status;
	s_snap->bg1_status = t->bg1_status;
	s_snap->mosaic = t->mosaic;
	rbx_video_frame_done();
}

// ---- frame ----
static void ar_frame(void)
{
	static int32_t tmp[1024];
	rbx_audio.frame_mhz = FRAME_MHZ;
	// (MAME's time 0 is the start of a vblank (line 240, Butasan 248), where the RST 10h comes; RST 08h at line 16
	// (Butasan 8); the screen update at the frame's end, before the RST 10h, matches MAME's frames)
	const int irq08 = s_m == M_BUTASAN ? LINES - 248 + 8 : LINES - 240 + 16;
	for (int i = 0; i < LINES; i++) {
		if (i == irq08) {
			s_main.int_data = 0xcf;
			t->main_irq = 1;
		}
		t->main_acc += 5000000;
		const uint32_t mc = t->main_acc / LINE_DEN;
		t->main_acc -= mc * LINE_DEN;
		z80_run(&s_main, s_main.cyc + mc, &t->main_irq, 1);
		z80_run(&s_snd, s_snd.cyc + mc, &t->snd_irq, 0);
		t->ym_acc += 1500000;
		const uint32_t yc = t->ym_acc / LINE_DEN;
		t->ym_acc -= yc * LINE_DEN;
		s_mix_n += rbx_ym_advance(0, yc, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (s_m != M_ARGUS)
			rbx_ym_advance(1, yc, tmp, 1024);
	}
	vblank_capture();
	s_main.int_data = 0xd7;
	t->main_irq = 1;
	rbx_ym_async_take(0, s_mix, s_mix_n);
	if (s_m != M_ARGUS)
		rbx_ym_async_take(1, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t),
                    uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t), const uint8_t **map)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = in;
	z->port_out = out;
	z->read_map = map;
}

static void ar_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct ar_state, state_end));
	t->bg_status = 1;          // (reset_common)
	t->bg1_status = 1;
	t->mosaic_reg = 0x0f;
	map_bank();
	z_setup(&s_main, main_read, main_write, z_in_main, z_out_main, s_mmap);
	z_setup(&s_snd, snd_read, snd_write, snd_in, snd_out, s_zmap);
	rbx_ym_reset(0);
	if (s_m != M_ARGUS)
		rbx_ym_reset(1);
	s_mix_n = 0;
}

static void ar_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gbg0);
	rbx_gfx_free(&s_gbg1);
	rbx_gfx_free(&s_gtx);
	free(s_rgb);
	s_rgb = NULL;
	free(s_msrc);
	s_msrc = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int ar_supported(const char *machine)
{
	return !strcmp(machine, "argus") || !strcmp(machine, "valtric") || !strcmp(machine, "butasan");
}

static int ar_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "butasan") ? M_BUTASAN : !strcmp(g->machine, "valtric") ? M_VALTRIC : M_ARGUS;
	s_vis_y0 = s_m == M_BUTASAN ? 8 : 16;
	s_vis_h = s_m == M_BUTASAN ? 240 : 224;
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t s1, s2, s3, s4, v0 = 0, v1 = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	const uint8_t *g1 = rbx_region("gfx1", &s1), *g2 = rbx_region("gfx2", &s2), *g3 = rbx_region("gfx3", &s3);
	const uint8_t *g4 = s_m == M_VALTRIC ? NULL : rbx_region("gfx4", &s4);
	s_vrom0 = s_m == M_ARGUS ? rbx_region("vrom1", &v0) : NULL;
	s_vrom1 = s_m == M_ARGUS ? rbx_region("vrom2", &v1) : NULL;
	if (!s_rom || s_rom_size < 0x10000 || !s_zrom || !g1 || !g2 || !g3 || (s_m != M_VALTRIC && !g4) ||
	    (s_m == M_ARGUS && (!s_vrom0 || v0 < 0x8000 || !s_vrom1 || v1 < 0x8000))) {
		rbx_fail("%s: ROM regions missing", g->set);
		ar_exit();
		return -1;
	}
	{	// gfx_8x8x4_col_2x2_group_packed_msb, gfx_8x8x4_packed_msb
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static const uint32_t x8[8] = { 0, 4, 8, 12, 16, 20, 24, 28 }, y8[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		uint32_t x16[16], y16[16];
		for (int i = 0; i < 16; i++) {
			x16[i] = (uint32_t)((i & 7) * 4 + (i >> 3) * 512);
			y16[i] = (uint32_t)i * 32;
		}
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 256 }, l16 = { 16, 16, 4, pl, x16, y16, 1024 };
		int rc;
		if (s_m == M_VALTRIC)   // (sprites, background, text)
			rc = rbx_gfx_decode(&s_gspr, &l16, g1, s1) || rbx_gfx_decode(&s_gbg0, &l16, g2, s2) ||
			     rbx_gfx_decode(&s_gtx, &l8, g3, s3);
		else   // (sprites, BG0, BG1, text)
			rc = rbx_gfx_decode(&s_gspr, &l16, g1, s1) || rbx_gfx_decode(&s_gbg0, &l16, g2, s2) ||
			     rbx_gfx_decode(&s_gbg1, &l16, g3, s3) || rbx_gfx_decode(&s_gtx, &l8, g4, s4);
		if (rc) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			ar_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	s_rgb = (uint32_t *)calloc((size_t)VIS_W * (size_t)s_vis_h, sizeof(uint32_t));
	s_msrc = (uint32_t *)calloc((size_t)VIS_W * (size_t)s_vis_h, sizeof(uint32_t));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = 1500000;
	if (s_m == M_BUTASAN) {
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 77;   // (SSG 0.30, FM 1.0)
		yc.gain[3] = 256;
	} else {
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 38;   // (SSG 0.15, FM 0.50)
		yc.gain[3] = 128;
	}
	yc.irq = ym_irq;
	if (!s_snap || !s_rgb || !s_msrc || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		ar_exit();
		return -1;
	}
	yc.irq = NULL;
	if (s_m != M_ARGUS && (rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1))) {
		rbx_fail("%s: out of memory", g->set);
		ar_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, s_vis_h, MAX_PENS)) {
		rbx_fail("%s: out of memory", g->set);
		ar_exit();
		return -1;
	}
	memset(s_mmap, 0, sizeof(s_mmap));
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x80; p++)
		s_mmap[p] = s_rom + p * 256;
	const int zpages = s_m == M_BUTASAN ? 0xc0 : 0x80;
	for (int p = 0; p < zpages; p++)
		if ((uint32_t)p * 256 + 256 <= s_zrom_size)
			s_zmap[p] = s_zrom + p * 256;
	static const char *const names[5] = { "SYSTEM", "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	s_gen = 0;
	memset(s_hgen, 0, sizeof(s_hgen));
	ar_reset();
	return 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), uint8_t (*in)(z80 *, uint8_t),
                   void (*out)(z80 *, uint8_t, uint8_t), const uint8_t **map)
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
		*z = c;
	}
	return rc;
}

static int ar_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "argus", t, (uint32_t)offsetof(struct ar_state, state_end));
	rc |= z_state(ctx, "ar_main", &s_main, load, main_read, main_write, z_in_main, z_out_main, s_mmap);
	rc |= z_state(ctx, "ar_snd", &s_snd, load, snd_read, snd_write, snd_in, snd_out, s_zmap);
	rc |= rbx_ym_state(0, ctx, load);
	if (s_m != M_ARGUS)
		rc |= rbx_ym_state(1, ctx, load);
	if (!rc && load)
		map_bank();
	return rc ? -1 : 0;
}

static int ar_save(void *ctx) { return ar_state(ctx, 0); }
static int ar_load(void *ctx) { return ar_state(ctx, 1); }

const rbx_driver rbx_drv_argus = { "Jaleco Argus", ar_init, ar_exit, ar_reset, ar_frame, ar_save, ar_load,
                                   ar_supported, ar_render, NULL };
