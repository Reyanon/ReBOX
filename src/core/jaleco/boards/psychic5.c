/*  Psychic 5 / Bombs Away (Jaleco / NMK). Ported from MAME 0.289 src/mame/jaleco/psychic5.cpp (BSD-3-Clause,
    copyright-holders: Roberto Ventura, Leandro Dardini, Yochizo, Nicola Salmoria) and jalblend.cpp (BSD-3-Clause,
    copyright-holders: David Haywood, Angelo Salese, Mariusz Wojcieszek).
    Z80 at 6 MHz (IRQ RST 08h at line 0, RST 10h at line 240), banked ROM, VRAM paged with the I/O and palette RAM;
    sound Z80 at 5 MHz with two YM2203 at 1.5 MHz (the first one's IRQ). Screen raw 6 MHz 394x282 (54 Hz), visible
    0-255 x 16-239, rotated by the frontend. Video: a 16x16 background (Psychic 5: its palette blended with an
    intensity register, a grey mode, the title screen's clipping effect), 16x16 / 32x32 sprites and an 8x8 text layer.
    Psychic 5 draws the sprites through the Jaleco blend (palette alpha: add / subtract per channel): the picture is
    RGB, so it is drawn as RGB and the frame's colours become pens (a table rebuilt each frame).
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

#define LINES 282
#define LINE_CYCLES 394            // (the 6 MHz pixel clock is the Z80's clock)
#define FRAME_MHZ 54001            // set_raw(12 MHz / 2, 394, 0, 256, 282, 16, 240)
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define MAX_PENS 4096
#define HASH_SIZE 8192

enum { M_PSYCHIC5, M_BOMBSA };

static int s_m;
static uint8_t *s_rom, *s_bank, *s_zrom;
static uint32_t s_rom_size, s_bank_size, s_zrom_size;
static rbx_gfx s_gspr, s_gbg, s_gfg;
static int s_port[5];
static z80 s_main, s_snd;
static const uint8_t *s_mmap[256], *s_zmap[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t *s_rgb;                    // the frame as 0xRRGGBB (render side)
static uint32_t s_hkey[HASH_SIZE];
static uint16_t s_hpen[HASH_SIZE], s_hgen[HASH_SIZE], s_gen;

static struct p5_state {
	uint8_t ram_e[0x1000], ram_f8[0x800], ram_d[0x1000], ram_c[0x1000], ram_d1[0x200];
	uint8_t spr[0x600], bgvram[0x2000], fgvram[0x800], bgctrl[5], pal_sp[0x200], pal_bg[0x200], pal_tx[0x200];
	uint8_t zram[0x800];
	uint32_t bgpen[256];          // (the background pens: written by bg_col_w, recomputed at each screen update)
	uint8_t latch, bank_latch, vpage, flip, title, unknown, bg_clip_mode, pad_;
	int sx1, sy1, sy2;
	int main_irq, snd_irq;
	uint32_t snd_acc, ym_acc;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t spr[0x600], bgvram[0x2000], fgvram[0x800], bgctrl[5], pal_sp[0x200], pal_tx[0x200];
	uint32_t bgpen[256];
	uint8_t flip, title;
	int clip[4];   // background clip: min x, max x, min y, max y (screen)
} *s_snap;

static uint8_t z_in_main(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out_main(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- sound ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < (s_m == M_BOMBSA ? 0xc000 : 0x8000)) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a >= 0xc000 && a < 0xc800) return t->zram[a - 0xc000];
	if (a == 0xe000) return t->latch;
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
	if (s_m == M_BOMBSA) {   // (Psychic 5 maps the YM2203s write-only)
		if (port == 0x00 || port == 0x01) return rbx_ym_read(0, port & 1);
		if (port == 0x80 || port == 0x81) return rbx_ym_read(1, port & 1);
	}
	return 0;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port == 0x00 || port == 0x01) rbx_ym_write(0, port & 1, v);
	else if (port == 0x80 || port == 0x81) rbx_ym_write(1, port & 1, v);
}
static void ym_irq(int state) { t->snd_irq = state; }

// ---- main ----
static inline uint32_t pal_rgb(const uint8_t *pal, int color)
{
	const uint8_t lo = pal[color * 2], hi = pal[color * 2 + 1];
	return (uint32_t)(lo >> 4) * 0x110000u | (uint32_t)(lo & 15) * 0x1100u | (uint32_t)(hi >> 4) * 0x11u;
}

static void map_bank(void)
{
	const uint32_t n = s_bank_size / 0x4000;
	const uint32_t bank = t->bank_latch & (n - 1);
	for (int p = 0; p < 0x40; p++)
		s_mmap[0x80 + p] = s_bank + bank * 0x4000 + p * 256;
}

static void bankselect_w(uint8_t v)
{
	if (t->bank_latch != v) {
		t->bank_latch = v;
		map_bank();
	}
}

// (the paged area: Psychic 5 c000-dfff, Bombs Away e000-ffff; o = offset in it)
static uint8_t page_read(uint32_t o)
{
	if (!t->vpage) {
		if (s_m == M_BOMBSA) return t->bgvram[o];
		return o < 0x1000 ? t->bgvram[o] : t->ram_d[o - 0x1000];
	}
	if (o <= 4) return (uint8_t)rbx_port_read(s_port[o]);
	if (o >= 0x308 && o <= 0x30c) return t->bgctrl[o - 0x308];
	if (s_m == M_PSYCHIC5) {
		if (o >= 0x400 && o < 0x600) return t->pal_sp[o - 0x400];
		if (o >= 0x800 && o < 0xa00) return t->pal_bg[o - 0x800];
		if (o >= 0xa00 && o < 0xc00) return t->pal_tx[o - 0xa00];
		if (o >= 0x1000 && o < 0x1800) return t->fgvram[o - 0x1000];
	} else {
		if (o >= 0x800 && o < 0x1000) return t->fgvram[o - 0x800];
		if (o >= 0x1000 && o < 0x1200) return t->pal_sp[o - 0x1000];
		if (o >= 0x1200 && o < 0x1400) return t->pal_bg[o - 0x1200];
		if (o >= 0x1400 && o < 0x1600) return t->pal_tx[o - 0x1400];
	}
	return 0;
}
static void page_write(uint32_t o, uint8_t v)
{
	if (!t->vpage) {
		if (s_m == M_BOMBSA) t->bgvram[o] = v;
		else if (o < 0x1000) t->bgvram[o] = v;
		else t->ram_d[o - 0x1000] = v;
		return;
	}
	if (o >= 0x308 && o <= 0x30c) { t->bgctrl[o - 0x308] = v; return; }
	uint32_t bg = ~0u;
	if (s_m == M_PSYCHIC5) {
		if (o >= 0x400 && o < 0x600) t->pal_sp[o - 0x400] = v;
		else if (o >= 0x800 && o < 0xa00) bg = o - 0x800;
		else if (o >= 0xa00 && o < 0xc00) t->pal_tx[o - 0xa00] = v;
		else if (o >= 0x1000 && o < 0x1800) t->fgvram[o - 0x1000] = v;
	} else {
		if (o >= 0x800 && o < 0x1000) t->fgvram[o - 0x800] = v;
		else if (o >= 0x1000 && o < 0x1200) t->pal_sp[o - 0x1000] = v;
		else if (o >= 0x1200 && o < 0x1400) bg = o - 0x1200;
		else if (o >= 0x1400 && o < 0x1600) t->pal_tx[o - 0x1400] = v;
	}
	if (bg != ~0u) {   // (bg_col_w)
		t->pal_bg[bg] = v;
		t->bgpen[bg >> 1] = pal_rgb(t->pal_bg, (int)(bg >> 1));
	}
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xc000) return s_mmap[a >> 8][a & 0xff];
	if (s_m == M_PSYCHIC5) {
		if (a < 0xe000) return page_read(a - 0xc000u);
		if (a < 0xf000) return t->ram_e[a - 0xe000];
		if (a == 0xf002) return t->bank_latch;
		if (a == 0xf003) return t->vpage;
		if (a >= 0xf200 && a < 0xf800) return t->spr[a - 0xf200];
		if (a >= 0xf800) return t->ram_f8[a - 0xf800];
		return 0;
	}
	if (a < 0xd000) return t->ram_c[a - 0xc000];
	if (a == 0xd002) return t->bank_latch;
	if (a == 0xd003) return t->vpage;
	if (a < 0xd200) return t->ram_d1[a - 0xd000];
	if (a < 0xd800) return t->spr[a - 0xd200];
	if (a < 0xe000) return t->ram_f8[a - 0xd800];
	return page_read(a - 0xe000u);
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (s_m == M_PSYCHIC5) {
		if (a < 0xe000) page_write(a - 0xc000u, v);
		else if (a < 0xf000) t->ram_e[a - 0xe000] = v;
		else if (a >= 0xf200 && a < 0xf800) t->spr[a - 0xf200] = v;
		else if (a >= 0xf800) t->ram_f8[a - 0xf800] = v;
		else switch (a) {
		case 0xf000: t->latch = v; break;
		case 0xf001: if (v & 0x80) t->flip ^= 1; break;   // (coin_counter_w -> flipscreen_w)
		case 0xf002: bankselect_w(v); break;
		case 0xf003: t->vpage = v & 1; break;
		case 0xf005: t->title = v; break;
		}
		return;
	}
	if (a < 0xd000) t->ram_c[a - 0xc000] = v;
	else if (a < 0xd200) {
		switch (a) {
		case 0xd000: t->latch = v; return;
		case 0xd001: if (v & 0x80) t->flip ^= 1; return;
		case 0xd002: bankselect_w(v); return;
		case 0xd003: t->vpage = v & 1; return;
		case 0xd005: t->unknown = v; return;
		}
		t->ram_d1[a - 0xd000] = v;
	} else if (a < 0xd800) t->spr[a - 0xd200] = v;
	else if (a < 0xe000) t->ram_f8[a - 0xd800] = v;
	else page_write(a - 0xe000u, v);
}

// ---- video ----
static inline uint32_t blend3(uint32_t dest, uint32_t add, int alpha)   // (jaleco_blend_device::func, 3 arguments)
{
	int r = (int)(dest >> 16 & 255), g = (int)(dest >> 8 & 255), b = (int)(dest & 255);
	const int ir = (int)(add >> 16 & 255), ig = (int)(add >> 8 & 255), ib = (int)(add & 255);
	if (alpha & 4) { r -= ir; if (r < 0) r = 0; } else { r += ir; if (r > 255) r = 255; }
	if (alpha & 2) { g -= ig; if (g < 0) g = 0; } else { g += ig; if (g > 255) g = 255; }
	if (alpha & 1) { b -= ib; if (b < 0) b = 0; } else { b += ib; if (b > 255) b = 255; }
	return (uint32_t)(r << 16 | g << 8 | b);
}

// (at the screen update, on the machine side: set_background_palette_intensity and the title screen's clip state)
static void update_background(int *clip)
{
	clip[0] = 0; clip[1] = 255; clip[2] = VIS_Y0; clip[3] = VIS_Y0 + VIS_H - 1;
	if (s_m != M_PSYCHIC5 || !(t->bgctrl[4] & 1))
		return;
	const uint16_t in = (uint16_t)(t->pal_sp[0x1ff] | t->pal_sp[0x1fe] << 8);
	const uint32_t irgb = (uint32_t)((in >> 12) & 15) * 0x110000u | (uint32_t)((in >> 8) & 15) * 0x1100u |
	                      (uint32_t)((in >> 4) & 15) * 0x11u;
	const int ix = in & 15;
	for (int i = 0; i < 256; i++) {
		const uint32_t c = pal_rgb(t->pal_bg, i);
		if (t->bgctrl[4] & 2) {
			const uint32_t val = ((c >> 16 & 255) + (c >> 8 & 255) + (c & 255)) / 3;
			t->bgpen[i] = blend3(val * 0x010101u, irgb, ix);
		} else if (!(t->title & 1))
			t->bgpen[i] = blend3(c, irgb, ix);
	}
	if (!(t->title & 1)) {
		t->bg_clip_mode = 0;
		t->sx1 = t->sy1 = t->sy2 = 0;
		return;
	}
	const int sy1_old = t->sy1, sx1_old = t->sx1, sy2_old = t->sy2;
	t->sy1 = t->spr[11];   // sprite 0
	t->sx1 = t->spr[12];
	t->sy2 = t->spr[11 + 128];   // sprite 8
	switch (t->bg_clip_mode) {
	case 0: case 4: if (sy1_old != t->sy1) t->bg_clip_mode++; break;
	case 2: case 6: if (sy2_old != t->sy2) t->bg_clip_mode++; break;
	case 8: case 10: case 12: case 14: if (sx1_old != t->sx1) t->bg_clip_mode++; break;
	case 1: case 5: if (t->sy1 == 0xf0) t->bg_clip_mode++; break;
	case 3: case 7: if (t->sy2 == 0xf0) t->bg_clip_mode++; break;
	case 9: case 11: if (t->sx1 == 0xf0) t->bg_clip_mode++; break;
	case 13: case 15:
		if (sx1_old == 0xf0) t->bg_clip_mode++;
		// fall through
	case 16: if (t->sy1 != 0x00) t->bg_clip_mode = 0; break;
	}
	switch (t->bg_clip_mode) {
	case 0: case 4: case 8: case 12: case 16: clip[0] = clip[1] = clip[2] = clip[3] = 0; break;   // (clip.set(0, 0, 0, 0))
	case 1: clip[2] = t->sy1; break;
	case 3: clip[3] = t->sy2; break;
	case 5: clip[3] = t->sy1; break;
	case 7: clip[2] = t->sy2; break;
	case 9: case 15: clip[0] = t->sx1; break;
	case 11: case 13: clip[1] = t->sx1; break;
	}
	if (t->flip) {
		const int c0 = clip[0], c1 = clip[1], c2 = clip[2], c3 = clip[3];
		clip[0] = 255 - c1; clip[1] = 255 - c0; clip[2] = 255 - c3; clip[3] = 255 - c2;
	}
}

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

static void p5_render(void)
{
	uint32_t pens[768];
	uint8_t alpha[256];
	for (int i = 0; i < 256; i++) {
		pens[i] = pal_rgb(s_snap->pal_sp, i);
		alpha[i] = s_snap->pal_sp[i * 2 + 1] & 15;
		pens[256 + i] = s_snap->bgpen[i];
		pens[512 + i] = pal_rgb(s_snap->pal_tx, i);
	}
	const int bomb = s_m == M_BOMBSA;
	const int spr_base = bomb ? 512 : 0, bg_base = bomb ? 0 : 256, fg_base = bomb ? 256 : 512;
	const int flip = s_snap->flip;
	uint32_t *rgb = s_rgb;
	for (int i = 0; i < VIS_W * VIS_H; i++)
		rgb[i] = 0;
	if (s_snap->bgctrl[4] & 1) {   // (the background tilemap: 16x16, columns of 32)
		const int W = bomb ? 2048 : 1024;
		const int scx = s_snap->bgctrl[0] | s_snap->bgctrl[1] << 8, scy = s_snap->bgctrl[2] | s_snap->bgctrl[3] << 8;
		int y0 = s_snap->clip[2] > VIS_Y0 ? s_snap->clip[2] : VIS_Y0, y1 = s_snap->clip[3] < VIS_Y0 + VIS_H - 1 ? s_snap->clip[3] : VIS_Y0 + VIS_H - 1;
		const int x0 = s_snap->clip[0] > 0 ? s_snap->clip[0] : 0, x1 = s_snap->clip[1] < 255 ? s_snap->clip[1] : 255;
		for (int sy = y0; sy <= y1; sy++) {
			const int ly = (flip ? 255 - sy + scy : sy + scy) & 511;
			uint32_t *d = rgb + (sy - VIS_Y0) * VIS_W;
			for (int x = x0; x <= x1; x++) {
				const int lx = (flip ? 255 - x + scx : x + scx) & (W - 1);
				const int o = ((lx >> 4) * 32 + (ly >> 4)) * 2;
				const int attr = s_snap->bgvram[o + 1];
				const uint32_t code = (uint32_t)(s_snap->bgvram[o] | (attr & 0xc0) << 2);
				const int px = (attr & 0x10) ? 15 - (lx & 15) : (lx & 15), py = (attr & 0x20) ? 15 - (ly & 15) : (ly & 15);
				const uint8_t p = s_gbg.pix[(code % s_gbg.count) * 256 + py * 16 + px];
				d[x] = pens[bg_base + (attr & 15) * 16 + p];
			}
		}
	} else if (bomb)
		for (int i = 0; i < VIS_W * VIS_H; i++)
			rgb[i] = pens[0xff];
	if (bomb || !(s_snap->title & 1))
		for (int o = 0; o < 0x600; o += 16) {   // (draw_sprites)
			const uint8_t *s = s_snap->spr + o;
			const int attr = s[13];
			if (attr & 2)
				continue;
			const uint32_t code = (uint32_t)(s[14] | (attr & 0xc0) << 2);
			const int color = s[15] & 15;
			int fx = (attr & 0x10) != 0, fy = (attr & 0x20) != 0;
			int sx = s[12], sy = s[11];
			const int size = (attr & 0x08) ? 32 : 16;
			if (attr & 0x01) sx -= 256;
			if (attr & 0x04) sy -= 256;
			if (flip) {
				sx = 224 - sx;
				sy = 224 - sy;
				fx = !fx;
				fy = !fy;
			}
			uint32_t codes[4];
			int xs[4], ys[4], n;
			if (size == 32) {
				const int x0 = fx ? 2 : 0, x1 = fx ? 0 : 2, yy0 = fy ? 1 : 0, yy1 = fy ? 0 : 1;
				codes[0] = code + x0 + yy0; xs[0] = sx; ys[0] = sy;
				codes[1] = code + x0 + yy1; xs[1] = sx; ys[1] = sy + 16;
				codes[2] = code + x1 + yy0; xs[2] = sx + 16; ys[2] = sy;
				codes[3] = code + x1 + yy1; xs[3] = sx + 16; ys[3] = sy + 16;
				n = 4;
			} else {
				codes[0] = code;
				xs[0] = flip ? sx + 16 : sx;
				ys[0] = flip ? sy + 16 : sy;
				n = 1;
			}
			for (int k = 0; k < n; k++) {
				const uint8_t *src = s_gspr.pix + (codes[k] % s_gspr.count) * 256;
				for (int j = 0; j < 16; j++) {
					const int yy = ys[k] + j;
					if (yy < VIS_Y0 || yy >= VIS_Y0 + VIS_H) continue;
					uint32_t *d = rgb + (yy - VIS_Y0) * VIS_W;
					const uint8_t *r = src + (fy ? 15 - j : j) * 16;
					for (int i = 0; i < 16; i++) {
						const int xx = xs[k] + i;
						if (xx < 0 || xx >= VIS_W) continue;
						const uint8_t p = r[fx ? 15 - i : i];
						if (p == 15) continue;
						const int pen = spr_base + color * 16 + p;
						if (!bomb && (alpha[pen] & 8))   // (jaleco_blend_device::func)
							d[xx] = blend3(d[xx], pens[pen], alpha[pen]);
						else
							d[xx] = pens[pen];
					}
				}
			}
		}
	for (int sy = VIS_Y0; sy < VIS_Y0 + VIS_H; sy++) {   // (the text layer: 8x8, columns of 32, pen 15 transparent)
		const int ly = flip ? 255 - sy : sy;
		uint32_t *d = rgb + (sy - VIS_Y0) * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = flip ? 255 - x : x;
			const int o = ((lx >> 3) * 32 + (ly >> 3)) * 2;
			const int attr = s_snap->fgvram[o + 1];
			const uint32_t code = (uint32_t)(s_snap->fgvram[o] | (attr & 0xc0) << 2);
			const int px = (attr & 0x10) ? 7 - (lx & 7) : (lx & 7), py = (attr & 0x20) ? 7 - (ly & 7) : (ly & 7);
			const uint8_t p = s_gfg.pix[(code % s_gfg.count) * 64 + py * 8 + px];
			if (p != 15)
				d[x] = pens[fg_base + (attr & 15) * 16 + p];
		}
	}
	// the colours to pens
	rbx_video.palette_used = 0;
	if (++s_gen == 0) {
		memset(s_hgen, 0, sizeof(s_hgen));
		s_gen = 1;
	}
	uint32_t last = ~0u;
	uint16_t lastpen = 0;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint32_t *srow = rgb + y * VIS_W;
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
	update_background(s_snap->clip);
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->bgvram, t->bgvram, sizeof(t->bgvram));
	memcpy(s_snap->fgvram, t->fgvram, sizeof(t->fgvram));
	memcpy(s_snap->bgctrl, t->bgctrl, sizeof(t->bgctrl));
	memcpy(s_snap->pal_sp, t->pal_sp, sizeof(t->pal_sp));
	memcpy(s_snap->pal_tx, t->pal_tx, sizeof(t->pal_tx));
	memcpy(s_snap->bgpen, t->bgpen, sizeof(t->bgpen));
	s_snap->flip = t->flip;
	s_snap->title = t->title;
	rbx_video_frame_done();
}

// ---- frame ----
static void p5_frame(void)
{
	static int32_t tmp[1024];
	rbx_audio.frame_mhz = FRAME_MHZ;
	// (MAME's time 0 is the start of a vblank (line 240): a frame runs lines 240-281 and 0-239, to the next vblank,
	// where the RST 10h comes; RST 08h at line 0; the picture a frame shows is the one the previous frame left)
	vblank_capture();
	for (int i = 0; i < LINES; i++) {
		if (i == LINES - 240) {
			s_main.int_data = 0xcf;
			t->main_irq = 1;
		}
		z80_run(&s_main, s_main.cyc + LINE_CYCLES, &t->main_irq, 1);
		t->snd_acc += 5 * LINE_CYCLES;   // (5 MHz)
		const unsigned long sc = t->snd_acc / 6;
		t->snd_acc -= (uint32_t)sc * 6;
		z80_run(&s_snd, s_snd.cyc + sc, &t->snd_irq, 0);
		t->ym_acc += LINE_CYCLES;   // (1.5 MHz)
		const uint32_t yc = t->ym_acc / 4;
		t->ym_acc -= yc * 4;
		s_mix_n += rbx_ym_advance(0, yc, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		rbx_ym_advance(1, yc, tmp, 1024);
	}
	s_main.int_data = 0xd7;
	t->main_irq = 1;
	rbx_ym_async_take(0, s_mix, s_mix_n);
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

static void p5_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct p5_state, state_end));
	t->bank_latch = 0xff;
	map_bank();
	z_setup(&s_main, main_read, main_write, z_in_main, z_out_main, s_mmap);
	z_setup(&s_snd, snd_read, snd_write, snd_in, snd_out, s_zmap);
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	s_mix_n = 0;
}

static void p5_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gfg);
	free(s_rgb);
	s_rgb = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int p5_supported(const char *machine) { return !strcmp(machine, "psychic5") || !strcmp(machine, "bombsa"); }

static int p5_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "bombsa") ? M_BOMBSA : M_PSYCHIC5;
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t s1, s2, s3;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_bank = rbx_region("bankrom", &s_bank_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	const uint8_t *spr = rbx_region("gfx1", &s1), *bg = rbx_region("gfx2", &s2), *fg = rbx_region("gfx3", &s3);
	if (!s_rom || s_rom_size < 0x8000 || !s_bank || s_bank_size < 0x4000 || (s_bank_size & (s_bank_size - 1)) || !s_zrom ||
	    !spr || !bg || !fg) {
		rbx_fail("%s: ROM regions missing", g->set);
		p5_exit();
		return -1;
	}
	{	// charlayout, spritelayout (packed nibbles)
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static const uint32_t x8[8] = { 0, 4, 8, 12, 16, 20, 24, 28 }, y8[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		uint32_t x16[16], y16[16];
		for (int i = 0; i < 16; i++) {
			x16[i] = (uint32_t)((i & 7) * 4 + (i >> 3) * 512);
			y16[i] = (uint32_t)i * 32;
		}
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 256 }, l16 = { 16, 16, 4, pl, x16, y16, 1024 };
		if (rbx_gfx_decode(&s_gspr, &l16, spr, 1024 * 128) || rbx_gfx_decode(&s_gbg, &l16, bg, 1024 * 128) ||
		    rbx_gfx_decode(&s_gfg, &l8, fg, 1024 * 32)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			p5_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	s_rgb = (uint32_t *)calloc(VIS_W * VIS_H, sizeof(uint32_t));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = 1500000;
	if (s_m == M_BOMBSA) {
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 77;   // (SSG 0.30, FM 1.0)
		yc.gain[3] = 256;
	} else {
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 38;   // (SSG 0.15, FM 0.50)
		yc.gain[3] = 128;
	}
	yc.irq = ym_irq;
	if (!s_snap || !s_rgb || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		p5_exit();
		return -1;
	}
	yc.irq = NULL;
	if (rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1)) {
		rbx_fail("%s: out of memory", g->set);
		p5_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, MAX_PENS)) {
		rbx_fail("%s: out of memory", g->set);
		p5_exit();
		return -1;
	}
	memset(s_mmap, 0, sizeof(s_mmap));
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x80; p++)
		s_mmap[p] = s_rom + p * 256;
	const int zpages = s_m == M_BOMBSA ? 0xc0 : 0x80;
	for (int p = 0; p < zpages; p++)
		if ((uint32_t)p * 256 + 256 <= s_zrom_size)
			s_zmap[p] = s_zrom + p * 256;
	static const char *const names[5] = { "SYSTEM", "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	s_gen = 0;
	memset(s_hgen, 0, sizeof(s_hgen));
	p5_reset();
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

static int p5_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "psychic5", t, (uint32_t)offsetof(struct p5_state, state_end));
	rc |= z_state(ctx, "p5_main", &s_main, load, main_read, main_write, z_in_main, z_out_main, s_mmap);
	rc |= z_state(ctx, "p5_snd", &s_snd, load, snd_read, snd_write, snd_in, snd_out, s_zmap);
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	if (!rc && load)
		map_bank();
	return rc ? -1 : 0;
}

static int p5_save(void *ctx) { return p5_state(ctx, 0); }
static int p5_load(void *ctx) { return p5_state(ctx, 1); }

const rbx_driver rbx_drv_psychic5 = { "Jaleco Psychic 5", p5_init, p5_exit, p5_reset, p5_frame, p5_save, p5_load,
                                      p5_supported, p5_render, NULL };
