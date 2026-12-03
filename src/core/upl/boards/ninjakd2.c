/*  UPL's "sprite framebuffer" hardware (Ninja-Kid II, Mutant Night, Ark Area, Atomic Robo-kid, Omega Fighter).
    Ported from MAME 0.289 src/mame/upl/ninjakd2.cpp (BSD-3-Clause, copyright-holders: Roberto Ventura, Leandro Dardini,
    Yochizo, Nicola Salmoria).
    A Z80 at 6 MHz (IRQ at vblank, RST 10h), a sound Z80 at 5 MHz (Ninja-Kid II: an NEC MC-8123, machine/mc8123.c)
    with two YM2203s and (Ninja-Kid II) 8-bit samples played at 16.3 kHz. Video: an 8x8 text layer, one (Robo-kid,
    Omega Fighter: three banked) 16x16 background layer(s) and 16x16 / 32x32 sprites drawn into a frame buffer that is
    kept from frame to frame (the "overdraw" mode leaves the trails, cleared by a palette stencil).
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the flipped screen is the picture turned around (cocktail only).
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/mc8123.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define VIS_Y0 32
#define VIS_H 192
#define FPS_MHZ 59610
#define MAIN_CLOCK 6000000
#define SND_CLOCK 5000000
#define YM_CLOCK 1500000
#define PCM_RATE 16300

enum { M_NINJAKD2, M_MNIGHT, M_ROBOKID, M_OMEGAF };
static int s_m, s_arkarea, s_encrypted, s_bootleg;
static uint8_t *s_rom, *s_srom, *s_pcm;
static uint32_t s_rom_size, s_srom_size, s_pcm_size;
static uint8_t *s_sop;              // the sound CPU's opcode space (64 KB)
static rbx_gfx s_chars, s_sprites, s_tiles[3];
static int s_ntiles;
static int s_banks;
static int s_port[5];               // KEYCOIN PAD1 PAD2 DIPSW1 DIPSW2
static z80 s_main, s_snd;
static int32_t *s_mix;
static int s_mix_n;
#define MIX_CAP 4096
static uint16_t *s_sprbm;           // the sprite frame buffer, 256 x 256 pens (0xf: none)
static int s_fg_base, s_pal_colors;

static struct nk_state {
	uint8_t mem[0x4000];            // 0xc000-0xffff: what each map puts there
	uint8_t bgram[3][0x2000];       // Robo-kid / Omega Fighter: the banked background RAM
	uint8_t bgbank[3];
	int bgsx[3], bgsy[3];
	uint8_t bgon[3];
	uint8_t sram[0x800];
	uint8_t bank, latch, snd_reset, flip, overdraw;
	uint8_t prot[3], prot_input;
	uint32_t prot_tick;
	int main_irq, snd_irq;
	// samples
	uint32_t pcm_pos, pcm_end, pcm_frac;
	uint8_t pcm_on;
	uint64_t frac_m, frac_s, ym_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t fg[0x800], bg[0x800];
	uint8_t bgram[3][0x2000];
	uint8_t bgbank[3];
	int bgsx[3], bgsy[3];
	uint8_t bgon[3], flip;
	uint8_t pal[0x800];
	uint16_t spr[VIS_H * 256];
} *s_snap;

// the RAM of 0xc000-0xffff of each map
static int s_pal_off, s_fg_off, s_bg_off, s_spr_off;

static void snd_setup(void);

// ---- the main CPU ----
static uint8_t prot_r(int offset)   // (omegaf io_protection_r)
{
	uint8_t r = 0xff;
	switch (b.prot[1] & 3) {
	case 0:
		if (offset == 1)
			switch (b.prot[0] & 0xe0) {
			case 0x00:
				++b.prot_tick;
				if (b.prot_tick & 1)
					r = 0x00;
				else
					switch (b.prot_input) {
					case 0x00: r = 0x80 | 0x02; break;
					case 0x8c: r = 0x80 | 0x1f; break;
					case 0x89: r = 0x80 | 0x0b; break;
					}
				break;
			case 0x20: r = 0xc7; break;
			case 0x60: r = 0x00; break;
			case 0x80: r = (uint8_t)(0x20 | (b.prot_input & 0x1f)); break;
			case 0xc0: r = (uint8_t)(0x60 | (b.prot_input & 0x1f)); break;
			}
		break;
	case 1:
		if (offset < 2) r = (uint8_t)rbx_port_read(s_port[3 + offset]);
		else r = 0x02;
		break;
	case 2:
		if (offset < 2) r = (uint8_t)rbx_port_read(s_port[1 + offset]);
		else r = 0x01;
		break;
	}
	return r;
}
static void prot_w(int offset, uint8_t v)
{
	if (offset == 2 && (v & 1) && !(b.prot[2] & 1))
		b.prot_input = b.prot[0];
	b.prot[offset] = v;
}

static void bg_ctrl(int layer, int offset, uint8_t v)
{
	switch (offset) {
	case 0: b.bgsx[layer] = (b.bgsx[layer] & ~0xff) | v; break;
	case 1: b.bgsx[layer] = (b.bgsx[layer] & 0xff) | (v << 8); break;
	case 2: b.bgsy[layer] = (b.bgsy[layer] & ~0xff) | v; break;
	case 3: b.bgsy[layer] = (b.bgsy[layer] & 0xff) | (v << 8); break;
	case 4: b.bgon[layer] = v & 1; break;
	}
}

static void soundreset_w(uint8_t v)
{
	const int r = (v >> 4) & 1;
	if (r && !b.snd_reset) {   // (held in reset; it runs from its reset state on the release)
		const unsigned long cyc = s_snd.cyc;
		z80_init(&s_snd);
		s_snd.cyc = cyc;
		snd_setup();
	}
	b.snd_reset = (uint8_t)r;
	b.flip = (v >> 7) & 1;
}

static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_rom[a];
	if (a < 0xc000) return s_rom[0x10000 + (uint32_t)b.bank * 0x4000 + (a - 0x8000)];
	switch (s_m) {
	case M_NINJAKD2:
		if (a >= 0xc000 && a <= 0xc004) return (uint8_t)rbx_port_read(s_port[a - 0xc000]);
		if (a < 0xc800) return 0;
		break;
	case M_MNIGHT:
		if (a >= 0xf800 && a <= 0xf804) return (uint8_t)rbx_port_read(s_port[a - 0xf800]);
		if (a >= 0xf600) return 0;
		break;
	case M_ROBOKID:
		if (a >= 0xd000 && a < 0xdc00) {
			const int l = 2 - ((a - 0xd000) >> 10);
			return b.bgram[l][((b.bgbank[l] << 10) | (a & 0x3ff)) & 0x7ff];
		}
		if (a >= 0xdc00 && a <= 0xdc04) return (uint8_t)rbx_port_read(s_port[a - 0xdc00]);
		if (a >= 0xdc00 && a < 0xe000) return 0;
		break;
	default:   // M_OMEGAF
		if (a == 0xc000) return (uint8_t)rbx_port_read(s_port[0]);
		if (a >= 0xc001 && a <= 0xc003) return prot_r(a - 0xc001);
		if (a == 0xc1e7) return 0xff;
		if (a >= 0xc400 && a < 0xd000) {
			const int l = (a - 0xc400) >> 10;
			return b.bgram[l][((b.bgbank[l] << 10) | (a & 0x3ff)) & 0x1fff];
		}
		if (a < 0xc400) return 0;
		break;
	}
	return b.mem[a - 0xc000];
}

static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	switch (s_m) {
	case M_NINJAKD2:
	case M_MNIGHT: {
		const uint16_t io = s_m == M_NINJAKD2 ? 0xc200 : 0xfa00;
		if (a >= io && a < io + 0x10) {
			switch (a - io) {
			case 0: b.latch = v; return;
			case 1: soundreset_w(v); return;
			case 2: b.bank = (uint8_t)(v & (s_banks - 1)); return;
			case 3: b.overdraw = v & 1; return;
			default:
				if (a - io >= 8 && a - io <= 12) bg_ctrl(0, a - io - 8, v);
				return;
			}
		}
		if (s_m == M_NINJAKD2 && a < 0xc800) return;
		if (s_m == M_MNIGHT && a >= 0xf600 && a < 0xfa00) return;
		break;
	}
	case M_ROBOKID:
		if (a >= 0xd000 && a < 0xdc00) {
			const int l = 2 - ((a - 0xd000) >> 10);
			b.bgram[l][((b.bgbank[l] << 10) | (a & 0x3ff)) & 0x7ff] = v;
			return;
		}
		if (a >= 0xdc00 && a < 0xe000) {
			switch (a) {
			case 0xdc00: b.latch = v; break;
			case 0xdc01: soundreset_w(v); break;
			case 0xdc02: b.bank = (uint8_t)(v & (s_banks - 1)); break;
			case 0xdc03: b.overdraw = v & 1; break;
			default:
				if (a >= 0xdd00 && (a & 0xff) <= 5) {
					const int l = (a >> 8) - 0xdd;
					if ((a & 0xff) == 5) b.bgbank[l] = v & 1;
					else bg_ctrl(l, a & 0xff, v);
				}
				break;
			}
			return;
		}
		break;
	default:   // M_OMEGAF
		if (a < 0xc400) {
			switch (a) {
			case 0xc000: b.latch = v; break;
			case 0xc001: soundreset_w(v); break;
			case 0xc002: b.bank = (uint8_t)(v & (s_banks - 1)); break;
			case 0xc003: b.overdraw = v & 1; break;
			case 0xc004: case 0xc005: case 0xc006: prot_w(a - 0xc004, v); break;
			default:
				if (a >= 0xc100 && (a & 0xff) <= 5) {
					const int l = (a >> 8) - 0xc1;
					if ((a & 0xff) == 5) b.bgbank[l] = v & 7;
					else bg_ctrl(l, a & 0xff, v);
				}
				break;
			}
			return;
		}
		if (a < 0xd000) {
			const int l = (a - 0xc400) >> 10;
			b.bgram[l][((b.bgbank[l] << 10) | (a & 0x3ff)) & 0x1fff] = v;
			return;
		}
		break;
	}
	b.mem[a - 0xc000] = v;
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return a < s_srom_size ? s_srom[a] : 0;
	if (a < 0xc800) return b.sram[a - 0xc000];
	if (a == 0xe000) return b.latch;
	return 0;
}
static void pcm_play_w(uint8_t v)
{
	const uint32_t start = (uint32_t)v << 8;
	uint32_t end = start;
	while (end < s_pcm_size && s_pcm[end] != 0x00)
		++end;
	if (end > start) {
		b.pcm_pos = start;
		b.pcm_end = end;
		b.pcm_frac = 0;
		b.pcm_on = 1;
	} else
		b.pcm_on = 0;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800) b.sram[a - 0xc000] = v;
	else if (a == 0xf000 && s_pcm) pcm_play_w(v);
}
static void snd_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00 || p == 0x01) rbx_ym_write(0, p & 1, v);
	else if (p == 0x80 || p == 0x81) rbx_ym_write(1, p & 1, v);
}
static uint8_t snd_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p == 0x00 || p == 0x01) return rbx_ym_read(0, p & 1);
	if (p == 0x80 || p == 0x81) return rbx_ym_read(1, p & 1);
	return 0xff;
}
static void ym_irq(int state) { b.snd_irq = state; }

// ---- video ----
static inline const uint8_t *tile_px(const rbx_gfx *g, uint32_t code)
{
	return g->pix + (size_t)rbx_wrap(code, g->count) * (size_t)(g->width * g->height);
}

// the sprites into the frame buffer (update_sprites: erase_sprites, draw_sprites)
static int stencil(uint16_t pal)
{
	switch (s_m) {
	case M_ROBOKID: return (pal & 0xf0) < 0xe0;
	case M_OMEGAF: return 1;
	default: return (pal & 0xf0) == 0xf0;
	}
}
static void update_sprites(void)
{
	if (!b.overdraw)
		for (int i = 0; i < 256 * 256; i++)
			s_sprbm[i] = 0xf;
	else
		for (int i = 0; i < 256 * 256; i++)
			if (stencil(s_sprbm[i]))
				s_sprbm[i] = 0xf;
	const int robo = s_m >= M_ROBOKID;
	const int bxs = robo ? 1 : 0, bys = robo ? 0 : 1;
	const int spr_base = robo ? 0x200 : 0x100;
	const uint8_t *p = b.mem + s_spr_off + 11;
	int drawn = 0;
	for (;;) {
		if (p >= b.mem + 0x4000 - 5)
			return;
		if (p[2] & 2) {
			int sx = p[1] - ((p[2] & 0x01) << 8);
			int sy = p[0];
			int code = p[3] | ((((p[2] >> 3) & 1) << 2 | ((p[2] >> 7) & 1) << 1 | ((p[2] >> 6) & 1)) << 8);
			int flipx = (p[2] >> 4) & 1, flipy = (p[2] >> 5) & 1;
			const int color = p[4] & 0x0f;
			const int big = (p[2] >> 2) & 1;
			if (b.flip) {
				sx = 240 - 16 * big - sx;
				sy = 240 - 16 * big - sy;
				flipx ^= 1;
				flipy ^= 1;
			}
			if (big) {
				code &= ~3;
				code ^= flipx << bxs;
				code ^= flipy << bys;
			}
			for (int y = 0; y <= big; ++y)
				for (int x = 0; x <= big; ++x) {
					const uint8_t *t = tile_px(&s_sprites, (uint32_t)(code ^ (x << bxs) ^ (y << bys)));
					const int ox = sx + 16 * x, oy = sy + 16 * y;
					for (int yy = 0; yy < 16; yy++) {
						const int py = oy + yy;
						if (py < 0 || py > 255)
							continue;
						const uint8_t *row = t + (flipy ? 15 - yy : yy) * 16;
						uint16_t *d = s_sprbm + py * 256;
						for (int xx = 0; xx < 16; xx++) {
							const int px = ox + xx;
							if (px < 0 || px > 255)
								continue;
							const uint8_t pen = row[flipx ? 15 - xx : xx];
							if (pen != 0xf)
								d[px] = (uint16_t)(spr_base + color * 16 + pen);
						}
					}
					if (++drawn >= 96)
						return;
				}
		} else if (++drawn >= 96)
			return;
		p += 16;
	}
}

// a 16x16 background layer of the frame: ninjakd2 / mnight (rows, 32 x 32) or Robo-kid / Omega Fighter (banked)
static void draw_bg(uint16_t *bm, int pitch, int layer, int transparent)
{
	const int robo = s_m >= M_ROBOKID;
	const int wide = s_m == M_OMEGAF ? 2048 : 512;
	const uint8_t *ram = robo ? s_snap->bgram[layer] : s_snap->bg;
	const rbx_gfx *g = robo ? &s_tiles[layer] : &s_tiles[0];
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (VIS_Y0 + y + s_snap->bgsy[layer]) & 511;
		uint16_t *d = bm + y * pitch;
		int x = 0, tx = s_snap->bgsx[layer] & (wide - 1);
		while (x < 256) {
			const int px0 = tx & 15;
			int n = 16 - px0;
			if (n > 256 - x)
				n = 256 - x;
			const int col = tx >> 4, row = ty >> 4;
			int idx;
			if (!robo)
				idx = row * 32 + col;
			else if (s_m == M_ROBOKID)
				idx = (col & 0x0f) | ((row & 0x1f) << 4) | ((col & 0x10) << 5);
			else
				idx = (col & 0x0f) | ((row & 0x1f) << 4) | ((col & 0x70) << 5);
			const uint8_t lo = ram[idx * 2], hi = ram[idx * 2 + 1];
			int code, flipx = 0, flipy = 0;
			if (robo)
				code = ((hi & 0x10) << 7) | ((hi & 0x20) << 5) | ((hi & 0xc0) << 2) | lo;
			else if (s_m == M_MNIGHT) {
				code = ((hi & 0x10) << 6) | ((hi & 0xc0) << 2) | lo;
				flipy = (hi >> 5) & 1;
			} else {
				code = ((hi & 0xc0) << 2) | lo;
				flipx = (hi >> 4) & 1;
				flipy = (hi >> 5) & 1;
			}
			const int base = (hi & 0x0f) * 16;
			const uint8_t *src = tile_px(g, (uint32_t)code) + ((flipy ? 15 - (ty & 15) : (ty & 15)) * 16);
			uint16_t *dp = d + x;
			for (int k = 0; k < n; k++) {
				const int sxp = px0 + k;
				const uint8_t pen = src[flipx ? 15 - sxp : sxp];
				if (!transparent || pen != 0xf)
					dp[k] = (uint16_t)(base + pen);
			}
			x += n;
			tx = (tx + n) & (wide - 1);
		}
	}
}

static uint32_t pal_rgb(int i)
{
	const uint8_t *p = s_snap->pal + i * 2;
	if (s_m >= M_ROBOKID) {   // (RRRRGGGGBBBBRGBx)
		const uint16_t raw = (uint16_t)(p[0] << 8 | p[1]);
		const int r = ((raw >> 11) & 0x1e) | ((raw >> 3) & 1);
		const int g = ((raw >> 7) & 0x1e) | ((raw >> 2) & 1);
		const int bl = ((raw >> 3) & 0x1e) | ((raw >> 1) & 1);
		return (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2));
	}
	const int r = p[0] >> 4, g = p[0] & 15, bl = p[1] >> 4;   // (RGBx_444)
	return (uint32_t)(r * 0x11) << 16 | (uint32_t)(g * 0x11) << 8 | (uint32_t)(bl * 0x11);
}

static void nk_render(void)
{
	for (int i = 0; i < s_pal_colors; i++)
		rbx_video.palette[i] = pal_rgb(i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		memset(bm + y * pitch, 0, 256 * 2);
	const int nl = s_m >= M_ROBOKID ? 3 : 1;
	const int spr_after = s_m == M_OMEGAF ? 3 : s_m == M_ROBOKID ? 2 : 1;
	for (int l = 0; l < nl; l++) {
		if (l == spr_after)
			goto sprites;
back:
		if (s_snap->bgon[l])
			draw_bg(bm, pitch, l, s_m == M_OMEGAF || (s_m == M_ROBOKID && l > 0));
		continue;
sprites:
		for (int y = 0; y < VIS_H; y++) {
			const uint16_t *s = s_snap->spr + y * 256;
			uint16_t *d = bm + y * pitch;
			for (int x = 0; x < 256; x++)
				if (s[x] != 0xf)
					d[x] = s[x];
		}
		goto back;
	}
	if (spr_after >= nl)
		for (int y = 0; y < VIS_H; y++) {
			const uint16_t *s = s_snap->spr + y * 256;
			uint16_t *d = bm + y * pitch;
			for (int x = 0; x < 256; x++)
				if (s[x] != 0xf)
					d[x] = s[x];
		}
	for (int y = 0; y < VIS_H; y++) {   // the text layer (32 x 32 rows, pen 15 clear)
		const int ty = VIS_Y0 + y;
		uint16_t *d = bm + y * pitch;
		for (int cx = 0; cx < 32; cx++) {
			const int idx = (ty >> 3) * 32 + cx;
			const uint8_t lo = s_snap->fg[idx * 2], hi = s_snap->fg[idx * 2 + 1];
			const int code = ((hi & 0xc0) << 2) | lo, fx = (hi >> 4) & 1, fy = (hi >> 5) & 1;
			const int base = s_fg_base + (hi & 0x0f) * 16;
			const uint8_t *src = tile_px(&s_chars, (uint32_t)code) + (fy ? 7 - (ty & 7) : (ty & 7)) * 8;
			uint16_t *dp = d + cx * 8;
			for (int k = 0; k < 8; k++) {
				const uint8_t pen = src[fx ? 7 - k : k];
				if (pen != 0xf)
					dp[k] = (uint16_t)(base + pen);
			}
		}
	}
	if (s_snap->flip)
		for (int y = 0; y < VIS_H / 2; y++) {
			uint16_t *p = bm + y * pitch, *q = bm + (VIS_H - 1 - y) * pitch;
			for (int x = 0; x < 256; x++) {
				const uint16_t t = p[x];
				p[x] = q[255 - x];
				q[255 - x] = t;
			}
		}
}

static void vblank(void)
{
	update_sprites();
	rbx_video_wait_idle();
	memcpy(s_snap->fg, b.mem + s_fg_off, 0x800);
	if (s_bg_off >= 0)
		memcpy(s_snap->bg, b.mem + s_bg_off, 0x800);
	memcpy(s_snap->bgram, b.bgram, sizeof(b.bgram));
	memcpy(s_snap->bgbank, b.bgbank, sizeof(b.bgbank));
	memcpy(s_snap->bgsx, b.bgsx, sizeof(b.bgsx));
	memcpy(s_snap->bgsy, b.bgsy, sizeof(b.bgsy));
	memcpy(s_snap->bgon, b.bgon, sizeof(b.bgon));
	s_snap->flip = b.flip;
	memcpy(s_snap->pal, b.mem + s_pal_off, (size_t)s_pal_colors * 2);
	memcpy(s_snap->spr, s_sprbm + VIS_Y0 * 256, sizeof(s_snap->spr));
	rbx_video_frame_done();
}

// ---- frame ----
static void snd_setup(void)
{
	s_snd.read_byte = snd_r;
	s_snd.write_byte = snd_w;
	s_snd.port_in = snd_in;
	s_snd.port_out = snd_out;
	s_snd.userdata = NULL;
	s_snd.op_rom = s_sop;
}

static void nk_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	const uint32_t yr = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {
			vblank();
			b.main_irq = 1;   // (HOLD_LINE, RST 10h)
		}
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&b.frac_m, MAIN_CLOCK, FPS_MHZ, LINES), &b.main_irq, 1);
		const int sc = rbx_line_cycles(&b.frac_s, SND_CLOCK, FPS_MHZ, LINES);
		if (b.snd_reset)
			s_snd.cyc += (unsigned long)sc;
		else {
			z80_run(&s_snd, s_snd.cyc + (unsigned long)sc, &b.snd_irq, 0);
		}
		const uint32_t yc = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FPS_MHZ, LINES);
		const int n = rbx_ym_advance(0, yc, s_mix + s_mix_n, MIX_CAP - s_mix_n);
		rbx_ym_advance(1, yc, s_mix + s_mix_n, MIX_CAP - s_mix_n);
		if (s_pcm)   // (the samples, 0.80)
			for (int i = 0; i < n && b.pcm_on; i++) {
				s_mix[s_mix_n + i] += (s_pcm[b.pcm_pos] << 7) * 4 / 5;
				b.pcm_frac += PCM_RATE;
				while (b.pcm_frac >= yr && b.pcm_on) {
					b.pcm_frac -= yr;
					if (++b.pcm_pos >= b.pcm_end)
						b.pcm_on = 0;
				}
			}
		s_mix_n += n;
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void main_setup(void)
{
	s_main.read_byte = main_r;
	s_main.write_byte = main_w;
	s_main.port_in = no_in;
	s_main.port_out = no_out;
	s_main.userdata = NULL;
	s_main.int_data = 0xd7;
}

static void nk_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int i = 0; i < 256 * 256; i++)
		s_sprbm[i] = 0xf;
	z80_init(&s_main);
	main_setup();
	z80_init(&s_snd);
	snd_setup();
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	s_mix_n = 0;
}

static int nk_supported(const char *m)
{
	return !strncmp(m, "ninjakd2", 8) || !strncmp(m, "mnight", 6) || !strncmp(m, "arkarea", 7) ||
	       !strncmp(m, "robokid", 7) || !strcmp(m, "omegaf");
}

static void nk_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	rbx_gfx_free(&s_chars);
	rbx_gfx_free(&s_sprites);
	for (int i = 0; i < 3; i++)
		rbx_gfx_free(&s_tiles[i]);
	free(s_sop); s_sop = NULL;
	free(s_mix); s_mix = NULL;
	free(s_sprbm); s_sprbm = NULL;
	free(s_snap); s_snap = NULL;
}

// lineswap_gfx_roms: the address lines from 0 to bit moved up by one, bit to 0
static int lineswap(const char *region, int bit)
{
	uint32_t len = 0;
	uint8_t *src = rbx_region(region, &len);
	if (!src)
		return -1;
	uint8_t *tmp = malloc(len);
	if (!tmp)
		return -1;
	const uint32_t mask = (1u << (bit + 1)) - 1;
	for (uint32_t sa = 0; sa < len; sa++)
		tmp[(sa & ~mask) | ((sa << 1) & mask) | ((sa >> bit) & 1)] = src[sa];
	memcpy(src, tmp, len);
	free(tmp);
	return 0;
}

static int decode16(rbx_gfx *g, const char *region, int col)   // gfx_8x8x4_{row,col}_2x2_group_packed_msb
{
	uint32_t len = 0;
	const uint8_t *r = rbx_region(region, &len);
	if (!r)
		return -1;
	static const uint32_t pl[4] = { 0, 1, 2, 3 };
	uint32_t xo[16], yo[16];
	for (int i = 0; i < 16; i++) {
		const int tile_x = i >> 3, tile_y = i >> 3;
		// 8x8 packed tiles of 32 bytes (256 bits); row order: TL TR BL BR, col order: TL BL TR BR
		xo[i] = (uint32_t)((i & 7) * 4 + (col ? tile_x * 2 * 256 : tile_x * 256));
		yo[i] = (uint32_t)((i & 7) * 32 + (col ? tile_y * 256 : tile_y * 2 * 256));
	}
	const rbx_gfx_layout l = { 16, 16, 4, pl, xo, yo, 1024 };
	return rbx_gfx_decode(g, &l, r, len);
}

static int nk_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_m = !strncmp(m, "ninjakd2", 8) ? M_NINJAKD2 : !strncmp(m, "robokid", 7) ? M_ROBOKID : !strcmp(m, "omegaf") ? M_OMEGAF
	    : M_MNIGHT;
	s_arkarea = !strncmp(m, "arkarea", 7);
	s_encrypted = !strcmp(m, "ninjakd2:ninjakd2");
	s_bootleg = !strcmp(m, "ninjakd2b:bootleg") || !strcmp(m, "ninjakd2b");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("soundcpu", &s_srom_size);
	if (!s_rom || !s_srom || s_rom_size < 0x14000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_banks = (int)((s_rom_size - 0x10000) / 0x4000);
	s_pcm = s_m == M_NINJAKD2 ? rbx_region_opt("pcm", &s_pcm_size) : NULL;
	// the init_* functions
	if (s_m != M_ROBOKID && s_m != M_OMEGAF)
		if (lineswap("chars", 13) || lineswap("sprites", 14) || lineswap("tiles1", 14))
			goto missing;
	if (!strcmp(m, "robokid:robokid") || !strcmp(m, "robokid:robokidj")) {   // (motion_error_kludge)
		const uint32_t off = !strcmp(m, "robokid:robokid") ? 0x5247 : 0x5266;
		s_rom[off] = 0xe6; s_rom[off + 1] = 0x03; s_rom[off + 2] = 0x18; s_rom[off + 3] = 0xf6;
	}
	s_sop = calloc(1, 0x10000);
	s_mix = calloc(MIX_CAP, sizeof(int32_t));
	s_sprbm = malloc(256 * 256 * sizeof(uint16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_sop || !s_mix || !s_sprbm || !s_snap)
		goto oom;
	memcpy(s_sop, s_srom, s_srom_size < 0xc000 ? s_srom_size : 0xc000);
	if (s_encrypted) {
		uint32_t ks = 0;
		const uint8_t *key = rbx_region("soundcpu:key", &ks);
		if (!key || ks < 0x2000)
			goto missing;
		mc8123_decode(s_srom, s_sop, 0x8000, key);
	} else if (s_bootleg && s_srom_size >= 0x18000)
		memcpy(s_sop, s_srom + 0x10000, 0x8000);
	{   // gfx
		uint32_t cl = 0;
		const uint8_t *cr = rbx_region("chars", &cl);
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static const uint32_t x8[8] = { 0, 4, 8, 12, 16, 20, 24, 28 }, y8[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 256 };
		if (!cr || rbx_gfx_decode(&s_chars, &l8, cr, cl))
			goto oom;
		const int col = s_m >= M_ROBOKID;
		if (decode16(&s_sprites, "sprites", col))
			goto oom;
		s_ntiles = col ? 3 : 1;
		static const char *const tn[3] = { "tiles1", "tiles2", "tiles3" };
		for (int i = 0; i < s_ntiles; i++)
			if (decode16(&s_tiles[i], tn[i], col))
				goto oom;
	}
	switch (s_m) {
	case M_NINJAKD2: s_pal_off = 0x0800; s_fg_off = 0x1000; s_bg_off = 0x1800; s_spr_off = 0x3a00; break;
	case M_MNIGHT:   s_pal_off = 0x3000; s_fg_off = 0x2800; s_bg_off = 0x2000; s_spr_off = 0x1a00; break;
	case M_ROBOKID:  s_pal_off = 0x0000; s_fg_off = 0x0800; s_bg_off = -1; s_spr_off = 0x3a00; break;
	default:         s_pal_off = 0x1800; s_fg_off = 0x1000; s_bg_off = -1; s_spr_off = 0x3a00; break;
	}
	s_fg_base = s_m >= M_ROBOKID ? 0x300 : 0x200;
	s_pal_colors = s_m >= M_ROBOKID ? 0x400 : 0x300;
	static const char *const pn[5] = { "KEYCOIN", "PAD1", "PAD2", "DIPSW1", "DIPSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(pn[i]);
	for (int k = 0; k < 2; k++) {   // (SSG 0.10 each, FM 0.50)
		rbx_ym_config c;
		memset(&c, 0, sizeof(c));
		c.type = RBX_YM2203;
		c.clock = YM_CLOCK;
		c.gain[0] = c.gain[1] = c.gain[2] = 26;
		c.gain[3] = 128;
		if (!k)
			c.irq = ym_irq;
		if (rbx_ym_init(k, &c))
			goto oom;
	}
	if (rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(256, VIS_H, s_pal_colors))
		goto oom;
	nk_reset();
	return 0;
missing:
	rbx_fail("%s: ROM regions missing", g->set);
	nk_exit();
	return -1;
oom:
	rbx_fail("%s: out of memory", g->set);
	nk_exit();
	return -1;
}

static int nk_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "nk", &b, (uint32_t)offsetof(struct nk_state, state_end));
	rc |= rbx_state_io(ctx, "spr", s_sprbm, 256 * 256 * 2);
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	z80 mz = s_main, sz = s_snd;
	rc |= rbx_state_io(ctx, "main", &mz, sizeof(mz));
	rc |= rbx_state_io(ctx, "snd", &sz, sizeof(sz));
	if (!rc && load) {
		s_main = mz;
		s_snd = sz;
		main_setup();
		snd_setup();
	}
	return rc ? -1 : 0;
}

static int nk_save(void *ctx) { return nk_state(ctx, 0); }
static int nk_load(void *ctx) { return nk_state(ctx, 1); }

const rbx_driver rbx_drv_ninjakd2 = { "UPL Ninja-Kid II", nk_init, nk_exit, nk_reset, nk_frame, nk_save, nk_load,
                                      nk_supported, nk_render, NULL };
