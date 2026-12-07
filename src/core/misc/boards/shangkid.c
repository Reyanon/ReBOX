/*  Taiyo System Chinese Hero / Shanghai Kid / Dynamic Ski, ported from MAME src/mame/misc/shangkid.cpp, shangkid.h,
    shangkid_v.cpp (BSD-3-Clause, copyright-holders: Phil Stroffolino). Chinese Hero and Shanghai Kid: a main Z80, the
    "BBX" Z80 (both on the shared video RAM, each with a vblank IRQ and an NMI the other raises, held in reset by the
    main CPU's LS259 latch) which drives an AY-3-8910, whose port A interrupts the sample-player Z80 that plays an 8-bit
    DAC; a 64 x 32 tilemap with a high-priority category from a PROM and zoomed 16 x 16 sprites (each drawn again 256
    lower). Dynamic Ski: one Z80 and an AY-3-8910, a fixed tilemap folded onto the screen edges and plain sprites.
    The screen flip (cocktail) is not drawn.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

enum { K_CHINHERO, K_SHANGKID, K_DYNAMSKI };
#define CLOCK (18432000 / 6)
#define LINES 256
#define VBL_LINE 218   // (the 2.5 ms vblank of the 60 Hz frame)
#define VIS_H 224
#define VIS_W 288
#define SAMPLE_CYC 64  // the sound CPU's clocks per output sample (the AY at half its clock, 32 clocks a sample)

struct sk_state {
	uint8_t vram[0x1000];    // chinhero d000 (shared), dynamski c000-cbff
	uint8_t wram[0x2000];    // chinhero e000-ffff (shared; sprites at 0x1e00), dynamski f000-f7ff
	uint8_t spr[0x1000];     // dynamski d000-dbff
	uint8_t aram[0x800];
	uint8_t videoreg[3];
	uint8_t latch_q, latch, dac, mainbank, soundbank;
	uint8_t int_enable[2], nmi_enable[2], nmi_line[2];
	int32_t irq[2], airq;
	uint64_t frac;
	unsigned long target, atarget;
	// the MAME scheduler (Chinese Hero / Shanghai Kid): a 600 Hz quantum cut short where a CPU changes another's
	// (or its own) input line, the line changes applied at the slice's end
	unsigned long now, ay_cyc, scyc;
	uint8_t run[3], pend_nmi[2], pend_nmiclr[2], pend_irqclr[2], pend_reset[3], pend_airq, pend_latch, pend_latch_v;
	uint8_t dac_mix;
	int32_t mixed_n;
	uint16_t dlog_n;
	uint32_t dlog_cyc[1024];
	uint8_t dlog_v[1024];
	uint8_t state_end;
};
struct sk_snap {
	uint8_t vram[0x1000], spr[0x1000];
	uint8_t videoreg[3];
};
static struct sk_state *s_p;
#define t (*s_p)
static struct sk_snap *s_snap;

static int s_k;
static uint8_t *s_rom, *s_brom, *s_arom;
static uint32_t s_rom_size, s_brom_size, s_arom_size;
static const uint8_t *s_prom;
static uint8_t *s_tiles, *s_spr[4];
static uint32_t s_ntiles, s_nspr[4];
static uint32_t s_pal[256];
static z80 s_z[3];   // main, BBX, sound
static uint8_t *s_map[3][256];
static ay8910_t s_ay;
static int s_port_sys, s_port_p1, s_port_p2, s_port_dsw;
static int32_t s_mix[4096];
static int s_mix_n;

static void main_bank(void)
{
	if (s_k != K_SHANGKID)
		return;
	const uint32_t base = 0x8000u + (uint32_t)t.mainbank * 0x8000u;
	for (int p = 0x80; p < 0xa0; p++)
		s_map[0][p] = base + (uint32_t)(p - 0x80) * 256 + 256 <= s_rom_size ? s_rom + base + (p - 0x80) * 256 : NULL;
}
static void sound_bank(void)
{
	const uint32_t base = s_k == K_SHANGKID ? (uint32_t)t.soundbank * 0x10000u : 0;
	for (int p = 0; p < 0xe0; p++)
		s_map[2][p] = base + (uint32_t)p * 256 + 256 <= s_arom_size ? s_arom + base + p * 256 : NULL;
}
static void maps(void)
{
	memset(s_map, 0, sizeof(s_map));
	if (s_k == K_DYNAMSKI) {
		for (int p = 0; p < 0x80 && (uint32_t)p * 256 + 256 <= s_rom_size; p++)
			s_map[0][p] = s_rom + p * 256;
		for (int p = 0; p < 0x0c; p++)
			s_map[0][0xc0 + p] = t.vram + p * 256;
		for (int p = 0; p < 0x0c; p++)
			s_map[0][0xd0 + p] = t.spr + p * 256;
		for (int p = 0; p < 8; p++)
			s_map[0][0xf0 + p] = t.wram + p * 256;
		return;
	}
	const int top = s_k == K_SHANGKID ? 0x80 : 0xa0;
	for (int p = 0; p < top && (uint32_t)p * 256 + 256 <= s_rom_size; p++)
		s_map[0][p] = s_rom + p * 256;
	main_bank();
	for (int p = 0; p < 0xa0 && (uint32_t)p * 256 + 256 <= s_brom_size; p++)
		s_map[1][p] = s_brom + p * 256;
	for (int c = 0; c < 2; c++) {
		for (int p = 0; p < 0x10; p++)
			s_map[c][0xd0 + p] = t.vram + p * 256;
		for (int p = 0; p < 0x20; p++)
			s_map[c][0xe0 + p] = t.wram + p * 256;
	}
	sound_bank();
	for (int p = 0; p < 0x10; p++)
		s_map[2][0xe0 + p] = t.aram + (p & 7) * 256;
}

// ---- main / BBX ----
static int s_cur;   // the CPU running
static void ay_sync(unsigned long x)
{
	if ((long)(x - t.ay_cyc) >= 2) {
		const unsigned long n = (x - t.ay_cyc) & ~1ul;
		s_mix_n += ay8910_render(&s_ay, (uint32_t)(n / 2), s_mix + s_mix_n, (int)(sizeof(s_mix) / sizeof(s_mix[0])) - s_mix_n);
		t.ay_cyc += n;
	}
}
static void nmiq(int c)
{
	if (s_k == K_DYNAMSKI) {
		if (t.nmi_enable[c] && !t.nmi_line[c]) {
			t.nmi_line[c] = 1;
			z80_gen_nmi(&s_z[c]);
		}
		return;
	}
	if (t.nmi_enable[c]) {
		t.pend_nmi[c] = 1;
		z80_break = 1;
	}
}
static void latch_w(int bit, int v)
{
	if (((t.latch_q >> bit) & 1) == v)
		return;
	t.latch_q = (uint8_t)((t.latch_q & ~(1 << bit)) | (v << bit));
	if (s_k == K_DYNAMSKI) {
		if (bit == 0) {
			t.int_enable[0] = (uint8_t)v;
			if (!v) t.irq[0] = 0;
		}
		return;
	}
	switch (bit) {
	case 0:   // (RESET2: the BBX runs while set)
		t.pend_reset[1] = (uint8_t)(v ? 2 : 1);
		z80_break = 1;
		break;
	case 1:   // (RESET3, the AY's reset while clear)
		t.pend_reset[2] = (uint8_t)(v ? 2 : 1);
		z80_break = 1;
		if (!v) {
			ay_sync(s_z[s_cur].cyc);
			ay8910_reset(&s_ay);
		}
		break;
	case 2: t.int_enable[0] = (uint8_t)v; if (!v) { t.pend_irqclr[0] = 1; z80_break = 1; } break;
	case 3: t.int_enable[1] = (uint8_t)v; if (!v) { t.pend_irqclr[1] = 1; z80_break = 1; } break;
	case 4: t.nmi_enable[0] = (uint8_t)v; if (!t.int_enable[0]) { t.pend_nmiclr[0] = 1; z80_break = 1; } break;   // (MAME tests INTE1)
	case 5: t.nmi_enable[1] = (uint8_t)v; if (!v) { t.pend_nmiclr[1] = 1; z80_break = 1; } break;
	case 7:
		if (s_k == K_SHANGKID) {
			t.mainbank = (uint8_t)v;
			main_bank();
		}
		break;
	}
}
static uint8_t port_in(uint16_t a)
{
	switch (a & 3) {
	case 0: return (uint8_t)rbx_port_read(s_port_dsw);
	case 1: return (uint8_t)rbx_port_read(s_port_sys);
	case 2: return (uint8_t)rbx_port_read(s_port_p2);
	default: return (uint8_t)rbx_port_read(s_port_p1);
	}
}
static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_map[0][a >> 8];
	if (p)
		return p[a & 0xff];
	if (s_k == K_DYNAMSKI) {
		if (a >= 0xe800 && a <= 0xe803) {
			static const int *const ports[4] = { &s_port_sys, &s_port_p1, &s_port_p2, &s_port_dsw };
			return (uint8_t)rbx_port_read(*ports[a & 3]);
		}
		return 0xff;
	}
	if (a >= 0xb800 && a <= 0xb803)
		return port_in(a);
	return 0xff;
}
static uint8_t b_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_map[1][a >> 8];
	if (p)
		return p[a & 0xff];
	if (a >= 0xb800 && a <= 0xb803)
		return port_in(a);
	return 0xff;
}
static void mb_write(int c, uint16_t a, uint8_t v)
{
	if (s_k == K_DYNAMSKI) {
		if (a >= 0xc000 && a < 0xcc00) t.vram[a - 0xc000] = v;
		else if (a >= 0xd000 && a < 0xdc00) t.spr[a - 0xd000] = v;
		else if (a >= 0xe000 && a <= 0xe007) latch_w(a & 7, v & 1);
		else if (a >= 0xf000 && a < 0xf800) t.wram[a - 0xf000] = v;
		return;
	}
	if (a >= 0xd000 && a < 0xe000) t.vram[a - 0xd000] = v;
	else if (a >= 0xe000) t.wram[a - 0xe000] = v;
	else if (a == 0xa000) nmiq(0);
	else if (a == 0xa800) nmiq(1);
	else if (a >= 0xb000 && a <= 0xb007) latch_w(a & 7, v & 1);
	else if (c == 0 && a >= 0xc000 && a <= 0xc002) t.videoreg[a - 0xc000] = v;
}
static void m_write(void *u, uint16_t a, uint8_t v) { (void)u; mb_write(0, a, v); }
static void b_write(void *u, uint16_t a, uint8_t v) { (void)u; mb_write(1, a, v); }
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void ay_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_k == K_DYNAMSKI) {   // (data_address_w: 0 = data, 1 = address)
		if ((p & 1) == 0) ay8910_data_w(&s_ay, v);
		else ay8910_address_w(&s_ay, v);
	} else if (p < 2) {
		ay_sync(s_z[s_cur].cyc);
		ay8910_write(&s_ay, p & 1, v);
	}
}

// ---- sound CPU ----
static uint8_t a_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_map[2][a >> 8];
	return p ? p[a & 0xff] : 0xff;
}
static void a_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000 && a < 0xf000)
		t.aram[a & 0x7ff] = v;
}
static uint8_t a_in(z80 *z, uint8_t p) { (void)z; return p == 0 ? t.latch : 0xff; }
static void a_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0 && t.dlog_n < 1024) {   // (the DAC: its writes timed, mixed at the slice's end)
		t.dlog_cyc[t.dlog_n] = (uint32_t)s_z[2].cyc;
		t.dlog_v[t.dlog_n++] = v;
	}
}
static void ay_porta(void *u, uint8_t v)
{
	(void)u;
	if (v & 1) {   // (HOLD_LINE)
		t.pend_airq = 1;
		z80_break = 1;
	}
	if (s_k == K_SHANGKID) {
		const uint8_t b = (v & 0xfe) ? 0 : 1;
		if (b != t.soundbank) {
			t.soundbank = b;
			sound_bank();
		}
	}
}
static void ay_portb(void *u, uint8_t v)   // (the generic latch: written at a synchronize)
{
	(void)u;
	t.pend_latch = 1;
	t.pend_latch_v = v;
	z80_break = 1;
}

static void cpu_setup(int c)
{
	z80_init(&s_z[c]);
	s_z[c].read_byte = c == 0 ? m_read : c == 1 ? b_read : a_read;
	s_z[c].write_byte = c == 0 ? m_write : c == 1 ? b_write : a_write;
	s_z[c].port_in = c == 2 ? a_in : no_in;
	s_z[c].port_out = c == 2 ? a_out : ay_out;
	s_z[c].read_map = (const uint8_t *const *)s_map[c];
}
static void cpu_reset(int c, unsigned long cyc)
{
	cpu_setup(c);
	s_z[c].cyc = cyc;
	if (c == 2) t.airq = 0;
	else t.irq[c] = 0, t.nmi_line[c] = 0;
}

// ---- video ----
static void pal_rgb444(void)
{
	for (int i = 0; i < 256; i++) {
		uint32_t c = 0;
		for (int k = 0; k < 3; k++) {
			const int d = s_prom[i + k * 0x100];
			c = c << 8 | (uint32_t)(0x0e * (d & 1) + 0x1f * ((d >> 1) & 1) + 0x43 * ((d >> 2) & 1) + 0x8f * ((d >> 3) & 1));
		}
		s_pal[i] = c;
	}
}
static void pal_dynamski(void)
{
	uint32_t ind[0x20];
	for (int i = 0; i < 0x20; i++) {
		const int d = s_prom[i | 0x20] << 8 | s_prom[i];
		const int r = (d >> 1) & 31, g = (d >> 6) & 31, b = (d >> 11) & 31;
		ind[i] = (uint32_t)(((r << 3) | (r >> 2)) << 16 | ((g << 3) | (g >> 2)) << 8 | ((b << 3) | (b >> 2)));
	}
	for (int i = 0; i < 0x40; i++) {
		s_pal[i] = ind[s_prom[0x40 + i] & 0x0f];
		s_pal[0x40 + i] = ind[(s_prom[0x140 + i] & 0x0f) | 0x10];
	}
}

// MAME gfx_element::zoom_transpen (drawgfxt.ipp) onto the visible area (screen x 16-303 / 0-287, y 0-223)
static void zoom_draw(const uint8_t *gfx, uint32_t n, uint32_t code, int base, int fx, int fy, int destx, int desty,
                      int dstw, int dsth, int tpen, int xoff)
{
	if (!n || dstw < 1 || dsth < 1)
		return;
	const uint8_t *data = gfx + (size_t)(code % n) * 256;
	int32_t dx = (16 << 16) / dstw, dy = (16 << 16) / dsth;
	if (dstw == 16 && dsth == 16)
		dx = dy = 0x10000;
	const int x0 = xoff, x1 = xoff + VIS_W - 1, y0 = 0, y1 = VIS_H - 1;
	int endx = destx + dstw - 1, endy = desty + dsth - 1;
	if (destx > x1 || endx < x0 || desty > y1 || endy < y0)
		return;
	int32_t srcx = 0, srcy = 0;
	if (destx < x0) { srcx = (x0 - destx) * dx; destx = x0; }
	if (endx > x1) endx = x1;
	if (desty < y0) { srcy = (y0 - desty) * dy; desty = y0; }
	if (endy > y1) endy = y1;
	if (fx) { srcx = (dstw - 1) * dx - srcx; dx = -dx; }
	if (fy) { srcy = (dsth - 1) * dy - srcy; dy = -dy; }
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = desty; y <= endy; y++, srcy += dy) {
		const uint8_t *row = data + (srcy >> 16) * 16;
		uint16_t *d = bm + y * pitch - xoff;
		int32_t sx = srcx;
		for (int x = destx; x <= endx; x++, sx += dx) {
			const uint8_t pen = row[sx >> 16];
			if (pen != tpen)
				d[x] = (uint16_t)(base + pen);
		}
	}
}

static void draw_sprite(const struct sk_snap *v, const uint8_t *src)
{
	int ypos = 209 - src[0];
	int tile = src[1] & 0x3f;
	const int xflip = (src[1] & 0x40) ? 1 : 0, yflip = (src[1] & 0x80) ? 1 : 0;
	const int bank = src[2] & 0x3f;
	const int xsize = (src[2] & 0x40) ? 1 : 0, ysize = (src[2] & 0x80) ? 1 : 0;
	const int yscale = src[3] & 7;
	int xpos = ((src[4] + src[5] * 255) & 0x1ff) - 23;
	int color = src[6] & 0x3f;
	const int xscale = src[7] & 7;
	(void)v;
	if (xsize == 0 && xflip) xpos -= 16;
	if (ysize == 0 && yflip == 0) ypos += 16;
	int bi, tpen, gran;
	if (s_k == K_SHANGKID) {
		switch (bank & 0x30) {
		case 0x00: case 0x10: tile += 0x40 * (bank & 0xf); break;
		case 0x20: tile += 0x40 * ((bank & 3) | 0x10); break;
		default: tile += 0x40 * ((bank & 3) | 0x14); break;
		}
		bi = 0; tpen = 3; gran = 4;
	} else {
		color >>= 1;
		if (color == 0)
			return;
		switch (bank >> 2) {
		case 0x9: bi = 1; break;
		case 0x6: bi = 2; break;
		case 0xf: bi = 3; break;
		default: bi = 0; break;
		}
		if (bank & 1) tile += 0x40;
		tpen = 7; gran = 8;
	}
	const int width = (xscale + 1) * 2, height = (yscale + 1) * 2;
	xpos += (16 - width) * (xsize + 1) / 2;
	ypos += (16 - height) * (ysize + 1) / 2;
	// (the scale (size << 16) / 16 makes the drawn size exactly width x height)
	for (int r = 0; r <= ysize; r++)
		for (int c = 0; c <= xsize; c++) {
			const int sx = xpos + (c ^ xflip) * width, sy = ypos + (r ^ yflip) * height;
			const uint32_t code = (uint32_t)(tile + c * 8 + r);
			zoom_draw(s_spr[bi], s_nspr[bi], code, color * gran, xflip, yflip, sx, sy, width, height, tpen, 16);
			zoom_draw(s_spr[bi], s_nspr[bi], code, color * gran, xflip, yflip, sx, sy + 256, width, height, tpen, 16);
		}
}

static void ch_bg(const struct sk_snap *v, int pass)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int sx = v->videoreg[0] - 40, sy = v->videoreg[2] + 0x10;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		const int my = (y + sy) & 255;
		for (int x = 0; x < VIS_W; x++) {
			const int mx = (x + 16 + sx) & 511;
			const int idx = (my >> 3) * 64 + (mx >> 3);
			const int attr = v->vram[idx + 0x800];
			const uint32_t code = (uint32_t)(v->vram[idx] + 0x100 * (attr & 3));
			int color, flip;
			if (s_k == K_SHANGKID) {
				color = attr >> 3;
				color = (color & 3) | ((color & 0x1c) << 1);
				flip = attr & 4;
			} else {
				color = (attr >> 2) & 0x1f;
				flip = attr & 0x80;
			}
			if (pass && s_prom[0x800 + color * 4] != 2)
				continue;
			const int xi = flip ? 7 - (mx & 7) : (mx & 7);
			d[x] = (uint16_t)(color * 4 + s_tiles[(code % s_ntiles) * 64 + (uint32_t)((my & 7) * 8 + xi)]);
		}
	}
}

static void dyn_bg(const struct sk_snap *v, int pri)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int i = 0; i < 0x400; i++) {
		int sx = (i % 32) * 8, sy = (i / 32) * 8;
		if (sy < 16) {
			const int tmp = sx;
			sx = sy + 256 + 16;
			sy = tmp;
		} else if (sy >= 256 - 16) {
			const int tmp = sx;
			sx = sy - 256 + 16;
			sy = tmp;
		} else
			sx += 16;
		const int attr = v->vram[i + 0x400];
		if (pri && (attr >> 7) != pri)
			continue;
		const uint32_t code = (uint32_t)(v->vram[i] + ((attr >> 5) & 3) * 256) % s_ntiles;
		const uint8_t *src = s_tiles + code * 64;
		for (int r = 0; r < 8; r++) {
			const int y = sy + r - 16;
			if (y < 0 || y >= VIS_H)
				continue;
			for (int c = 0; c < 8; c++) {
				const int x = sx + c;
				const uint8_t px = src[r * 8 + c];
				if (x < VIS_W && (!pri || px != 3))
					bm[y * pitch + x] = (uint16_t)((attr & 0x0f) * 4 + px);
			}
		}
	}
}

static void sk_render(void)
{
	const struct sk_snap *v = s_snap;
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	if (s_k == K_DYNAMSKI) {
		dyn_bg(v, 0);
		uint16_t *bm = rbx_video.bitmap;
		const int pitch = rbx_video.pitch;
		for (int i = 0x7e; i >= 0; i -= 2) {
			const int bank = v->spr[0xb80 + i], attr = v->spr[0xb81 + i];
			const int tile = v->vram[0xb80 + i], color = v->vram[0xb81 + i];
			const int sy = 240 - v->spr[0x380 + i];
			int sx = v->spr[0x381 + i] - 64 + 8 + 16;
			if (attr & 1) sx += 0x100;
			const uint8_t *src = s_spr[0] + (size_t)((uint32_t)(bank * 0x40 + (tile & 0x3f)) % s_nspr[0]) * 256;
			const int fx = tile & 0x80, fy = tile & 0x40;
			for (int r = 0; r < 16; r++) {
				const int y = sy + r - 16;
				if (y < 0 || y >= VIS_H)
					continue;
				const uint8_t *row = src + (fy ? 15 - r : r) * 16;
				for (int c = 0; c < 16; c++) {
					const int x = sx + c;
					const uint8_t px = row[fx ? 15 - c : c];
					if (px != 3 && x >= 0 && x < VIS_W)
						bm[y * pitch + x] = (uint16_t)(0x40 + color * 4 + px);
				}
			}
		}
		dyn_bg(v, 1);
		return;
	}
	ch_bg(v, 0);
	for (int offs = 0x200 - 8; offs >= 0; offs -= 8)
		draw_sprite(v, v->spr + offs);
	ch_bg(v, 1);
}

static void vblank(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t.vram, sizeof(t.vram));
	if (s_k == K_DYNAMSKI)
		memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	else
		memcpy(s_snap->spr, t.wram + 0x1e00, 0x200);
	memcpy(s_snap->videoreg, t.videoreg, 3);
	rbx_video_frame_done();
	if (t.int_enable[0]) t.irq[0] = 1;
	if (s_k != K_DYNAMSKI && t.int_enable[1]) t.irq[1] = 1;
}

// the slice's end: the DAC writes mixed into the samples made up to it, the line changes applied
static void slice_end(unsigned long end)
{
	ay_sync(end);
	int k = 0;
	for (int i = t.mixed_n; i < s_mix_n; i++, t.scyc += SAMPLE_CYC) {
		while (k < t.dlog_n && (long)(t.dlog_cyc[k] - (uint32_t)t.scyc) <= 0)
			t.dac_mix = t.dlog_v[k++];
		s_mix[i] += (t.dac_mix - 128) * 64;   // (the DAC at 0.25)
	}
	t.mixed_n = s_mix_n;
	memmove(t.dlog_cyc, t.dlog_cyc + k, (size_t)(t.dlog_n - k) * sizeof(t.dlog_cyc[0]));
	memmove(t.dlog_v, t.dlog_v + k, (size_t)(t.dlog_n - k));
	t.dlog_n = (uint16_t)(t.dlog_n - k);
	for (int c = 0; c < 2; c++) {
		if (t.pend_irqclr[c]) t.irq[c] = 0;
		if (t.pend_nmiclr[c]) t.nmi_line[c] = 0;
		if (t.pend_nmi[c] && !t.nmi_line[c]) {
			t.nmi_line[c] = 1;
			z80_gen_nmi(&s_z[c]);
		}
		t.pend_irqclr[c] = t.pend_nmiclr[c] = t.pend_nmi[c] = 0;
	}
	for (int c = 1; c < 3; c++) {
		if (t.pend_reset[c] == 1)
			t.run[c] = 0;
		else if (t.pend_reset[c] == 2) {
			t.run[c] = 1;
			cpu_reset(c, end);
		}
		t.pend_reset[c] = 0;
	}
	if (t.pend_airq) t.airq = 1;
	if (t.pend_latch) t.latch = t.pend_latch_v;
	t.pend_airq = t.pend_latch = 0;
}

static void sk_frame(void)
{
	const int room = (int)(sizeof(s_mix) / sizeof(s_mix[0]));
	if (s_k == K_DYNAMSKI) {
		for (int line = 0; line < LINES; line++) {
			if (line == VBL_LINE)
				vblank();
			t.target += (unsigned long)rbx_line_cycles(&t.frac, 3000000, 60000, LINES);
			z80_run(&s_z[0], t.target, &t.irq[0], 0);
			while (t.atarget + 48 <= t.target) {   // (the AY at 2 MHz: 2/3 of the CPU's clocks)
				t.atarget += 48;
				s_mix_n += ay8910_render(&s_ay, 32, s_mix + s_mix_n, room - s_mix_n);
			}
		}
	} else {
		// the frame from the vblank's start (the visible area fills MAME's frame), its end 2.5 ms later a timer too
		const unsigned long fstart = t.now, fend = fstart + CLOCK / 60, vend = fstart + CLOCK / 400;
		while (t.now != fend) {
			const unsigned long timer = (long)(t.now - vend) < 0 ? vend : fend;
			unsigned long end = t.now + CLOCK / 600;
			if ((long)(timer - end) < 0)
				end = timer;
			for (int c = 0; c < 3; c++) {
				if (c && !t.run[c])
					continue;
				if ((long)(s_z[c].cyc - end) >= 0)
					continue;
				s_cur = c;
				z80_break = 0;
				z80_run(&s_z[c], end, c == 2 ? &t.airq : &t.irq[c], c == 2);
				if (z80_break && (long)(s_z[c].cyc - end) < 0)
					end = (long)(s_z[c].cyc - t.now) > 0 ? s_z[c].cyc : t.now;
			}
			z80_break = 0;
			for (int c = 1; c < 3; c++)
				if (!t.run[c])
					s_z[c].cyc = end;
			slice_end(end);
			t.now = end;
		}
		vblank();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	t.mixed_n = 0;
}

static void sk_reset(void)
{
	memset(&t, 0, offsetof(struct sk_state, state_end));
	t.dac = t.dac_mix = 0x80;
	t.run[0] = 1;
	t.scyc = SAMPLE_CYC;
	ay8910_reset(&s_ay);
	maps();
	for (int c = 0; c < 3; c++)
		cpu_setup(c);
	s_mix_n = 0;
}

static void sk_exit(void)
{
	free(s_tiles); s_tiles = NULL;
	for (int i = 0; i < 4; i++) {
		free(s_spr[i]);
		s_spr[i] = NULL;
	}
	free(s_snap); s_snap = NULL;
	free(s_p); s_p = NULL;
}

static int bit_at(const uint8_t *s, uint32_t b) { return (s[b >> 3] >> (7 - (b & 7))) & 1; }
static uint8_t *decode(const uint8_t *src, uint32_t n, int w, int h, int np, const uint32_t *pl, const uint32_t *xo,
                       const uint32_t *yo, uint32_t inc)
{
	uint8_t *out = malloc((size_t)(n ? n : 1) * (size_t)(w * h));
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

static int sk_init(const rbx_game *g)
{
	s_k = !strcmp(g->machine, "shangkid") ? K_SHANGKID : !strcmp(g->machine, "dynamski") ? K_DYNAMSKI : K_CHINHERO;
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_snap = calloc(1, sizeof(*s_snap)))) {
		rbx_fail("%s: out of memory", g->set);
		sk_exit();
		return -1;
	}
	uint32_t ts, ss, ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss);
	s_prom = rbx_region("proms", &ps);
	if (s_k != K_DYNAMSKI) {
		s_brom = rbx_region("bbx", &s_brom_size);
		s_arom = rbx_region("audiocpu", &s_arom_size);
	}
	if (!s_rom || !tiles || !spr || !s_prom || (s_k != K_DYNAMSKI && (!s_brom || !s_arom || ps < 0xa80))) {
		rbx_fail("%s: ROM regions missing", g->set);
		sk_exit();
		return -1;
	}
	// tiles: 8 x 8, 2 planes at bits 0 / 4, x 0-3 / 8-11, rows of 16 bits
	const uint32_t pl2[2] = { 0, 4 };
	uint32_t x8[8], y8[8], x16[16], y16[16];
	for (int i = 0; i < 8; i++) {
		x8[i] = (uint32_t)((i & 3) + (i >> 2) * 8);
		y8[i] = (uint32_t)i * 16;
		x16[i] = x8[i];
		x16[i + 8] = 128 + x8[i];
		y16[i] = (uint32_t)i * 16;
		y16[i + 8] = 256 + (uint32_t)i * 16;
	}
	s_ntiles = ts / 16;
	s_tiles = decode(tiles, s_ntiles, 8, 8, 2, pl2, x8, y8, 128);
	if (s_k == K_CHINHERO) {
		uint32_t s2s;
		const uint8_t *spr2 = rbx_region("sprites_2", &s2s);
		if (!spr2) {
			rbx_fail("%s: ROM regions missing", g->set);
			sk_exit();
			return -1;
		}
		const uint32_t l1[3] = { 0x4000 * 8 + 4, 0, 4 }, l2[3] = { 0x4000 * 8, 0x2000 * 8, 0x2000 * 8 + 4 };
		for (int i = 0; i < 4; i++) {
			s_nspr[i] = 0x80;
			s_spr[i] = decode(i < 2 ? spr : spr2, 0x80, 16, 16, 3, (i & 1) ? l2 : l1, x16, y16, 512);
		}
	} else {
		s_nspr[0] = ss / 64;
		s_spr[0] = decode(spr, s_nspr[0], 16, 16, 2, pl2, x16, y16, 512);
	}
	if (!s_tiles || !s_spr[0] || (s_k == K_CHINHERO && (!s_spr[1] || !s_spr[2] || !s_spr[3]))) {
		rbx_fail("%s: out of memory", g->set);
		sk_exit();
		return -1;
	}
	if (s_k == K_DYNAMSKI)
		pal_dynamski();
	else
		pal_rgb444();
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw = rbx_port_find("DSW");
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, s_k == K_DYNAMSKI ? 2000000 : 18432000 / 12, AY8910_LEGACY_OUTPUT, 26, 4, 0);
	if (s_k != K_DYNAMSKI) {
		s_ay.port_a_write = ay_porta;
		s_ay.port_b_write = ay_portb;
	}
	if (rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		sk_exit();
		return -1;
	}
	sk_reset();
	return 0;
}

static int sk_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "sk", &t, (uint32_t)offsetof(struct sk_state, state_end));
	rc |= rbx_state_io(ctx, "ay", &s_ay, (uint32_t)AY8910_STATE_END);
	static const char *const nm[3] = { "z0", "z1", "z2" };
	for (int c = 0; c < 3; c++) {
		z80 z = s_z[c];
		rc |= rbx_state_io(ctx, nm[c], &z, sizeof(z));
		if (!rc && load) {
			const unsigned long cyc = z.cyc;
			cpu_setup(c);
			const z80 cb = s_z[c];
			s_z[c] = z;
			s_z[c].read_byte = cb.read_byte; s_z[c].write_byte = cb.write_byte;
			s_z[c].port_in = cb.port_in; s_z[c].port_out = cb.port_out;
			s_z[c].read_map = cb.read_map; s_z[c].userdata = cb.userdata;
			s_z[c].cyc = cyc;
		}
	}
	if (!rc && load)
		maps();
	return rc ? -1 : 0;
}
static int sk_save(void *ctx) { return sk_state(ctx, 0); }
static int sk_load(void *ctx) { return sk_state(ctx, 1); }
static int sk_supported(const char *m) { return !strcmp(m, "chinhero") || !strcmp(m, "shangkid") || !strcmp(m, "dynamski"); }

const rbx_driver rbx_drv_shangkid = { "Taiyo System", sk_init, sk_exit, sk_reset, sk_frame, sk_save, sk_load,
                                      sk_supported, sk_render };
