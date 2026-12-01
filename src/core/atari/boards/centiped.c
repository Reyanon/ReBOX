/*  Atari Centipede / Millipede / Warlords. Ported from MAME src/mame/atari/centiped.cpp, centiped_v.cpp and
    src/devices/machine/er2055.cpp (BSD-3-Clause, copyright-holders: Ivan Mackintosh, Nicola Salmoria, Aaron Giles,
    Bernd Wiebelt, Brad Oliver).
    A 6502 at 1.512 MHz, a 32 x 32 tilemap of 8x8x2 tiles and 16 sprites of 8x16x2 (each pen of a sprite its own
    colour), the colours from RAM (Warlords: a PROM), POKEY sound (Millipede: two, their ALLPOT the DIP switches;
    Warlords: the paddles on its pots), the ER2055 EAROM for the high scores. IRQ every 32 lines (MAME's 32V timer),
    the screen drawn 16 lines at a time as MAME's update_partial at that timer. 256 x 240 of 256 lines at 60 Hz.
    Not done: the POKEY's op-amp low-pass output (centiped), the bootlegs with an AY-8910, Multipede, Maze Invaders,
    Bull's Eye Darts; flip screen in cocktail mode.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/pokey.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_H 240
#define LINES 256
#define CPU_CLOCK 1512000          // 12.096 MHz / 8
#define FRAME_MHZ 60000

enum { M_CENTIPED, M_CENTIPEDJ, M_MILLIPED, M_WARLORDS };
static int s_m;
static uint8_t *s_rom, *s_gfx, *s_prom;
static uint32_t s_rom_size, s_gfx_size, s_prom_size;
static uint8_t *s_tiles, *s_sprites;   // decoded: one byte a pixel (8x8 tiles, 8x16 sprites)
static uint32_t s_ntiles, s_nsprites;
static int s_port[8], s_track[4], s_paddle[4], s_dsw[2];

static struct cen_state {
	uint8_t ram[0x400];
	uint8_t vram[0x400];           // (centiped / warlords: 0x400-0x7ff; milliped: 0x1000-0x13ff) the sprites at +0x3c0
	uint8_t pal[0x20];
	uint32_t rgb[16 + 1024];       // the pens (MAME's palette, set by the writes)
	uint8_t earom[64];
	uint8_t er_addr, er_data, er_ctrl;
	uint8_t latch[8];              // the LS259 outputs
	uint8_t oldpos[4], sign[4];
	int64_t snd_done;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static m6502_t s_cpu;
static pokey_t s_pokey[2];
static int s_npokey;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int16_t *s_tmp;
static char s_nv_path[512];
static uint8_t s_penmask[64];
static uint16_t *s_lbuf;          // the screen's pens, drawn 16 lines at a time
static int s_next_line, s_line;
static struct {
	uint16_t lbuf[VIS_W * VIS_H];
	uint32_t rgb[16 + 1024];
} *s_snap;

// ---- graphics: gfx_8x8x2_planar / spritelayout (planes { RGN_FRAC(1,2), 0 }) to a byte a pixel ----
static uint8_t *decode(const uint8_t *g, uint32_t size, uint32_t start, uint32_t half, int h, uint32_t *count)
{
	const uint32_t n = half / (uint32_t)h;
	uint8_t *o = (uint8_t *)malloc(n * 8u * (uint32_t)h + 1);
	if (!o)
		return NULL;
	for (uint32_t t = 0; t < n; t++)
		for (int y = 0; y < h; y++) {
			const uint32_t at = start + t * (uint32_t)h + (uint32_t)y;
			const uint8_t lo = at < size ? g[at] : 0, hi = at + (size / 2) < size ? g[at + size / 2] : 0;
			for (int x = 0; x < 8; x++)
				o[(t * (uint32_t)h + (uint32_t)y) * 8 + (uint32_t)x] = (uint8_t)(((hi >> (7 - x)) & 1) << 1 | ((lo >> (7 - x)) & 1));
		}
	*count = n;
	return o;
}

// ---- the EAROM (ER2055) ----
enum { CK = 1, C1 = 2, C2 = 4, CS1 = 8, CS2 = 16 };
static void er_update(void)
{
	switch (b.er_ctrl & (C1 | C2)) {
	case 0: b.earom[b.er_addr] &= b.er_data; break;   // write
	case C2: b.earom[b.er_addr] = 0xff; break;          // erase
	}
}
static void er_control(int cs1, int cs2, int c1, int c2)
{
	const uint8_t old = b.er_ctrl;
	b.er_ctrl = (uint8_t)((old & CK) | (c1 ? C1 : 0) | (c2 ? C2 : 0) | (cs1 ? CS1 : 0) | (cs2 ? CS2 : 0));
	if ((b.er_ctrl & (CS1 | CS2)) != (CS1 | CS2) || b.er_ctrl == old)
		return;
	er_update();
}
static void er_clk(int state)
{
	const uint8_t old = b.er_ctrl;
	b.er_ctrl = state ? (uint8_t)(b.er_ctrl | CK) : (uint8_t)(b.er_ctrl & ~CK);
	if ((b.er_ctrl & (CS1 | CS2)) == (CS1 | CS2) && b.er_ctrl != old && !state) {
		if (b.er_ctrl & C1)
			b.er_data = b.earom[b.er_addr];
		er_update();
	}
}
static void earom_control_w(uint8_t v)
{
	er_control((v >> 3) & 1, 1, !((v >> 1) & 1), (v >> 2) & 1);
	er_clk(v & 1);
}

// ---- the palette (MAME's pens as the writes set them) ----
static uint32_t rgb3(int r, int g, int bb) { return (uint32_t)(r << 16 | g << 8 | bb); }
static void centiped_pal_w(int offset, uint8_t data)
{
	b.pal[offset] = data;
	if (!(offset & 4))
		return;
	int r = 0xff * ((~data >> 0) & 1), g = 0xff * ((~data >> 1) & 1), bb = 0xff * ((~data >> 2) & 1);
	if (~data & 0x08) {   // alternate
		if (bb) bb = 0xc0;
		else if (g) g = 0xc0;
	}
	const uint32_t c = rgb3(r, g, bb);
	if ((offset & 0x08) == 0)
		b.rgb[offset & 3] = c;
	else {
		const int o = offset & 3;
		for (int i = 0; i < 0x100; i += 4) {
			if (o == ((i >> 2) & 3)) b.rgb[i + 4 + 1] = c;
			if (o == ((i >> 4) & 3)) b.rgb[i + 4 + 2] = c;
			if (o == ((i >> 6) & 3)) b.rgb[i + 4 + 3] = c;
		}
	}
}
static void milliped_pal_w(int offset, uint8_t data)
{
	b.pal[offset] = data;
	const int r = 0x21 * ((~data >> 5) & 1) + 0x47 * ((~data >> 6) & 1) + 0x97 * ((~data >> 7) & 1);
	const int g = 0x47 * ((~data >> 3) & 1) + 0x97 * ((~data >> 4) & 1);
	const int bb = 0x21 * ((~data >> 0) & 1) + 0x47 * ((~data >> 1) & 1) + 0x97 * ((~data >> 2) & 1);
	const uint32_t c = rgb3(r, g, bb);
	if (offset < 0x10)
		b.rgb[offset] = c;
	else {
		const int base = offset & 0x0c, o = offset & 3;
		for (int i = base << 6; i < (base << 6) + 0x100; i += 4) {
			if (o == ((i >> 2) & 3)) b.rgb[i + 0x10 + 1] = c;
			if (o == ((i >> 4) & 3)) b.rgb[i + 0x10 + 2] = c;
			if (o == ((i >> 6) & 3)) b.rgb[i + 0x10 + 3] = c;
		}
	}
}
static void warlords_palette(void)
{
	for (int i = 0; i < 64; i++) {
		const int pen = i < 0x20 ? (((i & 0x1c) << 2) | (i & 0x03)) : ((((i - 0x20) & 0x1c) << 2) | (((i - 0x20) & 0x03) << 2));
		const uint8_t p = (uint32_t)pen < s_prom_size ? s_prom[pen] : 0;
		int r = ((p >> 2) & 1) * 0xff, g = ((p >> 1) & 1) * 0xff, bb = (p & 1) * 0xff;
		if (pen >= 0x40) {   // (the upright version's overlay: grey)
			const int grey = (r * 0x4d / 0xff) + (g * 0x96 / 0xff) + (bb * 0x1c / 0xff);
			r = g = bb = grey;
		}
		b.rgb[i] = rgb3(r, g, bb);
	}
}

// ---- the screen, 16 lines at a time ----
static void draw_lines(int y0, int y1)
{
	const uint8_t *vr = b.vram, *spr = b.vram + 0x3c0;
	const int flip = s_m == M_WARLORDS ? 0 : b.latch[s_m == M_MILLIPED ? 6 : 7] & 1;
	int upright = 0;
	if (s_m == M_WARLORDS)
		upright = s_port[0] >= 0 ? (int)(rbx_port_read(s_port[0]) & 0x80) : 0;
	for (int y = y0; y < y1; y++) {   // the tilemap (warlords upright: the map's FLIPX; the others no map flip)
		uint16_t *d = s_lbuf + y * VIS_W;
		const int ty = y;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = upright ? 255 - x : x;
			const int idx = (ty >> 3) * 32 + (tx >> 3);
			const uint8_t data = vr[idx];
			int code, color = 0, fx = (data >> 6) & 1, fy = (data >> 7) & 1;
			if (s_m == M_WARLORDS) {
				code = data & 0x3f;
				color = ((idx & 0x10) >> 4) | ((idx & 0x200) >> 8) | (upright >> 5);
			} else if (s_m == M_MILLIPED) {
				code = (data & 0x3f) + 0x40 + (((data >> 6) & 1) * 0x80);
				color = (data >> 6) & 3;
				fx = fy = flip;   // (milliped_get_tile_info: both flips with the flip screen)
			} else
				code = (data & 0x3f) + 0x40;
			int px = tx & 7, py = ty & 7;
			if (fx) px = 7 - px;
			if (fy) py = 7 - py;
			const uint8_t pen = s_tiles[rbx_wrap((uint32_t)code, s_ntiles) * 64 + (uint32_t)py * 8 + (uint32_t)px];
			d[x] = (uint16_t)(color * 4 + pen);
		}
	}
	const int clip_lo = s_m == M_WARLORDS ? 0 : (flip ? 8 : 0), clip_hi = s_m == M_WARLORDS ? 256 : (flip ? 256 : 248);
	for (int offs = 0; offs < 0x10; offs++) {
		int code, color, flipx, flipy, x = spr[offs + 0x20], y;
		uint32_t base;
		uint8_t mask;
		if (s_m == M_WARLORDS) {
			code = spr[offs] & 0x3f;
			flipx = (spr[offs] >> 6) & 1;
			flipy = (spr[offs] >> 7) & 1;
			y = 248 - spr[offs + 0x10];
			color = ((y & 0x80) >> 6) | ((x & 0x80) >> 7) | (upright >> 5);
			if (upright) {
				x = 248 - x;
				flipx = !flipx;
			}
			base = 32;
			mask = 1;   // (transpen 0)
		} else {
			code = ((spr[offs] & 0x3e) >> 1) | ((spr[offs] & 0x01) << 6);
			color = spr[offs + 0x30];
			if (s_m == M_MILLIPED) {
				flipx = flip;
				flipy = (spr[offs] & 0x80) != 0;
				if (flipx)
					flipy = !flipy;
				base = 16;
			} else {
				flipx = (spr[offs] >> 6) & 1;
				flipy = (spr[offs] >> 7) & 1;
				base = 4;
			}
			y = 240 - spr[offs + 0x10];
			mask = s_penmask[color & 0x3f];
		}
		const int h = s_m == M_WARLORDS ? 8 : 16;
		const uint8_t *g = s_m == M_WARLORDS ? s_sprites + rbx_wrap((uint32_t)code, s_nsprites) * 64
		                                     : s_sprites + rbx_wrap((uint32_t)code, s_nsprites) * 128;
		for (int yy = 0; yy < h; yy++) {
			const int dy = y + yy;
			if (dy < y0 || dy >= y1)
				continue;
			const uint8_t *row = g + (flipy ? h - 1 - yy : yy) * 8;
			uint16_t *d = s_lbuf + dy * VIS_W;
			for (int xx = 0; xx < 8; xx++) {
				const int dx = x + xx;
				if (dx < clip_lo || dx >= clip_hi)
					continue;
				const uint8_t pen = row[flipx ? 7 - xx : xx];
				if (!((mask >> pen) & 1))
					d[dx] = (uint16_t)(base + (uint32_t)color * 4 + pen);
			}
		}
	}
}
static void partial(int upto)   // (lines up to upto - 1)
{
	if (upto > VIS_H)
		upto = VIS_H;
	if (upto > s_next_line) {
		draw_lines(s_next_line, upto);
		s_next_line = upto;
	}
}

static void ce_render(void)
{
	memcpy(rbx_video.palette, s_snap->rgb, sizeof(s_snap->rgb));
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < VIS_H; y++)
		memcpy(bm + y * rbx_video.pitch, s_snap->lbuf + y * VIS_W, VIS_W * 2);
}

// ---- the sound chips run to the CPU's clock ----
static void snd_sync(void)
{
	const int64_t now = s_cpu.cycles;
	if (now <= b.snd_done)
		return;
	const uint32_t clocks = (uint32_t)(now - b.snd_done);
	b.snd_done = now;
	const int cap = s_mix_cap - s_mix_n;
	int n = 0;
	for (int i = 0; i < s_npokey; i++) {
		const int k = pokey_advance(&s_pokey[i], clocks, s_tmp, cap);
		const int gain = s_m == M_WARLORDS ? 2 : 1;   // (route 1.0 / 0.5)
		for (int j = 0; j < k; j++)
			s_mix[s_mix_n + j] += s_tmp[j] * gain / 2;
		n = k;
	}
	s_mix_n += n;
}

// ---- the 6502 ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t read_trackball(int idx, int switch_port)
{
	const int flip = b.latch[s_m == M_MILLIPED ? 6 : 7] & 1;
	if (flip)
		idx += 2;
	const int dsw_select = s_m == M_MILLIPED ? !(b.latch[5] & 1) : 0;
	if (dsw_select)
		return (uint8_t)((portv(s_port[switch_port]) & 0x7f) | b.sign[idx]);
	const uint8_t newpos = s_track[idx] >= 0 ? (uint8_t)rbx_port_read(s_track[idx]) : 0;
	if (newpos != b.oldpos[idx]) {
		b.sign[idx] = (uint8_t)((newpos - b.oldpos[idx]) & 0x80);
		b.oldpos[idx] = newpos;
	}
	return (uint8_t)((portv(s_port[switch_port]) & 0x70) | (b.oldpos[idx] & 0x0f) | b.sign[idx]);
}
static void in_vblank_port(int i)   // (IN0 bit 6: the screen's vblank, the port's IPT_CUSTOM)
{
	if (s_port[i] >= 0)
		rbx_port_custom(s_port[i], 0x40, s_line >= VIS_H ? 0x40 : 0);
}
static uint8_t allpot0(void *ctx) { (void)ctx; return portv(s_dsw[0]); }
static uint8_t allpot1(void *ctx) { (void)ctx; return portv(s_dsw[1]); }

static void latch_w(int bit, uint8_t v) { b.latch[bit & 7] = (uint8_t)(v >> 7); }

static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (s_m == M_MILLIPED) {
		a &= 0x7fff;
		if ((a & 0xfff0) == 0x0400 || (a & 0xfff0) == 0x0800) {
			snd_sync();
			return pokey_read(&s_pokey[a >= 0x0800], a & 0x0f);
		}
		switch (a) {
		case 0x2000: in_vblank_port(0); return read_trackball(0, 0);
		case 0x2001: return read_trackball(1, 1);
		case 0x2010: {
			uint8_t data = portv(s_port[2]);
			if (b.latch[7] & 1) {   // control_select: P2's stick as P1's
				const uint8_t joy2 = portv(s_port[3]) & 0x0f;
				data = (uint8_t)((data & 0xf0) | ((joy2 & 0x0a) >> 1) | ((joy2 & 0x05) << 1));
			}
			return data;
		}
		case 0x2011: return portv(s_port[3]);
		case 0x2030: return b.er_data;
		}
		return 0xff;
	}
	if (s_m == M_WARLORDS)
		a &= 0x7fff;
	else
		a &= 0x3fff;
	switch (a) {
	case 0x0800: return portv(s_dsw[0]);
	case 0x0801: return portv(s_dsw[1]);
	case 0x0c00:
		in_vblank_port(0);
		return (s_m == M_CENTIPED) ? read_trackball(0, 0) : portv(s_port[0]);
	case 0x0c01: return portv(s_port[1]);
	case 0x0c02: return (s_m == M_CENTIPED) ? read_trackball(1, 2) : portv(s_port[2]);
	case 0x0c03: return portv(s_port[3]);
	}
	if ((a & 0xfff0) == 0x1000) {
		snd_sync();
		return pokey_read(&s_pokey[0], a & 0x0f);
	}
	if (s_m != M_WARLORDS && a >= 0x1700 && a < 0x1740)
		return b.er_data;
	return 0xff;
}

static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (s_m == M_MILLIPED) {
		a &= 0x7fff;
		if (a < 0x400) { b.ram[a] = v; return; }
		if (a >= 0x1000 && a < 0x1400) { b.vram[a - 0x1000] = v; return; }
		if ((a & 0xfff0) == 0x0400 || (a & 0xfff0) == 0x0800) {
			snd_sync();
			pokey_write(&s_pokey[a >= 0x0800], a & 0x0f, v);
			return;
		}
		if (a >= 0x2480 && a < 0x24a0) { milliped_pal_w(a - 0x2480, v); return; }
		if (a >= 0x2500 && a < 0x2508) { latch_w(a & 7, v); return; }
		if (a == 0x2600) { m6502_set_irq(&s_cpu, 0); return; }
		if (a == 0x2700) { earom_control_w(v); return; }
		if (a >= 0x2780 && a < 0x27c0) { b.er_addr = (uint8_t)(a & 0x3f); b.er_data = v; return; }
		return;
	}
	a &= s_m == M_WARLORDS ? 0x7fff : 0x3fff;
	if (a < 0x400) { b.ram[a] = v; return; }
	if (a < 0x800) { b.vram[a - 0x400] = v; return; }
	if ((a & 0xfff0) == 0x1000) {
		snd_sync();
		pokey_write(&s_pokey[0], a & 0x0f, v);
		return;
	}
	if (a == 0x1800) { m6502_set_irq(&s_cpu, 0); return; }
	if (a >= 0x1c00 && a < 0x1c08) { latch_w(a & 7, v); return; }
	if (s_m == M_WARLORDS)
		return;
	if (a >= 0x1400 && a < 0x1410) { centiped_pal_w(a & 0x0f, v); return; }
	if (a >= 0x1600 && a < 0x1640) { b.er_addr = (uint8_t)(a & 0x3f); b.er_data = v; return; }
	if (a == 0x1680) { earom_control_w(v); return; }
}

// ---- the frame ----
static void ce_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	if (s_m == M_WARLORDS)   // (the paddles on the POKEY's pots)
		for (int i = 0; i < 4; i++)
			if (s_paddle[i] >= 0)
				pokey_set_pot(&s_pokey[0], i, (uint8_t)rbx_port_read(s_paddle[i]));
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if ((line & 15) == 0) {   // generate_interrupt (every 16 lines) and the partial update
			if (line & 16)
				m6502_set_irq(&s_cpu, ((line - 1) & 32) ? 1 : 0);
			partial(line);
		}
		if (line == VIS_H) {   // (the screen's end: to the render)
			rbx_video_wait_idle();
			memcpy(s_snap->lbuf, s_lbuf, sizeof(s_snap->lbuf));
			memcpy(s_snap->rgb, b.rgb, sizeof(b.rgb));
			rbx_video_frame_done();
			s_next_line = 0;
		}
		static uint64_t frac;
		(void)frac;
		const int64_t target = (int64_t)(((uint64_t)b.frame * LINES + (uint64_t)line + 1) * CPU_CLOCK * 1000 / FRAME_MHZ / LINES);
		m6502_run_until(&s_cpu, target);
	}
	snd_sync();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void ce_reset(void)
{
	uint8_t keep[64];
	memcpy(keep, b.earom, sizeof(keep));
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memcpy(b.earom, keep, sizeof(keep));
	if (s_m == M_WARLORDS)
		warlords_palette();
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	const uint32_t mask = s_m == M_CENTIPED || s_m == M_CENTIPEDJ ? 0x3fff : 0x7fff;
	for (int p = 0; p < 256; p++) {
		const uint32_t a = ((uint32_t)p << 8) & mask;
		if (a < 0x400) {
			s_cpu.rpage[p] = b.ram + a;
			s_cpu.wpage[p] = b.ram + a;
		} else if (s_m == M_MILLIPED ? (a >= 0x1000 && a < 0x1400) : (a >= 0x400 && a < 0x800))
			s_cpu.rpage[p] = b.vram + (a - (s_m == M_MILLIPED ? 0x1000 : 0x400));
		else if (a >= (s_m == M_MILLIPED ? 0x4000u : s_m == M_WARLORDS ? 0x5000u : 0x2000u) && a < s_rom_size)
			s_cpu.rpage[p] = s_rom + a;
	}
	m6502_reset(&s_cpu);
	for (int i = 0; i < s_npokey; i++)
		pokey_reset(&s_pokey[i]);
	b.er_ctrl = 0;
	earom_control_w(0);   // (machine reset)
	s_next_line = 0;
	s_mix_n = 0;
}

static void ce_exit(void)
{
	if (s_nv_path[0] && s_bp) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(b.earom, 1, sizeof(b.earom), f);
			fclose(f);
		}
	}
	s_nv_path[0] = 0;
	free(s_tiles);
	s_tiles = NULL;
	free(s_sprites);
	s_sprites = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_tmp);
	s_tmp = NULL;
	free(s_lbuf);
	s_lbuf = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int ce_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "milliped") ? M_MILLIPED : !strcmp(g->machine, "warlords") ? M_WARLORDS
	    : !strcmp(g->machine, "centipedj") ? M_CENTIPEDJ : M_CENTIPED;
	if (!s_bp && !(s_bp = (struct cen_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx1", &s_gfx_size);
	s_prom = rbx_region("proms", &s_prom_size);
	if (!s_rom || !s_gfx || (s_m == M_WARLORDS && !s_prom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_m == M_WARLORDS) {   // warlords_charlayout: RGN_FRAC(1,4) each, the sprites from 0x200
		s_tiles = decode(s_gfx, s_gfx_size, 0, s_gfx_size / 4, 8, &s_ntiles);
		s_sprites = decode(s_gfx, s_gfx_size, 0x200, s_gfx_size / 4, 8, &s_nsprites);
	} else {
		s_tiles = decode(s_gfx, s_gfx_size, 0, s_gfx_size / 2, 8, &s_ntiles);
		s_sprites = decode(s_gfx, s_gfx_size, 0, s_gfx_size / 2, 16, &s_nsprites);
	}
	for (int i = 0; i < 64; i++) {   // init_penmask
		uint8_t m = 1;
		if (((i >> 0) & 3) == 0) m |= 2;
		if (((i >> 2) & 3) == 0) m |= 4;
		if (((i >> 4) & 3) == 0) m |= 8;
		s_penmask[i] = m;
	}
	static const char *const pn[4] = { "IN0", "IN1", "IN2", "IN3" };
	static const char *const tn[4] = { "TRACK0_X", "TRACK0_Y", "TRACK1_X", "TRACK1_Y" };
	static const char *const padn[4] = { "PADDLE0", "PADDLE1", "PADDLE2", "PADDLE3" };
	for (int i = 0; i < 4; i++) {
		s_port[i] = rbx_port_find(pn[i]);
		s_track[i] = rbx_port_find(tn[i]);
		s_paddle[i] = rbx_port_find(padn[i]);
	}
	s_dsw[0] = rbx_port_find("DSW1");
	s_dsw[1] = rbx_port_find("DSW2");
	s_npokey = s_m == M_MILLIPED ? 2 : 1;
	for (int i = 0; i < s_npokey; i++)
		pokey_init(&s_pokey[i], CPU_CLOCK);
	if (s_m == M_MILLIPED) {
		s_pokey[0].allpot_r = allpot0;
		s_pokey[1].allpot_r = allpot1;
	}
	const uint32_t rate = pokey_rate(&s_pokey[0]);
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int16_t *)calloc((size_t)s_mix_cap, sizeof(int16_t));
	s_lbuf = (uint16_t *)calloc(VIS_W * VIS_H, 2);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_tiles || !s_sprites || !s_mix || !s_tmp || !s_lbuf || !s_snap || rbx_audio_setup(rate) ||
	    rbx_video_setup(VIS_W, VIS_H, 16 + 1024)) {
		rbx_fail("%s: out of memory", g->set);
		ce_exit();
		return -1;
	}
	memset(b.earom, 0xff, sizeof(b.earom));
	s_nv_path[0] = 0;
	if (s_m != M_WARLORDS) {
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(b.earom, 1, sizeof(b.earom), f) != sizeof(b.earom))
					memset(b.earom, 0xff, sizeof(b.earom));
				fclose(f);
			}
		}
	}
	ce_reset();
	return 0;
}

static int ce_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, (uint32_t)offsetof(m6502_t, cycles) + sizeof(c.cycles));
	rc |= rbx_state_io(ctx, "centiped", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	for (int i = 0; i < s_npokey; i++)
		rc |= pokey_state(&s_pokey[i], ctx, load, i ? "pokey2" : "pokey");
	if (!rc && load) {
		memcpy(&s_cpu, &c, offsetof(m6502_t, cycles) + sizeof(c.cycles));
		s_next_line = 0;
	}
	return rc ? -1 : 0;
}

static int ce_save(void *ctx) { return ce_state(ctx, 0); }
static int ce_load(void *ctx) { return ce_state(ctx, 1); }
static int ce_supported(const char *machine)
{
	return !strcmp(machine, "centiped") || !strcmp(machine, "centipedj") || !strcmp(machine, "milliped") ||
	       !strcmp(machine, "warlords");
}

const rbx_driver rbx_drv_centiped = { "Atari Centipede", ce_init, ce_exit, ce_reset, ce_frame, ce_save, ce_load,
                                      ce_supported, ce_render, NULL };
