/*  Kaneko EXPRO-02 (Gals Panic) and the Comad / ACE / Barko boards derived from it. Ported from MAME 0.289
    src/mame/kaneko/expro02.cpp, galpnipt.h, kaneko_spr.cpp (VU-002 sprites), kaneko_tmap.cpp (VIEW2 tilemaps),
    kaneko_hit.cpp (CALC1) (BSD-3-Clause, copyright-holders: Luca Elia, David Haywood, Nicola Salmoria, Pierpaolo
    Prazzoli).
    A 68000 at 12 MHz (10 MHz on some Comad boards); a 256x256 15-bit RGB bitmap under a 256x256 8-bit bitmap of the
    2048-colour palette (its pen transparent when the palette word's bit 0 is set), a VIEW2 chip (two 512x512 layers of
    16x16x4 tiles, Gals Panic and Fantasia only: its tiles scrambled), VU-002 sprites over everything (the Gals Hustler /
    Zip & Zap bootleg boards draw them their own way), one OKI with a banked top 64 KB. Interrupts 5 / 4 / 3 at lines
    0 / 112 / 224 of 262. The Comad boards' OKI status reads are random (as MAME: the real status locks them up).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { E_EXPRO02, E_COMAD, E_FANTASIA, E_SUPMODEL, E_SMISSW, E_FANTSIA2, E_SUPMODL2, E_GALHUSTL, E_ZIPZAP, E_COUNT };
static const char *const s_mnames[E_COUNT] = { "expro02", "comad", "fantasia", "supmodel", "smissw", "fantsia2",
	"supmodl2", "galhustl", "zipzap" };

#define LINES 262
#define VIS_W 256
#define VIS_H 224
#define FPS_MHZ 59697   // (16 MHz / 3, 341 x 262)

static int s_m;
static int s_view2;     // the VIEW2 chip (Gals Panic, Fantasia)
static int s_bootleg;   // the bootleg sprite drawing (Gals Hustler, Zip & Zap)
static uint32_t s_cpu_clock;
static uint8_t *s_rom, *s_user1, *s_user2, *s_data, *s_spr_gfx, *s_tiles, *s_oki_rom;
static uint32_t s_rom_size, s_user1_size, s_user2_size, s_data_size, s_spr_size, s_oki_size;
static uint32_t s_spr_count, s_tile_count;
static int s_port_dsw1, s_port_dsw2, s_port_sys;
static okim6295_t s_oki;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t s_out_rate;
static int s_line;

static struct expro02_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];      // 0xc80000 (Fantasia II, Super Model II: 0xf80000; Gals Hustler: 0xe80000)
	uint16_t ram2[0x10000 / 2];     // 0xc00000 (Comad)
	uint16_t ram3[0x1f000 / 2];     // Zip & Zap 0x701000-0x71ffff
	uint16_t fg[0x20000 / 2];       // 0x500000 the 8-bit bitmap
	uint16_t bg[0x20000 / 2];       // 0x520000 the 15-bit bitmap
	uint16_t pal[0x1000 / 2];
	uint16_t spr[0x1000 / 2];
	uint16_t view2[0x4000 / 2];     // vram_1, vram_0, scroll_1, scroll_0
	uint16_t v2regs[0x10];
	uint16_t spr_regs[0x10];
	uint16_t tile_add[2];
	uint8_t spr_flipx, spr_flipy, keep_sprites, buffer;
	struct { uint16_t x1p, y1p, x1s, y1s, x2p, y2p, x2s, y2s, mult_a, mult_b; } hit;
	uint32_t rng;
	uint8_t oki_bank;
	uint32_t wd_lines;   // (Gals Panic's watchdog: 3 seconds from the reset, never kicked)
	uint8_t wd_fired;
	uint64_t cpu_frac, out_frac;
	uint32_t oki_acc;
	int32_t oki_hold;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

#define SPR_W 256
#define SPR_H 256
static uint16_t *s_sprbmp[2];   // the sprite frame buffers (MAME m_sprites_bitmap / maskmap), kept between frames
static uint8_t *s_sprmask[2];

static struct {   // what render draws (captured at line 224)
	uint16_t fg[256 * VIS_H], bg[256 * VIS_H];
	uint16_t pal[0x800];
	uint16_t view2[0x4000 / 2];
	uint16_t v2regs[0x10];
	uint16_t tile_add[2];
	uint16_t spr[256 * VIS_H];
	uint32_t pens[0x800];
} *s_snap;
static uint32_t *s_bgpens;   // the 32768 fixed colours of the 15-bit bitmap

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

static uint16_t rand16(void)   // MAME running_machine::rand
{
	b.rng = 1664525u * b.rng + 1013904223u;
	return (uint16_t)((b.rng >> 16) | (b.rng << 16));
}

// ---- sound: 0x00000-0x2ffff fixed, 0x30000-0x3ffff one of 16 banks of 64 KB from the ROM's start ----
static uint8_t oki_read_bank(void *user, uint32_t a)
{
	(void)user;
	const uint32_t off = a < 0x30000 ? a : (uint32_t)b.oki_bank * 0x10000 + (a - 0x30000);
	return off < s_oki_size ? s_oki_rom[off] : 0;
}

// ---- CALC1 (kaneko_hit type 0, Gals Panic) ----
static uint16_t hit_r(int off)
{
	uint16_t data = 0;
	switch (off) {
	case 0x04 / 2: {
		if (b.hit.x1p > b.hit.x2p) data |= 0x0200;
		else if (b.hit.x1p == b.hit.x2p) data |= 0x0400;
		else data |= 0x0800;
		if (b.hit.y1p > b.hit.y2p) data |= 0x2000;
		else if (b.hit.y1p == b.hit.y2p) data |= 0x4000;
		else data |= 0x8000;
		const int16_t x12 = (int16_t)(b.hit.x1p - (b.hit.x2p + b.hit.x2s)), y12 = (int16_t)(b.hit.y1p - (b.hit.y2p + b.hit.y2s));
		const int16_t x21 = (int16_t)(b.hit.x1p + b.hit.x1s - b.hit.x2p), y21 = (int16_t)(b.hit.y1p + b.hit.y1s - b.hit.y2p);
		if (x12 < 0 && y12 < 0 && x21 >= 0 && y21 >= 0)
			data |= 0x0001;
		return data;
	}
	case 0x10 / 2: return (uint16_t)(((uint32_t)b.hit.mult_a * b.hit.mult_b) >> 16);
	case 0x12 / 2: return (uint16_t)((uint32_t)b.hit.mult_a * b.hit.mult_b);
	case 0x14 / 2: return rand16();
	default: return 0;
	}
}
static void hit_w(int off, uint16_t data, uint16_t mask)
{
	uint16_t *r = NULL;
	switch (off) {
	case 0x00 / 2: r = &b.hit.x1p; break;
	case 0x02 / 2: r = &b.hit.x1s; break;
	case 0x04 / 2: r = &b.hit.y1p; break;
	case 0x06 / 2: r = &b.hit.y1s; break;
	case 0x08 / 2: r = &b.hit.x2p; break;
	case 0x0a / 2: r = &b.hit.x2s; break;
	case 0x0c / 2: r = &b.hit.y2p; break;
	case 0x0e / 2: r = &b.hit.y2s; break;
	case 0x10 / 2: r = &b.hit.mult_a; break;
	case 0x12 / 2: r = &b.hit.mult_b; break;
	}
	if (r)
		*r = (uint16_t)((*r & ~mask) | (data & mask));
}

// ---- sprite registers ----
static void spr_regs_w(int off, uint16_t data, uint16_t mask)
{
	b.spr_regs[off] = (uint16_t)((b.spr_regs[off] & ~mask) | (data & mask));
	if (off == 0 && (mask & 0x00ff)) {
		const uint16_t v = b.spr_regs[0];
		b.spr_flipx = (v >> 1) & 1;
		b.spr_flipy = v & 1;
		b.keep_sprites = !((v >> 2) & 1);
	}
}

// ---- memory ----
static uint16_t comad_timer(void) { return (uint16_t)((s_line & 7) << 8); }   // (screen vpos bits 0-2 << 8)

// the OKI's place: its address, and whether it is the odd byte (Gals Panic) or the even one
static uint32_t oki_addr(int second)
{
	switch (s_m) {
	case E_EXPRO02: return second ? 0 : 0x400000;
	case E_COMAD: return second ? 0 : 0xf00000;
	case E_FANTASIA: return second ? 0xf80000 : 0xf00000;
	case E_SUPMODEL: return second ? 0 : 0xf80000;
	case E_SMISSW: return second ? 0 : 0xf00000;
	case E_FANTSIA2: case E_SUPMODL2: return second ? 0 : 0xc80000;
	case E_GALHUSTL: return second ? 0 : 0xd00000;
	case E_ZIPZAP: return second ? 0 : 0xc00000;
	}
	return 0;
}

static int is_timer(uint32_t a)
{
	switch (s_m) {
	case E_FANTASIA: return a == 0x80000a || a == 0x80000c;
	case E_FANTSIA2: return a == 0x800008;
	case E_SUPMODL2: return a == 0x800008 || a == 0x800006 || a == 0x80000a;
	case E_SUPMODEL: return a == 0x800006 || a == 0x800008;
	case E_SMISSW: return a == 0x800006 || a == 0x80000e;
	default: return 0;
	}
}

static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0x800000: return (uint16_t)rbx_port_read(s_port_dsw1);
	case 0x800002: return (uint16_t)rbx_port_read(s_port_dsw2);
	case 0x800004: return (uint16_t)rbx_port_read(s_port_sys);
	}
	if (is_timer(a))
		return comad_timer();
	for (int k = 0; k < 2; k++) {
		const uint32_t o = oki_addr(k);
		if (o && a == o) {
			// (Gals Panic: the odd byte; the others the even one, random on the Comad boards but Fantasia's 940429)
			if (s_m == E_EXPRO02)
				return oki_read(&s_oki);
			const uint8_t v = (s_m == E_GALHUSTL || s_m == E_COMAD) ? oki_read(&s_oki) : (uint8_t)rand16();
			return (uint16_t)(v << 8 | 0xff);
		}
	}
	if (s_view2 && a >= 0x680000 && a < 0x680020)
		return b.v2regs[(a - 0x680000) >> 1];
	if (!s_bootleg && a >= 0x780000 && a < 0x780020)
		return b.spr_regs[(a - 0x780000) >> 1];
	if (s_m == E_EXPRO02 && a >= 0xe00000 && a < 0xe00016)
		return hit_r((int)((a - 0xe00000) >> 1));
	return 0;
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a == 0x900000) {   // (the even byte)
		if (mask & 0xff00)
			b.oki_bank = (uint8_t)((data >> 8) & 0x0f);
		return;
	}
	for (int k = 0; k < 2; k++) {
		const uint32_t o = oki_addr(k);
		if (o && a == o) {
			if (s_m == E_EXPRO02) {
				if (mask & 0x00ff)
					oki_write(&s_oki, (uint8_t)data);
			} else if (mask & 0xff00)
				oki_write(&s_oki, (uint8_t)(data >> 8));
			return;
		}
	}
	if (s_view2 && a >= 0x680000 && a < 0x680020) {
		uint16_t *r = &b.v2regs[(a - 0x680000) >> 1];
		*r = (uint16_t)((*r & ~mask) | (data & mask));
		return;
	}
	if (!s_bootleg && a >= 0x780000 && a < 0x780020) {
		spr_regs_w((int)((a - 0x780000) >> 1), data, mask);
		return;
	}
	if (s_view2 && (a == 0xd80000 || a == 0xe80000)) {   // (the odd byte: the layer's tile bank)
		if (mask & 0x00ff)
			b.tile_add[a == 0xe80000 ? 0 : 1] = (uint16_t)((data & 0xff) << 8);
		return;
	}
	if (s_m == E_EXPRO02 && a >= 0xe00000 && a < 0xe00016)
		hit_w((int)((a - 0xe00000) >> 1), data, mask);
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		io_w16(a & 0xfffffe, v, 0x00ff);
	else
		io_w16(a & 0xfffffe, (uint16_t)(v << 8), 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_rom(uint32_t a0, uint32_t a1, uint8_t *p, uint32_t size)
{
	if (!p || !size)
		return;
	if (a0 + size - 1 < a1)
		a1 = a0 + size - 1;
	m68k_bus_map(a0, a1, p, a1 - a0 + 1, 1, 0);
}

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	switch (s_m) {
	case E_EXPRO02:
		map_rom(0x000000, 0x03ffff, s_rom, s_rom_size);
		map_rom(0x080000, 0x0fffff, s_user2, s_user2_size);
		map_rom(0x100000, 0x3fffff, s_user1, s_user1_size);
		break;
	case E_GALHUSTL:
		map_rom(0x000000, 0x0fffff, s_rom, s_rom_size);
		map_rom(0x200000, 0x2fffff, s_data, s_data_size);
		break;
	default:
		map_rom(0x000000, 0x4fffff, s_rom, s_rom_size);
		break;
	}
	switch (s_m) {
	case E_FANTSIA2: case E_SUPMODL2:
		m68k_bus_map(0xf80000, 0xf8ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	case E_GALHUSTL:
		m68k_bus_map(0xe80000, 0xe8ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	case E_SMISSW:
		m68k_bus_map(0xc00000, 0xc0ffff, b.ram2, sizeof(b.ram2), 1, 1);
		break;
	case E_FANTASIA:
		m68k_bus_map(0xc00000, 0xc0ffff, b.ram2, sizeof(b.ram2), 1, 1);
		m68k_bus_map(0xc80000, 0xc8ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	case E_ZIPZAP:
		m68k_bus_map(0x701000, 0x71ffff, b.ram3, sizeof(b.ram3), 1, 1);
		m68k_bus_map(0xc80000, 0xc8ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	default:
		m68k_bus_map(0xc80000, 0xc8ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	}
	m68k_bus_map(0x500000, 0x51ffff, b.fg, sizeof(b.fg), 1, 1);
	m68k_bus_map(0x520000, 0x53ffff, b.bg, sizeof(b.bg), 1, 1);
	if (s_view2)
		m68k_bus_map(0x580000, 0x583fff, b.view2, sizeof(b.view2), 1, 1);
	m68k_bus_map(0x600000, 0x600fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x700000, 0x700fff, b.spr, sizeof(b.spr), 1, 1);
}

// ---- sprites (kaneko16_sprite_device::render_sprites, VU-002; drawn when the frame is captured) ----
static void draw_one(int code, int color, int flipx, int flipy, int sx, int sy, int priority)
{
	if (!s_spr_count || sx > VIS_W - 1 || sx + 15 < 0 || sy > VIS_H - 1 || sy + 15 < 0)
		return;
	uint16_t *bmp = s_sprbmp[b.buffer];
	uint8_t *mask = s_sprmask[b.buffer];
	const uint8_t *g = s_spr_gfx + rbx_wrap((uint32_t)code, s_spr_count) * 128u;
	const int pen_base = (color & 0x3f) * 16;
	const uint16_t pv = (uint16_t)((priority & 3) << 14);
	const int xs = sx < 0 ? -sx : 0, xe = sx + 15 > VIS_W - 1 ? VIS_W - 1 - sx : 15;
	const int ys = sy < 0 ? -sy : 0, ye = sy + 15 > VIS_H - 1 ? VIS_H - 1 - sy : 15;
	for (int yy = ys; yy <= ye; yy++) {
		const int ty = flipy ? 15 - yy : yy;
		uint16_t *d = bmp + (sy + yy) * SPR_W + sx;
		uint8_t *m = mask + (sy + yy) * SPR_W + sx;
		const uint8_t *r = g + ((ty & 8) << 3) + ((ty & 7) << 2);
		uint8_t px[16];
		for (int k = 0; k < 4; k++) {
			px[2 * k] = (uint8_t)(r[k] >> 4);
			px[2 * k + 1] = (uint8_t)(r[k] & 15);
			px[8 + 2 * k] = (uint8_t)(r[32 + k] >> 4);
			px[8 + 2 * k + 1] = (uint8_t)(r[32 + k] & 15);
		}
		for (int xx = xs; xx <= xe; xx++) {
			const int c = px[flipx ? 15 - xx : xx];
			if (c) {
				if (!m[xx])
					d[xx] = (uint16_t)(((pen_base + c) & 0x3fff) + pv);
				m[xx] = 0xff;
			}
		}
	}
}

typedef struct { int x, y, code, color, priority, flipx, flipy; } tsprite;
static tsprite s_ts[0x200];

static void render_sprites(void)
{
	b.buffer ^= 1;
	uint16_t *bmp = s_sprbmp[b.buffer];
	memset(s_sprmask[b.buffer], 0, SPR_W * SPR_H);
	if (!b.keep_sprites)
		memset(bmp, 0, sizeof(uint16_t) * SPR_W * SPR_H);
	const uint16_t *ram = b.spr;
	const int max = 0x200 << 6;   // (the screen's total width, 341, is over 0x100)
	int x = 0, y = 0, code = 0, color = 0, priority = 0, xoffs = 0, yoffs = 0, flipx = 0, flipy = 0;
	int n = 0;
	for (int offs = 0; offs < 0x800; offs += 4) {
		tsprite *s = &s_ts[n];
		const uint16_t attr = ram[offs];
		int scode = ram[offs + 1], sx = ram[offs + 2], sy = ram[offs + 3];
		int sflipy = attr & 1, sflipx = (attr >> 1) & 1, scolor = (attr >> 2) & 0x3f, spri = (attr >> 8) & 3;
		const int xi = (attr >> 11) & 3;
		int sxo = (uint16_t)b.spr_regs[8 + xi * 2 + 0];
		int syo = (uint16_t)(b.spr_regs[8 + xi * 2 + 1] - b.spr_regs[1]);
		if (attr & 0x8000)
			scode = ++code;
		else
			code = scode;
		if (attr & 0x4000) {
			scolor = color;
			spri = priority;
			sxo = xoffs;
			syo = yoffs;
			sflipx = flipx;
			sflipy = flipy;
		} else {
			color = scolor;
			priority = spri;
			xoffs = sxo;
			yoffs = syo;
			flipx = sflipx;
			flipy = sflipy;
		}
		if (attr & 0x2000) {
			sx += x;
			sy += y;
		}
		x = sx;
		y = sy;
		sx = sxo + sx;
		sy = syo + sy - 0x40;   // (sprite offsets 0, -0x40)
		if (b.spr_flipx) { sx = max - sx - (16 << 6); sflipx = !sflipx; }
		if (b.spr_flipy) { sy = max - sy - (16 << 6); sflipy = !sflipy; }
		s->x = ((sx & 0x7fc0) - (sx & 0x8000)) / 0x40;
		s->y = ((sy & 0x7fc0) - (sy & 0x8000)) / 0x40;
		s->code = scode;
		s->color = scolor;
		s->priority = spri;
		s->flipx = sflipx;
		s->flipy = sflipy;
		n++;
	}
	for (int i = n - 1; i >= 0; i--)
		draw_one(s_ts[i].code, s_ts[i].color, s_ts[i].flipx, s_ts[i].flipy, s_ts[i].x, s_ts[i].y, s_ts[i].priority);
}

// the bootleg boards' sprites (bootleg_draw_sprites: in order, each over the ones before), into the frame's sprite layer
static void bootleg_sprites(uint16_t *out)
{
	memset(out, 0, sizeof(uint16_t) * 256 * VIS_H);
	if (!s_spr_count)
		return;
	const uint16_t *ram = b.spr;
	int sx = 0, sy = 0;
	for (int offs = 0; offs < 0x800; offs += 4) {
		const uint32_t code = ram[offs + 1] & 0x1fff;
		const int color = (ram[offs] & 0x003c) >> 2, flipx = (ram[offs] >> 1) & 1, flipy = ram[offs] & 1;
		if ((ram[offs] & 0x6000) == 0x6000) {
			sx += ram[offs + 2] >> 6;
			sy += ram[offs + 3] >> 6;
		} else {
			sx = ram[offs + 2] >> 6;
			sy = ram[offs + 3] >> 6;
		}
		sx = (sx & 0x1ff) - (sx & 0x200);
		sy = (sy & 0x1ff) - (sy & 0x200);
		if (sx > VIS_W - 1 || sx + 15 < 0 || sy > VIS_H - 1 || sy + 15 < 0)
			continue;
		const uint8_t *g = s_spr_gfx + rbx_wrap(code, s_spr_count) * 128u;
		for (int yy = 0; yy < 16; yy++) {
			const int py = sy + yy;
			if (py < 0 || py >= VIS_H)
				continue;
			const int ty = flipy ? 15 - yy : yy;
			const uint8_t *r = g + ((ty & 8) << 3) + ((ty & 7) << 2);
			for (int xx = 0; xx < 16; xx++) {
				const int px = sx + xx;
				if (px < 0 || px >= VIS_W)
					continue;
				const int tx = flipx ? 15 - xx : xx;
				const uint8_t v = r[((tx & 8) << 2) | ((tx & 7) >> 1)];
				const int c = (tx & 1) ? (v & 15) : (v >> 4);
				if (c)
					out[py * 256 + px] = (uint16_t)(color * 16 + c);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, b.fg, sizeof(s_snap->fg));
	memcpy(s_snap->bg, b.bg, sizeof(s_snap->bg));
	memcpy(s_snap->pal, b.pal, sizeof(s_snap->pal));
	if (s_view2) {
		memcpy(s_snap->view2, b.view2, sizeof(b.view2));
		memcpy(s_snap->v2regs, b.v2regs, sizeof(b.v2regs));
		memcpy(s_snap->tile_add, b.tile_add, sizeof(b.tile_add));
	}
	for (int i = 0; i < 0x800; i++) {   // GRBx 555
		const uint16_t v = b.pal[i];
		s_snap->pens[i] = (uint32_t)(pal5((v >> 6) & 31) << 16 | pal5((v >> 11) & 31) << 8 | pal5((v >> 1) & 31));
	}
	if (s_bootleg)
		bootleg_sprites(s_snap->spr);
	else {
		render_sprites();
		for (int y = 0; y < VIS_H; y++)
			memcpy(s_snap->spr + y * 256, s_sprbmp[b.buffer] + y * SPR_W, sizeof(uint16_t) * 256);
	}
	rbx_video_frame_done();
}

// ---- video: one VIEW2 layer (l 0: vram_0 / scroll_0, 1: vram_1 / scroll_1) on line y, every category at once (MAME
// draws categories 0-7 in turn, each with layer 0 then 1: the opaque pixel of the highest category * 2 + l shows) ----
static inline int wrap(int v, int n) { return v < 0 ? n - (-v) % n : v % n; }

static void draw_layer_line(int l, int y, uint8_t *best, uint16_t *d)
{
	const uint16_t *regs = s_snap->v2regs;
	const uint16_t ctrl = regs[4];
	if (l == 0 ? (ctrl & 0x1000) : (ctrl & 0x0010))
		return;
	const int inv = s_m != E_EXPRO02;   // (the Comad board: flips inverted, set_invert_flip)
	const int flipy = ((ctrl >> 8) & 1) ^ inv, flipx = ((ctrl >> 9) & 1) ^ inv;
	const uint16_t *vram = s_snap->view2 + (l == 0 ? 0x800 : 0x000);
	const uint16_t *lscroll = s_snap->view2 + (l == 0 ? 0x1800 : 0x1000);
	const int lsen = l == 0 ? (ctrl >> 11) & 1 : (ctrl >> 3) & 1;
	const uint16_t scx = l == 0 ? regs[2] : regs[0];
	const int scy = (l == 0 ? regs[3] : regs[1]) >> 6;
	const int cdx = s_m == E_EXPRO02 ? 0x5b : -256, cdy = s_m == E_EXPRO02 ? 8 : -216;
	const int ldx = cdx + (l ? 2 : 0);
	const int dx = -ldx, dxf = 256 + ldx - 1, dy = -cdy, dyf = 224 + cdy - 1;
	const int xext = VIS_W, yext = VIS_H;
	const int yv = wrap(!flipy ? dy - scy : yext - 512 - (dyf - scy), 512);
	const int py = wrap(y - yv, 512);
	const int ly = flipy ? 511 - py : py;
	const int rs = (scx + (lsen ? lscroll[ly] : 0)) >> 6;
	const int xv = wrap(!flipx ? dx - rs : xext - 512 - (dxf - rs), 512);
	if (!s_tile_count)
		return;
	const uint16_t *row = vram + (ly >> 4) * 64;
	const uint16_t add = s_snap->tile_add[l];
	for (int x = 0; x < VIS_W;) {
		const int px = (x - xv) & 511;
		const int lx = flipx ? 511 - px : px;
		const int fx0 = lx & 15;
		int n = flipx ? fx0 + 1 : 16 - fx0;
		if (n > VIS_W - x)
			n = VIS_W - x;
		const uint16_t attr = row[(lx >> 4) * 2];
		const uint32_t code = (uint32_t)row[(lx >> 4) * 2 + 1] + add;
		const int key = ((attr >> 8) & 7) * 2 + l + 1;
		const uint8_t *t = s_tiles + rbx_wrap(code, s_tile_count) * 128;
		const int tflipx = attr & 1;
		const int fy = (attr & 2) ? 15 - (ly & 15) : (ly & 15);
		const uint16_t pbase = (uint16_t)(0x400 + ((attr >> 2) & 0x3f) * 16);
		const int step = flipx ? -1 : 1;
		const uint8_t *r = t + ((fy & 8) << 3) + ((fy & 7) << 2);
		if (!(r[0] | r[1] | r[2] | r[3] | r[32] | r[33] | r[34] | r[35])) {
			x += n;
			continue;
		}
		uint8_t tp[16];   // (lsb nibble first)
		for (int k = 0; k < 4; k++) {
			tp[2 * k] = (uint8_t)(r[k] & 15);
			tp[2 * k + 1] = (uint8_t)(r[k] >> 4);
			tp[8 + 2 * k] = (uint8_t)(r[32 + k] & 15);
			tp[8 + 2 * k + 1] = (uint8_t)(r[32 + k] >> 4);
		}
		for (int i = 0, fx = fx0; i < n; i++, fx += step) {
			const int pix = tp[tflipx ? 15 - fx : fx];
			if (pix && key >= best[x + i]) {
				best[x + i] = (uint8_t)key;
				d[x + i] = (uint16_t)(pbase + pix);
			}
		}
		x += n;
	}
}

static void ex_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(uint32_t) * 0x800);
	memcpy(rbx_video.palette + 0x800, s_bgpens, sizeof(uint32_t) * 0x8000);
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint16_t *bg = s_snap->bg + y * 256, *fg = s_snap->fg + y * 256;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t f = fg[x] & 0x7ff;
			d[x] = !(s_snap->pal[f] & 1) ? f : (uint16_t)(0x800 + ((bg[x] & 0xfffe) >> 1));
		}
		if (s_view2) {
			uint8_t best[VIS_W];
			memset(best, 0, sizeof(best));
			draw_layer_line(0, y, best, d);
			draw_layer_line(1, y, best, d);
		}
		const uint16_t *sp = s_snap->spr + y * 256;
		for (int x = 0; x < VIS_W; x++)   // (priorities 8: over everything)
			if (sp[x] & 0x3fff)
				d[x] = (uint16_t)(0x100 + (sp[x] & 0x3fff));
	}
}

// ---- frame ----
static void sound_line(void)
{
	int n = rbx_line_cycles(&b.out_frac, s_out_rate, FPS_MHZ, LINES);
	if (n > s_mix_cap - s_mix_n)
		n = s_mix_cap - s_mix_n;
	if (n <= 0)
		return;
	int32_t *out = s_mix + s_mix_n;
	for (int i = 0; i < n; i++) {
		b.oki_acc += s_oki.rate;
		while (b.oki_acc >= s_out_rate) {
			b.oki_acc -= s_out_rate;
			b.oki_hold = oki_sample(&s_oki);
		}
		out[i] = b.oki_hold;
	}
	s_mix_n += n;
}

static void soft_reset(void);

static void ex_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		// the watchdog (MAME WATCHDOG_TIMER 3 s, nothing kicks it): the first boot leaves a mark in RAM and waits
		// for it; the expiry resets the 68000 (a soft reset: RAM kept). MAME fires it once only (checked: 20 s run)
		if (s_m == E_EXPRO02 && !b.wd_fired && ++b.wd_lines >= (uint32_t)(3 * FPS_MHZ / 1000 * LINES)) {
			b.wd_fired = 1;
			soft_reset();
		}
		if (line == 224) {   // (vblank: the screen drawn, then interrupt 3)
			vblank_capture();
			m68k_bus_hold_irq(3);
		} else if (line == 0)
			m68k_bus_hold_irq(5);
		else if (line == 112)
			m68k_bus_hold_irq(4);
		m68k_execute(rbx_line_cycles(&b.cpu_frac, s_cpu_clock, FPS_MHZ, LINES));
		sound_line();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void ex_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.rng = 0x9d14abd7;
	for (int i = 0; i < 2; i++) {
		memset(s_sprbmp[i], 0, sizeof(uint16_t) * SPR_W * SPR_H);
		memset(s_sprmask[i], 0, SPR_W * SPR_H);
	}
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	oki_reset(&s_oki);
	s_mix_n = 0;
}

static void soft_reset(void)
{
	b.wd_lines = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	oki_reset(&s_oki);
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < E_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}

static int ex_supported(const char *machine) { return machine_of(machine) >= 0; }

static void ex_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	s_snap = NULL;
	free(s_bgpens);
	s_bgpens = NULL;
	free(s_mix);
	s_mix = NULL;
	for (int i = 0; i < 2; i++) {
		free(s_sprbmp[i]);
		free(s_sprmask[i]);
		s_sprbmp[i] = NULL;
		s_sprmask[i] = NULL;
	}
	free(s_tiles);
	s_tiles = NULL;
	free(s_bp);
	s_bp = NULL;
}

// init_expro02: the VIEW2 tiles are scrambled in "gfx3"
static uint32_t bitswap24(uint32_t v, const int *bits)
{
	uint32_t r = 0;
	for (int i = 0; i < 24; i++)
		r |= ((v >> bits[i]) & 1u) << (23 - i);
	return r;
}
static void decrypt_view2(const uint8_t *src, uint32_t src_size)
{
	static const int sw1[24] = { 23, 22, 21, 20, 19, 18, 15, 9, 10, 8, 7, 12, 13, 16, 17, 6, 5, 4, 3, 14, 11, 2, 1, 0 };
	static const int sw2[24] = { 23, 22, 21, 20, 19, 18, 9, 10, 17, 4, 11, 12, 3, 15, 16, 14, 13, 8, 7, 6, 5, 2, 1, 0 };
	for (uint32_t x = 0; x < 0x80000; x++) {
		uint32_t o = bitswap24(x, sw1);
		o ^= 0x0528f;
		o = (o & ~0x001ffu) | ((o + 0x00043) & 0x001ff);
		o = (o & ~0x1fe00u) | ((o - 0x09600) & 0x1fe00);
		o = bitswap24(o, sw2);
		if ((o + 1) * 4 <= src_size)
			memcpy(s_tiles + x * 4, src + o * 4, 4);
	}
}

static int ex_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct expro02_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_view2 = s_m == E_EXPRO02 || s_m == E_COMAD;
	s_bootleg = s_m == E_GALHUSTL || s_m == E_ZIPZAP;
	s_cpu_clock = s_m == E_FANTASIA ? 10000000 : 12000000;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_user1 = rbx_region("user1", &s_user1_size);
	s_user2 = rbx_region("user2", &s_user2_size);
	s_data = rbx_region("maincpudata", &s_data_size);
	s_spr_gfx = rbx_region("kan_spr", &s_spr_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	if (!s_rom || !s_spr_gfx || !s_oki_rom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (s_user1)
		m68k_bus_swap16(s_user1, s_user1_size);
	if (s_user2)
		m68k_bus_swap16(s_user2, s_user2_size);
	if (s_data)
		m68k_bus_swap16(s_data, s_data_size);
	s_spr_count = s_spr_size / 128u;
	s_tile_count = 0;
	s_tiles = NULL;
	if (s_view2) {   // (the "view2" region: 0x200000, filled from the scrambled "gfx3")
		uint32_t gsz = 0;
		const uint8_t *gfx3 = rbx_region("gfx3", &gsz);
		s_tiles = (uint8_t *)malloc(0x200000);
		if (!s_tiles) {
			rbx_fail("%s: out of memory", g->set);
			ex_exit();
			return -1;
		}
		memset(s_tiles, 0xff, 0x200000);
		if (gfx3)
			decrypt_view2(gfx3, gsz);
		s_tile_count = 0x200000 / 128;
	}
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_sys = rbx_port_find("SYSTEM");
	const uint32_t oclk = s_m == E_SUPMODEL ? 1584000 : s_bootleg ? 1056000 : 2000000;
	oki_init(&s_oki, oclk, s_m == E_SUPMODEL || s_bootleg, s_oki_rom, s_oki_size, 256);
	s_oki.read = oki_read_bank;
	s_oki.user = NULL;
	s_out_rate = s_oki.rate;
	s_mix_cap = (int)(s_out_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_bgpens = (uint32_t *)malloc(sizeof(uint32_t) * 0x8000);
	for (int i = 0; i < 2; i++) {
		s_sprbmp[i] = (uint16_t *)calloc(SPR_W * SPR_H, sizeof(uint16_t));
		s_sprmask[i] = (uint8_t *)calloc(SPR_W * SPR_H, 1);
	}
	if (!s_mix || !s_snap || !s_bgpens || !s_sprbmp[0] || !s_sprbmp[1] || !s_sprmask[0] || !s_sprmask[1] ||
	    rbx_audio_setup(s_out_rate) || rbx_video_setup(VIS_W, VIS_H, 0x800 + 0x8000)) {
		rbx_fail("%s: out of memory", g->set);
		ex_exit();
		return -1;
	}
	for (int i = 0; i < 0x8000; i++)   // (pen 2048 + i: GRB 555)
		s_bgpens[i] = (uint32_t)(pal5((i >> 5) & 31) << 16 | pal5((i >> 10) & 31) << 8 | pal5(i & 31));
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	ex_reset();
	return 0;
}

static int ex_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "expro02", &b, (uint32_t)offsetof(struct expro02_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	for (int i = 0; i < 2; i++) {
		rc |= rbx_state_io(ctx, i ? "sprbmp1" : "sprbmp0", s_sprbmp[i], sizeof(uint16_t) * SPR_W * SPR_H);
		rc |= rbx_state_io(ctx, i ? "sprmsk1" : "sprmsk0", s_sprmask[i], SPR_W * SPR_H);
	}
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int ex_save(void *ctx) { return ex_state(ctx, 0); }
static int ex_load(void *ctx) { return ex_state(ctx, 1); }

const rbx_driver rbx_drv_expro02 = { "Kaneko EXPRO-02", ex_init, ex_exit, ex_reset, ex_frame, ex_save, ex_load,
                                     ex_supported, ex_render, NULL };
