/*  ESD 16-bit boards (Multi Champ, Head Panic, Jumping Pop, Multi Champ Deluxe, Deluxe 5, Tang Tang, SWAT Police).
    Ported from MAME 0.289 src/mame/misc/esd16.cpp (BSD-3-Clause, copyright-holders: Luca Elia, David Haywood) and
    src/mame/shared/decospr.cpp (the sprites, src/core/video/decospr.c).
    A 68000 at 16 MHz (IRQ 6 at vblank); two 1024 x 512 layers of 8x8x8 tiles or 1024 x 1024 of 16x16x8 (a register
    each), the back one opaque with a banked colour, the front one transparent; a bootleg copy of the DECO 52 sprites
    (16x16x5, Jumping Pop 4 bpp) over both, or under the front layer when their priority bit is set. Sound: a Z80 at
    4 MHz (NMI 32 times a frame, IRQ while the main CPU's latch is pending) with a YM3812 and an OKI M6295; the later
    boards a 93C46 EEPROM. The Fantasy Story boards (a PIC for sound) are not working in MAME either.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/eepromser.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decospr.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { E_MULTCHMP, E_JUMPPOP, E_HEDPANIO, E_HEDPANIC, E_MCHAMPDX, E_TANGTANG, E_COUNT };
static const char *const s_mnames[E_COUNT] = { "esd16", "jumppop", "hedpanio", "hedpanic", "mchampdx", "tangtang" };

#define CPU_CLOCK 16000000
#define FPS_MHZ 60000
#define LINES 256
#define VIS_W 320
#define VIS_Y0 8
#define VIS_H 240

static int s_m;
static uint32_t s_z80_clock, s_ym_clock;
static uint8_t *s_rom, *s_zrom, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_oki_size;
static rbx_gfx s_gfx8, s_gfx16, s_gfxspr;
static decospr_t s_spr;
static int s_port_p1p2, s_port_sys, s_port_dsw;
static okim6295_t s_oki;
static eepser_t s_eeprom;
static int s_has_eeprom;
static z80 s_z80;
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;
static uint32_t s_base_io, s_base_attr, s_base_pal, s_base_spr, s_base_vram, s_platform;   // (the map's places)

static struct esd16_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t ram2[0x8000 / 2];   // Jumping Pop 0x1a0000
	uint16_t pal[0x1000 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t vram[2][0x4000 / 2];
	uint16_t scroll[2][2];
	uint16_t platform_x, platform_y, layersize;
	uint8_t color[2], flip;
	uint8_t latch, latch_pending, zbank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint64_t cpu_cycles;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t pal[0x800];
	uint16_t spr[0x400];
	uint16_t vram[2][0x2000];
	uint16_t scroll[2][2];
	uint16_t layersize;
	uint8_t color[2], flip;
} *s_snap;
static uint8_t *s_pri;

// ---- the main CPU's I/O ----
static uint64_t cpu_now(void) { return b.cpu_cycles + (uint64_t)m68k_cycles_run(); }

static uint16_t io_r16(uint32_t a)
{
	if (a >= s_base_io && a < s_base_io + 0x10) {
		switch (a - s_base_io) {
		case 0x2: return (uint16_t)rbx_port_read(s_port_p1p2);
		case 0x4: return (uint16_t)rbx_port_read(s_port_sys);
		case 0x6:
			if (s_has_eeprom)   // (the even byte: DO on bit 7)
				return (uint16_t)(((eepser_do_read_93cxx(&s_eeprom, (int64_t)cpu_now()) & 1) << 7) << 8 | 0x00ff);
			return (uint16_t)rbx_port_read(s_port_dsw);
		}
	}
	return 0xffff;
}

static void platform_w(uint16_t data)   // (Head Panic's protection: a tile of the front layer)
{
	const int o = (b.platform_x + 0x40 * b.platform_y) & 0x1fff;
	b.vram[1][o] = data;
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (s_platform && a == s_platform) {
		platform_w(data);
		return;
	}
	if (a >= s_base_attr && a < s_base_attr + 0x10) {
		uint16_t *r = NULL;
		switch (a - s_base_attr) {
		case 0x0: r = &b.scroll[0][0]; break;
		case 0x2: r = &b.scroll[0][1]; break;
		case 0x4: r = &b.scroll[1][0]; break;
		case 0x6: r = &b.scroll[1][1]; break;
		case 0x8: r = &b.platform_x; break;
		case 0xa: r = &b.platform_y; break;
		case 0xe: r = &b.layersize; break;
		}
		if (r)
			*r = (uint16_t)((*r & ~mask) | (data & mask));
		return;
	}
	if (a >= s_base_io && a < s_base_io + 0x10) {
		switch (a - s_base_io) {
		case 0x8:   // tilemap0_color_w (Jumping Pop: fixed colours)
			if (s_m == E_JUMPPOP) {
				b.color[0] = 2;
				b.color[1] = 1;
			} else
				b.color[0] = (uint8_t)(data & 3);
			b.flip = (data >> 7) & 1;
			break;
		case 0xc:   // the odd byte: the sound latch
			if (mask & 0x00ff) {
				b.latch = (uint8_t)data;
				b.latch_pending = 1;
			}
			break;
		case 0xe:
			if (s_has_eeprom && (mask & 0x00ff)) {   // (EEPROMOUT: cs, clk, di in the port's field order)
				const int64_t now = (int64_t)cpu_now();
				eepser_cs_write(&s_eeprom, data & 1, now);
				eepser_clk_write(&s_eeprom, (data >> 1) & 1, now);
				eepser_di_write(&s_eeprom, (data >> 2) & 1);
			}
			break;
		}
	}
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

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
	switch (s_m) {
	case E_JUMPPOP:
		m68k_bus_map(0x120000, 0x123fff, b.ram, 0x4000, 1, 1);
		m68k_bus_map(0x1a0000, 0x1a7fff, b.ram2, sizeof(b.ram2), 1, 1);
		break;
	case E_MCHAMPDX:
		m68k_bus_map(0x200000, 0x20ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	case E_TANGTANG:
		m68k_bus_map(0x700000, 0x70ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	default:
		m68k_bus_map(0x100000, 0x10ffff, b.ram, sizeof(b.ram), 1, 1);
		break;
	}
	m68k_bus_map(s_base_pal, s_base_pal + 0xfff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(s_base_spr, s_base_spr + 0x7ff, b.spr, sizeof(b.spr), 1, 1);   // (mirrored at + 0x800)
	m68k_bus_map(s_base_spr + 0x800, s_base_spr + 0xfff, b.spr, sizeof(b.spr), 1, 1);
	for (int l = 0; l < 2; l++)   // (each 16 KB mirrored once)
		for (int m = 0; m < 2; m++)
			m68k_bus_map(s_base_vram + l * 0x20000 + m * 0x4000, s_base_vram + l * 0x20000 + m * 0x4000 + 0x3fff,
			             b.vram[l], sizeof(b.vram[l]), 1, 1);
}

// ---- the sound CPU ----
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (a < 0xc000) {
		const uint32_t o = (uint32_t)b.zbank * 0x4000 + (a - 0x8000);
		return o < s_zrom_size ? s_zrom[o] : 0xff;
	}
	if (a >= 0xf800)
		return b.zram[a - 0xf800];
	return 0xff;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf800)
		b.zram[a - 0xf800] = v;
}
static uint8_t z80_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x02: return oki_read(&s_oki);
	case 0x03: b.latch_pending = 0; return b.latch;
	default: return 0xff;
	}
}
static void z80_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x00: case 0x01: rbx_ym_write(0, port & 1, v); break;
	case 0x02: oki_write(&s_oki, v); break;
	case 0x05: b.zbank = v & 0x0f; break;
	}
}

// ---- video ----
static inline int wrapn(int v, int n) { return v < 0 ? n - 1 - (-v - 1) % n : v % n; }

// one layer (MAME tilemap with scrolldx(dx, dx flipped), whole-screen flip) into bm (rows from screen line VIS_Y0)
static void draw_layer(int l, uint16_t *bm, int pitch)
{
	const int big = (s_snap->layersize >> l) & 1;
	const int w = 1024, h = big ? 1024 : 512, ts = big ? 16 : 8;
	const rbx_gfx *g = big ? &s_gfx16 : &s_gfx8;
	if (!g->count)
		return;
	const int flip = s_snap->flip;
	const int dx = l == 0 ? (flip ? -0x60 : -0x60 + 2) : (flip ? -0x60 + 2 : -0x60);
	const int scx = (int16_t)s_snap->scroll[l][0], scy = (int16_t)s_snap->scroll[l][1];
	const int xv = !flip ? dx - scx : VIS_W - w - (dx - scx);   // (MAME effective scroll: the pixmap's x on screen)
	const int yv = !flip ? -scy : (2 * VIS_Y0 + VIS_H) - h - (0 - scy);   // (MAME's extent: visible top + bottom + 1)
	const uint16_t *vram = s_snap->vram[l];
	const uint16_t cbase = (uint16_t)(s_snap->color[l] * 256);
	const int area = g->width * g->height, sh = big ? 4 : 3, tmask = ts - 1, cols = w >> sh;
	for (int y = 0; y < VIS_H; y++) {   // (spans of one tile: the layer sizes are powers of two)
		const int sy = VIS_Y0 + y;
		int ty = (sy - yv) & (h - 1);
		if (flip)
			ty = h - 1 - ty;
		uint16_t *d = bm + y * pitch;
		uint8_t *pr = s_pri + y * pitch;
		const uint16_t *row = vram + (ty >> sh) * cols;
		const int prow = (ty & tmask) * ts;
		if (l == 0)
			memset(pr, 0, (size_t)VIS_W);
		for (int x = 0; x < VIS_W;) {
			int tx = (x - xv) & (w - 1);
			if (flip)
				tx = w - 1 - tx;
			const int fx = tx & tmask;
			int n = flip ? fx + 1 : ts - fx;
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t code = rbx_wrap(row[tx >> sh], g->count);
			if (l == 0 || g->used[code]) {
				const uint8_t *t = g->pix + code * (uint32_t)area + prow + fx;
				if (l == 0) {
					if (!flip)
						for (int i = 0; i < n; i++)
							d[x + i] = (uint16_t)(cbase + t[i]);
					else
						for (int i = 0; i < n; i++)
							d[x + i] = (uint16_t)(cbase + t[-i]);
				} else
					for (int i = 0; i < n; i++) {
						const uint8_t pix = flip ? t[-i] : t[i];
						if (pix) {
							d[x + i] = (uint16_t)(cbase + pix);
							pr[x + i] = 1;
						}
					}
			}
			x += n;
		}
	}
}

static uint32_t pri_cb(uint16_t x, int extpri)
{
	(void)extpri;
	return (x & 0x8000) ? 0xfffe : 0;   // (under the front layer, else over everything)
}

static void esd_render(void)
{
	for (int i = 0; i < 0x800; i++) {   // xRGB 555
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = (v >> 10) & 31, g = (v >> 5) & 31, bl = v & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	draw_layer(0, bm, pitch);
	draw_layer(1, bm, pitch);
	decospr_t spr = s_spr;
	spr.flip_screen = s_snap->flip;
	decospr_draw(&spr, s_snap->spr, 0x400, bm, s_pri, pitch, VIS_W, VIS_H, VIS_Y0, 1, 0);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	s_snap->layersize = b.layersize;
	s_snap->color[0] = b.color[0];
	s_snap->color[1] = b.color[1];
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void esd_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	const uint32_t rate = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {
			vblank_capture();
			m68k_bus_hold_irq(6);
		}
		b.cpu_cycles += (uint64_t)m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
		if (line % (LINES / 32) == 0)   // (the NMI 32 times a frame)
			z80_gen_nmi(&s_z80);
		int irq = b.latch_pending;
		const int zc = rbx_line_cycles(&b.z80_frac, s_z80_clock, FPS_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, s_ym_clock, FPS_MHZ, LINES);
		int k = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (k > s_mix_cap - s_mix_n)
			k = s_mix_cap - s_mix_n;
		for (int i = 0; i < k; i++) {   // (the OKI held to the YM3812's samples)
			b.oki_frac += s_oki.rate;
			while (b.oki_frac >= rate) {
				b.oki_frac -= rate;
				b.oki_cur = oki_sample(&s_oki);
			}
			s_okib[s_mix_n + i] = b.oki_cur;
		}
		s_mix_n += k;
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i] + s_okib[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void esd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	if (s_m == E_JUMPPOP) {
		b.color[0] = 2;
		b.color[1] = 1;
	}
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_z80);
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_mix_n = 0;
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
static int esd_supported(const char *machine) { return machine_of(machine) >= 0; }

static void esd_exit(void)
{
	rbx_video_wait_idle();
	if (s_has_eeprom)
		eepser_nv_save(&s_eeprom);
	s_has_eeprom = 0;
	rbx_ym_exit(0);
	rbx_gfx_free(&s_gfx8);
	rbx_gfx_free(&s_gfx16);
	rbx_gfx_free(&s_gfxspr);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int decode_gfx(const uint8_t *bgs, uint32_t bsize, const uint8_t *spr, uint32_t ssize)
{
	uint32_t pl8[8], x8[8], y8[8], x16[16], y16[16];
	for (int i = 0; i < 8; i++) {
		pl8[i] = (uint32_t)i;
		x8[i] = (uint32_t)(i * 8);
		y8[i] = (uint32_t)(i * 64);
		x16[i] = (uint32_t)(i * 8);
		x16[8 + i] = (uint32_t)(512 + i * 8);
		y16[i] = (uint32_t)(i * 64);
		y16[8 + i] = (uint32_t)(1024 + i * 64);
	}
	const rbx_gfx_layout l8 = { 8, 8, 8, pl8, x8, y8, 8 * 8 * 8 };     // gfx_8x8x8_raw
	const rbx_gfx_layout l16 = { 16, 16, 8, pl8, x16, y16, 256 * 8 };  // hedpanic_layout_16x16x8
	if (rbx_gfx_decode(&s_gfx8, &l8, bgs, bsize) || rbx_gfx_decode(&s_gfx16, &l16, bgs, bsize))
		return -1;
	uint32_t sx[16], sy[16];
	for (int i = 0; i < 8; i++) {
		sx[i] = (uint32_t)(256 + i);
		sx[8 + i] = (uint32_t)i;
	}
	for (int i = 0; i < 16; i++)
		sy[i] = (uint32_t)(i * 16);
	if (s_m == E_JUMPPOP) {   // jumppop_sprite_16x16x4
		const uint32_t half = ssize / 2 * 8;
		const uint32_t sp[4] = { half + 8, half, 8, 0 };
		const rbx_gfx_layout ls = { 16, 16, 4, sp, sx, sy, 64 * 8 };
		return rbx_gfx_decode(&s_gfxspr, &ls, spr, ssize / 2);
	}
	const uint32_t third = ssize / 3 * 8;   // hedpanic_sprite_16x16x5
	const uint32_t sp[5] = { third * 2, 0, 8, third, third + 8 };
	const rbx_gfx_layout ls = { 16, 16, 5, sp, sx, sy, 16 * 32 };
	return rbx_gfx_decode(&s_gfxspr, &ls, spr, ssize / 3);
}

static int esd_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct esd16_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	switch (s_m) {   // (palette, sprites, layers, their registers, I/O; the protection's write)
	case E_MULTCHMP: s_base_pal = 0x200000; s_base_spr = 0x300000; s_base_vram = 0x400000; s_base_attr = 0x500000; s_base_io = 0x600000; s_platform = 0; break;
	case E_JUMPPOP: s_base_pal = 0x140000; s_base_spr = 0x160000; s_base_vram = 0x300000; s_base_attr = 0x380000; s_base_io = 0x180000; s_platform = 0; break;
	case E_HEDPANIO: case E_HEDPANIC: s_base_pal = 0x800000; s_base_spr = 0x900000; s_base_vram = 0xa00000; s_base_attr = 0xb00000; s_base_io = 0xc00000; s_platform = 0xd00008; break;
	case E_MCHAMPDX: s_base_pal = 0x400000; s_base_spr = 0x600000; s_base_vram = 0x300000; s_base_attr = 0x700000; s_base_io = 0x500000; s_platform = 0xd00008; break;
	case E_TANGTANG: s_base_pal = 0x100000; s_base_spr = 0x200000; s_base_vram = 0x300000; s_base_attr = 0x400000; s_base_io = 0x500000; s_platform = 0x600008; break;
	}
	s_has_eeprom = s_m >= E_HEDPANIO;
	s_z80_clock = s_ym_clock = s_m == E_JUMPPOP ? 14000000 / 4 : 16000000 / 4;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	uint32_t bsize = 0, ssize = 0, esize = 0;
	const uint8_t *bgs = rbx_region("bgs", &bsize), *spr = rbx_region("spr", &ssize);
	const uint8_t *ee = rbx_region("eeprom", &esize);
	if (!s_rom || !s_zrom || !s_oki_rom || !bgs || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (decode_gfx(bgs, bsize, spr, ssize)) {
		rbx_fail("%s: out of memory", g->set);
		esd_exit();
		return -1;
	}
	memset(&s_spr, 0, sizeof(s_spr));
	s_spr.gfx = &s_gfxspr;
	s_spr.bootleg = 1;
	s_spr.flipallx = 1;
	s_spr.pri_cb = pri_cb;
	if (s_m == E_JUMPPOP) {
		s_spr.color_base = 0x000;
		s_spr.gran = 16;
	} else {
		s_spr.color_base = 0x200;
		s_spr.gran = 32;
	}
	if (s_m == E_HEDPANIC || s_m == E_MCHAMPDX || s_m == E_TANGTANG) {
		s_spr.x_offset = -0x18;
		s_spr.y_offset = -0x100;
	}
	s_port_p1p2 = rbx_port_find("P1_P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw = rbx_port_find("DSW");
	eepser_init(&s_eeprom, EEPSER_93CXX, 64, 16, CPU_CLOCK);
	if (s_has_eeprom) {
		if (ee && esize)
			eepser_default(&s_eeprom, ee, esize);
		eepser_nv_load(&s_eeprom, g->set);
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = s_ym_clock;
	yc.gain[0] = 77;   // (0.30)
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		esd_exit();
		return -1;
	}
	oki_init(&s_oki, s_m == E_JUMPPOP ? 14000000 / 16 : 16000000 / 16, 1, s_oki_rom, s_oki_size, 154);   // (0.60)
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_okib || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		esd_exit();
		return -1;
	}
	s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1);
	if (!s_pri) {
		rbx_fail("%s: out of memory", g->set);
		esd_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	esd_reset();
	return 0;
}

static int esd_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "esd16", &b, (uint32_t)offsetof(struct esd16_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= eepser_state(&s_eeprom, ctx, load, "eeprom");
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = z80_read;
		z.write_byte = z80_write;
		z.port_in = z80_in;
		z.port_out = z80_out;
		s_z80 = z;
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int esd_save(void *ctx) { return esd_state(ctx, 0); }
static int esd_load(void *ctx) { return esd_state(ctx, 1); }

const rbx_driver rbx_drv_esd16 = { "ESD 16-bit", esd_init, esd_exit, esd_reset, esd_frame, esd_save, esd_load,
                                   esd_supported, esd_render, NULL };
