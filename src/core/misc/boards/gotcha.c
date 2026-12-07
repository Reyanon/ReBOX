/*  Dongsung Gotcha board (Got-cha Mini Game Festival, Pasha Pasha Champ). Ported from MAME 0.289
    src/mame/misc/gotcha.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria) and src/mame/shared/decospr.cpp
    (src/core/video/decospr.c).
    A 68000 at 14.32 MHz (IRQ 6 at vblank); two 1024 x 512 layers of 16x16x4 tiles (four tile bank registers), a
    bootleg DECO 52 sprite chip (16x16x4). Sound: a Z80 at 6 MHz with a YM2151 (its IRQ) and an OKI M6295 at 1 MHz
    (two 256 KB banks); the sound latch is read by the Z80 without an interrupt. 320 x 240 at 55 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decospr.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 14318181
#define Z80_CLOCK 6000000
#define YM_CLOCK (14318181 / 4)
#define LINES 256
#define VBL_LINE 248   // (the visible area: lines 8..247)
#define VIS_W 320
#define VIS_H 240
#define VIS_TOP 8
#define FRAME_MHZ 55000

static uint8_t *s_rom, *s_zrom, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_oki_size;
static rbx_gfx s_tiles, s_sprites;
static decospr_t s_spr;
static int s_port_in, s_port_sys, s_port_dsw;
static okim6295_t s_oki;
static z80 s_z80;
static int s_ym_irq;
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;

static struct gc_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t pal[0x600 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t vram[2][0x1000 / 2];   // fg, bg
	uint16_t scroll[4];             // fg x, fg y, bg x, bg y
	uint8_t gfxbank[4], banksel;
	uint8_t latch, okibank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t pal[0x300];
	uint16_t spr[0x400];
	uint16_t vram[2][0x800];
	uint16_t scroll[4];
	uint8_t gfxbank[4];
} *s_snap;

// ---- the main CPU ----
static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0x180000: return (uint16_t)rbx_port_read(s_port_in);
	case 0x180002: return (uint16_t)(rbx_port_read(s_port_sys) & 0xff00);   // (MAME reads the bits no field has as 0)
	case 0x180004: return (uint16_t)rbx_port_read(s_port_dsw);
	case 0x320000 ... 0x320fff: return b.vram[0][(a - 0x320000) >> 1];   // (write handlers over shared RAM)
	case 0x322000 ... 0x322fff: return b.vram[1][(a - 0x322000) >> 1];
	default: return 0;
	}
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0x320000 && a < 0x321000) {
		uint16_t *p = &b.vram[0][(a - 0x320000) >> 1];
		*p = (uint16_t)((*p & ~mask) | (data & mask));
		return;
	}
	if (a >= 0x322000 && a < 0x323000) {
		uint16_t *p = &b.vram[1][(a - 0x322000) >> 1];
		*p = (uint16_t)((*p & ~mask) | (data & mask));
		return;
	}
	if (a >= 0x300002 && a < 0x30000a) {
		uint16_t *p = &b.scroll[(a - 0x300002) >> 1];
		*p = (uint16_t)((*p & ~mask) | (data & mask));
		return;
	}
	const uint8_t hi = (uint8_t)(data >> 8);   // (the even addresses: the high byte)
	switch (a) {
	case 0x100000:
		if (mask & 0x00ff)
			b.latch = (uint8_t)data;
		break;
	case 0x100004:   // oki_bank_w
		if (mask & 0xff00) {
			b.okibank = (uint8_t)!(hi & 1);
			s_oki.bank = (uint32_t)b.okibank * 0x40000;
		}
		break;
	case 0x300000:
		if (mask & 0xff00)
			b.banksel = (uint8_t)(hi & 3);
		break;
	case 0x30000e:
		if (mask & 0xff00)
			b.gfxbank[b.banksel] = (uint8_t)(hi & 0x0f);
		break;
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
		io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), 0x00ff);
	else
		io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), 0xff00);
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
	m68k_bus_map(0x120000, 0x12ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x140000, 0x1405ff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x160000, 0x1607ff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x320000, 0x320fff, b.vram[0], sizeof(b.vram[0]), 1, 1);
	m68k_bus_map(0x322000, 0x322fff, b.vram[1], sizeof(b.vram[1]), 1, 1);
}

// ---- sound ----
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (a >= 0xd000 && a < 0xd800)
		return b.zram[a - 0xd000];
	switch (a) {
	case 0xc000: case 0xc001: return rbx_ym_read(0, a & 1);
	case 0xc002: case 0xc003: return oki_read(&s_oki);
	case 0xc006: return b.latch;
	}
	return 0;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xd000 && a < 0xd800)
		b.zram[a - 0xd000] = v;
	else if (a == 0xc000 || a == 0xc001)
		rbx_ym_write(0, a & 1, v);
	else if (a == 0xc002 || a == 0xc003)
		oki_write(&s_oki, v);
}
static uint8_t z80_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z80_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }
static void ym_irq(int state) { s_ym_irq = state; }

// ---- video ----
// layer l: 0 fg (pen 0 transparent, colours 0x100+), 1 bg (opaque, 0x200+); scroll as MAME's with scrolldx -1 / -5
static void draw_layer(int l, uint16_t *bm, int pitch)
{
	if (!s_tiles.count)
		return;
	const uint16_t *vram = s_snap->vram[l];
	const uint16_t cb = l ? 0x200 : 0x100;
	const int sx = s_snap->scroll[l * 2] + (l ? 5 : 1), sy = s_snap->scroll[l * 2 + 1] + VIS_TOP;
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + sy) & 511;
		const uint16_t *row = vram + (ty >> 4) * 32;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & 1023;
			const int col = tx >> 4;
			const uint16_t data = row[(col & 0x1f) | ((col & 0x20) << 5)];   // tilemap_scan
			const uint32_t code = rbx_wrap((uint32_t)(data & 0x3ff) | ((uint32_t)s_snap->gfxbank[(data >> 10) & 3] << 10),
			                               s_tiles.count);
			const uint16_t pb = (uint16_t)(cb + (data >> 12) * 16);
			const uint8_t *p = s_tiles.pix + code * 256 + (ty & 15) * 16;
			int n = 16 - (tx & 15);
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int i = 0, fx = tx & 15; i < n; i++, fx++) {
				const uint8_t pix = p[fx];
				if (l || pix)
					d[x + i] = (uint16_t)(pb + pix);
			}
			x += n;
		}
	}
}

static void gc_render(void)
{
	for (int i = 0; i < 0x300; i++) {   // xRGB 555
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = (v >> 10) & 31, g = (v >> 5) & 31, bl = v & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	draw_layer(1, bm, pitch);
	draw_layer(0, bm, pitch);
	decospr_t spr = s_spr;
	decospr_draw(&spr, s_snap->spr, 0x400, bm, NULL, pitch, VIS_W, VIS_H, VIS_TOP, 1, 0);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	memcpy(s_snap->gfxbank, b.gfxbank, sizeof(b.gfxbank));
	rbx_video_frame_done();
}

// ---- frame ----
static void gc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint32_t rate = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {
			vblank_capture();
			m68k_bus_hold_irq(6);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		int k = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (k > s_mix_cap - s_mix_n)
			k = s_mix_cap - s_mix_n;
		for (int i = 0; i < k; i++) {   // (the OKI held to the YM2151's samples)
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

static void gc_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_z80);
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
	s_ym_irq = 0;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_oki.bank = 0;
	s_mix_n = 0;
}

static int gc_supported(const char *machine) { return !strcmp(machine, "gotcha"); }

static void gc_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int gc_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct gc_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	uint32_t tsize = 0, ssize = 0;
	const uint8_t *tiles = rbx_region("tiles", &tsize), *spr = rbx_region("sprites", &ssize);
	if (!s_rom || !s_zrom || !s_oki_rom || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		gc_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		uint32_t xt[16], xs[16], yy[16];
		for (int i = 0; i < 8; i++) {
			xt[i] = (uint32_t)i;              // tilelayout: { STEP8(0,1), STEP8(8*16,1) }
			xt[8 + i] = (uint32_t)(128 + i);
			xs[i] = (uint32_t)(128 + i);      // spritelayout: { STEP8(8*16,1), STEP8(0,1) }
			xs[8 + i] = (uint32_t)i;
		}
		for (int i = 0; i < 16; i++)
			yy[i] = (uint32_t)(i * 8);
		const uint32_t tq = tsize / 4 * 8, sq = ssize / 4 * 8;
		const uint32_t tp[4] = { 0, tq, tq * 2, tq * 3 };
		const uint32_t sp[4] = { 0, sq, sq * 2, sq * 3 };
		const rbx_gfx_layout lt = { 16, 16, 4, tp, xt, yy, 16 * 16 };
		const rbx_gfx_layout ls = { 16, 16, 4, sp, xs, yy, 16 * 16 };
		if (rbx_gfx_decode(&s_tiles, &lt, tiles, tsize / 4) || rbx_gfx_decode(&s_sprites, &ls, spr, ssize / 4)) {
			rbx_fail("%s: out of memory", g->set);
			gc_exit();
			return -1;
		}
	}
	memset(&s_spr, 0, sizeof(s_spr));
	s_spr.gfx = &s_sprites;
	s_spr.bootleg = 1;
	s_spr.x_offset = 5;
	s_spr.y_offset = -1;
	s_spr.color_base = 0;
	s_port_in = rbx_port_find("INPUTS");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw = rbx_port_find("DSW");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2151;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = 205;   // (0.80 each side, mono)
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		gc_exit();
		return -1;
	}
	oki_init(&s_oki, 1000000, 1, s_oki_rom, s_oki_size, 154);   // (0.60)
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_okib || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x300)) {
		rbx_fail("%s: out of memory", g->set);
		gc_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	gc_reset();
	return 0;
}

static int gc_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "gotcha", &b, (uint32_t)offsetof(struct gc_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_state_io(ctx, "ymirq", &s_ym_irq, sizeof(s_ym_irq));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = z80_read;
		z.write_byte = z80_write;
		z.port_in = z80_in;
		z.port_out = z80_out;
		s_z80 = z;
		s_oki.bank = (uint32_t)b.okibank * 0x40000;
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gc_save(void *ctx) { return gc_state(ctx, 0); }
static int gc_load(void *ctx) { return gc_state(ctx, 1); }

const rbx_driver rbx_drv_gotcha = { "Dongsung Gotcha", gc_init, gc_exit, gc_reset, gc_frame, gc_save, gc_load,
                                    gc_supported, gc_render, NULL };
