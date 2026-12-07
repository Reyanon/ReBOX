/*  Best League (bootlegs of Jaleco Big Striker). Ported from MAME 0.289 src/mame/jaleco/bestleag.cpp (BSD-3-Clause,
    copyright-holders: Pierpaolo Prazzoli, David Haywood).
    A 68000 at 12 MHz (IRQ 6 at vblank, HOLD) with two 2048x1024 maps of 16x16x4 tiles (paged 16x16 scan), a 2048x256
    8x8x4 text map, 32x16 sprites (two 16x16 tiles side by side) and 2048 colours (RRRRGGGGBBBBRGBx). Sound: an OKI M6295
    at 1 MHz (three 256 KB banks). 256 x 224 at 60 Hz. The two sets differ in the scroll registers' order.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 12000000
#define OKI_CLOCK 1000000
#define LINES 256
#define VBL_LINE 240
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define FRAME_MHZ 60000u

static uint8_t *s_rom;
static const uint8_t *s_okirom;
static uint32_t s_rom_size, s_okirom_size;
static rbx_gfx s_g8, s_g16, s_gspr;
static int s_port_sys, s_port_p1, s_port_p2, s_port_dswa, s_port_dswb;
static int s_worldcup;   // bestleaw: the other scroll register order
static okim6295_t s_oki;

static struct bl_state {
	uint16_t bg[0x2000];     // 0e0000-0e3fff
	uint16_t fg[0x2000];     // 0e8000-0ebfff
	uint16_t tx[0x2000];     // 0f0000-0f3fff
	uint16_t vregs[8];       // 0f8000-0f800b
	uint16_t pal[0x800];     // 100000-100fff
	uint16_t spr[0x800];     // 200000-200fff
	uint16_t wram[0x10000];  // fe0000-ffffff
	uint32_t irq_pending;
	uint8_t okibank;
	uint64_t cpu_frac, oki_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t bg[0x2000], fg[0x2000], tx[0x2000], vregs[8], pal[0x800], spr[0x800];
} *s_snap;

// ---- the main CPU ----
static uint16_t io_r16(uint32_t a)
{
	switch (a) {   // (8-bit ports: MAME reads the bits no field has as 0)
	case 0x300010: return (uint16_t)(rbx_port_read(s_port_sys) & 0xff);
	case 0x300012: return (uint16_t)(rbx_port_read(s_port_p1) & 0xff);
	case 0x300014: return (uint16_t)(rbx_port_read(s_port_p2) & 0xff);
	case 0x300016: return (uint16_t)(rbx_port_read(s_port_dswa) & 0xff);
	case 0x300018: return (uint16_t)(rbx_port_read(s_port_dswb) & 0xff);
	case 0x30001e: return oki_read(&s_oki);
	default: return 0;
	}
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a == 0x30001c) {   // oki_bank_w
		b.okibank = (uint8_t)((data - 1) & 3);
		s_oki.bank = (uint32_t)b.okibank * 0x40000;
	} else if (a == 0x30001e && (mask & 0x00ff))
		oki_write(&s_oki, (uint8_t)data);
	(void)mask;
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v) { io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00); }
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x03ffff, s_rom, s_rom_size < 0x40000 ? s_rom_size : 0x40000, 1, 0);
	m68k_bus_map(0x0e0000, 0x0e3fff, b.bg, sizeof(b.bg), 1, 1);
	m68k_bus_map(0x0e8000, 0x0ebfff, b.fg, sizeof(b.fg), 1, 1);
	m68k_bus_map(0x0f0000, 0x0f3fff, b.tx, sizeof(b.tx), 1, 1);
	m68k_bus_map(0x100000, 0x100fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x200000, 0x200fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0xfe0000, 0xffffff, b.wram, sizeof(b.wram), 1, 1);
}

// (0f8000-0f800b: the video registers, mapped in a 16-byte page: the rest reads 0 as the open bus)
static void map_vregs(void) { m68k_bus_map(0x0f8000, 0x0f800f, b.vregs, sizeof(b.vregs), 1, 1); }

// ---- video ----
static inline uint32_t bg_scan(int col, int row)
{
	return (uint32_t)((col & 0xf) * 16 + (row & 0xf) + (col >> 4) * 0x100 + (row >> 4) * 0x800);
}

static void draw_16(uint16_t *bm, int pitch, const uint16_t *ram, int sx0, int sy0, uint32_t codeor, int colbase,
                    int opaque)
{
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + VIS_Y0 + sy0) & 1023;
		uint16_t *d = bm + y * pitch;
		int x = 0;
		while (x < VIS_W) {
			const int tx = (x + sx0) & 2047;
			const uint16_t data = ram[bg_scan(tx >> 4, ty >> 4)];
			uint32_t code = (data & 0x0fff) | codeor;
			if (code >= s_g16.count)
				code %= s_g16.count;
			const uint16_t c0 = (uint16_t)(colbase + (data >> 12) * 16);
			const uint8_t *row = s_g16.pix + code * 256 + (ty & 15) * 16;
			for (int px = tx & 15; px < 16 && x < VIS_W; px++, x++) {
				const uint8_t p = row[px];
				if (opaque || p != 15)
					d[x] = (uint16_t)(c0 + p);
			}
		}
	}
}

static void draw_spr16(uint16_t *bm, int pitch, uint32_t code, int color, int flipx, int sx, int sy)
{
	if (sx >= VIS_W || sx + 16 <= 0 || sy >= VIS_Y0 + VIS_H || sy + 16 <= VIS_Y0)
		return;
	if (code >= s_gspr.count)
		code %= s_gspr.count;
	const uint8_t *g = s_gspr.pix + code * 256;
	const uint16_t c0 = (uint16_t)(0x300 + color * 16);
	for (int j = 0; j < 16; j++) {
		const int yy = sy + j - VIS_Y0;
		if ((unsigned)yy >= VIS_H)
			continue;
		const uint8_t *src = g + j * 16;
		uint16_t *d = bm + yy * pitch;
		for (int i = 0; i < 16; i++) {
			const int xx = sx + i;
			if ((unsigned)xx >= VIS_W)
				continue;
			const uint8_t p = src[flipx ? 15 - i : i];
			if (p != 15)
				d[xx] = (uint16_t)(c0 + p);
		}
	}
}

static void bl_render(void)
{
	for (int i = 0; i < 0x800; i++) {   // RRRRGGGGBBBBRGBx
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = ((v >> 11) & 0x1e) | ((v >> 3) & 1), g = ((v >> 7) & 0x1e) | ((v >> 2) & 1);
		const uint32_t bl = ((v >> 3) & 0x1e) | ((v >> 1) & 1);
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (!s_g8.count || !s_g16.count || !s_gspr.count)
		return;
	const uint16_t *v = s_snap->vregs;
	int bgx, bgy, txx, txy, fgx, fgy;
	if (s_worldcup) {
		bgx = v[4]; bgy = v[5]; txx = v[0]; txy = v[1]; fgx = v[2]; fgy = v[3];
	} else {
		bgx = (v[0] & 0xfff) + (v[4] & 7) - 3; bgy = v[1]; txx = v[2]; txy = v[3]; fgx = v[4] & 0xfff8; fgy = v[5];
	}
	draw_16(bm, pitch, s_snap->bg, bgx, bgy, 0, 0x000, 1);
	draw_16(bm, pitch, s_snap->fg, fgx, fgy, 0x1000, 0x100, 0);
	// sprites: from 0x16/2 up, until the end flag
	const uint16_t *spr = s_snap->spr;
	for (int o = 0x16 / 2; o < 0x800 - 3; o += 4) {
		if (spr[o] & 0x2000)
			break;
		const uint32_t code = spr[o + 3] & 0xfff;
		int color = (spr[o + 2] & 0xf000) >> 12;
		const int sx = (spr[o + 2] & 0x1ff) - 20, sy = (0xff - (spr[o] & 0xff)) - 15;
		const int flipx = (spr[o] & 0x4000) >> 14;
		if (v[0] & 0x1000)
			color &= 7;
		draw_spr16(bm, pitch, code, color, flipx, flipx ? sx + 16 : sx, sy);
		draw_spr16(bm, pitch, code + 1, color, flipx, flipx ? sx : sx + 16, sy);
		draw_spr16(bm, pitch, code, color, flipx, flipx ? sx + 16 - 512 : sx - 512, sy);
		draw_spr16(bm, pitch, code + 1, color, flipx, flipx ? sx - 512 : sx + 16 - 512, sy);
	}
	// text: 256 x 32 of 8x8 (scan by columns), pen 15 transparent
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + VIS_Y0 + txy) & 255;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = (x + txx) & 2047;
			const uint16_t data = s_snap->tx[(tx >> 3) * 32 + (ty >> 3)];
			uint32_t code = (data & 0x0fff) | 0x8000;
			if (code >= s_g8.count)
				code %= s_g8.count;
			const uint8_t p = s_g8.pix[code * 64 + (ty & 7) * 8 + (tx & 7)];
			if (p != 15)
				d[x] = (uint16_t)(0x200 + (data >> 12) * 16 + p);
		}
	}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bg, b.bg, sizeof(b.bg));
	memcpy(s_snap->fg, b.fg, sizeof(b.fg));
	memcpy(s_snap->tx, b.tx, sizeof(b.tx));
	memcpy(s_snap->vregs, b.vregs, sizeof(b.vregs));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	rbx_video_frame_done();
}

// ---- frame ----
static void bl_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE)
			capture();
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		const int n = rbx_line_cycles(&b.oki_frac, s_oki.rate, FRAME_MHZ, LINES);
		for (int i = 0; i < n; i++)
			rbx_audio_put(oki_sample(&s_oki));
	}
	m68k_bus_hold_irq(6);   // (vblank_time 0: the vblank interrupt at the frame's end)
}

static void bl_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct bl_state, state_end));
	map_mem();
	map_vregs();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	oki_reset(&s_oki);
	s_oki.bank = 0;
}

static int bl_supported(const char *machine) { return !strcmp(machine, "bestleag"); }

static void bl_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_g8);
	rbx_gfx_free(&s_g16);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int bl_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct bl_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_worldcup = !strcmp(g->set, "bestleaw");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_okirom = rbx_region("oki", &s_okirom_size);
	uint32_t s1 = 0, s2 = 0;
	const uint8_t *gfx1 = rbx_region("gfx1", &s1), *gfx2 = rbx_region("gfx2", &s2);
	if (!s_rom || !s_okirom || !gfx1 || !gfx2) {
		rbx_fail("%s: ROM regions missing", g->set);
		bl_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 16, 32, 48, 8, 24, 40, 56 };
		static const uint32_t x16[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 128, 129, 130, 131, 132, 133, 134, 135 };
		static const uint32_t y16[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120 };
		const uint32_t q1 = s1 / 4 * 8, q2 = s2 / 4 * 8;
		const uint32_t p1[4] = { q1 * 3, q1 * 2, q1, 0 }, p2[4] = { q2 * 3, q2 * 2, q2, 0 };
		const rbx_gfx_layout l8 = { 8, 8, 4, p1, x8, y8, 64 }, l16 = { 16, 16, 4, p1, x16, y16, 256 };
		const rbx_gfx_layout ls = { 16, 16, 4, p2, x16, y16, 256 };
		if (rbx_gfx_decode(&s_g8, &l8, gfx1, s1 / 4) || rbx_gfx_decode(&s_g16, &l16, gfx1, s1 / 4)
		    || rbx_gfx_decode(&s_gspr, &ls, gfx2, s2 / 4)) {
			rbx_fail("%s: out of memory", g->set);
			bl_exit();
			return -1;
		}
	}
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dswa = rbx_port_find("DSWA");
	s_port_dswb = rbx_port_find("DSWB");
	oki_init(&s_oki, OKI_CLOCK, 1, s_okirom, s_okirom_size, 256);   // (1.0 to both sides of the stereo speaker)
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(s_oki.rate) || rbx_video_setup(VIS_W, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		bl_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	bl_reset();
	return 0;
}

static int bl_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else {
		m68k_get_context(cpu);
		b.irq_pending = m68k_bus_irq_pending();
	}
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "bestleag", &b, (uint32_t)offsetof(struct bl_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	if (!rc && load) {
		s_oki.bank = (uint32_t)b.okibank * 0x40000;
		m68k_set_context(cpu);
		m68k_bus_irq_reset();
		m68k_bus_set_irq_pending(b.irq_pending);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int bl_save(void *ctx) { return bl_state(ctx, 0); }
static int bl_load(void *ctx) { return bl_state(ctx, 1); }

const rbx_driver rbx_drv_bestleag = { "Best League", bl_init, bl_exit, bl_reset, bl_frame, bl_save, bl_load,
                                      bl_supported, bl_render, NULL };
