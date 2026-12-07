/*  Min Corp. Gumbo hardware: Gumbo, Miss Bingo, Miss Puzzle, Double Point. Ported from MAME 0.289
    src/mame/misc/gumbo.cpp (BSD-3-Clause, copyright-holders: David Haywood).
    A 68000 at 14.31818 MHz / 2 (IRQ 1 held at vblank), an OKI M6295 at 14.31818 MHz / 16 (pin 7 high, 0.47), a
    64x32 tilemap of 8x8 8bpp tiles (colour 0) under a 128x64 tilemap of 4x4 8bpp tiles (colour 1, pen 0xff
    transparent), no scrolling. 512 colours xRGB 555. The three memory maps differ only in where things are.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"

#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK (14318181 / 2)
#define OKI_CLOCK (14318181 / 16)
#define LINES 256
#define VIS_X 64
#define VIS_Y 16
#define VIS_W 320
#define VIS_H 224
#define FRAME_MHZ 60000   // (mHz)

enum { M_GUMBO, M_MSPUZZLE, M_DBLPOINT };
static int s_map;
static uint8_t *s_rom, *s_bg, *s_fg;
static uint32_t s_rom_size, s_bg_half, s_fg_half, s_bg_n, s_fg_n;
static okim6295_t s_oki;
static int s_port_in, s_port_dsw;
static uint32_t s_a_in, s_a_dsw, s_a_oki;   // (the I/O addresses of the map)

static struct gumbo_state {
	uint16_t ram[0x2000];   // main RAM (0x4000 bytes)
	uint16_t pal[0x200];
	uint16_t bg[0x1000];    // (mspuzzle: 0x2000 bytes; the tilemap uses the first 0x800 words)
	uint16_t fg[0x4000];    // (mspuzzle: 0x8000 bytes; the tilemap uses the first 0x2000 words)
	uint64_t cpu_frac, snd_frac;
} *t;

static struct { uint16_t pal[0x200], bg[0x800], fg[0x2000]; } *s_snap;

// ---- bus ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xfffffe;
	if (a == s_a_in) return (uint16_t)rbx_port_read(s_port_in);
	if (a == s_a_dsw) return (uint16_t)rbx_port_read(s_port_dsw);
	if (a == s_a_oki) return oki_read(&s_oki);
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	if (a == s_a_oki && (mask & 0xff))   // (umask 0x00ff)
		oki_write(&s_oki, (uint8_t)v);
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static void gumbo_render(void)
{
	for (int i = 0; i < 0x200; i++) {   // xRGB_555
		const unsigned p = s_snap->pal[i], r = (p >> 10) & 31, g = (p >> 5) & 31, b = p & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++) {
		const int ly = y + VIS_Y;
		uint16_t *d = bm + y * pitch;
		// background: 8x8, a pixel a byte, even columns from the first half of the region and odd from the second
		for (int x = 0; x < VIS_W; x++) {
			const int lx = x + VIS_X;
			const uint32_t code = s_snap->bg[(ly >> 3) * 64 + (lx >> 3)] % s_bg_n;
			const int px = lx & 7;
			d[x] = s_bg[(px & 1) * s_bg_half + code * 32 + (ly & 7) * 4 + (px >> 1)];
		}
		// foreground: 4x4, the same split, pen 0xff transparent
		for (int x = 0; x < VIS_W; x++) {
			const int lx = x + VIS_X;
			const uint32_t code = s_snap->fg[(ly >> 2) * 128 + (lx >> 2)] % s_fg_n;
			const int px = lx & 3;
			const uint8_t p = s_fg[(px & 1) * s_fg_half + code * 8 + (ly & 3) * 2 + (px >> 1)];
			if (p != 0xff)
				d[x] = (uint16_t)(0x100 | p);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t->pal, sizeof(s_snap->pal));
	memcpy(s_snap->bg, t->bg, sizeof(s_snap->bg));
	memcpy(s_snap->fg, t->fg, sizeof(s_snap->fg));
	rbx_video_frame_done();
}

static void sound_line(void)
{
	t->snd_frac += (uint64_t)s_oki.rate * 1000;
	const uint64_t den = (uint64_t)FRAME_MHZ * LINES;
	while (t->snd_frac >= den) {
		t->snd_frac -= den;
		rbx_audio_put(oki_sample(&s_oki));
	}
}

// ---- init / frame ----
static void gumbo_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, sizeof(*t));
	oki_reset(&s_oki);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void gumbo_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int gumbo_supported(const char *machine)
{
	return !strcmp(machine, "gumbo") || !strcmp(machine, "mspuzzle") || !strcmp(machine, "dblpoint");
}

static int gumbo_init(const rbx_game *g)
{
	s_map = !strcmp(g->machine, "mspuzzle") ? M_MSPUZZLE : !strcmp(g->machine, "dblpoint") ? M_DBLPOINT : M_GUMBO;
	uint32_t bsize = 0, fsize = 0, osize = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_bg = rbx_region("bgtiles", &bsize);
	s_fg = rbx_region("fgtiles", &fsize);
	const uint8_t *oki = rbx_region("oki", &osize);
	if (!s_rom || s_rom_size < 0x40000 || !s_bg || !s_fg || !oki || bsize < 64 || fsize < 16) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bg_half = bsize / 2;
	s_fg_half = fsize / 2;
	s_bg_n = s_bg_half / 32;
	s_fg_n = s_fg_half / 8;
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	oki_init(&s_oki, OKI_CLOCK, 1, oki, osize, 120);   // (0.47)
	if (!t || !s_snap || rbx_audio_setup(s_oki.rate) || rbx_video_setup(VIS_W, VIS_H, 0x200)) {
		rbx_fail("%s: out of memory", g->set);
		gumbo_exit();
		return -1;
	}
	s_port_in = rbx_port_find("P1_P2");
	s_port_dsw = rbx_port_find("DSW");
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	switch (s_map) {
	case M_GUMBO:
		m68k_bus_map(0x000000, 0x03ffff, s_rom, s_rom_size < 0x40000 ? s_rom_size : 0x40000, 1, 0);
		m68k_bus_map(0x080000, 0x083fff, t->ram, 0x4000, 1, 1);
		m68k_bus_map(0x1b0000, 0x1b03ff, t->pal, 0x400, 1, 1);
		m68k_bus_map(0x1e0000, 0x1e0fff, t->bg, 0x1000, 1, 1);
		m68k_bus_map(0x1f0000, 0x1f3fff, t->fg, 0x4000, 1, 1);
		s_a_in = 0x1c0100; s_a_dsw = 0x1c0200; s_a_oki = 0x1c0300;
		break;
	case M_MSPUZZLE:
		m68k_bus_map(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
		m68k_bus_map(0x100000, 0x103fff, t->ram, 0x4000, 1, 1);
		m68k_bus_map(0x190000, 0x197fff, t->fg, 0x8000, 1, 1);
		m68k_bus_map(0x1a0000, 0x1a03ff, t->pal, 0x400, 1, 1);
		m68k_bus_map(0x1c0000, 0x1c1fff, t->bg, 0x2000, 1, 1);
		s_a_in = 0x1b0100; s_a_dsw = 0x1b0200; s_a_oki = 0x1b0300;
		break;
	default:   // dblpoint (the palette is write only there; mapped as RAM, the game does not read it)
		m68k_bus_map(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
		m68k_bus_map(0x080000, 0x083fff, t->ram, 0x4000, 1, 1);
		m68k_bus_map(0x1b0000, 0x1b03ff, t->pal, 0x400, 1, 1);
		m68k_bus_map(0x1e0000, 0x1e3fff, t->fg, 0x4000, 1, 1);
		m68k_bus_map(0x1f0000, 0x1f0fff, t->bg, 0x1000, 1, 1);
		s_a_in = 0x1c0100; s_a_dsw = 0x1c0200; s_a_oki = 0x1c0300;
		break;
	}
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	gumbo_reset();
	return 0;
}

static void gumbo_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y + VIS_H) {   // irq1_line_hold at vblank
			vblank_capture();
			m68k_bus_hold_irq(1);
		}
		m68k_execute(rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		sound_line();
	}
}

static int gumbo_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "gumbo", t, sizeof(*t));
	rc |= rbx_state_io(ctx, "oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int gumbo_save(void *ctx) { return gumbo_state(ctx, 0); }
static int gumbo_load(void *ctx) { return gumbo_state(ctx, 1); }

const rbx_driver rbx_drv_gumbo = { "Min Corp. Gumbo", gumbo_init, gumbo_exit, gumbo_reset, gumbo_frame, gumbo_save,
                                   gumbo_load, gumbo_supported, gumbo_render, NULL };
