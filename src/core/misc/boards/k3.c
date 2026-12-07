/*  Oriental Soft / Promat 1945k III hardware: 1945k III, Solite Spirits, '96 Flag Rally. Ported from MAME 0.289
    src/mame/promat/1945kiii.cpp (BSD-3-Clause, copyright-holders: David Haywood, R. Belmont).
    A 68000 at 16 MHz (IRQ 4 held at vblank), one or two OKI M6295 at 1 MHz (pin 7 high, 0x40000 banks), a 32x32
    tilemap of 16x16 8bpp tiles (scrolled, opaque) and up to 2048 16x16 8bpp sprites (colour 1, bit 15 of the second
    word: drawn in pen 0xff), both from copies of their RAM made at a rising (k3) / falling (flagrall) edge of a control
    bit, the sprite count cut at the screen's clocks (4 + 128 a sprite, as MAME). 512 colours xBGR 555.
    The graphics ROMs are 8bpp raw (a byte a pixel): drawn from the regions as they are.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"

#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 16000000
#define OKI_CLOCK 1000000
#define PIX_CLOCK 6750000   // 27 MHz / 4
#define HTOTAL 432
#define VIS_W 320

static int s_flagrall;                    // (the flagrall machine: one OKI, 315 lines, 240 visible)
static int s_lines, s_vis_h, s_frame_mhz;
static uint8_t *s_rom, *s_spr, *s_tiles;
static uint32_t s_rom_size, s_spr_n, s_tile_n;
static okim6295_t s_oki[2];
static int s_port_in, s_port_sys, s_port_dsw;

static struct k3_state {
	uint16_t ram[0x8000];        // 100000-10ffff
	uint16_t ram2[0x8000];       // 8c0000-8cffff (k3)
	uint16_t pal[0x200];         // 200000-2003ff
	uint16_t spr[2][0x800];      // 240000-240fff, 280000-280fff
	uint16_t bg[0x800];          // 2c0000-2c0fff (the tilemap is the first 0x400)
	uint16_t spr_buf[2][0x800], bg_buf[0x400];
	uint16_t scrollx, scrolly;
	uint8_t refresh, pad_;
	uint32_t oki_bank[2];
	uint64_t cpu_frac, snd_frac;
} *t;

static struct { uint16_t pal[0x200], spr[2][0x800], bg[0x400], scrollx, scrolly; } *s_snap;

// (vram_buffer: the copies at the flip-flop's edge)
static void vram_buffer(int on)
{
	if (!t->refresh && on) {
		memcpy(t->spr_buf, t->spr, sizeof(t->spr_buf));
		memcpy(t->bg_buf, t->bg, sizeof(t->bg_buf));
	}
	t->refresh = (uint8_t)on;
}

static void set_oki_bank(int i, uint32_t bank)
{
	t->oki_bank[i] = bank;
	s_oki[i].bank = bank * 0x40000;
}

// ---- bus ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	switch (a) {
	case 0x400000: return (uint16_t)rbx_port_read(s_port_in);
	case 0x440000: return (uint16_t)rbx_port_read(s_port_sys);
	case 0x480000: return (uint16_t)rbx_port_read(s_port_dsw);
	case 0x4c0000: return oki_read(&s_oki[0]);
	case 0x500000: return s_flagrall ? 0 : oki_read(&s_oki[1]);
	default: return 0;
	}
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	switch (a) {
	case 0x340000: t->scrollx = (uint16_t)((t->scrollx & ~mask) | (v & mask)); break;
	case 0x380000: t->scrolly = (uint16_t)((t->scrolly & ~mask) | (v & mask)); break;
	case 0x3c0000:
		if (s_flagrall) {   // (flagrall_soundbanks_w: data &= mem_mask; bit 5 low = the copy, bits 1-2 the bank)
			v &= mask;
			vram_buffer(!((v >> 5) & 1));
			set_oki_bank(0, (v & 6) >> 1);
		} else {            // (k3_soundbanks_w: bit 0 the copy, bit 1 / 2 the OKIs' banks)
			vram_buffer(v & 1);
			set_oki_bank(1, (v >> 2) & 1);
			set_oki_bank(0, (v >> 1) & 1);
		}
		break;
	// (k3: cswidth(16), a byte write to the even address reaches the OKI too, the 68000 putting the byte on both
	// halves of the bus)
	case 0x4c0000:
		if (mask & 0xff) oki_write(&s_oki[0], (uint8_t)v);
		else if (!s_flagrall) oki_write(&s_oki[0], (uint8_t)(v >> 8));
		break;
	case 0x500000:
		if (!s_flagrall) oki_write(&s_oki[1], (uint8_t)(mask & 0xff ? v : v >> 8));
		break;
	default: break;
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static void draw_tile(uint16_t *bm, int pitch, uint32_t code, uint16_t pal, int flicker, int sx, int sy)
{
	const uint8_t *src = s_spr + (size_t)(code % s_spr_n) * 256;
	for (int y = 0; y < 16; y++) {
		const int dy = sy + y;
		if (dy < 0 || dy >= s_vis_h) continue;
		uint16_t *d = bm + dy * pitch;
		const uint8_t *row = src + y * 16;
		for (int x = 0; x < 16; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx >= VIS_W || !row[x]) continue;
			d[dx] = (uint16_t)(pal | (flicker ? 0xff : row[x]));
		}
	}
}

static void k3_render(void)
{
	for (int i = 0; i < 0x200; i++) {   // xBGR_555
		const unsigned p = s_snap->pal[i], r = p & 31, g = (p >> 5) & 31, b = (p >> 10) & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < s_vis_h; y++) {
		const int ly = (y + s_snap->scrolly) & 511;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = (x + s_snap->scrollx) & 511;
			const uint32_t code = s_snap->bg[(ly >> 4) * 32 + (lx >> 4)];
			d[x] = s_tiles[(size_t)(code % s_tile_n) * 256 + (ly & 15) * 16 + (lx & 15)];
		}
	}
	// the sprites in their RAM's order, cut where the screen's clocks run out
	const uint32_t max_cycle = (uint32_t)(HTOTAL * s_lines);
	uint32_t cycle = 0;
	for (int i = 0; i < 0x800; i++) {
		cycle += 4 + 128;
		if (cycle > max_cycle) break;
		const uint16_t a = s_snap->spr[0][i], b = s_snap->spr[1][i];
		const int xpos = (a >> 8) | (b & 1) << 8, ypos = a & 0xff;
		const uint32_t code = (b & 0x7ffe) >> 1;
		const int fl = (b >> 15) & 1;
		draw_tile(bm, pitch, code, 0x100, fl, xpos, ypos);
		draw_tile(bm, pitch, code, 0x100, fl, xpos, ypos - 0x100);
		draw_tile(bm, pitch, code, 0x100, fl, xpos - 0x200, ypos);
		draw_tile(bm, pitch, code, 0x100, fl, xpos - 0x200, ypos - 0x100);
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t->pal, sizeof(t->pal));
	memcpy(s_snap->spr, t->spr_buf, sizeof(t->spr_buf));
	memcpy(s_snap->bg, t->bg_buf, sizeof(t->bg_buf));
	s_snap->scrollx = t->scrollx;
	s_snap->scrolly = t->scrolly;
	rbx_video_frame_done();
}

// ---- sound: the OKIs at their rate ----
static void sound_line(void)
{
	t->snd_frac += (uint64_t)s_oki[0].rate * 1000;
	const uint64_t den = (uint64_t)s_frame_mhz * (uint64_t)s_lines;
	while (t->snd_frac >= den) {
		t->snd_frac -= den;
		int32_t v = oki_sample(&s_oki[0]);
		if (!s_flagrall)
			v += oki_sample(&s_oki[1]);
		rbx_audio_put(v);
	}
}

// ---- init / frame ----
static void k3_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, sizeof(*t));
	for (int i = 0; i < 2; i++) {
		oki_reset(&s_oki[i]);
		set_oki_bank(i, 0);
	}
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void k3_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int k3_supported(const char *machine) { return !strcmp(machine, "k3") || !strcmp(machine, "flagrall"); }

static int k3_init(const rbx_game *g)
{
	s_flagrall = !strcmp(g->machine, "flagrall");
	s_lines = s_flagrall ? 315 : 262;
	s_vis_h = s_flagrall ? 240 : 224;
	s_frame_mhz = (int)((uint64_t)PIX_CLOCK * 1000 / ((uint64_t)HTOTAL * (uint64_t)s_lines));
	uint32_t ssize = 0, tsize = 0, o1size = 0, o2size = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_spr = rbx_region("sprites", &ssize);
	s_tiles = rbx_region("tiles", &tsize);
	const uint8_t *o1 = rbx_region("oki1", &o1size), *o2 = s_flagrall ? NULL : rbx_region("oki2", &o2size);
	if (!s_rom || s_rom_size < 0x100000 || !s_spr || !s_tiles || !o1 || (!s_flagrall && !o2)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_spr_n = ssize / 256;
	s_tile_n = tsize / 256;
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	oki_init(&s_oki[0], OKI_CLOCK, 1, o1, o1size, 256);
	oki_init(&s_oki[1], OKI_CLOCK, 1, s_flagrall ? o1 : o2, s_flagrall ? o1size : o2size, 256);
	if (!t || !s_snap || rbx_audio_setup(s_oki[0].rate) || rbx_video_setup(VIS_W, s_vis_h, 0x200)) {
		rbx_fail("%s: out of memory", g->set);
		k3_exit();
		return -1;
	}
	s_port_in = rbx_port_find("INPUTS");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw = rbx_port_find("DSW");
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, 0x100000, 1, 0);
	m68k_bus_map(0x100000, 0x10ffff, t->ram, sizeof(t->ram), 1, 1);
	m68k_bus_map(0x200000, 0x2003ff, t->pal, sizeof(t->pal), 1, 1);
	m68k_bus_map(0x240000, 0x240fff, t->spr[0], sizeof(t->spr[0]), 1, 1);
	m68k_bus_map(0x280000, 0x280fff, t->spr[1], sizeof(t->spr[1]), 1, 1);
	m68k_bus_map(0x2c0000, 0x2c0fff, t->bg, sizeof(t->bg), 1, 1);
	if (!s_flagrall)
		m68k_bus_map(0x8c0000, 0x8cffff, t->ram2, sizeof(t->ram2), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	k3_reset();
	return 0;
}

static void k3_frame(void)
{
	rbx_audio.frame_mhz = (uint32_t)s_frame_mhz;
	for (int line = 0; line < s_lines; line++) {
		if (line == s_vis_h) {   // irq4_line_hold at vblank
			vblank_capture();
			m68k_bus_hold_irq(4);
		}
		m68k_execute(rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, (uint32_t)s_frame_mhz, s_lines));
		sound_line();
	}
}

static int k3_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "k3", t, sizeof(*t));
	for (int i = 0; i < 2; i++)
		rc |= rbx_state_io(ctx, i ? "oki1" : "oki0", s_oki[i].v, sizeof(s_oki[i].v) + sizeof(int));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		for (int i = 0; i < 2; i++)
			set_oki_bank(i, t->oki_bank[i]);
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int k3_save(void *ctx) { return k3_state(ctx, 0); }
static int k3_load(void *ctx) { return k3_state(ctx, 1); }

const rbx_driver rbx_drv_k3 = { "Oriental Soft 1945k III", k3_init, k3_exit, k3_reset, k3_frame, k3_save, k3_load,
                                k3_supported, k3_render, NULL };
