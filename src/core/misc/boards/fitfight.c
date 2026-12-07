/*  Nix "Fit of Fighting" boards (Fit of Fighting, The History of Martial Arts, the 'BB' prototype). Ported from MAME
    0.289 src/mame/nix/fitfight.cpp, fitfight_v.cpp (BSD-3-Clause, copyright-holders: David Haywood).
    A 68000 at 12 MHz (IRQ 2 at vblank, held); three 1024 x 256 layers of 8x8x4 tiles (column order, the background
    opaque), 16x16 sprites (4 bpp, the prototype 5 bpp) in two priorities, xRGB 555 colours. The uPD78C10 sound CPU and
    the OKI M6295 are not hooked up in MAME (MACHINE_NO_SOUND: the sound CPU talks to nothing), so the board is silent.
    320 x 256 with 296 x 224 visible, 60 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 12000000
#define LINES 256
#define VBL_LINE 240
#define VIS_X 16
#define VIS_Y 16
#define VIS_W 296
#define VIS_H 224
#define FRAME_MHZ 60000

enum { G_FITFIGHT, G_HISTRYMA, G_BBPROT, G_HOTMINDFF };

static int s_g, s_bbprot;
static uint8_t *s_rom;
static uint32_t s_rom_size, s_npal;
static rbx_gfx s_tiles, s_sprites;
static int s_port[4];   // P1_P2, EXTRA, SYSTEM_DSW2, DSW3_DSW1
static uint16_t s_tile_base[3], s_spr_base, s_spr_shift;

static struct ff_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t ram2[0x10000 / 2];   // (ff0000: Hot Mind)
	uint16_t vram[0x1c000 / 2];   // b00000-b1bffff: the unused layer, bak, mid, txt, more RAM
	uint16_t pal[0x4000 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t r700000, r800000, r900000, ra00000;
	uint16_t data_700000;
	uint32_t rng;
	uint64_t cpu_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t pal[0x2000];
	uint16_t vram[0xc000 / 2];   // bak, mid, txt
	uint16_t spr[0x400];
	uint16_t r700000, r900000, ra00000;
} *s_snap;

// ---- the main CPU ----
static uint16_t r700000(void)
{
	const uint16_t d = b.data_700000;
	switch (s_g) {
	case G_HISTRYMA: return (uint16_t)((d & 0x00aa) | ((d & 0x0055) >> 2));
	case G_BBPROT:
		return (uint16_t)((d & 0x000b) | ((d & 0x01d0) >> 2) | ((d & 0x0004) << 6) | ((d & 0x0020) << 2));
	default: return (uint16_t)(d << 2);
	}
}

static uint16_t io_r16(uint32_t a)
{
	if (s_bbprot) {
		switch (a) {
		case 0x300000: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x380000: return (uint16_t)rbx_port_read(s_port[1]);
		case 0x400000: return (uint16_t)rbx_port_read(s_port[2]);
		case 0x480000: return (uint16_t)rbx_port_read(s_port[3]);
		case 0x700000: return r700000();
		default: return 0;
		}
	}
	switch (a) {
	case 0x200000:
		if (s_g == G_HOTMINDFF) {   // (MAME: machine().rand())
			b.rng = b.rng * 1103515245u + 12345u;
			return (uint16_t)(b.rng >> 16);
		}
		return (uint16_t)rbx_port_read(s_port[0]);
	case 0x300000: return (uint16_t)rbx_port_read(s_port[1]);
	case 0x400000: return (uint16_t)rbx_port_read(s_port[2]);
	case 0x500000: return (uint16_t)rbx_port_read(s_port[3]);
	case 0x700000: return r700000();
	case 0x800000: return b.r800000;
	case 0x900000: return b.r900000;
	case 0xa00000: return b.ra00000;
	default: return 0;
	}
}

static void combine(uint16_t *r, uint16_t data, uint16_t mask) { *r = (uint16_t)((*r & ~mask) | (data & mask)); }

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	switch (a) {
	case 0x700000:
		combine(&b.r700000, data, mask);
		if (data < 0x0200)   // (fitfight_700000_w: the writes of 0x0200 are not kept)
			b.data_700000 = data;
		break;
	case 0x800000: combine(&b.r800000, data, mask); break;
	case 0x900000: combine(&b.r900000, data, mask); break;
	case 0xa00000: combine(&b.ra00000, data, mask); break;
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
	io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size < 0x100000 ? s_rom_size : 0x100000, 1, 0);
	if (s_bbprot) {
		m68k_bus_map(0xb04000, 0xb0ffff, b.vram + 0x2000, 0xc000, 1, 1);
		m68k_bus_map(0xc00000, 0xc03fff, b.pal, 0x4000, 1, 1);
	} else {
		m68k_bus_map(0xb00000, 0xb1bfff, b.vram, sizeof(b.vram), 1, 1);
		m68k_bus_map(0xc00000, 0xc00fff, b.pal, 0x1000, 1, 1);
		m68k_bus_map(0xff0000, 0xffffff, b.ram2, sizeof(b.ram2), 1, 1);
	}
	m68k_bus_map(0xd00000, 0xd007ff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0xe00000, 0xe0ffff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- video ----
// one layer (0 bak, 1 mid, 2 txt): a tile row at a time; layer 0 opaque
static void draw_layer(int l, int sx, int sy, uint16_t *bm, int pitch)
{
	const uint16_t *vram = s_snap->vram + l * 0x2000;
	const uint16_t cb = s_tile_base[2 - l];   // (gfx 0 txt, 1 mid, 2 bak)
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + VIS_Y + sy) & 255;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + VIS_X + sx) & 1023;
			const int idx = (tx >> 3) * 32 + (ty >> 3);   // (TILEMAP_SCAN_COLS, 128 x 32)
			const uint16_t attr = vram[idx * 2];
			const uint32_t code = rbx_wrap(vram[idx * 2 + 1], s_tiles.count);
			const int flipx = !((attr >> 5) & 1);
			const uint16_t pb = (uint16_t)(cb + (attr & 0x1f) * 16);
			const uint8_t *p = s_tiles.pix + (size_t)code * 64 + (ty & 7) * 8;
			int n = 8 - (tx & 7);
			if (n > VIS_W - x)
				n = VIS_W - x;
			if (l == 0 || s_tiles.used[code]) {
				for (int i = 0, fx = tx & 7; i < n; i++, fx++) {
					const uint8_t pix = p[flipx ? 7 - fx : fx];
					if (l == 0 || pix)
						d[x + i] = (uint16_t)(pb + pix);
				}
			}
			x += n;
		}
	}
}

static void draw_sprites(int layer, uint16_t *bm, int pitch)
{
	const uint16_t *src = s_snap->spr;
	for (int i = 0; i < 0x200; i++, src += 4) {
		if (src[0] & 0x8000)
			break;
		const int prio = (src[1] & 0x0400) >> 10;
		if (prio != layer)
			continue;
		const int xflip = !(src[1] & 1), yflip = (src[1] & 2) != 0;
		const int colr = s_bbprot ? (src[1] & 0xf8) >> 3 : (src[1] & 0xfc) >> 2;
		const int ypos = 0xff - (int)src[0] - 14 - VIS_Y, xpos = (int)src[3] - 38 - VIS_X;
		const uint32_t code = rbx_wrap(src[2], s_sprites.count);
		if (!s_sprites.used[code] || xpos <= -16 || xpos >= VIS_W || ypos <= -16 || ypos >= VIS_H)
			continue;
		const uint16_t pb = (uint16_t)(s_spr_base + (colr << s_spr_shift));
		const uint8_t *g = s_sprites.pix + (size_t)code * 256;
		const int x0 = xpos < 0 ? -xpos : 0, x1 = xpos + 16 > VIS_W ? VIS_W - xpos : 16;
		for (int r = 0; r < 16; r++) {
			const int yy = ypos + r;
			if (yy < 0 || yy >= VIS_H)
				continue;
			const uint8_t *s = g + (yflip ? 15 - r : r) * 16;
			uint16_t *d = bm + yy * pitch + xpos;
			if (xflip) {
				for (int k = x0; k < x1; k++)
					if (s[15 - k])
						d[k] = (uint16_t)(pb + s[15 - k]);
			} else {
				for (int k = x0; k < x1; k++)
					if (s[k])
						d[k] = (uint16_t)(pb + s[k]);
			}
		}
	}
}

static void ff_render(void)
{
	for (uint32_t i = 0; i < s_npal; i++) {   // xRGB 555
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = (v >> 10) & 31, g = (v >> 5) & 31, bl = v & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (s_snap->r700000 & 0x8000) {   // (the black pen: past the palette, kept 0)
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < VIS_W; x++)
				bm[y * pitch + x] = (uint16_t)s_npal;
		return;
	}
	draw_layer(0, (s_snap->ra00000 & 0xffe0) >> 5, s_snap->ra00000 & 0xff, bm, pitch);
	draw_sprites(0, bm, pitch);
	draw_layer(1, (s_snap->r900000 & 0xffe0) >> 5, s_snap->r900000 & 0xff, bm, pitch);
	draw_sprites(1, bm, pitch);
	draw_layer(2, 0, 0, bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, b.pal, s_npal * 2);
	memcpy(s_snap->vram, b.vram + 0x2000, sizeof(s_snap->vram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	s_snap->r700000 = b.r700000;
	s_snap->r900000 = b.r900000;
	s_snap->ra00000 = b.ra00000;
	rbx_video_frame_done();
}

// ---- frame ----
static void ff_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {
			vblank_capture();
			m68k_bus_hold_irq(2);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
	}
	for (int i = 0; i < 800; i++)   // (silent: MAME has no sound for these)
		rbx_audio_put(0);
}

static void ff_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static int ff_supported(const char *machine) { return !strcmp(machine, "fitfight") || !strcmp(machine, "bbprot"); }

static void ff_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int ff_init(const rbx_game *g)
{
	if (!ff_supported(g->machine)) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_bbprot = !strcmp(g->machine, "bbprot");
	s_g = s_bbprot ? G_BBPROT : !strncmp(g->set, "histryma", 8) ? G_HISTRYMA : !strcmp(g->set, "hotmindff") ? G_HOTMINDFF
	                                                                                                     : G_FITFIGHT;
	s_npal = s_bbprot ? 0x2000 : 0x800;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint32_t tsize = 0, ssize = 0;
	const uint8_t *tiles = rbx_region("gfx1", &tsize), *spr = rbx_region("gfx2", &ssize);
	if (!s_rom || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = (struct ff_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_bp || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		ff_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		const uint32_t tq = tsize / 4 * 8;
		const uint32_t tp[4] = { 0, tq, 2 * tq, 3 * tq };
		uint32_t tx[8], ty[8], sx[16], sy[16];
		for (int i = 0; i < 8; i++) {
			tx[i] = (uint32_t)i;
			ty[i] = (uint32_t)(i * 8);
		}
		for (int i = 0; i < 16; i++) {
			sx[i] = (uint32_t)((i & 7) + (i >> 3) * 64);
			sy[i] = (uint32_t)((i & 7) * 8 + (i >> 3) * 128);
		}
		const int sn = s_bbprot ? 5 : 4;
		const uint32_t sq = ssize / (uint32_t)sn * 8;
		const uint32_t sp[5] = { 0, sq, 2 * sq, 3 * sq, 4 * sq };
		const rbx_gfx_layout lt = { 8, 8, 4, tp, tx, ty, 64 };
		const rbx_gfx_layout ls = { 16, 16, sn, sp, sx, sy, 256 };
		if (rbx_gfx_decode(&s_tiles, &lt, tiles, tsize / 4) || rbx_gfx_decode(&s_sprites, &ls, spr, ssize / (uint32_t)sn)) {
			rbx_fail("%s: out of memory", g->set);
			ff_exit();
			return -1;
		}
	}
	if (s_bbprot) {
		s_tile_base[0] = 0x0000;
		s_tile_base[1] = 0x0800;
		s_tile_base[2] = 0x1000;
		s_spr_base = 0x1800;
		s_spr_shift = 5;
	} else {
		s_tile_base[0] = 0x000;
		s_tile_base[1] = 0x200;
		s_tile_base[2] = 0x400;
		s_spr_base = 0x600;
		s_spr_shift = 4;
	}
	static const char *const tags[4] = { "P1_P2", "EXTRA", "SYSTEM_DSW2", "DSW3_DSW1" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(tags[i]);
	// (pens past the palette: the sprites' colours 0x600 + 63 * 16 run past 0x800 in MAME too; black)
	if (rbx_audio_setup(48000) || rbx_video_setup(VIS_W, VIS_H, (int)s_npal + 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		ff_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	ff_reset();
	return 0;
}

static int ff_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "fitfight", &b, (uint32_t)offsetof(struct ff_state, state_end));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int ff_save(void *ctx) { return ff_state(ctx, 0); }
static int ff_load(void *ctx) { return ff_state(ctx, 1); }

const rbx_driver rbx_drv_fitfight = { "Nix Fit of Fighting", ff_init, ff_exit, ff_reset, ff_frame, ff_save, ff_load,
                                      ff_supported, ff_render, NULL };
