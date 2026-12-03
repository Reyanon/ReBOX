/*  Yun Sung's later 68000 boards (Multi 5 / New Multi Game 5, Search Eye, Search Eye Plus, Puzzle Club, Garogun
    Seroyang, 7 Ordi, Wonder Stick). Ported from MAME 0.289 src/mame/yunsung/nmg5.cpp (BSD-3-Clause,
    copyright-holders: Pierpaolo Prazzoli) and src/mame/shared/decospr.cpp (src/core/video/decospr.c).
    A 68000 at 16 MHz (IRQ 6 at vblank); two 512 x 512 layers of 8x8x8 tiles (a bank register), a 512 x 256 bitmap of
    16 colours and a bootleg DECO 52 sprite chip (16x16x5), in an order from a register. Sound: a Z80 at 4 MHz (an NMI
    with each command) with a YM3812 and an OKI (two banks). A protection port returns a value per game.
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

enum { N_NMG5, N_GAROGUN, N_PCLUBYS, N_SEARCHP2, N_7ORDI, N_COUNT };
static const char *const s_mnames[N_COUNT] = { "nmg5", "garogun", "pclubys", "searchp2", "_7ordi" };

#define CPU_CLOCK 16000000
#define LINES 256
#define VIS_W 320
#define VIS_H 240

static int s_m, s_fps_mhz;
static uint32_t s_base;   // (the I/O area: 0x180000 or, on the Puzzle Club map, 0x480000)
static uint8_t s_prot_val;
static uint8_t *s_rom, *s_zrom, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_oki_size, s_zrom_end;
static rbx_gfx s_tiles, s_sprites;
static decospr_t s_spr;
static int s_port_dsw, s_port_sys, s_port_in;
static okim6295_t s_oki;
static z80 s_z80;
static int s_ym_irq;
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;

static struct nmg5_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t pal[0x800 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t vram[2][0x2000 / 2];
	uint16_t scroll[4];
	uint8_t pixmap[256][512];   // (pens 0-15: 0x300 + pen)
	uint8_t prot_input, priority, gfx_bank, latch, okibank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t pal[0x400];
	uint16_t spr[0x400];
	uint16_t vram[2][0x1000];
	uint16_t scroll[4];
	uint8_t pixmap[256][512];
	uint8_t priority, gfx_bank;
} *s_snap;

// ---- the main CPU ----
static uint16_t io_r16(uint32_t a)
{
	if (a >= 0x800000 && a < 0x810000) {   // (two pixels a byte)
		const uint32_t o = a - 0x800000;
		uint16_t v = 0;
		for (int k = 0; k < 2; k++) {
			const uint32_t bo = o + (uint32_t)k;
			const int sy = (int)(bo >> 8) & 0xff, sx = (int)(bo & 0xff) << 1;
			v = (uint16_t)(v << 8 | (b.pixmap[sy][sx & ~1] << 4) | b.pixmap[sy][sx | 1]);
		}
		return v;
	}
	if (a >= s_base && a < s_base + 0x10) {
		switch (a - s_base) {
		case 0x4: return (uint16_t)(s_prot_val | b.prot_input);
		case 0x8: return (uint16_t)rbx_port_read(s_port_dsw);
		case 0xa: return (uint16_t)rbx_port_read(s_port_sys);
		case 0xc: return (uint16_t)rbx_port_read(s_port_in);
		}
	}
	return 0xffff;
}

static void pixmap_w(uint32_t o, uint8_t data)
{
	const int sy = (int)(o >> 8) & 0xff, sx = (int)(o & 0xff) << 1;
	b.pixmap[sy][sx & ~1] = (uint8_t)(data >> 4);
	b.pixmap[sy][sx | 1] = (uint8_t)(data & 0x0f);
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0x800000 && a < 0x810000) {
		if (mask & 0xff00)
			pixmap_w(a - 0x800000, (uint8_t)(data >> 8));
		if (mask & 0x00ff)
			pixmap_w(a - 0x800000 + 1, (uint8_t)data);
		return;
	}
	const uint32_t sb = s_base == 0x180000 ? 0x300000 : 0x500000;   // (the scroll registers)
	if (a >= sb + 2 && a < sb + 0xa) {
		uint16_t *r = &b.scroll[(a - sb - 2) >> 1];
		*r = (uint16_t)((*r & ~mask) | (data & mask));
		return;
	}
	if (a >= s_base && a < s_base + 0x10) {
		switch (a - s_base) {
		case 0x0:   // (the odd byte: the sound command, with an NMI)
			if (mask & 0x00ff) {
				b.latch = (uint8_t)data;
				z80_gen_nmi(&s_z80);
			}
			break;
		case 0x4: b.prot_input = (uint8_t)(data & 0x0f); break;
		case 0x6: b.gfx_bank = (uint8_t)(data & 3); break;
		case 0xe: b.priority = (uint8_t)(data & 7); break;
		}
	}
}

static uint8_t r8(uint32_t a)
{
	if (a >= 0x800000 && a < 0x810000) {
		const uint32_t o = a - 0x800000;
		const int sy = (int)(o >> 8) & 0xff, sx = (int)(o & 0xff) << 1;
		return (uint8_t)((b.pixmap[sy][sx & ~1] << 4) | b.pixmap[sy][sx | 1]);
	}
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v)
{
	if (a >= 0x800000 && a < 0x810000) {
		pixmap_w(a - 0x800000, v);
		return;
	}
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
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size < 0x100000 ? s_rom_size : 0x100000, 1, 0);
	if (s_base == 0x180000) {
		m68k_bus_map(0x120000, 0x12ffff, b.ram, sizeof(b.ram), 1, 1);
		m68k_bus_map(0x140000, 0x1407ff, b.pal, sizeof(b.pal), 1, 1);
		m68k_bus_map(0x160000, 0x1607ff, b.spr, sizeof(b.spr), 1, 1);
		m68k_bus_map(0x320000, 0x321fff, b.vram[0], sizeof(b.vram[0]), 1, 1);
		m68k_bus_map(0x322000, 0x323fff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	} else {
		m68k_bus_map(0x200000, 0x20ffff, b.ram, sizeof(b.ram), 1, 1);
		m68k_bus_map(0x440000, 0x4407ff, b.pal, sizeof(b.pal), 1, 1);
		m68k_bus_map(0x460000, 0x4607ff, b.spr, sizeof(b.spr), 1, 1);
		m68k_bus_map(0x520000, 0x521fff, b.vram[0], sizeof(b.vram[0]), 1, 1);
		m68k_bus_map(0x522000, 0x523fff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	}
}

// ---- sound ----
static uint8_t oki_read_bank(void *user, uint32_t a)
{
	(void)user;
	const uint32_t o = (uint32_t)b.okibank * 0x40000 + a;
	return o < s_oki_size ? s_oki_rom[o] : 0;
}
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < s_zrom_end)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (a >= s_zrom_end + 0x800 - 0x800 && a < s_zrom_end + 0x800)
		return b.zram[a - s_zrom_end];
	return 0xff;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= s_zrom_end && a < s_zrom_end + 0x800)
		b.zram[a - s_zrom_end] = v;
}
static uint8_t z80_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x10: case 0x11: return rbx_ym_read(0, port & 1);
	case 0x18: return b.latch;
	case 0x1c: return oki_read(&s_oki);
	default: return 0xff;
	}
}
static void z80_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x00: b.okibank = v & 1; break;
	case 0x10: case 0x11: rbx_ym_write(0, port & 1, v); break;
	case 0x1c: oki_write(&s_oki, v); break;
	}
}
static void ym_irq(int state) { s_ym_irq = state; }

// ---- video ----
static void draw_layer(int l, uint16_t *bm, int pitch)
{
	if (!s_tiles.count)
		return;
	const int scx = l == 0 ? s_snap->scroll[2] + 3 : s_snap->scroll[0] - 1;
	const int scy = l == 0 ? s_snap->scroll[3] + 9 : s_snap->scroll[1] + 9;
	const uint16_t *vram = s_snap->vram[l];
	const uint32_t bank = (uint32_t)s_snap->gfx_bank << 16;
	const uint16_t cb = (uint16_t)((l ^ 1) * 256);
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + scy) & 511;
		const uint16_t *row = vram + (ty >> 3) * 64;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = (x + scx) & 511;
			const uint32_t code = rbx_wrap(row[tx >> 3] | bank, s_tiles.count);
			const uint8_t pix = s_tiles.pix[code * 64 + (ty & 7) * 8 + (tx & 7)];
			if (l == 0 || pix)
				d[x] = (uint16_t)(cb + pix);
		}
	}
}

static void draw_pixmap(uint16_t *bm, int pitch)   // (copybitmap_trans at -12, -9, 0x300 transparent)
{
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + 9;
		if (sy > 255)
			break;
		const uint8_t *s = s_snap->pixmap[sy] + 12;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++)
			if (s[x])
				d[x] = (uint16_t)(0x300 + s[x]);
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	decospr_t spr = s_spr;
	decospr_draw(&spr, s_snap->spr, 0x400, bm, NULL, pitch, VIS_W, VIS_H, 0, 1, 0);
}

static void nm_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // xBGR 555
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = v & 31, g = (v >> 5) & 31, bl = (v >> 10) & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	draw_layer(0, bm, pitch);
	switch (s_snap->priority) {
	case 0: draw_sprites(bm, pitch); draw_layer(1, bm, pitch); draw_pixmap(bm, pitch); break;
	case 1: draw_pixmap(bm, pitch); draw_sprites(bm, pitch); draw_layer(1, bm, pitch); break;
	case 2: draw_sprites(bm, pitch); draw_pixmap(bm, pitch); draw_layer(1, bm, pitch); break;
	case 3: draw_layer(1, bm, pitch); draw_sprites(bm, pitch); draw_pixmap(bm, pitch); break;
	case 7: draw_layer(1, bm, pitch); draw_pixmap(bm, pitch); draw_sprites(bm, pitch); break;
	default: break;   // (4-6: MAME draws the back layer only)
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	memcpy(s_snap->pixmap, b.pixmap, sizeof(b.pixmap));
	s_snap->priority = b.priority;
	s_snap->gfx_bank = b.gfx_bank;
	rbx_video_frame_done();
}

// ---- frame ----
static void nm_frame(void)
{
	rbx_audio.frame_mhz = s_fps_mhz;
	const uint32_t rate = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank_capture();
			m68k_bus_hold_irq(6);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, s_fps_mhz, LINES));
		const int zc = rbx_line_cycles(&b.z80_frac, 4000000, s_fps_mhz, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 4000000, s_fps_mhz, LINES);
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

static void nm_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.priority = 7;   // (machine_reset: some games never set it)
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
	s_mix_n = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < N_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int nm_supported(const char *machine) { return machine_of(machine) >= 0; }

static void nm_exit(void)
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

static int nm_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct nmg5_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	const char *init = strchr(g->machine, ':');   // (init_prot_val_xx)
	s_prot_val = 0x10;
	if (init && strstr(init, "prot_val_")) {
		const char *v = strstr(init, "prot_val_") + 9;
		s_prot_val = (uint8_t)strtol(v, NULL, 16);
	}
	s_base = (s_m == N_GAROGUN || s_m == N_PCLUBYS) ? 0x480000 : 0x180000;
	s_zrom_end = (s_m == N_NMG5 || s_m == N_SEARCHP2) ? 0xe000 : 0xf800;
	s_fps_mhz = s_m == N_SEARCHP2 ? 55000 : 60000;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("soundcpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	uint32_t tsize = 0, ssize = 0;
	const uint8_t *tiles = rbx_region("tiles", &tsize), *spr = rbx_region("sprites", &ssize);
	if (!s_rom || !s_zrom || !s_oki_rom || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		uint32_t x8[8], y8[8], y8b[8], sx[16], sy[16];
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)i;
			y8[i] = (uint32_t)(i * 8);
			y8b[i] = (uint32_t)(i * 16);
			sx[i] = (uint32_t)(128 + i);
			sx[8 + i] = (uint32_t)i;
		}
		for (int i = 0; i < 16; i++)
			sy[i] = (uint32_t)(i * 8);
		int rc;
		if (s_m == N_PCLUBYS || s_m == N_SEARCHP2) {   // pclubys_layout_8x8x8 (RGN_FRAC(1,4))
			const uint32_t q = tsize / 4 * 8;
			const uint32_t tp[8] = { q + 8, q * 2, 8, 0, q * 3 + 8, q * 3, q * 2 + 8, q };
			const rbx_gfx_layout lt = { 8, 8, 8, tp, x8, y8b, 8 * 16 };
			rc = rbx_gfx_decode(&s_tiles, &lt, tiles, tsize / 4);
		} else {   // nmg5_layout_8x8x8 (RGN_FRAC(1,8))
			const uint32_t e = tsize / 8 * 8;
			const uint32_t tp[8] = { e * 7, e * 6, e * 5, e * 4, e * 3, e * 2, e, 0 };
			const rbx_gfx_layout lt = { 8, 8, 8, tp, x8, y8, 8 * 8 };
			rc = rbx_gfx_decode(&s_tiles, &lt, tiles, tsize / 8);
		}
		const uint32_t f = ssize / 5 * 8;   // layout_16x16x5
		const uint32_t sp[5] = { f * 2, f * 3, f, f * 4, 0 };
		const rbx_gfx_layout ls = { 16, 16, 5, sp, sx, sy, 32 * 8 };
		if (rc || rbx_gfx_decode(&s_sprites, &ls, spr, ssize / 5)) {
			rbx_fail("%s: out of memory", g->set);
			nm_exit();
			return -1;
		}
	}
	memset(&s_spr, 0, sizeof(s_spr));
	s_spr.gfx = &s_sprites;
	s_spr.bootleg = 1;
	s_spr.flipallx = 1;
	s_spr.y_offset = 8;
	s_spr.color_base = 0x200;
	s_spr.gran = 32;
	s_port_dsw = rbx_port_find("DSW");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_in = rbx_port_find("INPUTS");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = 4000000;
	yc.gain[0] = 256;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		nm_exit();
		return -1;
	}
	oki_init(&s_oki, 1000000, 1, s_oki_rom, s_oki_size, 256);
	s_oki.read = oki_read_bank;
	s_oki.user = NULL;
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_okib || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		nm_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	nm_reset();
	return 0;
}

static int nm_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "nmg5", &b, (uint32_t)offsetof(struct nmg5_state, state_end));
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
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int nm_save(void *ctx) { return nm_state(ctx, 0); }
static int nm_load(void *ctx) { return nm_state(ctx, 1); }

const rbx_driver rbx_drv_nmg5 = { "Yun Sung NMG5", nm_init, nm_exit, nm_reset, nm_frame, nm_save, nm_load,
                                  nm_supported, nm_render, NULL };
