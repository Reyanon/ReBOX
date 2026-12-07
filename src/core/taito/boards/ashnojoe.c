/*  Success Joe / Ashita no Joe (Taito / Wave), ported from MAME src/mame/taito/ashnojoe.cpp (BSD-3-Clause,
    copyright-holders: David Haywood, Pierpaolo Prazzoli). 68000 with six tilemaps (three 8x8, three 16x16, the lowest
    double buffered), a Z80 sound CPU with a YM2203 (its ports: the MSM5205 reset, the ROM bank) and an MSM5205 fed
    a byte every other sample (NMI). 2048 colors (xRGB_555 RAM).
    This file is part of ReBOX. GPL-2.0-or-later.

    The CPUs interleaved a scanline at a time; the tiles drawn straight from the packed 4bpp ROMs.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/msm5205.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

// MAME: 60 Hz, 512x512, visible x 112..399, y 24..231, vblank_time 0 (vblank at line 232)
#define FRAME_MHZ 60000
#define LINES 512
#define VIS_X0 112
#define VIS_Y0 24
#define VIS_W 288
#define VIS_H 208
#define CPU_CLOCK 8000000
#define SND_CLOCK 4000000
#define YM_CLOCK 4000000
#define MSM_CLOCK 384000
#define NPENS 2048
// the 68000 starts this many clocks after the reset: measured against MAME 0.289 (any of 25000..150000 puts the game's
// frames on MAME's; 0 runs a frame ahead: the boot code reaches its vblank wait one IRQ earlier than on MAME's 68000)
#define BOOT_WAIT 90000

// video RAM 0x40000-0x49fff: offsets of the tile RAMs (MAME m_tileram[0..6]) and the palette
#define T2 0x0000   // 0x40000 8x8 64x64 "high"
#define T3 0x2000   // 0x42000 8x8 64x64 "low"
#define T4 0x4000   // 0x44000 16x16 32x32 "midhigh"
#define T1 0x5000   // 0x45000 16x16 32x32 "midlow"
#define T5 0x6000   // 0x46000 16x16 32x32 "lowest" buffer 0
#define T6 0x7000   // 0x47000 "lowest" buffer 1
#define T0 0x8000   // 0x48000 8x8 64x32 "highest"
#define PAL 0x9000  // 0x49000

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static const uint8_t *s_gfx[5];
static uint32_t s_gfx_n[5];   // elements
static int s_port[3];
static z80 s_snd;
static msm5205_t s_msm;
static int s_ym_irq;

typedef struct {
	uint8_t vram[0xa000];
	uint8_t ram[0x4000];          // 0x4c000
	uint8_t zram[0x2000];
	uint16_t tilemap_reg, xscroll[5], yscroll[5];
	uint8_t latch, latch_pending, bank, adpcm_byte, vclk_toggle;
	int32_t boot_wait;
	uint64_t main_frac, snd_frac, ym_frac, msm_frac;
	uint8_t state_end;
} board_t;
static board_t *s_bp;   // (calloc at the init: ADR-040)
#define b (*s_bp)

typedef struct {
	uint8_t vram[0xa000];
	uint16_t tilemap_reg, xscroll[5], yscroll[5];
} snap_t;
static snap_t *s_snapp;
#define s_snap (*s_snapp)

static int32_t *s_mix;
static int s_mix_cap, s_mix_n;

// ---- the sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000) return s_zrom[a];
	if (a < 0x8000) return b.zram[a - 0x6000];
	return s_zrom[0x10000u + (uint32_t)b.bank * 0x8000u + (a - 0x8000u)];
}

static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x6000 && a < 0x8000)
		b.zram[a - 0x6000] = v;
}

static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x00: case 0x01: return rbx_ym_read(0, port & 1);
	case 0x04: b.latch_pending = 0; return b.latch;
	case 0x06: return b.latch_pending;
	}
	return 0;
}

static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port <= 1)
		rbx_ym_write(0, port & 1, v);
	else if (port == 2)
		b.adpcm_byte = v;
}

static void ym_irq(int state) { s_ym_irq = state; }
static void ym_port_a(uint8_t data)
{
	if (data == 0xff)   // (MAME: called at startup with 0xff)
		return;
	msm5205_reset_w(&s_msm, !(data & 1));
}
static void ym_port_b(uint8_t data) { b.bank = data & 0x0f; }

static void vclk_cb(void)
{
	if (b.vclk_toggle == 0)
		msm5205_data_w(&s_msm, b.adpcm_byte >> 4);
	else {
		msm5205_data_w(&s_msm, b.adpcm_byte & 0xf);
		z80_gen_nmi(&s_snd);
	}
	b.vclk_toggle ^= 1;
}

// ---- the main CPU's devices ----
static uint16_t r16(uint32_t a)
{
	a &= 0xffffff;
	switch (a) {
	case 0x4a000: return (uint16_t)rbx_port_read(s_port[0]);
	case 0x4a002: return (uint16_t)rbx_port_read(s_port[1]);
	case 0x4a004: return (uint16_t)rbx_port_read(s_port[2]);
	}
	return 0;   // (0x4a00a: fake_4a00a_r)
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = r16(a & ~1u);
	return (uint8_t)((a & 1) ? v : v >> 8);
}

static void w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a == 0x4a006)
		b.tilemap_reg = (uint16_t)((b.tilemap_reg & ~mask) | (v & mask));
	else if (a == 0x4a008) {
		if (mask & 0x00ff) {
			b.latch = (uint8_t)v;
			b.latch_pending = 1;
		}
	} else if (a >= 0x4a010 && a < 0x4a01a)
		b.xscroll[(a - 0x4a010) >> 1] = v;
	else if (a >= 0x4a020 && a < 0x4a02a)
		b.yscroll[(a - 0x4a020) >> 1] = v;
}

static void w16(uint32_t a, uint16_t v) { w16m(a, v, 0xffff); }
static void w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		w16m(a & ~1u, v, 0x00ff);
	else
		w16m(a, (uint16_t)(v << 8), 0xff00);
}

// ---- the drawing ----
typedef struct {
	int ram;            // offset in vram
	int words;          // words a tile (1: code | color << 12; 2: code, attr with the color in bits 8-12)
	int tsz, cols, rows;
	int gfx;            // s_gfx index
	uint16_t code_mask;
	int color_base;
	int opaque;
} layer_t;

// MAME draw order: tilemap 5, 3, 1, 4, 2, 0 (the scroll registers: 0 = tilemap 2, 1 = 4, 2 = 1, 3 = 3, 4 = 5)
static void draw_layer(const layer_t *l, int sx, int sy, int flip)
{
	const uint16_t *ram = (const uint16_t *)(s_snap.vram + l->ram);
	const uint8_t *gfx = s_gfx[l->gfx];
	const uint32_t n = s_gfx_n[l->gfx];
	const int tsz = l->tsz, shift = tsz == 16 ? 4 : 3;
	const int mw = l->cols * tsz, mh = l->rows * tsz;
	const int tbytes = tsz * tsz / 2, rbytes = tsz / 2;
	for (int r = 0; r < VIS_H; r++) {
		int y = VIS_Y0 + r;
		if (flip)
			y = 511 - y;
		const int my = (y + sy) & (mh - 1);
		const uint16_t *trow = ram + (my >> shift) * l->cols * l->words;
		const int ty = my & (tsz - 1);
		uint16_t *d = rbx_video.bitmap + r * rbx_video.pitch;
		// a tile's span at a time: the map x steps +1 a pixel (-1 flipped)
		int x = 0;
		while (x < VIS_W) {
			const int px = flip ? 511 - (VIS_X0 + x) : VIS_X0 + x;
			const int mx = (px + sx) & (mw - 1);
			const int tx0 = mx & (tsz - 1);
			int len = flip ? tx0 + 1 : tsz - tx0;
			if (len > VIS_W - x)
				len = VIS_W - x;
			const uint16_t *t = trow + (mx >> shift) * l->words;
			uint32_t code = t[0] & l->code_mask;
			const int color = l->words == 1 ? (t[0] >> 12) & 0x0f : (t[1] >> 8) & 0x1f;
			if (code >= n)
				code %= n;
			const uint8_t *src = gfx + code * (uint32_t)tbytes + (uint32_t)(ty * rbytes);
			const uint16_t base = (uint16_t)(((color + l->color_base) * 16) & (NPENS - 1));
			for (int i = 0; i < len; i++) {
				const int tx = flip ? tx0 - i : tx0 + i;
				const uint8_t byte = src[tx >> 1];
				const int pen = (tx & 1) ? (byte & 15) : (byte >> 4);
				if (pen != 15 || l->opaque)
					d[x + i] = (uint16_t)(base + pen);
			}
			x += len;
		}
	}
}

static void aj_render(void)
{
	const uint16_t *p = (const uint16_t *)(s_snap.vram + PAL);
	for (int i = 0; i < NPENS; i++) {   // xRGB_555
		const uint32_t w = p[i];
		const uint32_t r = (w >> 10) & 31, g = (w >> 5) & 31, bl = w & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	const int flip = s_snap.tilemap_reg & 1;
	const uint16_t *xs = s_snap.xscroll, *ys = s_snap.yscroll;
	const layer_t lowest = { (s_snap.tilemap_reg & 2) ? T6 : T5, 2, 16, 32, 32, 3, 0x1fff, 0x70, 1 };
	const layer_t low = { T3, 1, 8, 64, 64, 1, 0xfff, 0x60, 0 };
	const layer_t midlow = { T1, 2, 16, 32, 32, 4, 0x7fff, 0x40, 0 };
	const layer_t midhigh = { T4, 2, 16, 32, 32, 4, 0x7fff, 0x20, 0 };
	const layer_t high = { T2, 1, 8, 64, 64, 0, 0xfff, 0x10, 0 };
	const layer_t highest = { T0, 1, 8, 64, 32, 2, 0xfff, 0x00, 0 };
	draw_layer(&lowest, xs[4], ys[4], flip);
	draw_layer(&low, xs[3], ys[3], flip);
	draw_layer(&midlow, xs[2], ys[2], flip);
	draw_layer(&midhigh, xs[1], ys[1], flip);
	draw_layer(&high, xs[0], ys[0], flip);
	draw_layer(&highest, 0, 0, flip);
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap.vram, b.vram, sizeof(s_snap.vram));
	s_snap.tilemap_reg = b.tilemap_reg;
	memcpy(s_snap.xscroll, b.xscroll, sizeof(s_snap.xscroll));
	memcpy(s_snap.yscroll, b.yscroll, sizeof(s_snap.yscroll));
	rbx_video_frame_done();
}

// ---- init / frame ----
static void aj_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_snd);
	s_snd.read_byte = snd_read;
	s_snd.write_byte = snd_write;
	s_snd.port_in = z_in;
	s_snd.port_out = z_out;
	s_snd.int_data = 0xff;
	s_ym_irq = 0;
	rbx_ym_reset(0);
	msm5205_reset(&s_msm);
	msm5205_reset_w(&s_msm, 1);   // (MAME machine_reset)
	s_mix_n = 0;
	b.boot_wait = BOOT_WAIT;
}

static void aj_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	free(s_bp);
	s_bp = NULL;
	free(s_snapp);
	s_snapp = NULL;
	free(s_mix);
	s_mix = NULL;
}

static int aj_init(const rbx_game *g)
{
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	static const char *const gn[5] = { "gfx1", "gfx2", "gfx3", "gfx4", "gfx5" };
	for (int i = 0; i < 5; i++) {
		uint32_t sz = 0;
		s_gfx[i] = rbx_region(gn[i], &sz);
		s_gfx_n[i] = sz / (i < 3 ? 32 : 128);
		if (!s_gfx[i] || !s_gfx_n[i]) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
	}
	if (!s_rom || s_rom_size < 0xc0000 || !s_zrom || s_zrom_size < 0x90000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(board_t));
	s_snapp = calloc(1, sizeof(snap_t));
	if (!s_bp || !s_snapp) {
		rbx_fail("%s: out of memory", g->set);
		aj_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 26;   // (0.1)
	yc.irq = ym_irq;
	yc.port_a_write = ym_port_a;
	yc.port_b_write = ym_port_b;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: sound init failed", g->set);
		aj_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		aj_exit();
		return -1;
	}
	msm5205_init(&s_msm, MSM_CLOCK, MSM5205_S48_4B, vclk_cb);
	static const char *const names[3] = { "P1", "P2", "DSW" };
	for (int i = 0; i < 3; i++)
		s_port[i] = rbx_port_find(names[i]);
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x01ffff, s_rom, 0x20000, 1, 0);
	m68k_bus_map(0x040000, 0x049fff, b.vram, sizeof(b.vram), 1, 1);
	m68k_bus_map(0x04c000, 0x04ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x080000, 0x0bffff, s_rom + 0x80000, 0x40000, 1, 0);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	aj_reset();
	return 0;
}

static void aj_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 0)   // (the frame from vblank start to vblank start: MAME's time 0 is a vblank start)
			capture();
		const int c = rbx_line_cycles(&b.main_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		if (b.boot_wait > 0)
			b.boot_wait -= c;   // (the 68000 not started yet: BOOT_WAIT)
		else
			m68k_execute(c);
		z80_run(&s_snd, s_snd.cyc + (unsigned long)rbx_line_cycles(&b.snd_frac, SND_CLOCK, FRAME_MHZ, LINES), &s_ym_irq, 0);
		const uint32_t yc = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		const int n = rbx_ym_advance(0, yc, s_mix + s_mix_n, s_mix_cap - s_mix_n);   // (async: counted, not written)
		msm5205_advance(&s_msm, (uint32_t)rbx_line_cycles(&b.msm_frac, MSM_CLOCK, FRAME_MHZ, LINES));
		const int32_t lv = msm5205_output(&s_msm);   // (1.0)
		for (int i = 0; i < n; i++)
			s_mix[s_mix_n + i] += lv;
		s_mix_n += n;
	}
	m68k_bus_hold_irq(1);   // vblank: IRQ 1 (HOLD), the first one a frame after the start as in MAME
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static int aj_state(void *ctx, int load)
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
	int32_t yi = s_ym_irq;
	int rc = rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "ashnojoe", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	z80 c = s_snd;
	rc |= rbx_state_io(ctx, "ashnojoe_snd", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "ashnojoe_msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	rc |= rbx_state_io(ctx, "ashnojoe_ymirq", &yi, sizeof(yi));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		s_ym_irq = yi;
		c.read_byte = snd_read;
		c.write_byte = snd_write;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = NULL;
		c.op_rom = NULL;
		s_snd = c;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int aj_save(void *ctx) { return aj_state(ctx, 0); }
static int aj_load(void *ctx) { return aj_state(ctx, 1); }
static int aj_supported(const char *m) { return !strcmp(m, "ashnojoe"); }

const rbx_driver rbx_drv_ashnojoe = { "Ashita no Joe", aj_init, aj_exit, aj_reset, aj_frame, aj_save, aj_load,
                                      aj_supported, aj_render, NULL };
