/*  Big Striker bootleg (Jaleco's Big Striker on a bootleg board). Ported from MAME 0.289
    src/mame/jaleco/bigstrkb.cpp (BSD-3-Clause, copyright-holders: David Haywood).
    68000 at 12 MHz (IRQ 6 held at vblank), two OKI MSM6295 at 4 MHz (pin 7 high, 0.30 each; MAME has no YM2151 on
    it). Video: two 2048x1024 tilemaps of 16x16 4bpp tiles (the second pen 15 transparent, its tiles from 0x2000),
    16x16 sprites (pen 15 transparent), a 512x256 text layer of 8x8 tiles on top. Palette RAM RRRRGGGGBBBBRGBx.
    60 Hz, 256 lines, visible 0-255 x 16-239.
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
#define OKI_CLOCK 4000000
#define LINES 256
#define FRAME_MHZ 60000
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224

static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_gfg, s_gbg1, s_gbg2, s_gspr;
static int s_port[5];
static okim6295_t s_oki[2];
static int32_t s_mix[2048];

// (host-order 16-bit words, as m68k_bus maps them)
struct bs_state {
	uint8_t ram_d[0x10000], vram1[0x4000], vram2[0x4000], vram0[0x4000], ram_f[0x10000], ram_1f[0x10000];
	uint8_t ram_top[0x100000];
	uint16_t vidreg[2][4];
	uint64_t cpu_frac, oki_frac;
	uint8_t state_end;
};
static struct bs_state *s_bp;
#define b (*s_bp)

static struct {
	uint16_t vram0[0x2000], vram1[0x2000], vram2[0x2000], pal[0x400], spr[0x400];
	uint16_t vidreg[2][4];
} *s_snap;

// ---- 68000 ----
static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0x700000: return (uint16_t)(rbx_port_read(s_port[0]) & 0xff);
	case 0x700002: return (uint16_t)(rbx_port_read(s_port[1]) & 0xff);
	case 0x700004: return (uint16_t)(rbx_port_read(s_port[2]) & 0xff);
	case 0x70000a: return (uint16_t)(rbx_port_read(s_port[4]) & 0xff);
	case 0x70000c: return (uint16_t)(rbx_port_read(s_port[3]) & 0xff);
	case 0xe00000: return oki_read(&s_oki[0]);
	case 0xe00002: return oki_read(&s_oki[1]);
	}
	return 0;
}
static void io_w16(uint32_t a, uint16_t v, uint16_t mask)
{
	if (a >= 0x700020 && a < 0x700028) {
		uint16_t *r = &b.vidreg[0][(a - 0x700020) >> 1];
		*r = (uint16_t)((*r & ~mask) | (v & mask));
	} else if (a >= 0x700030 && a < 0x700038) {
		uint16_t *r = &b.vidreg[1][(a - 0x700030) >> 1];
		*r = (uint16_t)((*r & ~mask) | (v & mask));
	} else if (a == 0xe00000 && (mask & 0xff)) oki_write(&s_oki[0], (uint8_t)v);
	else if (a == 0xe00002 && (mask & 0xff)) oki_write(&s_oki[1], (uint8_t)v);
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
	m68k_bus_map(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
	m68k_bus_map(0x0d0000, 0x0dffff, b.ram_d, sizeof(b.ram_d), 1, 1);
	m68k_bus_map(0x0e0000, 0x0e3fff, b.vram1, sizeof(b.vram1), 1, 1);
	m68k_bus_map(0x0e8000, 0x0ebfff, b.vram2, sizeof(b.vram2), 1, 1);
	m68k_bus_map(0x0ec000, 0x0effff, b.vram0, sizeof(b.vram0), 1, 1);
	m68k_bus_map(0x0f0000, 0x0fffff, b.ram_f, sizeof(b.ram_f), 1, 1);   // (palette at f8000)
	m68k_bus_map(0x1f0000, 0x1fffff, b.ram_1f, sizeof(b.ram_1f), 1, 1);   // (sprites at 1f8000)
	m68k_bus_map(0xf00000, 0xffffff, b.ram_top, sizeof(b.ram_top), 1, 1);
}

// ---- video ----
static inline uint32_t bg_index(int lx, int ly)   // (bg_scan)
{
	const int col = lx >> 4, row = ly >> 4;
	return (uint32_t)(((col & 0xf) * 16) + (row & 0xf) + (col >> 4) * 0x100 + (row >> 4) * 0x800);
}

static void bg_layer(const uint16_t *vram, const rbx_gfx *g, int scx, int scy, uint16_t cbase, int opaque)
{
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int ly = (y + VIS_Y0 + scy) & 1023;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = (x + scx) & 2047;
			const uint16_t v = vram[bg_index(lx, ly)];
			const uint8_t p = g->pix[(uint32_t)(v & 0xfff) * 256 + (ly & 15) * 16 + (lx & 15)];
			if (opaque || p != 15)
				d[x] = (uint16_t)(cbase + (v >> 12) * 16 + p);
		}
	}
}

static void bs_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // (RRRRGGGGBBBBRGBx)
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = ((v >> 11) & 0x1e) | ((v >> 3) & 1), g = ((v >> 7) & 0x1e) | ((v >> 2) & 1),
		               bl = ((v >> 3) & 0x1e) | ((v >> 1) & 1);
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	bg_layer(s_snap->vram1, &s_gbg1, s_snap->vidreg[0][0] + (256 - 14), s_snap->vidreg[1][0], 0, 1);
	bg_layer(s_snap->vram2, &s_gbg2, s_snap->vidreg[0][1] + (256 - 14), s_snap->vidreg[1][1], 0x100, 0);
	for (int o = 0; o < 0x400; o += 8) {   // (draw_sprites)
		const uint16_t *s = &s_snap->spr[o];
		const int xpos = s[2] - 126, ypos = (0xffff - s[3]) - 16;
		const int flipx = s[1] & 0x100;
		const uint16_t cb = (uint16_t)(0x300 + (s[1] & 15) * 16);
		const uint8_t *src = s_gspr.pix + (uint32_t)(s[0] % s_gspr.count) * 256;
		for (int j = 0; j < 16; j++) {
			const int yy = ypos + j - VIS_Y0;
			if (yy < 0 || yy >= VIS_H) continue;
			uint16_t *d = rbx_video.bitmap + yy * rbx_video.pitch;
			const uint8_t *r = src + j * 16;
			for (int i = 0; i < 16; i++) {
				const int xx = xpos + i;
				if (xx < 0 || xx >= VIS_W) continue;
				const uint8_t p = r[flipx ? 15 - i : i];
				if (p != 15)
					d[xx] = (uint16_t)(cb + p);
			}
		}
	}
	for (int y = 0; y < VIS_H; y++) {   // (the text layer: 64 x 32 by columns, pen 15 transparent)
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int ly = y + VIS_Y0;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t v = s_snap->vram0[(x >> 3) * 32 + (ly >> 3)];
			const uint8_t p = s_gfg.pix[(uint32_t)(v & 0xfff) * 64 + (ly & 7) * 8 + (x & 7)];
			if (p != 15)
				d[x] = (uint16_t)(0x200 + (v >> 12) * 16 + p);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram0, b.vram0, sizeof(s_snap->vram0));
	memcpy(s_snap->vram1, b.vram1, sizeof(s_snap->vram1));
	memcpy(s_snap->vram2, b.vram2, sizeof(s_snap->vram2));
	memcpy(s_snap->pal, b.ram_f + 0x8000, sizeof(s_snap->pal));
	memcpy(s_snap->spr, b.ram_1f + 0x8000, sizeof(s_snap->spr));
	memcpy(s_snap->vidreg, b.vidreg, sizeof(b.vidreg));
	rbx_video_frame_done();
}

// ---- frame ----
static void bs_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// (MAME's time 0 is the start of a vblank, and with no vblank time the screen is drawn there: the picture a frame
	// shows is the one the previous frame left, and the interrupt comes at the end of the frame)
	vblank_capture();
	for (int line = 0; line < LINES; line++)
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
	m68k_bus_hold_irq(6);
	const int n = rbx_line_cycles(&b.oki_frac, s_oki[0].rate, FRAME_MHZ, 1);
	for (int i = 0; i < n && i < 2048; i++)
		rbx_audio_put(oki_sample(&s_oki[0]) + oki_sample(&s_oki[1]));
}

static void bs_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct bs_state, state_end));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	for (int i = 0; i < 2; i++)
		oki_reset(&s_oki[i]);
}

static int bs_supported(const char *machine) { return !strcmp(machine, "bigstrkb"); }

static void bs_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg1);
	rbx_gfx_free(&s_gbg2);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int bs_init(const rbx_game *g)
{
	free(s_bp);
	s_bp = (struct bs_state *)calloc(1, sizeof(*s_bp));
	if (!s_bp) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t s1, s2, s3, so1, so2;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *fg = rbx_region("fgtiles", &s1), *bg = rbx_region("bgtiles", &s2), *spr = rbx_region("sprites", &s3);
	const uint8_t *oki1 = rbx_region("oki1", &so1), *oki2 = rbx_region("oki2", &so2);
	if (!s_rom || !fg || s1 != 0x40000 || !bg || s2 != 0x200000 || !spr || s3 != 0x80000 || !oki1 || !oki2) {
		rbx_fail("%s: ROM regions missing", g->set);
		bs_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{	// bigstrkb_charlayout, bigstrkb_char16layout (planes a quarter of the region apart)
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		uint32_t x16[16], y16[16];
		for (int i = 0; i < 16; i++) {
			x16[i] = (uint32_t)i;
			y16[i] = (uint32_t)i * 16;
		}
		const uint32_t qf = s1 / 4 * 8, qb = s2 / 4 * 8, qs = s3 / 4 * 8;
		const uint32_t pf[4] = { 0, qf, 2 * qf, 3 * qf }, pb[4] = { 0, qb, 2 * qb, 3 * qb }, ps[4] = { 0, qs, 2 * qs, 3 * qs };
		const rbx_gfx_layout lf = { 8, 8, 4, pf, x8, y8, 64 }, lb = { 16, 16, 4, pb, x16, y16, 256 },
		                     ls = { 16, 16, 4, ps, x16, y16, 256 };
		// (the background tiles the two layers reach: 0-0xfff and 0x2000-0x2fff)
		if (rbx_gfx_decode(&s_gfg, &lf, fg, s1 / 4) || rbx_gfx_decode(&s_gbg1, &lb, bg, 0x1000 * 32) ||
		    rbx_gfx_decode(&s_gbg2, &lb, bg + 0x2000 * 32, 0x1000 * 32) || rbx_gfx_decode(&s_gspr, &ls, spr, s3 / 4)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			bs_exit();
			return -1;
		}
	}
	oki_init(&s_oki[0], OKI_CLOCK, 1, oki1, so1, 77);   // (0.30)
	oki_init(&s_oki[1], OKI_CLOCK, 1, oki2, so2, 77);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(s_oki[0].rate) || rbx_video_setup(VIS_W, VIS_H, 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		bs_exit();
		return -1;
	}
	static const char *const names[5] = { "DSW0", "DSW1", "SYSTEM", "P1", "P2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	bs_reset();
	return 0;
}

static int bs_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "bigstrkb", &b, (uint32_t)offsetof(struct bs_state, state_end));
	rc |= rbx_state_io(ctx, "oki1", &s_oki[0], (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_state_io(ctx, "oki2", &s_oki[1], (uint32_t)offsetof(okim6295_t, rom));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int bs_save(void *ctx) { return bs_state(ctx, 0); }
static int bs_load(void *ctx) { return bs_state(ctx, 1); }

const rbx_driver rbx_drv_bigstrkb = { "Jaleco Big Striker bootleg", bs_init, bs_exit, bs_reset, bs_frame, bs_save, bs_load,
                                      bs_supported, bs_render, NULL };
