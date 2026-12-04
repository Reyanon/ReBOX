/*  Universal's Mr. Do! hardware (Mr. Do!, its Taito sets and bootlegs, Yankee DO!, Mr. Lo!).
    Ported from MAME 0.289 src/mame/universal/mrdo.cpp, mrdo_v.cpp, mrdo.h (BSD-3-Clause, copyright-holders:
    Nicola Salmoria).
    One Z80 at 4.1 MHz (the bootleg 4 MHz), IRQ at VBLANK (HOLD), two SN76489s. Two 32 x 32 tilemaps of 8x8 2 bpp
    tiles (the back one scrolls), 64 16x16 2 bpp sprites, a 256-colour palette from two PROMs.
    The U001 PAL read at 0x9803: the Taito sets (mrdot_state) with the PAL16R6 equations MAME takes from the dump, the
    Universal sets with MAME's hack (the ROM byte at HL), Mr. Lo! without it (0).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PIX_HZ 4900000u                   // 19.6 MHz / 4
#define HTOTAL 312
#define LINES 262
#define VIS_X0 8
#define VIS_Y0 32
#define VIS_W 240
#define VIS_H 192
#define FPS_MHZ 59943                     // 4.9 MHz / (312 x 262)
#define SN_DIV 42

enum { P_HACK, P_TAITO, P_NONE };
static int s_prot;
static uint32_t s_line_q;                 // CPU cycles a line, 16.16
static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_fgc, s_bgc, s_spr;
static uint32_t s_pens[0x140];
static int s_port[4];
static sn76496_t s_sn[2];
static z80 s_cpu;
static int32_t s_mix[2048];

static struct mrdo_state {
	uint8_t ram[0x1000], bg[0x800], fg[0x800], spr[0x100];
	uint8_t flip, scrollx, scrolly, pal;
	int irq;
	uint64_t tq;                          // the CPU's target time, cycles 16.16
	uint8_t state_end;
} b;

static struct {
	uint8_t bg[0x800], fg[0x800], spr[0x100], flip, scrollx, scrolly;
} *s_snap;

// ---- the U001 PAL (mrdot_state::protection_w) ----
static void protection_w(uint8_t data)
{
	if (s_prot != P_TAITO)
		return;
	const int i9 = data & 1, i8 = (data >> 1) & 1, i6 = (data >> 3) & 1, i5 = (data >> 4) & 1;
	const int i4 = (data >> 5) & 1, i3 = (data >> 6) & 1, i2 = (data >> 7) & 1;
	const int t1 = i2 & !i3 & i4 & !i5 & !i6 & !i8 & i9;
	const int t2 = !i2 & !i3 & i4 & i5 & !i6 & i8 & !i9;
	const int t3 = i2 & i3 & !i4 & !i5 & i6 & !i8 & i9;
	const int t4 = !i2 & i3 & i4 & !i5 & i6 & i8 & i9;
	const int r = t1 << 1 | (t1 | t2) << 2 | (t1 | t3) << 3 | t1 << 4 | (t1 | t3) << 5 | (t3 | t4) << 6;
	b.pal = (uint8_t)~r;
}

static uint8_t protection_r(void)
{
	if (s_prot == P_TAITO)
		return b.pal;
	if (s_prot == P_NONE)
		return 0;
	return s_rom[((unsigned)s_cpu.h << 8 | s_cpu.l) % s_rom_size];   // (MAME's hack: the ROM at HL)
}

// ---- the CPU ----
static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_rom[a];
	if (a < 0x8800) return b.bg[a - 0x8000];
	if (a < 0x9000) return b.fg[a - 0x8800];
	if (a == 0x9803) return protection_r();
	if (a >= 0xa000 && a <= 0xa003) return s_port[a - 0xa000] >= 0 ? (uint8_t)rbx_port_read(s_port[a - 0xa000]) : 0xff;
	if (a >= 0xe000 && a < 0xf000) return b.ram[a - 0xe000];
	return 0;
}

static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0x8800) { b.bg[a - 0x8000] = v; return; }
	if (a < 0x9000) { b.fg[a - 0x8800] = v; protection_w(v); return; }
	if (a < 0x9100) { b.spr[a - 0x9000] = v; return; }
	if (a == 0x9800) { b.flip = v & 1; return; }   // (bits 1-3: playfield priority, not used)
	if (a == 0x9801 || a == 0x9802) { sn76496_write(&s_sn[a - 0x9801], v); return; }
	if (a >= 0xe000 && a < 0xf000) { b.ram[a - 0xe000] = v; return; }
	if (a >= 0xf000 && a < 0xf800) { b.scrollx = v; return; }
	if (a >= 0xf800) { b.scrolly = b.flip ? (uint8_t)(256 - v) : v; return; }   // (not affected by flipscreen)
}

static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- video ----
// a tilemap: pen 0 transparent unless the tile has attr bit 6 (TILE_FORCE_LAYER0). The flipped tilemap turns around
// the visible area's centre (x0 + x1 + 1 = 256), with the same scroll values
static void draw_layer(uint16_t *bm, int pitch, const uint8_t *ram, const rbx_gfx *g, int sx, int sy, int flip)
{
	for (int y = 0; y < VIS_H; y++) {
		const int oy = ((flip ? 255 - (y + VIS_Y0) : y + VIS_Y0) + sy) & 255;
		const int row = (oy >> 3) * 32, py = (oy & 7) * 8;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int ox = ((flip ? 255 - (x + VIS_X0) : x + VIS_X0) + sx) & 255;
			const int i = row + (ox >> 3);
			const uint8_t attr = ram[i];
			const uint32_t code = ram[i + 0x400] + ((attr & 0x80u) << 1);
			const uint8_t p = g->pix[rbx_wrap(code, g->count) * 64 + py + (ox & 7)];
			if (p || (attr & 0x40))
				d[x] = (uint16_t)((attr & 0x3f) * 4 + p);
		}
	}
}

static void mrdo_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		memset(bm + y * pitch, 0, VIS_W * sizeof(uint16_t));
	draw_layer(bm, pitch, s_snap->bg, &s_bgc, s_snap->scrollx, s_snap->scrolly, s_snap->flip);
	draw_layer(bm, pitch, s_snap->fg, &s_fgc, 0, 0, s_snap->flip);
	const uint8_t *spr = s_snap->spr;
	for (int offs = 0x100 - 4; offs >= 0; offs -= 4) {   // (not flipped with the screen)
		if (!spr[offs + 1])
			continue;
		const uint8_t *t = s_spr.pix + rbx_wrap(spr[offs], s_spr.count) * 256;
		const int color = 0x100 + (spr[offs + 2] & 0x0f) * 4;
		const int fx = (spr[offs + 2] & 0x10) != 0, fy = (spr[offs + 2] & 0x20) != 0;
		const int sx = spr[offs + 3] - VIS_X0, sy = 256 - spr[offs + 1] - VIS_Y0;
		for (int yy = 0; yy < 16; yy++) {
			const int y = sy + yy;
			if (y < 0 || y >= VIS_H)
				continue;
			const uint8_t *row = t + (fy ? 15 - yy : yy) * 16;
			uint16_t *d = bm + y * pitch;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx;
				const uint8_t p = row[fx ? 15 - xx : xx];
				if (p && x >= 0 && x < VIS_W)
					d[x] = (uint16_t)(color + p);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bg, b.bg, sizeof(b.bg));
	memcpy(s_snap->fg, b.fg, sizeof(b.fg));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	s_snap->flip = b.flip;
	s_snap->scrollx = b.scrollx;
	s_snap->scrolly = b.scrolly;
	rbx_video_frame_done();
}

// ---- frame ----
static void mrdo_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	// (a frame from VBLANK start to VBLANK start: MAME's screen starts at time 0 in VBLANK, its first VBLANK
	// interrupt a frame later)
	for (int line = 0; line < LINES; line++) {
		const unsigned long start = s_cpu.cyc;
		b.tq += s_line_q;
		z80_run(&s_cpu, (unsigned long)(b.tq >> 16), &b.irq, 1);
		const uint32_t n_cyc = (uint32_t)(s_cpu.cyc - start);
		int n = 0;
		for (int i = 0; i < 2; i++)
			n = sn76496_render(&s_sn[i], n_cyc, s_mix, 2048);
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	}
	vblank_capture();
	b.irq = 1;   // (irq0_line_hold)
}

static void cpu_setup(z80 *z)
{
	z->read_byte = cpu_r;
	z->write_byte = cpu_w;
	z->port_in = no_in;
	z->port_out = no_out;
	z->userdata = NULL;
}

static void mrdo_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.pal = 0xff;   // (the PAL's outputs are high at power-up)
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	s_cpu.int_data = 0xff;
	for (int i = 0; i < 2; i++)
		sn76496_reset(&s_sn[i]);
}

static int mrdo_supported(const char *machine)
{
	return !strcmp(machine, "mrdo") || !strcmp(machine, "mrdobl");
}

static void mrdo_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_fgc);
	rbx_gfx_free(&s_bgc);
	rbx_gfx_free(&s_spr);
	free(s_snap);
	s_snap = NULL;
}

static void palette_init(const uint8_t *prom)
{
	// (mrdo_state::palette_init: 150 / 120 / 100 / 75 ohm through diodes, 220 ohm pull-down)
	float pot[16];
	int weight[16];
	for (int i = 15; i >= 0; i--) {
		float par = 0;
		if (i & 1) par += 1.0f / 150.0f;
		if (i & 2) par += 1.0f / 120.0f;
		if (i & 4) par += 1.0f / 100.0f;
		if (i & 8) par += 1.0f / 75.0f;
		if (par) {
			par = 1 / par;
			pot[i] = 220 / (220 + par) - 0.7f;
		} else
			pot[i] = 0;
		weight[i] = (int)(0xff * pot[i] / pot[15]);
		if (weight[i] < 0)
			weight[i] = 0;
	}
	uint32_t rgb[256];
	for (int i = 0; i < 256; i++) {
		const int a1 = ((i >> 3) & 0x1c) + (i & 3) + 0x20, a2 = (i & 0x1c) + (i & 3);
		const int r = weight[(prom[a1] & 3) + ((prom[a2] & 3) << 2)];
		const int g = weight[((prom[a1] >> 2) & 3) + (((prom[a2] >> 2) & 3) << 2)];
		const int bb = weight[((prom[a1] >> 4) & 3) + (((prom[a2] >> 4) & 3) << 2)];
		rgb[i] = (uint32_t)(r << 16 | g << 8 | bb);
	}
	for (int i = 0; i < 256; i++)
		s_pens[i] = rgb[i];
	for (int i = 0; i < 0x40; i++) {
		uint8_t c = prom[0x40 + (i & 0x1f)];
		c = (i & 0x20) ? c >> 4 : c & 0x0f;
		s_pens[0x100 + i] = rgb[c + ((c & 0x0c) << 3)];
	}
}

static int mrdo_init(const rbx_game *g)
{
	s_prot = !strcmp(g->set, "mrlo") ? P_NONE
	       : (!strcmp(g->set, "mrdot") || !strcmp(g->set, "mrdofix") || !strcmp(g->set, "mrdu") ||
	          !strcmp(g->set, "mrdofabr")) ? P_TAITO : P_HACK;
	const uint32_t cpu_hz = !strcmp(g->machine, "mrdobl") ? 4000000u : 4100000u;
	s_line_q = (uint32_t)(((uint64_t)cpu_hz * HTOTAL << 16) / PIX_HZ);
	uint32_t g1s = 0, g2s = 0, g3s = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *g2 = rbx_region("gfx2", &g2s), *g3 = rbx_region("gfx3", &g3s);
	const uint8_t *prom = rbx_region("proms", &ps);
	if (!s_rom || s_rom_size < 0x8000 || !g1 || g1s < 0x2000 || !g2 || g2s < 0x2000 || !g3 || !prom || ps < 0x60) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	palette_init(prom);
	{
		// charlayout: RGN_FRAC(1,2) planes (decoded from the first half, the second plane 0x1000 bytes on);
		// spritelayout: 2 bpp packed in nibble pairs
		static const uint32_t cp[2] = { 0, 0x1000 * 8 };
		static const uint32_t cx[8] = { 7, 6, 5, 4, 3, 2, 1, 0 }, cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sp[2] = { 4, 0 };
		static const uint32_t sx[16] = { 3, 2, 1, 0, 11, 10, 9, 8, 19, 18, 17, 16, 27, 26, 25, 24 };
		static const uint32_t sy[16] = { 0, 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 352, 384, 416, 448, 480 };
		const rbx_gfx_layout lc = { 8, 8, 2, cp, cx, cy, 64 }, ls = { 16, 16, 2, sp, sx, sy, 512 };
		if (rbx_gfx_decode(&s_fgc, &lc, g1, 0x1000) || rbx_gfx_decode(&s_bgc, &lc, g2, 0x1000) ||
		    rbx_gfx_decode(&s_spr, &ls, g3, g3s)) {
			rbx_fail("%s: out of memory", g->set);
			mrdo_exit();
			return -1;
		}
	}
	static const char *const ports[4] = { "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(ports[i]);
	for (int i = 0; i < 2; i++)   // (0.50 each)
		sn76496_init(&s_sn[i], cpu_hz, SN76489_CONFIG, 128, SN_DIV, 0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(sn76496_rate(&s_sn[0])) || rbx_video_setup(VIS_W, VIS_H, 0x140)) {
		rbx_fail("%s: out of memory", g->set);
		mrdo_exit();
		return -1;
	}
	mrdo_reset();
	return 0;
}

static int mrdo_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "mrdo", &b, (uint32_t)offsetof(struct mrdo_state, state_end));
	for (int i = 0; i < 2; i++) {
		static const char *const n[2] = { "sn0", "sn1" };
		rc |= rbx_state_io(ctx, n[i], &s_sn[i], sn76496_state_size());
	}
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
	}
	return rc ? -1 : 0;
}

static int mrdo_save(void *ctx) { return mrdo_state_io(ctx, 0); }
static int mrdo_load(void *ctx) { return mrdo_state_io(ctx, 1); }

const rbx_driver rbx_drv_mrdo = { "Universal Mr. Do!", mrdo_init, mrdo_exit, mrdo_reset, mrdo_frame, mrdo_save, mrdo_load,
                                  mrdo_supported, mrdo_render, NULL };
