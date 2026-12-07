/*  Dooyong Gun Dealer hardware: Gun Dealer, Yam! Yam!? / Wise Guy. Ported from MAME 0.289
    src/mame/dooyong/gundealr.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    One Z80 at 6 MHz (IM 0 vectors from the scanline timer: RST 08h at lines 0 and 120, RST 10h at line 240), a YM2203
    at 1.5 MHz on its I/O ports, a 32x32 background of 8x8 tiles (opaque) under a 64x32 scrolled foreground of 16x16
    tiles (pen 15 clear), 512 colours of palette RAM (RRRRGGGGBBBBRGBx, big-endian). ROM banked 0x4000 at 8000.
    Yam! Yam!?'s MCU as MAME's simulation (mcu_sim: a 100 kHz timer rewriting e001, e004-e006 and the code at
    e010-e027, every 60 CPU cycles): caught up before a CPU access of e000-e02f, the only place its results are seen
    (one run when any tick has passed since the last access: nothing else writes there in between).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 6000000
#define YM_HZ 1500000
#define FPS_MHZ 60000
#define VTOTAL 256
#define VBSTART 240
#define VBEND 16
#define VIS_H (VBSTART - VBEND)

enum { M_GUNDEALR, M_GUNDEALRBL, M_YAMYAM };

static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_bgt, s_fgt;
static z80 s_cpu;
static int s_machine;
static int s_port[5];   // DSW0 DSW1 IN0 IN1 IN2
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static const uint8_t *s_rmap[256];

static struct gd_state {
	uint8_t pal[0x400], bg[0x800], fg[0x1000], ram[0x2000];
	uint8_t scroll[4], bank, flip;
	int irq;
	uint64_t frac_c, frac_y;
	int64_t clk;
	uint32_t mcu_next;   // (the CPU cycle of the MCU simulation's next 100 kHz tick)
	uint8_t state_end;
} t;

static struct { uint8_t pal[0x400], bg[0x800], fg[0x1000], scroll[4], flip; } *s_snap;

static void set_bank(void)
{
	for (int p = 0; p < 0x40; p++) {
		const uint32_t a = ((uint32_t)t.bank * 0x4000 + (uint32_t)p * 256) % s_rom_size;
		s_rmap[0x80 + p] = s_rom + a;
	}
}

// (yamyam_mcu_state::mcu_sim)
static void mcu_sim(void)
{
	static const uint8_t cmd03[8] = { 0x3a, 0x00, 0xc0, 0x47, 0x3a, 0x01, 0xc0, 0xc9 };
	static const uint8_t cmd05_1[5] = { 0xcd, 0x20, 0xe0, 0x7e, 0xc9 };
	static const uint8_t cmd05_2[8] = { 0xc5, 0x01, 0x00, 0x00, 0x4f, 0x09, 0xc1, 0xc9 };
	uint8_t *r = t.ram;
	switch (r[0]) {
	case 0x03: r[1] = 0x03; memcpy(r + 0x10, cmd03, 8); break;
	case 0x04: r[1] = 0x04; break;
	case 0x05: r[1] = 0x05; memcpy(r + 0x20, cmd05_2, 8); memcpy(r + 0x10, cmd05_1, 5); break;
	case 0x0a: r[1] = 0x08; break;
	case 0x0d: r[1] = 0x07; break;
	default: break;
	}
	r[4] = (uint8_t)rbx_port_read(s_port[4]);
	r[5] = (uint8_t)rbx_port_read(s_port[3]);
	r[6] = (uint8_t)rbx_port_read(s_port[2]);
}

// the timer's ticks since the last access of e000-e02f: one run (the result is the same for several, nothing else
// writing there in between)
static void mcu_catch_up(void)
{
	const uint32_t now = (uint32_t)s_cpu.cyc;
	if ((int32_t)(now - t.mcu_next) < 0)
		return;
	mcu_sim();
	t.mcu_next = now - (now - t.mcu_next) % 60u + 60u;
}

static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return s_rmap[a >> 8][a & 0xff];
	if (a >= 0xe000) {
		if (s_machine == M_YAMYAM && a < 0xe030) mcu_catch_up();
		return t.ram[a & 0x1fff];
	}
	if (a >= 0xd000) return t.fg[a & 0xfff];
	if (a >= 0xc800) return t.bg[a & 0x7ff];
	if (a >= 0xc400) return t.pal[a & 0x3ff];
	switch (a) {
	case 0xc000: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xc001: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xc004: return (uint8_t)rbx_port_read(s_port[2]);
	case 0xc005: return (uint8_t)rbx_port_read(s_port[3]);
	case 0xc006: return (uint8_t)rbx_port_read(s_port[4]);
	default: return 0xff;
	}
}

static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a >= 0xe000) {
		if (s_machine == M_YAMYAM && a < 0xe030) mcu_catch_up();
		t.ram[a & 0x1fff] = v;
		return;
	}
	if (a >= 0xd000) { t.fg[a & 0xfff] = v; return; }
	if (a >= 0xc800) { t.bg[a & 0x7ff] = v; return; }
	if (a >= 0xc400) { t.pal[a & 0x3ff] = v; return; }
	if (a == 0xc016) {
		t.bank = v & 7;
		set_bank();
	} else if (a == 0xc014) {
		t.flip = (uint8_t)((v >> (s_machine == M_GUNDEALR ? 0 : 7)) & 1);
	} else if (s_machine == M_GUNDEALR ? (a >= 0xc020 && a <= 0xc023) : (a >= 0xc010 && a <= 0xc013)) {
		// (fg_scroll_w<1>: hi-lo pairs on Gun Dealer; <0>: lo-hi)
		t.scroll[(a & 3) ^ (s_machine == M_GUNDEALR ? 1 : 0)] = v;
	}
}

static uint8_t io_in(z80 *z, uint8_t p) { (void)z; return p == 1 ? rbx_ym_read(0, 1) : 0xff; }
static void io_out(z80 *z, uint8_t p, uint8_t v) { (void)z; if (p <= 1) rbx_ym_write(0, p, v); }

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)   // (RRRRGGGGBBBBRGBx, big-endian)
{
	const unsigned w = (unsigned)pal[i * 2] << 8 | pal[i * 2 + 1];
	const unsigned r = ((w >> 11) & 0x1e) | ((w >> 3) & 1), g = ((w >> 7) & 0x1e) | ((w >> 2) & 1),
	               b = ((w >> 3) & 0x1e) | ((w >> 1) & 1);
	return (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
}

static void gd_render(void)
{
	for (int i = 0; i < 512; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fl = s_snap->flip;
	const int sx = s_snap->scroll[0] | (s_snap->scroll[1] & 3) << 8, sy = s_snap->scroll[2] | (s_snap->scroll[3] & 3) << 8;
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = fl ? 255 - y : y;
		uint16_t *d = bm + (y - VBEND) * pitch;
		const int fy = (ly + sy) & 511;
		for (int x = 0; x < 256; x++) {
			const int lx = fl ? 255 - x : x;
			// the foreground (pagescan: (row & 0x0f) + (col << 4) + ((row & 0x10) << 6), 16x16 tiles, pen 15 clear)
			const int fx = (lx + sx) & 1023, col = fx >> 4, row = fy >> 4;
			const int fi = (row & 0x0f) + (col << 4) + ((row & 0x10) << 6);
			const uint8_t fa = s_snap->fg[fi * 2 + 1];
			const uint32_t fc = s_snap->fg[fi * 2] + ((fa & 3u) << 8);
			const uint8_t fp = s_fgt.pix[(size_t)(fc % s_fgt.count) * 256 + (fy & 15) * 16 + (fx & 15)];
			if (fp != 15) {
				d[x] = (uint16_t)(256 + (fa >> 4) * 16 + fp);
				continue;
			}
			// the background (TILEMAP_SCAN_COLS)
			const int bi = (lx >> 3) * 32 + (ly >> 3);
			const uint8_t ba = s_snap->bg[bi * 2 + 1];
			const uint32_t bc = s_snap->bg[bi * 2] + ((ba & 7u) << 8);
			d[x] = (uint16_t)((ba >> 4) * 16 + s_bgt.pix[(size_t)(bc % s_bgt.count) * 64 + (ly & 7) * 8 + (lx & 7)]);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	memcpy(s_snap->bg, t.bg, sizeof(t.bg));
	memcpy(s_snap->fg, t.fg, sizeof(t.fg));
	memcpy(s_snap->scroll, t.scroll, sizeof(t.scroll));
	s_snap->flip = t.flip;
	rbx_video_frame_done();
}

// ---- frame (from scanline 0, as MAME's screen; the picture at line 240) ----
static void gd_frame(void)
{
	static int32_t tmp[64];
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < VTOTAL; line++) {
		if (line == VBSTART) {
			vblank_capture();
			s_cpu.int_data = 0xd7;   // (RST 10h)
			t.irq = 1;
		} else if (line == 0 || line == 120) {
			s_cpu.int_data = 0xcf;   // (RST 08h)
			t.irq = 1;
		}
		t.clk += rbx_line_cycles(&t.frac_c, CPU_HZ, FPS_MHZ, VTOTAL);
		z80_run(&s_cpu, (unsigned long)t.clk, &t.irq, 1);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t.frac_y, YM_HZ, FPS_MHZ, VTOTAL);
		if (s_mix_n + 64 <= s_mix_cap)
			s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		else
			rbx_ym_advance(0, clocks, tmp, 64);
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_setup(void)
{
	z80_init(&s_cpu);
	s_cpu.read_byte = rd;
	s_cpu.write_byte = wr;
	s_cpu.port_in = io_in;
	s_cpu.port_out = io_out;
	s_cpu.userdata = NULL;
	s_cpu.read_map = NULL;
	s_cpu.int_data = 0xff;
}

static void gd_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	t.mcu_next = 60;
	set_bank();
	cpu_setup();
	rbx_ym_reset(0);
	s_mix_n = 0;
}

static int find_machine(const char *m)
{
	if (!strcmp(m, "gundealr")) return M_GUNDEALR;
	if (!strcmp(m, "gundealrbl")) return M_GUNDEALRBL;
	if (!strcmp(m, "yamyam")) return M_YAMYAM;
	return -1;
}
static int gd_supported(const char *m) { return find_machine(m) >= 0; }

static void gd_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_bgt);
	rbx_gfx_free(&s_fgt);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
}

static int gd_init(const rbx_game *g)
{
	uint32_t bs = 0, fs = 0;
	s_machine = find_machine(g->machine);
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *bg = rbx_region("bgtiles", &bs), *fg = rbx_region("fgtiles", &fs);
	if (s_machine < 0 || !s_rom || s_rom_size < 0x10000 || !bg || !fg) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// (gfx_8x8x4_packed_msb, gfx_8x8x4_col_2x2_group_packed_msb)
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xb[8], yb[8], xf[16], yf[16];
	for (int i = 0; i < 8; i++) {
		xb[i] = (uint32_t)i * 4; yb[i] = (uint32_t)i * 32;
		xf[i] = (uint32_t)i * 4; xf[i + 8] = 4 * 8 * 16 + (uint32_t)i * 4;
	}
	for (int i = 0; i < 16; i++)
		yf[i] = (uint32_t)i * 32;
	const rbx_gfx_layout lb = { 8, 8, 4, planes, xb, yb, 256 }, lf = { 16, 16, 4, planes, xf, yf, 1024 };
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_gfx_decode(&s_bgt, &lb, bg, bs) || rbx_gfx_decode(&s_fgt, &lf, fg, fs)) {
		rbx_fail("%s: out of memory", g->set);
		gd_exit();
		return -1;
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_HZ;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 64;   // (0.25)
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		gd_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(256, VIS_H, 512)) {
		rbx_fail("%s: out of memory", g->set);
		gd_exit();
		return -1;
	}
	for (int p = 0; p < 0x80; p++)
		s_rmap[p] = s_rom + p * 256;
	static const char *const tags[5] = { "DSW0", "DSW1", "IN0", "IN1", "IN2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	gd_reset();
	return 0;
}

static int gd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "gd", &t, (uint32_t)offsetof(struct gd_state, state_end));
	z80 z = s_cpu;
	rc |= rbx_state_io(ctx, "gd_cpu", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = rd; z.write_byte = wr; z.port_in = io_in; z.port_out = io_out;
		z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
		s_cpu = z;
		set_bank();
	}
	rc |= rbx_ym_state(0, ctx, load);
	return rc ? -1 : 0;
}
static int gd_save(void *ctx) { return gd_state(ctx, 0); }
static int gd_load(void *ctx) { return gd_state(ctx, 1); }

const rbx_driver rbx_drv_gundealr = { "Gun Dealer", gd_init, gd_exit, gd_reset, gd_frame, gd_save, gd_load,
                                      gd_supported, gd_render, NULL };
