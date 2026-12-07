/*  NMK / Face quiz hardware: Quiz Gakuen Paradise, Quiz DNA no Hanran, Quiz Gekiretsu Scramble. Ported from MAME 0.289
    src/mame/nmk/quizdna.cpp (BSD-3-Clause, copyright-holders: Uki).
    A Z80 at 8 MHz (IRQ held at vblank), ROM banked 0x4000 at 8000-bfff over the foreground / background RAM (a MAME
    view: bank 0 = the RAMs, otherwise the ROM is read there; writes always reach the RAMs), a YM2203 at 4 MHz (ports A / B the
    DIP switches) and an OKI M6295 at 2.0625 MHz (pin 7 high). Video: a 64x32 background of 8x8 4bpp tiles, 64 sprites
    of 16x16 4bpp (columns of up to 4), then a 32x32 foreground of 16x8 1bpp tiles whose rows come through a PROM
    (fgctrl), pen 0 clear. The layers are placed with MAME's tilemap displacements (scrolldx / scrolldy) and flipped
    whole by the screen control. 2048 colours xBGR_RRRR_GGGG_BBBB. 60 Hz, 256 lines, visible 384x224 from (64, 16).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 8000000
#define YM_HZ 4000000
#define OKI_HZ (16000000 / 1024 * 132)
#define FPS_MHZ 60000
#define VTOTAL 256
#define VIS_X 64
#define VIS_Y 16
#define VIS_W 384
#define VIS_H 224

enum { M_GAKUPARA, M_QUIZDNA, M_GEKIRETU };

static int s_m;
static uint8_t *s_rom, *s_fgctrl;
static uint32_t s_rom_size;
static rbx_gfx s_gfg, s_gbg, s_gspr;
static z80 s_cpu;
static okim6295_t s_oki;
static int s_port[6];   // DSW2 DSW3 P1 P2 SYSTEM SERVICE
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct qd_state {
	uint8_t fg[0x1000], bg[0x2000], ram[0x2000], hiram[0x2000];   // (hiram: e000-ffff: sprites, palette, RAM)
	uint8_t bank, xscroll[2], yscroll, flip, video_enable, flip_set;
	int irq;
	uint64_t frac_c, frac_y, frac_o;
	int32_t oki_last;
	int64_t clk;
	uint8_t state_end;
} t;

static struct { uint8_t fg[0x1000], bg[0x2000], spr[0x200], pal[0x1000], xscroll[2], yscroll, flip, video_enable, flip_set; } *s_snap;

// (gekiretu: palette at e000, sprites at f000; the others the other way round)
#define PAL_OFF (s_m == M_GEKIRETU ? 0x0000 : 0x1000)
#define SPR_OFF (s_m == M_GEKIRETU ? 0x1000 : 0x0000)

static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_rom[a];
	if (a < 0xc000) {
		if (t.bank)
			return s_rom[((uint32_t)t.bank * 0x4000 + (a & 0x3fff)) % s_rom_size];
		return a < 0xa000 ? t.fg[a & 0xfff] : t.bg[a & 0x1fff];
	}
	if (a < 0xe000) return t.ram[a & 0x1fff];
	return t.hiram[a & 0x1fff];
}

static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0xc000) {
		if (a < 0xa000) t.fg[a & 0xfff] = v;
		else t.bg[a & 0x1fff] = v;
		return;
	}
	if (a < 0xe000) t.ram[a & 0x1fff] = v;
	else t.hiram[a & 0x1fff] = v;
}

static uint8_t io_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x80: return (uint8_t)rbx_port_read(s_port[2]);
	case 0x81: return (uint8_t)rbx_port_read(s_port[3]);
	case 0x90: return (uint8_t)rbx_port_read(s_port[4]);
	case 0x91: return (uint8_t)rbx_port_read(s_port[5]);
	case 0xe0: case 0xe1: return rbx_ym_read(0, p & 1);
	case 0xf0: return oki_read(&s_oki);
	default: return 0xff;
	}
}

static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	const int xs = s_m == M_GAKUPARA ? 0x00 : 0x02, ys = s_m == M_GAKUPARA ? 0x02 : 0x04;
	if (p == xs || p == xs + 1) { t.xscroll[p - xs] = v; return; }
	if (p == ys) { t.yscroll = v; return; }
	switch (p) {
	case 0xc0: t.bank = (uint8_t)((v ^ (s_m == M_GEKIRETU ? 0x0a : 0)) & 0x3f); break;
	case 0xd0:   // (screen_ctrl_w; the first write sets the foreground's displacement)
		t.video_enable = (v >> 5) & 1;
		t.flip = (v >> 4) & 1;
		t.flip_set = 1;
		break;
	case 0xe0: case 0xe1: rbx_ym_write(0, p & 1, v); break;
	case 0xf0: oki_write(&s_oki, v); break;
	default: break;
	}
}

static uint8_t dsw2(void) { return (uint8_t)rbx_port_read(s_port[0]); }
static uint8_t dsw3(void) { return (uint8_t)rbx_port_read(s_port[1]); }

// ---- video ----
static void qd_render(void)
{
	for (int i = 0; i < 2048; i++) {   // (quizdna_xBGR_RRRR_GGGG_BBBB, little-endian pairs)
		const unsigned raw = s_snap->pal[i * 2] | s_snap->pal[i * 2 + 1] << 8;
		const unsigned r = ((raw >> 7) & 0x1e) | ((raw >> 12) & 1), g = ((raw >> 3) & 0x1e) | ((raw >> 13) & 1),
		               b = ((raw << 1) & 0x1e) | ((raw >> 14) & 1);
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (!s_snap->video_enable) {
		for (int y = 0; y < VIS_H; y++)
			memset(bm + y * pitch, 0, VIS_W * 2);   // (black_pen: pen 0 here, the palette's black at 0x7ff unused)
		return;
	}
	const int fl = s_snap->flip;
	// background: MAME scrolldx(x + 64, x - 64 + 10), scrolldy(255 - y, 255 - y + 1)
	const int bx = ~(s_snap->xscroll[0] + s_snap->xscroll[1] * 0x100) & 0x1ff, by = 255 - s_snap->yscroll;
	const int bdx = fl ? -(bx - 64 + 10) : bx + 64, bdy = fl ? -(by + 1) : by;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y;
		int ty = (sy - bdy) & 255;
		if (fl) ty = 255 - ty;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			int tx = (x + VIS_X - bdx) & 511;
			if (fl) tx = 511 - tx;
			const int i = (ty >> 3) * 64 + (tx >> 3);
			uint32_t code = s_snap->bg[i * 2] | s_snap->bg[i * 2 + 1] << 8;
			if (code > 0x7fff) code &= 0x83ff;
			const int col = s_snap->bg[i * 2 + 0x1000] & 0x7f;
			d[x] = (uint16_t)(col * 16 + s_gbg.pix[(size_t)(code % s_gbg.count) * 64 + (ty & 7) * 8 + (tx & 7)]);
		}
	}
	// sprites (screen coordinates, not flipped)
	for (int offs = 0; offs < 0x200; offs += 8) {
		const uint8_t *s = s_snap->spr + offs;
		int x = s[3] * 0x100 + s[2] + 64 - 8, y = (s[1] & 1) * 0x100 + s[0];
		uint32_t code = (uint32_t)(s[5] * 0x100 + s[4]) & 0x3fff;
		int col = s[6];
		const int fx = (col >> 7) & 1, fy = (col >> 6) & 1, ysize = (s[1] & 0xc0) >> 6;
		int dy = 0x10;
		col &= 0x1f;
		if (fl) { x -= 7; y += 1; }
		x &= 0x1ff;
		if (x > 0x1f0) x -= 0x200;
		if (fy) { dy = -0x10; y += 0x10 * ysize; }
		if (code >= 0x2100) code &= 0x20ff;
		for (int i = 0; i < ysize + 1; i++) {
			y &= 0x1ff;
			const uint8_t *src = s_gspr.pix + (size_t)((code ^ (uint32_t)i) % s_gspr.count) * 256;
			for (int yy = 0; yy < 16; yy++) {
				const int dyy = y + yy - VIS_Y;
				if (dyy < 0 || dyy >= VIS_H) continue;
				const uint8_t *row = src + (fy ? 15 - yy : yy) * 16;
				uint16_t *d = bm + dyy * pitch;
				for (int xx = 0; xx < 16; xx++) {
					const int dxx = x + xx - VIS_X;
					if (dxx < 0 || dxx >= VIS_W) continue;
					const uint8_t p = row[fx ? 15 - xx : xx];
					if (p) d[dxx] = (uint16_t)(0x600 + col * 16 + p);
				}
			}
			y += dy;
		}
	}
	// foreground: 32x32 of 16x8, MAME scrolldx(64, -64 + 16) once the screen control was written
	const int fval = !s_snap->flip_set ? 0 : fl ? 48 : 64;   // (effective_rowscroll: dx, or -dx_flipped when flipped)
	for (int y = 0; y < VIS_H; y++) {
		int ty = y + VIS_Y;
		if (fl) ty = 255 - ty;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			int tx = (x + VIS_X - fval) & 511;
			if (fl) tx = 511 - tx;
			const int tile_index = (ty >> 3) * 32 + (tx >> 4);
			const int cx = tile_index & 0x1f;
			int ry = s_fgctrl[(tile_index >> 5) & 0x1f] & 0x3f;
			uint32_t code = (uint32_t)(ry & 1);
			ry >>= 1;
			int col = s_snap->fg[cx * 2 + ry * 0x40 + 1];
			code += (uint32_t)(s_snap->fg[cx * 2 + ry * 0x40] + (col & 0x1f) * 0x100) * 2;
			col >>= 5;
			col = (col & 3) | ((col & 4) << 1);
			if (s_gfg.pix[(size_t)(code % s_gfg.count) * 128 + (ty & 7) * 16 + (tx & 15)])
				d[x] = (uint16_t)(0x7e0 + col * 2 + 1);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, t.fg, sizeof(t.fg));
	memcpy(s_snap->bg, t.bg, sizeof(t.bg));
	memcpy(s_snap->spr, t.hiram + SPR_OFF, sizeof(s_snap->spr));
	memcpy(s_snap->pal, t.hiram + PAL_OFF, sizeof(s_snap->pal));
	memcpy(s_snap->xscroll, t.xscroll, 2);
	s_snap->yscroll = t.yscroll;
	s_snap->flip = t.flip;
	s_snap->video_enable = t.video_enable;
	s_snap->flip_set = t.flip_set;
	rbx_video_frame_done();
}

// ---- frame ----
static void qd_frame(void)
{
	static int32_t tmp[64];
	rbx_audio.frame_mhz = FPS_MHZ;
	const uint32_t yr = rbx_ym_rate(0);
	for (int line = 0; line < VTOTAL; line++) {
		if (line == VIS_Y + VIS_H) {   // irq0_line_hold at vblank
			vblank_capture();
			t.irq = 1;
		}
		t.clk += rbx_line_cycles(&t.frac_c, CPU_HZ, FPS_MHZ, VTOTAL);
		z80_run(&s_cpu, (unsigned long)t.clk, &t.irq, 1);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t.frac_y, YM_HZ, FPS_MHZ, VTOTAL);
		int n;
		int32_t *out;
		if (s_mix_n + 64 <= s_mix_cap) {
			out = s_mix + s_mix_n;
			n = rbx_ym_advance(0, clocks, out, s_mix_cap - s_mix_n);
			s_mix_n += n;
		} else {
			out = tmp;
			n = rbx_ym_advance(0, clocks, tmp, 64);
		}
		for (int i = 0; i < n; i++) {   // the OKI held at the YM's rate (0.30)
			t.frac_o += s_oki.rate;
			while (t.frac_o >= yr) {
				t.frac_o -= yr;
				t.oki_last = oki_sample(&s_oki);
			}
			out[i] += t.oki_last;
		}
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_bind(z80 *z)
{
	z->read_byte = rd; z->write_byte = wr; z->port_in = io_in; z->port_out = io_out;
	z->userdata = NULL; z->read_map = NULL; z->op_rom = NULL;
}

static void qd_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	z80_init(&s_cpu);
	cpu_bind(&s_cpu);
	s_cpu.int_data = 0xff;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_mix_n = 0;
}

static int find_machine(const char *m)
{
	if (!strcmp(m, "gakupara")) return M_GAKUPARA;
	if (!strcmp(m, "quizdna")) return M_QUIZDNA;
	if (!strcmp(m, "gekiretu")) return M_GEKIRETU;
	return -1;
}
static int qd_supported(const char *m) { return find_machine(m) >= 0; }

static void qd_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
}

static int qd_init(const rbx_game *g)
{
	uint32_t fs = 0, bs = 0, ss = 0, os = 0, cs = 0;
	s_m = find_machine(g->machine);
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *fg = rbx_region("fgtiles", &fs), *bg = rbx_region("bgtiles", &bs), *spr = rbx_region("sprites", &ss),
	              *oki = rbx_region("oki", &os);
	s_fgctrl = rbx_region("fgctrl", &cs);
	if (s_m < 0 || !s_rom || s_rom_size < 0x8000 || !fg || !bg || !spr || !oki || !s_fgctrl || cs < 0x20) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const uint32_t p1[1] = { 0 }, p4[4] = { 0, 1, 2, 3 };
	static uint32_t xf[16], yf[8], xb[8], yb[8], xs[16], ys[16];
	for (int i = 0; i < 16; i++) {
		xf[i] = (uint32_t)i;
		xs[i] = (uint32_t)i * 4;
		ys[i] = (uint32_t)i * 64;
	}
	for (int i = 0; i < 8; i++) {
		yf[i] = (uint32_t)i * 16;
		xb[i] = (uint32_t)i * 4;
		yb[i] = (uint32_t)i * 32;
	}
	const rbx_gfx_layout lf = { 16, 8, 1, p1, xf, yf, 128 }, lb = { 8, 8, 4, p4, xb, yb, 256 },
	                     ls = { 16, 16, 4, p4, xs, ys, 1024 };
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_gfx_decode(&s_gfg, &lf, fg, fs) || rbx_gfx_decode(&s_gbg, &lb, bg, bs) ||
	    rbx_gfx_decode(&s_gspr, &ls, spr, ss)) {
		rbx_fail("%s: out of memory", g->set);
		qd_exit();
		return -1;
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_HZ;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 26;   // (0.10)
	yc.gain[3] = 102;                            // (0.40)
	yc.port_a_read = dsw3;
	yc.port_b_read = dsw2;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		qd_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 2048)) {
		rbx_fail("%s: out of memory", g->set);
		qd_exit();
		return -1;
	}
	oki_init(&s_oki, OKI_HZ, 1, oki, os, 77);   // (0.30)
	static const char *const tags[6] = { "DSW2", "DSW3", "P1", "P2", "SYSTEM", "SERVICE" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(tags[i]);
	qd_reset();
	return 0;
}

static int qd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "qd", &t, (uint32_t)offsetof(struct qd_state, state_end));
	z80 z = s_cpu;
	rc |= rbx_state_io(ctx, "qd_cpu", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "qd_oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	if (!rc && load) {
		cpu_bind(&z);
		s_cpu = z;
	}
	rc |= rbx_ym_state(0, ctx, load);
	return rc ? -1 : 0;
}
static int qd_save(void *ctx) { return qd_state(ctx, 0); }
static int qd_load(void *ctx) { return qd_state(ctx, 1); }

const rbx_driver rbx_drv_quizdna = { "NMK / Face Quiz DNA", qd_init, qd_exit, qd_reset, qd_frame, qd_save, qd_load,
                                     qd_supported, qd_render, NULL };
