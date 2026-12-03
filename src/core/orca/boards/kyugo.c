/*  Orca / Kyugo's Gyrodine hardware (Gyrodine, Buzzard, Repulse, 99: The Last War, Son of Phoenix, Flashgal, S.R.D.
    Mission, F-X, Legend, Airwolf, Sky Wolf). Ported from MAME 0.289 src/mame/orca/kyugo.cpp (BSD-3-Clause,
    copyright-holders: Ernesto Corvi).
    Two Z80s at 3.072 MHz (the main one: video, an NMI at line 240 under a mask; the sub one: inputs and two AY-3-8910s,
    an IRQ four times a frame, held in reset by the main one's latch until released), sharing 2 KB. A 512 x 256 layer of
    8x8 3 bpp tiles scrolled under 24 columns of 16 stacked 16x16 3 bpp sprites under a fixed 8x8 2 bpp text layer (its
    colour from a PROM by code); a 4-4-4 PROM palette. 288 x 224 at 59.67 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { K_GYRODINE, K_REPULSE, K_SRDMISSN, K_FLASHGALA, K_LEGEND, K_COUNT };
static const char *const s_mnames[K_COUNT] = { "gyrodine", "repulse", "srdmissn", "flashgala", "legend" };

#define CLOCK 3072000
#define AY_CLOCK 1536000
#define FPS_MHZ 59674   // (6.144 MHz / 396 / 260)
#define LINES 260
#define VIS_W 288
#define VIS_Y0 16
#define VIS_H 224

static int s_m;
static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_gfg, s_gbg, s_gspr;
static const uint8_t *s_color_codes;
static uint32_t s_pens[256];
static int s_port_p1, s_port_p2, s_port_sys, s_port_dsw1, s_port_dsw2;
static ay8910_t s_ay[2];
static z80 s_main, s_sub;
static int32_t s_mix[2048];
static int s_mix_n;

static struct kyugo_state {
	uint8_t bgv[0x800], bga[0x800], fgv[0x800], spr2[0x800], spr1[0x800], shared[0x800], sram[0x800];
	uint8_t scroll_x_lo, scroll_x_hi, scroll_y, bgpalbank, fgcolor, nmi_mask, flip, sub_run;
	int sub_irq, main_irq;
	uint64_t frac_m, frac_s, ay_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t bgv[0x800], bga[0x800], fgv[0x800], spr2[0x800], spr1[0x800];
	uint8_t scroll_x_lo, scroll_x_hi, scroll_y, bgpalbank, fgcolor, flip;
} *s_snap;

// ---- the main CPU ----
static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0xff;
	switch (a >> 11) {
	case 0x10: return b.bgv[a & 0x7ff];
	case 0x11: return b.bga[a & 0x7ff];
	case 0x12: return b.fgv[a & 0x7ff];
	case 0x13: return (uint8_t)(b.spr2[a & 0x7ff] | 0xf0);
	case 0x14: return b.spr1[a & 0x7ff];
	case 0x1c: return s_m == K_SRDMISSN ? b.shared[a & 0x7ff] : 0xff;   // (0xe000: S.R.D. Mission's second view)
	case 0x1e: return b.shared[a & 0x7ff];   // (0xf000)
	}
	return 0xff;
}
static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000)
		return;
	switch (a >> 11) {
	case 0x10: b.bgv[a & 0x7ff] = v; return;
	case 0x11: b.bga[a & 0x7ff] = v; return;
	case 0x12: b.fgv[a & 0x7ff] = v; return;
	case 0x13: b.spr2[a & 0x7ff] = v; return;
	case 0x14: b.spr1[a & 0x7ff] = v; return;
	case 0x1c: if (s_m == K_SRDMISSN) b.shared[a & 0x7ff] = v; return;
	case 0x1e: b.shared[a & 0x7ff] = v; return;
	}
	if (a == 0xa800)
		b.scroll_x_lo = v;
	else if (a == 0xb000) {
		b.scroll_x_hi = v & 1;
		b.fgcolor = (v >> 5) & 1;
		b.bgpalbank = (v >> 6) & 1;
	} else if (a == 0xb800)
		b.scroll_y = v;
}
static uint8_t main_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void sub_reset(void);
static void main_out(z80 *z, uint8_t p, uint8_t v)   // (the LS259: NMI mask, flip, the sub CPU's reset inverted)
{
	(void)z;
	const int bit = v & 1;
	switch (p & 7) {
	case 0: b.nmi_mask = (uint8_t)bit; break;
	case 1: b.flip = (uint8_t)bit; break;
	case 2:
		if (bit && !b.sub_run)
			sub_reset();
		b.sub_run = (uint8_t)bit;
		break;
	}
}

// ---- the sub CPU ----
static uint32_t sub_ram_base(void)
{
	switch (s_m) {
	case K_GYRODINE: return 0x4000;
	case K_REPULSE: return 0xa000;
	case K_SRDMISSN: return 0x8000;
	case K_LEGEND: return 0xc000;
	default: return 0xe000;
	}
}
static uint8_t sub_r(void *u, uint16_t a)
{
	(void)u;
	const uint32_t rom_end = s_m == K_GYRODINE ? 0x2000 : 0x8000;
	if (a < rom_end)
		return a < s_srom_size ? s_srom[a] : 0xff;
	const uint32_t rb = sub_ram_base();
	if (a >= rb && a < rb + 0x800)
		return b.shared[a - rb];
	if (s_m == K_SRDMISSN && a >= 0x8800 && a < 0x9000)
		return b.sram[a - 0x8800];
	int port = -1;
	switch (s_m) {
	case K_GYRODINE: port = a == 0x8000 ? s_port_p2 : a == 0x8040 ? s_port_p1 : a == 0x8080 ? s_port_sys : -1; break;
	case K_REPULSE: port = a == 0xc000 ? s_port_p2 : a == 0xc040 ? s_port_p1 : a == 0xc080 ? s_port_sys : -1; break;
	case K_SRDMISSN: port = a == 0xf400 ? s_port_sys : a == 0xf401 ? s_port_p1 : a == 0xf402 ? s_port_p2 : -1; break;
	case K_LEGEND: port = a == 0xf800 ? s_port_sys : a == 0xf801 ? s_port_p1 : a == 0xf802 ? s_port_p2 : -1; break;
	case K_FLASHGALA: port = a == 0xc040 ? s_port_sys : a == 0xc080 ? s_port_p1 : a == 0xc0c0 ? s_port_p2 : -1; break;
	}
	return port >= 0 ? (uint8_t)rbx_port_read(port) : 0xff;
}
static void sub_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	const uint32_t rb = sub_ram_base();
	if (a >= rb && a < rb + 0x800)
		b.shared[a - rb] = v;
	else if (s_m == K_SRDMISSN && a >= 0x8800 && a < 0x9000)
		b.sram[a - 0x8800] = v;
}
// the sub CPU's AY ports: { ay1 address, ay1 read, ay2 address }
static void ay_ports(int *a1, int *r1, int *a2)
{
	switch (s_m) {
	case K_GYRODINE: *a1 = 0x00; *r1 = 0x02; *a2 = 0xc0; break;
	case K_REPULSE: *a1 = 0x00; *r1 = 0x02; *a2 = 0x40; break;
	case K_FLASHGALA: *a1 = 0x40; *r1 = 0x42; *a2 = 0x80; break;
	default: *a1 = 0x80; *r1 = 0x82; *a2 = 0x84; break;
	}
}
static uint8_t sub_in(z80 *z, uint8_t p)
{
	(void)z;
	int a1, r1, a2;
	ay_ports(&a1, &r1, &a2);
	return p == r1 ? ay8910_data_r(&s_ay[0]) : 0xff;
}
static void sub_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	int a1, r1, a2;
	ay_ports(&a1, &r1, &a2);
	if (p == a1 || p == a1 + 1)
		ay8910_write(&s_ay[0], p & 1, v);
	else if (p == a2 || p == a2 + 1)
		ay8910_write(&s_ay[1], p & 1, v);
}
static uint8_t ay_dsw1(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_dsw1); }
static uint8_t ay_dsw2(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_dsw2); }

static void sub_reset(void)
{
	z80_init(&s_sub);
	s_sub.read_byte = sub_r;
	s_sub.write_byte = sub_w;
	s_sub.port_in = sub_in;
	s_sub.port_out = sub_out;
	s_sub.cyc = s_main.cyc;
	b.sub_irq = 0;
}

// ---- video (MAME's tilemap scroll with the whole-screen flip) ----
static void kg_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s_snap->flip;
	const int scroll = s_snap->scroll_x_lo + s_snap->scroll_x_hi * 256, scy = s_snap->scroll_y;
	for (int y = 0; y < VIS_H; y++) {   // the background (opaque)
		const int sy = VIS_Y0 + y;
		const int ly = flip ? 255 - ((sy - scy) & 255) : (sy + scy) & 255;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int px = (x + 32 + scroll) & 511;
			const int lx = flip ? 511 - px : px;
			const int idx = (ly >> 3) * 64 + (lx >> 3);
			const uint8_t attr = s_snap->bga[idx];
			const uint32_t code = rbx_wrap((uint32_t)(s_snap->bgv[idx] | ((attr & 3) << 8)), s_gbg.count);
			const int fy = (attr >> 2) & 1, fx = (attr >> 3) & 1;
			const int tx = fx ? 7 - (lx & 7) : (lx & 7), ty = fy ? 7 - (ly & 7) : (ly & 7);
			const int color = (attr >> 4) | (s_snap->bgpalbank << 4);
			d[x] = (uint16_t)(color * 8 + s_gbg.pix[code * 64 + ty * 8 + tx]);
		}
	}
	// the sprites: 24 columns of 16 tiles
	const uint8_t *a1 = s_snap->spr1 + 0x28, *a2 = s_snap->spr2 + 0x28, *a3 = s_snap->fgv + 0x28;
	for (int n = 0; n < 24 && s_gspr.count; n++) {
		const int offs = 2 * (n % 12) + 64 * (n / 12);
		int sx = a3[offs + 1] + 256 * (a2[offs + 1] & 1);
		if (sx > 320)
			sx -= 512;
		int sy = 255 - a1[offs] + 2;
		if (sy > 0xf0)
			sy -= 256;
		if (flip)
			sy = 240 - sy;
		const int color = a1[offs + 1] & 0x1f;
		for (int yy = 0; yy < 16; yy++) {
			const int attr = a2[offs + 128 * yy];
			const uint32_t code = rbx_wrap((uint32_t)(a3[offs + 128 * yy] | ((attr & 1) << 9) | ((attr & 2) << 7)), s_gspr.count);
			int flipx = (attr >> 3) & 1, flipy = (attr >> 2) & 1;
			if (flip) {
				flipx = !flipx;
				flipy = !flipy;
			}
			const int ty0 = flip ? sy - 16 * yy : sy + 16 * yy;
			const uint8_t *t = s_gspr.pix + code * 256;
			for (int r = 0; r < 16; r++) {
				const int y = ty0 + r - VIS_Y0;
				if (y < 0 || y >= VIS_H)
					continue;
				const uint8_t *row = t + (flipy ? 15 - r : r) * 16;
				uint16_t *d = bm + y * pitch;
				for (int c = 0; c < 16; c++) {
					const int x = sx + c;
					const uint8_t pix = row[flipx ? 15 - c : c];
					if (x >= 0 && x < VIS_W && pix)
						d[x] = (uint16_t)(color * 8 + pix);
				}
			}
		}
	}
	for (int y = 0; y < VIS_H; y++) {   // the text layer (pen 0 clear)
		const int sy = VIS_Y0 + y;
		const int ly = flip ? 255 - sy : sy;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = flip ? 511 - ((x + 224) & 511) : x;
			const uint8_t code = s_snap->fgv[(ly >> 3) * 64 + (lx >> 3)];
			const uint8_t pix = s_gfg.pix[rbx_wrap(code, s_gfg.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (pix)
				d[x] = (uint16_t)(((s_color_codes[code >> 3] << 1) | s_snap->fgcolor) * 4 + pix);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bgv, b.bgv, sizeof(b.bgv));
	memcpy(s_snap->bga, b.bga, sizeof(b.bga));
	memcpy(s_snap->fgv, b.fgv, sizeof(b.fgv));
	memcpy(s_snap->spr1, b.spr1, sizeof(b.spr1));
	memcpy(s_snap->spr2, b.spr2, sizeof(b.spr2));
	s_snap->scroll_x_lo = b.scroll_x_lo;
	s_snap->scroll_x_hi = b.scroll_x_hi;
	s_snap->scroll_y = b.scroll_y;
	s_snap->bgpalbank = b.bgpalbank;
	s_snap->fgcolor = b.fgcolor;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void kg_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 240) {
			vblank_capture();
			if (b.nmi_mask)
				z80_gen_nmi(&s_main);
		}
		if ((line & 0x3f) == 0x20)
			b.sub_irq = 1;
		const int c = rbx_line_cycles(&b.frac_m, CLOCK, FPS_MHZ, LINES);
		const unsigned long end = s_main.cyc + (unsigned long)c;
		for (int h = 1; h <= 2; h++) {   // (two slices a line: MAME's 6 kHz quantum is finer than a line already)
			const unsigned long e = s_main.cyc + (end - s_main.cyc) / (unsigned long)(3 - h);
			z80_run(&s_main, e, &b.main_irq, 0);
			if (b.sub_run)
				z80_run(&s_sub, e, &b.sub_irq, 1);
			else
				s_sub.cyc = e;
		}
		const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FPS_MHZ, LINES);
		const int room = 2048 - s_mix_n;
		ay8910_render(&s_ay[0], ac, s_mix + s_mix_n, room);
		s_mix_n += ay8910_render(&s_ay[1], ac, s_mix + s_mix_n, room);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void kg_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_main);
	s_main.read_byte = main_r;
	s_main.write_byte = main_w;
	s_main.port_in = main_in;
	s_main.port_out = main_out;
	sub_reset();
	for (int i = 0; i < 2; i++)
		ay8910_reset(&s_ay[i]);
	s_mix_n = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < K_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int kg_supported(const char *machine) { return machine_of(machine) >= 0; }

static void kg_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
}

static int kg_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sub", &s_srom_size);
	uint32_t s1 = 0, s2 = 0, s3 = 0, sp = 0;
	const uint8_t *g1 = rbx_region("gfx1", &s1), *g2 = rbx_region("gfx2", &s2), *g3 = rbx_region("gfx3", &s3);
	const uint8_t *prom = rbx_region("proms", &sp);
	if (!s_rom || !s_srom || !g1 || !g2 || !g3 || !prom || sp < 0x320) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 256; i++) {   // RGB_444_PROMS
		const int r = prom[i] & 15, gg = prom[i + 256] & 15, bl = prom[i + 512] & 15;
		s_pens[i] = (uint32_t)(r * 17 << 16 | gg * 17 << 8 | bl * 17);
	}
	s_color_codes = prom + 0x300;
	{
		static const uint32_t pf[2] = { 0, 4 }, fx[8] = { 0, 1, 2, 3, 64, 65, 66, 67 };
		static const uint32_t y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 }, x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
		static const uint32_t sx[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 };
		static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
		const uint32_t t2 = s2 / 3 * 8, t3 = s3 / 3 * 8;
		const uint32_t pb[3] = { 0, t2, t2 * 2 }, ps[3] = { 0, t3, t3 * 2 };
		const rbx_gfx_layout lf = { 8, 8, 2, pf, fx, y8, 128 }, lb = { 8, 8, 3, pb, x8, y8, 64 },
		                     ls = { 16, 16, 3, ps, sx, sy, 256 };
		if (rbx_gfx_decode(&s_gfg, &lf, g1, s1) || rbx_gfx_decode(&s_gbg, &lb, g2, s2 / 3) ||
		    rbx_gfx_decode(&s_gspr, &ls, g3, s3 / 3)) {
			rbx_fail("%s: out of memory", g->set);
			kg_exit();
			return -1;
		}
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	for (int i = 0; i < 2; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 77, 4, 0);   // (0.30)
	s_ay[0].port_a_read = ay_dsw1;
	s_ay[0].port_b_read = ay_dsw2;
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		kg_exit();
		return -1;
	}
	kg_reset();
	return 0;
}

static int kg_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "kyugo", &b, (uint32_t)offsetof(struct kyugo_state, state_end));
	for (int i = 0; i < 2; i++)
		rc |= rbx_state_io(ctx, i ? "ay1" : "ay0", &s_ay[i], ay8910_state_size());
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		m.read_byte = main_r;
		m.write_byte = main_w;
		m.port_in = main_in;
		m.port_out = main_out;
		s.read_byte = sub_r;
		s.write_byte = sub_w;
		s.port_in = sub_in;
		s.port_out = sub_out;
		s_main = m;
		s_sub = s;
	}
	return rc ? -1 : 0;
}

static int kg_save(void *ctx) { return kg_state(ctx, 0); }
static int kg_load(void *ctx) { return kg_state(ctx, 1); }

const rbx_driver rbx_drv_kyugo = { "Orca Kyugo", kg_init, kg_exit, kg_reset, kg_frame, kg_save, kg_load,
                                   kg_supported, kg_render, NULL };
