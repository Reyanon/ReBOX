/*  Universal's Lady Bug hardware (8106-A2 + 8106-B: Lady Bug and its bootlegs, Snap Jack, Cosmic Avenger; Dorodon).
    Ported from MAME 0.289 src/mame/universal/ladybug.cpp and ladybug_video.cpp (BSD-3-Clause, copyright-holders:
    Nicola Salmoria), with compute_resistor_weights of src/emu/video/resnet.cpp (BSD-3-Clause, copyright-holders:
    Couriersud) for the palette.
    One Z80 at 4 MHz without a VBLANK interrupt (the game polls VBLANK in IN1); the left coin is the NMI, the right
    coin an IRQ (HOLD). Two SN76489s. A 32 x 32 tilemap of 8x8 2 bpp tiles with 32 row scrolls, 16x16 and 8x8 2 bpp
    sprites in 14 blocks of 16 (a block's list ends at its first zero byte). Dorodon's opcodes go through a PROM table.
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

#define CPU_HZ 4000000u
#define PIX_HZ 4914000u                   // 9.828 MHz / 2
#define HTOTAL 312
#define LINES 262
#define VBL_LINE 224
#define VIS_X0 8
#define VIS_Y0 32
#define VIS_W 240
#define VIS_H 192
#define FPS_MHZ 60115                     // 4.914 MHz / (312 x 262)
#define LINE_Q ((uint32_t)(((uint64_t)CPU_HZ * HTOTAL << 16) / PIX_HZ))
#define SN_DIV 42

static int s_ladybug_ctl;                 // IN0 / IN1 bits 0-4 from CONTP1 / CONTP2 (ladybug_state's custom ports)
static uint8_t *s_rom, *s_ops;
static rbx_gfx s_chr, s_spr16, s_spr8;
static uint32_t s_pens[0x60];
static int s_in0, s_in1, s_in2, s_dsw0, s_dsw1, s_coin, s_c1, s_c2;
static sn76496_t s_sn[2];
static z80 s_cpu;
static int32_t s_mix[2048];

static struct ladybug_state {
	uint8_t ram[0x1000], spr[0x400], bg[0x800];
	uint8_t flip, coin;
	int irq;
	unsigned long fstart;                 // the frame's first cycle (VBLANK start)
	uint64_t tq;                          // the CPU's target time, cycles 16.16
	uint8_t state_end;
} b;

static struct {
	uint8_t spr[0x400], bg[0x800], flip;
} *s_snap;

// ---- the CPU ----
static uint8_t port_r(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
// VBLANK (lines 224-261 and 0-31): the first 70 lines of the frame, at the CPU's time (screen_device::vblank)
static int vblank(void)
{
	const uint64_t pos = (uint64_t)(uint32_t)(s_cpu.cyc - b.fstart) << 16;
	return pos < (uint64_t)(LINES - VBL_LINE + VIS_Y0) * LINE_Q;
}

static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000) return s_rom[a];
	if (a < 0x7000) return b.ram[a - 0x6000];
	switch (a) {
	case 0x9000: {
		uint8_t v = port_r(s_in0);
		if (s_ladybug_ctl)
			v = (uint8_t)((v & ~0x1f) | (port_r(s_c1) & 0x1f));
		return v;
	}
	case 0x9001: {
		uint8_t v = port_r(s_in1);
		if (s_ladybug_ctl)   // (upright: one set of controls)
			v = (uint8_t)((v & ~0x1f) | (port_r((port_r(s_dsw0) & 0x20) ? s_c2 : s_c1) & 0x1f));
		const int vb = vblank();
		return (uint8_t)((v & 0x3f) | (vb ? 0x80 : 0x40));
	}
	case 0x9002: return port_r(s_dsw0);
	case 0x9003: return port_r(s_dsw1);
	case 0xe000: return port_r(s_in2);
	}
	if (a >= 0xd000 && a < 0xd800) return b.bg[a & 0x7ff];
	return 0;
}

static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x6000) return;
	if (a < 0x7000) { b.ram[a - 0x6000] = v; return; }
	if (a < 0x7400) { b.spr[a - 0x7000] = v; return; }
	if (a == 0xa000) { b.flip = v & 1; return; }   // (LS259 Q0; the other outputs not used)
	if (a >= 0xb000 && a < 0xc000) { sn76496_write(&s_sn[0], v); return; }
	if (a >= 0xc000 && a < 0xd000) { sn76496_write(&s_sn[1], v); return; }
	if (a >= 0xd000 && a < 0xd800) { b.bg[a & 0x7ff] = v; return; }
}

static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- video ----
static void lb_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint8_t *bg = s_snap->bg, *spr = s_snap->spr;
	const int flip = s_snap->flip;
	// the tilemap (pen 0 transparent over pen 0 of colour 0); row scroll of row r: bg[(r & 3) << 5 | r >> 2], negated
	// when flipped; the flipped tilemap turns around the visible area's centre (256 x 256)
	for (int y = 0; y < VIS_H; y++) {
		const int oy = flip ? 255 - (y + VIS_Y0) : y + VIS_Y0;
		const int r = oy >> 3, py = (oy & 7) * 8;
		const int sc = bg[(r & 3) << 5 | r >> 2];
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int ox = ((flip ? 255 - (x + VIS_X0) - sc : x + VIS_X0 + sc)) & 255;
			const int i = r * 32 + (ox >> 3);
			const uint8_t at = bg[0x400 | i];
			const uint32_t code = bg[i] + ((at & 8u) << 5);
			const uint8_t p = s_chr.pix[rbx_wrap(code, s_chr.count) * 64 + py + (ox & 7)];
			d[x] = p ? (uint16_t)((at & 7) * 4 + p) : 0;
		}
	}
	// the sprites (not flipped with the screen)
	for (int offs = 0x400 - 0x80; offs >= 0x80; offs -= 0x40) {
		int i = 0;
		while (i < 0x40 && spr[offs + i])
			i += 4;
		while (i > 0) {
			i -= 4;
			const uint8_t *s = spr + offs + i;
			if (!(s[0] & 0x80))
				continue;
			const int big = (s[0] & 0x40) != 0, fx = (s[0] & 0x20) != 0, fy = (s[0] & 0x10) != 0;
			const uint32_t code = s[1] | (uint32_t)((s[2] >> 4) & 1) << 8;
			const int color = 0x20 + (s[2] & 0x0f) * 4;
			const int ypos = (offs >> 2) | (s[0] & 0x0f);
			const rbx_gfx *g = big ? &s_spr16 : &s_spr8;
			const int n = big ? 16 : 8;
			const uint8_t *t = g->pix + rbx_wrap(big ? code >> 2 : code, g->count) * (uint32_t)(n * n);
			const int sx = s[3] - VIS_X0, sy = (big ? ypos - 8 : ypos) - VIS_Y0;
			for (int yy = 0; yy < n; yy++) {
				const int y = sy + yy;
				if (y < 0 || y >= VIS_H)
					continue;
				const uint8_t *row = t + (fy ? n - 1 - yy : yy) * n;
				uint16_t *d = bm + y * pitch;
				for (int xx = 0; xx < n; xx++) {
					const int x = sx + xx;
					const uint8_t p = row[fx ? n - 1 - xx : xx];
					if (p && x >= 0 && x < VIS_W)
						d[x] = (uint16_t)(color + p);
				}
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->bg, b.bg, sizeof(b.bg));
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void lb_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	{   // the coins (PORT_CHANGED_MEMBER): left = NMI on its rising edge, right = IRQ (HOLD_LINE) when inserted
		const uint8_t c = s_coin >= 0 ? (uint8_t)(rbx_port_read(s_coin) & 3) : 0;
		const uint8_t rise = (uint8_t)(c & ~b.coin);
		b.coin = c;
		if (rise & 1)
			z80_gen_nmi(&s_cpu);
		if (rise & 2)
			b.irq = 1;
	}
	// (a frame from VBLANK start to VBLANK start: MAME's screen starts at time 0 in VBLANK)
	b.fstart = (unsigned long)(b.tq >> 16);
	for (int line = 0; line < LINES; line++) {
		const unsigned long start = s_cpu.cyc;
		b.tq += LINE_Q;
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
}

static void cpu_setup(z80 *z)
{
	z->read_byte = cpu_r;
	z->write_byte = cpu_w;
	z->port_in = no_in;
	z->port_out = no_out;
	z->userdata = NULL;
	z->op_rom = s_ops;
}

static void lb_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	s_cpu.int_data = 0xff;
	for (int i = 0; i < 2; i++)
		sn76496_reset(&s_sn[i]);
}

static int lb_supported(const char *machine)
{
	return !strcmp(machine, "ladybug") || !strcmp(machine, "dorodon:dorodon");
}

static void lb_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr);
	rbx_gfx_free(&s_spr16);
	rbx_gfx_free(&s_spr8);
	free(s_snap);
	s_snap = NULL;
	free(s_ops);
	s_ops = NULL;
}

// MAME compute_resistor_weights(0, 255, -1.0, 2, { 470, 220 }, w, 470, 0, ...) for one network (all three alike)
static void resistor_weights(double w[2])
{
	static const double r[2] = { 470, 220 };
	double sum = 0;
	for (int n = 0; n < 2; n++) {
		double r0 = 1.0 / 470, r1 = 1.0 / 1e12;
		for (int j = 0; j < 2; j++) {
			if (j == n)
				r1 += 1.0 / r[j];
			else
				r0 += 1.0 / r[j];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		double v = 255.0 * r0 / (r1 + r0);
		w[n] = v < 0 ? 0 : v > 255 ? 255 : v;
		sum += w[n];
	}
	for (int n = 0; n < 2; n++)
		w[n] *= 255.0 / sum;
}

static void palette_init(const uint8_t *prom)
{
	double w[2];
	resistor_weights(w);
	uint32_t rgb[32];
	for (int i = 0; i < 32; i++) {
		const uint8_t c = (uint8_t)~prom[i];
		const int r = (int)(w[0] * (c & 1) + w[1] * ((c >> 5) & 1) + 0.5);
		const int g = (int)(w[0] * ((c >> 2) & 1) + w[1] * ((c >> 6) & 1) + 0.5);
		const int bb = (int)(w[0] * ((c >> 4) & 1) + w[1] * ((c >> 7) & 1) + 0.5);
		rgb[i] = (uint32_t)(r << 16 | g << 8 | bb);
	}
	for (int i = 0; i < 32; i++)
		s_pens[i] = rgb[((i << 3) & 0x18) | ((i >> 2) & 7)];
	for (int i = 0; i < 32; i++) {
		const uint8_t lo = prom[0x20 + i] & 0x0f, hi = prom[0x20 + i] >> 4;
		// (bitswap<4>(v, 0, 1, 2, 3): the nibble reversed)
		const uint8_t rl = (uint8_t)((lo & 1) << 3 | (lo & 2) << 1 | (lo & 4) >> 1 | (lo & 8) >> 3);
		const uint8_t rh = (uint8_t)((hi & 1) << 3 | (hi & 2) << 1 | (hi & 4) >> 1 | (hi & 8) >> 3);
		s_pens[0x20 + i] = rgb[rl];
		s_pens[0x40 + i] = rgb[rh];
	}
}

static int lb_init(const rbx_game *g)
{
	const int dorodon = !strcmp(g->machine, "dorodon:dorodon");
	uint32_t rs = 0, g1s = 0, g2s = 0, ps = 0;
	s_rom = rbx_region("maincpu", &rs);
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *g2 = rbx_region("gfx2", &g2s), *prom = rbx_region("proms", &ps);
	if (!s_rom || rs < 0x6000 || !g1 || g1s < 0x2000 || !g2 || g2s < 0x2000 || !prom || ps < 0x40) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_ops = NULL;
	if (dorodon) {   // (init_dorodon: the opcodes through the user1 table, two nibble PROMs)
		uint32_t hs = 0, ls = 0;
		const uint8_t *hi = rbx_region("user1:nib_high", &hs), *lo = rbx_region("user1:nib_low", &ls);
		s_ops = malloc(0x10000);
		if (!hi || !lo || hs < 0x100 || ls < 0x100 || !s_ops) {
			rbx_fail("%s: ROM regions missing", g->set);
			free(s_ops);
			s_ops = NULL;
			return -1;
		}
		memcpy(s_ops, s_rom, 0x10000 <= rs ? 0x10000 : rs);
		for (int i = 0; i < 0x6000; i++) {
			const uint8_t v = s_rom[i];
			s_ops[i] = (uint8_t)((hi[v] & 0x0f) << 4 | (lo[v] & 0x0f));
		}
	}
	palette_init(prom);
	{
		static const uint32_t cp[2] = { 0, 512 * 64 };
		static const uint32_t cx[8] = { 7, 6, 5, 4, 3, 2, 1, 0 }, cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sp[2] = { 1, 0 };
		static const uint32_t sx[16] = { 0, 2, 4, 6, 8, 10, 12, 14, 128, 130, 132, 134, 136, 138, 140, 142 };
		static const uint32_t sy[16] = { 368, 352, 336, 320, 304, 288, 272, 256, 112, 96, 80, 64, 48, 32, 16, 0 };
		static const uint32_t s8x[8] = { 0, 2, 4, 6, 8, 10, 12, 14 }, s8y[8] = { 112, 96, 80, 64, 48, 32, 16, 0 };
		const rbx_gfx_layout lc = { 8, 8, 2, cp, cx, cy, 64 }, l16 = { 16, 16, 2, sp, sx, sy, 512 },
		                     l8 = { 8, 8, 2, sp, s8x, s8y, 128 };
		// (512 characters with the planes 0x1000 bytes apart: decoded from the first half)
		if (rbx_gfx_decode(&s_chr, &lc, g1, 0x1000) || rbx_gfx_decode(&s_spr16, &l16, g2, 0x2000) ||
		    rbx_gfx_decode(&s_spr8, &l8, g2, 0x2000)) {
			rbx_fail("%s: out of memory", g->set);
			lb_exit();
			return -1;
		}
	}
	s_in0 = rbx_port_find("IN0");
	s_in1 = rbx_port_find("IN1");
	s_in2 = rbx_port_find("IN2");
	s_dsw0 = rbx_port_find("DSW0");
	s_dsw1 = rbx_port_find("DSW1");
	s_coin = rbx_port_find("COIN");
	s_c1 = rbx_port_find("CONTP1");
	s_c2 = rbx_port_find("CONTP2");
	s_ladybug_ctl = s_c1 >= 0 && s_c2 >= 0;
	for (int i = 0; i < 2; i++)   // (0.5 each)
		sn76496_init(&s_sn[i], CPU_HZ, SN76489_CONFIG, 128, SN_DIV, 0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(sn76496_rate(&s_sn[0])) || rbx_video_setup(VIS_W, VIS_H, 0x60)) {
		rbx_fail("%s: out of memory", g->set);
		lb_exit();
		return -1;
	}
	lb_reset();
	return 0;
}

static int lb_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "ladybug", &b, (uint32_t)offsetof(struct ladybug_state, state_end));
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

static int lb_save(void *ctx) { return lb_state_io(ctx, 0); }
static int lb_load(void *ctx) { return lb_state_io(ctx, 1); }

const rbx_driver rbx_drv_ladybug = { "Universal Lady Bug", lb_init, lb_exit, lb_reset, lb_frame, lb_save, lb_load,
                                     lb_supported, lb_render, NULL };
