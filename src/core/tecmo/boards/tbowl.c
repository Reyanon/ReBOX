/*  Tecmo Bowl. Ported from MAME 0.289 src/mame/tecmo/tbowl.cpp (BSD-3-Clause, copyright-holders: David Haywood) and
    src/mame/shared/tecmo_spr.cpp tbowl_draw_sprites (BSD-3-Clause, copyright-holders: David Haywood).
    Board B: a Z80 at 8 MHz with the inputs, two 2048x512 layers of 16x16 tiles and a 512x256 text layer; board C: a Z80
    at 8 MHz with the sprites and the palette (2048 entries of xBRG 444, big-endian), the two sharing f800-fbff; board A:
    a 4 MHz Z80 with two YM3812 (the first's IRQ wired) and two MSM5205 fed from the ADPCM ROM, the sound latch's pending
    flag on its NMI line until acknowledged. Two 256x224 monitors side by side (the right one 256 pixels further along
    the layers). Both main CPUs' IRQ at vblank (HOLD_LINE); board C's fc02 pulses board B's NMI.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/msm5205u.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 8000000
#define SND_HZ 4000000
#define FPS_MHZ 60000
#define VTOTAL 256
#define VBSTART 240
#define VBEND 16
#define VIS_H (VBSTART - VBEND)
#define VIS_W 512

static uint8_t *s_rom, *s_subrom, *s_srom, *s_adpcm;
static uint32_t s_rom_size, s_subrom_size, s_srom_size, s_adpcm_size;
static rbx_gfx s_chr, s_bgt, s_spr;
static z80 s_m, s_sub, s_s;
static msm5205u_t s_msm[2];
static int s_port[8];   // P1 P2 P3 P4 SYSTEM DSW1 DSW2 DSW3
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct tb_state {
	uint8_t ram[0x2000], bg[2][0x2000], tx[0x1000], share[0x400];
	uint8_t subram[0x1800], spr[0x800], pal[0x1000], sram[0x800];
	uint16_t bgx[2], bgy[2], adpcm_pos[2];
	uint32_t adpcm_end[2];
	int16_t adpcm_data[2];
	uint8_t bank, subbank, latch, latch_pending, adpcm_vol[2];
	uint8_t irq_m, irq_sub;
	int ym_irq;   // (read live by z80_run: the YM's IRQ falls during the sound CPU's run)
	uint64_t frac_m, frac_s, frac_ym;
	int64_t mclk, sclk;
	uint8_t state_end;
} *s_t;   // (43 KB: allocated at init, ADR-040)
#define t (*s_t)

static struct {
	uint8_t bg[2][0x2000], tx[0x1000], spr[0x800], pal[0x800];
	uint16_t bgx[2], bgy[2];
} *s_snap;

// ---- board B (main) ----
static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_rom[a];
	if (a < 0xa000) return t.ram[a & 0x1fff];
	if (a < 0xc000) return t.bg[1][a & 0x1fff];
	if (a < 0xe000) return t.bg[0][a & 0x1fff];
	if (a < 0xf000) return t.tx[a & 0xfff];
	if (a < 0xf800) return s_rom[0x10000 + (uint32_t)t.bank * 0x800 + (a & 0x7ff)];
	if (a < 0xfc00) return t.share[a & 0x3ff];
	switch (a) {
	case 0xfc00: case 0xfc01: case 0xfc02: case 0xfc03: return (uint8_t)rbx_port_read(s_port[a & 3]);
	case 0xfc07: return (uint8_t)rbx_port_read(s_port[4]);
	case 0xfc08: return (uint8_t)rbx_port_read(s_port[5]);
	case 0xfc09: return (uint8_t)rbx_port_read(s_port[6]);
	case 0xfc0a: return (uint8_t)rbx_port_read(s_port[7]);
	default: return 0;
	}
}

static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0xa000) { t.ram[a & 0x1fff] = v; return; }
	if (a < 0xc000) { t.bg[1][a & 0x1fff] = v; return; }
	if (a < 0xe000) { t.bg[0][a & 0x1fff] = v; return; }
	if (a < 0xf000) { t.tx[a & 0xfff] = v; return; }
	if (a < 0xf800) return;
	if (a < 0xfc00) { t.share[a & 0x3ff] = v; return; }
	switch (a) {
	case 0xfc00: t.bank = v >> 3; break;
	case 0xfc0d:   // (the sound latch: its pending flag on the sound CPU's NMI line)
		t.latch = v;
		if (!t.latch_pending) {
			t.latch_pending = 1;
			z80_gen_nmi(&s_s);
		}
		break;
	case 0xfc10: t.bgx[1] = (uint16_t)((t.bgx[1] & 0xff00) | v); break;
	case 0xfc11: t.bgx[1] = (uint16_t)((t.bgx[1] & 0x00ff) | v << 8); break;
	case 0xfc12: t.bgy[1] = (uint16_t)((t.bgy[1] & 0xff00) | v); break;
	case 0xfc13: t.bgy[1] = (uint16_t)((t.bgy[1] & 0x00ff) | v << 8); break;
	case 0xfc14: t.bgx[0] = (uint16_t)((t.bgx[0] & 0xff00) | v); break;
	case 0xfc15: t.bgx[0] = (uint16_t)((t.bgx[0] & 0x00ff) | v << 8); break;
	case 0xfc16: t.bgy[0] = (uint16_t)((t.bgy[0] & 0xff00) | v); break;
	case 0xfc17: t.bgy[0] = (uint16_t)((t.bgy[0] & 0x00ff) | v << 8); break;
	default: break;
	}
}

// ---- board C (sub) ----
static uint8_t sub_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return s_subrom[a];
	if (a < 0xd800) return t.subram[a - 0xc000];
	if (a < 0xe000) return t.spr[a & 0x7ff];
	if (a < 0xf000) return t.pal[a & 0xfff];
	if (a < 0xf800) return s_subrom[0x10000 + (uint32_t)t.subbank * 0x800 + (a & 0x7ff)];
	if (a < 0xfc00) return t.share[a & 0x3ff];
	return 0;
}

static void sub_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xd800) { t.subram[a - 0xc000] = v; return; }
	if (a < 0xe000) { t.spr[a & 0x7ff] = v; return; }
	if (a < 0xf000) { t.pal[a & 0xfff] = v; return; }
	if (a < 0xf800) return;
	if (a < 0xfc00) { t.share[a & 0x3ff] = v; return; }
	if (a == 0xfc00) t.subbank = v >> 3;
	else if (a == 0xfc02) z80_gen_nmi(&s_m);   // (trigger_nmi: a pulse)
}

// ---- board A (sound) ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0xc000 && a < 0xc800) return t.sram[a & 0x7ff];
	if (a == 0xe010) return t.latch;
	return 0;
}

static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800) { t.sram[a & 0x7ff] = v; return; }
	switch (a) {
	case 0xd000: case 0xd001: rbx_ym_write(0, a & 1, v); break;
	case 0xd800: case 0xd801: rbx_ym_write(1, a & 1, v); break;
	case 0xe000: case 0xe001: t.adpcm_end[a & 1] = (uint32_t)(v + 1) << 8; break;
	case 0xe002: case 0xe003:
		t.adpcm_pos[a & 1] = (uint16_t)(v << 8);
		msm5205u_reset_w(&s_msm[a & 1], 0);
		break;
	case 0xe004: case 0xe005: t.adpcm_vol[a & 1] = v & 127; break;
	case 0xe006: t.latch_pending = 0; break;
	default: break;
	}
}

static void ym_irq(int state) { t.ym_irq = state != 0; }

static void adpcm_int(msm5205u_t *m, void *user)
{
	const int w = (int)(intptr_t)user;
	if (t.adpcm_pos[w] >= t.adpcm_end[w] || t.adpcm_pos[w] >= s_adpcm_size / 2)
		msm5205u_reset_w(m, 1);
	else if (t.adpcm_data[w] != -1) {
		msm5205u_data_w(m, (uint8_t)(t.adpcm_data[w] & 0x0f));
		t.adpcm_data[w] = -1;
	} else {
		t.adpcm_data[w] = s_adpcm[0x10000 * (uint32_t)w + t.adpcm_pos[w]++];
		msm5205u_data_w(m, (uint8_t)(t.adpcm_data[w] >> 4));
	}
}

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)
{
	const unsigned v = (unsigned)pal[i * 2] << 8 | pal[i * 2 + 1];   // (xBRG 444, big-endian)
	const unsigned bl = (v >> 8) & 15, r = (v >> 4) & 15, g = v & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

// a 128x32 map of 16x16 tiles, pen 0 clear, over the monitor at x0 (its scroll + xs)
static void draw_bg(int which, int x0, int xs, uint16_t *bm, int pitch)
{
	const uint8_t *vram = s_snap->bg[which];
	const int sx = s_snap->bgx[which] + xs, sy = s_snap->bgy[which];
	const int pen_base = which ? 512 : 768;
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = (y + sy) & 511;
		uint16_t *d = bm + (y - VBEND) * pitch + x0;
		for (int x = 0; x < 256; x++) {
			const int lx = (x + sx) & 2047;
			const int ti = (ly >> 4) * 128 + (lx >> 4);
			const uint8_t attr = vram[ti + 0x1000];
			uint32_t code = vram[ti] | (uint32_t)(attr & 0x0f) << 8;
			if (which) code ^= 0x400;
			const uint8_t pen = s_bgt.pix[(size_t)(code % s_bgt.count) * 256 + (ly & 15) * 16 + (lx & 15)];
			if (pen)
				d[x] = (uint16_t)(pen_base + (attr >> 4) * 16 + pen);
		}
	}
}

static void draw_tx(int x0, int xs, uint16_t *bm, int pitch)
{
	for (int y = VBEND; y < VBSTART; y++) {
		uint16_t *d = bm + (y - VBEND) * pitch + x0;
		for (int x = 0; x < 256; x++) {
			const int lx = (x + xs) & 511;
			const int ti = (y >> 3) * 64 + (lx >> 3);
			const uint8_t attr = s_snap->tx[ti + 0x800];
			const uint32_t code = s_snap->tx[ti] | (uint32_t)(attr & 0x07) << 8;
			const uint8_t pen = s_chr.pix[(size_t)(code % s_chr.count) * 64 + (y & 7) * 8 + (lx & 7)];
			if (pen)
				d[x] = (uint16_t)(256 + (attr >> 4) * 16 + pen);
		}
	}
}

static const uint8_t s_layout[8][8] = {
	{ 0, 1, 4, 5, 16, 17, 20, 21 },
	{ 2, 3, 6, 7, 18, 19, 22, 23 },
	{ 8, 9, 12, 13, 24, 25, 28, 29 },
	{ 10, 11, 14, 15, 26, 27, 30, 31 },
	{ 32, 33, 36, 37, 48, 49, 52, 53 },
	{ 34, 35, 38, 39, 50, 51, 54, 55 },
	{ 40, 41, 44, 45, 56, 57, 60, 61 },
	{ 42, 43, 46, 47, 58, 59, 62, 63 }
};

static void put8(uint32_t code, int color, int fx, int sx, int sy, uint16_t *bm, int pitch, int x0)
{
	const uint8_t *src = s_spr.pix + (size_t)(code % s_spr.count) * 64;
	for (int y = 0; y < 8; y++) {
		const int dy = sy + y;
		if (dy < VBEND || dy >= VBSTART) continue;
		const uint8_t *row = src + y * 8;
		uint16_t *d = bm + (dy - VBEND) * pitch + x0;
		for (int x = 0; x < 8; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx > 255) continue;
			const uint8_t p = row[fx ? 7 - x : x];
			if (p) d[dx] = (uint16_t)(color * 16 + p);
		}
	}
}

static void draw_sprites(int x0, int xscroll, uint16_t *bm, int pitch)
{
	const uint8_t *sr = s_snap->spr;
	for (int offs = 0; offs < 0x800; offs += 8) {
		if (!(sr[offs] & 0x80))
			continue;
		const uint32_t code = sr[offs + 2] + ((uint32_t)sr[offs + 1] << 8);
		const int color = sr[offs + 3] & 0x1f;
		const int sizex = 1 << (sr[offs] & 3), sizey = 1 << ((sr[offs] & 0x0c) >> 2);
		const int fx = (sr[offs] >> 5) & 1;
		const int xpos = sr[offs + 6] + ((sr[offs + 4] & 3) << 8);
		const int ypos = sr[offs + 5] + ((sr[offs + 4] & 0x10) << 4);
		for (int y = 0; y < sizey; y++)
			for (int x = 0; x < sizex; x++) {
				const int sx = xpos + 8 * (fx ? sizex - 1 - x : x) - xscroll;
				const int sy = ypos + 8 * y;
				const uint32_t c = code + s_layout[y][x];
				put8(c, color, fx, sx, sy, bm, pitch, x0);           // (and the wraparound copies)
				put8(c, color, fx, sx, sy - 0x200, bm, pitch, x0);
				put8(c, color, fx, sx - 0x400, sy, bm, pitch, x0);
				put8(c, color, fx, sx - 0x400, sy - 0x200, bm, pitch, x0);
			}
	}
}

static void tb_render(void)
{
	for (int i = 0; i < 1024; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = 0x100;
	for (int s = 0; s < 2; s++) {   // (screen_update_left / right)
		const int x0 = s * 256, xs = s * 256;
		draw_bg(0, x0, xs, bm, pitch);
		draw_sprites(x0, xs, bm, pitch);
		draw_bg(1, x0, xs, bm, pitch);
		draw_tx(x0, xs, bm, pitch);
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bg, t.bg, sizeof(t.bg));
	memcpy(s_snap->tx, t.tx, sizeof(t.tx));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->pal, t.pal, sizeof(s_snap->pal));
	memcpy(s_snap->bgx, t.bgx, sizeof(t.bgx));
	memcpy(s_snap->bgy, t.bgy, sizeof(t.bgy));
	rbx_video_frame_done();
}

// ---- frame (from vblank start, as MAME's screen) ----
static void run_cpu(z80 *z, int64_t end, uint8_t *irq, int hold)
{
	const unsigned long e = (unsigned long)end;
	if ((long)(z->cyc - e) >= 0)
		return;
	int line = *irq;
	z80_run(z, e, &line, hold);
	*irq = (uint8_t)line;
}

static void hold_irq(z80 *z, uint8_t *irq)
{
	*irq = 1;
	z80_check_interrupts(z, 1);
	if (!z->int_pending) *irq = 0;
}

static void tb_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	const uint32_t rate = rbx_ym_rate(0);
	for (int i = 0; i < VTOTAL; i++) {
		const int c = rbx_line_cycles(&t.frac_m, CPU_HZ, FPS_MHZ, VTOTAL);
		t.mclk += c;
		t.sclk += rbx_line_cycles(&t.frac_s, SND_HZ, FPS_MHZ, VTOTAL);
		const int64_t half = t.mclk - c / 2;   // (half lines: board C's NMI pulses and the shared RAM)
		run_cpu(&s_m, half, &t.irq_m, 1);
		run_cpu(&s_sub, half, &t.irq_sub, 1);
		run_cpu(&s_m, t.mclk, &t.irq_m, 1);
		run_cpu(&s_sub, t.mclk, &t.irq_sub, 1);
		if ((long)(s_s.cyc - (unsigned long)t.sclk) < 0)
			z80_run(&s_s, (unsigned long)t.sclk, &t.ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t.frac_ym, SND_HZ, FPS_MHZ, VTOTAL);
		if (s_mix_n + 96 > s_mix_cap)
			continue;
		memset(s_mix + s_mix_n, 0, 96 * sizeof(int32_t));
		const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, 96);
		rbx_ym_advance(1, clocks, s_mix + s_mix_n, 96);
		for (int k = 0; k < 2; k++)   // (0.50, adpcm_vol_w)
			msm5205u_render(&s_msm[k], s_mix + s_mix_n, n, rate, 128 * t.adpcm_vol[k] / 127);
		s_mix_n += n;
	}
	vblank_capture();
	hold_irq(&s_m, &t.irq_m);
	hold_irq(&s_sub, &t.irq_sub);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z, int which)
{
	z80_init(z);
	z->read_byte = which == 0 ? m_rd : which == 1 ? sub_rd : s_rd;
	z->write_byte = which == 0 ? m_wr : which == 1 ? sub_wr : s_wr;
	z->port_in = NULL;
	z->port_out = NULL;
	z->userdata = NULL;
	z->int_data = 0xff;
}

static void tb_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	t.adpcm_data[0] = t.adpcm_data[1] = -1;
	t.adpcm_vol[0] = t.adpcm_vol[1] = 127;   // (the MSMs' output gain 1.0 until adpcm_vol_w)
	cpu_setup(&s_m, 0);
	cpu_setup(&s_sub, 1);
	cpu_setup(&s_s, 2);
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	msm5205u_reset(&s_msm[0]);
	msm5205u_reset(&s_msm[1]);
	s_mix_n = 0;
}

static int tb_supported(const char *m) { (void)m; return 1; }

static void tb_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	rbx_gfx_free(&s_chr); rbx_gfx_free(&s_bgt); rbx_gfx_free(&s_spr);
	free(s_snap); s_snap = NULL;
	free(s_mix); s_mix = NULL;
	free(s_t); s_t = NULL;
}

static int decode(rbx_gfx *g, int size16, const uint8_t *rom, uint32_t len)
{
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xo[16], yo[16];
	for (int i = 0; i < 8; i++) {
		xo[i] = (uint32_t)i * 4; xo[i + 8] = 256u + (uint32_t)i * 4;
		yo[i] = (uint32_t)i * 32; yo[i + 8] = 512u + (uint32_t)i * 32;
	}
	const rbx_gfx_layout l = { size16 ? 16 : 8, size16 ? 16 : 8, 4, planes, xo, yo, size16 ? 1024u : 256u };
	return rbx_gfx_decode(g, &l, rom, len);
}

static int tb_init(const rbx_game *g)
{
	uint32_t cs = 0, bs = 0, ss = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_subrom = rbx_region("sub", &s_subrom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	s_adpcm = rbx_region("adpcm", &s_adpcm_size);
	const uint8_t *c = rbx_region("characters", &cs), *bg = rbx_region("bg_tiles", &bs), *sp = rbx_region("sprites", &ss);
	if (!s_rom || s_rom_size < 0x20000 || !s_subrom || s_subrom_size < 0x20000 || !s_srom || !s_adpcm ||
	    s_adpcm_size < 0x20000 || !c || !bg || !sp) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	s_t = calloc(1, sizeof(*s_t));
	if (!s_snap || !s_t || decode(&s_chr, 0, c, cs) || decode(&s_bgt, 1, bg, bs) || decode(&s_spr, 0, sp, ss)) {
		rbx_fail("%s: out of memory", g->set);
		tb_exit();
		return -1;
	}
	static const char *const tags[8] = { "P1", "P2", "P3", "P4", "SYSTEM", "DSW1", "DSW2", "DSW3" };
	for (int i = 0; i < 8; i++)
		s_port[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = SND_HZ;
	yc.gain[0] = 205;   // (0.80 each)
	yc.irq = ym_irq;
	int rc = rbx_ym_init(0, &yc);
	yc.irq = NULL;   // (the second's IRQ not wired)
	rc = rc || rbx_ym_init(1, &yc);
	if (rc) {
		rbx_fail("%s: out of memory", g->set);
		tb_exit();
		return -1;
	}
	for (int k = 0; k < 2; k++)
		msm5205u_init(&s_msm[k], 384000, MSM5205_S48_4B, adpcm_int, (void *)(intptr_t)k);
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 1024)) {
		rbx_fail("%s: out of memory", g->set);
		tb_exit();
		return -1;
	}
	rbx_video_set_screens(2);
	tb_reset();
	return 0;
}

static int tb_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "tb", &t, (uint32_t)offsetof(struct tb_state, state_end));
	z80 *zs[3] = { &s_m, &s_sub, &s_s };
	static const char *const tag[3] = { "main", "sub", "snd" };
	for (int i = 0; i < 3; i++) {
		z80 z = *zs[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			const z80 keep = *zs[i];
			z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
			z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
			*zs[i] = z;
		}
	}
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	rc |= rbx_state_io(ctx, "msm0", &s_msm[0], MSM5205_STATE_SIZE);
	rc |= rbx_state_io(ctx, "msm1", &s_msm[1], MSM5205_STATE_SIZE);
	return rc ? -1 : 0;
}
static int tb_save(void *ctx) { return tb_state(ctx, 0); }
static int tb_load(void *ctx) { return tb_state(ctx, 1); }

const rbx_driver rbx_drv_tbowl = { "Tecmo Bowl", tb_init, tb_exit, tb_reset, tb_frame, tb_save, tb_load,
                                   tb_supported, tb_render, NULL };
