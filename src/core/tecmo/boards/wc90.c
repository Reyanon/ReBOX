/*  Tecmo World Cup '90. Ported from MAME 0.289 src/mame/tecmo/wc90.cpp (BSD-3-Clause, copyright-holders: Ernesto
    Corvi) and src/mame/shared/tecmo_spr.cpp draw_wc90_sprites (BSD-3-Clause, copyright-holders: David Haywood).
    Tecmo 6303A + 6303B: a Z80 at 8 MHz with the inputs and three layers (two 1024x512 of 16x16 tiles, a 512x256 text
    layer, each with its own scroll), a Z80 at 8 MHz with the sprites and the palette (1024 entries of xBRG 444,
    big-endian), the two sharing f800-fbff and each with a 2 KB window on its banked ROM; a 4 MHz Z80 with a YM2608 (IRQ
    wired), the sound latch's pending flag on its NMI line until read. Both main CPUs' IRQ at vblank (HOLD_LINE). Also
    the trackball set (wc90t: plain 3-bit tile banks) and Pac-Man on this board (pac90: sprites 16 lines down).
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

#define CPU_HZ 8000000
#define SND_HZ 4000000
#define YM_HZ 8000000
#define FPS_MHZ 59170
#define VTOTAL 256
#define VBSTART 240
#define VBEND 16
#define VIS_H (VBSTART - VBEND)
#define VIS_W 256

static uint8_t *s_rom, *s_subrom, *s_srom;
static uint32_t s_rom_size, s_subrom_size, s_srom_size;
static rbx_gfx s_chr, s_fgt, s_bgt, s_spr;
static z80 s_m, s_sub, s_s;
static int s_port[5];   // P1 P2 SYSTEM DSW1 DSW2
static int s_track, s_spr_yoff;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct wc_state {
	uint8_t ram[0x2000], fg[0x1000], ramb[0x1000], bg[0x1000], ramd[0x1000], tx[0x1000], share[0x400];
	uint8_t subram[0x1000], spr[0x800], subram2[0x800], pal[0x800], sram[0x800];
	uint8_t scroll[3][4];   // (per layer: y lo, y hi, x lo, x hi; 0 text, 1 fg, 2 bg)
	uint8_t bank, subbank, latch, latch_pending;
	uint8_t irq_m, irq_sub;
	int ym_irq;   // (read live by z80_run)
	uint64_t frac_m, frac_s, frac_ym;
	int64_t mclk, sclk;
	uint8_t state_end;
} *s_t;   // (allocated at init, ADR-040)
#define t (*s_t)

static struct {
	uint8_t fg[0x1000], bg[0x1000], tx[0x1000], spr[0x800], pal[0x800];
	uint8_t scroll[3][4];
} *s_snap;
static uint8_t *s_pri;   // (VIS_W x VIS_H, MAME's screen priority bitmap)

// ---- main ----
// the CPUs' direct-read pages (NULL: through the handlers)
static uint8_t *s_mmap[256], *s_submap[256], *s_sndmap[256];
static void bank_maps(void)
{
	for (int p = 0; p < 8; p++) {
		s_mmap[0xf0 + p] = s_rom + 0x10000 + (uint32_t)t.bank * 0x800 + p * 256;
		s_submap[0xf0 + p] = s_subrom + 0x10000 + (uint32_t)t.subbank * 0x800 + p * 256;
	}
}
static void wc_maps(void)
{
	memset(s_mmap, 0, sizeof(s_mmap));
	memset(s_submap, 0, sizeof(s_submap));
	memset(s_sndmap, 0, sizeof(s_sndmap));
	for (int p = 0; p < 0x80; p++) s_mmap[p] = s_rom + p * 256;
	for (int p = 0; p < 0x20; p++) s_mmap[0x80 + p] = t.ram + p * 256;
	for (int p = 0; p < 0x10; p++) {
		s_mmap[0xa0 + p] = t.fg + p * 256;
		s_mmap[0xb0 + p] = t.ramb + p * 256;
		s_mmap[0xc0 + p] = t.bg + p * 256;
		s_mmap[0xd0 + p] = t.ramd + p * 256;
		s_mmap[0xe0 + p] = t.tx + p * 256;
		s_submap[0xc0 + p] = t.subram + p * 256;
	}
	for (int p = 0; p < 4; p++) {
		s_mmap[0xf8 + p] = t.share + p * 256;
		s_submap[0xf8 + p] = t.share + p * 256;
	}
	for (int p = 0; p < 0xc0; p++) s_submap[p] = s_subrom + p * 256;
	for (int p = 0; p < 8; p++) {
		s_submap[0xd0 + p] = t.spr + p * 256;
		s_submap[0xd8 + p] = t.subram2 + p * 256;
		s_submap[0xe0 + p] = t.pal + p * 256;
		s_sndmap[0xf0 + p] = t.sram + p * 256;
	}
	for (int p = 0; p < 0xc0 && (uint32_t)p * 256 + 256 <= s_srom_size; p++) s_sndmap[p] = s_srom + p * 256;
	bank_maps();
	s_m.read_map = (const uint8_t *const *)s_mmap;
	s_sub.read_map = (const uint8_t *const *)s_submap;
	s_s.read_map = (const uint8_t *const *)s_sndmap;
}

static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_rom[a];
	if (a < 0xa000) return t.ram[a & 0x1fff];
	if (a < 0xb000) return t.fg[a & 0xfff];
	if (a < 0xc000) return t.ramb[a & 0xfff];
	if (a < 0xd000) return t.bg[a & 0xfff];
	if (a < 0xe000) return t.ramd[a & 0xfff];
	if (a < 0xf000) return t.tx[a & 0xfff];
	if (a < 0xf800) return s_rom[0x10000 + (uint32_t)t.bank * 0x800 + (a & 0x7ff)];
	if (a < 0xfc00) return t.share[a & 0x3ff];
	switch (a) {
	case 0xfc00: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xfc02: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xfc05: return (uint8_t)rbx_port_read(s_port[2]);
	case 0xfc06: return (uint8_t)rbx_port_read(s_port[3]);
	case 0xfc07: return (uint8_t)rbx_port_read(s_port[4]);
	default: return 0;
	}
}

static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0xa000) { t.ram[a & 0x1fff] = v; return; }
	if (a < 0xb000) { t.fg[a & 0xfff] = v; return; }
	if (a < 0xc000) { t.ramb[a & 0xfff] = v; return; }
	if (a < 0xd000) { t.bg[a & 0xfff] = v; return; }
	if (a < 0xe000) { t.ramd[a & 0xfff] = v; return; }
	if (a < 0xf000) { t.tx[a & 0xfff] = v; return; }
	if (a < 0xf800) return;
	if (a < 0xfc00) { t.share[a & 0x3ff] = v; return; }
	switch (a) {
	case 0xfc02: case 0xfc03: case 0xfc06: case 0xfc07:   // (scroll y lo / hi, x lo / hi: text, fg, bg)
	case 0xfc22: case 0xfc23: case 0xfc26: case 0xfc27:
	case 0xfc42: case 0xfc43: case 0xfc46: case 0xfc47:
		t.scroll[(a >> 5) & 3][((a & 4) >> 1) | (a & 1)] = v;
		break;
	case 0xfcc0:   // (the sound latch: its pending flag on the sound CPU's NMI line)
		t.latch = v;
		if (!t.latch_pending) {
			t.latch_pending = 1;
			z80_gen_nmi(&s_s);
		}
		break;
	case 0xfce0: t.bank = v >> 3; bank_maps(); break;
	default: break;
	}
}

// ---- sub ----
static uint8_t sub_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return s_subrom[a];
	if (a < 0xd000) return t.subram[a & 0xfff];
	if (a < 0xd800) return t.spr[a & 0x7ff];
	if (a < 0xe000) return t.subram2[a & 0x7ff];
	if (a < 0xe800) return t.pal[a & 0x7ff];
	if (a < 0xf000) return 0;
	if (a < 0xf800) return s_subrom[0x10000 + (uint32_t)t.subbank * 0x800 + (a & 0x7ff)];
	if (a < 0xfc00) return t.share[a & 0x3ff];
	return 0;
}

static void sub_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xd000) { t.subram[a & 0xfff] = v; return; }
	if (a < 0xd800) { t.spr[a & 0x7ff] = v; return; }
	if (a < 0xe000) { t.subram2[a & 0x7ff] = v; return; }
	if (a < 0xe800) { t.pal[a & 0x7ff] = v; return; }
	if (a < 0xf800) return;
	if (a < 0xfc00) { t.share[a & 0x3ff] = v; return; }
	if (a == 0xfc00) { t.subbank = v >> 3; bank_maps(); }
}

// ---- sound ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0xf000 && a < 0xf800) return t.sram[a & 0x7ff];
	if (a >= 0xf800 && a < 0xf804) return rbx_ym_read(0, a & 3);
	if (a == 0xfc10) {
		t.latch_pending = 0;
		return t.latch;
	}
	return 0;
}

static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf000 && a < 0xf800) { t.sram[a & 0x7ff] = v; return; }
	if (a >= 0xf800 && a < 0xf804) rbx_ym_write(0, a & 3, v);
}

static void ym_irq(int state) { t.ym_irq = state != 0; }

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)
{
	const unsigned v = (unsigned)pal[i * 2] << 8 | pal[i * 2 + 1];   // (xBRG 444, big-endian)
	const unsigned bl = (v >> 8) & 15, r = (v >> 4) & 15, g = v & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

// a 64x32 map of 16x16 tiles (attributes at 0, codes at 0x800)
static void draw_16(const uint8_t *vram, const uint8_t *sc, const rbx_gfx *gfx, int pen_base, int opaque, uint8_t pri,
                    uint16_t *bm, int pitch)
{
	const int sx = sc[2] + 256 * sc[3], sy = sc[0] + 256 * sc[1];
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = (y + sy) & 511;
		uint16_t *d = bm + (y - VBEND) * pitch;
		uint8_t *p = s_pri + (y - VBEND) * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = (x + sx) & 1023;
			const int ti = (ly >> 4) * 64 + (lx >> 4);
			const uint8_t attr = vram[ti];
			const uint32_t code = vram[ti + 0x800] +
			                      256u * (s_track ? (attr & 7u) : (attr & 3u) + ((attr >> 1) & 4u));
			const uint8_t pen = gfx->pix[(size_t)rbx_wrap(code, gfx->count) * 256 + (ly & 15) * 16 + (lx & 15)];
			if (pen || opaque) {
				d[x] = (uint16_t)(pen_base + (attr >> 4) * 16 + pen);
				p[x] |= pri;
			}
		}
	}
}

static void draw_tx(uint16_t *bm, int pitch)
{
	const uint8_t *sc = s_snap->scroll[0];
	const int sx = sc[2] + 256 * sc[3], sy = sc[0] + 256 * sc[1];
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = (y + sy) & 255;
		uint16_t *d = bm + (y - VBEND) * pitch;
		uint8_t *p = s_pri + (y - VBEND) * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = (x + sx) & 511;
			const int ti = (ly >> 3) * 64 + (lx >> 3);
			const uint8_t attr = s_snap->tx[ti];
			const uint32_t code = s_snap->tx[ti + 0x800] | (uint32_t)(attr & 0x07) << 8;
			const uint8_t pen = s_chr.pix[(size_t)rbx_wrap(code, s_chr.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (pen) {
				d[x] = (uint16_t)(256 + (attr >> 4) * 16 + pen);
				p[x] |= 4;
			}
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

// gfx prio_transpen: drawn where the priority bitmap's value is not in pmask (its bit 31 always set: an earlier
// sprite's pixel stays in front), the value then 31 under every opaque pixel, drawn or not
static void put8(uint32_t code, int color, int fx, int fy, int sx, int sy, uint32_t pmask, uint16_t *bm, int pitch)
{
	const uint8_t *src = s_spr.pix + (size_t)rbx_wrap(code, s_spr.count) * 64;
	pmask |= 1u << 31;
	for (int y = 0; y < 8; y++) {
		const int dy = sy + y;
		if (dy < VBEND || dy >= VBSTART) continue;
		const uint8_t *row = src + (fy ? 7 - y : y) * 8;
		uint16_t *d = bm + (dy - VBEND) * pitch;
		uint8_t *p = s_pri + (dy - VBEND) * VIS_W;
		for (int x = 0; x < 8; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx >= VIS_W) continue;
			const uint8_t c = row[fx ? 7 - x : x];
			if (c) {
				if (!((pmask >> (p[dx] & 31)) & 1))
					d[dx] = (uint16_t)(color * 16 + c);
				p[dx] = 31;
			}
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	const uint8_t *sr = s_snap->spr;
	for (int offs = 0x800 - 16; offs >= 0; offs -= 16) {
		const uint8_t bank = sr[offs];
		if (!(bank & 4))
			continue;
		uint32_t pmask;
		switch (bank >> 4) {   // (pri_cb)
		case 0: pmask = 0; break;
		case 1: pmask = 0xf0f0; break;              // GFX_PMASK_4
		case 2: pmask = 0xf0f0 | 0xcccc; break;     // GFX_PMASK_4 | GFX_PMASK_2
		default: pmask = 0xffffffffu; break;
		}
		const uint32_t code = sr[offs + 2] + ((uint32_t)sr[offs + 3] << 8);
		int xpos = sr[offs + 8] + ((sr[offs + 9] & 3) << 8);
		int ypos = (sr[offs + 6] + s_spr_yoff) & 0xff;
		ypos -= (sr[offs + 7] & 1) << 8;
		if (xpos >= 0x300) xpos -= 0x400;
		const uint8_t flags = sr[offs + 4];
		const int sizex = 1 << (flags & 3), sizey = 1 << ((flags >> 2) & 3);
		const int fx = bank & 1, fy = (bank >> 1) & 1;
		const int color = (flags >> 4) & 15;
		for (int y = 0; y < sizey; y++)
			for (int x = 0; x < sizex; x++) {
				const int sx = xpos + 8 * (fx ? sizex - 1 - x : x);
				const int sy = ypos + 8 * (fy ? sizey - 1 - y : y);
				put8(code + s_layout[y][x], color, fx, fy, sx, sy, pmask, bm, pitch);
			}
	}
}

static void wc_render(void)
{
	for (int i = 0; i < 1024; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	memset(s_pri, 0, VIS_W * VIS_H);
	draw_16(s_snap->bg, s_snap->scroll[2], &s_bgt, 768, 1, 1, bm, pitch);
	draw_16(s_snap->fg, s_snap->scroll[1], &s_fgt, 512, 0, 2, bm, pitch);
	draw_tx(bm, pitch);
	draw_sprites(bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, t.fg, sizeof(t.fg));
	memcpy(s_snap->bg, t.bg, sizeof(t.bg));
	memcpy(s_snap->tx, t.tx, sizeof(t.tx));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	memcpy(s_snap->scroll, t.scroll, sizeof(t.scroll));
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

static void wc_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int i = 0; i < VTOTAL; i++) {
		const int c = rbx_line_cycles(&t.frac_m, CPU_HZ, FPS_MHZ, VTOTAL);
		t.mclk += c;
		t.sclk += rbx_line_cycles(&t.frac_s, SND_HZ, FPS_MHZ, VTOTAL);
		const int64_t half = t.mclk - c / 2;   // (half lines: the shared RAM)
		run_cpu(&s_m, half, &t.irq_m, 1);
		run_cpu(&s_sub, half, &t.irq_sub, 1);
		run_cpu(&s_m, t.mclk, &t.irq_m, 1);
		run_cpu(&s_sub, t.mclk, &t.irq_sub, 1);
		if ((long)(s_s.cyc - (unsigned long)t.sclk) < 0)
			z80_run(&s_s, (unsigned long)t.sclk, &t.ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t.frac_ym, YM_HZ, FPS_MHZ, VTOTAL);
		if (s_mix_n + 32 > s_mix_cap)
			continue;
		memset(s_mix + s_mix_n, 0, 32 * sizeof(int32_t));
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, 32);
	}
	vblank_capture();
	hold_irq(&s_m, &t.irq_m);
	hold_irq(&s_sub, &t.irq_sub);
	rbx_ym_async_take(0, s_mix, s_mix_n);   // (the YM2608's samples made on the worker, ADR-357)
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

static void wc_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	cpu_setup(&s_m, 0);
	cpu_setup(&s_sub, 1);
	cpu_setup(&s_s, 2);
	wc_maps();
	rbx_ym_reset(0);
	s_mix_n = 0;
}

static int wc_supported(const char *m) { return !strcmp(m, "wc90") || !strcmp(m, "wc90t") || !strcmp(m, "pac90"); }

static void wc_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_chr); rbx_gfx_free(&s_fgt); rbx_gfx_free(&s_bgt); rbx_gfx_free(&s_spr);
	free(s_snap); s_snap = NULL;
	free(s_pri); s_pri = NULL;
	free(s_mix); s_mix = NULL;
	free(s_t); s_t = NULL;
}

// gfx_8x8x4_packed_msb / gfx_8x8x4_row_2x2_group_packed_msb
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

static int wc_init(const rbx_game *g)
{
	uint32_t cs = 0, fs = 0, bs = 0, ss = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_subrom = rbx_region("sub", &s_subrom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	const uint8_t *c = rbx_region("chars", &cs), *fg = rbx_region("tiles1_2", &fs), *bg = rbx_region("tiles3_4", &bs),
	              *sp = rbx_region("sprites", &ss);
	if (!s_rom || s_rom_size < 0x20000 || !s_subrom || s_subrom_size < 0x20000 || !s_srom || !c || !fg || !bg || !sp) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_track = !strcmp(g->machine, "wc90t");
	s_spr_yoff = !strcmp(g->machine, "pac90") ? 16 : 0;
	s_snap = calloc(1, sizeof(*s_snap));
	s_t = calloc(1, sizeof(*s_t));
	s_pri = calloc(VIS_W * VIS_H, 1);
	if (!s_snap || !s_t || !s_pri || decode(&s_chr, 0, c, cs) || decode(&s_fgt, 1, fg, fs) || decode(&s_bgt, 1, bg, bs) ||
	    decode(&s_spr, 0, sp, ss)) {
		rbx_fail("%s: out of memory", g->set);
		wc_exit();
		return -1;
	}
	static const char *const tags[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2608;
	yc.clock = YM_HZ;
	yc.irq = ym_irq;
	yc.adpcma = rbx_region_opt("ymsnd:internal", &yc.adpcma_size);
	yc.adpcmb = rbx_region_opt("ymsnd", &yc.adpcmb_size);
	yc.gain[0] = 192;              // routes: SSG 0.75, FM 0.5 / 0.5 (to mono)
	yc.gain[1] = yc.gain[2] = 128;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		wc_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 1024)) {
		rbx_fail("%s: out of memory", g->set);
		wc_exit();
		return -1;
	}
	wc_reset();
	return 0;
}

static int wc_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "wc", &t, (uint32_t)offsetof(struct wc_state, state_end));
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
	if (!rc && load)
		wc_maps();
	return rc ? -1 : 0;
}
static int wc_save(void *ctx) { return wc_state(ctx, 0); }
static int wc_load(void *ctx) { return wc_state(ctx, 1); }

const rbx_driver rbx_drv_wc90 = { "Tecmo World Cup '90", wc_init, wc_exit, wc_reset, wc_frame, wc_save, wc_load,
                                  wc_supported, wc_render, NULL };
