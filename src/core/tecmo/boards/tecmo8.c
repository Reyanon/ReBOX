/*  Tecmo Rygar, Silk Worm, Gemini Wing and Back Fire. Ported from MAME 0.289 src/mame/tecmo/tecmo.cpp (BSD-3-Clause,
    copyright-holders: Nicola Salmoria) and src/mame/shared/tecmo_spr.cpp draw_sprites_8bit (BSD-3-Clause,
    copyright-holders: David Haywood).
    A Z80 at 6 MHz (Rygar) or 8 MHz, a 4 MHz Z80 with a YM3526 (Rygar) or YM3812 and an MSM5205 fed from the ADPCM ROM
    (the bootlegs and the Silk Worm prototype have none), the sound command's latch on its NMI until acknowledged.
    Two 512x256 layers of 16x16 tiles, a 32x32 text layer, 256 sprites of 8x8 to 64x64 behind the layers by their
    priority bits, 1024 colours of palette RAM (xBRG 444, big-endian). The main CPU's IRQ at vblank (HOLD_LINE).
    Not done: the watchdog (the games feed it).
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

#define HTOTAL 384
#define VTOTAL 264
#define VBSTART 240
#define VBEND 16
#define VIS_H (VBSTART - VBEND)

enum { VT_RYGAR, VT_SILKWORM, VT_GEMINI };
enum { SM_RYGAR, SM_GEMINIB, SM_GEMINI, SM_SILKWORMJ, SM_SILKWORMP };

static int s_vt, s_smap, s_msm_on;
static uint32_t s_main_hz, s_snd_hz, s_fps_mhz;
static uint8_t *s_rom, *s_srom, *s_adpcm;
static uint32_t s_rom_size, s_srom_size, s_adpcm_size;
static rbx_gfx s_tx, s_fgt, s_bgt, s_spr;
static z80 s_m, s_s;
static msm5205u_t s_msm;
static int s_port[8];      // JOY1 BUTTONS1 JOY2 BUTTONS2 SYS_0 SYS_1 SYS_2 SYS_3
static int s_dsw[2];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint8_t *s_pri;

static struct t8_state {
	uint8_t ram[0x1000], tx[0x800], fg[0x400], bg[0x400], spr[0x800], pal[0x800];
	uint8_t sram[0x800], sram2[0x80];
	uint8_t fgscroll[3], bgscroll[3], flip, bank, latch, latch_pending, irq_m;
	int ym_irq;   // (read live by z80_run: the YM's IRQ falls during the sound CPU's run)
	uint8_t adpcm_end, adpcm_toggle, adpcm_enabled, adpcm_vol;
	uint16_t adpcm_pos;
	uint64_t frac_m, frac_s, frac_ym;
	int64_t mclk, sclk;
	uint8_t state_end;
} t;

static struct {
	uint8_t tx[0x800], fg[0x400], bg[0x400], spr[0x800], pal[0x800], fgscroll[3], bgscroll[3], flip;
} *s_snap;

// ---- main CPU ----
static uint8_t dsw_nib(int which, int hi)
{
	const uint8_t v = (uint8_t)rbx_port_read(s_dsw[which]);
	return hi ? v >> 4 : v & 0x0f;
}

static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return s_rom[a];
	if (a < 0xe000) {
		if (s_vt == VT_SILKWORM) {
			if (a < 0xc400) return t.bg[a & 0x3ff];
			if (a < 0xc800) return t.fg[a & 0x3ff];
			if (a < 0xd000) return t.tx[a & 0x7ff];
			return t.ram[a & 0xfff];
		}
		if (a < 0xd000) return t.ram[a & 0xfff];
		if (a < 0xd800) return t.tx[a & 0x7ff];
		if (a < 0xdc00) return t.fg[a & 0x3ff];
		return t.bg[a & 0x3ff];
	}
	if (a < 0xe800) return s_vt == VT_GEMINI ? t.pal[a & 0x7ff] : t.spr[a & 0x7ff];
	if (a < 0xf000) return s_vt == VT_GEMINI ? t.spr[a & 0x7ff] : t.pal[a & 0x7ff];
	if (a < 0xf800) return s_rom[0x10000 + (uint32_t)t.bank * 0x800 + (a & 0x7ff)];
	// (the ports define four bits; MAME reads the others as 0)
	switch (a) {
	case 0xf800: case 0xf801: case 0xf802: case 0xf803: case 0xf804: case 0xf805:
		return (uint8_t)(rbx_port_read(s_port[a - 0xf800]) & 0x0f);
	case 0xf806: return dsw_nib(0, 0);
	case 0xf807: return dsw_nib(0, 1);
	case 0xf808: return dsw_nib(1, 0);
	case 0xf809: return dsw_nib(1, 1);
	case 0xf80e: return s_vt == VT_SILKWORM ? (uint8_t)(rbx_port_read(s_port[7]) & 0x0f) : 0;
	case 0xf80f: return (uint8_t)(rbx_port_read(s_port[6]) & 0x0f);
	default: return 0;
	}
}

static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xe000) {
		if (s_vt == VT_SILKWORM) {
			if (a < 0xc400) t.bg[a & 0x3ff] = v;
			else if (a < 0xc800) t.fg[a & 0x3ff] = v;
			else if (a < 0xd000) t.tx[a & 0x7ff] = v;
			else t.ram[a & 0xfff] = v;
			return;
		}
		if (a < 0xd000) t.ram[a & 0xfff] = v;
		else if (a < 0xd800) t.tx[a & 0x7ff] = v;
		else if (a < 0xdc00) t.fg[a & 0x3ff] = v;
		else t.bg[a & 0x3ff] = v;
		return;
	}
	if (a < 0xe800) { if (s_vt == VT_GEMINI) t.pal[a & 0x7ff] = v; else t.spr[a & 0x7ff] = v; return; }
	if (a < 0xf000) { if (s_vt == VT_GEMINI) t.spr[a & 0x7ff] = v; else t.pal[a & 0x7ff] = v; return; }
	if (a < 0xf800) return;
	switch (a) {
	case 0xf800: case 0xf801: case 0xf802: t.fgscroll[a - 0xf800] = v; break;
	case 0xf803: case 0xf804: case 0xf805: t.bgscroll[a - 0xf803] = v; break;
	case 0xf806:   // (the sound latch: its pending flag on the sound CPU's NMI line)
		t.latch = v;
		if (!t.latch_pending) {
			t.latch_pending = 1;
			z80_gen_nmi(&s_s);
		}
		break;
	case 0xf807: t.flip = v & 1; break;
	case 0xf808: t.bank = v >> 3; break;
	default: break;
	}
}

// ---- sound CPU ----
static void adpcm_start_w(uint8_t v)
{
	t.adpcm_pos = (uint16_t)(v << 8);
	t.adpcm_toggle = 0;
	t.adpcm_enabled = 1;
	msm5205u_reset_w(&s_msm, 0);
}

static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	const uint32_t rom_end = s_smap == SM_RYGAR ? 0x4000 : 0x8000;
	if (a < rom_end) {
		if ((s_smap == SM_SILKWORMJ || s_smap == SM_SILKWORMP) && a >= 0x2000 && a < 0x2080)
			return t.sram2[a & 0x7f];
		return a < s_srom_size ? s_srom[a] : 0;
	}
	if (s_smap == SM_RYGAR) {
		if (a >= 0x4000 && a < 0x4800) return t.sram[a & 0x7ff];
		if (a == 0xc000) return t.latch;
		return 0;
	}
	if (a >= 0x8000 && a < 0x8800) return t.sram[a & 0x7ff];
	if (a == 0xc000) return t.latch;
	return 0;
}

static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_smap == SM_RYGAR) {
		if (a >= 0x4000 && a < 0x4800) t.sram[a & 0x7ff] = v;
		else if (a == 0x8000 || a == 0x8001) rbx_ym_write(0, a & 1, v);
		else if (a == 0xc000) adpcm_start_w(v);
		else if (a == 0xd000) t.adpcm_end = v;
		else if (a == 0xe000) t.adpcm_vol = v & 15;
		else if (a == 0xf000) t.latch_pending = 0;
		return;
	}
	if ((s_smap == SM_SILKWORMJ || s_smap == SM_SILKWORMP) && a >= 0x2000 && a < 0x2080) { t.sram2[a & 0x7f] = v; return; }
	if (a >= 0x8000 && a < 0x8800) { t.sram[a & 0x7ff] = v; return; }
	if (a == 0xa000 || a == 0xa001) { rbx_ym_write(0, a & 1, v); return; }
	if (a == 0xcc00) { t.latch_pending = 0; return; }
	if (!s_msm_on) return;
	if (a == 0xc000) adpcm_start_w(v);
	else if (a == 0xc400) t.adpcm_end = v;
	else if (a == 0xc800) t.adpcm_vol = v & 15;
}

static void ym_irq(int state) { t.ym_irq = state != 0; }

static void adpcm_int(msm5205u_t *m, void *user)
{
	(void)user;
	if (!t.adpcm_enabled)
		return;
	const uint8_t d = s_adpcm[t.adpcm_pos % s_adpcm_size];
	if (t.adpcm_toggle) {
		msm5205u_data_w(m, d & 0x0f);
		const uint8_t hi = (uint8_t)(t.adpcm_pos >> 8);
		t.adpcm_pos++;
		if ((t.adpcm_pos & 0xff) == 0 && hi == t.adpcm_end) {   // (the end checked with the low byte's carry)
			t.adpcm_enabled = 0;
			msm5205u_reset_w(m, 1);
		}
	} else
		msm5205u_data_w(m, d >> 4);
	t.adpcm_toggle ^= 1;
}

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)
{
	const unsigned v = (unsigned)pal[i * 2] << 8 | pal[i * 2 + 1];   // (xBRG 444, big-endian)
	const unsigned bl = (v >> 8) & 15, r = (v >> 4) & 15, g = v & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

// a 32x16 map of 16x16 tiles (scrolldx -48, 256 + 48), pen 0 clear; the priority buffer or'ed with pmark
static void draw_layer16(const uint8_t *vram, const rbx_gfx *g, int pen_base, const uint8_t *scroll, int fl,
                         uint8_t pmark, uint16_t *bm, int pitch)
{
	const int sx = scroll[0] + 256 * scroll[1], sy = scroll[2];
	const int gem = s_vt == VT_GEMINI;
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = fl ? 255 - ((y - sy) & 255) : (y + sy) & 255;
		uint16_t *d = bm + (y - VBEND) * pitch;
		uint8_t *p = s_pri + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fl ? 511 - ((x + 48 - sx) & 511) : (x + 48 + sx) & 511;
			const int ti = (ly >> 4) * 32 + (lx >> 4);
			const uint8_t attr = vram[ti + 0x200];
			uint32_t code;
			int color;
			if (gem) { code = vram[ti] + ((uint32_t)(attr & 0x70) << 4); color = attr & 0x0f; }
			else { code = vram[ti] + ((uint32_t)(attr & 0x07) << 8); color = attr >> 4; }
			const uint8_t pen = g->pix[(size_t)(code % g->count) * 256 + (ly & 15) * 16 + (lx & 15)];
			if (pen) {
				d[x] = (uint16_t)(pen_base + color * 16 + pen);
				p[x] |= pmark;
			}
		}
	}
}

static void draw_text(const uint8_t *vram, int fl, uint16_t *bm, int pitch)
{
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = fl ? 255 - y : y;
		uint16_t *d = bm + (y - VBEND) * pitch;
		uint8_t *p = s_pri + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fl ? 255 - x : x;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t attr = vram[ti + 0x400];
			const uint32_t code = vram[ti] + ((uint32_t)(attr & 0x03) << 8);
			const uint8_t pen = s_tx.pix[(size_t)(code % s_tx.count) * 64 + (ly & 7) * 8 + (lx & 7)];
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

static void draw_sprites(const uint8_t *sr, int fl, uint16_t *bm, int pitch)
{
	static const uint32_t pri_mask[4] = { 0, 0xf0, 0xf0 | 0xcc, 0xf0 | 0xcc | 0xaa };   // (pri_cb)
	for (int offs = 0x800 - 8; offs >= 0; offs -= 8) {
		const uint8_t bank = sr[offs];
		if (!(bank & 4))
			continue;
		const uint8_t flags = sr[offs + 3];
		const uint32_t pmask = pri_mask[flags >> 6];
		int size = sr[offs + 2] & 3;
		uint32_t code = s_vt != VT_RYGAR ? sr[offs + 1] + ((uint32_t)(bank & 0xf8) << 5)
		                                 : sr[offs + 1] + ((uint32_t)(bank & 0xf0) << 4);
		code &= ~((1u << (size * 2)) - 1);
		size = 1 << size;
		int xpos = sr[offs + 5] - ((flags & 0x10) << 4);
		int ypos = sr[offs + 4] - ((flags & 0x20) << 3);
		int fx = bank & 1, fy = (bank >> 1) & 1;
		if (fl) {
			xpos = 256 - 8 * size - xpos;
			ypos = 256 - 8 * size - ypos;
			fx = !fx;
			fy = !fy;
		}
		for (int y = 0; y < size; y++)
			for (int x = 0; x < size; x++) {
				const int sx = xpos + 8 * (fx ? size - 1 - x : x);
				const int sy = ypos + 8 * (fy ? size - 1 - y : y);
				rbx_gfx_prio_transpen(&s_spr, code + s_layout[y][x], (uint16_t)((flags & 15) * 16), fx, fy, sx,
				                      sy - VBEND, bm, s_pri, pitch, 256, VIS_H, pmask);
			}
	}
}

static void t8_render(void)
{
	for (int i = 0; i < 1024; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fl = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++)
			d[x] = 0x100;
		memset(s_pri + y * pitch, 0, 256);
	}
	draw_layer16(s_snap->bg, &s_bgt, 768, s_snap->bgscroll, fl, 1, bm, pitch);
	draw_layer16(s_snap->fg, &s_fgt, 512, s_snap->fgscroll, fl, 2, bm, pitch);
	draw_text(s_snap->tx, fl, bm, pitch);
	draw_sprites(s_snap->spr, fl, bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->tx, t.tx, sizeof(t.tx));
	memcpy(s_snap->fg, t.fg, sizeof(t.fg));
	memcpy(s_snap->bg, t.bg, sizeof(t.bg));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	memcpy(s_snap->fgscroll, t.fgscroll, 3);
	memcpy(s_snap->bgscroll, t.bgscroll, 3);
	s_snap->flip = t.flip;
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

static void t8_frame(void)
{
	rbx_audio.frame_mhz = s_fps_mhz;
	const uint32_t rate = rbx_ym_rate(0);
	for (int i = 0; i < VTOTAL; i++) {
		t.mclk += rbx_line_cycles(&t.frac_m, s_main_hz, s_fps_mhz, VTOTAL);
		t.sclk += rbx_line_cycles(&t.frac_s, s_snd_hz, s_fps_mhz, VTOTAL);
		run_cpu(&s_m, t.mclk, &t.irq_m, 1);
		if ((long)(s_s.cyc - (unsigned long)t.sclk) < 0)
			z80_run(&s_s, (unsigned long)t.sclk, &t.ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t.frac_ym, s_snd_hz, s_fps_mhz, VTOTAL);
		if (s_mix_n + 64 > s_mix_cap)
			continue;
		memset(s_mix + s_mix_n, 0, 64 * sizeof(int32_t));
		const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, 64);
		if (s_msm_on)
			msm5205u_render(&s_msm, s_mix + s_mix_n, n, rate, 128 * t.adpcm_vol / 15);   // (0.50, adpcm_vol_w)
		s_mix_n += n;
	}
	vblank_capture();
	t.irq_m = 1;   // (irq0_line_hold: taken before the next instruction, held until taken)
	z80_check_interrupts(&s_m, 1);
	if (!s_m.int_pending) t.irq_m = 0;
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z, int main)
{
	z80_init(z);
	z->read_byte = main ? m_rd : s_rd;
	z->write_byte = main ? m_wr : s_wr;
	z->port_in = NULL;
	z->port_out = NULL;
	z->userdata = NULL;
	z->int_data = 0xff;   // (the default vector: RST 38h)
}

static void t8_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	t.adpcm_vol = 15;   // (the MSM's output gain 1.0 until adpcm_vol_w)
	cpu_setup(&s_m, 1);
	cpu_setup(&s_s, 0);
	rbx_ym_reset(0);
	msm5205u_reset(&s_msm);
	s_mix_n = 0;
}

static int t8_supported(const char *m)
{
	(void)m;
	return 1;
}

static void t8_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_tx); rbx_gfx_free(&s_fgt); rbx_gfx_free(&s_bgt); rbx_gfx_free(&s_spr);
	free(s_snap); s_snap = NULL;
	free(s_mix); s_mix = NULL;
	free(s_pri); s_pri = NULL;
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

static int t8_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_vt = !strcmp(m, "rygar") ? VT_RYGAR : !strncmp(m, "silkworm", 8) ? VT_SILKWORM : VT_GEMINI;
	s_smap = !strcmp(m, "rygar") ? SM_RYGAR : !strcmp(m, "geminib") ? SM_GEMINIB
	       : !strcmp(m, "silkwormj") ? SM_SILKWORMJ
	       : (!strcmp(m, "silkwormp") || !strcmp(m, "backfirtb")) ? SM_SILKWORMP : SM_GEMINI;
	s_msm_on = s_smap == SM_RYGAR || s_smap == SM_GEMINI || s_smap == SM_SILKWORMJ;
	const int boot = !strcmp(m, "geminib");
	s_main_hz = s_vt == VT_RYGAR ? 6000000 : 8000000;
	s_snd_hz = boot ? 4030000 : 4000000;   // (geminib: 24.18 MHz / 6)
	s_fps_mhz = boot ? 59630 : 59186;      // (24 MHz or 24.18 MHz / 4 / (384 x 264))
	uint32_t txs = 0, fgs = 0, bgs = 0, sps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("soundcpu", &s_srom_size);
	const uint8_t *tx = rbx_region("txtiles", &txs), *fg = rbx_region("fgtiles", &fgs), *bg = rbx_region("bgtiles", &bgs),
	              *sp = rbx_region("sprites", &sps);
	s_adpcm = s_msm_on ? rbx_region("adpcm", &s_adpcm_size) : NULL;
	if (!s_rom || s_rom_size < 0x20000 || !s_srom || !tx || !fg || !bg || !sp || (s_msm_on && (!s_adpcm || !s_adpcm_size))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || decode(&s_tx, 0, tx, txs) || decode(&s_fgt, 1, fg, fgs) || decode(&s_bgt, 1, bg, bgs) ||
	    decode(&s_spr, 0, sp, sps)) {
		rbx_fail("%s: out of memory", g->set);
		t8_exit();
		return -1;
	}
	static const char *const tags[8] = { "JOY1", "BUTTONS1", "JOY2", "BUTTONS2", "SYS_0", "SYS_1", "SYS_2", "SYS_3" };
	for (int i = 0; i < 8; i++)
		s_port[i] = rbx_port_find(tags[i]);
	s_dsw[0] = rbx_port_find("DSWA");
	s_dsw[1] = rbx_port_find("DSWB");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = s_smap == SM_RYGAR ? RBX_YM3526 : RBX_YM3812;
	yc.clock = s_snd_hz;
	yc.gain[0] = s_smap == SM_RYGAR ? 256 : 84;   // (1.0, 0.33)
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		t8_exit();
		return -1;
	}
	msm5205u_init(&s_msm, s_vt == VT_RYGAR ? 400000 : 384000, MSM5205_S48_4B, adpcm_int, NULL);
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(256, VIS_H, 1024)) {
		rbx_fail("%s: out of memory", g->set);
		t8_exit();
		return -1;
	}
	s_pri = calloc((size_t)rbx_video.pitch * VIS_H, 1);
	if (!s_pri) {
		rbx_fail("%s: out of memory", g->set);
		t8_exit();
		return -1;
	}
	t8_reset();
	return 0;
}

static int t8_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "t8", &t, (uint32_t)offsetof(struct t8_state, state_end));
	z80 *zs[2] = { &s_m, &s_s };
	static const char *const tag[2] = { "main", "snd" };
	for (int i = 0; i < 2; i++) {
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
	rc |= rbx_state_io(ctx, "msm", &s_msm, MSM5205_STATE_SIZE);
	return rc ? -1 : 0;
}
static int t8_save(void *ctx) { return t8_state(ctx, 0); }
static int t8_load(void *ctx) { return t8_state(ctx, 1); }

const rbx_driver rbx_drv_tecmo8 = { "Tecmo Rygar", t8_init, t8_exit, t8_reset, t8_frame, t8_save, t8_load,
                                    t8_supported, t8_render, NULL };
