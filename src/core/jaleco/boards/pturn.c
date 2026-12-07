/*  Jaleco Parallel Turn (PT-8418 / PT-8419). Ported from MAME 0.289 src/mame/jaleco/pturn.cpp (BSD-3-Clause,
    copyright-holders: Tomasz Slanina, Tatsuyuki Satoh).
    A Z80 at 4 MHz (NMI at vblank when enabled; the custom protection chip answered from MAME's table) with a 32x256
    background map of 8x8x3 tiles from a ROM (scrolled), a 32x32 8x8x3 foreground, 32x32x3 sprites and 256 PROM colours
    (4-bit per gun). Sound: a Z80 at 4 MHz (NMI at 180 Hz when enabled) with two AY-3-8910 at 2 MHz.
    256 x 224 (ROT90) at 60 Hz.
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

#define CPU_CLOCK 4000000
#define AY_CLOCK 2000000
#define LINES 256
#define VBL_LINE 240
#define VIS_Y 16
#define VIS_W 256
#define VIS_H 224
#define FRAME_MHZ 60000u

static uint8_t *s_rom, *s_zrom;
static const uint8_t *s_bgmap;
static uint32_t s_rom_size, s_zrom_size, s_bgmap_size;
static rbx_gfx s_gfg, s_gbg, s_gspr;
static int s_port_p1, s_port_p2, s_port_sys, s_port_dsw1, s_port_dsw2;
static z80 s_main, s_snd;
static ay8910_t s_ay1, s_ay2;
static int32_t s_mix[2048], s_mix2[2048];
static int s_mix_n, s_mix2_n;
static uint32_t s_pal[0x100];

static const uint8_t tile_lookup[0x10] = {
	0x00, 0x10, 0x40, 0x50,
	0x20, 0x30, 0x60, 0x70,
	0x80, 0x90, 0xc0, 0xd0,
	0xa0, 0xb0, 0xe0, 0xf0
};

static struct pt_state {
	uint8_t ram[0x800];      // c000-c7ff
	uint8_t vram[0x400];     // e000-e3ff
	uint8_t spr[0x100];      // f000-f0ff
	uint8_t zram[0x400];
	uint8_t zram4000;
	uint8_t latch, fgpal, bgpal, bgcolor, scrollx, scrolly, flip, bgbank, fgbank;
	uint8_t main_nmi_en, snd_nmi_en, main_nmi, snd_nmi;
	uint32_t snd_nmi_acc;
	uint64_t main_frac, snd_frac, ay_frac;
	unsigned long main_end, snd_end;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint8_t vram[0x400], spr[0x100];
	uint8_t fgpal, bgpal, bgcolor, scrollx, scrolly, flip, bgbank, fgbank;
} *s_snap;

// ---- the main CPU ----
static uint8_t custom_r(uint16_t a)
{
	switch (a) {
	case 0xca73: return 0xbe;   // (bit 6 clear; +0x40 = 0xfe)
	case 0xca74: return 0x66;
	default: return 0x00;
	}
}

static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0xc000 && a < 0xc800)
		return b.ram[a - 0xc000];
	if (a >= 0xc800 && a < 0xd000)
		return custom_r(a);
	if (a >= 0xe000 && a < 0xe400)
		return b.vram[a - 0xe000];
	if (a >= 0xf000 && a < 0xf100)
		return b.spr[a - 0xf000];
	switch (a) {
	case 0xf800: return (uint8_t)rbx_port_read(s_port_p1);
	case 0xf801: return (uint8_t)rbx_port_read(s_port_p2);
	case 0xf802: return (uint8_t)rbx_port_read(s_port_sys);
	case 0xf804: return (uint8_t)rbx_port_read(s_port_dsw2);
	case 0xf805: return (uint8_t)rbx_port_read(s_port_dsw1);
	default: return 0;
	}
}
static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800)
		b.ram[a - 0xc000] = v;
	else if (a >= 0xe000 && a < 0xe400)
		b.vram[a - 0xe000] = v;
	else if (a >= 0xf000 && a < 0xf100)
		b.spr[a - 0xf000] = v;
	else if (a >= 0xfc00 && a < 0xfc08) {   // the LS259
		const int q = v & 1;
		switch (a & 7) {
		case 0: b.flip = (uint8_t)q; break;
		case 1:
			b.main_nmi_en = (uint8_t)q;
			if (!q)
				b.main_nmi = 0;
			break;
		case 4: b.bgbank = (uint8_t)q; break;
		case 5: b.fgbank = (uint8_t)q; break;
		}
	} else
		switch (a) {
		case 0xe400: b.fgpal = v & 0x1f; break;
		case 0xe800: b.latch = v; break;
		case 0xf400: b.scrolly = v; break;   // (bg_scrollx_w: bits 5-7 the map's 256-line page, 0-4 the colour)
		case 0xf801: b.bgcolor = v; break;
		case 0xf803: b.scrollx = v; break;
		}
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x1000)
		return a < s_zrom_size ? s_zrom[a] : 0;
	if (a >= 0x2000 && a < 0x2400)
		return b.zram[a - 0x2000];
	if (a == 0x3000)
		return b.latch;
	if (a == 0x4000)
		return b.zram4000;
	return 0;
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x2400)
		b.zram[a - 0x2000] = v;
	else if (a == 0x3000) {
		b.snd_nmi_en = v & 1;
		if (!b.snd_nmi_en)
			b.snd_nmi = 0;
	} else if (a == 0x4000)
		b.zram4000 = v;
	else if (a == 0x5000 || a == 0x5001)
		ay8910_write(&s_ay1, a & 1, v);
	else if (a == 0x6000 || a == 0x6001)
		ay8910_write(&s_ay2, a & 1, v);
}

static void hooks(void)
{
	s_main.read_byte = m_rd;
	s_main.write_byte = m_wr;
	s_main.port_in = no_in;
	s_main.port_out = no_out;
	s_snd.read_byte = s_rd;
	s_snd.write_byte = s_wr;
	s_snd.port_in = no_in;
	s_snd.port_out = no_out;
}

// ---- video ----
static void pt_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = s_snap->bgcolor;
	if (!s_gfg.count || !s_gbg.count || !s_gspr.count)
		return;
	// background: 32 x 256 tiles (the map ROM), transparent pen 0
	{
		const int sx0 = s_snap->scrollx, sy0 = (s_snap->scrolly >> 5) * 256;
		const int pal = (s_snap->bgpal == 1 ? 25 : s_snap->bgpal) * 8;
		const uint32_t bank = (uint32_t)s_snap->bgbank << 8;
		for (int y = 0; y < VIS_H; y++) {
			const int ty = flip ? 255 - (y + VIS_Y) : y + VIS_Y;
			const int my = (ty + sy0) & 2047;
			uint16_t *d = bm + y * pitch;
			for (int x = 0; x < VIS_W; x++) {
				const int tx = flip ? 255 - x : x;
				const int mx = (tx + sx0) & 255;
				const uint32_t idx = (uint32_t)(my >> 3) * 32 + (uint32_t)(mx >> 3);
				uint32_t code = (idx < s_bgmap_size ? s_bgmap[idx] : 0) + bank;
				if (code >= s_gbg.count)
					code %= s_gbg.count;
				const uint8_t pix = s_gbg.pix[code * 64 + (my & 7) * 8 + (mx & 7)];
				if (pix)
					d[x] = (uint16_t)(pal + pix);
			}
		}
	}
	// sprites, 0x7c down to 0
	for (int offs = 0x7c; offs >= 0; offs -= 4) {
		const uint8_t *s = s_snap->spr + offs;
		int sy = 256 - s[0] - 16, sx = s[3] - 16;
		int flipx = s[1] & 0x40, flipy = s[1] & 0x80;
		if (flip) {
			sx = 224 - sx;
			flipx ^= 0x40;
			flipy ^= 0x80;
			sy = 224 - sy;
		}
		if (!(sx | sy))
			continue;
		uint32_t code = s[1] & 0x3f;
		if (code >= s_gspr.count)
			code %= s_gspr.count;
		const uint16_t base = (uint16_t)((s[2] & 0x1f) * 8);
		const uint8_t *p = s_gspr.pix + code * 1024;
		for (int r = 0; r < 32; r++) {
			const int dy = sy + r - VIS_Y;
			if (dy < 0 || dy >= VIS_H)
				continue;
			const uint8_t *row = p + (flipy ? 31 - r : r) * 32;
			uint16_t *d = bm + dy * pitch;
			for (int c = 0; c < 32; c++) {
				const int dx = sx + c;
				if (dx < 0 || dx >= VIS_W)
					continue;
				const uint8_t pix = row[flipx ? 31 - c : c];
				if (pix)
					d[dx] = (uint16_t)(base + pix);
			}
		}
	}
	// foreground, transparent pen 0
	{
		const uint16_t pal = (uint16_t)(s_snap->fgpal * 8);
		const uint32_t bank = (uint32_t)s_snap->fgbank << 8;
		for (int y = 0; y < VIS_H; y++) {
			const int ty = flip ? 255 - (y + VIS_Y) : y + VIS_Y;
			uint16_t *d = bm + y * pitch;
			for (int x = 0; x < VIS_W; x++) {
				const int tx = flip ? 255 - x : x;
				const uint8_t t = s_snap->vram[(ty >> 3) * 32 + (tx >> 3)];
				uint32_t code = (uint32_t)(tile_lookup[t >> 4] | (t & 0xf)) | bank;
				if (code >= s_gfg.count)
					code %= s_gfg.count;
				const uint8_t pix = s_gfg.pix[code * 64 + (ty & 7) * 8 + (tx & 7)];
				if (pix)
					d[x] = (uint16_t)(pal + pix);
			}
		}
	}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	s_snap->fgpal = b.fgpal;
	s_snap->bgpal = b.scrolly & 0x1f;
	s_snap->bgcolor = b.bgcolor;
	s_snap->scrollx = b.scrollx;
	s_snap->scrolly = b.scrolly;
	s_snap->flip = b.flip;
	s_snap->bgbank = b.bgbank;
	s_snap->fgbank = b.fgbank;
	rbx_video_frame_done();
}

// ---- frame ----
static void pt_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE)
			capture();
		b.snd_nmi_acc += 3;   // (a 180 Hz timer: three a frame)
		if (b.snd_nmi_acc >= LINES) {
			b.snd_nmi_acc -= LINES;
			if (b.snd_nmi_en && !b.snd_nmi) {   // (ASSERT_LINE: one NMI until the enable drops it)
				b.snd_nmi = 1;
				z80_gen_nmi(&s_snd);
			}
		}
		b.main_end += (unsigned long)rbx_line_cycles(&b.main_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		int none = 0;
		z80_run(&s_main, b.main_end, &none, 0);
		b.snd_end += (unsigned long)rbx_line_cycles(&b.snd_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		none = 0;
		z80_run(&s_snd, b.snd_end, &none, 0);
		const uint32_t c = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += ay8910_render(&s_ay1, c, s_mix + s_mix_n, 2048 - s_mix_n);
		s_mix2_n += ay8910_render(&s_ay2, c, s_mix2 + s_mix2_n, 2048 - s_mix2_n);
	}
	// (vblank_time 0: MAME's vblank interrupt comes at the frame's end)
	if (b.main_nmi_en && !b.main_nmi) {
		b.main_nmi = 1;
		z80_gen_nmi(&s_main);
	}
	const int n = s_mix_n < s_mix2_n ? s_mix_n : s_mix2_n;
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i] + s_mix2[i]);
	memmove(s_mix, s_mix + n, sizeof(int32_t) * (size_t)(s_mix_n - n));
	memmove(s_mix2, s_mix2 + n, sizeof(int32_t) * (size_t)(s_mix2_n - n));
	s_mix_n -= n;
	s_mix2_n -= n;
	memset(s_mix + s_mix_n, 0, sizeof(int32_t) * (size_t)(2048 - s_mix_n));   // (ay8910_render adds)
	memset(s_mix2 + s_mix2_n, 0, sizeof(int32_t) * (size_t)(2048 - s_mix2_n));
}

static void pt_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct pt_state, state_end));
	z80_init(&s_main);
	z80_init(&s_snd);
	s_main.int_data = s_snd.int_data = 0xff;
	ay8910_reset(&s_ay1);
	ay8910_reset(&s_ay2);
	hooks();
	memset(s_mix, 0, sizeof(s_mix));
	memset(s_mix2, 0, sizeof(s_mix2));
	s_mix_n = s_mix2_n = 0;
}

static int pt_supported(const char *machine) { return !strcmp(machine, "pturn"); }

static void pt_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int pt_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct pt_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_bgmap = rbx_region("user1", &s_bgmap_size);
	uint32_t s1 = 0, s2 = 0, s3 = 0, ps = 0;
	const uint8_t *gfx1 = rbx_region("gfx1", &s1), *gfx2 = rbx_region("gfx2", &s2), *gfx3 = rbx_region("gfx3", &s3);
	const uint8_t *prom = rbx_region("proms", &ps);
	if (!s_rom || !s_zrom || !s_bgmap || !gfx1 || !gfx2 || !gfx3 || !prom || ps < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		pt_exit();
		return -1;
	}
	for (int i = 0; i < 0x100; i++) {   // RGB_444_PROMS
		int c[3];
		for (int k = 0; k < 3; k++) {
			const int v = prom[i + k * 0x100];
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		s_pal[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
	}
	{
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		uint32_t xs[32], ys[32];
		for (int i = 0; i < 32; i++) {
			xs[i] = (uint32_t)((i >> 3) * 64 + (i & 7));
			ys[i] = (uint32_t)((i >> 3) * 256 + (i & 7) * 8);
		}
		const uint32_t p1[3] = { 0, s1 / 3 * 8, s1 / 3 * 16 }, p2[3] = { 0, s2 / 3 * 8, s2 / 3 * 16 };
		const uint32_t p3[3] = { 0, s3 / 3 * 8, s3 / 3 * 16 };
		const rbx_gfx_layout l1 = { 8, 8, 3, p1, x8, y8, 64 }, l2 = { 8, 8, 3, p2, x8, y8, 64 };
		const rbx_gfx_layout l3 = { 32, 32, 3, p3, xs, ys, 1024 };
		if (rbx_gfx_decode(&s_gfg, &l1, gfx1, s1 / 3) || rbx_gfx_decode(&s_gbg, &l2, gfx2, s2 / 3)
		    || rbx_gfx_decode(&s_gspr, &l3, gfx3, s3 / 3)) {
			rbx_fail("%s: out of memory", g->set);
			pt_exit();
			return -1;
		}
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	ay8910_init(&s_ay1, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 64, 4, 0);   // (0.25)
	ay8910_init(&s_ay2, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 64, 4, 0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay1)) || rbx_video_setup(VIS_W, VIS_H, 0x100)) {
		rbx_fail("%s: out of memory", g->set);
		pt_exit();
		return -1;
	}
	pt_reset();
	return 0;
}

static int pt_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "pturn", &b, (uint32_t)offsetof(struct pt_state, state_end));
	rc |= rbx_state_io(ctx, "ay1", &s_ay1, ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay2", &s_ay2, ay8910_state_size());
	z80 m = s_main, s = s_snd;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "snd", &s, sizeof(s));
	int32_t n[2] = { s_mix_n, s_mix2_n };
	rc |= rbx_state_io(ctx, "mixn", n, sizeof(n));
	rc |= rbx_state_io(ctx, "mix", s_mix, sizeof(s_mix));
	rc |= rbx_state_io(ctx, "mix2", s_mix2, sizeof(s_mix2));
	if (!rc && load) {
		s_main = m;
		s_snd = s;
		s_mix_n = n[0] >= 0 && n[0] <= 2048 ? n[0] : 0;
		s_mix2_n = n[1] >= 0 && n[1] <= 2048 ? n[1] : 0;
		hooks();
	}
	return rc ? -1 : 0;
}

static int pt_save(void *ctx) { return pt_state(ctx, 0); }
static int pt_load(void *ctx) { return pt_state(ctx, 1); }

const rbx_driver rbx_drv_pturn = { "Jaleco Parallel Turn", pt_init, pt_exit, pt_reset, pt_frame, pt_save, pt_load,
                                   pt_supported, pt_render, NULL };
