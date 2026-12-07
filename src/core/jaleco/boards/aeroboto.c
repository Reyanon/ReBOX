/*  Jaleco Formation Z / Aeroboto (FZ-8420). Ported from MAME 0.289 src/mame/jaleco/aeroboto.cpp (BSD-3-Clause,
    copyright-holders: Carlos A. Lozano, Uki).
    MC6809 at 1.25 MHz (10 MHz / 2, divided by 4 inside; IRQ asserted at vblank, cleared by reading 3800, skipped once
    after a non-zero write to 01a2), MC6809 sound CPU at 625 kHz (IRQ held at vblank) with two AY-3-8910 (1.25 MHz and
    625 kHz; the first reads the two sound latches on its ports). Video: a 256x512 tilemap of 8x8 2bpp tiles (64 row
    scrolls, the colour looked up by tile code; colours below 0x33 opaque), the playfield below line 40 scrolled
    vertically and the status rows above it not, 8x16 3bpp sprites between the two, the star field ROM behind them.
    Palette: three 4-bit PROMs (RGB_444_PROMS). 60 Hz, 256 lines, vblank at line 240.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 60000
#define LINES 256
#define VBLANK_LINE 240
#define VIS_X0 0
#define VIS_W 248
#define VIS_Y0 16
#define VIS_H 224
#define MAIN_CLOCK 1250000
#define SND_CLOCK 625000
#define AY2_CLOCK 625000         // (ay1 at twice that: given twice the clocks, so both put out the same samples)
#define MIX_CAP 2048

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static uint32_t s_pens[256];
static uint8_t s_stars[0x2000];   // (the starfield ROM rearranged as video_start does)
static rbx_gfx s_gchar, s_gspr;
static int s_port[4];
static m6809_t s_main, s_snd;
static ay8910_t s_ay[2];
static int32_t s_mix[MIX_CAP];

static struct {
	uint8_t ram[0x800], ram2[0x100], vram[0x800], hscroll[0x40], tilecolor[0x100], spr[0x100];
	uint8_t zram[0x1000];
	uint8_t vscroll, starx, stary, bgcolor;
	uint8_t latch[2];
	uint8_t flip, charbank, starsoff;
	uint8_t sx, sy, ox, oy;
	uint8_t disable_irq;
	uint32_t count;
	int64_t main_t, snd_t;
	uint64_t main_frac, snd_frac, ay_frac;
	uint8_t state_end;
} t;

static struct {
	uint8_t vram[0x800], hscroll[0x40], tilecolor[0x100], spr[0x100];
	uint8_t vscroll, bgcolor, flip, charbank, starsoff, sx, sy;
} *s_snap;

// ---- sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x1000) return t.zram[a];
	if (a == 0x9002) return ay8910_data_r(&s_ay[0]);
	if (a == 0xa002) return ay8910_data_r(&s_ay[1]);
	if (a >= 0xf000) return s_zrom[a];
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x1000) t.zram[a] = v;
	else if (a == 0x9000 || a == 0x9001) ay8910_write(&s_ay[0], a & 1, v);
	else if (a == 0xa000 || a == 0xa001) ay8910_write(&s_ay[1], a & 1, v);
}
static uint8_t latch1_r(void *u) { (void)u; return t.latch[0]; }
static uint8_t latch2_r(void *u) { (void)u; return t.latch[1]; }

// ---- main CPU ----
static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x4000) return s_rom[a];
	if (a < 0x800) return t.ram[a];
	if (a < 0x900) return t.ram2[a - 0x800];
	if (a < 0x1000) return 0;   // (0900-09ff write-only)
	if (a < 0x1800) return t.vram[a - 0x1000];
	if (a < 0x1840) return t.hscroll[a - 0x1800];
	if (a >= 0x2000 && a < 0x2100) return t.tilecolor[a - 0x2000];
	if (a >= 0x2800 && a < 0x2900) return t.spr[a - 0x2800];
	switch (a) {
	case 0x2973:   // (protection: clears 02be)
		t.ram[0x2be] = 0;
		return 0xff;
	case 0x3000: return (uint8_t)rbx_port_read(s_port[t.flip ? 1 : 0]);
	case 0x3001: return (uint8_t)rbx_port_read(s_port[2]);
	case 0x3002: return (uint8_t)rbx_port_read(s_port[3]);
	case 0x3004: {   // _201_r
		static const uint8_t res[4] = { 0xff, 0x9f, 0x1b, 0x03 };
		return res[(t.count++) & 3];
	}
	case 0x3800:   // irq_ack_r
		m6809_set_irq(&s_main, 0);
		return 0xff;
	}
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000) return;
	if (a < 0x800) {
		t.ram[a] = v;
		if (a == 0x1a2 && v)   // (_1a2_w)
			t.disable_irq = 1;
	} else if (a < 0x900) t.ram2[a - 0x800] = v;
	else if (a < 0x1000) return;
	else if (a < 0x1800) t.vram[a - 0x1000] = v;
	else if (a < 0x1840) t.hscroll[a - 0x1800] = v;
	else if (a >= 0x2000 && a < 0x2100) t.tilecolor[a - 0x2000] = v;
	else if (a >= 0x2800 && a < 0x2900) t.spr[a - 0x2800] = v;
	else switch (a) {
	case 0x3000:
		t.flip = v & 1;
		t.charbank = (v >> 1) & 1;
		t.starsoff = v & 4;
		break;
	case 0x3001: t.latch[0] = v; break;
	case 0x3002: t.latch[1] = v; break;
	case 0x3003: t.vscroll = v; break;
	case 0x3004: t.starx = v; break;
	case 0x3005: t.stary = v; break;
	case 0x3006: t.bgcolor = v; break;
	}
}

// ---- video ----
static inline void tile_line(uint16_t *d, int sy, int scrolly, int flip)
{
	const int ly = (flip ? 255 - sy + scrolly : sy + scrolly) & 511;
	const int sxs = s_snap->hscroll[ly >> 3];
	const uint32_t bank = (uint32_t)s_snap->charbank << 8;
	for (int x = VIS_X0; x < VIS_X0 + VIS_W; x++) {
		const int lx = (flip ? 247 - x + sxs : x + sxs) & 255;   // (MAME flips about the visible area's centre)
		const uint8_t code = s_snap->vram[(ly >> 3) * 32 + (lx >> 3)];
		const uint8_t color = s_snap->tilecolor[code];
		const uint8_t p = s_gchar.pix[(bank + code) * 64 + (ly & 7) * 8 + (lx & 7)];
		if (p || color < 0x33)
			d[x - VIS_X0] = (uint16_t)((color * 4 + p) & 0xff);
	}
}

static void ab_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	const int flip = s_snap->flip;
	int star_color = s_snap->bgcolor << 2, sky_color = s_snap->bgcolor << 2;
	if (!s_snap->starsoff && star_color < 0xd0) {
		star_color = 0xd0;
		sky_color = 0;
	}
	star_color += 2;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = (uint16_t)(sky_color & 0xff);
		if (!s_snap->starsoff) {
			const uint8_t *row = s_stars + (((s_snap->sy + y) & 0xff) << 5);
			for (int i = VIS_X0; i < VIS_X0 + VIS_W; i++) {
				const int ox = (s_snap->sx + i) & 0xff;
				if (!(row[ox >> 3] & (1 << (ox & 7))))
					d[i - VIS_X0] = (uint16_t)((star_color + ((i + 8) >> 4 & 1)) & 0xff);
			}
		}
		if (y >= 40)
			tile_line(d, y, s_snap->vscroll, flip);
	}
	for (int o = 0; o < 0x100; o += 4) {   // (draw_sprites)
		const uint8_t *s = &s_snap->spr[o];
		int x = s[3], y = 240 - s[0];
		if (flip) {
			x = 248 - x;
			y = 240 - y;
		}
		x = ((x + 8) & 0xff) - 8;
		const uint8_t *g = s_gspr.pix + (uint32_t)s[1] * 128;
		const uint16_t base = (uint16_t)((s[2] & 7) * 8);
		for (int r = 0; r < 16; r++) {
			const int yy = y + r;
			if (yy < VIS_Y0 || yy >= VIS_Y0 + VIS_H) continue;
			const uint8_t *src = g + (flip ? 15 - r : r) * 8;
			uint16_t *d = rbx_video.bitmap + (yy - VIS_Y0) * rbx_video.pitch;
			for (int c = 0; c < 8; c++) {
				const int xx = x + c;
				if (xx < VIS_X0 || xx >= VIS_X0 + VIS_W) continue;
				const uint8_t p = src[flip ? 7 - c : c];
				if (p)
					d[xx - VIS_X0] = (uint16_t)(base + p);
			}
		}
	}
	for (int y = VIS_Y0; y < 40; y++)   // (the status rows, not scrolled, over the sprites)
		tile_line(rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch, y, 0, flip);
}

static void vblank_capture(void)
{
	// (screen_update's star scroll: kept on this side, MAME updates it once a frame)
	if (!t.starsoff) {
		t.sx = (uint8_t)(t.sx + (uint8_t)(t.starx - t.ox));
		t.ox = t.starx;
		if (t.vscroll != 0xff)
			t.sy = (uint8_t)(t.sy + (uint8_t)(t.stary - t.oy));
		t.oy = t.stary;
	} else {
		t.sx = t.ox = t.starx;
		t.sy = t.oy = t.stary;
	}
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t.vram, sizeof(t.vram));
	memcpy(s_snap->hscroll, t.hscroll, sizeof(t.hscroll));
	memcpy(s_snap->tilecolor, t.tilecolor, sizeof(t.tilecolor));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	s_snap->vscroll = t.vscroll;
	s_snap->bgcolor = t.bgcolor;
	s_snap->flip = t.flip;
	s_snap->charbank = t.charbank;
	s_snap->starsoff = t.starsoff;
	s_snap->sx = t.sx;
	s_snap->sy = t.sy;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void cpu_setup(void)
{
	m6809_init(&s_main);
	s_main.read = main_read;
	s_main.write = main_write;
	for (int p = 0x40; p < 0x100; p++)
		s_main.rpage[p] = s_rom + p * 256;
	m6809_init(&s_snd);
	s_snd.read = snd_read;
	s_snd.write = snd_write;
	for (int p = 0; p < 0x10; p++)
		s_snd.rpage[p] = s_snd.wpage[p] = t.zram + p * 256;
	for (int p = 0xf0; p < 0x100; p++)
		s_snd.rpage[p] = s_zrom + p * 256;
}

static void ab_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, offsetof(__typeof__(t), state_end));
	cpu_setup();
	m6809_reset(&s_main);
	m6809_reset(&s_snd);
	for (int i = 0; i < 2; i++)
		ay8910_reset(&s_ay[i]);
}

static void ab_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchar);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
}

static int res4(uint8_t v)
{
	return 0x0e * (v & 1) + 0x1f * (v >> 1 & 1) + 0x43 * (v >> 2 & 1) + 0x8f * (v >> 3 & 1);
}

static int ab_init(const rbx_game *g)
{
	uint32_t s1, s2, s3, sp;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	const uint8_t *tiles = rbx_region("tiles", &s1), *spr = rbx_region("sprites", &s2);
	const uint8_t *stars = rbx_region("starfield_data", &s3), *prom = rbx_region("proms", &sp);
	if (!s_rom || s_rom_size < 0x10000 || !s_zrom || s_zrom_size < 0x10000 || !tiles || s1 < 0x2000 || !spr ||
	    s2 < 0x3000 || !stars || s3 < 0x2000 || !prom || sp < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 256; i++)   // (palette_init_rgb_444_proms: weights 0x0e 0x1f 0x43 0x8f)
		s_pens[i] = (uint32_t)res4(prom[i]) << 16 | (uint32_t)res4(prom[i + 0x100]) << 8 | (uint32_t)res4(prom[i + 0x200]);
	for (int i = 0; i < 0x2000; i++)   // (video_start, STARS_LAYOUT 1)
		s_stars[(i & ~0xff) + (i << 5 & 0xe0) + (i >> 3 & 0x1f)] = stars[i];
	{	// charlayout (RGN_FRAC(1,2)), spritelayout (RGN_FRAC(1,3))
		const uint32_t h = 0x1000 * 8, f = 0x1000 * 8;
		static const uint32_t y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 }, x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
		static const uint32_t y16[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120 };
		const uint32_t xc[8] = { 0, 1, 2, 3, h + 0, h + 1, h + 2, h + 3 };
		const uint32_t pc[2] = { 4, 0 }, ps[3] = { 2 * f, f, 0 };
		const rbx_gfx_layout lc = { 8, 8, 2, pc, xc, y8, 64 }, ls = { 8, 16, 3, ps, x8, y16, 128 };
		if (rbx_gfx_decode(&s_gchar, &lc, tiles, 0x1000) || rbx_gfx_decode(&s_gspr, &ls, spr, 0x1000)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			ab_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	ay8910_init(&s_ay[0], AY8910_TYPE_AY8910, AY2_CLOCK * 2, AY8910_LEGACY_OUTPUT, 64, 4, 0);   // (0.25)
	ay8910_init(&s_ay[1], AY8910_TYPE_AY8910, AY2_CLOCK, AY8910_LEGACY_OUTPUT, 64, 2, 0);
	s_ay[0].port_a_read = latch1_r;
	s_ay[0].port_b_read = latch2_r;
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay[1])) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		ab_exit();
		return -1;
	}
	static const char *const names[4] = { "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	ab_reset();
	return 0;
}

static void ab_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			vblank_capture();
			if (!t.disable_irq)   // (vblank_irq)
				m6809_set_irq(&s_main, 1);
			else
				t.disable_irq--;
			m6809_hold_irq(&s_snd);
		}
		m6809_run_until(&s_main, t.main_t += rbx_line_cycles(&t.main_frac, MAIN_CLOCK, FRAME_MHZ, LINES));
		m6809_run_until(&s_snd, t.snd_t += rbx_line_cycles(&t.snd_frac, SND_CLOCK, FRAME_MHZ, LINES));
		const uint32_t ac = (uint32_t)rbx_line_cycles(&t.ay_frac, AY2_CLOCK, FRAME_MHZ, LINES);
		ay8910_render(&s_ay[0], ac * 2, s_mix + n, MIX_CAP - n);
		n += ay8910_render(&s_ay[1], ac, s_mix + n, MIX_CAP - n);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

static int ab_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "aeroboto", &t, (uint32_t)offsetof(__typeof__(t), state_end));
	rc |= rbx_state_io(ctx, "ab_main", &s_main, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ab_snd", &s_snd, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ab_ay0", &s_ay[0], ay8910_state_size());
	rc |= rbx_state_io(ctx, "ab_ay1", &s_ay[1], ay8910_state_size());
	return rc ? -1 : 0;
}

static int ab_save(void *ctx) { return ab_state(ctx, 0); }
static int ab_load(void *ctx) { return ab_state(ctx, 1); }
static int ab_supported(const char *machine) { return !strcmp(machine, "formatz"); }

const rbx_driver rbx_drv_aeroboto = { "Jaleco Formation Z", ab_init, ab_exit, ab_reset, ab_frame, ab_save, ab_load,
                                      ab_supported, ab_render, NULL };
