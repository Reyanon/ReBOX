/*  Jaleco City Connection (City Connection, Cruisin). Ported from MAME 0.289 src/mame/jaleco/citycon.cpp
    (BSD-3-Clause, copyright-holders: Mirko Buffoni).
    MC6809 at 2 MHz (8 MHz / 4; IRQ asserted at vblank, cleared by reading 3007), MC6809E sound CPU at 625 kHz (IRQ held
    at vblank) with an AY-3-8910 and a YM2203 at 1.25 MHz (the YM's ports read the two sound latches). Video (raw:
    5 MHz pixels, 320 x 262, visible 8-247 x 16-239): a 1024x256 background of 8x8 4bpp tiles from ROM (12 images,
    scrolled by half the scroll), a 1024x256 text layer (rows 6-31 scrolled) whose colours are picked per scanline from
    the line colour table, 8x16 4bpp sprites on top. Palette RAM RGBx_444.
    The text layer: MAME widens the 2bpp characters to 5bpp (the row in the character as the top bits) with a virtual
    palette of a set of four pens per scanline; drawn here as pen 640 + 4 x the tilemap line + the 2bpp pixel, those
    pens filled from the line colour table at the frame.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"
#include "../../sound/ay8910.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "jal8.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define LINES 262
#define MAIN_LINE 128            // (2 MHz: 320 pixels at 5 MHz)
#define SND_LINE 40              // (625 kHz)
#define FRAME_MHZ 59637          // (5 MHz / (320 x 262))
#define VIS_X0 8
#define VIS_W 240
#define VIS_Y0 16
#define VIS_H 224
#define SND_CLOCK 1250000
#define NPENS (640 + 1024)

static uint8_t *s_rom, *s_zrom, *s_bgmap;
static uint32_t s_rom_size, s_zrom_size;
static rbx_gfx s_gchar, s_gspr[2], s_gbg[12];
static int s_port[4];
static m6809_t s_main, s_snd;
static ay8910_t s_ay;
static int32_t *s_mix, *s_mix2;
static int s_mix_cap;

static struct {
	uint8_t ram[0x1000], vram[0x1000], linecolor[0x100], spr[0x100], pal[0x500];
	uint8_t zram[0x1000];
	uint8_t scroll[2], latch[2], bg_image, flip;
	int64_t main_t, snd_t;
	uint64_t snd_frac;
	uint8_t state_end;
} t;

static struct {
	uint8_t vram[0x1000], linecolor[0x100], spr[0x100], pal[0x500];
	uint8_t scroll[2], bg_image, flip;
} *s_snap;

// ---- main CPU ----
static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x4000) return s_rom[a];
	if (a < 0x1000) return t.ram[a];
	if (a < 0x2000) return t.vram[a - 0x1000];
	if (a < 0x2800) return t.linecolor[a & 0xff];
	if (a < 0x3000) return t.spr[a & 0xff];
	if (a >= 0x3800 && a < 0x3d00) return t.pal[a - 0x3800];
	switch (a) {
	case 0x3000: return (uint8_t)rbx_port_read(s_port[t.flip ? 1 : 0]);   // in_r
	case 0x3001: return (uint8_t)rbx_port_read(s_port[2]);
	case 0x3002: return (uint8_t)rbx_port_read(s_port[3]);
	case 0x3007:   // irq_ack_r
		m6809_set_irq(&s_main, 0);
		return 0;
	}
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000) return;
	if (a < 0x1000) t.ram[a] = v;
	else if (a < 0x2000) t.vram[a - 0x1000] = v;
	else if (a < 0x2800) t.linecolor[a & 0xff] = v;
	else if (a < 0x3000) t.spr[a & 0xff] = v;
	else if (a >= 0x3800 && a < 0x3d00) t.pal[a - 0x3800] = v;
	else switch (a) {
	case 0x3000:   // background_w
		t.bg_image = v >> 4;
		t.flip = v & 1;
		break;
	case 0x3001: t.latch[0] = v; break;
	case 0x3002: t.latch[1] = v; break;
	case 0x3004: t.scroll[0] = v; break;
	case 0x3005: t.scroll[1] = v; break;
	}
}

// ---- sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x8000) return s_zrom[a];
	if (a < 0x1000) return t.zram[a];
	if (a == 0x4002) return ay8910_data_r(&s_ay);
	if (a == 0x6000 || a == 0x6001) return rbx_ym_read(0, a & 1);
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x1000) t.zram[a] = v;
	else if (a == 0x4000 || a == 0x4001) ay8910_write(&s_ay, a & 1, v);
	else if (a == 0x6000 || a == 0x6001) rbx_ym_write(0, a & 1, v);
}
static uint8_t latch1_r(void) { return t.latch[0]; }
static uint8_t latch2_r(void) { return t.latch[1]; }

// ---- video ----
static uint32_t pen_rgb(const uint8_t *pal, int i)   // (RGBx_444, big-endian entries)
{
	const uint32_t d = (uint32_t)pal[2 * i] << 8 | pal[2 * i + 1];
	return ((d >> 12) & 15) * 0x11 << 16 | ((d >> 8) & 15) * 0x11 << 8 | ((d >> 4) & 15) * 0x11;
}

static inline uint32_t tile_index(int lx, int ly)   // (the scan mapper)
{
	const int col = lx >> 3, row = ly >> 3;
	return (uint32_t)((col & 0x1f) + ((row & 0x1f) << 5) + ((col & 0x60) << 5));
}

static void cc_render(void)
{
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < 640; i++)
		pal[i] = pen_rgb(s_snap->pal, i);
	for (int o = 0; o < 256; o++)   // (the virtual palette: four pens a line)
		for (int i = 0; i < 4; i++)
			pal[640 + 4 * o + i] = pen_rgb(s_snap->pal, 512 + 4 * s_snap->linecolor[o] + i);
	const int flip = s_snap->flip;
	const int scroll = s_snap->scroll[0] * 256 + s_snap->scroll[1];
	const int img = s_snap->bg_image < 12 ? s_snap->bg_image : 11;
	const rbx_gfx *gb = &s_gbg[img];
	const uint8_t *map = s_bgmap + 0x1000 * img, *cmap = s_bgmap + 0xc000 + 0x100 * img;
	const int bscroll = scroll >> 1;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		const int ly = flip ? 255 - y : y;
		// the background (opaque)
		for (int x = VIS_X0; x < VIS_X0 + VIS_W; x++) {
			const int lx = (flip ? 255 - x + bscroll : x + bscroll) & 1023;
			const uint8_t code = map[tile_index(lx, ly)];
			d[x - VIS_X0] = (uint16_t)(256 + cmap[code] * 16 + gb->pix[code * 64 + (ly & 7) * 8 + (lx & 7)]);
		}
		// the text layer (rows 6-31 scrolled; pen 0 transparent)
		const int fs = (ly >> 3) >= 6 ? scroll : 0;
		for (int x = VIS_X0; x < VIS_X0 + VIS_W; x++) {
			const int lx = (flip ? 255 - x + fs : x + fs) & 1023;
			const uint8_t code = s_snap->vram[tile_index(lx, ly)];
			const uint8_t p = s_gchar.pix[code * 64 + (ly & 7) * 8 + (lx & 7)];
			if (p)
				d[x - VIS_X0] = (uint16_t)(640 + 4 * ly + p);
		}
	}
	for (int o = 0x100 - 4; o >= 0; o -= 4) {   // (draw_sprites)
		const uint8_t *s = &s_snap->spr[o];
		int sx = s[3], sy = 239 - s[0];
		int flipx = !(s[2] & 0x10);
		if (flip) {
			sx = 240 - sx;
			sy = 238 - sy;
			flipx = !flipx;
		}
		jal8_transpen(&s_gspr[s[1] & 0x80 ? 1 : 0], s[1] & 0x7f, (uint16_t)((s[2] & 15) * 16), flipx, flip,
		              sx - VIS_X0, sy, VIS_Y0, VIS_Y0 + VIS_H, VIS_Y0, VIS_W);
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t.vram, sizeof(t.vram));
	memcpy(s_snap->linecolor, t.linecolor, sizeof(t.linecolor));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	s_snap->scroll[0] = t.scroll[0];
	s_snap->scroll[1] = t.scroll[1];
	s_snap->bg_image = t.bg_image;
	s_snap->flip = t.flip;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void cpu_setup(void)
{
	m6809_init(&s_main);
	s_main.read = main_read;
	s_main.write = main_write;
	for (int p = 0; p < 0x10; p++)
		s_main.rpage[p] = s_main.wpage[p] = t.ram + p * 256;
	for (int p = 0x40; p < 0x100; p++)
		s_main.rpage[p] = s_rom + p * 256;
	m6809_init(&s_snd);
	s_snd.read = snd_read;
	s_snd.write = snd_write;
	for (int p = 0; p < 0x10; p++)
		s_snd.rpage[p] = s_snd.wpage[p] = t.zram + p * 256;
	for (int p = 0x80; p < 0x100; p++)
		s_snd.rpage[p] = s_zrom + p * 256;
}

static void cc_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, offsetof(__typeof__(t), state_end));
	cpu_setup();
	m6809_reset(&s_main);
	m6809_reset(&s_snd);
	ay8910_reset(&s_ay);
	rbx_ym_reset(0);
}

static void cc_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchar);
	for (int i = 0; i < 2; i++)
		rbx_gfx_free(&s_gspr[i]);
	for (int i = 0; i < 12; i++)
		rbx_gfx_free(&s_gbg[i]);
	rbx_ym_exit(0);
	free(s_mix);
	free(s_mix2);
	s_mix = s_mix2 = NULL;
	free(s_snap);
	s_snap = NULL;
}

static int cc_init(const rbx_game *g)
{
	uint32_t s1, s2, s3, s4;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	const uint8_t *chars = rbx_region("chars", &s1), *spr = rbx_region("sprites", &s2);
	const uint8_t *bg = rbx_region("bgtiles1", &s3);
	s_bgmap = rbx_region("bgtiles2", &s4);
	if (!s_rom || s_rom_size < 0x10000 || !s_zrom || s_zrom_size < 0x10000 || !chars || s1 < 0x1000 || !spr ||
	    s2 < 0x4000 || !bg || s3 < 0x18000 || !s_bgmap || s4 < 0xe000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	{	// the characters as 2bpp (the first 0x1000 bytes, halves 0x800 apart), tilelayout, spritelayout
		static const uint32_t x8[8] = { 0, 1, 2, 3, 0x800 * 8 + 0, 0x800 * 8 + 1, 0x800 * 8 + 2, 0x800 * 8 + 3 };
		static const uint32_t y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t y16[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120 };
		static const uint32_t pc[2] = { 4, 0 };
		static const uint32_t pt[4] = { 4, 0, 0xc000 * 8 + 4, 0xc000 * 8 + 0 };
		static const uint32_t ps[4] = { 4, 0, 0x2000 * 8 + 4, 0x2000 * 8 + 0 };
		static const uint32_t xs[8] = { 0, 1, 2, 3, 128 * 16 * 8 + 0, 128 * 16 * 8 + 1, 128 * 16 * 8 + 2, 128 * 16 * 8 + 3 };
		const rbx_gfx_layout lc = { 8, 8, 2, pc, x8, y8, 64 }, lt = { 8, 8, 4, pt, x8, y8, 64 },
		                     ls = { 8, 16, 4, ps, xs, y16, 128 };
		int rc = rbx_gfx_decode(&s_gchar, &lc, chars, 256 * 8);
		for (int i = 0; i < 2; i++)
			rc |= rbx_gfx_decode(&s_gspr[i], &ls, spr + 0x1000 * i, 128 * 16);
		for (int i = 0; i < 12; i++)
			rc |= rbx_gfx_decode(&s_gbg[i], &lt, bg + 0x1000 * i, 256 * 8);
		if (rc) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			cc_exit();
			return -1;
		}
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = SND_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 102;   // (SSG 0.40, FM 0.20)
	yc.gain[3] = 51;
	yc.port_a_read = latch1_r;
	yc.port_b_read = latch2_r;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: sound init failed", g->set);
		cc_exit();
		return -1;
	}
	const uint32_t rate = rbx_ym_rate(0);
	// the AY at about the YM's rate, put onto the YM's samples at the frame end
	int div = (int)((SND_CLOCK / 8 + rate / 2) / rate);
	if (div < 1) div = 1;
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, SND_CLOCK, AY8910_LEGACY_OUTPUT, 102, div, 0);   // (0.40)
	const uint32_t arate = ay8910_rate(&s_ay);
	s_mix_cap = (int)((rate > arate ? rate : arate) / 50) + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix2 = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_mix2 || !s_snap || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		cc_exit();
		return -1;
	}
	static const char *const names[4] = { "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	cc_reset();
	return 0;
}

static void cc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int n = 0, n2 = 0;
	// (MAME's time 0 is the start of a vblank: a frame here runs from line 240 to the next vblank, which ends it)
	for (int line = 0; line < LINES; line++) {
		m6809_run_until(&s_main, t.main_t += MAIN_LINE);
		m6809_run_until(&s_snd, t.snd_t += SND_LINE);
		const uint32_t c = (uint32_t)rbx_line_cycles(&t.snd_frac, SND_CLOCK, FRAME_MHZ, LINES);
		n += rbx_ym_advance(0, c, s_mix + n, s_mix_cap - n);
		n2 += ay8910_render(&s_ay, c, s_mix2 + n2, s_mix_cap - n2);
	}
	vblank_capture();
	m6809_set_irq(&s_main, 1);   // (irq0_line_assert)
	m6809_hold_irq(&s_snd);
	if (n && n2)   // (the AY onto the YM's samples, nearest)
		for (int i = 0; i < n; i++)
			s_mix[i] += s_mix2[(int)((int64_t)i * n2 / n)];
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	memset(s_mix2, 0, sizeof(int32_t) * (size_t)n2);
}

static int cc_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "citycon", &t, (uint32_t)offsetof(__typeof__(t), state_end));
	rc |= rbx_state_io(ctx, "cc_main", &s_main, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "cc_snd", &s_snd, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "cc_ay", &s_ay, ay8910_state_size());
	rc |= rbx_ym_state(0, ctx, load);
	return rc ? -1 : 0;
}

static int cc_save(void *ctx) { return cc_state(ctx, 0); }
static int cc_load(void *ctx) { return cc_state(ctx, 1); }
static int cc_supported(const char *machine) { return !strcmp(machine, "citycon:citycon"); }

const rbx_driver rbx_drv_citycon = { "Jaleco City Connection", cc_init, cc_exit, cc_reset, cc_frame, cc_save, cc_load,
                                     cc_supported, cc_render, NULL };
