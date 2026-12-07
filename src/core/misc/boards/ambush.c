/*  Tecfri's Ambush hardware: Ambush, and the Mario Bros. / Donkey Kong 3 bootlegs on it.
    Ported from MAME 0.289 src/mame/tecfri/ambush.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari, Dirk Best).
    One Z80 at 3.072 MHz (the vblank IRQ, HOLD), two AY-3-8912s (port A: the buttons / the joystick). A 32 x 32
    tilemap of 8x8 2 bpp characters (the attribute RAM a line per four rows; Ambush: a scroll per column, the tiles of
    attribute bit 4 over the sprites) and 128 sprites of 16x16 (or 8x8) from the same graphics; the bootlegs: no
    scroll, their own sprite format (Mario: 3 bpp sprites, 8 pens a character colour). 256 x 224 of 384 x 264 at
    6.144 MHz. The flipped tilemap as MAME's tilemap_t (mirrored in the 384 x 264 screen bitmap).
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

#define CPU_HZ 3072000u
#define LINES 264
#define LINE_CYC 192                      // 384 pixels at 6.144 MHz, the CPU at half
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define FPS_MHZ 60606                     // 6.144 MHz / (384 x 264)
#define AY_DIV 4

enum { M_AMBUSH, M_MARIOBL, M_MARIOBLA, M_DKONG3ABL };
static int s_m;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_chr, s_spr;
static uint32_t s_pens[256];
static int s_buttons, s_joystick, s_sw1;
static z80 s_cpu;
static ay8910_t s_ay[2];
static int32_t s_mix[1024];

static struct ambush_state {
	uint8_t ram[0x1000], cram[0x200];     // (the main RAM; Ambush's 0xc000-0xc1ff: the scroll RAM at 0x80, the attributes 0x100)
	uint8_t spr[0x200], attr[0x100], vram[0x400], scroll[0x20];
	uint8_t latch[2], color_bank, flip;
	int irq;
	unsigned long tgt;                    // (the CPU's next line end)
	uint8_t state_end;
} b;

static struct {
	uint8_t spr[0x200], attr[0x100], vram[0x400], scroll[0x20];
	uint8_t color_bank, flip;
} *s_snap;

// ---- the CPU ----
static uint8_t port_r(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t ay_a0(void *u) { (void)u; return port_r(s_buttons); }
static uint8_t ay_a1(void *u) { (void)u; return port_r(s_joystick); }

static uint8_t *ram_at(uint16_t a)   // the RAM areas of the map, NULL: not RAM
{
	if (s_m == M_AMBUSH) {
		if (a >= 0x8000 && a < 0x8800) return b.ram + (a & 0x7ff);
		if (a >= 0xc080 && a < 0xc0a0) return b.scroll + (a & 0x1f);
		if (a >= 0xc000 && a < 0xc100) return b.cram + (a & 0xff);
		if (a >= 0xc100 && a < 0xc200) return b.attr + (a & 0xff);
		if (a >= 0xc200 && a < 0xc400) return b.spr + (a & 0x1ff);
		if (a >= 0xc400 && a < 0xc800) return b.vram + (a & 0x3ff);
		return NULL;
	}
	if (a >= 0x6000 && a < 0x7000) return b.ram + (a & 0xfff);
	if (a >= 0x7000 && a < 0x7200) return b.spr + (a & 0x1ff);
	if (a >= 0x7200 && a < 0x7300) return b.attr + (a & 0xff);
	if (a >= 0x7380 && a < 0x73a0) return b.scroll + (a & 0x1f);
	if (a >= 0x7300 && a < 0x7400) return b.cram + (a & 0xff);
	if (a >= 0x7400 && a < 0x7800) return b.vram + (a & 0x3ff);
	return NULL;
}
static int is_rom(uint16_t a)
{
	if (s_m == M_AMBUSH) return a < 0x8000;
	return a < 0x6000 || (a >= 0x8000 && a < 0xa000) || (a >= 0xb000 && a < 0xc000) || a >= 0xe000;
}
static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (is_rom(a)) return a < s_rom_size ? s_rom[a] : 0;
	uint8_t *p = ram_at(a);
	if (p) return *p;
	if (s_m == M_AMBUSH && a == 0xc800) return port_r(s_sw1);
	if (s_m != M_AMBUSH && a == 0xa100) return port_r(s_sw1);
	return 0;   // (0xa000: the watchdog)
}
static void latch_bit(int l, int q, int d)   // the LS259 outputs used
{
	b.latch[l] = (uint8_t)((b.latch[l] & ~(1u << q)) | (unsigned)d << q);
	if (s_m == M_AMBUSH) {
		if (l == 0 && q == 4) b.flip = (uint8_t)d;
		if (q == 5) b.color_bank = (uint8_t)((b.color_bank & ~(1u << l)) | (unsigned)d << l);
	} else if (q == (s_m == M_MARIOBLA ? 5 : 6))
		b.color_bank = (uint8_t)((b.color_bank & 2) | d);
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (is_rom(a)) return;
	uint8_t *p = ram_at(a);
	if (p) { *p = v; return; }
	if (s_m == M_AMBUSH && a >= 0xcc00 && a < 0xcc08) {   // output_latches_w: data bit 0 / 1 to the two LS259s
		latch_bit(0, a & 7, v & 1);
		latch_bit(1, a & 7, (v >> 1) & 1);
	} else if (s_m != M_AMBUSH && a >= 0xa200 && a < 0xa208) {
		latch_bit(0, a & 7, v & 1);
	}
}
static uint8_t io_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p == 0x00) return ay8910_data_r(&s_ay[0]);
	if (p == 0x80) return ay8910_data_r(&s_ay[1]);
	return 0xff;
}
static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00) ay8910_address_w(&s_ay[0], v);
	else if (p == 0x01) ay8910_data_w(&s_ay[0], v);
	else if (p == 0x80) ay8910_address_w(&s_ay[1], v);
	else if (p == 0x81) ay8910_data_w(&s_ay[1], v);
}

// ---- the video ----
static void draw_gfx(const rbx_gfx *g, uint32_t code, uint16_t base, int fx, int fy, int sx, int sy)
{
	const int w = g->width, h = g->height;
	const uint8_t *t = g->pix + rbx_wrap(code, g->count) * (uint32_t)(w * h);
	for (int yy = 0; yy < h; yy++) {
		const int y = sy + yy - VIS_Y0;
		if ((unsigned)y >= VIS_H)
			continue;
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *row = t + (fy ? h - 1 - yy : yy) * w;
		for (int xx = 0; xx < w; xx++) {
			const int x = sx + xx;
			const uint8_t p = row[fx ? w - 1 - xx : xx];
			if (p && (unsigned)x < VIS_W)
				d[x] = (uint16_t)(base + p);
		}
	}
}
// the tilemap: pass 0 = opaque, all tiles (the bootlegs: pen 0 left as the background's pen 0); pass 1 = Ambush's
// category 1 tiles, pen 0 transparent
static void draw_tiles(int pass)
{
	const int flip = s_m == M_AMBUSH && s_snap->flip;
	const int gran = s_m == M_MARIOBL || s_m == M_MARIOBLA ? 8 : 4;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int sy = y + VIS_Y0;
		for (int x = 0; x < VIS_W; x++) {
			// (tilemap_t: the pixmap flipped, xvalue 384 - 256 when flipped; the column scroll of the logical column,
			// yvalue = -scroll, or 264 - 256 + scroll when flipped)
			const int px = flip ? (x - 128) & 255 : x;
			const int lx = flip ? 255 - px : px;
			int ly;
			if (s_m == M_AMBUSH) {
				const int s = s_snap->scroll[lx >> 3] + 1;
				const int py = flip ? (sy - (8 + s)) & 255 : (sy + s) & 255;
				ly = flip ? 255 - py : py;
			} else
				ly = sy;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t at = s_snap->attr[((ti >> 2) & 0xe0) | (ti & 0x1f)], v = s_snap->vram[ti];
			uint32_t code;
			int color;
			if (s_m == M_AMBUSH) {
				if (pass && !(at & 0x10))
					continue;
				code = (uint32_t)(at & 0x60) << 3 | v;
				color = (s_snap->color_bank << 4) | (at & 0x0f);
			} else if (s_m == M_DKONG3ABL) {
				code = (uint32_t)(at & 0x40) << 2 | v;
				color = ((at >> 6) & 1) << 5 | ((at >> 6) & 1) << 4 | (at & 7);
			} else {
				code = (uint32_t)(at & 0x40) << 2 | v;
				color = ((at & 0x40) >> 2) | 8 | (v >> 5);
			}
			const uint8_t p = s_chr.pix[rbx_wrap(code, s_chr.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (p)
				d[x] = (uint16_t)(color * gran + p);
			else if (!pass && s_m == M_AMBUSH)
				d[x] = (uint16_t)(color * gran);
		}
	}
}
static void am_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	for (int y = 0; y < VIS_H; y++)
		memset(rbx_video.bitmap + y * rbx_video.pitch, 0, VIS_W * sizeof(uint16_t));
	draw_tiles(0);
	const uint8_t *spr = s_snap->spr;
	const int bpp_pens = s_m == M_MARIOBL || s_m == M_MARIOBLA ? 8 : 4;
	for (int offs = 0x200 - 4; offs >= 0; offs -= 4) {   // (the later drawn on top)
		const uint8_t *s = spr + offs;
		if (s_m == M_AMBUSH) {
			int sx = s[3], sy = s[0];
			const int wrap = (s[2] >> 4) & 1;
			if (sy == 0x00 || sy == 0xff)
				continue;
			if ((sx < 0x40 && wrap) || (sx >= 0xc0 && !wrap))
				continue;
			const int big = (s[2] >> 7) & 1;
			uint32_t code = (uint32_t)(s[2] & 0x60) << 1 | (s[1] & 0x3f);
			if (big) {
				if (!s_snap->flip) sy = 240 - sy;
				else sx = 240 - sx;
			} else {
				code <<= 2;
				if (!s_snap->flip) sy = 248 - sy;
				else sx = 248 - sx;
			}
			int fx = (s[1] >> 6) & 1, fy = (s[1] >> 7) & 1;
			if (s_snap->flip) {
				fx = !fx;
				fy = !fy;
			}
			const int color = (s_snap->color_bank << 4) | (s[2] & 0x0f);
			draw_gfx(big ? &s_spr : &s_chr, code, (uint16_t)(color * 4), fx, fy, sx, sy);
		} else {
			const int sx = s[0];
			int sy = s[3];
			if (sy == 0x00 || sy == 0xff)
				continue;
			sy = 240 - sy;
			const int fx = (s[1] >> 7) & 1, fy = (s[2] >> 7) & 1;
			const uint32_t code = (uint32_t)(s[1] & 0x40) << 1 | (s[2] & 0x7f);
			const int color = (s_snap->color_bank << 4) | (s[1] & 0x0f);
			draw_gfx(&s_spr, code, (uint16_t)(color * bpp_pens), fx, fy, sx, sy);
		}
	}
	if (s_m == M_AMBUSH)
		draw_tiles(1);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->attr, b.attr, sizeof(b.attr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	s_snap->color_bank = b.color_bank;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- the frame (from the vblank's start: line 240) ----
static void am_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	b.irq = 1;   // (irq0_line_hold at the vblank)
	for (int line = 0; line < LINES; line++) {
		b.tgt += LINE_CYC;
		z80_run(&s_cpu, b.tgt, &b.irq, 1);
		const uint32_t clocks = LINE_CYC / 2;   // (the AYs at the CPU clock / 2)
		int n = 0;
		for (int i = 0; i < 2; i++)
			n = ay8910_render(&s_ay[i], clocks, s_mix, 1024);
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
	z->port_in = io_in;
	z->port_out = io_out;
	z->userdata = NULL;
	z->op_rom = NULL;
}

static void ay_setup(void)
{
	s_ay[0].port_a_read = ay_a0;
	s_ay[1].port_a_read = ay_a1;
}

static void am_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	s_cpu.int_data = 0xff;
	b.tgt = s_cpu.cyc;
	for (int i = 0; i < 2; i++)
		ay8910_reset(&s_ay[i]);
}

static int am_supported(const char *machine)
{
	return !strcmp(machine, "ambush") || !strcmp(machine, "mariobl") || !strcmp(machine, "mariobla") ||
	       !strcmp(machine, "dkong3abl");
}

static void am_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr);
	rbx_gfx_free(&s_spr);
	free(s_snap);
	s_snap = NULL;
}

static void palette_init(const uint8_t *prom, uint32_t size)
{
	for (int c = 0; c < 256; c++) {
		if (s_m == M_DKONG3ABL) {   // dkong3_palette: inverted 4-bit weights, blue from the second half
			const uint8_t v = prom[c], w = (uint32_t)c + 0x200 < size ? prom[c + 0x200] : 0;
			const int r = 255 - (0x0e * ((v >> 4) & 1) + 0x1f * ((v >> 5) & 1) + 0x43 * ((v >> 6) & 1) + 0x8f * ((v >> 7) & 1));
			const int g = 255 - (0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1));
			const int bb = 255 - (0x0e * (w & 1) + 0x1f * ((w >> 1) & 1) + 0x43 * ((w >> 2) & 1) + 0x8f * ((w >> 3) & 1));
			s_pens[c] = (uint32_t)(r << 16 | g << 8 | bb);
			continue;
		}
		// (mariobl_palette: bitswap<9>(c, 2, 7, 6, 8, 5, 4, 3, 1, 0), bit 8 of c being 0)
		const int i = s_m == M_AMBUSH ? c : ((c >> 2) & 1) << 8 | (c & 0xc0) | ((c >> 5) & 1) << 4 |
		              ((c >> 4) & 1) << 3 | ((c >> 3) & 1) << 2 | (c & 3);
		const uint8_t v = (uint32_t)i < size ? prom[i] : 0;
		const int r = 0x21 * (v & 1) + 0x47 * ((v >> 1) & 1) + 0x97 * ((v >> 2) & 1);
		const int g = 0x21 * ((v >> 3) & 1) + 0x47 * ((v >> 4) & 1) + 0x97 * ((v >> 5) & 1);
		const int bb = 0x52 * ((v >> 6) & 1) + 0xad * ((v >> 7) & 1);
		s_pens[c] = (uint32_t)(r << 16 | g << 8 | bb);
	}
}

static int am_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "mariobl") ? M_MARIOBL : !strcmp(g->machine, "mariobla") ? M_MARIOBLA :
	      !strcmp(g->machine, "dkong3abl") ? M_DKONG3ABL : M_AMBUSH;
	uint32_t g1s = 0, g2s = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *prom = rbx_region("colors", &ps);
	const uint8_t *g2 = s_m == M_AMBUSH ? g1 : rbx_region("gfx2", &g2s);
	if (s_m == M_AMBUSH)
		g2s = g1s;
	if (!s_rom || !g1 || g1s < 16 || !g2 || g2s < 32 || !prom || ps < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	palette_init(prom, ps);
	{
		// gfx_8x8x2_planar (RGN_FRAC(1, 2) planes); spritelayout (2 bpp, RGN_FRAC(1, 2)) / spritelayout_mariobl (3 bpp)
		const uint32_t half = g1s / 2 * 8;
		const uint32_t cp[2] = { half, 0 };
		static const uint32_t cx[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sx[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 };
		static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
		const int mario = s_m == M_MARIOBL || s_m == M_MARIOBLA;
		const uint32_t third = g2s / 3 * 8, shalf = g2s / 2 * 8;
		const uint32_t sp3[3] = { 2 * third, third, 0 }, sp2[2] = { shalf, 0 };
		const rbx_gfx_layout lc = { 8, 8, 2, cp, cx, cy, 64 };
		const rbx_gfx_layout ls = { 16, 16, mario ? 3 : 2, mario ? sp3 : sp2, sx, sy, 256 };
		// (RGN_FRAC(1, n): the element count of one plane's part)
		if (rbx_gfx_decode(&s_chr, &lc, g1, g1s / 2) || rbx_gfx_decode(&s_spr, &ls, g2, mario ? g2s / 3 : g2s / 2)) {
			rbx_fail("%s: out of memory", g->set);
			am_exit();
			return -1;
		}
	}
	s_buttons = rbx_port_find("buttons");
	s_joystick = rbx_port_find("joystick");
	s_sw1 = rbx_port_find("sw1");
	for (int i = 0; i < 2; i++)   // (0.33 each; MAME's default legacy output)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, CPU_HZ / 2, AY8910_LEGACY_OUTPUT, 84, AY_DIV, 0);
	ay_setup();
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		am_exit();
		return -1;
	}
	am_reset();
	return 0;
}

static int am_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "ambush", &b, (uint32_t)offsetof(struct ambush_state, state_end));
	for (int i = 0; i < 2; i++) {
		static const char *const n[2] = { "ay0", "ay1" };
		rc |= rbx_state_io(ctx, n[i], &s_ay[i], ay8910_state_size());
	}
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
		ay_setup();
	}
	return rc ? -1 : 0;
}

static int am_save(void *ctx) { return am_state_io(ctx, 0); }
static int am_load(void *ctx) { return am_state_io(ctx, 1); }

const rbx_driver rbx_drv_ambush = { "Tecfri Ambush", am_init, am_exit, am_reset, am_frame, am_save, am_load,
                                    am_supported, am_render, NULL };
