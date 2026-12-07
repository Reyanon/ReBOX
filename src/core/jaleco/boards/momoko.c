/*  Momoko 120% (Jaleco, 1986). Ported from MAME 0.289 src/mame/jaleco/momoko.cpp (BSD-3-Clause, copyright-holders: Uki).
    Z80 at 5 MHz (IRQ 0 held at vblank), sound Z80 at 2.5 MHz (no interrupts) with two YM2203 at 1.25 MHz (SSG 0.15,
    FM 0.40; the second one's port A is the sound latch). Video: a background drawn from ROM maps (8x8 4bpp tiles,
    the colour map gives a priority bit: pens 8-15 of those tiles go over the "other" sprites), the first 9 sprites
    under it, the rest over it, a text layer of 8x1 characters coloured per line from PROMs, and an 8x8 2bpp
    foreground from ROM maps on top. Palette RAM xRGB 444 (big-endian). 60 Hz, 256 lines, visible 8-247 x 16-231.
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

#define LINES 256
#define FRAME_MHZ 60000
#define VIS_X0 8
#define VIS_Y0 16
#define VIS_W 240
#define VIS_H 216
#define CPU_CLOCK 5000000
#define SND_CLOCK 2500000
#define YM_CLOCK 1250000

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static const uint8_t *s_bgmap, *s_bgcol, *s_fgmap, *s_prom;
static rbx_gfx s_gtext, s_gbg, s_gfg, s_gspr;
static int s_port[5];
static z80 s_main, s_snd;
static const uint8_t *s_mmap[256], *s_zmap[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct mk_state {
	uint8_t ram[0x1000], spr[0x9c], pal[0x400], vram[0x400];
	uint8_t zram[0x800];
	uint8_t bg_scrolly[2], bg_scrollx[2], bgbank, latch;
	uint8_t fg_scrollx, fg_scrolly, fg_select, text_scrolly, text_mode, bg_select, bg_priority, bg_mask, fg_mask, flip;
	int main_irq, snd_irq;
	uint64_t main_frac, snd_frac, ym_frac;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t spr[0x9c], pal[0x400], vram[0x400];
	uint8_t bg_scrolly[2], bg_scrollx[2];
	uint8_t fg_scrollx, fg_scrolly, fg_select, text_scrolly, text_mode, bg_select, bg_priority, bg_mask, fg_mask, flip;
} *s_snap;

static uint8_t z_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- sound ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0x8800) return t->zram[a - 0x8000];
	if (a == 0xa000 || a == 0xa001) return rbx_ym_read(0, a & 1);
	if (a == 0xc000 || a == 0xc001) return rbx_ym_read(1, a & 1);
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800) t->zram[a - 0x8000] = v;
	else if (a == 0xa000 || a == 0xa001) rbx_ym_write(0, a & 1, v);
	else if (a == 0xc000 || a == 0xc001) rbx_ym_write(1, a & 1, v);
}
static uint8_t latch_r(void) { return t->latch; }

// ---- main ----
static void map_bank(void)
{
	for (int p = 0; p < 0x10; p++)
		s_mmap[0xf0 + p] = s_bgmap + (uint32_t)(t->bgbank & 0x1f) * 0x1000 + p * 256;
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xd000) return t->ram[a - 0xc000];
	if (a >= 0xd064 && a < 0xd100) return t->spr[a - 0xd064];
	if (a >= 0xd800 && a < 0xdc00) return t->pal[a - 0xd800];
	if (a >= 0xe000 && a < 0xe400) return t->vram[a - 0xe000];
	if (a >= 0xf000) return s_bgmap[(uint32_t)(t->bgbank & 0x1f) * 0x1000 + (a - 0xf000)];
	switch (a) {
	case 0xd400: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xd402: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xd406: return (uint8_t)rbx_port_read(s_port[2]);
	case 0xd407: return (uint8_t)rbx_port_read(s_port[3]);
	}
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xd000) t->ram[a - 0xc000] = v;
	else if (a >= 0xd064 && a < 0xd100) t->spr[a - 0xd064] = v;
	else if (a >= 0xd800 && a < 0xdc00) t->pal[a - 0xd800] = v;
	else if (a >= 0xe000 && a < 0xe400) t->vram[a - 0xe000] = v;
	else switch (a) {
	case 0xd402: t->flip = v & 1; break;
	case 0xd406: t->latch = v; break;
	case 0xdc00: t->fg_scrolly = v; break;
	case 0xdc01: t->fg_scrollx = v; break;
	case 0xdc02: t->fg_select = v & 0x0f; t->fg_mask = v & 0x10; break;
	case 0xe800: t->text_scrolly = v; break;
	case 0xe801: t->text_mode = v; break;
	case 0xf000: case 0xf001: t->bg_scrolly[a & 1] = v; break;
	case 0xf002: case 0xf003: t->bg_scrollx[a & 1] = v; break;
	case 0xf004: t->bgbank = v & 0x1f; map_bank(); break;
	case 0xf006: t->bg_select = v & 0x0f; t->bg_mask = v & 0x10; break;
	case 0xf007: t->bg_priority = v & 1; break;
	}
}

// ---- video ----
// (MAME's drawgfx onto the 256x256 screen clipped to the visible area; minpen: pens below it are not drawn)
static void draw_tile(const rbx_gfx *g, uint32_t code, int w, int h, uint16_t base, int fx, int fy, int px, int py, int minpen)
{
	const uint8_t *src = g->pix + (code % g->count) * (uint32_t)(w * h);
	for (int j = 0; j < h; j++) {
		const int y = py + j;
		if (y < VIS_Y0 || y >= VIS_Y0 + VIS_H) continue;
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch - VIS_X0;
		const uint8_t *r = src + (fy ? h - 1 - j : j) * w;
		for (int i = 0; i < w; i++) {
			const int x = px + i;
			if (x < VIS_X0 || x >= VIS_X0 + VIS_W) continue;
			const uint8_t p = r[fx ? w - 1 - i : i];
			if (p >= minpen)
				d[x] = (uint16_t)(base + p);
		}
	}
}

static void draw_bg(int flip, int high)
{
	const int dx = (7 - s_snap->bg_scrollx[0]) & 7, dy = (7 - s_snap->bg_scrolly[0]) & 7;
	const int rx = (s_snap->bg_scrollx[0] + s_snap->bg_scrollx[1] * 256) >> 3;
	const int ry = (s_snap->bg_scrolly[0] + s_snap->bg_scrolly[1] * 256) >> 3;
	for (int y = 0; y < 29; y++)
		for (int x = 0; x < 32; x++) {
			uint32_t chr = s_bgmap[((ry + y + 2) & 0x3ff) * 128 + ((rx + x) & 0x7f)];
			int col = s_bgcol[chr + s_snap->bg_select * 512 + s_snap->bg_priority * 256];
			chr += s_snap->bg_select * 512u;
			const int px = flip ? 248 - (8 * x + dx - 8) : 8 * x + dx - 6;
			const int py = flip ? 248 - (8 * y + dy + 9) : 8 * y + dy + 9;
			if (!high)
				draw_tile(&s_gbg, chr, 8, 8, (uint16_t)(256 + (col & 15) * 16), flip, flip, px, py, 0);
			else if (col & 0x10)   // (draw_bg_pri: pens 8 and up)
				draw_tile(&s_gbg, chr, 8, 8, (uint16_t)(256 + (col & 15) * 16), flip, flip, px, py, 8);
		}
}

static void draw_sprites(int start, int end, int flip)
{
	const uint8_t *s = s_snap->spr;
	for (int o = start; o < end; o += 4) {
		uint32_t chr = s[o + 1] | ((s[o + 2] & 0x60) << 3);
		chr = ((chr & 0x380) << 1) | (chr & 0x7f);
		const int col = s[o + 2] & 7;
		const int fx = ((s[o + 2] & 0x10) >> 4) ^ flip, fy = ((s[o + 2] & 0x08) >> 3) ^ flip;
		const int x = s[o + 3], y = s[o + 0];
		const int px = flip ? 248 - x : x, py = flip ? y + 1 : 239 - y;
		draw_tile(&s_gspr, chr, 8, 16, (uint16_t)(128 + col * 16), !fx, fy, px, py, 1);
	}
}

static void draw_text(int flip)
{
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {   // (MAME draws 16-239; the rest is clipped)
		int sy = y, col;
		if (s_snap->text_mode == 0)
			col = s_prom[(sy >> 3) + 0x100] & 0x0f;
		else {
			if (s_prom[y] < 0x08)
				sy += s_snap->text_scrolly;
			col = (s_prom[y] & 0x07) + 0x10;
		}
		const int dy = sy & 7;
		for (int x = 0; x < 32; x++) {
			const int ramoffset = (sy >> 3) * 32 + x;
			if (ramoffset >= 0x400)   // (high score table, no wrapping?)
				continue;
			const int px = flip ? 248 - x * 8 : x * 8, py = flip ? 255 - y : y;
			draw_tile(&s_gtext, s_snap->vram[ramoffset] * 8u + (uint32_t)dy, 8, 1, (uint16_t)(col * 4), flip, 0, px, py, 1);
		}
	}
}

static void draw_fg(int flip)
{
	const int dx = (7 - s_snap->fg_scrollx) & 7, dy = (7 - s_snap->fg_scrolly) & 7;
	const int rx = s_snap->fg_scrollx >> 3, ry = s_snap->fg_scrolly >> 3;
	for (int y = 0; y < 29; y++)
		for (int x = 0; x < 32; x++) {
			const uint32_t chr = s_fgmap[((ry + y + 34) & 0x3f) * 0x20 + ((rx + x) & 0x1f) + (s_snap->fg_select & 3) * 0x800];
			const int px = flip ? 248 - (8 * x + dx - 8) : 8 * x + dx - 6;
			const int py = flip ? 248 - (8 * y + dy + 9) : 8 * y + dy + 9;
			draw_tile(&s_gfg, chr, 8, 8, 0, flip, flip, px, py, 1);
		}
}

static void mk_render(void)
{
	for (int i = 0; i < 512; i++) {   // (xRGB 444, big-endian)
		const uint32_t w = (uint32_t)s_snap->pal[i * 2] << 8 | s_snap->pal[i * 2 + 1];
		rbx_video.palette[i] = ((w >> 8) & 15) * 0x110000u | ((w >> 4) & 15) * 0x1100u | (w & 15) * 0x11u;
	}
	const int flip = s_snap->flip;
	if (!s_snap->bg_mask)
		draw_bg(flip, 0);
	else
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < VIS_W; x++)
				rbx_video.bitmap[y * rbx_video.pitch + x] = 256;
	draw_sprites(0, 9 * 4, flip);
	if (!s_snap->bg_mask)
		draw_bg(flip, 1);
	draw_sprites(9 * 4, (int)sizeof(s_snap->spr), flip);
	draw_text(flip);
	if (!s_snap->fg_mask)
		draw_fg(flip);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->pal, t->pal, sizeof(t->pal));
	memcpy(s_snap->vram, t->vram, sizeof(t->vram));
	memcpy(s_snap->bg_scrolly, t->bg_scrolly, 2);
	memcpy(s_snap->bg_scrollx, t->bg_scrollx, 2);
	s_snap->fg_scrollx = t->fg_scrollx;
	s_snap->fg_scrolly = t->fg_scrolly;
	s_snap->fg_select = t->fg_select;
	s_snap->text_scrolly = t->text_scrolly;
	s_snap->text_mode = t->text_mode;
	s_snap->bg_select = t->bg_select;
	s_snap->bg_priority = t->bg_priority;
	s_snap->bg_mask = t->bg_mask;
	s_snap->fg_mask = t->fg_mask;
	s_snap->flip = (uint8_t)((t->flip ^ rbx_port_read(s_port[4])) & 1);
	rbx_video_frame_done();
}

// ---- frame ----
static void mk_frame(void)
{
	static int32_t tmp[1024];
	rbx_audio.frame_mhz = FRAME_MHZ;
	// (MAME's time 0 is the start of a vblank: a frame runs to the next one, where the screen is drawn and the
	// interrupt comes)
	for (int line = 0; line < LINES; line++) {
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&t->main_frac, CPU_CLOCK, FRAME_MHZ, LINES), &t->main_irq, 1);
		z80_run(&s_snd, s_snd.cyc + (unsigned long)rbx_line_cycles(&t->snd_frac, SND_CLOCK, FRAME_MHZ, LINES), &t->snd_irq, 1);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		rbx_ym_advance(1, clocks, tmp, 1024);
	}
	vblank_capture();
	s_main.int_data = 0xff;
	t->main_irq = 1;
	rbx_ym_async_take(0, s_mix, s_mix_n);
	rbx_ym_async_take(1, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = z_in;
	z->port_out = z_out;
	z->read_map = map;
}

static void mk_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct mk_state, state_end));
	map_bank();
	z_setup(&s_main, main_read, main_write, s_mmap);
	z_setup(&s_snd, snd_read, snd_write, s_zmap);
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	s_mix_n = 0;
}

static void mk_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gtext);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int mk_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t s1, s2, s3, s4, s5, s6, s7, s8;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	const uint8_t *text = rbx_region("text", &s1), *fg = rbx_region("fg_gfx", &s2), *spr = rbx_region("spr_gfx", &s3),
	              *bg = rbx_region("bg_gfx", &s4);
	s_bgmap = rbx_region("bg_map", &s5);
	s_bgcol = rbx_region("bg_col_map", &s6);
	s_fgmap = rbx_region("fg_map", &s7);
	s_prom = rbx_region("proms", &s8);
	if (!s_rom || !s_zrom || !text || s1 < 0x1000 || !fg || s2 < 0x1000 || !spr || s3 < 0x10000 || !bg || s4 < 0x20000 ||
	    !s_bgmap || s5 < 0x20000 || !s_bgcol || s6 < 0x2000 || !s_fgmap || s7 < 0x4000 || !s_prom || s8 < 0x120) {
		rbx_fail("%s: ROM regions missing", g->set);
		mk_exit();
		return -1;
	}
	{	// charlayout1 (8x1), tilelayout, charlayout, spritelayout
		static const uint32_t p2[2] = { 4, 0 }, xc[8] = { 0, 1, 2, 3, 16384, 16385, 16386, 16387 };
		static const uint32_t y1[1] = { 0 }, yc[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t pt[4] = { 4, 0, 12, 8 }, ps[4] = { 12, 8, 4, 0 };
		static const uint32_t xt[8] = { 0, 1, 2, 3, 32768, 32769, 32770, 32771 };
		static uint32_t y16[16];
		for (int i = 0; i < 16; i++)
			y16[i] = (uint32_t)i * 16;
		const rbx_gfx_layout l_text = { 8, 1, 2, p2, xc, y1, 8 }, l_fg = { 8, 8, 2, p2, xc, yc, 64 };
		const rbx_gfx_layout l_bg = { 8, 8, 4, pt, xt, y16, 128 }, l_spr = { 8, 16, 4, ps, xt, y16, 256 };
		if (rbx_gfx_decode(&s_gtext, &l_text, text, 2048) || rbx_gfx_decode(&s_gfg, &l_fg, fg, 256 * 8) ||
		    rbx_gfx_decode(&s_gbg, &l_bg, bg, (8192 - 256) * 16) || rbx_gfx_decode(&s_gspr, &l_spr, spr, (2048 - 128) * 32)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			mk_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 38;   // (SSG 0.15, FM 0.40)
	yc.gain[3] = 102;
	if (!s_snap || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		mk_exit();
		return -1;
	}
	yc.port_a_read = latch_r;
	if (rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1)) {
		rbx_fail("%s: out of memory", g->set);
		mk_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 512)) {
		rbx_fail("%s: out of memory", g->set);
		mk_exit();
		return -1;
	}
	memset(s_mmap, 0, sizeof(s_mmap));
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0xc0; p++)
		if ((uint32_t)p * 256 + 256 <= s_rom_size)
			s_mmap[p] = s_rom + p * 256;
	for (int p = 0; p < 0x80; p++)
		if ((uint32_t)p * 256 + 256 <= s_zrom_size)
			s_zmap[p] = s_zrom + p * 256;
	static const char *const names[5] = { "IN0", "IN1", "DSW0", "DSW1", "FAKE" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	mk_reset();
	return 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = map;
		*z = c;
	}
	return rc;
}

static int mk_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "momoko", t, (uint32_t)offsetof(struct mk_state, state_end));
	rc |= z_state(ctx, "mk_main", &s_main, load, main_read, main_write, s_mmap);
	rc |= z_state(ctx, "mk_snd", &s_snd, load, snd_read, snd_write, s_zmap);
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	if (!rc && load)
		map_bank();
	return rc ? -1 : 0;
}

static int mk_save(void *ctx) { return mk_state(ctx, 0); }
static int mk_load(void *ctx) { return mk_state(ctx, 1); }
static int mk_supported(const char *machine) { return !strcmp(machine, "momoko"); }

const rbx_driver rbx_drv_momoko = { "Jaleco Momoko 120%", mk_init, mk_exit, mk_reset, mk_frame, mk_save, mk_load,
                                    mk_supported, mk_render, NULL };
