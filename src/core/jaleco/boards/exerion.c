/*  Jaleco Exerion (EX-8313 + EX-8315). Ported from MAME 0.289 src/mame/jaleco/exerion.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles).
    Z80 at 3.328 MHz (19.968 MHz / 6; no interrupt but the coin's NMI, the vblank polled) with two AY-3-8910 at
    1.664 MHz (the second one's ports: a "protection" toggle); a second Z80 at 3.328 MHz (not on Irion) that writes the
    background latches line by line, timed by the horizontal counter it reads. Video (raw: 6.656 MHz pixels, 424 x 256,
    visible 96-415 x 16-239, about 61 Hz): four 2-bit background layers from ROM mixed through a PROM, 16x16 / 32x32
    sprites, the 512x256 text layer on top. Palette: 32 colours through resistor networks, looked up by PROMs.
    The latches change in the middle of the screen (MAME's partial updates: the lines are drawn up to the line before
    the write), so the picture is drawn on the emulation side as the frame runs.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"
#include "jal8.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define LINE_CYCLES 212          // (424 pixels at 6.656 MHz, the CPU at half that)
#define FRAME_MHZ 61321          // (6.656 MHz / (424 x 256))
#define HTOTAL 424
#define VIS_X0 96
#define VIS_W 320
#define VIS_Y0 16
#define VIS_H 224
#define AY_CLOCK 1664000
#define AY_DIV 4
#define MIX_CAP 2048

static int s_has_sub;
static uint8_t *s_rom, *s_srom, *s_mixer;
static uint32_t s_rom_size, s_srom_size;
static uint32_t s_pens[0x300];
static uint8_t s_strans[0x200];          // (sprite pens whose colour is the transparent one, 0x10)
static uint16_t *s_bggfx;                // 4 x 256 x 256 (video_start's decoding)
static rbx_gfx s_gchar, s_gspr;
static int s_port[6];
static z80 s_main, s_sub;
static const uint8_t *s_map_main[256], *s_map_sub[256];
static ay8910_t s_ay[2];
static int32_t s_mix[MIX_CAP];
static uint16_t *s_fb, *s_shown;         // (the frame being drawn / the captured one)

static struct {
	uint8_t ram[0x800], vram[0x800], spr[0x80], ram2[0x380], sram[0x800];
	uint8_t latch, flip, char_palette, sprite_palette, char_bank;
	uint8_t bgl[13];
	uint8_t porta, portb, coin_prev;
	int line, last_line;
	unsigned long sub_line_start;
	int irq_main, irq_sub;
	uint64_t ay_frac;
	uint8_t state_end;
} t;

static uint8_t z_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

static int in_vblank(void) { return t.line >= VIS_Y0 + VIS_H || t.line < VIS_Y0; }

// ---- video (the partial updates) ----
static void draw_lines(int y0, int y1)   // screen lines y0..y1 with the state as it is now
{
	if (y0 < VIS_Y0) y0 = VIS_Y0;
	if (y1 > VIS_Y0 + VIS_H - 1) y1 = VIS_Y0 + VIS_H - 1;
	if (y0 > y1) return;
	const int flip = t.flip;
	// the background (draw_background)
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = s_fb + (y - VIS_Y0) * VIS_W;
		const uint16_t *src[4];
		int xo[4], st[4], sp[4];
		for (int k = 0; k < 4; k++) {
			src[k] = s_bggfx + k * 65536 + t.bgl[1 + 2 * k] * 256;
			xo[k] = t.bgl[2 * k];
			st[k] = t.bgl[8 + k] & 0x0f;
			sp[k] = t.bgl[8 + k] >> 4;
		}
		const uint8_t *mixer = s_mixer + ((t.bgl[12] << 4) & 0xf0);
		const int pen_base = 0x200 + ((t.bgl[12] >> 4) << 4);
		for (int x = 0x20; x < VIS_X0 + VIS_W; x++) {
			if (x >= VIS_X0) {
				uint16_t combined = 0;
				for (int k = 0; k < 4; k++)
					if ((st[k] ^ sp[k]) & 0x10) combined |= src[k][xo[k] & 0xff];
				const int lookup = mixer[combined >> 8] & 3;
				d[x - VIS_X0] = (uint16_t)(pen_base | (lookup << 2) | ((combined >> (2 * lookup)) & 3));
			}
			for (int k = 0; k < 4; k++) {
				if (!flip) {
					if (!(++xo[k] & 0x1f)) st[k]++, sp[k]++;
				} else {
					if (!(xo[k]-- & 0x1f)) st[k]++, sp[k]++;
				}
			}
		}
	}
	// sprites
	for (int i = 0; i < 0x80; i += 4) {
		const uint8_t *s = &t.spr[i];
		const int flags = s[0];
		int y = s[1] ^ 255;
		int code = s[2];
		int x = s[3] * 2 + 72;
		int xflip = flags & 0x80, yflip = flags & 0x40;
		const int doubled = flags & 0x10, wide = flags & 0x08;
		int code2 = code;
		const int color = ((flags >> 1) & 3) | ((code >> 5) & 4) | (code & 8) | (t.sprite_palette * 16);
		const int size = doubled ? 32 : 16, sc = doubled ? 2 : 1;
		if (flip) {
			x = 64 * 8 - size - x;
			y = 32 * 8 - size - y;
			if (wide) y -= size;
			xflip = !xflip;
			yflip = !yflip;
		}
		int codes[2], ys[2], n = 0;
		if (wide) {
			if (yflip) code |= 0x10, code2 &= ~0x10;
			else code &= ~0x10, code2 |= 0x10;
			codes[n] = code2; ys[n++] = y + size;
		}
		codes[n] = code; ys[n++] = y;
		const int base = 256 + color * 4;
		for (int k = 0; k < n; k++) {
			const uint8_t *g = s_gspr.pix + (uint32_t)(codes[k] % (int)s_gspr.count) * 256;
			for (int j = 0; j < size; j++) {
				const int yy = ys[k] + j;
				if (yy < y0 || yy > y1) continue;
				uint16_t *d = s_fb + (yy - VIS_Y0) * VIS_W;
				const int sy = j / sc;
				const uint8_t *r = g + (yflip ? 15 - sy : sy) * 16;
				for (int ii = 0; ii < size; ii++) {
					const int xx = x + ii;
					if (xx < VIS_X0 || xx >= VIS_X0 + VIS_W) continue;
					const int sx = ii / sc;
					const int pen = base + r[xflip ? 15 - sx : sx];
					if (!s_strans[pen])
						d[xx - VIS_X0] = (uint16_t)pen;
				}
			}
		}
		if (doubled) i += 4;
	}
	// the text layer (pen 0 transparent)
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = s_fb + (y - VIS_Y0) * VIS_W;
		const int ly = flip ? 255 - y : y;
		for (int x = VIS_X0; x < VIS_X0 + VIS_W; x++) {
			const int lx = flip ? 511 - x : x;
			const uint8_t v = t.vram[(ly >> 3) * 64 + (lx >> 3)];
			const uint32_t code = v + 256u * t.char_bank;
			const uint8_t p = s_gchar.pix[(code % s_gchar.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (p)
				d[x - VIS_X0] = (uint16_t)((((v & 0xf0) >> 4) + t.char_palette * 16) * 4 + p);
		}
	}
}

static void update_partial(int line)   // (up to and including the line)
{
	if (line > VIS_Y0 + VIS_H - 1) line = VIS_Y0 + VIS_H - 1;
	if (line < t.last_line) return;
	draw_lines(t.last_line, line);
	t.last_line = line + 1;
}

// ---- main CPU ----
static uint8_t porta_r(void *u) { (void)u; t.porta ^= 0x40; return t.porta; }
static void portb_w(void *u, uint8_t v) { (void)u; t.porta = s_rom_size > 0x5f76 ? s_rom[0x5f76] : 0; t.portb = v; }

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x6008 && a <= 0x600b) {   // protection_r
		if (s_main.pc == 0x4143)
			return s_rom[0x33c0 + (t.ram[0xd] << 2) + (a - 0x6008)];
		return t.ram[a - 0x6000];
	}
	if (a < 0x6800) return t.ram[a - 0x6000];
	if (a >= 0x8000 && a < 0x8800) return t.vram[a - 0x8000];
	if (a >= 0x8800 && a < 0x8880) return t.spr[a - 0x8800];
	if (a >= 0x8880 && a < 0x8c00) return t.ram2[a - 0x8880];
	switch (a) {
	case 0xa000: {   // (controls_r: the cocktail flip bit muxes the players)
		const uint8_t start = (uint8_t)rbx_port_read(s_port[0]) & 0xc0;
		return (uint8_t)((rbx_port_read(s_port[4 + (t.flip & 1)]) & 0x3f) | start);
	}
	case 0xa800: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xb000: return (uint8_t)((rbx_port_read(s_port[2]) & ~1u) | (in_vblank() ? 1 : 0));
	case 0xd802: return ay8910_data_r(&s_ay[1]);
	}
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x6000 && a < 0x6800) t.ram[a - 0x6000] = v;
	else if (a >= 0x8000 && a < 0x8800) t.vram[a - 0x8000] = v;
	else if (a >= 0x8800 && a < 0x8880) t.spr[a - 0x8800] = v;
	else if (a >= 0x8880 && a < 0x8c00) t.ram2[a - 0x8880] = v;
	else switch (a) {
	case 0xc000:   // videoreg_w
		t.flip = v & 1;
		t.char_palette = (v & 6) >> 1;
		t.char_bank = (v & 8) >> 3;
		t.sprite_palette = (v & 0xc0) >> 6;
		break;
	case 0xc800: t.latch = v; break;
	case 0xd000: case 0xd001: ay8910_write(&s_ay[0], a & 1, v); break;
	case 0xd800: case 0xd801: ay8910_write(&s_ay[1], a & 1, v); break;
	}
}

// ---- sub CPU ----
static uint8_t sub_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0x4000 && a < 0x4800) return t.sram[a - 0x4000];
	if (a == 0x6000) return t.latch;
	if (a == 0xa000) {   // video_timing_r
		unsigned long c = s_sub.cyc - t.sub_line_start;
		int hpos = (int)(c * 2);
		if (hpos >= HTOTAL) hpos = HTOTAL - 1;
		const uint16_t hcounter = (uint16_t)(hpos + 0x200 - HTOTAL);
		uint8_t snmi = 1;
		const int vb = in_vblank();
		if ((hcounter & 0x180) == 0x180 && !vb)
			snmi = !((hcounter >> 6) & 1);
		return (uint8_t)(vb << 1 | snmi);
	}
	return 0;
}
static void sub_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4800) t.sram[a - 0x4000] = v;
	else if (a >= 0x8000 && a <= 0x800c) {   // video_latch_w
		if (t.line > 0)
			update_partial(t.line - 1);
		t.bgl[a - 0x8000] = v;
	}
}

// ---- frame ----
static void vblank_capture(void)
{
	update_partial(VIS_Y0 + VIS_H - 1);
	rbx_video_wait_idle();
	memcpy(s_shown, s_fb, VIS_W * VIS_H * sizeof(uint16_t));
	rbx_video_frame_done();
}

static void ex_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_shown + y * VIS_W, VIS_W * sizeof(uint16_t));
}

static void ex_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// the coin: the NMI line cleared while the coin is in, asserted when it is out (an NMI on its release)
	const uint8_t coin = (uint8_t)(rbx_port_read(s_port[3]) & 1);
	if (t.coin_prev && !coin)
		z80_gen_nmi(&s_main);
	t.coin_prev = coin;
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		t.line = line;
		if (line == 0)
			t.last_line = 0;
		if (line == VIS_Y0 + VIS_H)
			vblank_capture();
		const unsigned long me = s_main.cyc + LINE_CYCLES;
		z80_run(&s_main, me, &t.irq_main, 0);
		if (s_has_sub) {
			t.sub_line_start = s_sub.cyc;
			z80_run(&s_sub, s_sub.cyc + LINE_CYCLES, &t.irq_sub, 0);
			t.sub_line_start = 0;
		}
		const uint32_t ac = (uint32_t)rbx_line_cycles(&t.ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		ay8910_render(&s_ay[0], ac, s_mix + n, MIX_CAP - n);
		n += ay8910_render(&s_ay[1], ac, s_mix + n, MIX_CAP - n);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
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

static void ay_ports(void)
{
	s_ay[1].port_a_read = porta_r;
	s_ay[1].port_b_write = portb_w;
}

static void ex_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, offsetof(__typeof__(t), state_end));
	z_setup(&s_main, main_read, main_write, s_map_main);
	z_setup(&s_sub, sub_read, sub_write, s_map_sub);
	for (int i = 0; i < 2; i++)
		ay8910_reset(&s_ay[i]);
	memset(s_fb, 0, VIS_W * VIS_H * sizeof(uint16_t));
}

static void ex_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchar);
	rbx_gfx_free(&s_gspr);
	free(s_bggfx);
	s_bggfx = NULL;
	free(s_fb);
	s_fb = NULL;
	free(s_shown);
	s_shown = NULL;
}

static int ex_supported(const char *machine) { return !strncmp(machine, "exerion:", 8) || !strncmp(machine, "irion:", 6); }

// init_exerion (the ROMs' bit orders made those of the layouts), init_exerionb (the opcodes' bits 1 and 2 swapped),
// init_irion (the sprites' halves swapped)
static int unscramble(const char *init, uint8_t *chars, uint32_t lc, uint8_t *spr, uint32_t ls)
{
	if (!strcmp(init, "exerionb") || !strcmp(init, "irion"))
		for (uint32_t a = 0; a < 0x6000 && a < s_rom_size; a++)
			s_rom[a] = (uint8_t)((s_rom[a] & 0xf9) | ((s_rom[a] & 2) << 1) | ((s_rom[a] & 4) >> 1));
	uint8_t *tmp = (uint8_t *)malloc(0x10000);
	if (!tmp) return -1;
	memcpy(tmp, chars, lc);
	for (uint32_t o = 0; o < lc; o++)
		chars[(o & 0x1f00) | ((o << 3) & 0xf0) | ((o >> 4) & 0x0e) | (o & 1)] = tmp[o];
	memcpy(tmp, spr, ls);
	for (uint32_t o = 0; o < ls; o++)
		spr[((o << 1) & 0x3c00) | ((o >> 4) & 0x200) | ((o << 4) & 0x1c0) | ((o >> 3) & 0x3c) | (o & 0xc003)] = tmp[o];
	free(tmp);
	if (!strcmp(init, "irion"))
		for (uint32_t i = 0; i < 0x4000 && i < ls; i += 0x400)
			for (uint32_t j = 0; j < 0x200; j++) {
				const uint8_t k = spr[i + j];
				spr[i + j] = spr[i + j + 0x200];
				spr[i + j + 0x200] = k;
			}
	return 0;
}

static int ex_init(const rbx_game *g)
{
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "exerion";
	s_has_sub = strncmp(g->machine, "irion:", 6) != 0;
	uint32_t s1, s2, s3, sp, sm;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = s_has_sub ? rbx_region("subcpu", &s_srom_size) : NULL;
	uint8_t *chars = rbx_region("fgchars", &s1), *spr = rbx_region("sprites", &s2), *bgdata = rbx_region("bgdata", &s3);
	const uint8_t *prom = rbx_region("proms", &sp);
	s_mixer = rbx_region("bg_char_mixer_prom", &sm);
	if (!s_rom || s_rom_size < 0x6000 || (s_has_sub && !s_srom) || !chars || !spr || s2 < 0x4000 || !bgdata || s3 < 0x8000 ||
	    !prom || sp < 0x320 || !s_mixer || sm < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!s_has_sub) s_srom_size = 0;
	if (unscramble(init, chars, s1, spr, s2)) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	{	// exerion_state::palette
		static const int res_rg[3] = { 1000, 470, 220 }, res_b[2] = { 470, 220 };
		double rw[3], gw[3], bw[2];
		jal8_res_weights(3, res_rg, rw, 0, 0, 3, res_rg, gw, 0, 0, 2, res_b, bw, 0, 0);
		uint32_t rgb[32];
		for (int i = 0; i < 32; i++) {
			const uint8_t c = prom[i];
			const int r = jal8_combine3(rw, c & 1, c >> 1 & 1, c >> 2 & 1);
			const int gg = jal8_combine3(gw, c >> 3 & 1, c >> 4 & 1, c >> 5 & 1);
			const int b = jal8_combine2(bw, c >> 6 & 1, c >> 7 & 1);
			rgb[i] = (uint32_t)(r << 16 | gg << 8 | b);
		}
		const uint8_t *lut = prom + 0x20;
		for (int i = 0; i < 0x200; i++) {
			const uint8_t e = lut[(i & 0x1c0) | ((i & 3) << 4) | ((i >> 2) & 0x0f)] & 0x0f;
			s_pens[i] = rgb[e | 0x10];
			s_strans[i] = e == 0;
		}
		for (int i = 0x200; i < 0x300; i++)
			s_pens[i] = rgb[lut[i] & 0x0f];
	}
	{	// charlayout, spritelayout (2 planes 4 bits apart, nibbles reversed)
		static const uint32_t pl[2] = { 0, 4 };
		static const uint32_t xc[8] = { 3, 2, 1, 0, 11, 10, 9, 8 };
		static const uint32_t xs[16] = { 3, 2, 1, 0, 11, 10, 9, 8, 19, 18, 17, 16, 27, 26, 25, 24 };
		static const uint32_t yc[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
		uint32_t ys[16];
		for (int i = 0; i < 16; i++)
			ys[i] = (uint32_t)i * 32;
		const rbx_gfx_layout lc = { 8, 8, 2, pl, xc, yc, 128 }, lsp = { 16, 16, 2, pl, xs, ys, 512 };
		if (rbx_gfx_decode(&s_gchar, &lc, chars, s1) || rbx_gfx_decode(&s_gspr, &lsp, spr, s2)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			ex_exit();
			return -1;
		}
	}
	s_bggfx = (uint16_t *)calloc(4 * 65536, sizeof(uint16_t));
	s_fb = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_shown = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	if (!s_bggfx || !s_fb || !s_shown) {
		rbx_fail("%s: out of memory", g->set);
		ex_exit();
		return -1;
	}
	for (int i = 0; i < 4; i++) {   // (video_start: the four layers' 2-bit pixels at their bits, ORed together later)
		const uint8_t *src = bgdata + i * 0x2000;
		uint16_t *dst = s_bggfx + i * 65536;
		for (int y = 0; y < 0x100; y++) {
			int x;
			for (x = 0; x < 0x80; x += 4) {
				const uint8_t data = *src++;
				for (int k = 0; k < 4; k++) {
					uint16_t val = (uint16_t)(((data >> (3 + k)) & 2) | ((data >> k) & 1));
					if (val) val |= (uint16_t)(0x100 >> i);
					*dst++ = (uint16_t)(val << (2 * i));
				}
			}
			for (; x < 0x100; x++)
				*dst++ = 0;
		}
	}
	for (int i = 0; i < 2; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 77, AY_DIV, 0);   // (0.30)
	ay_ports();
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(VIS_W, VIS_H, 0x300)) {
		rbx_fail("%s: out of memory", g->set);
		ex_exit();
		return -1;
	}
	memset(s_map_main, 0, sizeof(s_map_main));
	memset(s_map_sub, 0, sizeof(s_map_sub));
	for (uint32_t p = 0; p < 0x60; p++)
		if (p * 256 + 256 <= s_rom_size)
			s_map_main[p] = s_rom + p * 256;
	for (uint32_t p = 0; p < 0x20; p++)
		if (p * 256 + 256 <= s_srom_size)
			s_map_sub[p] = s_srom + p * 256;
	static const char *const names[6] = { "IN0", "DSW0", "DSW1", "COIN", "P1", "P2" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(names[i]);
	ex_reset();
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

static int ex_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "exerion", &t, (uint32_t)offsetof(__typeof__(t), state_end));
	rc |= z_state(ctx, "ex_main", &s_main, load, main_read, main_write, s_map_main);
	rc |= z_state(ctx, "ex_sub", &s_sub, load, sub_read, sub_write, s_map_sub);
	for (int i = 0; i < 2; i++) {
		char tag[8] = { 'e', 'x', '_', 'a', 'y', (char)('0' + i), 0, 0 };
		rc |= rbx_state_io(ctx, tag, &s_ay[i], ay8910_state_size());
	}
	rc |= rbx_state_io(ctx, "ex_fb", s_fb, VIS_W * VIS_H * sizeof(uint16_t));
	return rc ? -1 : 0;
}

static int ex_save(void *ctx) { return ex_state(ctx, 0); }
static int ex_load(void *ctx) { return ex_state(ctx, 1); }

const rbx_driver rbx_drv_exerion = { "Jaleco Exerion", ex_init, ex_exit, ex_reset, ex_frame, ex_save, ex_load,
                                     ex_supported, ex_render, NULL };
