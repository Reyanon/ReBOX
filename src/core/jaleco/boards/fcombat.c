/*  Jaleco Field Combat (FC8524). Ported from MAME 0.289 src/mame/jaleco/fcombat.cpp (BSD-3-Clause, copyright-holders:
    David Haywood, Tomasz Slanina).
    Z80 at 3.328 MHz (19.968 MHz / 6; no interrupt but the coin's NMI, the vblank polled), sound Z80 at 3.328 MHz
    (polls the latch) with three YM2149 at 1.664 MHz. Video (raw: 6.656 MHz pixels, 448 x 256, visible 96-415 x
    16-239, about 58 Hz): an 8192x512 background tilemap of 16x16 tiles from ROM (the terrain ROM read back through
    e300), 16x16 / 16x32 / 16x64 sprites, the 512x256 text layer on top. Palette: 32 colours through resistor networks,
    looked up by three 256-entry PROMs.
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
#define LINE_CYCLES 224          // (448 pixels at 6.656 MHz, the CPU at half that)
#define FRAME_MHZ 58036          // (6.656 MHz / (448 x 256))
#define VIS_X0 96
#define VIS_W 320
#define VIS_Y0 16
#define VIS_H 224
#define AY_CLOCK 1664000
#define AY_DIV 4
#define MIX_CAP 2048

static uint8_t *s_rom, *s_zrom, *s_bgdata, *s_terrain;
static uint32_t s_rom_size, s_zrom_size;
static uint32_t s_pens[0x300];
static rbx_gfx s_gchar, s_gspr, s_gbg;
static int s_port[6];
static z80 s_main, s_snd;
static const uint8_t *s_map_main[256], *s_map_snd[256];
static ay8910_t s_ay[3];
static int32_t s_mix[MIX_CAP];

static struct {
	uint8_t ram[0x800], vram[0x800], spr[0x100];
	uint8_t zram[0x800];
	uint8_t latch, flip, char_palette, char_bank, sprite_bank;
	uint8_t sh, tx, ty;
	uint16_t sv;
	uint8_t coin_prev;
	int line;
	int irq_main, irq_snd;
	uint64_t end;
	uint64_t ay_frac;
	uint8_t state_end;
} t;

static struct {
	uint8_t vram[0x800], spr[0x100];
	uint8_t flip, char_palette, char_bank, sprite_bank, sh;
	uint16_t sv;
} *s_snap;

static uint8_t z_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- main CPU ----
static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0xc000 && a < 0xc800) return t.ram[a - 0xc000];
	if (a >= 0xd000 && a < 0xd800) return t.vram[a - 0xd000];
	if (a >= 0xd800 && a < 0xd900) return t.spr[a - 0xd800];
	switch (a) {
	case 0xe000: {   // port01_r (the cocktail flip bit muxes the players)
		const uint8_t start = (uint8_t)rbx_port_read(s_port[0]) & 0xc0;
		return (uint8_t)((rbx_port_read(s_port[1 + (t.flip & 1)]) & 0x3f) | start);
	}
	case 0xe100: return (uint8_t)rbx_port_read(s_port[3]);
	case 0xe200: {   // (bit 0: the screen's vblank)
		const int vb = t.line >= VIS_Y0 + VIS_H || t.line < VIS_Y0;
		return (uint8_t)((rbx_port_read(s_port[4]) & ~1u) | (vb ? 1 : 0));
	}
	case 0xe300: {   // e300_r: the terrain at the given point
		const int wx = (t.tx + t.sh) / 16;
		const int wy = (t.ty * 2 + t.sv) / 16;
		return s_terrain[(uint32_t)(wx * 32 * 16 + wy) & 0x3fff];
	}
	case 0xe400: return 0xff;   // protection_r
	}
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800) t.ram[a - 0xc000] = v;
	else if (a >= 0xd000 && a < 0xd800) t.vram[a - 0xd000] = v;
	else if (a >= 0xd800 && a < 0xd900) t.spr[a - 0xd800] = v;
	else switch (a) {
	case 0xe800:   // videoreg_w
		t.flip = v & 1;
		t.char_palette = (v & 6) >> 1;
		t.char_bank = (v & 8) >> 3;
		t.sprite_bank = v >> 6 & 3;
		break;
	case 0xe900: t.sh = v; break;
	case 0xea00: t.sv = (uint16_t)((t.sv & 0xff00) | v); break;
	case 0xeb00: t.sv = (uint16_t)((t.sv & 0xff) | v << 8); break;
	case 0xec00: t.tx = v; break;
	case 0xed00: t.ty = v; break;
	case 0xef00: t.latch = v; break;
	}
}

// ---- sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a >= 0x4000 && a < 0x4800) return t.zram[a - 0x4000];
	switch (a) {
	case 0x6000: return t.latch;
	case 0x8001: return ay8910_data_r(&s_ay[0]);
	case 0xa001: return ay8910_data_r(&s_ay[1]);
	case 0xc001: return ay8910_data_r(&s_ay[2]);
	}
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4800) {
		t.zram[a - 0x4000] = v;
		return;
	}
	const int chip = a == 0x8002 || a == 0x8003 ? 0 : a == 0xa002 || a == 0xa003 ? 1 : a == 0xc002 || a == 0xc003 ? 2 : -1;
	if (chip < 0) return;
	if (a & 1)   // (data_address_w: offset 0 data, 1 address)
		ay8910_address_w(&s_ay[chip], v);
	else
		ay8910_data_w(&s_ay[chip], v);
}

// ---- video ----
static void fc_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	const int flip = s_snap->flip;
	// the background (opaque): scrolly sh, scrollx sv - 8 (flipped: sv + 6, about the visible area's centre)
	const int scx = flip ? s_snap->sv + 8 - 2 : s_snap->sv - 8;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		const int ly = (flip ? 255 - y + s_snap->sh : y + s_snap->sh) & 511;
		const uint8_t *maprow = s_bgdata + (ly >> 4) * 512;
		for (int x = VIS_X0; x < VIS_X0 + VIS_W; x++) {
			const int lx = (flip ? 511 - x + scx : x + scx) & 8191;
			const uint8_t tileno = maprow[lx >> 4];
			const int palno = (tileno >> 2 & 3) | (tileno >> 4 & 0xc);
			d[x - VIS_X0] = (uint16_t)(512 + palno * 4 + s_gbg.pix[tileno * 256 + (ly & 15) * 16 + (lx & 15)]);
		}
	}
	// sprites
	for (int i = 0; i < 0x100; i += 4) {
		const uint8_t *s = &s_snap->spr[i];
		const int flags = s[0];
		int y = 256 - s[1];
		int code = s[2] + ((flags & 0x20) << 3);
		int x = s[3] * 2 + (flags & 1) + 52;
		int xflip = flags & 0x80, yflip = flags & 0x40;
		const int color = ((flags >> 1) & 3) | ((code >> 5) & 4) | (code & 8) | (code >> 4 & 0x10);
		if ((code & 0x108) == 0x108) {
			static const int mask[4] = { 0x308, 0x300, 0x08, 0x00 };
			code ^= mask[s_snap->sprite_bank];
		}
		if (flip) {
			x = 64 * 8 - 16 - x + 2;
			y = 32 * 8 - 16 - y + 2;
			xflip = !xflip;
			yflip = !yflip;
		}
		const uint16_t base = (uint16_t)(256 + color * 4);
		switch (flags >> 3 & 3) {
		case 0:
			jal8_transpen(&s_gspr, (uint32_t)code, base, xflip, yflip, x - VIS_X0, y, VIS_Y0, VIS_Y0 + VIS_H, VIS_Y0, VIS_W);
			break;
		case 1:
			if (flip) y -= 16;
			code &= ~0x10;
			jal8_transpen(&s_gspr, (uint32_t)(code | (yflip ? 16 : 0)), base, xflip, yflip, x - VIS_X0, y, VIS_Y0,
			              VIS_Y0 + VIS_H, VIS_Y0, VIS_W);
			jal8_transpen(&s_gspr, (uint32_t)(code | (yflip ? 0 : 16)), base, xflip, yflip, x - VIS_X0, y + 16, VIS_Y0,
			              VIS_Y0 + VIS_H, VIS_Y0, VIS_W);
			break;
		case 2:
			if (flip) y -= 48;
			code &= ~0x30;
			for (int j = 0; j < 4; j++) {
				const int co = 16 * (j ^ (yflip ? 3 : 0));
				jal8_transpen(&s_gspr, (uint32_t)(code | co), base, xflip, yflip, x - VIS_X0, y + j * 16, VIS_Y0,
				              VIS_Y0 + VIS_H, VIS_Y0, VIS_W);
			}
			break;
		}
	}
	// the text layer (pen 0 transparent)
	const uint32_t bank = (uint32_t)s_snap->char_bank << 8;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		const int ly = flip ? 255 - y : y;
		for (int x = VIS_X0; x < VIS_X0 + VIS_W; x++) {
			const int lx = flip ? 511 - x : x;
			const uint32_t tileno = s_snap->vram[(ly >> 3) * 64 + (lx >> 3)] | bank;
			const uint8_t p = s_gchar.pix[tileno * 64 + (ly & 7) * 8 + (lx & 7)];
			if (p) {
				const uint32_t palno = (tileno >> 4 & 0xf) | (uint32_t)s_snap->char_palette << 4;
				d[x - VIS_X0] = (uint16_t)(palno * 4 + p);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t.vram, sizeof(t.vram));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	s_snap->flip = t.flip;
	s_snap->char_palette = t.char_palette;
	s_snap->char_bank = t.char_bank;
	s_snap->sprite_bank = t.sprite_bank;
	s_snap->sh = t.sh;
	s_snap->sv = t.sv;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = z_in;
	z->port_out = z_out;
	z->read_map = map;
}

static void fc_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, offsetof(__typeof__(t), state_end));
	z_setup(&s_main, main_read, main_write, s_map_main);
	z_setup(&s_snd, snd_read, snd_write, s_map_snd);
	for (int i = 0; i < 3; i++)
		ay8910_reset(&s_ay[i]);
}

static void fc_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchar);
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gbg);
	free(s_snap);
	s_snap = NULL;
}

// init_fcombat: the ROMs' bit orders made those of the layouts, the map ROMs' halves interleaved
static int unscramble(uint8_t *chars, uint32_t lc, uint8_t *spr, uint32_t ls, uint8_t *bg, uint32_t lb, uint8_t *bgdata,
                      uint8_t *terrain)
{
	uint8_t *tmp = (uint8_t *)malloc(0x10000);
	if (!tmp) return -1;
	memcpy(tmp, chars, lc);
	for (uint32_t o = 0; o < lc; o++)
		chars[(o & 0x1f00) | ((o << 3) & 0xf0) | ((o >> 4) & 0x0e) | (o & 1)] = tmp[o];
	uint8_t *rs[2] = { spr, bg };
	const uint32_t ln[2] = { ls, lb };
	for (int k = 0; k < 2; k++) {
		memcpy(tmp, rs[k], ln[k]);
		for (uint32_t o = 0; o < ln[k]; o++)
			rs[k][((o << 1) & 0x3c00) | ((o >> 4) & 0x200) | ((o << 4) & 0x1c0) | ((o >> 3) & 0x3c) | (o & 0xc003)] = tmp[o];
	}
	uint8_t *ms[2] = { bgdata, terrain };
	for (int k = 0; k < 2; k++) {
		memcpy(tmp, ms[k], 0x4000);
		for (uint32_t o = 0; o < 32; o++) {
			memcpy(&ms[k][o * 32 * 8 * 2], &tmp[o * 32 * 8], 32 * 8);
			memcpy(&ms[k][o * 32 * 8 * 2 + 32 * 8], &tmp[o * 32 * 8 + 0x2000], 32 * 8);
		}
	}
	free(tmp);
	return 0;
}

static int fc_init(const rbx_game *g)
{
	uint32_t s1, s2, s3, s4, s5, sp;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *chars = rbx_region("fgtiles", &s1), *spr = rbx_region("sprites", &s2), *bg = rbx_region("bgtiles", &s3);
	s_bgdata = rbx_region("bgdata", &s4);
	s_terrain = rbx_region("terrain", &s5);
	const uint8_t *prom = rbx_region("proms", &sp);
	if (!s_rom || !s_zrom || !chars || s1 != 0x2000 || !spr || s2 != 0xc000 || !bg || s3 != 0x4000 || !s_bgdata ||
	    s4 != 0x4000 || !s_terrain || s5 != 0x4000 || !prom || sp < 0x320) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (unscramble(chars, s1, spr, s2, bg, s3, s_bgdata, s_terrain)) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	{	// fcombat_palette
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
		for (int i = 0; i < 0x200; i++)
			s_pens[i] = rgb[(lut[(i & 0x1c0) | ((i & 3) << 4) | ((i >> 2) & 0x0f)] & 0x0f) | 0x10];
		for (int i = 0x200; i < 0x300; i++)
			s_pens[i] = rgb[lut[(i & 0x3c0) | ((i & 3) << 4) | ((i >> 2) & 0x0f)] & 0x0f];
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
		if (rbx_gfx_decode(&s_gchar, &lc, chars, s1) || rbx_gfx_decode(&s_gspr, &lsp, spr, s2) ||
		    rbx_gfx_decode(&s_gbg, &lsp, bg, s3)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			fc_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	for (int i = 0; i < 3; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_YM2149, AY_CLOCK, AY8910_LEGACY_OUTPUT, 64, AY_DIV, 0);   // (0.25)
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(VIS_W, VIS_H, 0x300)) {
		rbx_fail("%s: out of memory", g->set);
		fc_exit();
		return -1;
	}
	memset(s_map_main, 0, sizeof(s_map_main));
	memset(s_map_snd, 0, sizeof(s_map_snd));
	for (uint32_t p = 0; p < 0x80; p++)
		if (p * 256 + 256 <= s_rom_size)
			s_map_main[p] = s_rom + p * 256;
	for (uint32_t p = 0; p < 0x40; p++)
		if (p * 256 + 256 <= s_zrom_size)
			s_map_snd[p] = s_zrom + p * 256;
	static const char *const names[6] = { "IN0", "IN1", "IN2", "DSW0", "DSW1", "COIN" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(names[i]);
	fc_reset();
	return 0;
}

static void fc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// the coin: the NMI line cleared while the coin is in, asserted when it is out (an NMI on its release)
	const uint8_t coin = (uint8_t)(rbx_port_read(s_port[5]) & 1);
	if (t.coin_prev && !coin)
		z80_gen_nmi(&s_main);
	t.coin_prev = coin;
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		t.line = line;
		if (line == VIS_Y0 + VIS_H)
			vblank_capture();
		t.end += LINE_CYCLES;
		if (s_main.cyc < t.end)
			z80_run(&s_main, (unsigned long)t.end, &t.irq_main, 0);
		if (s_snd.cyc < t.end)
			z80_run(&s_snd, (unsigned long)t.end, &t.irq_snd, 0);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&t.ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		ay8910_render(&s_ay[0], ac, s_mix + n, MIX_CAP - n);
		ay8910_render(&s_ay[1], ac, s_mix + n, MIX_CAP - n);
		n += ay8910_render(&s_ay[2], ac, s_mix + n, MIX_CAP - n);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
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
		c.op_rom = NULL;
		*z = c;
	}
	return rc;
}

static int fc_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "fcombat", &t, (uint32_t)offsetof(__typeof__(t), state_end));
	rc |= z_state(ctx, "fc_main", &s_main, load, main_read, main_write, s_map_main);
	rc |= z_state(ctx, "fc_snd", &s_snd, load, snd_read, snd_write, s_map_snd);
	for (int i = 0; i < 3; i++) {
		char tag[8] = "fc_ay0";
		tag[5] = (char)('0' + i);
		rc |= rbx_state_io(ctx, tag, &s_ay[i], ay8910_state_size());
	}
	return rc ? -1 : 0;
}

static int fc_save(void *ctx) { return fc_state(ctx, 0); }
static int fc_load(void *ctx) { return fc_state(ctx, 1); }
static int fc_supported(const char *machine) { return !strcmp(machine, "fcombat:fcombat"); }

const rbx_driver rbx_drv_fcombat = { "Jaleco Field Combat", fc_init, fc_exit, fc_reset, fc_frame, fc_save, fc_load,
                                     fc_supported, fc_render, NULL };
