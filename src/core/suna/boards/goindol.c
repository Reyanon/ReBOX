/*  SunA Goindol hardware. Ported from MAME 0.289 src/mame/suna/goindol.cpp (BSD-3-Clause, copyright-holders:
    Jarek Parchanski).
    Two Z80s at 6 MHz: the main one (IRQ at vblank; ROM banked at 0x8000) and the sound one (a YM2203 at 1.5 MHz,
    IRQ 240 times a second, the sound latch read without a handshake). Two 32x32 tilemaps of 8x8x3 characters (the
    foreground scrolled, pen 0 transparent), two 16-entry sprite lists of 8x16 sprites, a 256-colour PROM palette.
    The protection (an epoxy block) is MAME's: the ROM patches of init_goindol and the RAM bytes its writes set.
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

#define CPU_HZ 6000000
#define YM_HZ 1500000
#define FRAME_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224

static uint8_t *s_rom;             // (a copy: init_goindol patches it)
static uint32_t s_rom_size;
static const uint8_t *s_snd_rom;
static uint32_t s_snd_size;
static rbx_gfx s_gfx[2];           // fg_chars, bg_chars
static z80 s_z[2];
static int s_port[5];              // P1 P2 DIAL DSW1 DSW2
static uint32_t s_pens[256];
static const uint8_t *s_map[2][256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct gd_state {
	uint8_t ram[0x800];            // 0xc000
	uint8_t ram_d[0x800];          // 0xd000 (sprite list 1 at its start)
	uint8_t bg[0x800];             // 0xd800
	uint8_t ram_e[0x800];          // 0xe000 (sprite list 2)
	uint8_t fg[0x800];             // 0xe800
	uint8_t snd_ram[0x800];
	uint8_t bank, char_bank, flip, prot_toggle;
	uint8_t scrollx, scrolly, latch;
	uint8_t started;               // (the sound IRQ timer: its first period ends at line 64 of the first frame)
	int irq[2];
	uint64_t frac[2], ym_frac;
	uint8_t state_end;
} *T;

static struct {
	uint8_t fg[0x800], bg[0x800], spr1[0x40], spr2[0x40];
	uint8_t scrollx, scrolly, char_bank, flip;
} *s_snap;
static uint16_t *s_frame;          // 256x256 pens

static void set_banks(void)
{
	for (int p = 0; p < 0x40; p++)
		s_map[0][0x80 + p] = s_rom + (0x10000u + (T->bank & 3u) * 0x4000 + p * 256u) % s_rom_size;
}

static void map_setup(void)
{
	memset(s_map, 0, sizeof(s_map));
	for (int p = 0; p < 0x80; p++) {
		s_map[0][p] = s_rom + p * 256;
		s_map[1][p] = s_snd_rom + (p * 256u) % s_snd_size;
	}
	for (int p = 0; p < 8; p++) {
		s_map[0][0xc0 + p] = T->ram + p * 256;
		s_map[0][0xd0 + p] = T->ram_d + p * 256;
		s_map[0][0xd8 + p] = T->bg + p * 256;
		s_map[0][0xe0 + p] = T->ram_e + p * 256;
		s_map[0][0xe8 + p] = T->fg + p * 256;
		s_map[1][0xc0 + p] = T->snd_ram + p * 256;
	}
	set_banks();
	for (int c = 0; c < 2; c++)
		s_z[c].read_map = s_map[c];
}

static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff; }

static uint8_t rd(void *u, uint16_t a)
{
	const z80 *z = (const z80 *)u;
	if (z == &s_z[0]) {
		switch (a) {
		case 0xc820: return port(2);   // DIAL
		case 0xc830: return port(0);
		case 0xc834: return port(1);
		case 0xf000: return port(3);
		case 0xf800: return port(4);
		case 0xf422:   // (bit 7: vblank?)
			T->prot_toggle ^= 0x80;
			return T->prot_toggle;
		}
		return 0;
	}
	if (a == 0xd800)
		return T->latch;
	return 0;
}

static void wr(void *u, uint16_t a, uint8_t v)
{
	const z80 *z = (const z80 *)u;
	if (z == &s_z[1]) {
		if (a >= 0xc000 && a < 0xc800)
			T->snd_ram[a & 0x7ff] = v;
		else if (a == 0xa000 || a == 0xa001)
			rbx_ym_write(0, a & 1, v);
		return;
	}
	if (a >= 0xc000 && a < 0xc800) { T->ram[a & 0x7ff] = v; return; }
	if (a >= 0xd000 && a < 0xd800) { T->ram_d[a & 0x7ff] = v; return; }
	if (a >= 0xd800 && a < 0xe000) { T->bg[a & 0x7ff] = v; return; }
	if (a >= 0xe000 && a < 0xe800) { T->ram_e[a & 0x7ff] = v; return; }
	if (a >= 0xe800 && a < 0xf000) { T->fg[a & 0x7ff] = v; return; }
	switch (a) {
	case 0xc800: T->latch = v; break;
	case 0xc810:
		T->bank = v & 3;
		set_banks();
		T->char_bank = (v >> 4) & 1;
		T->flip = (v >> 5) & 1;
		break;
	case 0xc820: T->scrolly = v; break;
	case 0xc830: T->scrollx = v; break;
	case 0xfc44: T->ram[0x419] = 0x5b; T->ram[0x41a] = 0x3f; T->ram[0x41b] = 0x6d; break;
	case 0xfd99: T->ram[0x421] = 0x3f; break;
	case 0xfc66: T->ram[0x423] = 0x06; break;
	case 0xfcb0: T->ram[0x425] = 0x06; break;
	}
}

static uint8_t io_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void io_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- video ----
static void draw_layer(const uint8_t *vram, const rbx_gfx *gfx, int sx, int sy, int trans)
{
	const uint32_t count = gfx->count;
	for (int y = 0; y < 256; y++) {
		const int my = (y + sy) & 255;
		uint16_t *d = s_frame + y * 256;
		for (int x = 0; x < 256; x++) {
			const int mx = (x + sx) & 255;
			const int ti = (my >> 3) * 32 + (mx >> 3);
			const uint8_t at = vram[2 * ti];
			const uint32_t code = vram[2 * ti + 1] | (at & 7u) << 8 | (uint32_t)s_snap->char_bank << 11;
			const uint8_t p = gfx->pix[(size_t)(count ? code % count : 0) * 64 + (my & 7) * 8 + (mx & 7)];
			if (trans && !p)
				continue;
			d[x] = (uint16_t)((at >> 3) * 8 + p);
		}
	}
}

static void draw_char(const rbx_gfx *gfx, uint32_t code, int color, int fl, int sx, int sy)
{
	const uint8_t *src = gfx->pix + (size_t)(gfx->count ? code % gfx->count : 0) * 64;
	for (int yy = 0; yy < 8; yy++) {
		const int py = sy + yy;
		if (py < 0 || py > 255)
			continue;
		const uint8_t *row = src + (fl ? 7 - yy : yy) * 8;
		for (int xx = 0; xx < 8; xx++) {
			const int px = sx + xx;
			if (px < 0 || px > 255)
				continue;
			const uint8_t p = row[fl ? 7 - xx : xx];
			if (p)
				s_frame[py * 256 + px] = (uint16_t)(color * 8 + p);
		}
	}
}

static void draw_sprites(const rbx_gfx *gfx, const uint8_t *ram)
{
	const int fl = s_snap->flip;
	for (int offs = 0; offs < 0x40; offs += 4) {
		int sx = ram[offs], sy = 240 - ram[offs + 1];
		if (fl) {
			sx = 248 - sx;
			sy = 248 - sy;
		}
		if ((ram[offs + 1] >> 3) && sx < 248) {
			const uint32_t tile = 2u * (ram[offs + 3] + ((ram[offs + 2] & 7u) << 8));
			const int color = ram[offs + 2] >> 3;
			draw_char(gfx, tile, color, fl, sx, sy);
			draw_char(gfx, tile + 1, color, fl, sx, sy + (fl ? -8 : 8));
		}
	}
}

static void gd_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	const int fl = s_snap->flip;
	// (flip screen: the tilemaps drawn as MAME's flipped tilemaps, a half turn of the 256x256 picture)
	draw_layer(s_snap->bg, &s_gfx[1], 0, 0, 0);
	draw_layer(s_snap->fg, &s_gfx[0], s_snap->scrollx, s_snap->scrolly, 1);
	if (fl) {   // (the tilemaps turned; the sprites below place themselves flipped)
		for (int i = 0, j = 256 * 256 - 1; i < j; i++, j--) {
			const uint16_t t = s_frame[i];
			s_frame[i] = s_frame[j];
			s_frame[j] = t;
		}
	}
	draw_sprites(&s_gfx[1], s_snap->spr1);
	draw_sprites(&s_gfx[0], s_snap->spr2);
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_frame + (VIS_Y0 + y) * 256, sizeof(uint16_t) * 256);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, T->fg, sizeof(s_snap->fg));
	memcpy(s_snap->bg, T->bg, sizeof(s_snap->bg));
	memcpy(s_snap->spr1, T->ram_d, sizeof(s_snap->spr1));
	memcpy(s_snap->spr2, T->ram_e, sizeof(s_snap->spr2));
	s_snap->scrollx = T->scrollx;
	s_snap->scrolly = T->scrolly;
	s_snap->char_bank = T->char_bank;
	s_snap->flip = T->flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void gd_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 240) {
			vblank_capture();
			T->irq[0] = 1;
		}
		if ((line & 63) == 0 && (line || T->started))   // (240 Hz: lines 64, 128, 192, 256)
			T->irq[1] = 1;
		for (int c = 0; c < 2; c++) {
			const int cyc = rbx_line_cycles(&T->frac[c], CPU_HZ, FRAME_MHZ, LINES);
			z80_run(&s_z[c], s_z[c].cyc + (unsigned long)cyc, &T->irq[c], 1);
		}
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&T->ym_frac, YM_HZ, FRAME_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	T->started = 1;
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = io_in;
	z->port_out = io_out;
	z->userdata = z;
	z->int_data = 0xff;
}

static void gd_reset(void)
{
	rbx_video_wait_idle();
	memset(T, 0, offsetof(struct gd_state, state_end));
	for (int c = 0; c < 2; c++)
		cpu_setup(&s_z[c]);
	map_setup();
	rbx_ym_reset(0);
	s_mix_n = 0;
}

static int gd_supported(const char *m) { return !strcmp(m, "goindol:goindol") || !strcmp(m, "goindol"); }

static void gd_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	for (int i = 0; i < 2; i++)
		rbx_gfx_free(&s_gfx[i]);
	free(s_rom); s_rom = NULL;
	free(s_snap); s_snap = NULL;
	free(s_frame); s_frame = NULL;
	free(T); T = NULL;
	free(s_mix); s_mix = NULL;
}

static int gd_init(const rbx_game *g)
{
	uint32_t ms = 0, fs = 0, bs = 0, ps = 0;
	const uint8_t *main = rbx_region("maincpu", &ms);
	s_snd_rom = rbx_region("audiocpu", &s_snd_size);
	const uint8_t *fg = rbx_region("fg_chars", &fs), *bg = rbx_region("bg_chars", &bs), *prom = rbx_region("proms", &ps);
	if (!main || ms < 0x20000 || !s_snd_rom || !s_snd_size || !fg || !bg || !prom || ps < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_rom_size = ms;
	s_rom = (uint8_t *)malloc(ms);
	T = calloc(1, sizeof(*T));
	s_snap = calloc(1, sizeof(*s_snap));
	s_frame = (uint16_t *)calloc(256 * 256, sizeof(uint16_t));
	if (!s_rom || !T || !s_snap || !s_frame) {
		rbx_fail("%s: out of memory", g->set);
		gd_exit();
		return -1;
	}
	memcpy(s_rom, main, ms);
	if (!strcmp(g->machine, "goindol:goindol")) {   // init_goindol: the protection checks patched out
		static const uint16_t at[] = { 0x18e9, 0x1964, 0x1965, 0x1966, 0x063f, 0x0b30, 0x1bdf, 0x04a7, 0x0831, 0x3365,
		                               0x0c13, 0x134e, 0x333d };
		static const uint8_t val[] = { 0x18, 0x00, 0x00, 0x00, 0x18, 0x00, 0x18, 0xc9, 0xc9, 0x00, 0xc9, 0xc9, 0xc9 };
		for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++)
			s_rom[at[i]] = val[i];
	}
	for (int k = 0; k < 2; k++) {   // 8x8x3, the planes a third of the region apart
		const uint32_t size = k ? bs : fs, third = size / 3 * 8;
		const uint32_t planes[3] = { 0, third, 2 * third };
		uint32_t xo[8], yo[8];
		for (int i = 0; i < 8; i++) {
			xo[i] = (uint32_t)i;
			yo[i] = (uint32_t)i * 8;
		}
		const rbx_gfx_layout l = { 8, 8, 3, planes, xo, yo, 64 };
		// (RGN_FRAC(1,3): the element count from a third of the region)
		if (rbx_gfx_decode(&s_gfx[k], &l, k ? bg : fg, size / 3)) {
			rbx_fail("%s: out of memory", g->set);
			gd_exit();
			return -1;
		}
	}
	for (int i = 0; i < 256; i++)   // RGB_444_PROMS
		s_pens[i] = (uint32_t)((prom[i] & 15) * 17) << 16 | (uint32_t)((prom[0x100 + i] & 15) * 17) << 8 |
		            (uint32_t)((prom[0x200 + i] & 15) * 17);
	static const char *const tags[5] = { "P1", "P2", "DIAL", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_HZ;
	for (int i = 0; i < 4; i++)
		yc.gain[i] = 64;   // (all outputs 0.25)
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		gd_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(256, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		gd_exit();
		return -1;
	}
	gd_reset();
	return 0;
}

static int gd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "goindol", T, (uint32_t)offsetof(struct gd_state, state_end));
	static const char *const tag[2] = { "main", "snd" };
	for (int i = 0; i < 2; i++) {
		z80 z = s_z[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			z.read_byte = rd; z.write_byte = wr; z.port_in = io_in; z.port_out = io_out;
			z.userdata = &s_z[i]; z.op_rom = NULL;
			s_z[i] = z;
		}
	}
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load)
		map_setup();
	return rc ? -1 : 0;
}
static int gd_save(void *ctx) { return gd_state(ctx, 0); }
static int gd_load(void *ctx) { return gd_state(ctx, 1); }

const rbx_driver rbx_drv_goindol = { "SunA Goindol", gd_init, gd_exit, gd_reset, gd_frame, gd_save, gd_load,
                                     gd_supported, gd_render, NULL };
