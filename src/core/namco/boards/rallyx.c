/*  Namco Rally-X hardware: Rally-X and its bootlegs (Danger Track), New Rally-X.
    Ported from MAME 0.289 src/mame/namco/rallyx.cpp, rallyx.h, rallyx_v.cpp (BSD-3-Clause, copyright-holders:
    Nicola Salmoria), MAME's compute_resistor_weights / combine_weights (src/lib/util/resnet.cpp, resnet.h,
    BSD-3-Clause, copyright-holders: Couriersud) and the palette's shadow group (src/emu/dipalette.cpp,
    src/lib/util/palette.cpp, BSD-3-Clause, copyright-holders: Aaron Giles).
    A Z80 at 3.072 MHz (IM 2, the vector from OUT 0), the LS259 output latch, the 3-voice Namco WSG, a 32 x 32
    scrolling tilemap and the 8 x 32 radar tilemap of 8x8 2bpp characters (the tile colour's bit 5: over the sprites),
    six 16x16 2bpp sprites, the radar dots drawn twice (opaque, then as shadows over the sprites), 288 x 224 at 60.6 Hz.
    The frame is drawn at vblank from a copy of the video RAM: the two tilemaps from caches redrawn where a tile changed.
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the Konami sets of the same driver (jungler, tactcian, locomotn, commsega: the timeplt audio board), the
    netlist sound board (the explosion "BANG" noise of latch Q0 and the analog filter / MB3730 amplifier the WSG
    goes through: the WSG is output directly at the route's gain 1.0), the watchdog, the coin counters / lockout and
    the LEDs.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/namco_wsg.h"
#include "../../rbx_prof.h"

#include <stdlib.h>
#include <string.h>

#define SCR_W 288
#define VIS_H 224
#define VIS_Y0 16                // (the visible area's first line: set_raw(..., 33*8, 2*8, 30*8))
#define LINES 264
#define LINE_CYCLES 192          // 18.432 MHz / 6 a 384-pixel line (18.432 MHz / 3)
#define FRAME_MHZ 60606          // 18.432 MHz / 3 / (384 x 264)
#define CPU_CLOCK 3072000
#define WSG_RATE 48000           // (3 samples a line)
#define NBASE 260                // 64 x 4 + 4 pens (the characters / sprites, the radar dots)
#define NPENS (NBASE * 2)        // (enable_shadows: the shadow group after them)
#define SHADOW_FACTOR 0.6f       // (PALETTE_DEFAULT_SHADOW_FACTOR)

// ---- the set's configuration ----
static uint8_t *s_rom, *s_proms, *s_wave, *s_dots_rom;
static uint32_t s_rom_size;
static uint8_t *s_chr, *s_spr;   // decoded, a byte a pixel (256 characters, 64 sprites)
static uint8_t s_dots[8][16];    // the radar dots (dotlayout: 8 4x4 elements)
static uint32_t s_pal[NPENS];
static uint16_t s_shadow[NPENS];  // (the shadow table: pen -> pen)
static uint8_t s_spr_trans[64];   // (transpen_mask: the pens of a colour whose palette entry is 0)
static int s_port_p1, s_port_p2, s_port_dsw;

static z80 s_main;
static const uint8_t *s_rmap[256];
static uint8_t *s_wmap[256];
static uint8_t s_page_00[256], s_page_sink[256];
static namco_wsg_t s_wsg;

// ---- the board's state (saved) ----
static struct {
	uint8_t vram[0x1000];     // 0x8000-0x8fff (tilemaps, sprites, radar dots)
	uint8_t ram[0x800];       // 0x9800-0x9fff
	uint8_t radarattr[0x10];  // 0xa000-0xa00f (write only)
	uint8_t scrollx, scrolly;
	uint8_t latch;            // (the LS259's outputs)
	uint8_t irq_mask, flip, vector;
	int32_t irq_line;         // (the Z80's IRQ line as z80_run reads it)
	uint32_t tgt;             // (the line's end, in the Z80's cycle count)
} b;

// ---- the drawing's copy ----
typedef struct {
	uint8_t vram[0x1000];
	uint8_t radarattr[0x10];
	uint8_t scrollx, scrolly, flip;
} snap_t;
static snap_t *s_snap;
static uint16_t *s_bgpix;         // the scrolling tilemap, 256 x 256 (pen | category << 8)
static uint16_t *s_fgpix;         // the radar tilemap, 64 x 256
static uint32_t *s_tile_key;      // (what each cache tile holds: code | attr << 8; ~0 = nothing): 1024 bg, 256 fg
static uint8_t *s_pri;            // (the screen's priority bitmap, 288 x 224)

static int32_t s_mix[4];

enum { RX_PA_MAIN = RBX_PA_DRV, RX_PA_SOUND, RX_PA_VBLANK, RX_PA_END };
static const char *const s_pa_names[] = { "rx main Z80", "rx sound", "rx vblank copy" };

static uint8_t port8(int port) { return (uint8_t)rbx_port_read(port); }

// ---- memory ----
static void build_maps(void)
{
	for (int p = 0; p < 256; p++) {
		s_rmap[p] = s_page_00;
		s_wmap[p] = s_page_sink;
	}
	for (int p = 0x00; p < 0x40; p++)
		s_rmap[p] = s_rom + p * 256;
	for (int p = 0x80; p < 0x90; p++)
		s_rmap[p] = s_wmap[p] = b.vram + (p & 0x0f) * 256;
	for (int p = 0x98; p < 0xa0; p++)
		s_rmap[p] = s_wmap[p] = b.ram + (p & 0x07) * 256;
	s_rmap[0xa0] = s_rmap[0xa1] = NULL;
	s_wmap[0xa0] = s_wmap[0xa1] = NULL;
}

// the LS259 (12M): Q0 BANG, Q1 INT ON, Q2 SOUND ON, Q3 FLIP, Q4 / Q5 LEDs, Q6 coin lockout, Q7 coin counter
static void latch_w(int bit, int d)
{
	if (((b.latch >> bit) & 1) == d)
		return;
	b.latch = (uint8_t)(b.latch ^ (1 << bit));
	if (bit == 1) {   // irq_mask_w
		b.irq_mask = (uint8_t)d;
		if (!d)
			b.irq_line = 0;
	} else if (bit == 3)
		b.flip = (uint8_t)d;
	// (Q2 sound_on_w: MAME doesn't support it, New Rally-X doesn't work with it)
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	switch (a) {
	case 0xa000: return port8(s_port_p1);
	case 0xa080: return port8(s_port_p2);
	case 0xa100: return port8(s_port_dsw);
	default: return 0;
	}
}

static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	uint8_t *p = s_wmap[a >> 8];
	if (p) {
		p[a & 0xff] = v;
		return;
	}
	if (a < 0xa010)
		b.radarattr[a & 0x0f] = v;
	else if (a >= 0xa100 && a < 0xa120)
		namco_wsg_pacman_sound_w(&s_wsg, a & 0x1f, v);
	else if (a == 0xa130)
		b.scrollx = v;
	else if (a == 0xa140)
		b.scrolly = v;
	else if (a >= 0xa180 && a < 0xa188)
		latch_w(a & 7, v & 1);
	// (0xa080 the watchdog, 0xa170 nothing)
}

static uint8_t main_in(z80 *z, uint8_t port)
{
	(void)z;
	(void)port;
	return 0;
}

static void main_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port == 0) {   // rallyx_interrupt_vector_w
		b.vector = v;
		s_main.int_data = v;
	}
}

// ---- drawing ----
static void cache_invalidate(void)
{
	if (s_tile_key)
		memset(s_tile_key, 0xff, (1024 + 256) * sizeof(s_tile_key[0]));
}

// one tile into a tilemap's cache: rallyx_get_tile_info (TILE_FLIPYX(attr >> 6) ^ TILE_FLIPX, category attr bit 5)
static void draw_tile(uint16_t *pix, int pw, int col, int row, uint8_t code, uint8_t attr)
{
	const uint8_t *src = s_chr + code * 64;
	const int fx = ((attr >> 6) & 1) ^ 1, fy = (attr >> 7) & 1;
	const uint16_t base = (uint16_t)((attr & 0x3f) * 4 | ((attr & 0x20) << 3));
	uint16_t *d = pix + row * 8 * pw + col * 8;
	for (int y = 0; y < 8; y++, d += pw) {
		const uint8_t *s = src + (fy ? 7 - y : y) * 8;
		for (int x = 0; x < 8; x++)
			d[x] = (uint16_t)(base + s[fx ? 7 - x : x]);
	}
}

static void update_caches(const snap_t *sn)
{
	for (int t = 0; t < 1024; t++) {   // bg: TILEMAP_SCAN_ROWS 32 x 32, the RAM at 0x400 / 0xc00
		const uint32_t key = sn->vram[0x400 + t] | (uint32_t)sn->vram[0xc00 + t] << 8;
		if (s_tile_key[t] == key)
			continue;
		s_tile_key[t] = key;
		draw_tile(s_bgpix, 256, t & 31, t >> 5, sn->vram[0x400 + t], sn->vram[0xc00 + t]);
	}
	for (int row = 0; row < 32; row++)   // fg: fg_tilemap_scan (col + (row << 5)), 8 x 32, the RAM at 0x000 / 0x800
		for (int col = 0; col < 8; col++) {
			const int idx = col + (row << 5);
			const uint32_t key = sn->vram[idx] | (uint32_t)sn->vram[0x800 + idx] << 8;
			uint32_t *k = &s_tile_key[1024 + row * 8 + col];
			if (*k == key)
				continue;
			*k = key;
			draw_tile(s_fgpix, 64, col, row, sn->vram[idx], sn->vram[0x800 + idx]);
		}
}

// the two tilemaps (screen_update_rallyx: bg over x < 224 (flipped: x >= 64), the radar elsewhere; the tilemaps'
// effective scroll as MAME's tilemap_t (set_scrolldx(3, 3) on bg, flipped around the visible area's centre)
static void draw_tilemaps(const snap_t *sn, uint16_t *bm, int pitch)
{
	const int flip = sn->flip;
	const int bx0 = flip ? 64 : 0, bx1 = flip ? SCR_W : 224;
	for (int v = 0; v < VIS_H; v++) {
		const int y = v + VIS_Y0;
		uint16_t *d = bm + v * pitch;
		uint8_t *pr = s_pri + v * SCR_W;
		int bty, fty;
		if (!flip) {
			bty = (y + sn->scrolly) & 255;
			fty = y & 255;
		} else {
			bty = 255 - ((y - sn->scrolly) & 255);
			fty = 255 - (y & 255);
		}
		const uint16_t *bl = s_bgpix + bty * 256, *fl = s_fgpix + fty * 64;
		for (int x = 0; x < SCR_W; x++) {
			uint16_t p;
			if (x >= bx0 && x < bx1)
				p = bl[flip ? 255 - ((x - 29 - sn->scrollx) & 255) : (x - 3 + sn->scrollx) & 255];
			else
				p = fl[flip ? 63 - ((x - 224) & 63) : x & 63];
			d[x] = (uint16_t)(p & 0xff);
			pr[x] = (uint8_t)(p >> 8);
		}
	}
}

// rallyx_draw_bullets: the radar dots (gfx 2, colour 0 at pen 0x100); pass 0 transpen 3, pass 1 transtable (pens
// 0-2 shadow the screen, pen 3 nothing)
static void draw_bullets(const snap_t *sn, uint16_t *bm, int pitch, int shadow)
{
	for (int offs = 0x14; offs < 0x20; offs++) {
		const uint8_t attr = sn->radarattr[offs & 0x0f];
		int x = sn->vram[0x20 + offs] + ((~attr & 0x01) << 8);
		const int y = 253 - sn->vram[0x820 + offs];
		if (sn->flip)
			x -= 3;
		const uint8_t *src = s_dots[((attr & 0x0e) >> 1) ^ 0x07];
		for (int j = 0; j < 4; j++) {
			const int yy = y + j - VIS_Y0;
			if (yy < 0 || yy >= VIS_H)
				continue;
			uint16_t *d = bm + yy * pitch;
			for (int i = 0; i < 4; i++) {
				const int xx = x + i;
				const uint8_t p = src[j * 4 + i];
				if (xx < 0 || xx >= SCR_W || p == 3)
					continue;
				d[xx] = shadow ? s_shadow[d[xx]] : (uint16_t)(0x100 + p);
			}
		}
	}
}

// rallyx_draw_sprites: prio_transmask with pmask 0x02 (the category 1 tiles over them; the bit 31 implicit: the
// sprites drawn before over the later ones)
static void draw_sprites(const snap_t *sn, uint16_t *bm, int pitch)
{
	const uint8_t *spr = sn->vram, *spr2 = sn->vram + 0x800;
	for (int offs = 0x20 - 2; offs >= 0x14; offs -= 2) {
		const int sx = spr[offs + 1] + ((spr2[offs + 1] & 0x80) << 1);
		const int sy = 241 - spr2[offs] - VIS_Y0;
		const int color = spr2[offs + 1] & 0x3f;
		const int fx = spr[offs] & 1, fy = (spr[offs] >> 1) & 1;
		const uint8_t *src = s_spr + ((spr[offs] & 0xfc) >> 2) * 256;
		const uint32_t trans = s_spr_trans[color];
		const uint16_t base = (uint16_t)(color * 4);
		for (int j = 0; j < 16; j++) {
			const int yy = sy + j;
			if (yy < 0 || yy >= VIS_H)
				continue;
			const uint8_t *s = src + (fy ? 15 - j : j) * 16;
			uint16_t *d = bm + yy * pitch;
			uint8_t *pr = s_pri + yy * SCR_W;
			for (int i = 0; i < 16; i++) {
				const int xx = sx + i;
				if (xx >= SCR_W)
					break;
				const uint8_t p = s[fx ? 15 - i : i];
				if ((trans >> p) & 1)
					continue;
				if (!(((1u << (pr[xx] & 0x1f)) & (0x02u | 1u << 31))))
					d[xx] = (uint16_t)(base + p);
				pr[xx] = 31;
			}
		}
	}
}

static void rx_render(void)
{
	const snap_t *sn = s_snap;
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	update_caches(sn);
	draw_tilemaps(sn, bm, pitch);
	draw_bullets(sn, bm, pitch, 0);
	draw_sprites(sn, bm, pitch);
	draw_bullets(sn, bm, pitch, 1);
}

static void vblank_capture(void)
{
	const unsigned pa = rbx_prof_enter(RX_PA_VBLANK);
	rbx_video_wait_idle();
	snap_t *sn = s_snap;
	memcpy(sn->vram, b.vram, sizeof(sn->vram));
	memcpy(sn->radarattr, b.radarattr, sizeof(sn->radarattr));
	sn->scrollx = b.scrollx;
	sn->scrolly = b.scrolly;
	sn->flip = b.flip;
	rbx_video_frame_done();
	rbx_prof_leave(pa);
}

// ---- frame ----
static void rx_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {   // vblank (line 240 from the reset, as MAME's screen): the frame, rallyx_vblank_irq
			vblank_capture();
			if (b.irq_mask)
				b.irq_line = 1;
		}
		rbx_prof_set(RX_PA_MAIN);
		b.tgt += LINE_CYCLES;
		z80_run(&s_main, (unsigned long)b.tgt, &b.irq_line, 0);
		rbx_prof_set(RX_PA_SOUND);
		memset(s_mix, 0, 3 * sizeof(s_mix[0]));
		namco_wsg_render(&s_wsg, s_mix, NULL, 3, WSG_RATE);
		for (int i = 0; i < 3; i++)
			rbx_audio_put(s_mix[i]);
	}
	rbx_prof_set(RBX_PA_DRIVER);
}

// ---- init / reset ----
static void rx_reset(void)
{
	memset(&b, 0, sizeof(b));   // (the RAM, the LS259 cleared, the vector 0 as machine_start)
	build_maps();
	z80_init(&s_main);
	s_main.read_byte = main_read;
	s_main.write_byte = main_write;
	s_main.port_in = main_in;
	s_main.port_out = main_out;
	s_main.read_map = s_rmap;
	s_main.int_data = b.vector;
	namco_wsg_init(&s_wsg, NAMCO_WSG_TYPE_WSG, CPU_CLOCK / 32, 0, s_wave, 256);
	rbx_video_wait_idle();
	cache_invalidate();
}

static void rx_exit(void);

static int find_machine(const char *machine)
{
	const char *colon = strchr(machine, ':');
	const size_t n = colon ? (size_t)(colon - machine) : strlen(machine);
	return n == 6 && !strncmp(machine, "rallyx", 6) ? 0 : -1;
}

// one element of a MAME gfx_layout (2 planes) from rom (bits past the end read as 0)
static void decode_elem(uint8_t *dst, const uint8_t *rom, uint32_t size, uint32_t base_bits, int w, int h,
                        const uint32_t *planes, const uint32_t *xo, const uint32_t *yo)
{
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			int p = 0;
			for (int pl = 0; pl < 2; pl++) {
				const uint32_t o = base_bits + planes[pl] + yo[y] + xo[x];
				const int bit = (o >> 3) < size ? (rom[o >> 3] >> (7 - (o & 7))) & 1 : 0;
				p = p << 1 | bit;
			}
			dst[y * w + x] = (uint8_t)p;
		}
}

// MAME compute_resistor_weights(0, 255, -1.0, ...) for three networks: all scaled so that the network with the
// greatest output gives 255
static void res_weights(const int *cnt, const int *const *res, double *const *w, const int *pd)
{
	double max = 0.0;
	for (int i = 0; i < 3; i++) {
		double sum = 0.0;
		for (int n = 0; n < cnt[i]; n++) {
			double r0 = pd[i] == 0 ? 1.0 / 1e12 : 1.0 / pd[i];
			double r1 = 1.0 / 1e12;
			for (int j = 0; j < cnt[i]; j++) {
				if (j == n)
					r1 += 1.0 / res[i][j];
				else
					r0 += 1.0 / res[i][j];
			}
			r0 = 1.0 / r0;
			r1 = 1.0 / r1;
			double v = 255.0 * r0 / (r1 + r0);
			if (v < 0)
				v = 0;
			if (v > 255)
				v = 255;
			w[i][n] = v;
			sum += v;
		}
		if (sum > max)
			max = sum;
	}
	const double scale = 255.0 / max;
	for (int i = 0; i < 3; i++)
		for (int n = 0; n < cnt[i]; n++)
			w[i][n] *= scale;
}

static uint32_t shade(uint32_t c)   // (the shadow group's contrast: rgb_t::clamp(c * 0.6f))
{
	const int r = (int)((float)((c >> 16) & 0xff) * SHADOW_FACTOR);
	const int g = (int)((float)((c >> 8) & 0xff) * SHADOW_FACTOR);
	const int bl = (int)((float)(c & 0xff) * SHADOW_FACTOR);
	return (uint32_t)(r << 16 | g << 8 | bl);
}

// rallyx_palette: 1 kohm pull-down on blue only; video_start_common's shadow table
static void build_palette(void)
{
	static const int res_rg[3] = { 1000, 470, 220 }, res_b[2] = { 470, 220 };
	double rw[3], gw[3], bw[2];
	const int cnt[3] = { 3, 3, 2 }, pd[3] = { 0, 0, 1000 };
	const int *const res[3] = { res_rg, res_rg, res_b };
	double *const w[3] = { rw, gw, bw };
	res_weights(cnt, res, w, pd);
	uint32_t rgb[32];
	for (int i = 0; i < 32; i++) {
		const uint8_t v = s_proms[i];
		const int r = (int)(rw[0] * (v & 1) + rw[1] * ((v >> 1) & 1) + rw[2] * ((v >> 2) & 1) + 0.5);
		const int g = (int)(gw[0] * ((v >> 3) & 1) + gw[1] * ((v >> 4) & 1) + gw[2] * ((v >> 5) & 1) + 0.5);
		const int bl = (int)(bw[0] * ((v >> 6) & 1) + bw[1] * ((v >> 7) & 1) + 0.5);
		rgb[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	for (int i = 0; i < 0x100; i++)
		s_pal[i] = rgb[s_proms[0x20 + i] & 0x0f];
	for (int i = 0x100; i < 0x104; i++)   // (the radar dots: colours 0x10-0x13)
		s_pal[i] = rgb[(i - 0x100) | 0x10];
	for (int i = 0; i < NBASE; i++)
		s_pal[NBASE + i] = shade(s_pal[i]);
	for (int i = 0; i < NPENS; i++)
		s_shadow[i] = (uint16_t)(i < 16 ? i + 16 : i < 32 ? i : i < NBASE ? i + NBASE : i);
	for (int c = 0; c < 64; c++) {
		s_spr_trans[c] = 0;
		for (int p = 0; p < 4; p++)
			if ((s_proms[0x20 + c * 4 + p] & 0x0f) == 0)
				s_spr_trans[c] |= (uint8_t)(1 << p);
	}
}

static int rx_init(const rbx_game *g)
{
	if (find_machine(g->machine) < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	uint32_t gfx_size = 0, dots_size = 0, proms_size = 0, wave_size = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *gfx = rbx_region("gfx1", &gfx_size);
	s_dots_rom = rbx_region("gfx2", &dots_size);
	s_proms = rbx_region("proms", &proms_size);
	s_wave = rbx_region("namco", &wave_size);
	if (!s_rom || s_rom_size < 0x4000 || !gfx || !s_dots_rom || dots_size < 0x80 || !s_proms || proms_size < 0x120 ||
	    !s_wave || wave_size < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_chr = (uint8_t *)malloc(256 * 64);
	s_spr = (uint8_t *)malloc(64 * 256);
	s_snap = (snap_t *)calloc(1, sizeof(snap_t));
	s_bgpix = (uint16_t *)calloc(1, 256 * 256 * sizeof(uint16_t));
	s_fgpix = (uint16_t *)calloc(1, 64 * 256 * sizeof(uint16_t));
	s_tile_key = (uint32_t *)malloc((1024 + 256) * sizeof(uint32_t));
	s_pri = (uint8_t *)calloc(1, SCR_W * VIS_H);
	if (!s_chr || !s_spr || !s_snap || !s_bgpix || !s_fgpix || !s_tile_key || !s_pri) {
		rx_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	// rallyx_charlayout / rallyx_spritelayout (planes 0, 4), both from gfx1's start
	static const uint32_t planes[2] = { 0, 4 };
	static const uint32_t txo[8] = { 64, 65, 66, 67, 0, 1, 2, 3 };
	static const uint32_t tyo[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	static const uint32_t sxo[16] = { 64, 65, 66, 67, 128, 129, 130, 131, 192, 193, 194, 195, 0, 1, 2, 3 };
	static const uint32_t syo[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 256, 264, 272, 280, 288, 296, 304, 312 };
	for (uint32_t t = 0; t < 256; t++)
		decode_elem(s_chr + t * 64, gfx, gfx_size, t * 128, 8, 8, planes, txo, tyo);
	for (uint32_t t = 0; t < 64; t++)
		decode_elem(s_spr + t * 256, gfx, gfx_size, t * 512, 16, 16, planes, sxo, syo);
	// dotlayout: 4x4, planes 6, 7; x 0, 8, 16, 24; y 0, 32, 64, 96; 16 bytes an element (pen = the byte's bits 1-0)
	for (int e = 0; e < 8; e++)
		for (int i = 0; i < 16; i++)
			s_dots[e][i] = (uint8_t)(s_dots_rom[e * 16 + i] & 3);
	build_palette();
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw = rbx_port_find("DSW");
	memset(s_page_00, 0, sizeof(s_page_00));
	if (rbx_audio_setup(WSG_RATE) || rbx_video_setup(SCR_W, VIS_H, NPENS)) {
		rx_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	rbx_prof_name(RBX_PA_DRV, s_pa_names, RX_PA_END - RBX_PA_DRV);
	rx_reset();
	return 0;
}

static void rx_exit(void)
{
	rbx_video_wait_idle();
	free(s_chr);
	free(s_spr);
	free(s_snap);
	free(s_bgpix);
	free(s_fgpix);
	free(s_tile_key);
	free(s_pri);
	s_chr = s_spr = s_pri = NULL;
	s_snap = NULL;
	s_bgpix = s_fgpix = NULL;
	s_tile_key = NULL;
}

// ---- save states ----
static int rx_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "rx", &b, sizeof(b));
	z80 c = s_main;
	rc |= rbx_state_io(ctx, "rx_z80", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "rx_wsg", &s_wsg, (uint32_t)NAMCO_WSG_STATE_SIZE);
	if (!rc && load) {
		c.read_byte = main_read;
		c.write_byte = main_write;
		c.port_in = main_in;
		c.port_out = main_out;
		c.userdata = NULL;
		c.read_map = s_rmap;
		c.op_rom = NULL;
		s_main = c;
		build_maps();
		rbx_video_wait_idle();
		cache_invalidate();
	}
	return rc ? -1 : 0;
}

static int rx_save(void *ctx) { return rx_state(ctx, 0); }
static int rx_load(void *ctx) { return rx_state(ctx, 1); }
static int rx_supported(const char *machine) { return find_machine(machine) >= 0; }

const rbx_driver rbx_drv_rallyx = { "Namco Rally-X", rx_init, rx_exit, rx_reset, rx_frame, rx_save, rx_load,
                                    rx_supported, rx_render, NULL };
