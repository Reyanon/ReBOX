/*  Beast Busters / Mechanized Attack, ported from MAME src/mame/snk/bbusters.cpp, mechatt.cpp and
    snk_bbusters_spr.cpp (BSD-3-Clause, copyright-holders: Bryan McPhail). 68000 (12 MHz) + Z80 (4 MHz) with a
    YM2610 (Beast Busters) / YM2608 (Mechanized Attack), two 8-bit latches (the 68000's write an NMI), a text layer,
    two 16x16 playfields and the zoomed sprite chips (one for Mechanized Attack, two for Beast Busters) whose line
    selection comes from the scale table ROM. Beast Busters' light guns through a uPD7004 ADC (its end of conversion
    the 68000's IRQ 2) and a parallel EEPROM kept as NVRAM; Mechanized Attack's read directly.
    Light guns: the players' crosshairs follow rbx_port_read of the GUN ports (the d-pad / left stick, core.c analog
    fields), drawn here over the picture.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 12000000
#define Z80_CLOCK 4000000
#define YM_CLOCK 8000000
#define LINES 256
#define FRAME_MHZ 60000
#define VIS_W 256
#define VIS_Y0 16
#define VIS_H 224
#define VBLANK_LINE 240
#define NPAL 2048
#define PEN_CROSS NPAL   // (the crosshair's colours after the palette)

struct bb_state {
	uint16_t ram[0x8000];        // 64KB work RAM
	uint16_t tx[0x800];          // 0x090000
	uint16_t sprram[0x8000];     // 0x0a0000-0x0affff (bbusters: sprites 1 at 0, sprites 2 at 0x4000 words)
	uint16_t pf[2][0x2000];      // playfields (bbusters 0x1000 words each)
	uint16_t pfx[0x1000];        // bbusters 0x0b4000-0x0b5fff
	uint16_t pal[0x800];
	uint16_t eprom[0x80];
	uint16_t sprbuf[2][0x800];   // buffered sprite RAM (vblank_copy_rising)
	uint16_t scroll[2][2];
	uint8_t zram[0x800];
	uint8_t latch, latch2;
	uint8_t adc_addr, adc_div, adc_busy;
	uint16_t adc_sar;
	int32_t adc_left;            // main CPU cycles until the conversion's end
	uint64_t cpu_frac, z80_frac, ym_frac;
	int32_t ym_irq;
	uint32_t frame;
	uint8_t state_end;
};
static struct bb_state *s_bp;
#define b (*s_bp)

static int s_mech;                   // Mechanized Attack
static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static uint8_t *s_gfx_tx, *s_gfx_bg[2], *s_gfx_spr[2];   // decoded, a byte a pixel
static uint32_t s_ntx, s_nbg[2], s_nspr[2];
static const uint8_t *s_scale[2];
static uint32_t s_scale_size[2];
static uint8_t *s_zmap[256];
static z80 s_z80;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int s_port_coins, s_port_in0, s_port_in1, s_port_dsw1, s_port_dsw2, s_port_gun[6];
static char s_nv_path[512];
static int s_nv_dirty;
static int s_nplayers;

static struct {
	uint16_t tx[0x800];
	uint16_t pf[2][0x2000];
	uint16_t spr[2][0x800];
	uint16_t pal[0x800];
	uint16_t scroll[2][2];
	int cross[3][2];
	int ncross;
} *s_snap;
static uint16_t (*s_sprbm)[VIS_W];   // the sprites of a chip over the frame, 0xffff empty (256 lines)

// ---- graphics decode (MAME gfx_layout, the first plane the most significant bit) ----
static int gfx_bit(const uint8_t *s, uint32_t bit) { return (s[bit >> 3] >> (7 - (bit & 7))) & 1; }
static uint8_t *decode(const uint8_t *src, uint32_t size, int w, int h, const uint32_t *planes, const uint32_t *xo,
                       const uint32_t *yo, uint32_t tilebits, uint32_t *count)
{
	const uint32_t n = size * 8 / tilebits;
	uint8_t *out = (uint8_t *)malloc((size_t)n * (size_t)(w * h));
	if (!out)
		return NULL;
	for (uint32_t t = 0; t < n; t++) {
		const uint32_t base = t * tilebits;
		uint8_t *d = out + (size_t)t * (size_t)(w * h);
		for (int y = 0; y < h; y++)
			for (int x = 0; x < w; x++) {
				int v = 0;
				for (int p = 0; p < 4; p++)
					v = v << 1 | gfx_bit(src, base + planes[p] + xo[x] + yo[y]);
				d[y * w + x] = (uint8_t)v;
			}
	}
	*count = n;
	return out;
}

// ---- I/O ----
static uint16_t gun_port(int i) { return s_port_gun[i] >= 0 ? (uint16_t)(rbx_port_read(s_port_gun[i]) & (s_mech ? 0xff : 0x3ff)) : 0; }

static void adc_write(int offset, uint8_t v)
{
	if (offset == 0) {   // the address, a conversion started (the input sampled a cycle on, EOC 100 on)
		b.adc_addr = v & 7;
		b.adc_busy = 1;
		b.adc_left = (int32_t)(101u * b.adc_div * (CPU_CLOCK / Z80_CLOCK));
	} else
		b.adc_div = (uint8_t)(1 << (v & 3));
}
static uint8_t adc_read(int offset)
{
	m68k_bus_set_line(2, 0);   // (eoc_ff cleared)
	return offset == 0 ? (uint8_t)((b.adc_sar & 3) << 6) : (uint8_t)((b.adc_sar >> 2) & 0xff);
}
static void adc_run(int cycles)
{
	if (!b.adc_busy)
		return;
	b.adc_left -= cycles;
	if (b.adc_left <= 0) {
		b.adc_busy = 0;
		// GUNY1 GUNX1 GUNY2 GUNX2 GUNY3 GUNX3 (s_port_gun: X1 Y1 X2 Y2 X3 Y3)
		const int a = b.adc_addr;
		b.adc_sar = a < 6 ? (uint16_t)(gun_port((a >> 1) * 2 + !(a & 1)) & 0x3ff) : 0x3ff;
		m68k_bus_set_line(2, 1);
	}
}

static uint16_t main_r16(uint32_t a)
{
	if (s_mech) {
		if (a == 0x0e0000) return (uint16_t)rbx_port_read(s_port_in0);
		if (a == 0x0e0002) return (uint16_t)rbx_port_read(s_port_dsw1);
		if (a == 0x0e0004 || a == 0x0e0006) {   // gun_r
			const int o = a == 0x0e0006;
			int x = gun_port(o * 2) + 0x18, y = gun_port(o * 2 + 1);
			if (x > 0xff) x = 0xff;
			if (y > 0xef) y = 0xef;
			return (uint16_t)(x | y << 8);
		}
		if (a == 0x0e8000) return b.latch2;
		return 0xffff;
	}
	switch (a) {
	case 0x0e0000: return (uint16_t)rbx_port_read(s_port_coins);
	case 0x0e0002: return (uint16_t)rbx_port_read(s_port_in0);
	case 0x0e0004: return (uint16_t)rbx_port_read(s_port_in1);
	case 0x0e0008: return (uint16_t)rbx_port_read(s_port_dsw1);
	case 0x0e000a: return (uint16_t)rbx_port_read(s_port_dsw2);
	case 0x0e0018: return b.latch2;
	case 0x0e8000: return 0xff00 | adc_read(0);
	case 0x0e8002: return 0xff00 | adc_read(1);
	}
	if (a >= 0x0f8000 && a <= 0x0f80ff) return (uint16_t)((b.eprom[(a >> 1) & 0x7f] & 0xff) | 0xff00);
	return 0xffff;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t v = main_r16(a & ~1u);
	return (uint8_t)((a & 1) ? v : v >> 8);
}

#define COMBINE(x) ((x) = (uint16_t)((v & mask) | ((x) & ~mask)))
static void sound_cmd(uint8_t v)
{
	b.latch = v;
	z80_gen_nmi(&s_z80);
}
static void main_w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	if (s_mech) {
		if (a >= 0x0b8000 && a <= 0x0b8003) { COMBINE(b.scroll[0][(a >> 1) & 1]); return; }
		if (a >= 0x0c8000 && a <= 0x0c8003) { COMBINE(b.scroll[1][(a >> 1) & 1]); return; }
		if (a == 0x0e8000 && (mask & 0xff)) { sound_cmd((uint8_t)v); return; }
		return;   // (coin counters, gun recoil)
	}
	if (a >= 0x0b8000 && a <= 0x0b8003) { COMBINE(b.scroll[0][(a >> 1) & 1]); return; }
	if (a >= 0x0b8008 && a <= 0x0b800b) { COMBINE(b.scroll[1][(a >> 1) & 1]); return; }
	if (a == 0x0e8000 && (mask & 0xff)) { adc_write(0, (uint8_t)v); return; }
	if (a == 0x0e8002 && (mask & 0xff)) { adc_write(1, (uint8_t)v); return; }
	if (a == 0x0f0018 && (mask & 0xff)) { sound_cmd((uint8_t)v); return; }
	if (a >= 0x0f8000 && a <= 0x0f80ff) {
		uint16_t *e = &b.eprom[(a >> 1) & 0x7f];
		const uint16_t old = *e;
		COMBINE(*e);
		if (*e != old)
			s_nv_dirty = 1;
	}
}
static void main_w16(uint32_t a, uint16_t v) { main_w16m(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	main_w16m(a & ~1u, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
}

// ---- the Z80 ----
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a == 0xf800)
		return b.latch;
	return 0xff;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf000 && a < 0xf800)
		b.zram[a - 0xf000] = v;
	else if (a == 0xf800)
		b.latch2 = v;
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	return port <= 0x03 ? rbx_ym_read(0, port & 3) : 0xff;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port <= 0x03)
		rbx_ym_write(0, port & 3, v);
}
static void ym_irq(int state) { b.ym_irq = state; }
static void z_map(void)
{
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0xf0 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (int p = 0xf0; p < 0xf8; p++)
		s_zmap[p] = b.zram + (p - 0xf0) * 256;
}
static void z_start(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = (const uint8_t *const *)s_zmap;
}

// ---- video ----
static uint32_t pal_rgb(uint16_t c)   // RGBx_444
{
	const uint32_t r = (c >> 12) & 15, g = (c >> 8) & 15, bl = (c >> 4) & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

// snk_bbusters_spr_device::draw_sprites into s_sprbm (pens color * 16 + pixel)
static void draw_sprites(int chip, int y0, int y1)
{
	const uint16_t *sprram = s_snap->spr[chip];
	const uint8_t *gfx = s_gfx_spr[chip];
	const uint32_t nel = s_nspr[chip];
	const uint8_t *scale = s_scale[chip];
	for (int i = y0; i < y1; i++)
		for (int x = 0; x < VIS_W; x++)
			s_sprbm[i][x] = 0xffff;
	if (!gfx || !scale)
		return;
	for (int offs = 0; offs < 0x800; offs += 4) {
		int sprite = sprram[offs + 1];
		int colour = sprram[offs + 0];
		if ((colour == 0xf7 || colour == 0xffff || colour == 0x43f9) && (sprite == 0x3fff || sprite == 0xffff || sprite == 0x0001))
			continue;
		int16_t y = (int16_t)sprram[offs + 3];
		int x = sprram[offs + 2];
		if (x & 0x200) x = -(0x100 - (x & 0xff));
		if (y > 320 || y < -256) y &= 0x1ff;
		const int block = (colour >> 8) & 3;
		const int fy = (colour >> 10) & 1, fx = (colour >> 11) & 1;
		const int color = (colour >> 12) & 15;
		sprite &= 0x3fff;
		static const uint32_t tab[4] = { 0x387f, 0x707f, 0xa07f, 0xc07f };
		static const int smask[4] = { 7, 0xf, 0x1f, 0x3f };
		const int size = 16 << block;
		const int sc = sprram[offs + 0] & smask[block];
		uint32_t tp = tab[block] + 0x80u * (uint32_t)sc;
		int count = size - sc;
		const int ex = count;
		if (y >= y1 || y + count <= y0)
			continue;
		const uint32_t xinc = (uint32_t)(count * 0x10000) / (uint32_t)size;
		int dy = y;
		while (count) {
			if (dy >= y0 && dy < y1) {
				uint16_t *dl = s_sprbm[dy];
				int srcline = tp < s_scale_size[chip] ? scale[tp] : 0;
				if (!fy)
					srcline = size - srcline - 1;
				int32_t xi = fx ? (ex - 1) * 0x10000 : 0;
				const uint8_t *src = NULL;
				for (int sx = 0; sx < size; sx++) {
					if ((sx & 15) == 0) {
						int code = 0;
						for (int k = 0; k < block; k++) {
							if (srcline & (0x10 << k)) code += 2 << (k * 2);
							if (sx & (0x10 << k)) code += 1 << (k * 2);
						}
						src = gfx + (size_t)(((uint32_t)(sprite + code)) % nel) * 256 + (size_t)((srcline & 15) * 16);
					}
					const uint8_t px = *src++;
					if (px != 15) {
						const int dx = (x + (xi >> 16)) & 0x1ff;
						if (dx < VIS_W)
							dl[dx] = (uint16_t)(color * 16 + px);
					}
					xi += fx ? -(int32_t)xinc : (int32_t)xinc;
				}
			}
			dy++;
			tp--;
			count--;
		}
	}
}

static void draw_pf(uint16_t *line, int layer, int y, int base, int trans)
{
	const uint16_t *vram = s_snap->pf[layer];
	const uint8_t *gfx = s_gfx_bg[layer];
	const uint32_t nel = s_nbg[layer];
	const int wmask = (s_mech ? 256 * 16 : 128 * 16) - 1;
	const int my = (y + s_snap->scroll[layer][1]) & 511;
	const int sx = s_snap->scroll[layer][0];
	for (int x = 0; x < VIS_W; x++) {
		const int mx = (x + sx) & wmask;
		const uint16_t t = vram[(mx >> 4) * 32 + (my >> 4)];
		const uint32_t code = (uint32_t)(t & 0xfff) % nel;
		const uint8_t px = gfx[code * 256 + (uint32_t)((my & 15) * 16 + (mx & 15))];
		if (!trans || px != 15)
			line[x] = (uint16_t)(base + (t >> 12) * 16 + px);
	}
}

static void draw_cross(uint16_t *bm, int pitch, int cx, int cy, int p)
{
	for (int d = -6; d <= 6; d++) {
		if (d > -2 && d < 2)
			continue;
		const int pen = PEN_CROSS + (p % 3);
		if (cx + d >= 0 && cx + d < VIS_W && cy >= 0 && cy < VIS_H)
			bm[cy * pitch + cx + d] = (uint16_t)pen;
		if (cy + d >= 0 && cy + d < VIS_H && cx >= 0 && cx < VIS_W)
			bm[(cy + d) * pitch + cx] = (uint16_t)pen;
	}
}

#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band);
static void bands_run(void)
{
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= BANDS)
			break;
		run_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}
static int bb_render_help(int helper)
{
	const int one = helper & 0x100;
	helper &= 0xff;
	if (helper < 1 || helper > 2 || !__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		for (;;) {
			const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
			if (bnd >= BANDS)
				break;
			run_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

// one band of lines (the frame split among the render thread and its helpers, render_help)
static void run_band(int band)
{
	const int y0 = VIS_Y0 + VIS_H * band / BANDS, y1 = VIS_Y0 + VIS_H * (band + 1) / BANDS;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int b0 = s_mech ? 512 : 768, b1 = s_mech ? 768 : 1280;
	// bbusters: the second chip's sprites split by priority around playfield 0, the first chip's over both
	draw_sprites(s_mech ? 0 : 1, y0, y1);
	for (int y = y0; y < y1; y++) {
		uint16_t *line = bm + (y - VIS_Y0) * pitch;
		const uint16_t *sl = s_sprbm[y];
		const int so = s_mech ? 256 : 512;
		draw_pf(line, 1, y, b1, 0);
		for (int x = 0; x < VIS_W; x++)
			if ((sl[x] & 0xf) != 0xf && (sl[x] & 0xc0) == 0xc0)
				line[x] = (uint16_t)(sl[x] + so);
		draw_pf(line, 0, y, b0, 1);
		for (int x = 0; x < VIS_W; x++)
			if ((sl[x] & 0xf) != 0xf && (sl[x] & 0xc0) != 0xc0)
				line[x] = (uint16_t)(sl[x] + so);
	}
	if (!s_mech) {
		draw_sprites(0, y0, y1);
		for (int y = y0; y < y1; y++) {
			uint16_t *line = bm + (y - VIS_Y0) * pitch;
			const uint16_t *sl = s_sprbm[y];
			for (int x = 0; x < VIS_W; x++)
				if ((sl[x] & 0xf) != 0xf)
					line[x] = (uint16_t)(sl[x] + 256);
		}
	}
	// the text layer (8x8, rows, pen 15 transparent)
	for (int y = y0; y < y1; y++) {
		uint16_t *line = bm + (y - VIS_Y0) * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t t = s_snap->tx[(y >> 3) * 32 + (x >> 3)];
			const uint32_t code = (uint32_t)(t & 0xfff) % s_ntx;
			const uint8_t px = s_gfx_tx[code * 64 + (uint32_t)((y & 7) * 8 + (x & 7))];
			if (px != 15)
				line[x] = (uint16_t)((t >> 12) * 16 + px);
		}
	}
}

static void bb_render(void)
{
	for (int i = 0; i < NPAL; i++)
		rbx_video.palette[i] = i < (s_mech ? 0x400 : 0x800) ? pal_rgb(s_snap->pal[i]) : 0;
	rbx_video.palette[PEN_CROSS] = 0xffffff;
	rbx_video.palette[PEN_CROSS + 1] = 0xffff40;
	rbx_video.palette[PEN_CROSS + 2] = 0x40ffff;
	bands_run();
	for (int p = 0; p < s_snap->ncross; p++)
		draw_cross(rbx_video.bitmap, rbx_video.pitch, s_snap->cross[p][0], s_snap->cross[p][1], p);
	rbx_video.palette_used = NPAL + 3;
}

static void crosshairs(void)
{
	int n = 0;
	for (int p = 0; p < s_nplayers; p++) {
		if (s_port_gun[p * 2] < 0)
			break;
		int gx = gun_port(p * 2), gy = gun_port(p * 2 + 1), x, y;
		if (s_mech) {   // (0-255 over the screen)
			x = gx * VIS_W / 256;
			y = gy * VIS_H / 256;
		} else {        // (MAME PORT_MINMAX over the screen)
			x = (gx - 0x136) * VIS_W / (0x36a - 0x136 + 1);
			y = (gy - 0xe6) * VIS_H / (0x272 - 0xe6 + 1);
		}
		s_snap->cross[n][0] = x;
		s_snap->cross[n][1] = y;
		n++;
	}
	s_snap->ncross = n;
}

static void vblank(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->tx, b.tx, sizeof(s_snap->tx));
	memcpy(s_snap->pf, b.pf, sizeof(s_snap->pf));
	memcpy(s_snap->spr, b.sprbuf, sizeof(s_snap->spr));
	memcpy(s_snap->pal, b.pal, sizeof(s_snap->pal));
	memcpy(s_snap->scroll, b.scroll, sizeof(s_snap->scroll));
	crosshairs();
	rbx_video_frame_done();
	// the sprite RAM buffered at the vblank's start (drawn the next frame)
	memcpy(b.sprbuf[0], b.sprram, sizeof(b.sprbuf[0]));
	memcpy(b.sprbuf[1], b.sprram + 0x4000, sizeof(b.sprbuf[1]));
	m68k_bus_hold_irq(s_mech ? 4 : 6);
}

static void bb_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE)
			vblank();
		const int c = rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		m68k_execute(c);
		if (!s_mech)
			adc_run(c);
		const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &b.ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void nv_load(void)
{
	for (int i = 0; i < 0x80; i++)
		b.eprom[i] = 0xffff;   // (DEFAULT_ALL_1)
	if (!s_nv_path[0])
		return;
	FILE *f = fopen(s_nv_path, "rb");
	if (!f)
		return;
	uint8_t raw[0x100];
	if (fread(raw, 1, sizeof(raw), f) == sizeof(raw))
		for (int i = 0; i < 0x80; i++)
			b.eprom[i] = (uint16_t)(raw[i * 2] << 8 | raw[i * 2 + 1]);
	fclose(f);
}
static void nv_save(void)
{
	if (!s_nv_path[0] || !s_nv_dirty || !s_bp)
		return;
	FILE *f = fopen(s_nv_path, "wb");
	if (!f)
		return;
	uint8_t raw[0x100];
	for (int i = 0; i < 0x80; i++) {
		raw[i * 2] = (uint8_t)(b.eprom[i] >> 8);
		raw[i * 2 + 1] = (uint8_t)b.eprom[i];
	}
	fwrite(raw, 1, sizeof(raw), f);
	fclose(f);
	s_nv_dirty = 0;
}

static void bb_reset(void)
{
	uint16_t ep[0x80];
	memcpy(ep, b.eprom, sizeof(ep));
	memset(&b, 0, offsetof(struct bb_state, state_end));
	memcpy(b.eprom, ep, sizeof(ep));
	b.adc_div = 1;
	b.adc_sar = 0x3ff;
	z_map();
	z_start();
	rbx_ym_reset(0);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void bb_exit(void)
{
	nv_save();
	s_nv_path[0] = 0;
	rbx_ym_exit(0);
	free(s_mix); s_mix = NULL;
	free(s_snap); s_snap = NULL;
	free(s_sprbm); s_sprbm = NULL;
	free(s_gfx_tx); s_gfx_tx = NULL;
	for (int i = 0; i < 2; i++) {
		free(s_gfx_bg[i]); s_gfx_bg[i] = NULL;
		free(s_gfx_spr[i]); s_gfx_spr[i] = NULL;
	}
	free(s_bp);
	s_bp = NULL;
}

static int bb_init(const rbx_game *g)
{
	s_mech = !strcmp(g->machine, "mechatt");
	s_nv_dirty = 0;
	if (!(s_bp = (struct bb_state *)calloc(1, sizeof(*s_bp))) || !(s_snap = calloc(1, sizeof(*s_snap))) ||
	    !(s_sprbm = calloc(256, sizeof(*s_sprbm)))) {
		rbx_fail("%s: out of memory", g->set);
		bb_exit();
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint32_t txs, bgs[2], sps[2] = { 0, 0 };
	const uint8_t *tx = rbx_region("tx_tiles", &txs);
	const uint8_t *bg0 = rbx_region("bg1_tiles", &bgs[0]), *bg1 = rbx_region("bg2_tiles", &bgs[1]);
	const uint8_t *sp0, *sp1 = NULL;
	if (s_mech) {
		sp0 = rbx_region("sprites", &sps[0]);
		s_scale[0] = rbx_region("sprites:scale_table", &s_scale_size[0]);
	} else {
		sp0 = rbx_region("sprites1", &sps[0]);
		sp1 = rbx_region("sprites2", &sps[1]);
		s_scale[0] = rbx_region("sprites1:scale_table", &s_scale_size[0]);
		s_scale[1] = rbx_region("sprites2:scale_table", &s_scale_size[1]);
	}
	if (!s_rom || !s_zrom || !tx || !bg0 || !bg1 || !sp0 || (!s_mech && (!sp1 || !s_scale[1])) || !s_scale[0]) {
		rbx_fail("%s: ROM regions missing", g->set);
		bb_exit();
		return -1;
	}
	// gfx_8x8x4_packed_msb, gfx_8x8x4_col_2x2_group_packed_msb, the sprite chip's spritelayout
	static const uint32_t pk[4] = { 0, 1, 2, 3 }, sp_pl[4] = { 0, 4, 8, 12 };
	uint32_t x8[8], y8[8], x16[16], y16[16], sx[16], sy[16];
	for (int i = 0; i < 8; i++) {
		x8[i] = (uint32_t)i * 4; y8[i] = (uint32_t)i * 32;
		x16[i] = (uint32_t)i * 4; x16[i + 8] = 512 + (uint32_t)i * 4;
		y16[i] = (uint32_t)i * 32; y16[i + 8] = 256 + (uint32_t)i * 32;
		sy[i] = (uint32_t)i * 32; sy[i + 8] = 512 + (uint32_t)i * 32;
	}
	for (int i = 0; i < 4; i++) {
		sx[i] = (uint32_t)i; sx[i + 4] = 16 + (uint32_t)i; sx[i + 8] = 256 + (uint32_t)i; sx[i + 12] = 272 + (uint32_t)i;
	}
	s_gfx_tx = decode(tx, txs, 8, 8, pk, x8, y8, 256, &s_ntx);
	s_gfx_bg[0] = decode(bg0, bgs[0], 16, 16, pk, x16, y16, 1024, &s_nbg[0]);
	s_gfx_bg[1] = decode(bg1, bgs[1], 16, 16, pk, x16, y16, 1024, &s_nbg[1]);
	s_gfx_spr[0] = decode(sp0, sps[0], 16, 16, sp_pl, sx, sy, 1024, &s_nspr[0]);
	if (sp1)
		s_gfx_spr[1] = decode(sp1, sps[1], 16, 16, sp_pl, sx, sy, 1024, &s_nspr[1]);
	if (!s_gfx_tx || !s_gfx_bg[0] || !s_gfx_bg[1] || !s_gfx_spr[0] || (sp1 && !s_gfx_spr[1])) {
		rbx_fail("%s: out of memory", g->set);
		bb_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	if (s_mech) {
		m68k_bus_map(0, 0x06ffff, s_rom, s_rom_size < 0x70000 ? s_rom_size : 0x70000, 1, 0);
		m68k_bus_map(0x070000, 0x07ffff, b.ram, sizeof(b.ram), 1, 1);
		m68k_bus_map(0x090000, 0x090fff, b.tx, sizeof(b.tx), 1, 1);
		m68k_bus_map(0x0a0000, 0x0a0fff, b.sprram, 0x1000, 1, 1);
		m68k_bus_map(0x0b0000, 0x0b3fff, b.pf[0], sizeof(b.pf[0]), 1, 1);
		m68k_bus_map(0x0c0000, 0x0c3fff, b.pf[1], sizeof(b.pf[1]), 1, 1);
		m68k_bus_map(0x0d0000, 0x0d07ff, b.pal, 0x800, 1, 1);
	} else {
		m68k_bus_map(0, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
		m68k_bus_map(0x080000, 0x08ffff, b.ram, sizeof(b.ram), 1, 1);
		m68k_bus_map(0x090000, 0x090fff, b.tx, sizeof(b.tx), 1, 1);
		m68k_bus_map(0x0a0000, 0x0affff, b.sprram, sizeof(b.sprram), 1, 1);
		m68k_bus_map(0x0b0000, 0x0b1fff, b.pf[0], 0x2000, 1, 1);
		m68k_bus_map(0x0b2000, 0x0b3fff, b.pf[1], 0x2000, 1, 1);
		m68k_bus_map(0x0b4000, 0x0b5fff, b.pfx, sizeof(b.pfx), 1, 1);
		m68k_bus_map(0x0d0000, 0x0d0fff, b.pal, sizeof(b.pal), 1, 1);
	}
	s_port_coins = rbx_port_find("COINS");
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	static const char *const gn[6] = { "GUNX1", "GUNY1", "GUNX2", "GUNY2", "GUNX3", "GUNY3" };
	for (int i = 0; i < 6; i++)
		s_port_gun[i] = rbx_port_find(gn[i]);
	s_nplayers = s_mech ? (strcmp(g->set, "mechattu1") ? 2 : 1) : (strcmp(g->set, "bbustersja") ? 3 : 2);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.clock = YM_CLOCK;
	yc.irq = ym_irq;
	if (s_mech) {
		yc.type = RBX_YM2608;
		yc.adpcma = rbx_region_opt("ymsnd:internal", &yc.adpcma_size);
		yc.adpcmb = rbx_region("ymsnd", &yc.adpcmb_size);
		yc.gain[0] = 115;              // routes: SSG 0.45, FM 0.8 / 0.8 (to mono)
		yc.gain[1] = yc.gain[2] = 102;
	} else {
		yc.type = RBX_YM2610;
		yc.adpcma = rbx_region("ymsnd:adpcma", &yc.adpcma_size);
		yc.adpcmb = rbx_region("ymsnd:adpcmb", &yc.adpcmb_size);
		yc.gain[0] = 256;              // routes: SSG 1.0, FM 1.0 / 1.0 (to mono)
		yc.gain[1] = yc.gain[2] = 128;
	}
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		bb_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, NPAL + 3)) {
		rbx_fail("%s: out of memory", g->set);
		bb_exit();
		return -1;
	}
	s_nv_path[0] = 0;
	if (!s_mech) {
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir)
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
		nv_load();
	}
	bb_reset();
	return 0;
}

static int bb_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	z80 z = s_z80;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "bb", &b, (uint32_t)offsetof(struct bb_state, state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = (const uint8_t *const *)s_zmap;
		s_z80 = z;
		z_map();
		s_nv_dirty = 1;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int bb_save(void *ctx) { return bb_state(ctx, 0); }
static int bb_load(void *ctx) { return bb_state(ctx, 1); }
static int bb_supported(const char *machine) { return !strcmp(machine, "bbusters") || !strcmp(machine, "mechatt"); }

const rbx_driver rbx_drv_bbusters = { "Beast Busters", bb_init, bb_exit, bb_reset, bb_frame, bb_save, bb_load,
                                      bb_supported, bb_render, bb_render_help };
