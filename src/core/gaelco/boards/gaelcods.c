/*  Gaelco 68000 + OKIM6295 boards of 1993-1994 (most with the DS5002FP protection MCU) and their ABM look-alikes:
    Thunder Hoop II (REF.940411), Glass / Super Splash, Target Hits / Quick Shots, World Rally (REF.930217),
    Blomby Car / Water Balls.
    Ported from MAME src/mame/gaelco/thoop2.cpp (BSD-3-Clause, copyright-holders: Manuel Abadia, Peter Ferrie,
    David Haywood), glass.cpp (BSD-3-Clause, copyright-holders: Manuel Abadia, David Haywood), targeth.cpp
    (BSD-3-Clause, copyright-holders: Manuel Abadia), wrally.cpp (BSD-3-Clause, copyright-holders: Manuel Abadia,
    Mike Coates), blmbycar.cpp (BSD-3-Clause, copyright-holders: Luca Elia), gaelco_wrally_sprites.cpp
    (BSD-3-Clause, copyright-holders: Manuel Abadia, Mike Coates, Nicola Salmoria, Miguel Angel Horna, Luca Elia,
    David Haywood), gaelco_ds5002fp.cpp (BSD-3-Clause, copyright-holders: Vas Crabb) and
    src/devices/cpu/mcs51/ds5002fp.cpp (BSD-3-Clause, copyright-holders: Steve Ellenoff, Manuel Abadia, Couriersud)
    for the MCU's data bus partition.
    68000 at 12 MHz, two 16x16 tilemaps (32x32 or 64x32 tiles), 16x16 (8x8 on Thunder Hoop II) sprites, an OKIM6295
    with the upper 64 KB of its space banked; the DS5002FP (an 8051 running from its battery-backed SRAM, the 68000's
    shared RAM at 0x8000 of its data space); Glass's picture blitter; World Rally's video RAM encryption, shadow
    sprites and steering ADC; Target Hits' light guns.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../sound/okim6295.h"
#include "../machine/gaelcrpt.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { M_THOOP2, M_GLASS, M_TARGETH, M_WRALLY, M_BLMBYCAR, M_WATRBALL };
enum { GFX_THOOP2, GFX_GLASS, GFX_QUARTER };   // the gfx layouts (see gfx_setup)

typedef struct {
	const char *machine;
	int map, gfx, mcu;
	int mcu_part;               // the DS5002FP's byte-wide data range start (MCON bit 4: 0x1000, else 0)
	uint32_t frame_mhz;
	int lines, vbl_line;
	int x0, y0, w, h;           // the visible area in the screen bitmap
	int cols;                   // tilemap width in tiles (rows: 32)
	int npal;
} gds_cfg;

static const gds_cfg s_cfgs[] = {
	{ "thoop2", M_THOOP2, GFX_THOOP2, 1, 0x1000, 59240, 512, 256, 0, 16, 320, 240, 32, 1024 },
	{ "glass", M_GLASS, GFX_GLASS, 0, 0, 57420, 512, 256, 0, 16, 368, 240, 32, 1024 },
	{ "glass_ds5002fp", M_GLASS, GFX_GLASS, 1, 0, 57420, 512, 256, 0, 16, 368, 240, 32, 1024 },
	{ "targeth", M_TARGETH, GFX_QUARTER, 1, 0, 60000, 256, 248, 24, 16, 336, 232, 64, 1024 },
	{ "wrally", M_WRALLY, GFX_GLASS, 1, 0, 60000, 512, 248, 8, 16, 368, 232, 64, 8192 },
	{ "blmbycar", M_BLMBYCAR, GFX_QUARTER, 0, 0, 60000, 256, 0, 0, 0, 384, 256, 64, 8192 },
	{ "watrball", M_WATRBALL, GFX_QUARTER, 0, 0, 60000, 256, 0, 0, 16, 384, 240, 64, 8192 },
};
#define NCFG (int)(sizeof(s_cfgs) / sizeof(s_cfgs[0]))

static const gds_cfg *s_cfg;
static uint8_t *s_rom, *s_gfx, *s_okirom, *s_sram, *s_bmap;
static uint32_t s_rom_size, s_gfx_size, s_oki_size, s_bmap_size;
static uint16_t *s_wram;      // work RAM (thoop2 / targeth: 0xfe0000-0xfeffff; glass / wrally / blmbycar: 0xfec000-0xfeffff)
static uint16_t *s_share;     // its part the MCU sees
static uint32_t s_share_mask; // (bytes - 1)
static uint16_t *s_vram;      // 0x2000 words (blmbycar: layer 1 then layer 0)
static uint16_t *s_pal;       // up to 0x2000 words
static uint16_t *s_spr;       // 0x1000 words
static uint16_t *s_xram;      // RAM nothing else reads: glass 0x102000-0x102fff, blmbycar 0x440000-0x441fff
static uint16_t s_vregs[4];
static uint16_t s_scroll[2][2];   // blmbycar: [layer][y, x]
static okim6295_t s_oki;
static mcs51_t s_mcu;
static gaelcrpt_t s_crypt;
static int s_port[8];
static int32_t *s_mix;
static int s_mix_cap;
// the 8x8 gfx elements (16x16 tiles are four: 4n top left, +1 bottom left, +2 top right, +3 bottom right): pen bit k
// of a row's pixel i is bit 7 - i of the byte at s_pl[3 - k] + element * s_inc + row * s_stride
static uint32_t s_pl[4], s_inc, s_stride, s_nelem;
static uint64_t s_spread[256];
static uint32_t s_palc[8192];
static uint16_t s_palraw[8192];
static int s_pal_valid;
static uint8_t *s_pri;        // thoop2's priority buffer
static uint16_t *s_sprbm;     // wrally / blmbycar sprite bitmap (1024 x 512)
// thoop2: per (tilemap 0 state, tilemap 1 state) the winner (0: pen 0, 1: tilemap 0, 2: tilemap 1) and the priority
// code; state = category * 3 + pen layer (1: pens 1-7, 2: pens 8-15), 0 transparent
static uint8_t s_win[144], s_pcode[144];

static struct {
	uint64_t cpu_frac, mcu_frac, oki_frac;
	int32_t mcu_debt, cpu_debt;   // (cycles owed: a slice's overshoot taken from the next one)
	uint32_t okibank;
	uint8_t latch;              // LS259 outputs
	uint8_t adc[2];
	uint8_t bl_cmd, bl_bit, bl_pic;   // glass blitter: command shift, bits, the picture shown (0x80 | command, 0: none)
	uint8_t pot, pot_old, rnd, wb_ret;
	uint32_t frame;
	int state_end;
} b;

static struct {
	uint16_t vram[0x2000], pal[0x2000], spr[0x1000], vregs[4], scroll[2][2];
	uint8_t bl_pic, flip;
} *s_snap;

// ---- MCU (gaelco_ds5002fp: SRAM program; data space: the SRAM on the byte-wide bus from the partition to 0x7fff,
// the host window at 0x8000-0xffff; MAME's ds5002fp external_ram_iaddr takes BIT(MCON, 4) as the partition) ----
static uint8_t mcu_xr(void *user, uint16_t a)
{
	(void)user;
	if (a < 0x8000) return a >= (uint16_t)s_cfg->mcu_part ? s_sram[a] : 0;
	return ((const uint8_t *)s_share)[((a - 0x8000) & s_share_mask) ^ 1];
}
static void mcu_xw(void *user, uint16_t a, uint8_t v)
{
	(void)user;
	if (a < 0x8000) {
		if (a >= (uint16_t)s_cfg->mcu_part) s_sram[a] = v;
	} else
		((uint8_t *)s_share)[((a - 0x8000) & s_share_mask) ^ 1] = v;
}
static void mcu_tx(void *user, int data)
{
	(void)user;
	(void)data;
}

// ---- sound ----
static uint8_t oki_bank_read(void *user, uint32_t a)
{
	(void)user;
	if (a >= 0x30000)   // 0x30000-0x3ffff: the bank (configure_entries(0, 16, oki, 0x10000))
		a = b.okibank * 0x10000 + (a & 0xffff);
	return s_oki_size ? s_okirom[a % s_oki_size] : 0;
}

static uint16_t port(int i, uint16_t mask) { return s_port[i] >= 0 ? (uint16_t)(rbx_port_read(s_port[i]) & mask) : 0; }

// ---- LS259 ----
static void latch_w(int bit, int state)
{
	const uint8_t old = b.latch;
	b.latch = (uint8_t)((b.latch & ~(1 << bit)) | ((state & 1) << bit));
	if (old == b.latch || s_cfg->map != M_WRALLY)
		return;
	if (bit == 6 && !(state & 1)) {   // adc_en: sample the pot wheels
		b.adc[0] = (uint8_t)port(6, 0xff);
		b.adc[1] = (uint8_t)port(7, 0xff);
	} else if (bit == 7 && !(state & 1)) {   // adc_clk: the next bit
		b.adc[0] <<= 1;
		b.adc[1] <<= 1;
	}
}

// the glass blitter: a picture of the bitmap ROM (or none), the five command bits P0 P1 B2 B1 B0 written one by one
static void blitter_w(uint16_t v)
{
	b.bl_cmd = (uint8_t)(((b.bl_cmd << 1) | (v & 1)) & 0x1f);
	if (++b.bl_bit == 5) {
		b.bl_bit = 0;
		b.bl_pic = (b.bl_cmd & 0x18) ? (uint8_t)(0x80 | b.bl_cmd) : 0;
	}
}

// ---- main bus ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	switch (s_cfg->map) {
	case M_THOOP2:
		switch (a) {
		case 0x700000: return port(1, 0xff);   // DSW2
		case 0x700002: return port(0, 0xff);   // DSW1
		case 0x700004: return port(2, 0xff);
		case 0x700006: return port(3, 0xff);
		case 0x700008: return port(4, 0xff);
		case 0x70000e: return oki_read(&s_oki);
		}
		break;
	case M_GLASS:
		switch (a) {
		case 0x700000: return port(1, 0xff);
		case 0x700002: return port(0, 0xff);
		case 0x700004: return port(2, 0xff);
		case 0x700006: return port(3, 0xffff);
		case 0x70000e: return oki_read(&s_oki);
		}
		break;
	case M_TARGETH:
		if (a >= 0x108000 && a < 0x108008) return port(4 + (int)((a >> 1) & 3), 0xffff);   // GUNX1 GUNY1 GUNX2 GUNY2
		switch (a) {
		case 0x700000: return port(1, 0xff);
		case 0x700002: return port(0, 0xff);
		case 0x700006: return port(2, 0xff);   // SYSTEM
		case 0x700008: return port(3, 0xff);   // SERVICE
		case 0x70000a: return (uint16_t)(port(3, 0xff) << 8);   // (quickshts' service switch)
		case 0x70000e: return oki_read(&s_oki);
		}
		break;
	case M_WRALLY:
		if (a >= 0x108000 && a < 0x108008) return s_vregs[(a >> 1) & 3];
		switch (a) {
		case 0x700000: return port(0, 0xffff);
		case 0x700002: return port(1, 0xffff);
		case 0x700004: return port(2, 0xffff);
		case 0x700008:
			rbx_port_custom(s_port[3], 0x0c, ((b.adc[0] >> 7) & 1) << 2 | ((b.adc[1] >> 7) & 1) << 3);
			return port(3, 0xffff);
		case 0x70000e: return oki_read(&s_oki);
		}
		break;
	case M_BLMBYCAR:
	case M_WATRBALL:
		switch (a) {
		case 0x700000: return port(0, 0xffff);
		case 0x700002: return port(1, 0xffff);
		case 0x70000e: return oki_read(&s_oki);
		}
		if (s_cfg->map == M_BLMBYCAR) {
			if (a == 0x700004) return (uint16_t)((port(2, 0xff) << 8) | 0xff);   // opt_wheel_r
			if (a == 0x700006) return port(4, 0xffff);   // UNK
			if (a == 0x700008) {   // pot_wheel_r (MAME: machine().rand() & 8)
				b.rnd = (uint8_t)(b.rnd * 109 + 89);
				return (uint16_t)(((b.pot >> 7) & 1) << 2 | (b.rnd & 0x08));
			}
		} else if (a == 0x700008) {
			b.wb_ret ^= 0x08;   // unk_r: must toggle
			return b.wb_ret;
		}
		break;
	}
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void wmask(uint16_t *p, uint16_t v, uint16_t mask) { *p = (uint16_t)((*p & ~mask) | (v & mask)); }

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	const int map = s_cfg->map;
	if (map == M_WRALLY && a >= 0x100000 && a < 0x104000) {   // vram_w: encrypted
		const int off = (int)((a - 0x100000) >> 1);
		v = gaelcrpt_decrypt(&s_crypt, m68k_get_reg(NULL, M68K_REG_PPC), off, v);
		wmask(&s_vram[off], v, mask);
		return;
	}
	if (map == M_BLMBYCAR || map == M_WATRBALL) {
		if (a >= 0x10c000 && a < 0x10c008) wmask(&s_scroll[a < 0x10c004 ? 1 : 0][(a >> 1) & 1], v, mask);
		else if (a >= 0x444000 && a < 0x446000) wmask(&s_spr[(a - 0x444000) >> 1], v, mask);
		else if (a == 0x70000c) { if (mask & 0xff) b.okibank = v & 0x0f; }
		else if (a == 0x70000e) { if (mask & 0xff) oki_write(&s_oki, (uint8_t)v); }
		else if (map == M_BLMBYCAR && a == 0x70006a) { if (mask & 0xff) b.pot = (uint8_t)rbx_port_read(s_port[3]); }
		else if (map == M_BLMBYCAR && a == 0x70007a && (mask & 0xff)) {   // pot_wheel_shift_w
			if (b.pot_old == 0xff && (v & 0xff) == 0)
				b.pot <<= 1;
			b.pot_old = (uint8_t)v;
		}
		return;
	}
	if (a >= 0x108000 && a < 0x108008) {
		wmask(&s_vregs[(a >> 1) & 3], v, mask);
		return;
	}
	if (map == M_GLASS) {
		if (a == 0x108008) { if (mask & 0xff00) m68k_bus_set_line(6, 0); }   // clr_int_w
		else if (a == 0x700008) blitter_w(v);
		else if ((a & ~0x70u) == 0x70000a) latch_w((int)((a >> 4) & 7), v & 1);   // coin_w (counters, lockout, mute)
	} else if ((a & ~0x70u) == 0x70000a) {
		if (mask & 0xff) latch_w((int)((a >> 4) & 7), v & 1);
	}
	if (a == 0x70000c) { if (mask & 0xff) b.okibank = v & 0x0f; }
	else if (a == 0x70000e) { if (mask & 0xff) oki_write(&s_oki, (uint8_t)v); }
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static inline uint64_t row8(uint32_t e, int py)
{
	const uint32_t o = e * s_inc + (uint32_t)py * s_stride;
	return s_spread[s_gfx[s_pl[0] + o]] << 3 | s_spread[s_gfx[s_pl[1] + o]] << 2 | s_spread[s_gfx[s_pl[2] + o]] << 1 |
	       s_spread[s_gfx[s_pl[3] + o]];
}

// the 16 pens of row py of 16x16 tile code (flips applied)
static inline void tile_row16(uint32_t code, int py, int fx, int fy, uint8_t *pens)
{
	if (fy) py = 15 - py;
	const uint32_t e = rbx_wrap(code * 4, s_nelem) + (uint32_t)(py >> 3);
	uint64_t l = row8(e, py & 7), r = row8(e + 2 < s_nelem ? e + 2 : e, py & 7);
	uint8_t t[16];
	memcpy(t, &l, 8);
	memcpy(t + 8, &r, 8);
	if (fx)
		for (int i = 0; i < 16; i++) pens[i] = t[15 - i];
	else
		memcpy(pens, t, 16);
}

static void gfx_setup(void)
{
	switch (s_cfg->gfx) {
	case GFX_THOOP2: {   // planes { 8, 0, RGN_FRAC(1,2)+8, RGN_FRAC(1,2) }, rows of 2 bytes
		const uint32_t h = s_gfx_size / 2;
		s_pl[0] = 1; s_pl[1] = 0; s_pl[2] = h + 1; s_pl[3] = h;
		s_inc = 16; s_stride = 2; s_nelem = h / 16;
		break;
	}
	case GFX_GLASS: {   // planes { RGN_FRAC(1,2)+8, RGN_FRAC(1,2), 8, 0 }
		const uint32_t h = s_gfx_size / 2;
		s_pl[0] = h + 1; s_pl[1] = h; s_pl[2] = 1; s_pl[3] = 0;
		s_inc = 16; s_stride = 2; s_nelem = h / 16;
		break;
	}
	default: {   // planes { RGN_FRAC(3,4), RGN_FRAC(2,4), RGN_FRAC(1,4), 0 }, rows of 1 byte
		const uint32_t q = s_gfx_size / 4;
		s_pl[0] = 3 * q; s_pl[1] = 2 * q; s_pl[2] = q; s_pl[3] = 0;
		s_inc = 8; s_stride = 1; s_nelem = q / 8;
		break;
	}
	}
	for (int v = 0; v < 256; v++) {
		uint64_t e = 0;
		for (int i = 0; i < 8; i++)
			if (v & (0x80 >> i))
				e |= (uint64_t)1 << (i * 8);
		s_spread[v] = e;
	}
}

static void update_palette(void)
{
	const int n = s_cfg->npal;
	const int b444 = n == 8192;
	for (int i = 0; i < n; i++) {
		const uint16_t c = s_snap->pal[i];
		if (s_pal_valid && s_palraw[i] == c)
			continue;
		s_palraw[i] = c;
		int r, g, bl;
		if (b444) {   // xBRG_444
			bl = ((c >> 8) & 15) * 17; r = ((c >> 4) & 15) * 17; g = (c & 15) * 17;
		} else {      // xBGR_555
			const int r5 = c & 31, g5 = (c >> 5) & 31, b5 = (c >> 10) & 31;
			r = (r5 << 3) | (r5 >> 2); g = (g5 << 3) | (g5 >> 2); bl = (b5 << 3) | (b5 >> 2);
		}
		s_palc[i] = (uint32_t)(r << 16 | g << 8 | bl);
		rbx_video.palette[i] = s_palc[i];
	}
	s_pal_valid = 1;
}

// one line of tilemap l: palette indices, pens and categories of the visible pixels (screen bitmap line y)
static void tm_line(int l, int y, uint16_t *col, uint8_t *pen, uint8_t *cat)
{
	const int map = s_cfg->map, cols = s_cfg->cols, w = s_cfg->w;
	const uint16_t *vr = s_snap->vregs;
	int sx, sy;
	const uint16_t *base;
	if (map == M_BLMBYCAR || map == M_WATRBALL) {
		sy = s_snap->scroll[l][0] + (l ? 1 : 0);
		sx = s_snap->scroll[l][1] + (l ? 5 : 0);
		base = s_snap->vram + (l ? 0 : 0x1000);
	} else {
		sy = l ? vr[2] : vr[0];
		sx = l ? vr[3] : vr[1] + 4;
		base = s_snap->vram + l * (cols == 32 ? 0x800 : 0x1000);
	}
	const int wmask = cols * 16 - 1;
	const int ty = (y + sy) & 511;
	const uint16_t *row = base + (ty >> 4) * cols * 2;
	int x = 0;
	uint8_t pens[16];
	while (x < w) {
		const int tx = (s_cfg->x0 + x + sx) & wmask;
		const uint16_t *t = row + (tx >> 4) * 2;
		const int data = t[0], data2 = t[1];
		uint32_t code;
		int color, fx, fy, k = 0;
		switch (map) {
		case M_THOOP2:
			code = (uint32_t)(((data & 0xfffc) >> 2) | ((data & 3) << 14));
			color = data2 & 0x3f; k = (data2 >> 6) & 3;
			fx = (data2 >> 14) & 1; fy = (data2 >> 15) & 1;
			break;
		case M_GLASS:
			code = (uint32_t)(((data & 3) << 14) | ((data & 0xfffc) >> 2));
			color = 0x20 + (data2 & 0x1f);
			fx = (data2 >> 6) & 1; fy = (data2 >> 7) & 1;
			break;
		case M_TARGETH:   // TILE_FLIPXY((data2 >> 5) & 3)
			code = (uint32_t)(data & 0x3fff); color = data2 & 0x1f;
			fy = (data2 >> 5) & 1; fx = (data2 >> 6) & 1;
			break;
		case M_WRALLY:
			code = (uint32_t)(data & 0x3fff); color = data2 & 0x1f; k = (data2 >> 5) & 1;
			fx = (data2 >> 6) & 1; fy = (data2 >> 7) & 1;
			break;
		default:          // blmbycar: the whole word is the code
			code = (uint32_t)data; color = data2 & 0x1f; k = (data2 >> 5) & 1;
			fx = (data2 >> 6) & 1; fy = (data2 >> 7) & 1;
			break;
		}
		tile_row16(code, ty & 15, fx, fy, pens);
		const int px0 = tx & 15;
		int n = 16 - px0;
		if (n > w - x) n = w - x;
		const uint16_t cb = (uint16_t)(color << 4);
		for (int i = 0; i < n; i++) {
			const uint8_t p = pens[px0 + i];
			col[x + i] = (uint16_t)(cb | p);
			pen[x + i] = p;
			cat[x + i] = (uint8_t)k;
		}
		x += n;
	}
}

// ---- thoop2 ----
static void build_draw_table(void)
{
	// screen_update: { tilemap, pen layer, category, priority code }
	static const uint8_t ops[16][4] = {
		{ 1, 2, 3, 0 }, { 0, 2, 3, 0 }, { 1, 1, 3, 1 }, { 0, 1, 3, 1 }, { 1, 2, 2, 1 }, { 0, 2, 2, 1 },
		{ 1, 1, 2, 2 }, { 0, 1, 2, 2 }, { 1, 2, 1, 2 }, { 0, 2, 1, 2 }, { 1, 1, 1, 4 }, { 0, 1, 1, 4 },
		{ 1, 2, 0, 4 }, { 0, 2, 0, 4 }, { 1, 1, 0, 8 }, { 0, 1, 0, 8 },
	};
	for (int s0 = 0; s0 < 12; s0++)
		for (int s1 = 0; s1 < 12; s1++) {
			int win = 0, pri = 0;
			for (int i = 0; i < 16; i++) {
				const int s = ops[i][0] ? s1 : s0;
				if (s % 3 == ops[i][1] && s / 3 == ops[i][2]) {
					win = ops[i][0] + 1;
					pri |= ops[i][3];
				}
			}
			s_win[s0 * 12 + s1] = (uint8_t)win;
			s_pcode[s0 * 12 + s1] = (uint8_t)pri;
		}
}

static void render_thoop2(void)
{
	const int w = s_cfg->w, h = s_cfg->h, pitch = rbx_video.pitch;
	uint16_t col0[512], col1[512];
	uint8_t p0[512], p1[512], k0[512], k1[512];
	for (int y = 0; y < h; y++) {
		tm_line(0, y + s_cfg->y0, col0, p0, k0);
		tm_line(1, y + s_cfg->y0, col1, p1, k1);
		uint16_t *d = rbx_video.bitmap + y * pitch;
		uint8_t *pr = s_pri + y * pitch;
		for (int x = 0; x < w; x++) {
			const int s0 = p0[x] ? k0[x] * 3 + (p0[x] >= 8 ? 2 : 1) : 0;
			const int s1 = p1[x] ? k1[x] * 3 + (p1[x] >= 8 ? 2 : 1) : 0;
			const int k = s0 * 12 + s1;
			const int win = s_win[k];
			d[x] = win == 1 ? col0[x] : win == 2 ? col1[x] : 0;
			pr[x] = s_pcode[k];
		}
	}
	const uint16_t *spr = s_snap->spr;
	for (int i = 0x800 - 4 - 1; i >= 3; i -= 4) {
		const int sx = spr[i + 2] & 0x01ff;
		const int sy = (240 - (spr[i] & 0x00ff)) & 0x00ff;
		uint32_t number = spr[i + 3];
		const int color = (spr[i + 2] & 0x7e00) >> 9;
		const int attr = (spr[i] & 0xfe00) >> 9;
		int priority = (spr[i] & 0x3000) >> 12;
		const int xflip = (attr >> 5) & 1, yflip = (attr >> 6) & 1;
		if (color >= 0x38)
			priority = 4;
		uint32_t pmask;
		switch (priority) {
		case 0: pmask = 0xff00; break;
		case 1: pmask = 0xff00 | 0xf0f0; break;
		case 2: pmask = 0xff00 | 0xf0f0 | 0xcccc; break;
		case 3: pmask = 0xff00 | 0xf0f0 | 0xcccc | 0xaaaa; break;
		default: pmask = 0; break;
		}
		pmask |= 1u << 31;
		number |= (number & 3) << 16;
		int size;
		if (attr & 0x04)
			size = 1;
		else {
			size = 2;
			number &= ~3u;
		}
		const uint16_t cb = (uint16_t)(color << 4);
		for (int yy = 0; yy < size; yy++)
			for (int xx = 0; xx < size; xx++) {
				const int ex = xflip ? size - 1 - xx : xx, ey = yflip ? size - 1 - yy : yy;
				const uint32_t e = rbx_wrap(number + (uint32_t)(ex * 2 + ey), s_nelem);
				const int x0 = sx - 0x0f + xx * 8 - s_cfg->x0, y0 = sy + yy * 8 - s_cfg->y0;
				if (x0 >= w || x0 + 8 <= 0 || y0 >= h || y0 + 8 <= 0)
					continue;
				for (int py = 0; py < 8; py++) {
					const int yy2 = y0 + py;
					if (yy2 < 0 || yy2 >= h)
						continue;
					const uint64_t r = row8(e, yflip ? 7 - py : py);
					uint8_t pens[8];
					memcpy(pens, &r, 8);
					uint16_t *d = rbx_video.bitmap + yy2 * pitch;
					uint8_t *pr = s_pri + yy2 * pitch;
					for (int px = 0; px < 8; px++) {
						const int xx2 = x0 + px;
						if (xx2 < 0 || xx2 >= w)
							continue;
						const uint8_t p = pens[xflip ? 7 - px : px];
						if (!p)
							continue;
						if (!((1u << pr[xx2]) & pmask))
							d[xx2] = (uint16_t)(cb | p);
						pr[xx2] = 31;
					}
				}
			}
	}
}

// a 16x16 sprite with pen 0 transparent, clipped to the visible area (screen bitmap coordinates)
static void sprite16(uint32_t code, uint16_t cb, int fx, int fy, int sx, int sy)
{
	const int w = s_cfg->w, h = s_cfg->h, pitch = rbx_video.pitch;
	const int x0 = sx - s_cfg->x0, y0 = sy - s_cfg->y0;
	if (x0 >= w || x0 + 16 <= 0 || y0 >= h || y0 + 16 <= 0)
		return;
	uint8_t pens[16];
	for (int py = 0; py < 16; py++) {
		const int y = y0 + py;
		if (y < 0 || y >= h)
			continue;
		tile_row16(code, py, fx, fy, pens);
		uint16_t *d = rbx_video.bitmap + y * pitch;
		for (int px = 0; px < 16; px++) {
			const int x = x0 + px;
			if (x >= 0 && x < w && pens[px])
				d[x] = (uint16_t)(cb | pens[px]);
		}
	}
}

static void render_glass_targeth(void)
{
	const int w = s_cfg->w, h = s_cfg->h, pitch = rbx_video.pitch;
	const int glass = s_cfg->map == M_GLASS;
	uint16_t col0[512], col1[512];
	uint8_t p0[512], p1[512], k[512];
	const uint8_t pic = s_snap->bl_pic;
	for (int y = 0; y < h; y++) {
		const int by = y + s_cfg->y0;
		uint16_t *d = rbx_video.bitmap + y * pitch;
		tm_line(0, by, col0, p0, k);
		tm_line(1, by, col1, p1, k);
		if (glass) {   // black, then the blitter's 320x200 picture at (0x18, 0x24), then the tilemaps
			for (int x = 0; x < w; x++)
				d[x] = 1024;
			if (by >= 0x24 && by < 0x24 + 200) {
				const uint8_t *src = NULL;
				if (pic) {
					const uint32_t o = (uint32_t)(pic & 7) * 0x10000 + (uint32_t)(pic & 8) * 0x10000 + 0x140 +
					                   (uint32_t)(by - 0x24) * 320;
					if (o + 320 <= s_bmap_size)
						src = s_bmap + o;
				}
				for (int i = 0; i < 320; i++) {
					const int x = 0x18 + i - s_cfg->x0;
					if (x >= 0 && x < w)
						d[x] = src ? src[i] : 0;
				}
			}
			for (int x = 0; x < w; x++)
				if (p1[x]) d[x] = col1[x];
		} else
			memcpy(d, col1, (size_t)w * 2);   // (targeth: tilemap 1 opaque)
		for (int x = 0; x < w; x++)
			if (p0[x]) d[x] = col0[x];
	}
	const uint16_t *spr = s_snap->spr;
	for (int i = 3; i < (0x1000 - 6) / 2; i += 4) {
		const int sy = (240 - (spr[i] & 0x00ff)) & 0x00ff;
		const int attr = (spr[i] & 0xfe00) >> 9;
		const int fx = (attr >> 5) & 1, fy = (attr >> 6) & 1;
		if (glass) {
			const uint32_t n = spr[i + 3];
			sprite16(((n & 3) << 14) | ((n & 0xfffc) >> 2), (uint16_t)((0x10 + ((spr[i + 2] & 0x1e00) >> 9)) << 4), fx, fy,
			         (spr[i + 2] & 0x01ff) - 0x0f, sy);
		} else
			sprite16(spr[i + 3] & 0x3fffu, (uint16_t)((0x20 + ((spr[i + 2] & 0x7c00) >> 10)) << 4), fx, fy,
			         (spr[i + 2] & 0x03ff) - 0x0f, sy);
	}
}

// ---- World Rally sprites (gaelco_wrally_sprites.cpp): drawn into a 1024x512 sprite bitmap, mixed in two passes ----
// (the rows miny-maxy of the bitmap only: a band of the screen)
static void wr_draw_sprites(int miny, int maxy)
{
	const int blm = s_cfg->map != M_WRALLY;
	const int minx = s_cfg->x0, maxx = s_cfg->x0 + s_cfg->w - 1;
	for (int y = miny; y <= maxy; y++)
		memset(s_sprbm + y * 1024 + minx, 0, (size_t)s_cfg->w * 2);
	const uint16_t *spr = s_snap->spr;
	for (int i = 6 / 2; i < (0x1000 - 6) / 2; i += 4) {
		const uint16_t *s = spr + i;
		int sx, sy, color, effect, attr, hp;
		uint32_t number;
		if (!blm) {
			sx = s[2] & 0x03ff;
			sy = (240 - (s[0] & 0x00ff)) & 0x00ff;
			number = s[3] & 0x3fff;
			color = (s[2] & 0x7c00) >> 10;
			effect = (color >> 4) & 1;
			attr = (s[0] & 0xfe00) >> 9;
			hp = number >= 0x3700;
		} else {
			if (s[0] & 0x8000)
				break;
			sx = s[3] & 0x03ff;
			sy = s[0] & 0x01ff;
			sy = 0xf0 - ((sy & 0xff) - (sy & 0x100));
			number = s[1] & 0x3fff;
			color = s[2] & 0x000f;
			effect = (s[3] >> 14) & 1;
			attr = (s[2] & 0xfe00) >> 9;
			hp = (~(color >> 3)) & 1;
		}
		{   // (none of its 16 rows, wrapping at 512, in miny-maxy: skipped)
			const int dy = (sy - miny) & 0x1ff;
			if (dy > maxy - miny && dy + 15 < 0x200)
				continue;
		}
		const int xflip = (attr >> 5) & 1, yflip = (attr >> 6) & 1;
		color &= 0x0f;
		uint8_t pens[16];
		for (int py = 0; py < 16; py++) {
			const int ypos = (sy + py) & 0x1ff;
			if (ypos < miny || ypos > maxy)
				continue;
			tile_row16(number, py, xflip, yflip, pens);
			uint16_t *row = s_sprbm + ypos * 1024;
			for (int px = 0; px < 16; px++) {
				const int xpos = (((sx + px) & 0x3ff) - 0x0f) & 0x3ff;
				if (xpos < minx || xpos > maxx)
					continue;
				const int pen = pens[px];
				uint16_t *p = row + xpos;
				if (!effect) {
					if (pen)
						*p = (uint16_t)(pen | (color << 4) | (hp << 8));
				} else {
					if (pen < 8)
						continue;
					if (*p)
						*p = (uint16_t)(*p | ((pen - 8) << 12) | 0x200);
					else
						*p = (uint16_t)(((pen - 8) << 12) | (hp << 8) | 0x200);
				}
			}
		}
	}
}

// a sprite bitmap pixel v (not 0) over d (mix_sprites)
static inline uint16_t wr_mix_px(uint16_t d, uint16_t v)
{
	const uint16_t pen = v & 0xff;
	if (!(v & 0x200))
		return (uint16_t)(pen + 0x200);
	if (pen)
		return (uint16_t)(pen + 0x200 + (((v >> 12) & 15) << 10));
	return (uint16_t)((d & 0x3ff) + (((v >> 12) & 15) << 10));
}

// One screen line of MAME's screen_update, its passes over the whole screen done a pixel at a time (each pass reads
// and writes only its own pixel, so the order per pixel is all that matters), the two tilemap lines made once.
// wrally: memset 0; tilemap 1 category 0 opaque; tilemap 0 category 0 pens 1-7, then 8-15; tilemap 1 category 1;
// tilemap 0 category 1 pens 1-7; sprites priority 0; tilemap 0 category 1 pens 8-15; sprites priority 1.
// blmbycar: tilemap 0 category 0 opaque; tilemap 1 category 0; sprites 0; tilemap 0 category 1 opaque; tilemap 1
// category 1; sprites 1. (MAME's mix_sprites stops before max_y / max_x)
// tm_line for wrally / blmbycar, one array: palette index (color << 4 | pen, under 0x200) | category << 14
static void tm_pline(int l, int y, uint16_t *out)
{
	const int map = s_cfg->map, cols = s_cfg->cols, w = s_cfg->w;
	const uint16_t *vr = s_snap->vregs;
	int sx, sy;
	const uint16_t *base;
	if (map == M_BLMBYCAR || map == M_WATRBALL) {
		sy = s_snap->scroll[l][0] + (l ? 1 : 0);
		sx = s_snap->scroll[l][1] + (l ? 5 : 0);
		base = s_snap->vram + (l ? 0 : 0x1000);
	} else {
		sy = l ? vr[2] : vr[0];
		sx = l ? vr[3] : vr[1] + 4;
		base = s_snap->vram + l * (cols == 32 ? 0x800 : 0x1000);
	}
	const int wmask = cols * 16 - 1;
	const int ty = (y + sy) & 511;
	const uint16_t *row = base + (ty >> 4) * cols * 2;
	const uint32_t cmask = map == M_WRALLY ? 0x3fff : 0xffff;   // (wrally: the code's bits 0-13; blmbycar: the word)
	int x = 0;
	uint8_t pens[16];
	while (x < w) {
		const int tx = (s_cfg->x0 + x + sx) & wmask;
		const uint16_t *t = row + (tx >> 4) * 2;
		const int data2 = t[1];
		tile_row16(t[0] & cmask, ty & 15, (data2 >> 6) & 1, (data2 >> 7) & 1, pens);
		const int px0 = tx & 15;
		int n = 16 - px0;
		if (n > w - x)
			n = w - x;
		const uint16_t cb = (uint16_t)((data2 & 0x1f) << 4 | ((data2 >> 5) & 1) << 14);
		const uint8_t *p = pens + px0;
		uint16_t *o = out + x;
		for (int i = 0; i < n; i++)
			o[i] = (uint16_t)(cb | p[i]);
		x += n;
	}
}

static void wr_line(int y)
{
	const int w = s_cfg->w;
	uint16_t t0[512], t1[512];
	tm_pline(0, y + s_cfg->y0, t0);
	tm_pline(1, y + s_cfg->y0, t1);
	uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
	const uint16_t *sp = s_sprbm + (y + s_cfg->y0) * 1024 + s_cfg->x0;
	const int xm = y < s_cfg->h - 1 ? w - 1 : 0;   // (the sprites mixed in x < xm)
	if (s_cfg->map == M_WRALLY)
		for (int x = 0; x < w; x++) {
			const uint16_t v0 = t0[x], v1 = t1[x];
			const int a = v0 & 15, c = v0 >> 14, c1 = v1 >> 14;
			const uint16_t col0 = v0 & 0x3fff, col1 = v1 & 0x3fff;
			uint16_t v = c1 == 0 ? col1 : 0;
			if (c == 0 && a)
				v = col0;
			if (c1 == 1 && (v1 & 15))
				v = col1;
			if (c == 1 && a && a < 8)
				v = col0;
			const uint16_t s = x < xm ? sp[x] : 0;
			if (s && !(s & 0x100))
				v = wr_mix_px(v, s);
			if (c == 1 && a >= 8)
				v = col0;
			if (s & 0x100)
				v = wr_mix_px(v, s);
			d[x] = v;
		}
	else
		for (int x = 0; x < w; x++) {
			const uint16_t v0 = t0[x], v1 = t1[x];
			const int c = v0 >> 14, c1 = v1 >> 14;
			const uint16_t col0 = v0 & 0x3fff, col1 = v1 & 0x3fff;
			uint16_t v = c == 0 ? col0 : 0;
			if (c1 == 0 && (v1 & 15))
				v = col1;
			const uint16_t s = x < xm ? sp[x] : 0;
			if (s && !(s & 0x100))
				v = wr_mix_px(v, s);
			if (c == 1)
				v = col0;
			if (c1 == 1 && (v1 & 15))
				v = col1;
			if (s & 0x100)
				v = wr_mix_px(v, s);
			d[x] = v;
		}
}

// the screen in 8 bands of lines (the sprite bitmap's rows of the band, then its lines), drawn by the render thread
// and the threads waiting for it (render_help), as mcatadv.c
#define WR_BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void wr_band(int band)
{
	const int ya = s_cfg->h * band / WR_BANDS, yb = s_cfg->h * (band + 1) / WR_BANDS;
	wr_draw_sprites(s_cfg->y0 + ya, s_cfg->y0 + yb - 1);
	for (int y = ya; y < yb; y++)
		wr_line(y);
}

static void render_wrally(void)
{
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, WR_BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= WR_BANDS)
			break;
		wr_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int gds_render_help(int helper)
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
			if (bnd >= WR_BANDS)
				break;
			wr_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

static void gds_render(void)
{
	update_palette();
	switch (s_cfg->map) {
	case M_THOOP2: render_thoop2(); break;
	case M_GLASS:
	case M_TARGETH: render_glass_targeth(); break;
	default: render_wrally(); break;
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, s_vram, sizeof(s_snap->vram));
	memcpy(s_snap->pal, s_pal, (size_t)s_cfg->npal * 2);
	memcpy(s_snap->spr, s_spr, sizeof(s_snap->spr));
	memcpy(s_snap->vregs, s_vregs, sizeof(s_vregs));
	memcpy(s_snap->scroll, s_scroll, sizeof(s_scroll));
	s_snap->bl_pic = b.bl_pic;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void gds_reset(void)
{
	memset(s_wram, 0, 0x10000);
	memset(s_vram, 0, 0x4000);
	memset(s_pal, 0, 0x4000);
	memset(s_spr, 0, 0x2000);
	memset(s_xram, 0, 0x2000);
	memset(s_vregs, 0, sizeof(s_vregs));
	memset(s_scroll, 0, sizeof(s_scroll));
	memset(&b, 0, sizeof(b));
	s_pal_valid = 0;
	gaelcrpt_reset(&s_crypt);
	oki_reset(&s_oki);
	if (s_cfg->mcu)
		mcs51_reset(&s_mcu);
	m68k_bus_irq_reset();
	m68k_bus_set_line(6, 0);
	m68k_pulse_reset();
}

static void gds_exit(void);

static int gds_init(const rbx_game *g)
{
	char mach[64];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *init = strchr(mach, ':');
	if (init)
		*init++ = 0;
	s_cfg = NULL;
	for (int i = 0; i < NCFG; i++)
		if (!strcmp(mach, s_cfgs[i].machine))
			s_cfg = &s_cfgs[i];
	if (!s_cfg) {
		rbx_fail("%s: machine %s not supported", g->set, g->machine);
		return -1;
	}
	const int blm = s_cfg->map == M_BLMBYCAR || s_cfg->map == M_WATRBALL;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region(blm ? "sprites" : "gfx", &s_gfx_size);
	s_okirom = rbx_region("oki", &s_oki_size);
	s_bmap = NULL;
	s_bmap_size = 0;
	if (s_cfg->map == M_GLASS)
		s_bmap = rbx_region("bmap", &s_bmap_size);
	if (!s_rom || !s_gfx || !s_okirom || (s_cfg->map == M_GLASS && !s_bmap)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (init && !strcmp(init, "blmbycar"))   // init_blmbycar: bits 1 and 2 of every byte swapped
		for (uint32_t i = 0; i < s_rom_size; i++) {
			const uint8_t x = s_rom[i];
			s_rom[i] = (uint8_t)((x & ~0x06) | ((x & 0x02) << 1) | ((x & 0x04) >> 1));
		}
	gfx_setup();
	s_wram = (uint16_t *)calloc(1, 0x10000);
	s_vram = (uint16_t *)calloc(1, 0x4000);
	s_pal = (uint16_t *)calloc(1, 0x4000);
	s_spr = (uint16_t *)calloc(1, 0x2000);
	s_xram = (uint16_t *)calloc(1, 0x2000);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_wram || !s_vram || !s_pal || !s_spr || !s_xram || !s_snap ||
	    rbx_video_setup(s_cfg->w, s_cfg->h, s_cfg->npal + 1)) {
		rbx_fail("%s: out of memory", g->set);
		gds_exit();
		return -1;
	}
	rbx_video.palette[s_cfg->npal] = 0;   // (glass: the black pen)
	if (s_cfg->map == M_THOOP2) {
		s_pri = (uint8_t *)calloc(1, (size_t)rbx_video.pitch * s_cfg->h);
		build_draw_table();
	}
	if (s_cfg->map == M_WRALLY || blm)
		s_sprbm = (uint16_t *)calloc(1024 * 512, 2);
	if ((s_cfg->map == M_THOOP2 && !s_pri) || ((s_cfg->map == M_WRALLY || blm) && !s_sprbm)) {
		rbx_fail("%s: out of memory", g->set);
		gds_exit();
		return -1;
	}
	// shared RAM
	const int big_wram = s_cfg->map == M_THOOP2 || s_cfg->map == M_TARGETH;
	s_share = big_wram ? s_wram + 0x4000 : s_wram;
	s_share_mask = big_wram ? 0x7fff : 0x3fff;
	// sound: 1 MHz, pin 7 high, route 1.0
	oki_init(&s_oki, 1000000, 1, s_okirom, s_oki_size, 256);
	s_oki.read = oki_bank_read;
	s_oki.user = NULL;
	s_mix_cap = (int)(s_oki.rate / 40 + 64);
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(s_oki.rate)) {
		rbx_fail("%s: out of memory", g->set);
		gds_exit();
		return -1;
	}
	// MCU
	if (s_cfg->mcu) {
		uint32_t ssize;
		s_sram = rbx_region("gaelco_ds5002fp:sram", &ssize);
		if (!s_sram || ssize < 0x8000) {
			rbx_fail("%s: ROM regions missing", g->set);
			gds_exit();
			return -1;
		}
		mcs51_init(&s_mcu, s_sram, 0x8000);
		s_mcu.xdata_r = mcu_xr;
		s_mcu.xdata_w = mcu_xw;
		s_mcu.uart_tx = mcu_tx;
		s_mcu.movx_ri_8bit = 1;
		// the battery-backed scratchpad (ds5002fp nvram_default: the "internal" region's first 0x80 bytes)
		uint32_t isize;
		const uint8_t *iram = rbx_region("gaelco_ds5002fp:mcu:internal", &isize);
		if (iram && isize >= 0x80)
			memcpy(s_mcu.st.iram, iram, 0x80);
	}
	if (s_cfg->map == M_WRALLY)
		gaelcrpt_init(&s_crypt, 0x1f, 0x522a);
	else
		memset(&s_crypt, 0, sizeof(s_crypt));
	static const char *const names[6][8] = {
		{ "DSW1", "DSW2", "P1", "P2", "SYSTEM", NULL, NULL, NULL },
		{ "DSW1", "DSW2", "P1", "P2", NULL, NULL, NULL, NULL },
		{ "DSW1", "DSW2", "SYSTEM", "SERVICE", "GUNX1", "GUNY1", "GUNX2", "GUNY2" },
		{ "DSW", "P1_P2", "WHEEL", "SYSTEM", NULL, NULL, "ANALOG0", "ANALOG1" },
		{ "DSW", "P1_P2", "OPT_WHEEL", "POT_WHEEL", "UNK", NULL, NULL, NULL },
		{ "DSW", "P1_P2", NULL, NULL, NULL, NULL, NULL, NULL },
	};
	for (int i = 0; i < 8; i++)
		s_port[i] = names[s_cfg->map][i] ? rbx_port_find(names[s_cfg->map][i]) : -1;
	// main CPU
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0, 0xfffff, s_rom, s_rom_size, 1, 0);
	switch (s_cfg->map) {
	case M_THOOP2:
		m68k_bus_map(0x100000, 0x101fff, s_vram, 0x2000, 1, 1);
		m68k_bus_map(0x200000, 0x2007ff, s_pal, 0x800, 1, 1);
		m68k_bus_map(0x440000, 0x440fff, s_spr, 0x1000, 1, 1);
		m68k_bus_map(0xfe0000, 0xfeffff, s_wram, 0x10000, 1, 1);
		break;
	case M_GLASS:
		m68k_bus_map(0x100000, 0x101fff, s_vram, 0x2000, 1, 1);
		m68k_bus_map(0x102000, 0x102fff, s_xram, 0x1000, 1, 1);
		m68k_bus_map(0x200000, 0x2007ff, s_pal, 0x800, 1, 1);
		m68k_bus_map(0x440000, 0x440fff, s_spr, 0x1000, 1, 1);
		m68k_bus_map(0xfec000, 0xfeffff, s_wram, 0x4000, 1, 1);
		break;
	case M_TARGETH:
		m68k_bus_map(0x100000, 0x103fff, s_vram, 0x4000, 1, 1);
		m68k_bus_map(0x200000, 0x2007ff, s_pal, 0x800, 1, 1);
		m68k_bus_map(0x440000, 0x440fff, s_spr, 0x1000, 1, 1);
		m68k_bus_map(0xfe0000, 0xfeffff, s_wram, 0x10000, 1, 1);
		break;
	case M_WRALLY:
		m68k_bus_map(0x100000, 0x103fff, s_vram, 0x4000, 1, 0);   // (writes: vram_w, encrypted)
		m68k_bus_map(0x200000, 0x203fff, s_pal, 0x4000, 1, 1);
		m68k_bus_map(0x440000, 0x440fff, s_spr, 0x1000, 1, 1);
		m68k_bus_map(0xfec000, 0xfeffff, s_wram, 0x4000, 1, 1);
		break;
	default:   // blmbycar / watrball: layer 1 then layer 0, the palette mirrored
		m68k_bus_map(0x104000, 0x107fff, s_vram, 0x4000, 1, 1);
		m68k_bus_map(0x200000, 0x207fff, s_pal, 0x4000, 1, 1);
		m68k_bus_map(0x440000, 0x441fff, s_xram, 0x2000, 1, 1);
		m68k_bus_map(0xfec000, 0xfeffff, s_wram, 0x4000, 1, 1);
		break;
	}
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	gds_reset();
	return 0;
}

static void gds_exit(void)
{
	free(s_snap);
	s_snap = NULL;
	free(s_wram);
	s_wram = NULL;
	free(s_vram);
	s_vram = NULL;
	free(s_pal);
	s_pal = NULL;
	free(s_spr);
	s_spr = NULL;
	free(s_xram);
	s_xram = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_sprbm);
	s_sprbm = NULL;
	free(s_mix);
	s_mix = NULL;
}

static void gds_frame(void)
{
	const uint32_t fmhz = s_cfg->frame_mhz;
	const int lines = s_cfg->lines, map = s_cfg->map;
	rbx_audio.frame_mhz = fmhz;
	int n = 0;
	for (int line = 0; line < lines; line++) {
		if (line == s_cfg->vbl_line) {
			vblank_capture();
			switch (map) {
			case M_GLASS: m68k_bus_set_line(6, 1); break;   // (screen_vblank: asserted, cleared by clr_int_w)
			case M_TARGETH: m68k_bus_hold_irq(2); break;
			case M_BLMBYCAR:
			case M_WATRBALL: m68k_bus_hold_irq(1); break;
			default: m68k_bus_hold_irq(6); break;
			}
		}
		if (map == M_TARGETH) {   // gun interrupts at lines 128 (IRQ 4, player 1) and 160 (IRQ 6, player 2)
			if (line == 128) m68k_bus_hold_irq(4);
			else if (line == 160) m68k_bus_hold_irq(6);
		}
		const int cyc = rbx_line_cycles(&b.cpu_frac, 12000000, fmhz, lines);
		if (s_cfg->mcu) {   // (perfect quantum in MAME: here two slices a line)
			const int mc = rbx_line_cycles(&b.mcu_frac, 12000000 / 12, fmhz, lines);
			const int h = cyc / 2;
			b.cpu_debt += h;
			if (b.cpu_debt > 0)
				b.cpu_debt -= m68k_execute(b.cpu_debt);
			b.mcu_debt += mc / 2;
			if (b.mcu_debt > 0)
				b.mcu_debt -= mcs51_execute(&s_mcu, b.mcu_debt);
			b.cpu_debt += cyc - h;
			if (b.cpu_debt > 0)
				b.cpu_debt -= m68k_execute(b.cpu_debt);
			b.mcu_debt += mc - mc / 2;
			if (b.mcu_debt > 0)
				b.mcu_debt -= mcs51_execute(&s_mcu, b.mcu_debt);
		} else {
			b.cpu_debt += cyc;
			if (b.cpu_debt > 0)
				b.cpu_debt -= m68k_execute(b.cpu_debt);
		}
		int k = rbx_line_cycles(&b.oki_frac, s_oki.rate, fmhz, lines);
		for (; k > 0 && n < s_mix_cap; k--)
			s_mix[n++] = oki_sample(&s_oki);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	b.frame++;
}

static int gds_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "wram", s_wram, 0x10000);
	rc |= rbx_state_io(ctx, "vram", s_vram, 0x4000);
	rc |= rbx_state_io(ctx, "pal", s_pal, 0x4000);
	rc |= rbx_state_io(ctx, "spr", s_spr, 0x2000);
	rc |= rbx_state_io(ctx, "xram", s_xram, 0x2000);
	rc |= rbx_state_io(ctx, "vregs", s_vregs, sizeof(s_vregs));
	rc |= rbx_state_io(ctx, "scroll", s_scroll, sizeof(s_scroll));
	rc |= rbx_state_io(ctx, "gds", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "crypt", &s_crypt, sizeof(s_crypt));
	rc |= rbx_state_io(ctx, "oki", &s_oki.v, sizeof(s_oki.v));
	rc |= rbx_state_io(ctx, "okicmd", &s_oki.command, sizeof(s_oki.command));
	if (s_cfg->mcu) {
		rc |= rbx_state_io(ctx, "mcu", &s_mcu.st, sizeof(s_mcu.st));
		rc |= rbx_state_io(ctx, "mcuart", &s_mcu.uart, sizeof(s_mcu.uart));
		rc |= rbx_state_io(ctx, "sram", s_sram, 0x8000);
	}
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_pal_valid = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gds_save(void *ctx) { return gds_state(ctx, 0); }
static int gds_load(void *ctx) { return gds_state(ctx, 1); }
static int gds_supported(const char *machine)
{
	char mach[64];
	snprintf(mach, sizeof(mach), "%s", machine);
	char *c = strchr(mach, ':');
	if (c)
		*c = 0;
	for (int i = 0; i < NCFG; i++)
		if (!strcmp(mach, s_cfgs[i].machine))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_gaelcods = { "Gaelco DS5002FP", gds_init, gds_exit, gds_reset, gds_frame, gds_save, gds_load,
                                      gds_supported, gds_render, gds_render_help };
