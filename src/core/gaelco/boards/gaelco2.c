/*  Gaelco CG-1V / GAE1 boards. Ported from MAME src/mame/gaelco/gaelco2.cpp, gaelco2.h, gaelco2_m.cpp,
    gaelco2_v.cpp (BSD-3-Clause, copyright-holders: Manuel Abadia, David Haywood) and gaelco_ds5002fp.cpp
    (BSD-3-Clause, copyright-holders: Vas Crabb).
    68000 (IRQ 6 held at vblank; Bang!: IRQ 2 at vblank and IRQ 4 every 64 lines after a gun read), the CG-1V / GAE1:
    two 1024x512 tilemaps of 16x16 5 bpp tiles with line scroll, 512 multi-tile sprites in two banks with
    shadow / highlight pens (16 palettes of 4096 colours), its 7 channel PCM sound (machine/gaelcosnd.c); the DS5002FP
    protection MCU (an 8051 running from its battery-backed SRAM dump, with the 68000's shared RAM at 0x8000 of its
    data space), 93C66 EEPROM, Snow Board's protection, Bang!'s light guns, World Rally 2's steering ADCs.
    Two-monitor boards (Touch and Go, World Rally 2) are drawn as one picture two screens wide.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../machine/eepromser.h"
#include "../machine/gaelcosnd.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 512                // set_size(64*16, 32*16)
#define VIS_Y0 16                // set_visarea(.., 16, 255)
#define VIS_H 240
#define VBL_LINE 256
#define FRAME_MHZ 59100          // set_refresh_hz(59.1)
#define SND_CLOCK 1000000        // every board's GAE1 / CG-1V runs at 1 MHz (rate clock / 128)

enum { MAP_MANIAC, MAP_TOUCHGO, MAP_SNOW, MAP_BANG, MAP_WRALLY, MAP_PLAY, MAP_SALT };
enum { SPLIT_NONE, SPLIT_ALIGHUNT, SPLIT_TOUCHGO, SPLIT_SNOWBOARA, SPLIT_WRALLY2 };

typedef struct {
	const char *machine;        // the machine configuration (without the init)
	uint32_t cpu_clock, mcu_clock;   // mcu_clock: the DS5002FP's (0: none)
	int map, vis_w, dual, swap_lr;
	uint32_t banks[4];
	uint32_t rom_end;           // the program ROM's mapped end
} g2_cfg;

static const g2_cfg s_cfgs[] = {
	{ "maniacsq", 12000000, 0, MAP_MANIAC, 320, 0, 0, { 0, 0x80000, 0, 0 }, 0x3ffff },
	{ "maniacsq_d5002fp", 12000000, 12000000, MAP_MANIAC, 320, 0, 0, { 0, 0x80000, 0, 0 }, 0x3ffff },
	{ "alighunt", 12000000, 0, MAP_MANIAC, 320, 0, 0, { 0, 0x400000, 0x800000, 0xc00000 }, 0xfffff },
	{ "alighunt_d5002fp", 12000000, 12000000, MAP_MANIAC, 320, 0, 0, { 0, 0x400000, 0x800000, 0xc00000 }, 0xfffff },
	{ "touchgo", 16000000, 0, MAP_TOUCHGO, 480, 1, 1, { 0, 0x400000, 0, 0 }, 0xfffff },
	{ "touchgo_d5002fp", 16000000, 16000000, MAP_TOUCHGO, 480, 1, 1, { 0, 0x400000, 0, 0 }, 0xfffff },
	{ "snowboar", 15000000, 0, MAP_SNOW, 384, 0, 0, { 0, 0x400000, 0, 0 }, 0xfffff },
	{ "maniacsqs", 12000000, 0, MAP_SNOW, 320, 0, 0, { 0, 0x80000, 0, 0 }, 0xfffff },
	{ "bang", 15000000, 0, MAP_BANG, 320, 0, 0, { 0, 0x200000, 0x400000, 0x600000 }, 0xfffff },
	{ "wrally2", 13000000, 13000000, MAP_WRALLY, 384, 1, 1, { 0, 0x200000, 0, 0 }, 0xfffff },
	{ "play2000", 11059200, 16000000, MAP_PLAY, 384, 0, 0, { 0, 0, 0, 0 }, 0x3ffff },
	{ "saltcrdi", 12000000, 0, MAP_SALT, 384, 0, 0, { 0, 0x80000, 0, 0 }, 0x3ffff },
};
#define NCFG (int)(sizeof(s_cfgs) / sizeof(s_cfgs[0]))

static const g2_cfg *s_cfg;
static int s_global_spritexoff;
static uint8_t *s_rom, *s_gfx, *s_sram;
static uint32_t s_rom_size, s_gfx_size, s_frac, s_ntiles;
static uint16_t *s_vram;      // 0x200000-0x20ffff (MAME's live "spriteram")
static uint16_t *s_sprbuf;    // its vblank copy (buffered_spriteram16)
static uint16_t *s_ram21;     // 0x210000-0x21ffff: palette, extra RAM, video registers
static uint16_t *s_wram;      // 0xfe0000-0xfeffff (0xfe8000-: the MCU's shared RAM)
static uint16_t *s_prot;      // Snow Board 0x310000-0x31ffff
static uint32_t s_pal_off;    // the palette's word offset in s_ram21
#define VREG(i) s_ram21[(0x8004 >> 1) + (i)]
static gaelcosnd_t s_snd;
static mcs51_t s_mcu;
static eepser_t s_eep;
static int s_has_mcu, s_has_eep;
static int s_port[8];         // IN0..IN3 / P1, P2, COIN, DSW
static int32_t *s_mixl, *s_mixr;
static int s_mix_cap;
static uint64_t s_spread[256];   // a ROM byte's 8 bits as 8 bytes (bit 7 first)
static uint32_t s_pal_cache[4096];
static uint8_t s_pal_valid;

static struct {
	uint64_t cpu_frac, mcu_frac, snd_frac;
	int64_t cycles;           // main CPU clocks since reset (the EEPROM's time)
	int32_t mcu_debt;
	uint32_t snd_rem;
	uint32_t prot_latch;
	uint8_t latch;            // LS259 outputs
	uint8_t adc[2];
	uint8_t clr_gun_int;
	int16_t gun[2][2];
	int16_t wheel[2];
	uint32_t frame;
	int state_end;
} b;

static struct {
	uint16_t vram[0x8000], spr[0x8000], pal[0x1000], vregs[2];
} *s_snap;

// ---- MCU (gaelco_ds5002fp: SRAM program, data space: the SRAM at its byte-wide range, the shared RAM at 0x8000) ----
// MCON 0x19 / RPCTL 0x00 (the sets' NVRAM defaults): partition 0x1000, range 0x7fff
static uint8_t mcu_xr(void *user, uint16_t a)
{
	(void)user;
	if (a >= 0x1000 && a <= 0x7fff) return s_sram[a];
	if (a >= 0x8000) return ((const uint8_t *)(s_wram + 0x4000))[(a - 0x8000) ^ 1];
	return 0;
}
static void mcu_xw(void *user, uint16_t a, uint8_t v)
{
	(void)user;
	if (a >= 0x1000 && a <= 0x7fff) s_sram[a] = v;
	else if (a >= 0x8000) ((uint8_t *)(s_wram + 0x4000))[(a - 0x8000) ^ 1] = v;
}

// the serial port's bytes (nothing is connected: MAME's DS5002FP sends them, its TI timing kept)
static void mcu_tx(void *user, int data)
{
	(void)user;
	(void)data;
}

// ---- LS259 main latch ----
static void latch_w(int bit, int state)
{
	const uint8_t old = b.latch;
	b.latch = (uint8_t)((b.latch & ~(1 << bit)) | ((state & 1) << bit));
	if (old == b.latch)
		return;
	if (s_has_eep) {   // q4 DI, q5 CLK, q6 CS
		const int64_t now = b.cycles;
		if (bit == 4) eepser_di_write(&s_eep, state & 1);
		else if (bit == 5) eepser_clk_write(&s_eep, state & 1, now);
		else if (bit == 6) eepser_cs_write(&s_eep, state & 1, now);
	} else if (s_cfg->map == MAP_WRALLY) {
		if (bit == 5 && !(state & 1)) {   // ADC clock: the next bit
			b.adc[0] <<= 1;
			b.adc[1] <<= 1;
		} else if (bit == 6 && !(state & 1)) {   // ADC chip select: sample the wheels (PORT_REVERSE)
			b.adc[0] = (uint8_t)(255 - b.wheel[0]);
			b.adc[1] = (uint8_t)(255 - b.wheel[1]);
		}
	}
}

static uint16_t port(int i) { return (uint16_t)rbx_port_read(s_port[i]); }

// ---- main bus ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x202890 && a < 0x202900) return gaelcosnd_r(&s_snd, (int)((a - 0x202890) >> 1));
	switch (s_cfg->map) {
	case MAP_MANIAC:
		if (a == 0x300000) return port(0);
		if (a == 0x300002) return port(1);
		if (a == 0x320000) return port(2);
		break;
	case MAP_TOUCHGO:
		if (a >= 0x300000 && a < 0x300008) return port((int)((a >> 1) & 3));
		break;
	case MAP_WRALLY:
		if (a >= 0x300000 && a < 0x300008) {
			const int i = (int)((a >> 1) & 3);
			if (i == 0 || i == 2)
				rbx_port_custom(s_port[i], 0x40, (b.adc[i >> 1] & 0x80) ? 0x40 : 0);
			return port(i);
		}
		break;
	case MAP_SNOW:
	case MAP_BANG:
		if (a == 0x300000) return port(0);
		if (a == 0x300010) return port(1);
		if (a == 0x300020) {
			rbx_port_custom(s_port[2], 0xc0, eepser_do_read(&s_eep) ? 0x40 : 0);
			return port(2);
		}
		if (s_cfg->map == MAP_SNOW && a >= 0x310000 && a < 0x320000) {   // snowboar_protection_r
			const uint32_t x = b.prot_latch;
			// mangle (gaelco2_m.cpp)
			uint16_t lo = (uint16_t)(((x & 0x00000010) << 1) | ((x & 0x00000800) << 3) | ((x & 0x40000000) >> 27) |
			              ((x & 0x00000005) << 6) | ((x & 0x00000008) << 8) |
			              (((x & 0x00800040) << 9) | ((x & 0x00800040) >> 23)) | ((x & 0x04000000) >> 16) |
			              ((x & 0x00008000) >> 14) | ((x & 0x00002000) >> 11) | ((x & 0x00020000) >> 10) |
			              ((x & 0x00100000) >> 8) | ((x & 0x00044000) >> 5) | ((x & 0x00000020) >> 1));
			uint16_t hi = (uint16_t)(((x & 0x00001400) >> 0) | ((x & 0x10000000) >> 26) | ((x & 0x02000000) >> 24) |
			              ((x & 0x08000000) >> 21) | ((x & 0x00000002) << 12) | ((x & 0x01000000) >> 19) |
			              ((x & 0x20000000) >> 18) | ((x & 0x80000000) >> 16) | ((x & 0x00200000) >> 13) |
			              ((x & 0x00010000) >> 12) | ((x & 0x00080000) >> 10) | ((x & 0x00000200) >> 9) |
			              ((x & 0x00400000) >> 8) | ((x & 0x00000080) >> 4) | ((x & 0x00000100) >> 1));
			const uint16_t v = (uint16_t)(((lo ^ 0x0010) - (hi ^ 0x0024)) ^ 0x5496);
			const uint16_t o = (uint16_t)(((v & 0xc840) << 0) | ((v & 0x0080) << 2) | ((v & 0x0004) << 3) |
			                   ((v & 0x0008) << 5) | ((v & 0x0010) << 8) | ((v & 0x0002) << 9) | ((v & 0x0001) << 13) |
			                   ((v & 0x0200) >> 9) | ((v & 0x1400) >> 8) | ((v & 0x0100) >> 7) | ((v & 0x2000) >> 6) |
			                   ((v & 0x0020) >> 2));
			return (uint16_t)((o >> 8) | (o << 8));
		}
		if (s_cfg->map == MAP_BANG && a >= 0x310000 && a < 0x310008) {
			const int i = (int)((a >> 1) & 3);   // 0 / 1: guns' x, 2 / 3: y
			const int p = i & 1;
			if (i < 2) return (uint16_t)(b.gun[p][0] * 320 / 0x100 + 1);
			return (uint16_t)(b.gun[p][1] * 240 / 0x100 - 4);
		}
		break;
	case MAP_PLAY:
		if (a == 0x100000) return port(0);
		if (a == 0x110000) return port(1);
		break;
	case MAP_SALT:
		if (a == 0x300000) return port(0);
		if (a == 0x310000) return port(3);
		if (a == 0x320000) return port(2);
		break;
	}
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x202890 && a < 0x202900) {
		gaelcosnd_w(&s_snd, (int)((a - 0x202890) >> 1), v, mask);
		return;
	}
	switch (s_cfg->map) {
	case MAP_TOUCHGO:
		if ((a & ~0x3fu) == 0x500000) latch_w((int)((a >> 3) & 7), v & 1);
		break;
	case MAP_WRALLY:
		if ((a & ~0x3fu) == 0x400000) latch_w((int)((a >> 3) & 7), v & 1);
		break;
	case MAP_SNOW:
	case MAP_BANG:
		if (a >= 0x300000 && a < 0x300010) {
			if (mask & 0x00ff) latch_w((int)((a >> 1) & 7), v & 1);
		} else if (s_cfg->map == MAP_SNOW && a >= 0x310000 && a < 0x320000) {
			uint16_t *p = &s_prot[(a - 0x310000) >> 1];
			*p = (uint16_t)((*p & ~mask) | (v & mask));
			b.prot_latch = (b.prot_latch << 16) | v;
		} else if (s_cfg->map == MAP_BANG && a == 0x310000)
			b.clr_gun_int = 1;
		break;
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static inline int clamp8(int c) { return c < 0 ? 0 : c > 255 ? 255 : c; }

static void update_palette(void)
{
	static const int8_t adj[16] = { 0, -8, -16, -24, -32, -40, -48, -56, 64, 56, 48, 40, 32, 24, 16, 8 };
	const int n = s_cfg->map == MAP_PLAY ? 0x800 : 0x1000;
	for (int i = 0; i < n; i++) {
		const uint16_t c = s_snap->pal[i];
		if (s_pal_valid && s_pal_cache[i] == c)
			continue;
		s_pal_cache[i] = c;
		const int r5 = (c >> 10) & 31, g5 = (c >> 5) & 31, b5 = c & 31;
		const int r = (r5 << 3) | (r5 >> 2), g = (g5 << 3) | (g5 >> 2), bl = (b5 << 3) | (b5 >> 2);
		for (int k = 0; k < 16; k++)
			rbx_video.palette[4096 * k + i] =
			    (uint32_t)(clamp8(r + adj[k]) << 16 | clamp8(g + adj[k]) << 8 | clamp8(bl + adj[k]));
	}
	s_pal_valid = 1;
}

// the 16 pens of row py of tile code (the five planes RGN_FRAC(4,5) .. 0 as bits 4 .. 0)
static inline void tile_row(uint32_t code, int py, uint8_t *out)
{
	const uint8_t *p = s_gfx + (size_t)code * 32 + py;
	uint64_t lo = 0, hi = 0;
	for (int k = 0; k < 5; k++) {
		const uint8_t *q = p + (size_t)k * s_frac;
		lo |= s_spread[q[0]] << k;
		hi |= s_spread[q[16]] << k;
	}
	memcpy(out, &lo, 8);
	memcpy(out + 8, &hi, 8);
}

static int rowscroll_yscroll(const uint16_t *vram, int first)
{
	static const uint8_t off[32] = { 0x02, 0x0e, 0x0a, 0x1b, 0x15, 0x13, 0x04, 0x19, 0x0c, 0x1f, 0x08, 0x1d, 0x11, 0x06,
	                                 0x17, 0x10, 0x01, 0x0d, 0x16, 0x09, 0x1a, 0x05, 0x1e, 0x00, 0x12, 0x0b, 0x14, 0x03,
	                                 0x1c, 0x18, 0x07, 0x0f };
	const int base = first ? 0x1000 : 0x1200;
	int use = 0;
	for (int i = 31; i >= 0; i--)
		if ((vram[base + 0x40 + off[i] * 3 + 1] >> 12) & 1)
			use = 31 - i;
	return use;
}

// tilemap l (pen 0 transparent) into the bitmap columns [x0, x0 + w)
static void draw_tilemap(int l, uint16_t *bm, int pitch, int w)
{
	const uint16_t *vram = s_snap->vram;
	const uint16_t vreg = s_snap->vregs[l];
	const uint16_t *tiles = vram + ((vreg >> 9) & 7) * 0x1000;
	const int xoff = l ? 0x10 : 0x14;
	int sy = vram[l ? 0x2804 / 2 : 0x2800 / 2] + 1;
	if (s_cfg->dual && (vreg & 0x8000))
		sy += rowscroll_yscroll(vram, !l);
	const int sx_all = vram[l ? 0x2806 / 2 : 0x2802 / 2] + xoff;
	const uint16_t *rs = vram + (l ? 0x1200 : 0x1000);
	const int dual = s_cfg->dual;
	uint8_t pens[16];
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + VIS_Y0 + sy) & 0x1ff;
		const int sx = ((vreg & 0x8000) ? rs[ty] + xoff : sx_all) & 0x3ff;
		const uint16_t *row = tiles + (ty >> 4) * 128;
		uint16_t *d = bm + y * pitch;
		int x = 0;
		while (x < w) {
			const int tx = (x + sx) & 0x3ff;
			const uint16_t *t = row + (tx >> 4) * 2;
			const uint16_t data = t[0];
			const uint32_t code = rbx_wrap(((uint32_t)(data & 7) << 16) | t[1], s_ntiles);
			const int color = dual ? l * 0x40 + ((data >> 9) & 0x3f) : (data >> 9) & 0x7f;
			const int fx = (data >> 7) & 1, fy = (data >> 6) & 1;
			const int px0 = tx & 15;
			int n = 16 - px0;
			if (n > w - x) n = w - x;
			tile_row(code, fy ? 15 - (ty & 15) : (ty & 15), pens);
			const uint16_t cb = (uint16_t)(color << 5);
			for (int i = 0; i < n; i++) {
				const int px = px0 + i;
				const uint8_t pen = pens[fx ? 15 - px : px];
				if (pen)
					d[x + i] = (uint16_t)(cb | pen);
			}
			x += n;
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch, int w, int mask)
{
	const uint16_t *spr = s_snap->spr;
	const uint32_t start = (s_snap->vregs[1] & 0x10) * 0x100;
	const int adj = (w - 320) - 190 - ((s_snap->vregs[0] >> 4) & 1) + s_global_spritexoff;
	const int dual = s_cfg->dual;
	uint8_t pens[16];
	for (uint32_t j = start; j < start + 0x1000; j += 8) {
		const uint16_t data = spr[j / 2], data2 = spr[j / 2 + 1], data3 = spr[j / 2 + 2], data4 = spr[j / 2 + 3];
		if (dual && (data & 0x8000) != mask)
			continue;
		if (!((data2 >> 9) & 1))
			continue;
		const int sx = data3 & 0x3ff, sy = data2 & 0x1ff;
		const int xflip = (data2 >> 11) & 1, yflip = (data2 >> 10) & 1;
		const int xsize = ((data3 >> 12) & 0x0f) + 1, ysize = ((data2 >> 12) & 0x0f) + 1;
		for (int y = 0; y < ysize; y++) {
			const int ey = yflip ? ysize - 1 - y : y;
			for (int x = 0; x < xsize; x++) {
				const uint16_t data5 = spr[((data4 / 2) + (y * xsize + x)) & 0x7fff];
				const uint32_t number = rbx_wrap(((uint32_t)(data & 0x1ff) << 10) + (data5 & 0x0fff), s_ntiles);
				const uint32_t color = ((data >> 9) & 0x7f) + ((data5 >> 12) & 0x0f);
				const int effect = dual ? (color & 0x3f) == 0x3f : color == 0x7f;
				const int ex = xflip ? xsize - 1 - x : x;
				if (!effect) {   // pen 0 transparent, drawn without wrapping
					const int x0 = ((sx + ex * 16) & 0x3ff) + adj, y0 = ((sy + ey * 16) & 0x1ff) - VIS_Y0;
					if (x0 >= w || x0 + 16 <= 0 || y0 >= VIS_H || y0 + 16 <= 0)
						continue;
					const uint16_t cb = (uint16_t)(color << 5);
					for (int py = 0; py < 16; py++) {
						const int yy = y0 + py;
						if (yy < 0 || yy >= VIS_H)
							continue;
						tile_row(number, yflip ? 15 - py : py, pens);
						uint16_t *d = bm + yy * pitch;
						for (int px = 0; px < 16; px++) {
							const int xx = x0 + px;
							if (xx < 0 || xx >= w)
								continue;
							const uint8_t pen = pens[xflip ? 15 - px : px];
							if (pen)
								d[xx] = (uint16_t)(cb + pen);
						}
					}
				} else {   // shadows / highlights: the pen picks the adjusted palette of the pixel below
					for (int py = 0; py < 16; py++) {
						const int yy = ((sy + ey * 16 + py) & 0x1ff) - VIS_Y0;
						if (yy < 0 || yy >= VIS_H)
							continue;
						tile_row(number, yflip ? 15 - py : py, pens);
						uint16_t *d = bm + yy * pitch;
						for (int px = 0; px < 16; px++) {
							const int xx = (((sx + ex * 16 + px) & 0x3ff) + adj) & 0x3ff;
							if (xx >= w)
								continue;
							const uint8_t pen = pens[xflip ? 15 - px : px];
							if (pen == 0 || pen >= 16)
								continue;
							d[xx] = (uint16_t)((d[xx] & 0xfff) | (0x1000 * pen));
						}
					}
				}
			}
		}
	}
}

static void g2_render(void)
{
	update_palette();
	const int w = s_cfg->vis_w, pitch = rbx_video.pitch;
	const int screens = s_cfg->dual ? 2 : 1;
	for (int y = 0; y < VIS_H; y++)
		memset(rbx_video.bitmap + y * pitch, 0, (size_t)w * screens * 2);
	if (!s_cfg->dual) {
		draw_tilemap(1, rbx_video.bitmap, pitch, w);
		draw_tilemap(0, rbx_video.bitmap, pitch, w);
		draw_sprites(rbx_video.bitmap, pitch, w, 0);
	} else
		for (int i = 0; i < 2; i++) {
			draw_tilemap(i, rbx_video.bitmap + i * w, pitch, w);
			draw_sprites(rbx_video.bitmap + i * w, pitch, w, 0x8000 * i);
		}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, s_vram, 0x10000);
	memcpy(s_snap->spr, s_sprbuf, 0x10000);   // (the buffer of the previous vblank: MAME draws before the copy)
	memcpy(s_snap->pal, s_ram21 + s_pal_off, 0x2000);
	s_snap->vregs[0] = VREG(0);
	s_snap->vregs[1] = VREG(1);
	rbx_video_frame_done();
	memcpy(s_sprbuf, s_vram, 0x10000);   // vblank_copy_rising
}

// ---- init / frame ----
static void g2_reset(void)
{
	memset(s_vram, 0, 0x10000);
	memset(s_sprbuf, 0, 0x10000);
	memset(s_ram21, 0, 0x10000);
	memset(s_wram, 0, 0x10000);
	if (s_prot)
		memset(s_prot, 0, 0x10000);
	memset(&b, 0, sizeof(b));
	b.gun[0][0] = b.gun[0][1] = b.gun[1][0] = b.gun[1][1] = 0x80;
	b.wheel[0] = b.wheel[1] = 255 - 0x8a;
	s_pal_valid = 0;
	gaelcosnd_reset(&s_snd);
	if (s_has_mcu)
		mcs51_reset(&s_mcu);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void g2_exit(void);

// ROM16_split_gfx: a ROM's even bytes to dest1, odd bytes to dest2
static void split_gfx(const uint8_t *src, uint32_t start, uint32_t length, uint32_t dest1, uint32_t dest2)
{
	for (uint32_t i = 0; i < length / 2; i++) {
		s_gfx[dest1 + i] = src[start + i * 2];
		s_gfx[dest2 + i] = src[start + i * 2 + 1];
	}
}

static int g2_init(const rbx_game *g)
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
	s_global_spritexoff = init && !strcmp(init, "play2000") ? 1 : 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx", &s_gfx_size);
	if (!s_rom || !s_gfx) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (init && strcmp(init, "play2000")) {   // the graphics ROMs' halves (gaelco2_m.cpp init_*)
		uint32_t tsize;
		const uint8_t *t = rbx_region("gfx_temp", &tsize);
		if (!t) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		if (!strcmp(init, "alighunt") && tsize >= 0x1000000 && s_gfx_size >= 0x1000000) {
			split_gfx(t, 0x0000000, 0x0400000, 0x0000000, 0x0400000);
			split_gfx(t, 0x0400000, 0x0400000, 0x0200000, 0x0600000);
			split_gfx(t, 0x0800000, 0x0400000, 0x0800000, 0x0c00000);
			split_gfx(t, 0x0c00000, 0x0400000, 0x0a00000, 0x0e00000);
		} else if ((!strcmp(init, "touchgo") || !strcmp(init, "snowboara")) && tsize >= 0x0c00000 &&
		           s_gfx_size >= 0x0e00000) {
			const int tg = !strcmp(init, "touchgo");
			split_gfx(t, 0x0000000, 0x0400000, 0x0000000, 0x0400000);
			split_gfx(t, 0x0400000, tg ? 0x0200000 : 0x0400000, 0x0200000, 0x0600000);
			split_gfx(t, 0x0800000, 0x0400000, 0x0800000, 0x0c00000);
		} else if (!strcmp(init, "wrally2") && tsize >= 0x0600000 && s_gfx_size >= 0x0700000) {
			split_gfx(t, 0x0000000, 0x0400000, 0x0000000, 0x0200000);
			split_gfx(t, 0x0400000, 0x0200000, 0x0400000, 0x0600000);
		}
	}
	s_frac = s_gfx_size / 5;
	s_ntiles = s_frac / 32;
	for (int v = 0; v < 256; v++) {
		uint64_t e = 0;
		for (int i = 0; i < 8; i++)
			if (v & (0x80 >> i))
				e |= (uint64_t)1 << (i * 8);
		s_spread[v] = e;
	}
	s_vram = (uint16_t *)calloc(1, 0x10000);
	s_sprbuf = (uint16_t *)calloc(1, 0x10000);
	s_ram21 = (uint16_t *)calloc(1, 0x10000);
	s_wram = (uint16_t *)calloc(1, 0x10000);
	s_prot = s_cfg->map == MAP_SNOW ? (uint16_t *)calloc(1, 0x10000) : NULL;
	s_snap = calloc(1, sizeof(*s_snap));
	const int screens = s_cfg->dual ? 2 : 1;
	if (!s_vram || !s_sprbuf || !s_ram21 || !s_wram || !s_snap || (s_cfg->map == MAP_SNOW && !s_prot) ||
	    rbx_video_setup(s_cfg->vis_w * screens, VIS_H, 0x10000)) {
		rbx_fail("%s: out of memory", g->set);
		g2_exit();
		return -1;
	}
	if (screens > 1)
		rbx_video_set_screens(screens);
	s_pal_off = (s_cfg->map == MAP_PLAY ? 0x4000 : 0) >> 1;
	// sound
	gaelcosnd_init(&s_snd, s_gfx, s_gfx_size, s_cfg->banks);
	s_mix_cap = 256;
	s_mixl = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mixr = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mixl || !s_mixr || rbx_audio_setup_stereo(SND_CLOCK / 128)) {
		rbx_fail("%s: out of memory", g->set);
		g2_exit();
		return -1;
	}
	// MCU
	s_has_mcu = 0;
	if (s_cfg->mcu_clock) {
		uint32_t ssize;
		s_sram = rbx_region("gaelco_ds5002fp:sram", &ssize);
		if (!s_sram || ssize < 0x8000) {
			rbx_fail("%s: ROM regions missing", g->set);
			g2_exit();
			return -1;
		}
		mcs51_init(&s_mcu, s_sram, 0x8000);
		s_mcu.xdata_r = mcu_xr;
		s_mcu.xdata_w = mcu_xw;
		s_mcu.uart_tx = mcu_tx;
		s_has_mcu = 1;
	}
	// EEPROM (93C66, 16 bits)
	s_has_eep = s_cfg->map == MAP_SNOW || s_cfg->map == MAP_BANG;
	if (s_has_eep) {
		eepser_init(&s_eep, EEPSER_93CXX, 256, 16, s_cfg->cpu_clock);
		eepser_default(&s_eep, NULL, 0);
		eepser_nv_load(&s_eep, g->set);
	}
	static const char *const names[7][4] = {
		{ "IN0", "IN1", "COIN", NULL }, { "IN0", "IN1", "IN2", "IN3" }, { "P1", "P2", "COIN", NULL },
		{ "P1", "P2", "COIN", NULL }, { "IN0", "IN1", "IN2", "IN3" }, { "IN0", "IN1", NULL, NULL },
		{ "IN0", NULL, "COIN", "DSW" },
	};
	for (int i = 0; i < 4; i++)
		s_port[i] = names[s_cfg->map][i] ? rbx_port_find(names[s_cfg->map][i]) : -1;
	// main CPU
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	const uint32_t rom_end = s_cfg->rom_end < s_rom_size - 1 ? s_cfg->rom_end : s_rom_size - 1;
	m68k_bus_map(0, rom_end, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x200000, 0x201fff, s_vram, 0x2000, 1, 1);
	m68k_bus_map(0x202000, 0x20288f, (uint8_t *)s_vram + 0x2000, 0x890, 1, 1);
	m68k_bus_map(0x202900, 0x202fff, (uint8_t *)s_vram + 0x2900, 0x700, 1, 1);
	m68k_bus_map(0x203000, 0x20ffff, (uint8_t *)s_vram + 0x3000, 0xd000, 1, 1);
	m68k_bus_map(0x210000, 0x21ffff, s_ram21, 0x10000, 1, 1);
	m68k_bus_map(0xfe0000, 0xfeffff, s_wram, 0x10000, 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	g2_reset();
	return 0;
}

static void g2_exit(void)
{
	if (s_has_eep)
		eepser_nv_save(&s_eep);
	s_has_eep = 0;
	s_has_mcu = 0;
	free(s_snap);
	s_snap = NULL;
	free(s_vram);
	s_vram = NULL;
	free(s_sprbuf);
	s_sprbuf = NULL;
	free(s_ram21);
	s_ram21 = NULL;
	free(s_wram);
	s_wram = NULL;
	free(s_prot);
	s_prot = NULL;
	free(s_mixl);
	s_mixl = NULL;
	free(s_mixr);
	s_mixr = NULL;
}

static void g2_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	if (s_cfg->map == MAP_BANG)
		for (int p = 0; p < 2; p++)
			for (int a = 0; a < 2; a++) {
				const int t = a ? RBX_IPT_LIGHTGUN_Y : RBX_IPT_LIGHTGUN_X;
				int v;
				if (!rbx_gun_abs(p + 1, t, &v))   // (the frontend's aim, else its moves)
					v = b.gun[p][a] + rbx_analog(p + 1, t);
				b.gun[p][a] = (int16_t)(v < 0 ? 0 : v > 255 ? 255 : v);
			}
	if (s_cfg->map == MAP_WRALLY)
		for (int p = 0; p < 2; p++) {
			const int v = b.wheel[p] + rbx_analog_dpad(p + 1, RBX_IPT_PADDLE, 8);
			b.wheel[p] = (int16_t)(v < 0 ? 0 : v > 255 ? 255 : v);
		}
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {
			vblank_capture();
			if (s_cfg->map == MAP_BANG) {
				m68k_bus_hold_irq(2);
				b.clr_gun_int = 0;
			} else
				m68k_bus_hold_irq(6);
		}
		if (s_cfg->map == MAP_BANG && (line % 64) == 0 && b.clr_gun_int)
			m68k_bus_hold_irq(4);
		const int cyc = rbx_line_cycles(&b.cpu_frac, s_cfg->cpu_clock, FRAME_MHZ, LINES);
		if (s_has_mcu) {   // (perfect quantum in MAME: here two slices a line)
			const int mc = rbx_line_cycles(&b.mcu_frac, s_cfg->mcu_clock / 12, FRAME_MHZ, LINES);
			const int h = cyc / 2;
			m68k_execute(h);
			b.mcu_debt += mc / 2;
			if (b.mcu_debt > 0)
				b.mcu_debt -= mcs51_execute(&s_mcu, b.mcu_debt);
			m68k_execute(cyc - h);
			b.mcu_debt += mc - mc / 2;
			if (b.mcu_debt > 0)
				b.mcu_debt -= mcs51_execute(&s_mcu, b.mcu_debt);
		} else
			m68k_execute(cyc);
		b.cycles += cyc;
		b.snd_rem += (uint32_t)rbx_line_cycles(&b.snd_frac, SND_CLOCK, FRAME_MHZ, LINES);
		while (b.snd_rem >= 128 && n < s_mix_cap) {
			b.snd_rem -= 128;
			int32_t l, r;
			gaelcosnd_sample(&s_snd, &l, &r);
			s_mixl[n] = s_cfg->swap_lr ? r : l;
			s_mixr[n] = s_cfg->swap_lr ? l : r;
			n++;
		}
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put_stereo(s_mixl[i], s_mixr[i]);
	b.frame++;
}

static int g2_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "vram", s_vram, 0x10000);
	rc |= rbx_state_io(ctx, "sprbuf", s_sprbuf, 0x10000);
	rc |= rbx_state_io(ctx, "ram21", s_ram21, 0x10000);
	rc |= rbx_state_io(ctx, "wram", s_wram, 0x10000);
	if (s_prot)
		rc |= rbx_state_io(ctx, "prot", s_prot, 0x10000);
	rc |= rbx_state_io(ctx, "g2", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "snd", &s_snd, (uint32_t)offsetof(gaelcosnd_t, rom));
	if (s_has_mcu) {
		rc |= rbx_state_io(ctx, "mcu", &s_mcu.st, sizeof(s_mcu.st));
		rc |= rbx_state_io(ctx, "mcuart", &s_mcu.uart, sizeof(s_mcu.uart));
		rc |= rbx_state_io(ctx, "sram", s_sram, 0x8000);
	}
	if (s_has_eep)
		rc |= eepser_state(&s_eep, ctx, load, "eep");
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

static int g2_save(void *ctx) { return g2_state(ctx, 0); }
static int g2_load(void *ctx) { return g2_state(ctx, 1); }
static int g2_supported(const char *machine)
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

const rbx_driver rbx_drv_gaelco2 = { "Gaelco CG-1V/GAE1", g2_init, g2_exit, g2_reset, g2_frame, g2_save, g2_load,
                                     g2_supported, g2_render, NULL };
