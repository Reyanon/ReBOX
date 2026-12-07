/*  IGS Lord of Gun board (Lord of Gun, Alien Challenge). Ported from MAME 0.289 src/mame/igs/lordgun.cpp and
    lordgun_v.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    A 68000 at 10 MHz (IRQ 4 at vblank), two 8255 PPIs (inputs, the 93C46 EEPROM, the light guns' latch), a protection
    device. Four layers of 6 bpp tiles (8x8 2048 x 512, 16x16 2048 x 512 with line scroll, 32x32 2048 x 512, 8x8
    512 x 256) and 16x16 sprites, mixed through a RAM priority table addressed by the layers' opacity and priorities.
    Sound: a Z80 at 5 MHz (NMI on each command) with a YM3812 + OKI M6295 (Lord of Gun) or a YMF278B + two OKI M6295
    (Alien Challenge). 448 x 224 at 60 Hz. Lord of Gun: two light guns.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/eeprom93c46.h"
#include "../../machine/i8255.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { M_LORDGUN, M_ALIENCHA };

#define CPU_CLOCK 10000000
#define Z80_CLOCK 5000000
#define LINES 256
#define VBL_LINE 224
#define VIS_W 448
#define VIS_H 224
#define TRANS 0x3f        // (a layer pixel not drawn: MAME's trans_pen)
#define PAL_WHITE 0x800

static int s_m;
static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static rbx_gfx s_t8, s_t16, s_spr;   // tiles0 8x8, tiles1 16x16 (32x32 tiles drawn from them), sprites 16x16
static int s_port_dip, s_port_st1, s_port_st2, s_port_svc, s_port_coin, s_port_p1, s_port_p2, s_port_dip3[3];
static okim6295_t s_oki[2];
static z80 s_z80;
static int s_ym_irq;
static eeprom93c46_t s_eeprom;
static char s_nv_path[256];
static i8255_t s_ppi[2];
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;
static uint16_t *s_lay[5];   // the layers' pixels of a frame (pen | priority << 11, TRANS: none)

static struct lg_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t pri[0x10000 / 2];
	uint16_t vram0[0x10000 / 2];
	uint16_t vram1[0x4000 / 2];
	uint16_t vram2[0x1000 / 2];
	uint16_t ram315[0x3000 / 2];
	uint16_t vram3[0x2000 / 2];
	uint16_t scrollram[0x800 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t pal[0x1000 / 2];
	uint16_t scroll_x[4], scroll_y[4];
	uint16_t priority;
	uint8_t whitescreen, protection, dip_sel, old, okibank;
	uint8_t latch[2];
	uint16_t gun_hw[2][2];   // the latched gun values the game reads (x, y)
	int16_t gun_raw[2][2];   // the guns' port values (LIGHTn_X / _Y)
	uint8_t zram[0x1000];
	uint8_t ppi[2][I8255_STATE_SIZE];
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct lg_snap {
	uint16_t pri[0x8000];
	uint16_t vram0[0x8000];
	uint16_t vram1[0x2000];
	uint16_t vram2[0x800];
	uint16_t vram3[0x1000];
	uint16_t scrollram[0x400];
	uint16_t spr[0x400];
	uint16_t pal[0x800];
	uint16_t scroll_x[4], scroll_y[4];
	uint8_t whitescreen;
} *s_snap;

// ---- the guns (lordgun_v.cpp) ----
static const int16_t s_gun_x_table[] = {
	-100, 0x001,0x001,0x002,0x002,0x003,0x003,0x004,0x005,0x006,0x007,0x008,0x009,0x00a,0x00b,0x00c,
	0x00d,0x00e,0x00f,0x010,0x011,0x012,0x013,0x014,0x015,0x016,0x017,0x018,0x019,0x01a,0x01b,0x01c,
	0x01d,0x01e,0x01f,0x020,0x021,0x022,0x023,0x024,0x025,0x026,0x027,0x028,0x029,0x02a,0x02b,0x02c,
	0x02d,0x02e,0x02f,0x030,0x031,0x032,0x033,0x034,0x035,0x036,0x037,0x038,0x039,0x03a,0x03b,0x03c,
	0x03d,0x03e,0x03f,0x040,0x041,0x043,0x044,0x045,0x046,0x047,0x048,0x049,0x04a,0x04b,0x04c,0x04e,
	0x04f,0x050,0x051,0x052,0x053,0x054,0x055,0x056,0x057,0x059,0x05a,0x05b,0x05c,0x05d,0x05e,0x05f,
	0x060,0x061,0x05a,0x063,0x065,0x066,0x067,0x068,0x069,0x06a,0x06b,0x06c,0x06d,0x06e,0x06f,0x071,
	0x072,0x074,0x075,0x077,0x078,0x07a,0x07b,0x07d,0x07e,0x080,0x081,0x083,0x085,0x087,0x089,0x08b,
	0x08d,0x08e,0x08f,0x090,0x092,0x093,0x095,0x097,0x098,0x099,0x09a,0x09b,0x09c,0x09d,0x09e,0x0a0,
	0x0a1,0x0a2,0x0a3,0x0a4,0x0a5,0x0a6,0x0a7,0x0a8,0x0a9,0x0aa,0x0ac,0x0ad,0x0ae,0x0af,0x0b0,0x0b1,
	0x0b2,0x0b3,0x0b4,0x0b5,0x0b6,0x0b8,0x0b9,0x0ba,0x0bb,0x0bc,0x0bd,0x0be,0x0bf,0x0c0,0x0c1,0x0c2,
	0x0c4,0x0c5,0x0c6,0x0c7,0x0c8,0x0c9,0x0ca,0x0cb,0x0cc,0x0cd,0x0cf,0x0d0,0x0d1,0x0d2,0x0d3,0x0d4,
	0x0d5,0x0d6,0x0d7,0x0d8,0x0d9,0x0db,0x0dc,0x0dd,0x0de,0x0df,0x0e0,0x0e1,0x0e2,0x0e3,0x0e4,0x0e5,
	0x0e7,0x0e8,0x0e9,0x0ea,0x0eb,0x0ec,0x0ed,0x0ee,0x0ef,0x0f0,0x0f1,0x0f3,0x0f4,0x0f5,0x0f6,0x0f7,
	0x0f8,0x0f9,0x0fa,0x0fb,0x0fc,0x0fe,0x0ff,0x100,0x101,0x102,0x103,0x104,0x105,0x106,0x107,0x108,
	0x10a,0x10b,0x10c,0x10d,0x10e,0x10f,0x110,0x111,0x112,0x113,0x114,0x116,0x117,0x118,0x119,0x11a,
	0x11b,0x11c,0x11d,0x11e,0x11f,0x120,0x122,0x123,0x124,0x125,0x126,0x127,0x128,0x129,0x12a,0x12b,
	0x12c,0x12e,0x12f,0x130,0x131,0x132,0x133,0x134,0x135,0x136,0x137,0x139,0x13a,0x13b,0x13c,0x13d,
	0x13e,0x13f,0x140,0x141,0x142,0x143,0x145,0x146,0x147,0x148,0x149,0x14a,0x14b,0x14c,0x14d,0x14e,
	0x14f,0x151,0x152,0x153,0x154,0x155,0x156,0x157,0x158,0x159,0x15a,0x15b,0x15d,0x15e,0x15f,0x160,
	0x161,0x162,0x163,0x164,0x165,0x166,0x167,0x169,0x16a,0x16b,0x16c,0x16d,0x16e,0x16f,0x170,0x171,
	0x172,0x174,0x175,0x176,0x177,0x178,0x179,0x17a,0x17b,0x17c,0x17d,0x17e,0x17f,0x180,0x181,0x182,
	0x183,0x184,0x185,0x186,0x187,0x188,0x189,0x18a,0x18b,0x18c,0x18d,0x18e,0x18f,0x190,0x191,0x192,
	0x193,0x194,0x195,0x196,0x197,0x198,0x199,0x19a,0x19b,0x19c,0x19d,0x19e,0x19f,0x1a0,0x1a1,0x1a2,
	0x1a3,0x1a4,0x1a5,0x1a6,0x1a7,0x1a8,0x1a9,0x1aa,0x1ab,0x1ac,0x1ad,0x1ae,0x1af,0x1b0,0x1b1,0x1b2,
	0x1b3,0x1b4,0x1b5,0x1b6,0x1b7,0x1b8,0x1b9,0x1ba,0x1bb,0x1bc,0x1bd,0x1be,0x1bf,0x1bf
};

static void update_gun(int i)   // (the latch's rising edge: the gun's values, or 0 off the screen)
{
	const int gx = b.gun_raw[i][0], gy = b.gun_raw[i][1];
	int x = gx - 0x3c;
	if (x < 0 || x >= (int)(sizeof(s_gun_x_table) / sizeof(s_gun_x_table[0])))
		x = 0;
	const int sx = s_gun_x_table[x];
	b.gun_hw[i][0] = (uint16_t)gx;
	b.gun_hw[i][1] = (uint16_t)gy;
	if (sx < 0 || sx >= VIS_W || gy < 0 || gy >= VIS_H)
		b.gun_hw[i][0] = b.gun_hw[i][1] = 0;
}

// ---- the PPIs ----
static uint8_t eeprom_bit(void) { return (uint8_t)eeprom_do(&s_eeprom); }

static uint8_t ppi0_pa(void *u)
{
	(void)u;
	if (s_m == M_LORDGUN) {
		rbx_port_custom(s_port_dip, 0x80, eeprom_bit() ? 0x80 : 0);
		return (uint8_t)rbx_port_read(s_port_dip);
	}
	uint8_t r = 0xff;   // dip_r
	if (!(b.dip_sel & 0x40)) r &= (uint8_t)rbx_port_read(s_port_dip3[0]);
	if (!(b.dip_sel & 0x20)) r &= (uint8_t)rbx_port_read(s_port_dip3[2]);
	if (!(b.dip_sel & 0x10)) r &= (uint8_t)rbx_port_read(s_port_dip3[1]);
	return r;
}
static uint8_t ppi0_pc(void *u)
{
	(void)u;
	if (s_m == M_ALIENCHA)
		rbx_port_custom(s_port_svc, 0x01, eeprom_bit() ? 0x01 : 0);
	return (uint8_t)rbx_port_read(s_port_svc);
}
static void ppi0_pb_w(void *u, uint8_t data)
{
	(void)u;
	if (s_m == M_LORDGUN) {   // lordgun_eeprom_w
		for (int i = 0; i < 2; i++)
			if ((data & (0x04 << i)) && !(b.old & (0x04 << i)))
				update_gun(i);
		eeprom_write_lines(&s_eeprom, (data >> 4) & 1, (data >> 5) & 1, (data >> 6) & 1);
		b.whitescreen = (data >> 7) & 1;
		b.old = data;
	} else {   // aliencha_eeprom_w
		b.whitescreen = !((data >> 1) & 1);
		eeprom_write_lines(&s_eeprom, (data >> 5) & 1, (data >> 6) & 1, (data >> 7) & 1);
	}
}
static void ppi0_pc_w(void *u, uint8_t data)
{
	(void)u;
	if (s_m == M_ALIENCHA)
		b.dip_sel = data;
}
static uint8_t ppi1_pa(void *u)
{
	(void)u;
	return (uint8_t)(s_m == M_LORDGUN ? rbx_port_read(s_port_st1) & 0xbf   // (bit 6 has no field: 0 in MAME)
	                                  : rbx_port_read(s_port_p1));
}
static uint8_t ppi1_pb(void *u) { (void)u; return (uint8_t)rbx_port_read(s_m == M_LORDGUN ? s_port_st2 : s_port_p2); }
static uint8_t ppi1_pc(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_coin); }

// ---- the protection ----
static uint16_t prot_r(uint32_t off)
{
	const uint8_t x = b.protection;
	if (s_m == M_LORDGUN)
		switch (off & 0x60) {
		case 0x20:
			b.protection = (uint8_t)(((((x >> 0) | (x >> 1)) & 1) << 4) | (((~x >> 2) & 1) << 3) |
			                         ((((~x >> 4) | (x >> 0)) & 1) << 2) | (((x >> 3) & 1) << 1) |
			                         (((~x >> 0) | (x >> 2)) & 1));
			return 0;
		case 0x40:
			if ((x & 0x11) == 0x01 || (x & 0x06) == 0x02 || (x & 0x09) == 0x08)
				return 0x10;
			return 0;
		}
	else
		switch (off & 0x60) {
		case 0x00:
			b.protection = (uint8_t)((x - 1) & 0x1f);
			return 0;
		case 0x20:
			b.protection = (uint8_t)(((((x >> 3) ^ (x >> 2)) & 1) << 4) | ((((x >> 2) ^ (x >> 1)) & 1) << 3) |
			                         ((((x >> 1) ^ (x >> 0)) & 1) << 2) | ((((x >> 4) ^ (x >> 0)) & 1) << 1) |
			                         (((x >> 4) ^ (x >> 3)) & 1));
			return 0;
		case 0x40:
			if ((x & 0x11) == 0x00 || (x & 0x06) != 0x06 || (x & 0x18) == 0x00)
				return 0x20;
			return 0;
		}
	return 0;
}
static void prot_w(uint32_t off)
{
	if (s_m == M_LORDGUN && (off & 0x60) == 0x00)
		b.protection = (uint8_t)((b.protection + 1) & 0x1f);
	else if ((off & 0x60) == 0x60)
		b.protection = 0;
}

// ---- the main CPU ----
static uint16_t io_r16(uint32_t a)
{
	if (a >= 0x506000 && a < 0x506008)
		return i8255_read(&s_ppi[0], (int)((a - 0x506000) >> 1));
	if (a >= 0x508000 && a < 0x508008)
		return i8255_read(&s_ppi[1], (int)((a - 0x508000) >> 1));
	const uint32_t pb = s_m == M_LORDGUN ? 0x50a900 : 0x50b900;
	if (a >= pb && a < pb + 0x100)
		return prot_r((a - pb) >> 1);
	if (s_m == M_LORDGUN)
		switch (a) {
		case 0x503800: return b.gun_hw[0][0];
		case 0x503a00: return b.gun_hw[1][0];
		case 0x503c00: return b.gun_hw[0][1];
		case 0x503e00: return b.gun_hw[1][1];
		}
	return 0;
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0x502000 && a < 0x503000 && !(a & 0x1fe)) {   // the scroll registers (one word each)
		const int r = (int)((a - 0x502000) >> 9);
		uint16_t *p = r < 4 ? &b.scroll_x[r] : &b.scroll_y[r - 4];
		*p = (uint16_t)((*p & ~mask) | (data & mask));
		return;
	}
	if (a == 0x503000) {
		b.priority = (uint16_t)((b.priority & ~mask) | (data & mask));
		return;
	}
	if (a == 0x504000) {   // soundlatch_w: the latches and a NMI
		if (mask & 0x00ff)
			b.latch[0] = (uint8_t)data;
		if (mask & 0xff00)
			b.latch[1] = (uint8_t)(data >> 8);
		z80_gen_nmi(&s_z80);
		return;
	}
	if (a >= 0x506000 && a < 0x506008) {
		if (mask & 0x00ff)
			i8255_write(&s_ppi[0], (int)((a - 0x506000) >> 1), (uint8_t)data);
		return;
	}
	if (a >= 0x508000 && a < 0x508008) {
		if (mask & 0x00ff)
			i8255_write(&s_ppi[1], (int)((a - 0x508000) >> 1), (uint8_t)data);
		return;
	}
	const uint32_t pb = s_m == M_LORDGUN ? 0x50a900 : 0x50b900;
	if (a >= pb && a < pb + 0x100)
		prot_w((a - pb) >> 1);
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), 0x00ff);
	else
		io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	const uint32_t rom_end = s_m == M_LORDGUN ? 0x100000 : 0x200000;
	m68k_bus_map(0x000000, rom_end - 1, s_rom, s_rom_size < rom_end ? s_rom_size : rom_end, 1, 0);
	m68k_bus_map(0x200000, 0x20ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x210000, 0x21ffff, b.pri, sizeof(b.pri), 1, 1);
	m68k_bus_map(0x300000, 0x30ffff, b.vram0, sizeof(b.vram0), 1, 1);
	m68k_bus_map(0x310000, 0x313fff, b.vram1, sizeof(b.vram1), 1, 1);
	m68k_bus_map(0x314000, 0x314fff, b.vram2, sizeof(b.vram2), 1, 1);
	m68k_bus_map(0x315000, 0x317fff, b.ram315, sizeof(b.ram315), 1, 1);
	m68k_bus_map(0x318000, 0x319fff, b.vram3, sizeof(b.vram3), 1, 1);
	m68k_bus_map(0x31c000, 0x31c7ff, b.scrollram, sizeof(b.scrollram), 1, 1);
	m68k_bus_map(0x400000, 0x4007ff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x500000, 0x500fff, b.pal, sizeof(b.pal), 1, 1);
}

// ---- sound ----
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xf000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	return b.zram[a - 0xf000];
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf000)
		b.zram[a - 0xf000] = v;
}
static uint8_t z80_in(z80 *z, uint8_t port)
{
	(void)port;
	const uint16_t a = z->mem_ptr;
	switch (a) {
	case 0x3000: return b.latch[1];
	case 0x4000: return b.latch[0];
	}
	if (s_m == M_LORDGUN) {
		if (a == 0x2000)
			return oki_read(&s_oki[0]);
	} else {
		switch (a) {
		case 0x7000: return rbx_ym_read(0, 0);
		case 0x7400: return oki_read(&s_oki[0]);
		case 0x7800: return oki_read(&s_oki[1]);
		}
	}
	return 0;
}
static void z80_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)port;
	const uint16_t a = z->mem_ptr;
	if (s_m == M_LORDGUN) {
		switch (a) {
		case 0x1000: case 0x1001: rbx_ym_write(0, a & 1, v); break;
		case 0x2000: oki_write(&s_oki[0], v); break;
		case 0x6000:   // okibank_w
			b.okibank = (uint8_t)((v >> 1) & 1);
			s_oki[0].bank = (uint32_t)b.okibank * 0x40000;
			break;
		}
	} else {
		if (a >= 0x7000 && a <= 0x7005)
			rbx_ym_write(0, a - 0x7000, v);
		else if (a == 0x7400)
			oki_write(&s_oki[0], v);
		else if (a == 0x7800)
			oki_write(&s_oki[1], v);
	}
}
static void ym_irq(int state) { s_ym_irq = state; }

// ---- video ----
// line y of a tile layer into d: ts tile size, cols x rows tiles, its pen base (0x10 + 4 * ((l + 1) & 3)) x 64
// (ADR-506: a line at a time into the stack, mixed at once, not 5 screen-sized buffers written then read back)
static void draw_layer_line(int l, int y, uint16_t *d)
{
	static const uint8_t ts_of[4] = { 8, 16, 32, 8 }, shift_of[4] = { 3, 4, 5, 3 };
	static const uint16_t cols_of[4] = { 0x100, 0x80, 0x40, 0x40 }, rows_of[4] = { 0x40, 0x20, 0x10, 0x20 };
	const int ts = ts_of[l], cols = cols_of[l], rows = rows_of[l], shift = shift_of[l];
	const int wmask = cols * ts - 1, hmask = rows * ts - 1;
	const uint16_t *vram = l == 0 ? s_snap->vram0 : l == 1 ? s_snap->vram1 : l == 2 ? s_snap->vram2 : s_snap->vram3;
	const rbx_gfx *g = (l == 0 || l == 3) ? &s_t8 : &s_t16;
	if (!g->count) {
		for (int i = 0; i < VIS_W; i++)
			d[i] = TRANS;
		return;
	}
	const uint32_t count32 = s_t16.count / 4;
	const uint16_t cbase = (uint16_t)((0x10 + 4 * ((l + 1) & 3)) * 64);
	const int sy = s_snap->scroll_y[l];
	{
		const int ty = (y + sy) & hmask;
		const int sx = l == 1 ? s_snap->scroll_x[1] + s_snap->scrollram[(ty & 0x1ff) * 2 + 1] : s_snap->scroll_x[l];
		const uint16_t *row = vram + (ty >> shift) * cols * 2;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & wmask;
			const uint16_t attr = row[(tx >> shift) * 2], code = row[(tx >> shift) * 2 + 1];
			const uint16_t pen0 = (uint16_t)(cbase + ((attr & 0x30) >> 4) * 64 + ((attr & 0x0e00) >> 9) * 0x800);
			const int fx = (attr >> 15) & 1, fy = (attr >> 14) & 1;   // (MAME TILE_FLIPXY: bit 15 x, bit 14 y)
			int py = ty & (ts - 1);
			if (fy)
				py = ts - 1 - py;
			int px = tx & (ts - 1);
			int n = ts - px;
			if (n > VIS_W - x)
				n = VIS_W - x;
			uint16_t *o = d + x;
			if (ts == 32) {   // (the 32x32 tile code: 16x16 tiles 4c .. 4c + 3, one per 8 pixel column)
				// (each 8 pixel column: 8 bytes in a row of its 16x16 tile, taken a column run at a time)
				const uint32_t c = rbx_wrap(code, count32);
				const uint8_t *tb = g->pix + (size_t)c * 4 * 256 + (py & 15) * 16 + ((py & 16) >> 1);
				for (int i = 0; i < n;) {
					const int qx = fx ? 31 - px : px;
					const uint8_t *col = tb + (qx >> 3) * 256;
					int run = fx ? (qx & 7) + 1 : 8 - (qx & 7);
					if (run > n - i)
						run = n - i;
					if (fx)
						for (int k = 0; k < run; k++) {
							const uint8_t pix = col[(qx & 7) - k];
							o[i + k] = pix == 0x3f ? TRANS : (uint16_t)(pen0 + pix);
						}
					else
						for (int k = 0; k < run; k++) {
							const uint8_t pix = col[(qx & 7) + k];
							o[i + k] = pix == 0x3f ? TRANS : (uint16_t)(pen0 + pix);
						}
					i += run;
					px += run;
				}
			} else {
				const uint8_t *p = g->pix + (size_t)rbx_wrap(code, g->count) * (size_t)(ts * ts) + py * ts;
				if (fx) {
					p += ts - 1 - px;
					for (int i = 0; i < n; i++) {
						const uint8_t pix = p[-i];
						o[i] = pix == 0x3f ? TRANS : (uint16_t)(pen0 + pix);
					}
				} else {
					p += px;
					for (int i = 0; i < n; i++) {
						const uint8_t pix = p[i];
						o[i] = pix == 0x3f ? TRANS : (uint16_t)(pen0 + pix);
					}
				}
			}
			x += n;
		}
	}
}

// the sprites' lines ya-yb (exclusive) into s_lay[4] (a band of the screen)
static void draw_sprites(int ya, int yb)
{
	uint16_t *out = s_lay[4];
	for (int i = ya * VIS_W; i < yb * VIS_W; i++)
		out[i] = TRANS;
	if (!s_spr.count)
		return;
	const uint16_t *s = s_snap->spr;
	for (int i = 0; i < 0x400; i += 4) {
		int sy = s[i];
		const uint16_t attr = s[i + 1];
		uint32_t code = s[i + 2];
		int sx = (int16_t)s[i + 3];
		if (attr & 0x100)   // end of the list
			break;
		const int flipx = (attr >> 15) & 1, flipy = (attr >> 14) & 1;
		const uint16_t pen0 = (uint16_t)(((attr & 0xf0) >> 4) * 64 + ((attr & 0x0e00) >> 9) * 0x800);
		const int nx = (attr & 0x0f) + 1, ny = ((sy & 0xf000) >> 12) + 1;
		sx -= 0x18;
		sy = (sy & 0x800) ? (sy & 0xfff) - 0x1000 : (sy & 0xfff);
		const int x0 = flipx ? nx - 1 : 0, x1 = flipx ? -1 : nx, dx = flipx ? -1 : 1;
		const int y0 = flipy ? ny - 1 : 0, y1 = flipy ? -1 : ny, dy = flipy ? -1 : 1;
		for (int ty = y0; ty != y1; ty += dy) {
			for (int tx = x0; tx != x1; tx += dx) {
				const int bx = sx + tx * 16, by = sy + ty * 16;
				if (bx > -16 && bx < VIS_W && by > ya - 16 && by < yb) {
					const uint8_t *p = s_spr.pix + (size_t)rbx_wrap(code, s_spr.count) * 256;
					for (int yy = 0; yy < 16; yy++) {
						const int py = by + yy;
						if (py < ya || py >= yb)
							continue;
						const uint8_t *src = p + (flipy ? 15 - yy : yy) * 16;
						uint16_t *d = out + py * VIS_W;
						for (int xx = 0; xx < 16; xx++) {
							const int px = bx + xx;
							if (px < 0 || px >= VIS_W)
								continue;
							const uint8_t pix = src[flipx ? 15 - xx : xx];
							if (pix != 0x3f)
								d[px] = (uint16_t)(pen0 + pix);
						}
					}
				}
				code += 0x10;
			}
			code += 1 - 0x10 * (uint32_t)nx;
		}
	}
}

// a band of lines: the sprites' rows, then each line's four layers and the mix (screen_update) at once. The render
// thread and the threads waiting for it (render_help) take the bands, as mcatadv.c
#define LG_BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void lg_band(int band)
{
	const int ya = VIS_H * band / LG_BANDS, yb = VIS_H * (band + 1) / LG_BANDS;
	draw_sprites(ya, yb);
	// priority code (3-7) -> layer (0-3, 4 sprites); the priority RAM address: bits 0-4 the layers' transparency
	// (layer 0, 1, 2 -> bits 0, 1, 2, sprites bit 3, layer 3 bit 4), 5-7 layer 1's priority, 8-10 the sprites',
	// 11-13 layer 0's, 14 layer 3's
	static const uint8_t pri2layer[8] = { 0, 0, 0, 4, 3, 0, 1, 2 };
	const uint16_t *pr = s_snap->pri;
	uint16_t lines[4][VIS_W];
	for (int y = ya; y < yb; y++) {
		for (int l = 0; l < 4; l++)
			draw_layer_line(l, y, lines[l]);
		const uint16_t *l0 = lines[0], *l1 = lines[1], *l2 = lines[2], *l3 = lines[3], *l4 = s_lay[4] + y * VIS_W;
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t pens[5] = { l0[x], l1[x], l2[x], l3[x], l4[x] };
			uint32_t a = (pens[0] == TRANS) | (pens[1] == TRANS) << 1 | (pens[2] == TRANS) << 2 | (pens[4] == TRANS) << 3 |
			             (pens[3] == TRANS) << 4;
			a |= (uint32_t)(pens[1] >> 11) << 5 | (uint32_t)(pens[4] >> 11) << 8 | (uint32_t)(pens[0] >> 11) << 11 |
			     (uint32_t)(pens[3] >> 11) << 14;
			d[x] = (uint16_t)(pens[pri2layer[pr[a & 0x7fff] & 7]] & 0x7ff);
		}
	}
}

static void lg_render(void)
{
	for (int i = 0; i < 0x800; i++) {   // xBGR 444
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = v & 15, g = (v >> 4) & 15, bl = (v >> 8) & 15;
		rbx_video.palette[i] = (r * 17) << 16 | (g * 17) << 8 | (bl * 17);
	}
	rbx_video.palette[PAL_WHITE] = 0xffffff;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (s_snap->whitescreen) {
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < VIS_W; x++)
				bm[y * pitch + x] = PAL_WHITE;
		return;
	}
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, LG_BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= LG_BANDS)
			break;
		lg_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int lg_render_help(int helper)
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
			if (bnd >= LG_BANDS)
				break;
			lg_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pri, b.pri, sizeof(b.pri));
	memcpy(s_snap->vram0, b.vram0, sizeof(b.vram0));
	memcpy(s_snap->vram1, b.vram1, sizeof(b.vram1));
	memcpy(s_snap->vram2, b.vram2, sizeof(b.vram2));
	memcpy(s_snap->vram3, b.vram3, sizeof(b.vram3));
	memcpy(s_snap->scrollram, b.scrollram, sizeof(b.scrollram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->scroll_x, b.scroll_x, sizeof(b.scroll_x));
	memcpy(s_snap->scroll_y, b.scroll_y, sizeof(b.scroll_y));
	s_snap->whitescreen = b.whitescreen;
	rbx_video_frame_done();
}

// ---- frame ----
static void lg_frame(void)
{
	if (s_m == M_LORDGUN)
		for (int p = 0; p < 2; p++)
			for (int a = 0; a < 2; a++) {
				const int t = a ? RBX_IPT_LIGHTGUN_Y : RBX_IPT_LIGHTGUN_X;
				const int mn = a ? 0 : 0x3c, mx = a ? 0xe0 : 0x1d8;
				int v;
				if (!rbx_gun_abs(p + 1, t, &v))   // (the frontend's aim, else its moves)
					v = b.gun_raw[p][a] + rbx_analog(p + 1, t);
				b.gun_raw[p][a] = (int16_t)(v < mn ? mn : v > mx ? mx : v);
			}
	const uint32_t rate = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {
			vblank_capture();
			m68k_bus_hold_irq(4);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, 60000, LINES));
		const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, 60000, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, s_m == M_LORDGUN ? 3579545 : 33868800, 60000,
		                                                  LINES);
		int k = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (k > s_mix_cap - s_mix_n)
			k = s_mix_cap - s_mix_n;
		for (int i = 0; i < k; i++) {   // (the OKIs held to the FM chip's samples)
			b.oki_frac += s_oki[0].rate;
			while (b.oki_frac >= rate) {
				b.oki_frac -= rate;
				b.oki_cur = oki_sample(&s_oki[0]) + (s_m == M_ALIENCHA ? oki_sample(&s_oki[1]) : 0);
			}
			s_okib[s_mix_n + i] = b.oki_cur;
		}
		s_mix_n += k;
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i] + s_okib[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void ppi_setup(void)
{
	memset(s_ppi, 0, sizeof(s_ppi));
	s_ppi[0].in_pa = ppi0_pa;
	s_ppi[0].out_pb = ppi0_pb_w;
	s_ppi[0].in_pc = ppi0_pc;
	s_ppi[0].out_pc = ppi0_pc_w;
	s_ppi[1].in_pa = ppi1_pa;
	s_ppi[1].in_pb = ppi1_pb;
	s_ppi[1].in_pc = ppi1_pc;
	for (int i = 0; i < 2; i++)
		s_ppi[i].tri_pa = s_ppi[i].tri_pb = s_ppi[i].tri_pc = 0xff;
}

static void lg_reset(void)
{
	rbx_video_wait_idle();
	const uint16_t gx = 0x100, gy = 0x80;
	memset(&b, 0, sizeof(b));
	for (int p = 0; p < 2; p++) {
		b.gun_raw[p][0] = (int16_t)gx;
		b.gun_raw[p][1] = (int16_t)gy;
	}
	map_mem();
	ppi_setup();
	i8255_reset(&s_ppi[0]);
	i8255_reset(&s_ppi[1]);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_z80);
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
	s_ym_irq = 0;
	rbx_ym_reset(0);
	for (int i = 0; i < 2; i++) {
		oki_reset(&s_oki[i]);
		s_oki[i].bank = 0;
	}
	s_mix_n = 0;
}

static int lg_supported(const char *machine) { return !strcmp(machine, "lordgun") || !strcmp(machine, "aliencha"); }

static void lg_exit(void)
{
	rbx_video_wait_idle();
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	rbx_ym_exit(0);
	rbx_gfx_free(&s_t8);
	rbx_gfx_free(&s_t16);
	rbx_gfx_free(&s_spr);
	for (int i = 0; i < 5; i++) {
		free(s_lay[i]);
		s_lay[i] = NULL;
	}
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_bp);
	s_bp = NULL;
}

// lordgun_*_layout: 6 planes, RGN_FRAC(n,3) + 8 / + 0 from the most significant, rows of 16 bits
static int decode(rbx_gfx *g, const uint8_t *rom, uint32_t size, int ts)
{
	const uint32_t third = size / 3 * 8;
	const uint32_t pl[6] = { third * 2 + 8, third * 2, third + 8, third, 8, 0 };
	uint32_t xx[16], yy[16];
	for (int i = 0; i < 8; i++) {
		xx[i] = (uint32_t)i;
		xx[8 + i] = (uint32_t)(8 * 16 * 2 + i);
	}
	for (int i = 0; i < 16; i++)
		yy[i] = (uint32_t)(i * 16);
	const rbx_gfx_layout lay = { ts, ts, 6, pl, xx, yy, (uint32_t)(ts * ts * 2) };
	return rbx_gfx_decode(g, &lay, rom, size / 3);
}

static int lg_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "aliencha") ? M_ALIENCHA : M_LORDGUN;
	if (!s_bp && !(s_bp = (struct lg_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("soundcpu", &s_zrom_size);
	uint32_t t0s = 0, t1s = 0, ss = 0, o1s = 0, o2s = 0, ymfs = 0;
	const uint8_t *t0 = rbx_region("tiles0", &t0s), *t1 = rbx_region("tiles1", &t1s), *sp = rbx_region("sprites", &ss);
	const uint8_t *oki1 = rbx_region("oki1", &o1s);
	const uint8_t *oki2 = s_m == M_ALIENCHA ? rbx_region("oki2", &o2s) : NULL;
	const uint8_t *ymf = s_m == M_ALIENCHA ? rbx_region("ymf", &ymfs) : NULL;
	if (!s_rom || !s_zrom || !t0 || !t1 || !sp || !oki1 || (s_m == M_ALIENCHA && (!oki2 || !ymf))) {
		rbx_fail("%s: ROM regions missing", g->set);
		lg_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (s_m == M_LORDGUN) {   // init_lordgun: the code's decryption
		uint16_t *w = (uint16_t *)s_rom;
		const uint32_t n = s_rom_size < 0x100000 ? s_rom_size / 2 : 0x80000;
		for (uint32_t i = 0; i < n; i++)
			if ((i & 0x0120) == 0x0100 || (i & 0x0a00) == 0x0800)
				w[i] ^= 0x0010;
	}
	const uint64_t td = rbx_clock_us();
	if (decode(&s_t8, t0, t0s, 8) || decode(&s_t16, t1, t1s, 16) || decode(&s_spr, sp, ss, 16)) {
		rbx_fail("%s: out of memory", g->set);
		lg_exit();
		return -1;
	}
	rbx_log("lordgun init: gfx decode %u ms (%u KB)", (unsigned)((rbx_clock_us() - td) / 1000),
	        (unsigned)((t0s + t1s + ss) >> 10));
	s_nv_path[0] = 0;
	eeprom_init(&s_eeprom);
	{
		int loaded = 0;
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			loaded = !eeprom_load(&s_eeprom, s_nv_path);
		}
		uint32_t es = 0;
		const uint8_t *ee = rbx_region_opt("eeprom", &es);
		if (!loaded && ee && es >= 128)   // (the default contents: little-endian words)
			for (int i = 0; i < 64; i++)
				s_eeprom.data[i] = (uint16_t)(ee[2 * i] | ee[2 * i + 1] << 8);
	}
	if (s_m == M_LORDGUN) {
		s_port_dip = rbx_port_find("DIP");
		s_port_st1 = rbx_port_find("START1");
		s_port_st2 = rbx_port_find("START2");
	} else {
		s_port_dip3[0] = rbx_port_find("DIP1");
		s_port_dip3[1] = rbx_port_find("DIP2");
		s_port_dip3[2] = rbx_port_find("DIP3");
		s_port_p1 = rbx_port_find("P1");
		s_port_p2 = rbx_port_find("P2");
	}
	s_port_svc = rbx_port_find("SERVICE");
	s_port_coin = rbx_port_find("COIN");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	if (s_m == M_LORDGUN) {
		yc.type = RBX_YM3812;
		yc.clock = 3579545;
		yc.gain[0] = 256;
	} else {
		yc.type = RBX_YMF278B;
		yc.clock = 33868800;
		yc.adpcma = ymf;
		yc.adpcma_size = ymfs;
		yc.gain[0] = 128;   // (0.5)
	}
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		lg_exit();
		return -1;
	}
	const int og = s_m == M_LORDGUN ? 256 : 128;
	oki_init(&s_oki[0], 1000000, 1, oki1, o1s, og);
	if (s_m == M_ALIENCHA)
		oki_init(&s_oki[1], 1000000, 1, oki2, o2s, og);
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = (struct lg_snap *)calloc(1, sizeof(*s_snap));
	int ok = s_mix && s_okib && s_snap;
	for (int i = 4; i < 5 && ok; i++)   // (the sprites only: the layers are drawn a line at a time)
		ok = (s_lay[i] = (uint16_t *)malloc(VIS_W * VIS_H * sizeof(uint16_t))) != NULL;
	if (!ok || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x801)) {
		rbx_fail("%s: out of memory", g->set);
		lg_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	lg_reset();
	return 0;
}

static int lg_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else {
		m68k_get_context(cpu);
		for (int i = 0; i < 2; i++)
			memcpy(b.ppi[i], (uint8_t *)&s_ppi[i] + I8255_STATE_OFFSET, I8255_STATE_SIZE);
	}
	uint32_t irq = m68k_bus_irq_pending();
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "lordgun", &b, (uint32_t)offsetof(struct lg_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki[0], (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_state_io(ctx, "oki2", &s_oki[1], (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_state_io(ctx, "eeprom", &s_eeprom, sizeof(s_eeprom));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_state_io(ctx, "ymirq", &s_ym_irq, sizeof(s_ym_irq));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = z80_read;
		z.write_byte = z80_write;
		z.port_in = z80_in;
		z.port_out = z80_out;
		s_z80 = z;
		s_oki[0].bank = (uint32_t)b.okibank * 0x40000;
		for (int i = 0; i < 2; i++)
			memcpy((uint8_t *)&s_ppi[i] + I8255_STATE_OFFSET, b.ppi[i], I8255_STATE_SIZE);
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int lg_save(void *ctx) { return lg_state(ctx, 0); }
static int lg_load(void *ctx) { return lg_state(ctx, 1); }

const rbx_driver rbx_drv_lordgun = { "IGS Lord of Gun", lg_init, lg_exit, lg_reset, lg_frame, lg_save, lg_load,
                                     lg_supported, lg_render, lg_render_help };
