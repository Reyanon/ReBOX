/*  Dooyong boards. Ported from MAME src/mame/dooyong/dooyong.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria,
    Vas Crabb) and src/mame/dooyong/dooyong_tilemap.cpp (BSD-3-Clause, copyright-holders: Vas Crabb).
    The Last Day, Gulf Storm, Pollux: Z80 at 8 MHz, Z80 sound CPU with two YM2203 (their IRQs OR-ed).
    Blue Hawk, Flying Tiger, Sadari / Gun Dealer '94 / Primella: Z80 at 8 MHz, Z80 sound CPU with YM2151 + OKI6295.
    Super-X, R-Shark: 68000 at 8 MHz (IRQ 5 at line 248, 6 at line 120); Pop Bingo the same at 10 MHz.
    Video: ROM tilemaps (32x32 tiles, R-Shark / Super-X 16x16 with a colour ROM), a RAM text layer (8x8), 16x16
    sprites from a buffered RAM; a 512x256 screen, 384x240 visible (Primella: 384x256).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 60000
#define LINES 256
#define VBLANK_LINE 248
#define VBLANK_END 30            // (set_vblank_time 2500 us: about 38 lines from line 248, into the next frame)
#define VIS_X0 64
#define VIS_W 384

enum { M_LASTDAY, M_GULFSTRM, M_POLLUX, M_BLUEHAWK, M_FLYTIGER, M_PRIMELLA, M_RSHARK, M_SUPERX, M_POPBINGO };
enum { SND_LASTDAY, SND_POLLUX, SND_2151 };
enum { SPRITE_12BIT = 1, SPRITE_HEIGHT = 2, SPRITE_YSHIFT_BLUEHAWK = 4, SPRITE_YSHIFT_FLYTIGER = 8 };

// a ROM tilemap (dooyong_rom_tilemap_device / rshark_rom_tilemap_device)
typedef struct {
	rbx_gfx g;
	const uint8_t *tmap;             // the tile words (big-endian)
	uint32_t tmap_off, tmap_mask;    // in words
	const uint8_t *crom;             // rshark: the colour ROM (NULL: none)
	uint32_t crom_off, crom_mask;
	uint16_t colorbase, colors, codemask;
	uint8_t present, trans, rows, shift, cbcolor;
} romtm;

// ---- configuration (set at init) ----
static int s_m, s_68k, s_snd_map, s_two2203;
static uint32_t s_main_clock, s_snd_clock, s_ym_clock, s_oki_clock;
static int s_vis_y0, s_vis_h, s_pal_n, s_pal_555, s_banked_pal;
static int s_sprites;                 // 0 none, 1 the Z80 boards' list, 2 the 68000 boards'
static unsigned s_spr_ext;
static int s_tx_mode;                 // 0 none, 1 lastday lanes (low bytes then high bytes), 2 bluehawk (byte pairs)
static int s_tx_scrolly;
static uint16_t s_tx_colors, s_spr_colors, s_spr_base;
static uint32_t s_io;                 // 68000: the I/O block (0xc0000, Super-X 0x80000)
static uint32_t s_ram_base;           // 68000: the work RAM (0x40000, Super-X 0xd0000)
static romtm s_tm[4];                 // bg0, bg1, fg0, fg1
static rbx_gfx s_gtx, s_gspr;
static uint8_t *s_spr_opq;            // a sprite with a pixel other than pen 15
static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static int s_port[5];                 // Z80: DSWA, DSWB, P1, P2, SYSTEM; 68000: DSW, P1_P2, SYSTEM
static z80 s_main, s_snd;
static const uint8_t *s_mmap[256], *s_zmap[256];
static okim6295_t s_oki;
static int s_has_oki;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

// ---- state ----
static struct {
	uint8_t ram[0x2000];          // Z80 work RAM
	uint8_t spr[0x1000], sprbuf[0x1000];
	uint8_t tx[0x1000];           // the text layer's RAM as the CPU sees it
	uint8_t pal[0x1000];
	uint8_t zram[0x800];
	uint16_t wram[0x8000];        // 68000 work RAM (host words), the sprites at 0xd000
	uint16_t pal16[0x800];
	uint16_t sprbuf16[0x800];
	uint16_t dcregs[0x10];        // popbingo 0xdc000
	uint8_t tmreg[4][8];
	uint8_t bank, latch, flip, sprites_disabled, pal_bank, flytiger_pri, tx_pri, bg2_pri;
	int main_irq, ym_irq[2], snd_line, vblank;
	uint64_t main_frac, snd_frac, ym_frac;
	uint32_t oki_acc;
	int32_t oki_hold;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t pal[0x1000], tx[0x1000], spr[0x1000];
	uint16_t pal16[0x800], spr16[0x800];
	uint8_t reg[4][8];
	uint8_t flip, sprites_disabled, pal_bank, flytiger_pri, tx_pri, bg2_pri;
} *s_snap;
static uint8_t *s_pri;          // the priority buffer (VIS_W x 256)
static uint16_t *s_tmp[2];      // popbingo: its two background layers apart

static uint8_t z_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- sound ----
static void ym0_irq(int state)
{
	t->ym_irq[0] = state;
	t->snd_line = t->ym_irq[0] | t->ym_irq[1];
}
static void ym1_irq(int state)
{
	t->ym_irq[1] = state;
	t->snd_line = t->ym_irq[0] | t->ym_irq[1];
}
static uint8_t ym_port_a(void) { return 0; }   // (unk_r)

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (s_snd_map == SND_LASTDAY) {
		if (a < 0x8000) return a < s_zrom_size ? s_zrom[a] : 0;
		if (a >= 0xc000 && a < 0xc800) return t->zram[a - 0xc000];
		if (a == 0xc800) return t->latch;
		if (a >= 0xf000 && a <= 0xf003) return rbx_ym_read((a >> 1) & 1, a & 1);
		return 0;
	}
	if (a < 0xf000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0xf800) return t->zram[a - 0xf000];
	if (a == 0xf800) return t->latch;
	if (s_snd_map == SND_POLLUX) {
		if (a >= 0xf802 && a <= 0xf805) return rbx_ym_read((a - 0xf802) >> 1, a & 1);
	} else {
		if (a == 0xf808 || a == 0xf809) return rbx_ym_read(0, a & 1);
		if (a == 0xf80a) return oki_read(&s_oki);
	}
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_snd_map == SND_LASTDAY) {
		if (a >= 0xc000 && a < 0xc800) t->zram[a - 0xc000] = v;
		else if (a >= 0xf000 && a <= 0xf003) rbx_ym_write((a >> 1) & 1, a & 1, v);
		return;
	}
	if (a >= 0xf000 && a < 0xf800) t->zram[a - 0xf000] = v;
	else if (s_snd_map == SND_POLLUX) {
		if (a >= 0xf802 && a <= 0xf805) rbx_ym_write((a - 0xf802) >> 1, a & 1, v);
	} else {
		if (a == 0xf808 || a == 0xf809) rbx_ym_write(0, a & 1, v);
		else if (a == 0xf80a) oki_write(&s_oki, v);
	}
}

static void sound_line(void)
{
	static int32_t tmp[1024];
	const int cs = rbx_line_cycles(&t->snd_frac, s_snd_clock, FRAME_MHZ, LINES);
	z80_run(&s_snd, s_snd.cyc + (unsigned long)cs, &t->snd_line, 0);
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ym_frac, s_ym_clock, FRAME_MHZ, LINES);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	if (s_two2203)
		rbx_ym_advance(1, clocks, tmp, 1024);
	if (s_has_oki) {
		const uint32_t yr = rbx_ym_rate(0);
		for (int i = 0; i < n; i++) {
			t->oki_acc += s_oki.rate;
			while (t->oki_acc >= yr) {
				t->oki_acc -= yr;
				t->oki_hold = oki_sample(&s_oki);
			}
			s_mix[s_mix_n + i] += t->oki_hold;
		}
	}
	s_mix_n += n;
}

static void sound_frame_end(void)
{
	rbx_ym_async_take(0, s_mix, s_mix_n);
	if (s_two2203)
		rbx_ym_async_take(1, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

// ---- ROM tilemap control (dooyong_rom_tilemap_device::ctrl_w: the registers, read at drawing) ----
static void tm_ctrl(int i, uint32_t offset, uint8_t v) { t->tmreg[i][offset & 7] = v; }

// ---- Z80 main CPU ----
static void set_bank(uint8_t b)
{
	t->bank = b & 7;
	const uint8_t *p = s_rom + ((uint32_t)t->bank * 0x4000 % s_rom_size);
	for (int i = 0; i < 0x40; i++)
		s_mmap[0x80 + i] = p + i * 256;
}

static uint8_t port8(int i) { return (uint8_t)rbx_port_read(s_port[i]); }
static uint8_t sys_vblank(void)   // gulfstrm / pollux: SYSTEM bit 4 is the vblank line (active low: 0 in vblank)
{
	return (uint8_t)((port8(4) & ~0x10) | (t->vblank ? 0 : 0x10));
}

static void pollux_ctrl(uint8_t v)
{
	t->flip = v & 1;
	if (s_banked_pal)
		t->pal_bank = (v >> 1) & 1;
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_rom[a];
	if (a < 0xc000) return s_mmap[a >> 8][a & 0xff];
	switch (s_m) {
	case M_LASTDAY:
		if (a >= 0xc010 && a <= 0xc014) {
			static const int map[5] = { 4, 2, 3, 0, 1 };
			return port8(map[a - 0xc010]);
		}
		if (a >= 0xc800 && a < 0xd000) return t->pal[a - 0xc800];
		if (a >= 0xd000 && a < 0xe000) return t->tx[a - 0xd000];
		if (a >= 0xe000 && a < 0xf000) return t->ram[a - 0xe000];
		if (a >= 0xf000) return t->spr[a - 0xf000];
		return 0;
	case M_GULFSTRM:
	case M_POLLUX:
		if (a < 0xd000) return t->ram[a - 0xc000];
		if (a < 0xe000) return t->spr[a - 0xd000];
		if (a < 0xf000) return t->tx[a - 0xe000];
		if (a == 0xf000) return port8(0);
		if (a == 0xf001) return port8(1);
		if (a == 0xf002) return port8(s_m == M_POLLUX ? 2 : 3);
		if (a == 0xf003) return port8(s_m == M_POLLUX ? 3 : 2);
		if (a == 0xf004) return sys_vblank();
		if (a >= 0xf800) return t->pal[(a - 0xf800) | (t->pal_bank ? 0x800 : 0)];
		return 0;
	case M_BLUEHAWK:
		if (a >= 0xc000 && a <= 0xc004) return port8(a - 0xc000);
		if (a >= 0xc800 && a < 0xd000) return t->pal[a - 0xc800];
		if (a >= 0xd000 && a < 0xe000) return t->tx[a - 0xd000];
		if (a >= 0xe000 && a < 0xf000) return t->spr[a - 0xe000];
		if (a >= 0xf000) return t->ram[a - 0xf000];
		return 0;
	case M_FLYTIGER:
		if (a < 0xd000) return t->spr[a - 0xc000];
		if (a < 0xe000) return t->ram[a - 0xd000];
		if (a == 0xe000) return port8(2);
		if (a == 0xe002) return port8(3);
		if (a == 0xe004) return port8(4);
		if (a == 0xe006) return port8(0);
		if (a == 0xe008) return port8(1);
		if (a >= 0xe800 && a < 0xf000) return t->pal[(a - 0xe800) | (t->pal_bank ? 0x800 : 0)];
		if (a >= 0xf000) return t->tx[a - 0xf000];
		return 0;
	case M_PRIMELLA:
		if (a < 0xd000) return t->ram[a - 0xc000];
		if (a < 0xd400) return t->ram[0x1000 + a - 0xd000];
		if (a >= 0xe000 && a < 0xf000) return t->tx[a - 0xe000];
		if (a == 0xf800) return port8(0);
		if (a == 0xf810) return port8(1);
		if (a == 0xf820) return port8(2);
		if (a == 0xf830) return port8(3);
		if (a == 0xf840) return port8(4);
		return 0;   // (the palette is write only)
	}
	return 0;
}

static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	switch (s_m) {
	case M_LASTDAY:
		if (a < 0xc008) tm_ctrl(0, a, v);
		else if (a < 0xc010) tm_ctrl(2, a, v);
		else if (a == 0xc010) {   // lastday_ctrl_w
			t->sprites_disabled = (v >> 4) & 1;
			t->flip = (v >> 6) & 1;
		} else if (a == 0xc011) set_bank(v);
		else if (a == 0xc012) t->latch = v;
		else if (a >= 0xc800 && a < 0xd000) t->pal[a - 0xc800] = v;
		else if (a >= 0xd000 && a < 0xe000) t->tx[a - 0xd000] = v;
		else if (a >= 0xe000 && a < 0xf000) t->ram[a - 0xe000] = v;
		else if (a >= 0xf000) t->spr[a - 0xf000] = v;
		return;
	case M_GULFSTRM:
	case M_POLLUX:
		if (a < 0xd000) t->ram[a - 0xc000] = v;
		else if (a < 0xe000) t->spr[a - 0xd000] = v;
		else if (a < 0xf000) t->tx[a - 0xe000] = v;
		else if (a == 0xf000) set_bank(v);
		else if (a == 0xf008) pollux_ctrl(v);
		else if (a == 0xf010) t->latch = v;
		else if (a >= 0xf018 && a < 0xf020) tm_ctrl(0, a, v);
		else if (a >= 0xf020 && a < 0xf028) tm_ctrl(2, a, v);
		else if (a >= 0xf800) t->pal[(a - 0xf800) | (t->pal_bank ? 0x800 : 0)] = v;
		return;
	case M_BLUEHAWK:
		if (a == 0xc000) t->flip = v != 0;
		else if (a == 0xc008) set_bank(v);
		else if (a == 0xc010) t->latch = v;
		else if (a >= 0xc018 && a < 0xc020) tm_ctrl(3, a, v);
		else if (a >= 0xc040 && a < 0xc048) tm_ctrl(0, a, v);
		else if (a >= 0xc048 && a < 0xc050) tm_ctrl(2, a, v);
		else if (a >= 0xc800 && a < 0xd000) t->pal[a - 0xc800] = v;
		else if (a >= 0xd000 && a < 0xe000) t->tx[a - 0xd000] = v;
		else if (a >= 0xe000 && a < 0xf000) t->spr[a - 0xe000] = v;
		else if (a >= 0xf000) t->ram[a - 0xf000] = v;
		return;
	case M_FLYTIGER:
		if (a < 0xd000) t->spr[a - 0xc000] = v;
		else if (a < 0xe000) t->ram[a - 0xd000] = v;
		else if (a == 0xe000) set_bank(v);
		else if (a == 0xe010) {   // flytiger_ctrl_w
			t->flip = v & 1;
			t->pal_bank = (v >> 3) & 1;
			t->flytiger_pri = (v >> 4) & 1;
		} else if (a == 0xe020) t->latch = v;
		else if (a >= 0xe030 && a < 0xe038) tm_ctrl(0, a, v);
		else if (a >= 0xe040 && a < 0xe048) tm_ctrl(2, a, v);
		else if (a >= 0xe800 && a < 0xf000) t->pal[(a - 0xe800) | (t->pal_bank ? 0x800 : 0)] = v;
		else if (a >= 0xf000) t->tx[a - 0xf000] = v;
		return;
	case M_PRIMELLA:
		if (a < 0xd000) t->ram[a - 0xc000] = v;
		else if (a < 0xd400) t->ram[0x1000 + a - 0xd000] = v;
		else if (a >= 0xe000 && a < 0xf000) t->tx[a - 0xe000] = v;
		else if (a >= 0xf000 && a < 0xf800) t->pal[a - 0xf000] = v;
		else if (a == 0xf800) {   // primella_ctrl_w
			set_bank(v);
			t->tx_pri = (v >> 3) & 1;
			t->flip = (v >> 4) & 1;
		} else if (a == 0xf810) t->latch = v;
		else if (a >= 0xfc00 && a < 0xfc08) tm_ctrl(0, a, v);
		else if (a >= 0xfc08 && a < 0xfc10) tm_ctrl(2, a, v);
		return;
	}
}

// ---- 68000 main CPU ----
static uint16_t m_read16(uint32_t a)
{
	a &= 0xffffe;
	if (a == s_io + 2) return (uint16_t)rbx_port_read(s_port[0]);
	if (a == s_io + 4) return (uint16_t)rbx_port_read(s_port[1]);
	if (a == s_io + 6) return (uint16_t)rbx_port_read(s_port[2]);
	if (s_m == M_POPBINGO && a >= 0xdc000 && a < 0xdc020) return t->dcregs[(a >> 1) & 0xf];
	return 0;
}
static uint8_t m_read8(uint32_t a)
{
	const uint16_t v = m_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void m_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffe;
	if (a >= s_io + 0x8000 && a < s_io + 0x9000) {
		uint16_t *p = &t->pal16[(a >> 1) & 0x7ff];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (s_m == M_POPBINGO && a >= 0xdc000 && a < 0xdc020) {
		uint16_t *p = &t->dcregs[(a >> 1) & 0xf];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (!(mask & 0x00ff))
		return;   // (the byte devices are on the low lane)
	const uint8_t b = (uint8_t)v;
	if (a == s_io + 0x12) t->latch = b;
	else if (a == s_io + 0x14) {   // dooyong_68k_state::ctrl_w
		t->flip = b & 1;
		t->bg2_pri = (b >> 4) & 1;
	} else if (a >= s_io + 0x4000 && a < s_io + 0x4020)
		tm_ctrl((a & 0x10) ? 1 : 0, (a >> 1) & 7, b);
	else if (s_m != M_POPBINGO && a >= s_io + 0xc000 && a < s_io + 0xc020)
		tm_ctrl((a & 0x10) ? 3 : 2, (a >> 1) & 7, b);
}
static void m_write16(uint32_t a, uint16_t v) { m_write16m(a, v, 0xffff); }
static void m_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	m_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static inline uint32_t pal5(uint32_t v) { return (v << 3) | (v >> 2); }

// a ROM tilemap into the bitmap: pri OR-ed into the priority buffer where drawn; raw: the pens alone
static void draw_rom(const romtm *L, const uint8_t *reg, uint32_t pbank, uint8_t pri, uint16_t *bm, int raw)
{
	if (!L->present || (reg[6] & 0x10))   // (bit 4: the layer off)
		return;
	const int sh = L->shift, w = 1 << sh;
	const uint32_t rows = L->rows, hmask = rows * (uint32_t)w - 1, px = (uint32_t)(w * w);
	const uint32_t adj = ((uint32_t)reg[1] * 256u) >> sh;
	const int mode = reg[6] & 0x20;
	const uint32_t sy = (uint32_t)(reg[3] | reg[4] << 8);
	for (int vy = 0; vy < s_vis_h; vy++) {
		const uint32_t ty = (uint32_t)(vy + s_vis_y0 + sy) & hmask;
		const uint32_t row = ty >> sh, py = ty & (uint32_t)(w - 1);
		uint16_t *d = bm + vy * VIS_W;
		uint8_t *p = s_pri + vy * VIS_W;
		int vx = 0;
		while (vx < VIS_W) {
			const uint32_t tx = (uint32_t)(vx + VIS_X0 + reg[0]) & 1023;
			int n = w - (int)(tx & (uint32_t)(w - 1));
			if (n > VIS_W - vx)
				n = VIS_W - vx;
			const uint32_t idx = (adj + (tx >> sh)) * rows + row;
			const uint16_t attr = rbx_be16(L->tmap + 2 * (L->tmap_off + (idx & L->tmap_mask)));
			uint32_t code, color;
			int fx, fy;
			if (mode) {   // lastday / gulfstrm / pollux / flytiger: cCCC CYXc cccc cccc
				code = (uint32_t)((attr >> 15) << 9 | (attr & 0x1ff));
				color = (attr >> 11) & 15;
				fx = (attr >> 9) & 1;
				fy = (attr >> 10) & 1;
			} else {      // bluehawk / primella / popbingo / rshark: YX.. code (the tile callbacks)
				code = attr & L->codemask;
				color = L->cbcolor ? (uint32_t)(attr >> 10) & 15 : 0;
				fx = (attr >> 14) & 1;
				fy = attr >> 15;
			}
			color |= pbank;
			if (L->crom)
				color = pbank | (L->crom[L->crom_off + (idx & L->crom_mask)] & 15);
			const uint16_t base = raw ? 0 : (uint16_t)(L->colorbase + 16 * (color % L->colors));
			const uint8_t *src = L->g.pix + rbx_wrap(code, L->g.count) * px + (fy ? (uint32_t)w - 1 - py : py) * (uint32_t)w;
			int sx = (int)(tx & (uint32_t)(w - 1));
			if (fx) {
				for (int i = 0; i < n; i++) {
					const uint8_t c = src[w - 1 - sx - i];
					if (L->trans && c == 15)
						continue;
					d[vx + i] = (uint16_t)(base + c);
					p[vx + i] |= pri;
				}
			} else {
				for (int i = 0; i < n; i++) {
					const uint8_t c = src[sx + i];
					if (L->trans && c == 15)
						continue;
					d[vx + i] = (uint16_t)(base + c);
					p[vx + i] |= pri;
				}
			}
			vx += n;
		}
	}
}

// the RAM text layer: 64 x 32 of 8x8 (TILEMAP_SCAN_COLS), pen 15 clear
static void draw_tx(uint32_t pbank, uint8_t pri, int scrolly)
{
	const uint8_t *ram = s_snap->tx;
	for (int vy = 0; vy < s_vis_h; vy++) {
		const uint32_t ty = (uint32_t)(vy + s_vis_y0 + scrolly) & 255;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		uint8_t *p = s_pri + vy * VIS_W;
		for (int vx = 0; vx < VIS_W; vx += 8) {
			const uint32_t tx = (uint32_t)(vx + VIS_X0);
			const uint32_t idx = (tx >> 3) * 32 + (ty >> 3);
			const uint16_t attr = s_tx_mode == 1 ? (uint16_t)(ram[idx] | ram[0x800 + idx] << 8)
			                                     : (uint16_t)(ram[2 * idx] | ram[2 * idx + 1] << 8);
			const uint32_t color = pbank | (uint32_t)(attr >> 12);
			const uint16_t base = (uint16_t)(16 * (color % s_tx_colors));
			const uint8_t *src = s_gtx.pix + rbx_wrap(attr & 0xfffu, s_gtx.count) * 64 + (ty & 7) * 8;
			for (int i = 0; i < 8; i++) {
				const uint8_t c = src[i];
				if (c != 15) {
					d[vx + i] = (uint16_t)(base + c);
					p[vx + i] |= pri;
				}
			}
		}
	}
}

// MAME prio_transpen with pen 15 clear (visible-area coordinates)
static void spr_blit(uint32_t code, uint16_t base, int fx, int fy, int sx, int sy, uint32_t pmask)
{
	code = rbx_wrap(code, s_gspr.count);
	if (!s_spr_opq[code])
		return;
	pmask |= 1u << 31;
	int x0 = sx < 0 ? -sx : 0, x1 = sx + 16 > VIS_W ? VIS_W - sx : 16;
	int y0 = sy < 0 ? -sy : 0, y1 = sy + 16 > s_vis_h ? s_vis_h - sy : 16;
	if (x0 >= x1 || y0 >= y1)
		return;
	const uint8_t *g = s_gspr.pix + code * 256;
	for (int y = y0; y < y1; y++) {
		const uint8_t *row = g + (fy ? 15 - y : y) * 16;
		uint16_t *d = rbx_video.bitmap + (sy + y) * rbx_video.pitch + sx;
		uint8_t *p = s_pri + (sy + y) * VIS_W + sx;
		for (int x = x0; x < x1; x++) {
			const uint8_t c = row[fx ? 15 - x : x];
			if (c == 15)
				continue;
			if (!((1u << (p[x] & 31)) & pmask))
				d[x] = (uint16_t)(base + c);
			p[x] = 31;
		}
	}
}

// dooyong_z80_state::draw_sprites
static void draw_sprites_z80(void)
{
	const uint8_t *spr = s_snap->spr;
	const unsigned ext = s_spr_ext;
	for (int offs = 0; offs < 0x1000; offs += 32) {
		const uint8_t *s = spr + offs;
		int sx = s[3] | ((s[1] & 0x10) << 4);
		int sy = s[2];
		uint32_t code = (uint32_t)(s[0] | ((s[1] & 0xe0) << 3));
		uint32_t color = s[1] & 0x0f;
		const uint32_t pmask = (color == 0 || color == 15) ? 0xfc : 0xf0;
		int fx = 0, fy = 0, height = 0;
		if (ext) {
			const uint8_t e = s[0x1c];
			if (ext & SPRITE_12BIT)
				code |= (uint32_t)(e & 1) << 11;
			if (ext & SPRITE_HEIGHT) {
				height = (e & 0x70) >> 4;
				code &= ~(uint32_t)height;
				fx = (e >> 3) & 1;
				fy = (e >> 2) & 1;
			}
			if (ext & SPRITE_YSHIFT_BLUEHAWK)
				sy += 6 - ((~e & 0x02) << 7);
			if (ext & SPRITE_YSHIFT_FLYTIGER)
				sy -= (e & 0x02) << 7;
		}
		color |= (uint32_t)s_snap->pal_bank << 6;
		const uint16_t base = (uint16_t)(s_spr_base + 16 * (color % s_spr_colors));
		for (int y = 0; y <= height; y++)
			spr_blit(code + (uint32_t)y, base, fx, fy, sx - VIS_X0, sy + 16 * (fy ? height - y : y) - s_vis_y0, pmask);
	}
}

// dooyong_68k_state::draw_sprites
static void draw_sprites_68k(void)
{
	const uint16_t *spr = s_snap->spr16;
	for (int offs = 0x800 - 8; offs >= 0; offs -= 8) {
		const uint16_t *s = spr + offs;
		if (!(s[0] & 1))
			continue;
		uint32_t code = s[3];
		const uint32_t color = s[7] & 0x0f;
		const uint32_t pmask = 0xf0f0 | ((color == 0 || color == 15) ? 0xcccc : 0);
		const int width = s[1] & 0x0f, height = (s[1] & 0xf0) >> 4;
		const int sx = s[4] & 0x1ff;
		int sy = s[6] & 0x1ff;
		if (sy & 0x100)
			sy -= 0x200;
		for (int y = 0; y <= height; y++)
			for (int x = 0; x <= width; x++)
				spr_blit(code++, (uint16_t)(color * 16), 0, 0, sx + 16 * x - VIS_X0, sy + 16 * y - s_vis_y0, pmask);
	}
}

static void flip_bitmap(void)   // the flipped screen: the visible area mirrored both ways
{
	for (int y = 0; y < s_vis_h / 2; y++) {
		uint16_t *a = rbx_video.bitmap + y * rbx_video.pitch, *b = rbx_video.bitmap + (s_vis_h - 1 - y) * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t v = a[x];
			a[x] = b[VIS_W - 1 - x];
			b[VIS_W - 1 - x] = v;
		}
	}
}

static void dy_render(void)
{
	uint32_t *pal = rbx_video.palette;
	if (s_68k) {
		for (int i = 0; i < s_pal_n; i++) {
			const uint32_t e = s_snap->pal16[i];
			pal[i] = pal5((e >> 10) & 31) << 16 | pal5((e >> 5) & 31) << 8 | pal5(e & 31);
		}
	} else {
		for (int i = 0; i < s_pal_n; i++) {
			const uint32_t e = (uint32_t)(s_snap->pal[2 * i] | s_snap->pal[2 * i + 1] << 8);
			if (s_pal_555)
				pal[i] = pal5((e >> 10) & 31) << 16 | pal5((e >> 5) & 31) << 8 | pal5(e & 31);
			else   // xBGR_444
				pal[i] = ((e & 15) * 17) << 16 | (((e >> 4) & 15) * 17) << 8 | ((e >> 8) & 15) * 17;
		}
	}
	pal[s_pal_n] = 0;   // (the black pen)
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < s_vis_h; y++) {
		uint16_t *d = bm + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = (uint16_t)s_pal_n;
	}
	memset(s_pri, 0, (size_t)VIS_W * (size_t)s_vis_h);
	const uint32_t pb = (uint32_t)s_snap->pal_bank << 6;
	const uint8_t (*reg)[8] = s_snap->reg;
	switch (s_m) {
	case M_LASTDAY:
	case M_GULFSTRM:
	case M_POLLUX:
		draw_rom(&s_tm[0], reg[0], pb, 1, bm, 0);
		draw_rom(&s_tm[2], reg[2], pb, 2, bm, 0);
		draw_tx(pb, 4, s_tx_scrolly);
		if (!(s_m == M_LASTDAY && s_snap->sprites_disabled))
			draw_sprites_z80();
		break;
	case M_FLYTIGER:
		if (s_snap->flytiger_pri) {
			draw_rom(&s_tm[2], reg[2], pb, 1, bm, 0);
			draw_rom(&s_tm[0], reg[0], pb, 2, bm, 0);
		} else {
			draw_rom(&s_tm[0], reg[0], pb, 1, bm, 0);
			draw_rom(&s_tm[2], reg[2], pb, 2, bm, 0);
		}
		draw_tx(pb, 4, 0);
		draw_sprites_z80();
		break;
	case M_BLUEHAWK:
		draw_rom(&s_tm[0], reg[0], 0, 1, bm, 0);
		draw_rom(&s_tm[2], reg[2], 0, 2, bm, 0);
		draw_rom(&s_tm[3], reg[3], 0, 4, bm, 0);
		draw_tx(0, 4, 0);
		draw_sprites_z80();
		break;
	case M_PRIMELLA:
		draw_rom(&s_tm[0], reg[0], 0, 0, bm, 0);
		if (s_snap->tx_pri)
			draw_tx(0, 0, 0);
		draw_rom(&s_tm[2], reg[2], 0, 0, bm, 0);
		if (!s_snap->tx_pri)
			draw_tx(0, 0, 0);
		break;
	case M_RSHARK:
	case M_SUPERX:
		draw_rom(&s_tm[0], reg[0], 0, 1, bm, 0);
		draw_rom(&s_tm[1], reg[1], 0, s_snap->bg2_pri ? 2 : 1, bm, 0);
		draw_rom(&s_tm[2], reg[2], 0, 2, bm, 0);
		draw_rom(&s_tm[3], reg[3], 0, 2, bm, 0);
		draw_sprites_68k();
		break;
	case M_POPBINGO: {
		const size_t n = (size_t)VIS_W * (size_t)s_vis_h;
		memset(s_tmp[0], 0, n * sizeof(uint16_t));
		memset(s_tmp[1], 0, n * sizeof(uint16_t));
		draw_rom(&s_tm[0], reg[0], 0, 1, s_tmp[0], 1);
		draw_rom(&s_tm[1], reg[1], 0, 1, s_tmp[1], 1);
		for (int y = 0; y < s_vis_h; y++) {
			uint16_t *d = bm + y * rbx_video.pitch;
			const uint16_t *a = s_tmp[0] + y * VIS_W, *b = s_tmp[1] + y * VIS_W;
			for (int x = 0; x < VIS_W; x++)
				d[x] = (uint16_t)(0x100u | (uint32_t)(a[x] & 15) << 4 | (b[x] & 15));
		}
		draw_sprites_68k();
		break;
	}
	}
	if (s_snap->flip)
		flip_bitmap();
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	if (s_68k) {
		memcpy(s_snap->pal16, t->pal16, sizeof(t->pal16));
		memcpy(s_snap->spr16, t->sprbuf16, sizeof(t->sprbuf16));
	} else {
		memcpy(s_snap->pal, t->pal, sizeof(t->pal));
		memcpy(s_snap->tx, t->tx, sizeof(t->tx));
		memcpy(s_snap->spr, t->sprbuf, sizeof(t->sprbuf));
	}
	memcpy(s_snap->reg, t->tmreg, sizeof(t->tmreg));
	s_snap->flip = t->flip;
	s_snap->sprites_disabled = t->sprites_disabled;
	s_snap->pal_bank = t->pal_bank;
	s_snap->flytiger_pri = t->flytiger_pri;
	s_snap->tx_pri = t->tx_pri;
	s_snap->bg2_pri = t->bg2_pri;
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

static void dy_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	if (s_68k) {
		m68k_bus_irq_reset();
		m68k_pulse_reset();
	} else {
		set_bank(0);
		z_setup(&s_main, main_read, main_write, s_mmap);
		s_main.int_data = 0xff;
	}
	z_setup(&s_snd, snd_read, snd_write, s_zmap);
	rbx_ym_reset(0);
	if (s_two2203)
		rbx_ym_reset(1);
	if (s_has_oki)
		oki_reset(&s_oki);
	s_mix_n = 0;
}

static void dy_exit(void);

static int gfx_fail(const rbx_game *g)
{
	rbx_fail("%s: out of memory (graphics)", g->set);
	dy_exit();
	return -1;
}

// layouts (MAME dooyong.cpp): lastday_charlayout, gfx_8x8x4_packed_msb, tilelayout (32x32), spritelayout (16x16),
// gfx_8x8x4_col_2x2_group_packed_msb
static uint32_t l_x32[32], l_y32[32], l_x16[16], l_y16[16], l_xc[16], l_yc[16], l_x8[8], l_y8[8], l_xl[8], l_yl[8];
static const uint32_t l_p4[4] = { 0, 4, 8, 12 }, l_p1[4] = { 0, 1, 2, 3 };
static void init_layouts(void)
{
	for (int k = 0; k < 4; k++)
		for (int i = 0; i < 4; i++) {
			l_x32[8 * k + i] = (uint32_t)(k * 1024 + i);
			l_x32[8 * k + 4 + i] = (uint32_t)(k * 1024 + 16 + i);
		}
	for (int i = 0; i < 32; i++)
		l_y32[i] = (uint32_t)i * 32;
	for (int i = 0; i < 4; i++) {
		l_x16[i] = (uint32_t)i;
		l_x16[4 + i] = (uint32_t)(16 + i);
		l_x16[8 + i] = (uint32_t)(512 + i);
		l_x16[12 + i] = (uint32_t)(528 + i);
		l_xl[i] = (uint32_t)i;
		l_xl[4 + i] = (uint32_t)(8 + i);
	}
	for (int i = 0; i < 16; i++)
		l_y16[i] = (uint32_t)i * 32;
	for (int i = 0; i < 8; i++) {
		l_xc[i] = (uint32_t)i * 4;
		l_xc[8 + i] = (uint32_t)(512 + i * 4);
		l_yc[i] = (uint32_t)i * 32;
		l_yc[8 + i] = (uint32_t)(256 + i * 32);
		l_x8[i] = (uint32_t)i * 4;
		l_y8[i] = (uint32_t)i * 32;
		l_yl[i] = (uint32_t)i * 16;
	}
}

// a ROM tilemap: its tiles decoded from region gname, its words from region tname at word offset off (< 0: from the
// end), len words (< 0: the whole region)
static int tm_setup(romtm *L, const char *gname, int tile16, uint16_t colorbase, uint16_t colors, int trans,
                    const char *tname, int32_t off, int32_t len, uint16_t codemask, int cbcolor)
{
	uint32_t gs, ts;
	const uint8_t *gr = rbx_region(gname, &gs), *tr = rbx_region(tname, &ts);
	if (!gr || !tr)
		return 1;
	const rbx_gfx_layout l32 = { 32, 32, 4, l_p4, l_x32, l_y32, 32 * 32 * 4 };
	const rbx_gfx_layout l16 = { 16, 16, 4, l_p4, l_x16, l_y16, 128 * 8 };
	if (rbx_gfx_decode(&L->g, tile16 ? &l16 : &l32, gr, gs))
		return 2;
	const uint32_t words = ts / 2;
	L->tmap = tr;
	L->tmap_off = off < 0 ? (uint32_t)((int32_t)words + off) : (uint32_t)off;
	L->tmap_mask = (len < 0 ? words : (uint32_t)len) - 1;
	L->colorbase = colorbase;
	L->colors = colors;
	L->trans = (uint8_t)trans;
	L->shift = tile16 ? 4 : 5;
	L->rows = tile16 ? 32 : 8;
	L->codemask = codemask;
	L->cbcolor = (uint8_t)cbcolor;
	L->present = 1;
	return 0;
}

static int dy_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	memset(s_tm, 0, sizeof(s_tm));
	memset(&s_gtx, 0, sizeof(s_gtx));
	memset(&s_gspr, 0, sizeof(s_gspr));
	const char *m = g->machine;
	s_m = !strcmp(m, "lastday") ? M_LASTDAY : !strcmp(m, "gulfstrm") ? M_GULFSTRM : !strcmp(m, "pollux") ? M_POLLUX :
	      !strcmp(m, "bluehawk") ? M_BLUEHAWK : !strcmp(m, "flytiger") ? M_FLYTIGER : !strcmp(m, "primella") ? M_PRIMELLA :
	      !strcmp(m, "rshark") ? M_RSHARK : !strcmp(m, "superx") ? M_SUPERX : M_POPBINGO;
	s_68k = s_m >= M_RSHARK;
	s_two2203 = s_m <= M_POLLUX;
	s_has_oki = !s_two2203;
	s_snd_map = s_m == M_LASTDAY || s_m == M_GULFSTRM ? SND_LASTDAY : s_m == M_POLLUX ? SND_POLLUX : SND_2151;
	s_main_clock = s_m == M_POPBINGO ? 10000000 : 8000000;
	s_snd_clock = s_m == M_GULFSTRM ? 8000000 : 4000000;
	s_ym_clock = s_m == M_LASTDAY ? 4000000 : s_two2203 ? 1500000 :
	             (s_m == M_BLUEHAWK || s_m == M_FLYTIGER) ? 3579545 : 4000000;
	s_oki_clock = 1000000;
	s_vis_y0 = s_m == M_PRIMELLA ? 0 : 8;
	s_vis_h = s_m == M_PRIMELLA ? 256 : 240;
	s_pal_n = (s_m == M_POLLUX || s_m == M_FLYTIGER || s_68k) ? 2048 : 1024;
	s_pal_555 = s_m != M_LASTDAY;
	s_banked_pal = s_m == M_POLLUX || s_m == M_FLYTIGER;
	s_sprites = s_m == M_PRIMELLA ? 0 : s_68k ? 2 : 1;
	s_spr_ext = s_m == M_GULFSTRM ? SPRITE_12BIT : s_m == M_POLLUX ? SPRITE_12BIT | SPRITE_HEIGHT :
	            s_m == M_FLYTIGER ? SPRITE_12BIT | SPRITE_HEIGHT | SPRITE_YSHIFT_FLYTIGER :
	            s_m == M_BLUEHAWK ? SPRITE_12BIT | SPRITE_HEIGHT | SPRITE_YSHIFT_BLUEHAWK : 0;
	s_tx_mode = s_68k ? 0 : (s_m == M_BLUEHAWK || s_m == M_PRIMELLA) ? 2 : 1;
	s_tx_scrolly = (s_m == M_LASTDAY || s_m == M_GULFSTRM) ? 8 : 0;
	s_tx_colors = s_banked_pal ? 80 : 16;
	s_spr_colors = s_banked_pal ? 80 : 16;
	s_spr_base = s_68k ? 0 : 256;
	s_io = s_m == M_SUPERX ? 0x80000 : 0xc0000;
	s_ram_base = s_m == M_SUPERX ? 0xd0000 : 0x40000;

	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	if (!s_rom || s_rom_size < (s_68k ? 0x40000u : 0x8000u) || !s_zrom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	init_layouts();
	int rc = 0;
	switch (s_m) {
	case M_LASTDAY:
	case M_GULFSTRM:
	case M_POLLUX: {
		const uint16_t c = s_m == M_POLLUX ? 80 : 16;
		rc |= tm_setup(&s_tm[0], "bg0", 0, 768, c, 0, "bg0_tmap", 0, -1, 0x3ff, 1);
		rc |= tm_setup(&s_tm[2], "fg0", 0, 512, c, 1, "fg0_tmap", 0, -1, 0x3ff, 1);
		break;
	}
	case M_BLUEHAWK:
		rc |= tm_setup(&s_tm[0], "bg0", 0, 768, 16, 0, "bg0", 0x3c000, 0x4000, 0x3ff, 1);
		rc |= tm_setup(&s_tm[2], "fg0", 0, 512, 16, 1, "fg0", 0x3c000, 0x4000, 0x3ff, 1);
		rc |= tm_setup(&s_tm[3], "fg1", 0, 0, 16, 1, "fg1", 0x1c000, 0x4000, 0x3ff, 1);
		break;
	case M_FLYTIGER:
		rc |= tm_setup(&s_tm[0], "bg0", 0, 768, 80, 1, "bg0", 0x3c000, 0x4000, 0x3ff, 1);
		rc |= tm_setup(&s_tm[2], "fg0", 0, 512, 96, 1, "fg0", 0x3c000, 0x4000, 0x3ff, 1);
		break;
	case M_PRIMELLA:
		rc |= tm_setup(&s_tm[0], "bg0", 0, 768, 16, 0, "bg0", -0x4000, 0x4000, 0x3ff, 1);
		rc |= tm_setup(&s_tm[2], "fg0", 0, 512, 16, 1, "fg0", -0x4000, 0x4000, 0x3ff, 1);
		break;
	case M_RSHARK:
	case M_SUPERX: {
		static const char *const gn[4] = { "bg0", "bg1", "fg0", "fg1" };
		static const uint16_t cb[4] = { 1024, 768, 512, 256 };
		static const uint32_t co[4] = { 0x60000, 0x40000, 0x20000, 0 };
		uint32_t cs;
		const uint8_t *crom = rbx_region("tmap_hi", &cs);
		if (!crom)
			rc |= 1;
		for (int i = 0; i < 4 && crom; i++) {
			rc |= tm_setup(&s_tm[i], gn[i], 1, cb[i], 16, i != 0, gn[i], 0, 0x20000, 0x1fff, 0);
			s_tm[i].crom = crom;
			s_tm[i].crom_off = co[i];
			s_tm[i].crom_mask = 0x20000 - 1;
		}
		break;
	}
	case M_POPBINGO:
		rc |= tm_setup(&s_tm[0], "bg0", 0, 0, 1, 0, "bg0", 0, 0x4000, 0x7ff, 0);
		rc |= tm_setup(&s_tm[1], "bg1", 0, 0, 1, 0, "bg1", 0, 0x4000, 0x7ff, 0);
		break;
	}
	if (rc & 1) {
		rbx_fail("%s: ROM regions missing", g->set);
		dy_exit();
		return -1;
	}
	if (rc)
		return gfx_fail(g);
	if (s_tx_mode) {
		uint32_t ts;
		const uint8_t *tr = rbx_region("tx", &ts);
		if (!tr) {
			rbx_fail("%s: ROM regions missing", g->set);
			dy_exit();
			return -1;
		}
		if (s_tx_mode == 1) {   // lastday_charlayout: RGN_FRAC(1,2)
			const uint32_t half = ts / 2 * 8;
			const uint32_t pl[4] = { 0, 4, half, half + 4 };
			const rbx_gfx_layout l = { 8, 8, 4, pl, l_xl, l_yl, 128 };
			if (rbx_gfx_decode(&s_gtx, &l, tr, ts / 2))
				return gfx_fail(g);
		} else {                // gfx_8x8x4_packed_msb
			const rbx_gfx_layout l = { 8, 8, 4, l_p1, l_x8, l_y8, 256 };
			if (rbx_gfx_decode(&s_gtx, &l, tr, ts))
				return gfx_fail(g);
		}
	}
	if (s_sprites) {
		uint32_t ss;
		const uint8_t *sr = rbx_region("sprite", &ss);
		if (!sr) {
			rbx_fail("%s: ROM regions missing", g->set);
			dy_exit();
			return -1;
		}
		const rbx_gfx_layout ls = { 16, 16, 4, l_p4, l_x16, l_y16, 128 * 8 };
		const rbx_gfx_layout lc = { 16, 16, 4, l_p1, l_xc, l_yc, 128 * 8 };
		if (rbx_gfx_decode(&s_gspr, s_68k ? &lc : &ls, sr, ss))
			return gfx_fail(g);
		s_spr_opq = (uint8_t *)malloc(s_gspr.count);
		if (!s_spr_opq)
			return gfx_fail(g);
		for (uint32_t c = 0; c < s_gspr.count; c++) {
			const uint8_t *p = s_gspr.pix + c * 256;
			int any = 0;
			for (int i = 0; i < 256 && !any; i++)
				any = p[i] != 15;
			s_spr_opq[c] = (uint8_t)any;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	s_pri = (uint8_t *)calloc((size_t)VIS_W * 256, 1);
	if (s_m == M_POPBINGO) {
		s_tmp[0] = (uint16_t *)calloc((size_t)VIS_W * 256, sizeof(uint16_t));
		s_tmp[1] = (uint16_t *)calloc((size_t)VIS_W * 256, sizeof(uint16_t));
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.clock = s_ym_clock;
	if (s_two2203) {
		yc.type = RBX_YM2203;
		yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 102;   // (0.40)
		yc.port_a_read = ym_port_a;
	} else {
		yc.type = RBX_YM2151;
		yc.gain[0] = yc.gain[1] = 90;   // (0.35 each side into the mono speaker)
	}
	yc.irq = ym0_irq;
	int yrc = !s_snap || !s_pri || (s_m == M_POPBINGO && (!s_tmp[0] || !s_tmp[1])) || rbx_ym_init(0, &yc) ||
	          rbx_ym_set_async(0, 1);
	if (!yrc && s_two2203) {
		yc.irq = ym1_irq;
		yrc = rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1);
	}
	if (yrc) {
		rbx_fail("%s: out of memory", g->set);
		dy_exit();
		return -1;
	}
	if (s_has_oki) {
		uint32_t os;
		const uint8_t *orom = rbx_region("oki", &os);
		if (!orom) {
			rbx_fail("%s: ROM regions missing", g->set);
			dy_exit();
			return -1;
		}
		oki_init(&s_oki, s_oki_clock, 1, orom, os, 108);   // (0.42)
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, s_vis_h, s_pal_n + 1)) {
		rbx_fail("%s: out of memory", g->set);
		dy_exit();
		return -1;
	}
	memset(s_zmap, 0, sizeof(s_zmap));
	{	// the sound CPU's ROM and RAM read directly
		const uint32_t rom_end = s_snd_map == SND_LASTDAY ? 0x8000 : 0xf000;
		for (uint32_t p = 0; p * 256 < rom_end && p * 256 + 256 <= s_zrom_size; p++)
			s_zmap[p] = s_zrom + p * 256;
		const uint32_t ram = s_snd_map == SND_LASTDAY ? 0xc000 : 0xf000;
		for (uint32_t p = 0; p < 8; p++)
			s_zmap[(ram >> 8) + p] = t->zram + p * 256;
	}
	if (s_68k) {
		static const char *const names[3] = { "DSW", "P1_P2", "SYSTEM" };
		for (int i = 0; i < 3; i++)
			s_port[i] = rbx_port_find(names[i]);
		m68k_bus_swap16(s_rom, s_rom_size);
		m68k_init();
		m68k_set_cpu_type(M68K_CPU_TYPE_68000);
		m68k_set_mame_timing(1);
		m68k_bus_reset_map();
		for (uint32_t mir = 0; mir < 0x1000000; mir += 0x100000) {   // (global_mask(0xfffff))
			m68k_bus_map(mir, mir + 0x3ffff, s_rom, 0x40000, 1, 0);
			m68k_bus_map(mir + s_ram_base, mir + s_ram_base + 0xffff, t->wram, sizeof(t->wram), 1, 1);
		}
		m68k_bus.read8 = m_read8;
		m68k_bus.read16 = m_read16;
		m68k_bus.write8 = m_write8;
		m68k_bus.write16 = m_write16;
	} else {
		static const char *const names[5] = { "DSWA", "DSWB", "P1", "P2", "SYSTEM" };
		for (int i = 0; i < 5; i++)
			s_port[i] = rbx_port_find(names[i]);
		memset(s_mmap, 0, sizeof(s_mmap));
		for (int p = 0; p < 0x80; p++)
			s_mmap[p] = s_rom + p * 256;
	}
	dy_reset();
	return 0;
}

static void dy_exit(void)
{
	rbx_video_wait_idle();
	if (s_68k)
		m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix);
	s_mix = NULL;
	for (int i = 0; i < 4; i++)
		rbx_gfx_free(&s_tm[i].g);
	memset(s_tm, 0, sizeof(s_tm));
	rbx_gfx_free(&s_gtx);
	rbx_gfx_free(&s_gspr);
	free(s_spr_opq);
	s_spr_opq = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_tmp[0]);
	free(s_tmp[1]);
	s_tmp[0] = s_tmp[1] = NULL;
	free(t);
	t = NULL;
}

static void dy_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			// (the buffered sprite RAM copied at the vblank, before the frame is drawn)
			if (s_68k)
				memcpy(t->sprbuf16, t->wram + 0xd000 / 2, sizeof(t->sprbuf16));
			else if (s_sprites)
				memcpy(t->sprbuf, t->spr, sizeof(t->sprbuf));
			vblank_capture();
			t->vblank = 1;
			if (s_68k)
				m68k_bus_hold_irq(5);
			else
				t->main_irq = 1;   // (irq0_line_hold)
		} else if (line == VBLANK_END)
			t->vblank = 0;
		if (s_68k && line == 120)
			m68k_bus_hold_irq(6);
		const int cm = rbx_line_cycles(&t->main_frac, s_main_clock, FRAME_MHZ, LINES);
		if (s_68k)
			m68k_execute(cm);
		else
			z80_run(&s_main, s_main.cyc + (unsigned long)cm, &t->main_irq, 1);
		sound_line();
	}
	sound_frame_end();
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

static int dy_state(void *ctx, int load)
{
	int rc = 0;
	rc |= rbx_state_io(ctx, "dy", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	if (s_68k) {
		const uint32_t csize = m68k_context_size();
		uint8_t *cpu = (uint8_t *)malloc(csize);
		if (!cpu)
			return -1;
		if (!load)
			m68k_get_context(cpu);
		uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
		rc |= rbx_state_io(ctx, "dy_m68k", cpu, csize);
		rc |= rbx_state_io(ctx, "dy_irq", irq, sizeof(irq));
		if (!rc && load) {
			m68k_set_context(cpu);
			m68k_bus_set_irq_pending(irq[0]);
			m68k_bus_cur->irq_asserted = irq[1];
			m68k_bus_update_irq();
		}
		free(cpu);
	} else
		rc |= z_state(ctx, "dy_main", &s_main, load, main_read, main_write, s_mmap);
	rc |= z_state(ctx, "dy_snd", &s_snd, load, snd_read, snd_write, s_zmap);
	rc |= rbx_ym_state(0, ctx, load);
	if (s_two2203)
		rc |= rbx_ym_state(1, ctx, load);
	if (s_has_oki)
		rc |= rbx_state_io(ctx, "dy_oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	if (!rc && load && !s_68k)
		set_bank(t->bank);
	return rc ? -1 : 0;
}

static int dy_save(void *ctx) { return dy_state(ctx, 0); }
static int dy_load(void *ctx) { return dy_state(ctx, 1); }
static int dy_supported(const char *machine)
{
	static const char *const ok[] = { "lastday", "gulfstrm", "pollux", "bluehawk", "flytiger", "primella", "rshark",
	                                  "superx", "popbingo" };
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (!strcmp(machine, ok[i]))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_dooyong = { "Dooyong", dy_init, dy_exit, dy_reset, dy_frame, dy_save, dy_load,
                                     dy_supported, dy_render, NULL };
