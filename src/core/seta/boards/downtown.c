/*  Seta's 68000 + 65C02 boards (Thundercade, Twin Eagle, DownTown, U.S. Classic, Caliber 50, Arbalester, Meta Fox).
    Ported from MAME 0.289 src/mame/seta/downtown.cpp (BSD-3-Clause, copyright-holders: Luca Elia), with the parts of
    src/devices/machine/upd4701.cpp (BSD-3-Clause, copyright-holders: AJR) these boards use.
    A 68000 at 8 MHz and a 65C02 at 2 MHz (inputs, sound, the shared RAM), the X1-001 sprites (video/x1_001.c), the
    X1-012 layer (seta/video/x1_012.c), the X1-010 sound (Thundercade: a YM2203 and a YM3812 on the 65C02 instead).
    Caliber 50's layer scroll changes mid-frame (MAME's partial updates): the frame is drawn in bands.
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the coin counters / lockouts, the watchdog, Caliber 50's NVRAM kept across runs.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/x1_010.h"
#include "../../video/x1_001.h"
#include "../video/x1_012.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define MAIN_CLOCK 8000000
#define SUB_CLOCK 2000000
#define X1_RATE (16000000u / 512)

enum { M_TNDRCADE, M_TWINEAGL, M_DOWNTOWN, M_USCLSSIC, M_CALIBR50, M_ARBALEST, M_METAFOX, M_COUNT };
static const struct mdef {
	const char *name;
	int vis_y0, vis_y1;
	uint32_t fps_mhz;
	int fgx_flip, fgx_noflip;     // X1-001 set_fg_xoffsets(flip, noflip)
	int tx_flip, tx_noflip;       // X1-012 set_xoffsets(flip, noflip)
} s_mdefs[M_COUNT] = {
	{ "tndrcade", 16, 239, 60000, 0, 0, 0, 0 },
	{ "twineagl:twineagl", 8, 247, 57420, 0, 0, -3, 0 },
	{ "downtown:downtown", 8, 247, 57420, 0, 1, 0, -1 },
	{ "usclssic", 8, 247, 60000, 2, 1, -1, 0 },
	{ "calibr50", 8, 247, 57420, 2, -1, -2, -3 },
	{ "arbalest:arbalest", 16, 239, 59185, 1, 0, -1, -2 },
	{ "metafox:metafox", 16, 239, 59185, 0, 0, -19, 16 },
};
static int s_m;
static const struct mdef *s_d;
static int s_w = 384, s_h;
static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static int s_sbanks;          // the 65C02 ROM's 16 KB banks from 0xc000
static uint8_t *s_ram;        // the 68000's work RAM (1 MB, the largest map)
static uint16_t *s_pal;       // 0x200 words
static uint16_t *s_vram;      // the X1-012's 0x2000 words
static x1_001_t *s_x1, *s_snap;
static x1_012_t *s_layer;
static x1_010_t s_x1s;
static uint8_t *s_x1rom;
static uint32_t s_x1rom_size;
static uint16_t *s_indirect;  // usclssic's pens -> its 0x400 colours
static uint32_t s_npens;
static int s_port_p1, s_port_p2, s_port_coins, s_port_dsw, s_port_buttons, s_port_rot[2], s_port_track[4];
static rbx_rotary s_rot[2];
static m6502_t s_sub;
static int32_t *s_mix;
static int s_mix_n;
#define MIX_CAP 4096
#define RASTER_MAX 64

static struct dt_state {
	uint8_t sram[0x200], shared[0x800];
	uint8_t latch[2], pending0, sub_ctrl, sub_bank, sub_irq, x1_on;
	uint8_t xram[8], tilebank[4], prot[0x100];
	uint16_t tiles_offset;
	uint8_t port_select;
	int rot_val[2];
	// the uPD4701
	int16_t ux, uy, ustartx, ustarty, ulastx, ulasty;
	uint8_t uresetx, uresety, uswitches;
	int line;
	uint32_t sub_timer;
	int64_t spin_until;
	uint64_t frac_m, frac_s, x1_frac, ym_frac;
	int64_t main_done;
	// Caliber 50's raster: the X1-012 scroll registers from a line on
	int nraster;
	struct { int line; uint16_t vctrl[3]; } raster[RASTER_MAX];
	uint8_t state_end;
} b;

static struct {
	uint16_t pal[0x200], tilebank_off[4];
	uint8_t tilebank[4];
	uint16_t tiles_offset;
	int nraster;
	struct { int line; uint16_t vctrl[3]; } raster[RASTER_MAX];
} *s_vs;

// ---- interrupts ----
static void main_irq(int level, int on) { m68k_bus_set_line(level, on); }

// ---- the 65C02 ROM ----
static inline const uint8_t *sub_bank_ptr(void)
{
	int e = b.sub_bank & 15;
	if (s_sbanks > 1) {
		if (e >= s_sbanks)
			e -= s_sbanks;   // (configure_entries(max, 16 - max, &rom[0xc000]): the mirror)
	} else
		e = 0;
	return s_srom + 0xc000 + (uint32_t)e * 0x4000;
}

// ---- the uPD4701 (read_xy) ----
static void upd_frame(void)
{
	int dx, dy;
	if (s_m == M_CALIBR50) {   // (ROT1 / ROT2: dials)
		dx = rbx_dial(1, 15, 0);
		dy = rbx_dial(2, 15, 0);
	} else {                   // (usclssic: the selected trackball)
		const int p = b.port_select ? 2 : 1;
		dx = rbx_analog(p, RBX_IPT_TRACKBALL_X);
		dy = rbx_analog(p, RBX_IPT_TRACKBALL_Y);
	}
	if (!b.uresetx && dx) b.ux = (int16_t)(b.ux + dx);
	if (!b.uresety && dy) b.uy = (int16_t)(b.uy + dy);
}
static uint8_t upd_read(int offset)
{
	if (s_m == M_USCLSSIC) {   // (the buttons through the HC157: middle / right / left = bits 0-2 of the half)
		const uint8_t bt = (uint8_t)rbx_port_read(s_port_buttons);
		const uint8_t h = b.port_select ? (uint8_t)(bt >> 4) : bt;
		b.uswitches = (uint8_t)(~h & 7);
	}
	uint8_t sw = b.uswitches;
	if (sw)
		sw |= 8;
	uint16_t data = (uint16_t)(((offset & 2) ? b.uy - b.ustarty : b.ux - b.ustartx) & 0xfff);
	data |= (uint16_t)(sw << 12);
	return (offset & 1) ? (uint8_t)(data >> 8) : (uint8_t)data;
}
static void upd_resetx(int s) { if (s && !b.uresetx) b.ustartx = b.ux; b.uresetx = (uint8_t)s; }
static void upd_resety(int s) { if (s && !b.uresety) b.ustarty = b.uy; b.uresety = (uint8_t)s; }

// ---- the 68000 ----
static uint8_t dsw1(void) { return (uint8_t)(rbx_port_read(s_port_dsw) >> 8); }
static uint8_t dsw2(void) { return (uint8_t)rbx_port_read(s_port_dsw); }

static void sub_ctrl_w(int o, uint8_t v)
{
	switch (o) {
	case 0:
		if (!(b.sub_ctrl & 1) && (v & 1))
			m6502_reset(&s_sub);   // (pulse_input_line(RESET))
		b.sub_ctrl = v;
		break;
	case 2: if (s_m != M_TNDRCADE) b.latch[0] = v; break;
	case 3: if (s_m != M_TNDRCADE) b.latch[1] = v; break;
	}
}

static void vctrl_w(int o, uint16_t v, uint16_t mask)
{
	uint16_t *r = &s_layer->vctrl[o];
	const uint16_t nv = (uint16_t)((*r & ~mask) | (v & mask));
	if (s_m == M_CALIBR50 && nv != *r && b.line < s_d->vis_y1 + 1 && b.nraster < RASTER_MAX) {   // (update_partial(vpos), then the write)
		int k = b.nraster++;
		b.raster[k].line = b.line + 1;
		memcpy(b.raster[k].vctrl, s_layer->vctrl, sizeof(b.raster[k].vctrl));
		b.raster[k].vctrl[o] = nv;
	}
	*r = nv;
}

static uint16_t metafox_prot(uint32_t off)
{
	switch (off) {
	case 0x0001 / 2: return 0x3d;
	case 0x1001 / 2: return 0x76;
	case 0x2001 / 2: return 0x10;
	}
	return (uint16_t)(off * 0x1f);
}

static uint16_t downtown_prot_r(uint32_t off)
{
	const int job = b.prot[0xf8 / 2];
	if (job == 0xa3) {
		static const uint8_t word[] = "WALTZ0";
		if (off >= 0x100 / 2 && off <= 0x10a / 2)
			return word[off - 0x100 / 2];
	}
	return b.prot[off];
}

// a word access off the page table; mask: the bytes (0xff00 high, 0x00ff low)
static uint16_t main_rd(uint32_t a, int *hit)
{
	a &= 0xffffff;
	*hit = 1;
	switch (s_m) {
	case M_TNDRCADE:
		if (a >= 0x600000 && a < 0x600600) return s_x1->ylow[(a - 0x600000) >> 1];
		if (a >= 0x600600 && a < 0x600608) return s_x1->ctrl[(a - 0x600600) >> 1];
		if (a >= 0xa00000 && a < 0xa01000) return b.shared[(a - 0xa00000) >> 1];
		break;
	case M_USCLSSIC:
		if (a >= 0x800000 && a < 0x800600) return s_x1->ylow[(a - 0x800000) >> 1];
		if (a >= 0x800600 && a < 0x800608) return s_x1->ctrl[(a - 0x800600) >> 1];
		if (a >= 0xa00000 && a < 0xa00006) return s_layer->vctrl[(a - 0xa00000) >> 1];
		if (a >= 0xb40000 && a < 0xb40008) return upd_read((int)((a - 0xb40000) >> 1));
		if (a == 0xb40010) return (uint16_t)(rbx_port_read(s_port_coins) & 0xff);   // (the port's 8 bits; MAME reads the others as 0)
		if (a >= 0xb40018 && a < 0xb40020) {
			const uint32_t d = rbx_port_read(s_port_dsw);
			switch ((a - 0xb40018) >> 1) {
			case 0: return (uint16_t)((d >> 8) & 0xf);
			case 1: return (uint16_t)((d >> 12) & 0xf);
			case 2: return (uint16_t)(d & 0xf);
			default: return (uint16_t)((d >> 4) & 0xf);
			}
		}
		if (a == 0xb80000) { main_irq(4, 0); return 0; }   // (ipl2_ack_r)
		break;
	default:
		if (s_m == M_DOWNTOWN && a >= 0x200000 && a < 0x200200) return downtown_prot_r((a - 0x200000) >> 1);
		if (s_m == M_TWINEAGL && a >= 0x200100 && a < 0x200110) return b.xram[(a - 0x200100) >> 1];
		if (s_m == M_TWINEAGL && a >= 0x800000 && a < 0x800100) return 0;   // (twineagl_debug_r)
		if (s_m == M_METAFOX && a >= 0x21c000 && a < 0x220000) return metafox_prot((a - 0x21c000) >> 1);
		if (s_m == M_ARBALEST && a >= 0x80000 && a < 0x80010) return 0;    // (arbalest_debug_r)
		if (a >= 0x100000 && a < 0x104000 && s_m != M_CALIBR50) return x1_010_word_r(&s_x1s, (a - 0x100000) >> 1);
		if (a == 0x600000) return dsw1();
		if (a == 0x600002) return dsw2();
		if (a >= 0xd00000 && a < 0xd00600) return s_x1->ylow[(a - 0xd00000) >> 1];
		if (a >= 0xd00600 && a < 0xd00608) return s_x1->ctrl[(a - 0xd00600) >> 1];
		if (s_m == M_CALIBR50) {
			if (a == 0x100000) { main_irq(4, 0); return 0; }
			if (a == 0x300000) { main_irq(2, 0); return 0; }
			if (a == 0x400000) return 0;   // (watchdog)
			if (a == 0xa00000) return (uint16_t)rbx_port_read(s_port_p1);
			if (a == 0xa00002) return (uint16_t)rbx_port_read(s_port_p2);
			if (a == 0xa00008) return (uint16_t)rbx_port_read(s_port_coins);
			if (a >= 0xa00010 && a < 0xa00018) return upd_read((int)((a - 0xa00010) >> 1));
			if (a == 0xa00018) { upd_resetx(1); upd_resety(1); upd_resetx(0); upd_resety(0); return 0xff; }
			if (a == 0xb00000) return b.latch[1];
		} else if (a >= 0xb00000 && a < 0xb01000)
			return b.shared[(a - 0xb00000) >> 1];
		break;
	}
	*hit = 0;
	return 0;   // (unmapped: MAME's 0)
}

static void twineagl_ctrl_w(uint8_t v)
{
	if (!(v & 0x30)) {
		main_irq(1, 0);
		main_irq(3, 0);
	}
}

static void usclssic_lockout_w(uint8_t v)
{
	const uint16_t off = (v & 0x10) ? 0x4000 : 0;
	const int sel = (v >> 6) & 1;
	if (b.port_select != sel)
		b.port_select = (uint8_t)sel;
	upd_resetx((v >> 7) & 1);
	upd_resety((v >> 7) & 1);
	b.tiles_offset = off;
}

static void main_wr(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	const int lo = mask & 0xff, hi = mask & 0xff00;
	switch (s_m) {
	case M_TNDRCADE:
		if (a == 0x200000) { main_irq(2, 0); return; }
		if (a == 0x400000) { if (hi) s_x1->bgflag = (uint8_t)(v >> 8); return; }
		if (a >= 0x600000 && a < 0x600600) { if (lo) s_x1->ylow[(a - 0x600000) >> 1] = (uint8_t)v; return; }
		if (a >= 0x600600 && a < 0x600608) { if (lo) s_x1->ctrl[(a - 0x600600) >> 1] = (uint8_t)v; return; }
		if (a >= 0x800000 && a < 0x800008) { if (lo) sub_ctrl_w((int)((a - 0x800000) >> 1), (uint8_t)v); return; }
		if (a >= 0xa00000 && a < 0xa01000) { if (lo) b.shared[(a - 0xa00000) >> 1] = (uint8_t)v; return; }
		return;
	case M_USCLSSIC:
		if (a >= 0x800000 && a < 0x800600) { if (lo) s_x1->ylow[(a - 0x800000) >> 1] = (uint8_t)v; return; }
		if (a >= 0x800600 && a < 0x800608) { if (lo) s_x1->ctrl[(a - 0x800600) >> 1] = (uint8_t)v; return; }
		if (a == 0x900000) { if (hi) s_x1->bgflag = (uint8_t)(v >> 8); return; }
		if (a >= 0xa00000 && a < 0xa00006) { vctrl_w((int)((a - 0xa00000) >> 1), v, mask); return; }
		if (a == 0xb40000) { if (lo) usclssic_lockout_w((uint8_t)v); return; }
		if (a == 0xb4000a) { main_irq(2, 0); return; }
		if (a == 0xb40010) { if (lo) { b.latch[0] = (uint8_t)v; b.pending0 = 1; m6502_set_nmi(&s_sub, 1); } return; }
		return;
	default:
		if (s_m == M_DOWNTOWN && a >= 0x200000 && a < 0x200200) {
			uint8_t *p = &b.prot[(a - 0x200000) >> 1];
			if (lo) *p = (uint8_t)v;
			return;
		}
		if (s_m == M_TWINEAGL && a >= 0x200100 && a < 0x200110) { if (lo) b.xram[(a - 0x200100) >> 1] = (uint8_t)v; return; }
		if (a >= 0x100000 && a < 0x104000 && s_m != M_CALIBR50) { x1_010_word_w(&s_x1s, (a - 0x100000) >> 1, v); return; }
		if (a >= 0x800000 && a < 0x800006) { vctrl_w((int)((a - 0x800000) >> 1), v, mask); return; }
		if (a == 0xc00000) { if (hi) s_x1->bgflag = (uint8_t)(v >> 8); return; }
		if (a >= 0xd00000 && a < 0xd00600) { if (lo) s_x1->ylow[(a - 0xd00000) >> 1] = (uint8_t)v; return; }
		if (a >= 0xd00600 && a < 0xd00608) { if (lo) s_x1->ctrl[(a - 0xd00600) >> 1] = (uint8_t)v; return; }
		if (s_m == M_CALIBR50) {
			if (a == 0x300000) { main_irq(2, 0); return; }
			if (a == 0x500000) { if (lo) { if (v & 0x10) { if (s_sub.halted) { s_sub.halted = 0; m6502_reset(&s_sub); } } else s_sub.halted = 1; } return; }
			if (a == 0xb00000) { if (lo) { b.latch[0] = (uint8_t)v; b.pending0 = 1; m6502_set_nmi(&s_sub, 1); } return; }
			return;
		}
		if (a == 0x300000) { main_irq(2, 0); return; }
		if (a >= 0x400000 && a < 0x400008) {   // (twineagl_tilebank_w)
			if (lo) b.tilebank[(a - 0x400000) >> 1] = (uint8_t)v;
			return;
		}
		if (a == 0x500000) { if (lo) twineagl_ctrl_w((uint8_t)v); return; }
		if (a >= 0xa00000 && a < 0xa00008) { if (lo) sub_ctrl_w((int)((a - 0xa00000) >> 1), (uint8_t)v); return; }
		if (a >= 0xb00000 && a < 0xb01000) { if (lo) b.shared[(a - 0xb00000) >> 1] = (uint8_t)v; return; }
		return;
	}
}

static uint16_t main_read16(uint32_t a) { int h; return main_rd(a, &h); }
static uint8_t main_read8(uint32_t a)
{
	int h;
	const uint16_t w = main_rd(a & ~1u, &h);
	return (a & 1) ? (uint8_t)w : (uint8_t)(w >> 8);
}
static void main_write16(uint32_t a, uint16_t v) { main_wr(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	if (a & 1)
		main_wr(a & ~1u, v, 0x00ff);
	else
		main_wr(a, (uint16_t)(v << 8), 0xff00);
}

static void build_map(void)
{
	m68k_bus_reset_map();
	const uint32_t rom_end = s_m == M_TNDRCADE || s_m == M_USCLSSIC ? 0x080000 : 0x0a0000;
	if (s_m == M_ARBALEST) {   // (0x80000-0x8000f: arbalest_debug_r)
		m68k_bus_map(0x000000, 0x07ffff, s_rom, 0x80000, 1, 0);
		m68k_bus_map(0x081000, rom_end - 1, s_rom + 0x81000, rom_end - 0x81000, 1, 0);
		m68k_bus_map(0x080010, 0x080fff, s_rom + 0x80010, 0xff0, 1, 0);
	} else
		m68k_bus_map(0x000000, rom_end - 1, s_rom, rom_end, 1, 0);
	switch (s_m) {
	case M_TNDRCADE:
		m68k_bus_map(0x380000, 0x3803ff, s_pal, 0x400, 1, 1);
		m68k_bus_map(0xc00000, 0xc03fff, s_x1->code, 0x4000, 1, 1);
		m68k_bus_map(0xe00000, 0xe03fff, s_ram, 0x4000, 1, 1);
		m68k_bus_map(0xffc000, 0xffffff, s_ram, 0x4000, 1, 1);
		break;
	case M_USCLSSIC:
		m68k_bus_map(0xb00000, 0xb003ff, s_pal, 0x400, 1, 1);
		m68k_bus_map(0xc00000, 0xc03fff, s_x1->code, 0x4000, 1, 1);
		m68k_bus_map(0xd00000, 0xd03fff, s_vram, 0x4000, 1, 1);
		m68k_bus_map(0xd04000, 0xd04fff, s_ram + 0x10000, 0x1000, 1, 1);
		m68k_bus_map(0xe00000, 0xe00fff, s_ram + 0x11000, 0x1000, 1, 1);
		m68k_bus_map(0xff0000, 0xffffff, s_ram, 0x10000, 1, 1);
		break;
	case M_CALIBR50:
		m68k_bus_map(0x200000, 0x200fff, s_ram + 0x10000, 0x1000, 1, 1);
		m68k_bus_map(0x700000, 0x7003ff, s_pal, 0x400, 1, 1);
		m68k_bus_map(0x900000, 0x903fff, s_vram, 0x4000, 1, 1);
		m68k_bus_map(0x904000, 0x904fff, s_ram + 0x11000, 0x1000, 1, 1);
		m68k_bus_map(0xe00000, 0xe03fff, s_x1->code, 0x4000, 1, 1);
		m68k_bus_map(0xff0000, 0xffffff, s_ram, 0x10000, 1, 1);
		break;
	default:
		m68k_bus_map(0x700000, 0x7003ff, s_pal, 0x400, 1, 1);
		m68k_bus_map(0x900000, 0x903fff, s_vram, 0x4000, 1, 1);
		m68k_bus_map(0xe00000, 0xe03fff, s_x1->code, 0x4000, 1, 1);
		m68k_bus_map(0xf00000, 0xffffff, s_ram, 0x100000, 1, 1);
		break;
	}
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
}

// ---- the 65C02 ----
static void sub_bank_lockout_w(uint8_t v)
{
	b.sub_bank = v >> 4;
	b.sub_irq = 0;
	m6502_set_irq(&s_sub, 0);
}

static void calibr50_sub_bank_w(uint8_t v)
{
	b.sub_bank = v >> 4;
	if (!(v & 8)) {   // (soundlatch acknowledge_w)
		b.pending0 = 0;
		m6502_set_nmi(&s_sub, 0);
	}
	if (!(v & 4)) {
		b.sub_irq = 0;
		m6502_set_irq(&s_sub, 0);
	}
	b.x1_on = (v >> 1) & 1;
}

static uint8_t downtown_ip_r(int o)
{
	const int d1 = (~(0x800 >> b.rot_val[0])) & 0xfff, d2 = (~(0x800 >> b.rot_val[1])) & 0xfff;
	switch (o) {
	case 0: return (uint8_t)((rbx_port_read(s_port_coins) & 0xf0) + (d1 >> 8));
	case 1: return (uint8_t)d1;
	case 2: return (uint8_t)rbx_port_read(s_port_p1);
	case 4: return (uint8_t)(d2 >> 8);
	case 5: return (uint8_t)d2;
	case 6: return (uint8_t)rbx_port_read(s_port_p2);
	}
	return 0xff;
}

static uint8_t sub_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (s_m == M_USCLSSIC || s_m == M_CALIBR50) {
		if (a < 0x2000) return x1_010_read(&s_x1s, (uint32_t)(a ^ 0x1000));
		if (a == 0x4000) return b.latch[0];
		if (a >= 0x8000 && a < 0xc000) return sub_bank_ptr()[a - 0x8000];
		if (a >= 0xc000) return s_srom[a];
		return 0;   // (unmapped: MAME's 0)
	}
	if (a < 0x200) return b.sram[a];
	if (a >= 0x5000 && a < 0x5800) return b.shared[a - 0x5000];
	if (a >= 0x8000 && a < 0xc000) return sub_bank_ptr()[a - 0x8000];
	if (a >= 0xc000 || (a >= (s_m == M_TNDRCADE ? 0x6000 : 0x7000) && a < 0x8000)) return s_srom[a];
	switch (s_m) {
	case M_TNDRCADE:
		if (a == 0x0800) return 0xff;   // (ff_r)
		if (a == 0x1000) return (uint8_t)rbx_port_read(s_port_p1);
		if (a == 0x1001) return (uint8_t)rbx_port_read(s_port_p2);
		if (a == 0x1002) return (uint8_t)rbx_port_read(s_port_coins);
		if (a == 0x2000 || a == 0x2001) return rbx_ym_read(0, a & 1);
		return 0;   // (unmapped: MAME's 0)
	default:
		if (a == 0x0800) return b.latch[0];
		if (a == 0x0801) return b.latch[1];
		if (s_m == M_DOWNTOWN) {
			if (a >= 0x1000 && a < 0x1008) return downtown_ip_r(a - 0x1000);
		} else if (s_m == M_TWINEAGL) {
			if (a == 0x1000) return (uint8_t)rbx_port_read(s_port_p1);
			if (a == 0x1001) return (uint8_t)rbx_port_read(s_port_p2);
			if (a == 0x1002) return (uint8_t)rbx_port_read(s_port_coins);
		} else {   // (metafox_sub_map)
			if (a == 0x1000) return (uint8_t)rbx_port_read(s_port_coins);
			if (a == 0x1002) return (uint8_t)rbx_port_read(s_port_p1);
			if (a == 0x1006) return (uint8_t)rbx_port_read(s_port_p2);
		}
		return 0;   // (unmapped: MAME's 0)
	}
}

static void sub_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (s_m == M_USCLSSIC || s_m == M_CALIBR50) {
		if (a < 0x2000) x1_010_write(&s_x1s, (uint32_t)(a ^ 0x1000), v);
		else if (a == 0x4000) calibr50_sub_bank_w(v);
		else if (a == 0xc000) {   // (calibr50_soundlatch2_w: then spin_until_time(50 us), the 68000 to reply)
			b.latch[1] = v;
			b.spin_until = s_sub.cycles + SUB_CLOCK / 20000;
		}
		return;
	}
	if (a < 0x200) b.sram[a] = v;
	else if (a >= 0x5000 && a < 0x5800) b.shared[a - 0x5000] = v;
	else if (a == 0x1000) sub_bank_lockout_w(v);
	else if (s_m == M_TNDRCADE) {
		if (a == 0x2000 || a == 0x2001) rbx_ym_write(0, a & 1, v);
		else if (a == 0x3000 || a == 0x3001) rbx_ym_write(1, a & 1, v);
	}
}

// ---- video ----
static uint16_t tile_offset_cb(uint16_t code)
{
	if (s_m == M_USCLSSIC)
		return (uint16_t)(s_vs->tiles_offset + code);
	if ((code & 0x3e00) == 0x3e00)   // (twineagl_tile_offset)
		return (uint16_t)((code & 0x007f) | ((s_vs->tilebank[(code & 0x0180) >> 7] >> 1) << 7));
	return code;
}

static inline uint32_t rgb555(uint16_t d)
{
	const uint32_t r = (d >> 10) & 31, g = (d >> 5) & 31, bl = d & 31;
	return (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
}

static void dt_render(void)
{
	if (s_m == M_USCLSSIC) {   // (usclssic_set_pens, then the pens through the indirect table)
		static uint32_t col[0x400];
		uint32_t ps = 0;
		const uint8_t *prom = rbx_region("proms", &ps);
		for (int x = 0; x < 0x200 && prom; x++) {
			const uint16_t d = (uint16_t)(prom[x * 2] << 8 | prom[x * 2 + 1]);
			col[x >= 0x100 ? x : x + 0x300] = rgb555(d);
		}
		for (int i = 0; i < 0x200; i++)
			col[i >= 0x100 ? i - 0x100 : i + 0x200] = rgb555(s_vs->pal[i]);
		for (uint32_t i = 0; i < s_npens; i++)
			rbx_video.palette[i] = col[s_indirect[i]];
	} else
		for (int i = 0; i < 0x200; i++)
			rbx_video.palette[i] = rgb555(s_vs->pal[i]);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (s_m == M_TNDRCADE) {
		for (int y = 0; y < s_h; y++)
			for (int x = 0; x < s_w; x++)
				bm[y * pitch + x] = 0x1f0;
	} else {
		const int flip = (s_snap->ctrl[0] >> 6) & 1;
		if (!s_vs->nraster)
			x1_012_draw(s_layer, bm, pitch, s_w, s_h, s_d->vis_y0, s_h, flip, 1);
		else {   // (the bands between the scroll writes)
			uint16_t keep[3];
			memcpy(keep, s_layer->snap_ctrl, sizeof(keep));
			int y = 0;
			for (int k = 0; k <= s_vs->nraster && y < s_h; k++) {
				const int end = k < s_vs->nraster ? s_vs->raster[k].line - s_d->vis_y0 : s_h;
				if (end > y) {
					const int e = end > s_h ? s_h : end;
					x1_012_draw(s_layer, bm + y * pitch, pitch, s_w, e - y, s_d->vis_y0 + y, s_h, flip, 1);
					y = e;
				}
				if (k < s_vs->nraster)
					memcpy(s_layer->snap_ctrl, s_vs->raster[k].vctrl, sizeof(keep));
			}
			memcpy(s_layer->snap_ctrl, keep, sizeof(keep));
		}
	}
	x1_draw(s_snap, bm, pitch, s_w, s_h, 0, s_d->vis_y0, LINES, s_d->vis_y1, 0x1000);
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_vs->pal, s_pal, sizeof(s_vs->pal));
	memcpy(s_snap->ctrl, s_x1->ctrl, sizeof(s_x1->ctrl));
	memcpy(s_snap->ylow, s_x1->ylow, sizeof(s_x1->ylow));
	memcpy(s_snap->code, s_x1->code, sizeof(s_x1->code));
	s_snap->bgflag = s_x1->bgflag;
	if (s_m != M_TNDRCADE)
		x1_012_capture(s_layer);
	memcpy(s_vs->tilebank, b.tilebank, sizeof(b.tilebank));
	s_vs->tiles_offset = b.tiles_offset;
	s_vs->nraster = b.nraster;
	memcpy(s_vs->raster, b.raster, sizeof(b.raster));
	rbx_video_frame_done();
}

// ---- frame ----
static uint16_t s_frame_vctrl[3];   // (Caliber 50: the scroll registers at the frame's start)

static void dt_frame(void)
{
	const uint32_t fps = s_d->fps_mhz;
	rbx_audio.frame_mhz = fps;
	if (s_m == M_DOWNTOWN)
		for (int p = 0; p < 2; p++)   // (ROT1 / ROT2: 12 positions)
			b.rot_val[p] = rbx_rotary_turn(&s_rot[p], p + 1, 12, b.rot_val[p], 1, 12, -1);
	if (s_m == M_CALIBR50 || s_m == M_USCLSSIC)
		upd_frame();
	b.nraster = 0;   // (Caliber 50: the scroll at the frame's first line, then the writes in the display)
	if (s_layer)
		memcpy(s_frame_vctrl, s_layer->vctrl, sizeof(s_frame_vctrl));
	const int vbl = s_d->vis_y1 + 1;
	const int calibr = s_m == M_CALIBR50 || s_m == M_USCLSSIC;
	for (int line = 0; line < LINES; line++) {
		b.line = line;
		if (line == vbl) {
			if (b.nraster) {   // (the first band from the frame's first values)
				uint16_t now[3];
				memcpy(now, s_layer->vctrl, sizeof(now));
				memcpy(s_layer->vctrl, s_frame_vctrl, sizeof(now));
				capture();
				memcpy(s_layer->vctrl, now, sizeof(now));
			} else
				capture();
		}
		// the 68000's interrupts
		if (calibr) {
			if ((line & 63) == 0) main_irq(4, 1);
			if (line == 248) main_irq(2, 1);
		} else if (line == vbl)
			main_irq(s_m == M_TWINEAGL || s_m == M_ARBALEST || s_m == M_METAFOX ? 3 : 2, 1);
		// the 65C02's
		if (s_m == M_TNDRCADE) {
			if (line == 240) { m6502_set_nmi(&s_sub, 1); m6502_set_nmi(&s_sub, 0); }
			if ((line & 15) == 0) { b.sub_irq = 1; m6502_set_irq(&s_sub, 1); }
		} else if (s_m == M_USCLSSIC) {
			if (line == vbl) { b.sub_irq = 1; m6502_set_irq(&s_sub, 1); }
		} else if (s_m != M_CALIBR50) {
			if (line == 240) { m6502_set_nmi(&s_sub, 1); m6502_set_nmi(&s_sub, 0); }
			if (line == 112) { b.sub_irq = 1; m6502_set_irq(&s_sub, 1); }
		}
		const int mc = rbx_line_cycles(&b.frac_m, MAIN_CLOCK, fps, LINES);
		b.main_done += mc;
		if (b.main_done > 0)
			b.main_done -= m68k_execute((int)b.main_done);
		const int sc = rbx_line_cycles(&b.frac_s, SUB_CLOCK, fps, LINES);
		if (s_m == M_CALIBR50) {   // (irq0_line_assert at 240 Hz)
			b.sub_timer += (uint32_t)sc * 240u;
			while (b.sub_timer >= SUB_CLOCK) {
				b.sub_timer -= SUB_CLOCK;
				b.sub_irq = 1;
				m6502_set_irq(&s_sub, 1);
			}
		}
		if (s_sub.halted)
			s_sub.cycles += sc;
		else if (s_m == M_CALIBR50 || s_m == M_USCLSSIC) {   // (the spin after a reply: the rest of it idle)
			const int64_t end = s_sub.cycles + sc;
			while (s_sub.cycles < end) {
				if (b.spin_until > s_sub.cycles) {
					s_sub.cycles = b.spin_until < end ? b.spin_until : end;
					continue;
				}
				m6502_step(&s_sub);
			}
		} else
			m6502_run_until(&s_sub, s_sub.cycles + sc);
		// sound
		if (s_m == M_TNDRCADE) {
			const uint32_t yc = (uint32_t)rbx_line_cycles(&b.ym_frac, 4000000, fps, LINES);
			const int n = rbx_ym_advance(0, yc, s_mix + s_mix_n, MIX_CAP - s_mix_n);
			rbx_ym_advance(1, yc, s_mix + s_mix_n, MIX_CAP - s_mix_n);
			s_mix_n += n;
		} else {
			const int n = rbx_line_cycles(&b.x1_frac, X1_RATE, fps, LINES);
			int32_t l[16], r[16];
			const int m = n > 16 ? 16 : n;
			memset(l, 0, sizeof(int32_t) * (size_t)m);
			memset(r, 0, sizeof(int32_t) * (size_t)m);
			x1_010_render(&s_x1s, l, r, m);
			const int on = !calibr || b.x1_on;   // (Caliber 50 / U.S. Classic: the gain set by the 65C02)
			for (int i = 0; i < m && s_mix_n < MIX_CAP; i++)
				s_mix[s_mix_n++] = on ? (l[i] + r[i]) / 2 : 0;
		}
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void dt_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_ram, 0, 0x100000);
	memset(s_pal, 0, 0x400);
	if (s_vram)
		memset(s_vram, 0, 0x4000);
	if (s_m == M_DOWNTOWN)
		memset(b.prot, 0xff, sizeof(b.prot));
	x1_reset(s_x1);
	if (s_layer)
		memset(s_layer->vctrl, 0, sizeof(s_layer->vctrl));
	memset(s_rot, 0, sizeof(s_rot));
	m6502_init(&s_sub, M6502_R65C02);
	s_sub.read = sub_read;
	s_sub.write = sub_write;
	s_sub.ctx = NULL;
	m6502_reset(&s_sub);
	if (s_m == M_CALIBR50 || s_m == M_USCLSSIC) {
		calibr50_sub_bank_w(0);   // (MACHINE_RESET calibr50)
		if (s_m == M_CALIBR50)
			s_sub.halted = 1;      // (held in reset until 0x500001 bit 4)
	}
	if (s_m == M_TNDRCADE) {
		rbx_ym_reset(0);
		rbx_ym_reset(1);
	} else
		x1_010_reset(&s_x1s);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static int dt_supported(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(machine, s_mdefs[i].name))
			return 1;
	return 0;
}

static void dt_exit(void)
{
	rbx_video_wait_idle();
	if (s_m == M_TNDRCADE) {
		rbx_ym_exit(0);
		rbx_ym_exit(1);
	}
	if (s_x1) x1_exit(s_x1);
	free(s_x1); s_x1 = NULL;
	free(s_snap); s_snap = NULL;
	if (s_layer) {
		x1_012_free(s_layer);
		free(s_layer);
		s_layer = NULL;
	}
	free(s_ram); s_ram = NULL;
	free(s_pal); s_pal = NULL;
	free(s_vram); s_vram = NULL;
	free(s_vs); s_vs = NULL;
	free(s_mix); s_mix = NULL;
	free(s_indirect); s_indirect = NULL;
}

static uint8_t ym_dsw1(void) { return dsw1(); }
static uint8_t ym_dsw2(void) { return dsw2(); }

static int dt_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mdefs[i].name))
			s_m = i;
	if (s_m < 0)
		return -1;
	s_d = &s_mdefs[s_m];
	s_h = s_d->vis_y1 - s_d->vis_y0 + 1;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sub", &s_srom_size);
	uint32_t gsize = 0;
	uint8_t *gfx = rbx_region("sprites", &gsize);
	if (!s_rom || !s_srom || !gfx || s_srom_size < 0x10000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_sbanks = (int)((s_srom_size - 0xc000) / 0x4000);
	s_ram = calloc(1, 0x100000);
	s_pal = calloc(1, 0x400);
	s_vs = calloc(1, sizeof(*s_vs));
	s_mix = calloc(MIX_CAP, sizeof(int32_t));
	s_x1 = calloc(1, sizeof(x1_001_t));
	s_snap = calloc(1, sizeof(x1_001_t));
	if (!s_ram || !s_pal || !s_vs || !s_mix || !s_x1 || !s_snap)
		goto oom;
	{   // the sprites (layout_sprites)
		x1_layout l;
		memset(&l, 0, sizeof(l));
		const uint32_t half = gsize * 4;   // (RGN_FRAC(1,2) in bits)
		l.total = gsize / 2 / 64;
		l.planes[0] = half + 8; l.planes[1] = half; l.planes[2] = 8; l.planes[3] = 0;
		for (int i = 0; i < 8; i++) {
			l.xoffs[i] = (uint32_t)i;
			l.xoffs[8 + i] = 8 * 2 * 8 + (uint32_t)i;
			l.yoffs[i] = (uint32_t)i * 16;
			l.yoffs[8 + i] = 8 * 2 * 8 * 2 + (uint32_t)i * 16;
		}
		l.charincrement = 16 * 16 * 2;
		if (x1_init_layout(s_x1, gfx, gsize, 32, &l))
			goto oom;
		s_x1->setac_gfxbank = 1;   // (gfxbank_callback: the same as seta.cpp's)
		s_x1->fg_flipxoffs = s_d->fgx_flip;
		s_x1->fg_noflipxoffs = s_d->fgx_noflip;
		s_x1->fg_flipyoffs = -0x12;
		s_x1->fg_noflipyoffs = 0x0e;
		s_x1->bg_flipyoffs = 0x1;
		s_x1->bg_noflipyoffs = -0x1;
		*s_snap = *s_x1;
	}
	s_npens = 0x200;
	if (s_m != M_TNDRCADE) {
		uint32_t tsize = 0;
		const uint8_t *tiles = rbx_region("tiles", &tsize);
		s_vram = calloc(1, 0x4000);
		s_layer = calloc(1, sizeof(x1_012_t));
		if (!tiles || !s_vram || !s_layer)
			goto oom;
		s_layer->vram = s_vram;
		s_layer->xoffs[0] = s_d->tx_noflip;
		s_layer->xoffs[1] = s_d->tx_flip;
		if (s_m == M_USCLSSIC) {
			if (x1_012_decode_packed(&s_layer->gfx[0], 6, tiles, tsize, 512, 64))
				goto oom;
			x1_012_share(&s_layer->gfx[1], &s_layer->gfx[0], 512 + 64 * 32);
			s_layer->ngfx = 2;
			s_npens = 16 * 32 + 64 * 32 * 2;
			s_indirect = malloc(s_npens * sizeof(uint16_t));
			if (!s_indirect)
				goto oom;
			for (uint32_t i = 0; i < s_npens; i++)
				s_indirect[i] = (uint16_t)(i % 0x400);
			for (int color = 0; color < 0x20; color++)
				for (int pen = 0; pen < 0x40; pen++) {
					const uint16_t c = (uint16_t)(0x200 + ((((color & ~3) << 4) + pen) & 0x1ff));
					s_indirect[0x200 + ((color << 6) | pen)] = c;
					s_indirect[0xa00 + ((color << 6) | pen)] = c;
				}
		} else {
			if (x1_012_decode_packed(&s_layer->gfx[0], 4, tiles, tsize, 0, 16))
				goto oom;
			s_layer->ngfx = 1;
		}
		if (s_m == M_USCLSSIC || s_m == M_TWINEAGL || s_m == M_DOWNTOWN || s_m == M_ARBALEST || s_m == M_METAFOX)
			s_layer->tile_offset = tile_offset_cb;
		s_x1rom = rbx_region("x1snd", &s_x1rom_size);
		if (!s_x1rom)
			goto missing;
		x1_010_init(&s_x1s, s_x1rom, s_x1rom_size);
	} else {
		rbx_ym_config c;
		memset(&c, 0, sizeof(c));
		c.type = RBX_YM2203;
		c.clock = 4000000;
		c.gain[0] = c.gain[1] = c.gain[2] = c.gain[3] = 90;   // (0.35)
		c.port_a_read = ym_dsw1;
		c.port_b_read = ym_dsw2;
		if (rbx_ym_init(0, &c))
			goto oom;
		memset(&c, 0, sizeof(c));
		c.type = RBX_YM3812;
		c.clock = 4000000;
		c.gain[0] = 128;   // (0.5)
		if (rbx_ym_init(1, &c))
			goto oom;
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_coins = rbx_port_find("COINS");
	s_port_dsw = rbx_port_find("DSW");
	s_port_buttons = rbx_port_find("BUTTONS");
	s_port_rot[0] = rbx_port_find("ROT1");
	s_port_rot[1] = rbx_port_find("ROT2");
	(void)s_port_track;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	build_map();
	{
		const uint32_t rate = s_m == M_TNDRCADE ? rbx_ym_rate(0) : X1_RATE;
		if (rbx_audio_setup(rate) || rbx_video_setup(s_w, s_h, (int)s_npens))
			goto oom;
	}
	dt_reset();
	return 0;
missing:
	rbx_fail("%s: ROM regions missing", g->set);
	dt_exit();
	return -1;
oom:
	rbx_fail("%s: out of memory", g->set);
	dt_exit();
	return -1;
}

static int dt_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	uint8_t cpu[1024];
	const uint32_t csize = m68k_context_size();
	if (csize > sizeof(cpu))
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending(), lines = m68k_bus.irq_asserted;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, 4);
	rc |= rbx_state_io(ctx, "lines", &lines, 4);
	rc |= rbx_state_io(ctx, "dt", &b, (uint32_t)offsetof(struct dt_state, state_end));
	rc |= rbx_state_io(ctx, "ram", s_ram, 0x100000);
	rc |= rbx_state_io(ctx, "pal", s_pal, 0x400);
	if (s_vram) {
		rc |= rbx_state_io(ctx, "vram", s_vram, 0x4000);
		rc |= rbx_state_io(ctx, "vc", s_layer->vctrl, sizeof(s_layer->vctrl));
		rc |= rbx_state_io(ctx, "x1010", &s_x1s, X1_010_STATE_SIZE);
	} else {
		rc |= rbx_ym_state(0, ctx, load);
		rc |= rbx_ym_state(1, ctx, load);
	}
	rc |= rbx_state_io(ctx, "x1ctrl", s_x1->ctrl, sizeof(s_x1->ctrl));
	rc |= rbx_state_io(ctx, "x1ylow", s_x1->ylow, sizeof(s_x1->ylow));
	rc |= rbx_state_io(ctx, "x1code", s_x1->code, sizeof(s_x1->code));
	rc |= rbx_state_io(ctx, "x1bg", &s_x1->bgflag, 1);
	m6502_t c = s_sub;
	rc |= rbx_state_io(ctx, "sub", &c, (uint32_t)offsetof(m6502_t, rpage));
	if (rc)
		return -1;
	if (load) {
		memcpy(&s_sub, &c, offsetof(m6502_t, rpage));
		m68k_set_context(cpu);
		m68k_bus.irq_asserted = lines;
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	return 0;
}

static int dt_save(void *ctx) { return dt_state(ctx, 0); }
static int dt_load(void *ctx) { return dt_state(ctx, 1); }

const rbx_driver rbx_drv_downtown = { "Seta DownTown", dt_init, dt_exit, dt_reset, dt_frame, dt_save, dt_load,
                                      dt_supported, dt_render, NULL };
