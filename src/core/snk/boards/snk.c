/*  SNK's triple Z80 boards (Marvin's Maze, Vanguard II, Mad Crasher, Jumping Cross, Gladiator 1984, HAL21, ASO,
    TNK III, Athena, Fighting Golf, Country Club, Ikari Warriors, Victory Road, Bermuda Triangle, Psycho Soldier,
    Guerrilla War, Chopper I, Touch Down Fever, Fighting Soccer).
    Ported from MAME 0.289 src/mame/snk/snk.cpp, snk.h, snk_v.cpp (BSD-3-Clause, copyright-holders: Ernesto Corvi,
    Tim Lindquist, Carlos A. Lozano, Bryan McPhail, Jarek Parchanski, Nicola Salmoria, Tomasz Slanina, Phil Stroffolino,
    Acho A. Tang, Victor Trucco) and src/devices/sound/snkwave.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    Two Z80s (A, B) sharing the video RAM and waking each other by NMI, both IRQ'd at vblank; a sound Z80 with two
    AY-3-8910s (+ the SNK wave generator on Marvin's Maze's board), or one / two of YM3526 / YM3812 / Y8950.
    Video: a text layer, a scrolling background (8x8 or 16x16), 16x16 (3 or 4 bpp) and 32x32 sprites, sprite pens that
    darken what is under them (the "shadow" palette half); the Ikari / Bermuda Triangle hard-flags collision helpers.
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the coin counters, fsoccer's mid-frame sprite updates (MAME's partial updates for its radar).
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { M_MARVINS, M_VANGRD2, M_MADCRUSH, M_JCROSS, M_SGLADIAT, M_HAL21, M_ASO, M_TNK3, M_ATHENA, M_FITEGOLF,
       M_FITEGOLF2, M_COUNTRYC, M_IKARI, M_VICTROAD, M_BERMUDAT, M_PSYCHOS, M_GWAR, M_GWARA, M_CHOPPER1, M_CHOPPERA,
       M_TDFEVER, M_TDFEVER2, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "marvins", "vangrd2", "madcrush", "jcross", "sgladiat", "hal21", "aso",
	"tnk3", "athena", "fitegolf", "fitegolf2", "countryc", "ikari", "victroad", "bermudat", "psychos", "gwar", "gwara",
	"chopper1", "choppera", "tdfever", "tdfever2" };
enum { V_MARVINS, V_TNK3, V_IKARI, V_GWAR, V_TDFEVER };
enum { S_MARVINS, S_JCROSS, S_HAL21, S_TNK3, S_ASO, S_COMMON };

static int s_m, s_v, s_s;
static int s_big;                 // bermudat / tdfever: 400 x 224
static int s_w, s_h, s_y0;
static int s_slices;
static uint32_t s_clk;            // A / B clock
static uint8_t *s_rom[3];
static uint32_t s_rom_size[3];
static rbx_gfx s_tx, s_fgt, s_bgt, s_sp16, s_sp32;
static uint32_t s_pens[0x400];
static uint8_t s_dmode[16];       // 0 draw, 1 shadow, 2 none
static uint16_t s_shadow_lo, s_shadow_hi, s_shadow_add;   // shadow: pens in [lo, hi) get add (tdfever) or | 0x200
static int s_nym, s_ym_type[2], s_ym_gain[2], s_ym_async;
static const uint8_t *s_ym2rom;
static uint32_t s_ym2rom_size;
static ay8910_t s_ay[2];
static z80 s_cpu[3];
static int32_t s_mix[4096];
static int s_port[16], s_port_dsw1, s_port_dsw2, s_port_bonus, s_port_rot[2], s_port_tb[4], s_port_joymode;
static uint32_t s_cust[16];       // the IPT_CUSTOM / IPT_POSITIONAL bits of IN0..IN9, DSW1 (10), DSW2 (11)
static rbx_rotary s_rot[2];
static int s_rotgame;             // a rotary joystick (MAME IPT_POSITIONAL in IN1 or P1ROT)
// the player's facing in RAM (found with the harness: the byte that steps once a click, 8 directions; a growing value
// turns clockwise): in tx (fd00 ...) or spr (e000 ...), its value >> sh minus up = clockwise from up. NULL: not known
// (spr: the object list is written to two halves 0x300 apart a frame each, the other half 0xff)
static struct { const uint8_t *mem[2]; uint8_t sh, up, dbl; } s_face;
static uint32_t s_ay_rate;

static struct snk_state {
	uint8_t spr[0x1800], bg[0x2000], tx[0x800], fg[0x800], sh1[0x800], sh2[0x800], prv[2][0x800], sram[0x1000];
	int32_t bg_sx, bg_sy, fg_sx, fg_sy, sp16_sx, sp16_sy, sp32_sx, sp32_sy;
	uint8_t split, flip, bg_pal, fg_pal, tx_pal, bg_toff_hi;
	uint16_t bg_toff, tx_toff;
	int32_t hf_x, hf_y, tc16_x, tc16_y, tc32_x, tc32_y;
	uint8_t latch, pending, status, tb_sel;
	int nmi_line[3], irq[3];
	int pend[2];
	unsigned long pend_t[2], ab_t;
	int rot_val[2], last_val[2], cp_count[2];
	uint32_t snd_timer;
	uint64_t frac[3], ay_frac, ym_frac, wave_frac;
	// the SNK wave generator
	uint16_t wv_freq, wv_counter;
	uint8_t wv_pos;
	int16_t wv_form[16];
	uint8_t state_end;
} b;

static struct {
	uint8_t spr[0x1800], bg[0x2000], tx[0x800], fg[0x800];
	int32_t bg_sx, bg_sy, fg_sx, fg_sy, sp16_sx, sp16_sy, sp32_sx, sp32_sy;
	uint8_t split, flip, bg_pal, fg_pal, tx_pal;
	uint16_t bg_toff, tx_toff;
} *s_snap;

// ---- the NMIs between A and B ----
static void nmi_set(int cpu, int on)
{
	if (on && !b.nmi_line[cpu])
		z80_gen_nmi(&s_cpu[cpu]);
	b.nmi_line[cpu] = on;
}

// ---- sound status (sndirq_update_callback) ----
static void snd_update(void)
{
	if (s_s == S_JCROSS || s_s == S_HAL21)   // (sgladiat: the NMI follows bit 3)
		nmi_set(2, (b.status >> 3) & 1);
	else if (s_s != S_MARVINS)
		b.irq[2] = (b.status & 0xb) != 0;
}
static void ym_irq0(int st) { if (st) { b.status |= 1; snd_update(); } }
static void ym_irq1(int st) { if (st) { b.status |= 2; snd_update(); } }

static void soundlatch_w(uint8_t v)
{
	b.latch = v;
	if (s_s == S_MARVINS) {   // (generic latch: IRQ held while pending)
		b.pending = 1;
		b.irq[2] = 1;
	} else {
		b.status |= 8 | 4;
		snd_update();
	}
}

// ---- inputs ----
static int gwar_rotary(int p)
{
	int value = (12 - b.rot_val[p]) % 12;   // (P1ROT / P2ROT: IPT_POSITIONAL, PORT_REVERSE)
	if ((b.last_val[p] == 0x5 && value == 0x6) || (b.last_val[p] == 0x6 && value == 0x5)) {
		if (!b.cp_count[p])
			value = 0xf;
		b.cp_count[p] = (b.cp_count[p] + 1) & 7;
	}
	b.last_val[p] = value;
	return value;
}

static uint8_t in_r(int n)   // n: IN0..IN9, 10 DSW1, 11 DSW2
{
	const int p = n < 10 ? s_port[n] : n == 10 ? s_port_dsw1 : s_port_dsw2;
	const uint32_t cm = s_cust[n];
	if (cm) {
		uint32_t v = 0;
		if (n >= 10)
			v = s_port_bonus >= 0 ? rbx_port_read(s_port_bonus) : 0;   // (snk_bonus_r: the fake port's bits)
		else if (n == 0)
			v = (s_s == S_MARVINS ? b.pending : (b.status >> 2) & 1) ? 0xff : 0;   // (the sound CPU busy)
		else if (n == 1 || n == 2) {
			const int pl = n - 1;
			if (s_m == M_COUNTRYC)
				v = rbx_port_read(s_port_tb[b.tb_sel * 2 + pl]);   // (countryc_trackball_x / y)
			else if (s_port_rot[pl] >= 0) {
				if (s_port_joymode >= 0 && (rbx_port_read(s_port_joymode) & 1) != 1)
					v = 0xf0;
				else
					v = (uint32_t)gwar_rotary(pl) << 4;
			} else
				v = (uint32_t)((12 - b.rot_val[pl]) % 12) << 4;   // (IPT_POSITIONAL, PORT_REVERSE)
		}
		rbx_port_custom(p, cm, v);
	}
	return (uint8_t)rbx_port_read(p);
}

// ---- hard flags / turbo front ----
static int hf_check(int num)
{
	const uint8_t *sr = &b.spr[0x800 + 4 * num];
	const int x = sr[2] + ((sr[3] & 0x80) << 1), y = sr[0] + ((sr[3] & 0x10) << 4);
	const int dx = (x - b.hf_x) & 0x1ff, dy = (y - b.hf_y) & 0x1ff;
	return !(dx > 0x20 && dx <= 0x1e0 && dy > 0x20 && dy <= 0x1e0);
}
static uint8_t hf_check8(int n)
{
	uint8_t v = 0;
	for (int i = 0; i < 8; i++)
		v |= (uint8_t)(hf_check(n * 8 + i) << i);
	return v;
}
static int tf_check(int small, int num)
{
	const uint8_t *sr = &b.spr[(small ? 0x800 : 0) + 4 * num];
	const int x = sr[2] + ((sr[3] & 0x80) << 1), y = sr[0] + ((sr[3] & 0x10) << 4);
	const int dx = (x - (small ? b.tc16_x : b.tc32_x)) & 0x1ff, dy = (y - (small ? b.tc16_y : b.tc32_y)) & 0x1ff;
	return !(dx > 0x20 && dx <= 0x1e0 && dy > 0x20 && dy <= 0x1e0);
}
static uint8_t tf_check8(int small, int n)
{
	uint8_t v = 0;
	for (int i = 0; i < 8; i++)
		v |= (uint8_t)(tf_check(small, n * 8 + i) << i);
	return v;
}

// ---- video registers ----
#define LO(r, v) ((r) = ((r) & ~0xff) | (v))
static void marvins_msb_w(uint8_t v)
{
	b.bg_sx = (b.bg_sx & 0xff) | ((v & 0x04) << 6);
	b.fg_sx = (b.fg_sx & 0xff) | ((v & 0x02) << 7);
	b.sp16_sx = (b.sp16_sx & 0xff) | ((v & 0x01) << 8);
}
static void jcross_msb_w(uint8_t v)
{
	b.bg_sy = (b.bg_sy & 0xff) | ((v & 0x10) << 4);
	b.sp16_sy = (b.sp16_sy & 0xff) | ((v & 0x08) << 5);
	b.bg_sx = (b.bg_sx & 0xff) | ((v & 0x02) << 7);
	b.sp16_sx = (b.sp16_sx & 0xff) | ((v & 0x01) << 8);
}
static void sgladiat_msb_w(uint8_t v)
{
	b.bg_sx = (b.bg_sx & 0xff) | ((v & 0x02) << 7);
	b.sp16_sx = (b.sp16_sx & 0xff) | ((v & 0x01) << 8);
}
static void sgladiat_flip_w(uint8_t v)
{
	b.flip = (v >> 7) & 1;
	b.bg_pal = (uint8_t)(((v & 0xf) ^ 8) << 4);
	if (s_m == M_HAL21)
		b.bg_toff = (uint16_t)((v & 0x20) << 3);
}
static void marvins_palbank_w(uint8_t v)
{
	b.bg_pal = v & 0x70;
	b.fg_pal = (uint8_t)((v & 0x07) << 4);
}
static void aso_attrs_w(uint8_t v)
{
	b.flip = (v >> 5) & 1;
	jcross_msb_w(v);
}
static void tnk3_attrs_w(uint8_t v)
{
	b.flip = (v >> 7) & 1;
	b.tx_toff = (uint16_t)((v & 0x40) << 2);
	jcross_msb_w(v);
}
static void aso_bank_w(uint8_t v)
{
	b.bg_pal = (uint8_t)(((v & 0xf) ^ 8) << 4);
	b.bg_toff = (uint16_t)((v & 0x30) << 4);
}
static void ikari_unknown_w(uint8_t v)
{
	b.tx_pal = (uint8_t)((v & 0x01) << 4);
	b.tx_toff = (uint16_t)((v & 0x10) << 4);
}
static void gwar_txbank_w(uint8_t v)
{
	b.tx_pal = (uint8_t)((v & 0xf) << 4);
	b.tx_toff = (uint16_t)((v & 0x30) << 4);
	if (s_m == M_PSYCHOS)
		b.bg_pal = v & 0x80;
}
static void gwar_attrs_w(uint8_t v)
{
	b.flip = (v >> 2) & 1;
	b.sp32_sx = (b.sp32_sx & 0xff) | ((v & 0x80) << 1);
	b.sp16_sx = (b.sp16_sx & 0xff) | ((v & 0x40) << 2);
	b.sp32_sy = (b.sp32_sy & 0xff) | ((v & 0x20) << 3);
	b.sp16_sy = (b.sp16_sy & 0xff) | ((v & 0x10) << 4);
	b.bg_sx = (b.bg_sx & 0xff) | ((v & 0x02) << 7);
	b.bg_sy = (b.bg_sy & 0xff) | ((v & 0x01) << 8);
}
static void gwara_attrs_w(uint8_t v)
{
	b.flip = (v >> 4) & 1;
	b.bg_sx = (b.bg_sx & 0xff) | ((v & 0x02) << 7);
	b.bg_sy = (b.bg_sy & 0xff) | ((v & 0x01) << 8);
}
static void sp_msb_w(uint8_t v)   // (ikari_sp_scroll_msb_w, gwara_sp_scroll_msb_w)
{
	b.sp32_sx = (b.sp32_sx & 0xff) | ((v & 0x20) << 3);
	b.sp16_sx = (b.sp16_sx & 0xff) | ((v & 0x10) << 4);
	b.sp32_sy = (b.sp32_sy & 0xff) | ((v & 0x08) << 5);
	b.sp16_sy = (b.sp16_sy & 0xff) | ((v & 0x04) << 6);
}

// ---- the A / B memory maps ----
// RAM spans: a pointer for [lo, hi]
typedef struct { uint16_t lo, hi; uint8_t *base; } span_t;
static span_t s_span[2][12];
static int s_nspan[2];
static uint16_t s_romend[2];
static const uint8_t *s_rmap[2][256];

static void span(int cpu, uint16_t lo, uint16_t hi, uint8_t *base)
{
	span_t *s = &s_span[cpu][s_nspan[cpu]++];
	s->lo = lo;
	s->hi = hi;
	s->base = base;
}

static void maps_setup(void)
{
	s_nspan[0] = s_nspan[1] = 0;
	switch (s_m) {
	case M_MARVINS:
		for (int c = 0; c < 2; c++) {
			span(c, 0xc000, 0xcfff, b.spr); span(c, 0xd000, 0xd7ff, b.fg); span(c, 0xd800, 0xdfff, b.sh1);
			span(c, 0xe000, 0xe7ff, b.bg); span(c, 0xe800, 0xefff, b.sh2); span(c, 0xf000, 0xf7ff, b.tx);
		}
		s_romend[0] = s_romend[1] = 0x6000;
		break;
	case M_VANGRD2:
		span(0, 0xc000, 0xc7ff, b.spr); span(0, 0xd000, 0xd7ff, b.bg); span(0, 0xd800, 0xdfff, b.sh1);
		span(0, 0xe000, 0xe7ff, b.fg); span(0, 0xe800, 0xefff, b.sh2); span(0, 0xf000, 0xf7ff, b.tx);
		span(1, 0xc000, 0xc7ff, b.fg); span(1, 0xc800, 0xcfff, b.sh2); span(1, 0xd000, 0xd7ff, b.tx);
		span(1, 0xe000, 0xe7ff, b.spr); span(1, 0xf000, 0xf7ff, b.bg); span(1, 0xf800, 0xffff, b.sh1);
		s_romend[0] = 0x8000; s_romend[1] = 0xa000;
		break;
	case M_MADCRUSH:
		span(0, 0xc000, 0xc7ff, b.spr); span(0, 0xd000, 0xd7ff, b.fg); span(0, 0xd800, 0xdfff, b.sh2);
		span(0, 0xe000, 0xe7ff, b.bg); span(0, 0xe800, 0xefff, b.sh1); span(0, 0xf000, 0xf7ff, b.tx);
		span(1, 0xc000, 0xc7ff, b.spr); span(1, 0xc800, 0xcfff, b.sh2); span(1, 0xd000, 0xd7ff, b.fg);
		span(1, 0xe000, 0xe7ff, b.bg); span(1, 0xe800, 0xefff, b.sh1); span(1, 0xf000, 0xf7ff, b.tx);
		s_romend[0] = 0x8000; s_romend[1] = 0xa000;
		break;
	case M_JCROSS:
		span(0, 0xd800, 0xdfff, b.spr); span(0, 0xe000, 0xefff, b.bg); span(0, 0xf000, 0xf7ff, b.tx);
		span(1, 0xc000, 0xc7ff, b.spr); span(1, 0xc800, 0xd7ff, b.bg); span(1, 0xe000, 0xe7ff, b.tx);
		s_romend[0] = 0xa000; s_romend[1] = 0x8000;
		break;
	case M_SGLADIAT:
		span(0, 0xd800, 0xdfff, b.spr); span(0, 0xe000, 0xe7ff, b.bg); span(0, 0xe800, 0xefff, b.prv[0]);
		span(0, 0xf000, 0xf7ff, b.tx);
		span(1, 0xc000, 0xc7ff, b.spr); span(1, 0xc800, 0xcfff, b.bg); span(1, 0xe000, 0xe7ff, b.tx);
		s_romend[0] = 0xa000; s_romend[1] = 0x8000;
		break;
	case M_HAL21:
		span(0, 0xe000, 0xe7ff, b.spr); span(0, 0xe800, 0xf7ff, b.bg); span(0, 0xf800, 0xffff, b.tx);
		span(1, 0xc000, 0xc7ff, b.spr); span(1, 0xd000, 0xdfff, b.bg); span(1, 0xe800, 0xefff, b.tx);
		s_romend[0] = 0x8000; s_romend[1] = 0xa000;
		break;
	case M_ASO:
		span(0, 0xd800, 0xdfff, b.sh1); span(0, 0xe000, 0xe7ff, b.spr); span(0, 0xe800, 0xf7ff, b.bg);
		span(0, 0xf800, 0xffff, b.tx);
		span(1, 0xc800, 0xcfff, b.sh1); span(1, 0xd000, 0xd7ff, b.spr); span(1, 0xd800, 0xe7ff, b.bg);
		span(1, 0xf800, 0xffff, b.tx);
		s_romend[0] = s_romend[1] = 0xc000;
		break;
	case M_TNK3: case M_ATHENA: case M_FITEGOLF: case M_FITEGOLF2: case M_COUNTRYC:
		span(0, 0xd000, 0xd7ff, b.spr); span(0, 0xd800, 0xf7ff, b.bg); span(0, 0xf800, 0xffff, b.tx);
		span(1, 0xc800, 0xcfff, b.spr); span(1, 0xd000, 0xefff, b.bg); span(1, 0xf000, 0xf7ff, b.prv[1]);
		span(1, 0xf800, 0xffff, b.tx);
		s_romend[0] = s_romend[1] = 0xc000;
		break;
	case M_IKARI: case M_VICTROAD:
		for (int c = 0; c < 2; c++) {
			span(c, 0xd000, 0xd7ff, b.bg); span(c, 0xd800, 0xdfff, b.bg);   // (mirror 0x800)
			span(c, 0xe000, 0xf7ff, b.spr); span(c, 0xf800, 0xffff, b.tx);
		}
		s_romend[0] = s_romend[1] = 0xc000;
		break;
	case M_GWARA:
		for (int c = 0; c < 2; c++) {
			span(c, 0xc800, 0xcfff, b.tx); span(c, 0xd000, 0xd7ff, b.bg); span(c, 0xd800, 0xdfff, b.sh1);
			span(c, 0xe000, 0xf7ff, b.spr);
		}
		s_romend[0] = s_romend[1] = 0xc000;
		break;
	default:   // bermudat, psychos, gwar, chopper, tdfever
		for (int c = 0; c < 2; c++) {
			span(c, 0xd000, 0xd7ff, b.bg); span(c, 0xd800, 0xdfff, b.sh1); span(c, 0xe000, 0xf7ff, b.spr);
			span(c, 0xf800, 0xffff, b.tx);
		}
		s_romend[0] = s_romend[1] = 0xc000;
		break;
	}
	// the read maps (z80 read_map): what ab_r reads without a side effect, page by page — the ROM below romend (whole
	// pages of it), and the RAM spans from 0xd000 up (no machine's io_r handles an address there)
	for (int c = 0; c < 2; c++) {
		for (int pg = 0; pg < 256; pg++) {
			const uint32_t a = (uint32_t)pg << 8;
			const uint8_t *p = NULL;
			if (a < s_romend[c]) {
				if (a + 0xff < s_romend[c] && a + 0xff < s_rom_size[c])
					p = s_rom[c] + a;
			} else if (a >= 0xd000)
				for (int i = 0; i < s_nspan[c]; i++)
					if (a >= s_span[c][i].lo && a + 0xff <= s_span[c][i].hi) {
						p = s_span[c][i].base + (a - s_span[c][i].lo);
						break;
					}
			s_rmap[c][pg] = p;
		}
		s_cpu[c].read_map = s_rmap[c];
	}
}

static inline uint8_t *ram_at(int cpu, uint16_t a)
{
	for (int i = 0; i < s_nspan[cpu]; i++)
		if (a >= s_span[cpu][i].lo && a <= s_span[cpu][i].hi)
			return s_span[cpu][i].base + (a - s_span[cpu][i].lo);
	return NULL;
}

// MAME's maps of A (cpu 0) and B (cpu 1) apart from RAM / ROM: 1 = handled
static int io_r(int cpu, uint16_t a, uint8_t *v)
{
	*v = 0xff;
	const int me = cpu, other = cpu ^ 1;
	// the NMI trigger (read: the other CPU's NMI) / ack (write)
	uint16_t nmi = 0;
	switch (s_m) {
	case M_MARVINS: case M_VANGRD2: case M_MADCRUSH: nmi = 0x8700; break;
	case M_JCROSS: nmi = 0xa700; break;
	case M_SGLADIAT: nmi = cpu ? 0xa000 : 0xa700; break;
	case M_HAL21: nmi = cpu ? 0 : 0xc700; break;
	case M_ASO: case M_GWAR: case M_GWARA: case M_CHOPPERA: nmi = cpu ? 0xc000 : 0xc700; break;
	case M_IKARI: case M_VICTROAD: nmi = cpu ? 0xc000 : 0xc700; break;
	case M_BERMUDAT: case M_PSYCHOS: nmi = 0xc700; break;
	case M_CHOPPER1: nmi = cpu ? 0xc000 : 0xc700; break;
	default: nmi = cpu ? 0xc000 : 0xc700; break;   // tnk3 family, tdfever (B also c700 below)
	}
	if (cpu == 1 && (s_m == M_VANGRD2 || s_m == M_MADCRUSH))
		nmi = 0;   // (B has no trigger there)
	if ((nmi && a == nmi) || (cpu == 1 && a == 0xc700 &&
	    (s_m == M_TNK3 || s_m == M_ATHENA || s_m == M_FITEGOLF || s_m == M_FITEGOLF2 || s_m == M_COUNTRYC ||
	     s_m == M_TDFEVER || s_m == M_TDFEVER2))) {
		// (set_input_line from a handler: MAME syncs the CPUs at that time; the other one, if behind, takes the NMI
		// once it gets there, and this one stops here)
		if ((long)(s_cpu[other].cyc - s_cpu[me].cyc) >= 0)
			nmi_set(other, 1);
		else {
			b.pend[other] = 1;
			b.pend_t[other] = s_cpu[me].cyc;
		}
		z80_break = 1;
		return 1;
	}
	if (cpu == 1) {
		if (s_m == M_IKARI || s_m == M_VICTROAD)
			goto ikari_common;
		if (s_m == M_BERMUDAT || s_m == M_PSYCHOS)
			goto bermudat_common;
		return 0;
	}
	switch (s_m) {
	case M_MARVINS: case M_VANGRD2: case M_MADCRUSH:
		if (a >= 0x8000 && a <= 0x8500 && !(a & 0xff)) {
			static const int8_t map[6] = { 0, 1, 2, -1, 10, 11 };
			const int n = map[(a >> 8) & 7];
			if (n >= 0) { *v = in_r(n); return 1; }
		}
		return 0;
	case M_JCROSS: case M_SGLADIAT: case M_HAL21: {
		const uint16_t base = s_m == M_HAL21 ? 0xc000 : 0xa000;
		if (a >= base && a <= base + 0x500 && !(a & 0xff)) {
			static const int8_t map[6] = { 0, 1, 2, -1, 10, 11 };
			const int n = map[(a - base) >> 8];
			if (n >= 0) { *v = in_r(n); return 1; }
		}
		return 0;
	}
	case M_TDFEVER: case M_TDFEVER2:
		if (a >= 0xc000 && a <= 0xc480 && !(a & 0x7f)) { *v = in_r((a - 0xc000) >> 7); return 1; }
		if (a == 0xc580) { *v = in_r(10); return 1; }
		if (a == 0xc600) { *v = in_r(11); return 1; }
		return 0;
	default:
		switch (a) {
		case 0xc000: *v = in_r(0); return 1;
		case 0xc100: *v = in_r(1); return 1;
		case 0xc200: *v = in_r(2); return 1;
		case 0xc300: if (s_m == M_ASO) return 0; *v = in_r(3); return 1;
		case 0xc500: *v = in_r(10); return 1;
		case 0xc600: *v = in_r(11); return 1;
		}
		if (s_m == M_IKARI || s_m == M_VICTROAD)
			goto ikari_common;
		if (s_m == M_BERMUDAT || s_m == M_PSYCHOS || s_m == M_CHOPPER1)
			goto bermudat_a;
		return 0;
	}
ikari_common:
	if (a >= 0xce00 && a <= 0xcea0 && !(a & 0x1f)) { *v = hf_check8((a - 0xce00) >> 5); return 1; }
	if (a == 0xcee0) {   // (hardflags7_r)
		*v = (uint8_t)(hf_check(48) | hf_check(49) << 1 | hf_check(48) << 4 | hf_check(49) << 5);
		return 1;
	}
	return 0;
bermudat_a:
	if (cpu == 0 && s_m != M_CHOPPER1) {
		if (a >= 0xcb00 && a <= 0xcb70 && !(a & 0xf)) { *v = tf_check8(1, (a - 0xcb00) >> 4); return 1; }
		if (a >= 0xccc0 && a <= 0xccf0 && !(a & 0xf)) { *v = tf_check8(0, (a - 0xccc0) >> 4); return 1; }
	}
	return 0;
bermudat_common:
	return 0;
}

static int io_w(int cpu, uint16_t a, uint8_t v)
{
	// the NMI acks
	switch (s_m) {
	case M_MARVINS: if (a == 0x8700) { nmi_set(cpu, 0); return 1; } break;
	case M_VANGRD2: if (cpu == 0 ? a == 0x8700 : (a == 0x8700 || a == 0xa000)) { nmi_set(cpu, 0); return 1; } break;
	case M_MADCRUSH: if (cpu == 0 ? a == 0x8700 : a == 0xa000) { nmi_set(cpu, 0); return 1; } break;
	case M_JCROSS: if (a == 0xa700) { nmi_set(cpu, 0); return 1; } break;
	case M_SGLADIAT: if (a == (cpu ? 0xa000 : 0xa700)) { nmi_set(cpu, 0); return 1; } break;
	case M_HAL21: if (a == (cpu ? 0xa000 : 0xc700)) { nmi_set(cpu, 0); return 1; } break;
	case M_BERMUDAT: case M_PSYCHOS: if (a == 0xc700) { nmi_set(cpu, 0); return 1; } break;
	case M_TNK3: case M_ATHENA: case M_FITEGOLF: case M_FITEGOLF2: case M_COUNTRYC: case M_TDFEVER: case M_TDFEVER2:
		if (a == 0xc700 || (cpu == 1 && a == 0xc000)) { nmi_set(cpu, 0); return 1; }
		break;
	default:
		if (a == (cpu ? 0xc000 : 0xc700)) { nmi_set(cpu, 0); return 1; }
		break;
	}
	switch (s_m) {
	case M_MARVINS:
		if (cpu == 0) {
			if (a == 0x6000) { marvins_palbank_w(v); return 1; }
			if (a == 0x8300) { soundlatch_w(v); return 1; }
			if (a == 0x8600) { b.flip = v >> 7; return 1; }
		}
		if (a >= 0xf800 && !(a & 0xff))
			switch (a >> 8) {
			case 0xf8: LO(b.sp16_sy, v); return 1;
			case 0xf9: LO(b.sp16_sx, v); return 1;
			case 0xfa: LO(b.fg_sy, v); return 1;
			case 0xfb: LO(b.fg_sx, v); return 1;
			case 0xfc: LO(b.bg_sy, v); return 1;
			case 0xfd: LO(b.bg_sx, v); return 1;
			case 0xfe: b.split = v; return 1;
			case 0xff: marvins_msb_w(v); return 1;
			}
		return 0;
	case M_VANGRD2:
		if (cpu == 0) {
			if (a == 0x8300) { soundlatch_w(v); return 1; }
			if ((a & 0xff00) == 0x8600) { b.flip = v >> 7; return 1; }
			if ((a & 0xff00) == 0xc800) { marvins_palbank_w(v); return 1; }
			if (a >= 0xf800)
				switch (a >> 8) {
				case 0xf8: LO(b.bg_sy, v); return 1;
				case 0xf9: LO(b.bg_sx, v); return 1;
				case 0xfa: b.split = v; return 1;
				case 0xfb: marvins_msb_w(v); return 1;
				case 0xfc: LO(b.sp16_sy, v); return 1;
				case 0xfd: LO(b.sp16_sx, v); return 1;
				case 0xfe: LO(b.fg_sy, v); return 1;
				case 0xff: LO(b.fg_sx, v); return 1;
				}
		} else if (a >= 0xd800 && a < 0xe000 && !(a & 0xff))
			switch (a >> 8) {
			case 0xd8: LO(b.bg_sy, v); return 1;
			case 0xd9: LO(b.bg_sx, v); return 1;
			case 0xda: b.split = v; return 1;
			case 0xdb: marvins_msb_w(v); return 1;
			case 0xdc: LO(b.sp16_sy, v); return 1;
			case 0xdd: LO(b.sp16_sx, v); return 1;
			case 0xde: LO(b.fg_sy, v); return 1;
			case 0xdf: LO(b.fg_sx, v); return 1;
			}
		return 0;
	case M_MADCRUSH:
		if (cpu == 0) {
			if (a == 0x8300) { soundlatch_w(v); return 1; }
			if ((a & 0xff00) == 0x8600) { b.flip = v >> 7; return 1; }
		}
		if ((a & 0xff00) == 0xc800) { marvins_palbank_w(v); return 1; }   // (B: over its RAM)
		if (a >= 0xf800 && !(a & 0xff))
			switch (a >> 8) {
			case 0xf8: LO(b.sp16_sy, v); return 1;
			case 0xf9: LO(b.sp16_sx, v); return 1;
			case 0xfa: LO(b.fg_sy, v); return 1;
			case 0xfb: LO(b.fg_sx, v); return 1;
			case 0xfc: LO(b.bg_sy, v); return 1;
			case 0xfd: LO(b.bg_sx, v); return 1;
			case 0xfe: b.split = v; return 1;
			case 0xff: marvins_msb_w(v); return 1;
			}
		return 0;
	case M_JCROSS: case M_SGLADIAT: case M_HAL21: {
		const uint16_t base = s_m == M_HAL21 ? 0xc000 : 0xa000;
		if (cpu == 0) {
			if (a == base + 0x300) { soundlatch_w(v); return 1; }
			if (a == base + 0x600) { sgladiat_flip_w(v); return 1; }
		} else if (s_m == M_SGLADIAT && a == 0xa600) { sgladiat_flip_w(v); return 1; }
		const uint16_t r = (s_m == M_SGLADIAT && cpu == 1) ? 0xd800 : (cpu == 0 ? 0xd000 : 0);
		if (r && a >= r + 0x300 && a <= r + 0x700 && !(a & 0xff))
			switch ((a - r) >> 8) {
			case 3: if (s_m == M_SGLADIAT) sgladiat_msb_w(v); else jcross_msb_w(v); return 1;
			case 4: LO(b.sp16_sy, v); return 1;
			case 5: LO(b.sp16_sx, v); return 1;
			case 6: LO(b.bg_sy, v); return 1;
			case 7: LO(b.bg_sx, v); return 1;
			}
		return 0;
	}
	case M_ASO:
		if (cpu == 1) return 0;
		switch (a) {
		case 0xc400: soundlatch_w(v); return 1;
		case 0xc800: aso_attrs_w(v); return 1;
		case 0xc900: LO(b.sp16_sy, v); return 1;
		case 0xca00: LO(b.sp16_sx, v); return 1;
		case 0xcb00: LO(b.bg_sy, v); return 1;
		case 0xcc00: LO(b.bg_sx, v); return 1;
		case 0xcf00: aso_bank_w(v); return 1;
		}
		return 0;
	case M_TNK3: case M_ATHENA: case M_FITEGOLF: case M_FITEGOLF2: case M_COUNTRYC:
		if (cpu == 1) return 0;
		switch (a) {
		case 0xc300: if (s_m == M_COUNTRYC) b.tb_sel = v & 1; return 1;
		case 0xc400: soundlatch_w(v); return 1;
		case 0xc800: tnk3_attrs_w(v); return 1;
		case 0xc900: LO(b.sp16_sy, v); return 1;
		case 0xca00: LO(b.sp16_sx, v); return 1;
		case 0xcb00: LO(b.bg_sy, v); return 1;
		case 0xcc00: LO(b.bg_sx, v); return 1;
		}
		return 0;
	case M_IKARI: case M_VICTROAD:
		switch (a) {
		case 0xc980: ikari_unknown_w(v); return 1;
		case 0xcc00: LO(b.hf_y, v); return 1;
		case 0xcc80: LO(b.hf_x, v); return 1;
		case 0xcd80:
			b.hf_x = (b.hf_x & 0xff) | ((v & 0x80) << 1);
			b.hf_y = (b.hf_y & 0xff) | ((v & 0x40) << 2);
			return 1;
		}
		if (cpu == 1) return 0;
		switch (a) {
		case 0xc300: return 1;
		case 0xc400: soundlatch_w(v); return 1;
		case 0xc800: LO(b.bg_sy, v); return 1;
		case 0xc880: LO(b.bg_sx, v); return 1;
		case 0xc900:
			b.bg_sx = (b.bg_sx & 0xff) | ((v & 0x02) << 7);
			b.bg_sy = (b.bg_sy & 0xff) | ((v & 0x01) << 8);
			return 1;
		case 0xca00: LO(b.sp16_sy, v); return 1;
		case 0xca80: LO(b.sp16_sx, v); return 1;
		case 0xcb00: LO(b.sp32_sy, v); return 1;
		case 0xcb80: LO(b.sp32_sx, v); return 1;
		case 0xcd00: sp_msb_w(v); return 1;
		}
		return 0;
	case M_GWARA:
		if (a == 0xf8c0) { gwar_txbank_w(v); return 1; }
		if (cpu == 1) return 0;
		switch (a) {
		case 0xc300: return 1;
		case 0xc400: soundlatch_w(v); return 1;
		case 0xf800: LO(b.bg_sy, v); return 1;
		case 0xf840: LO(b.bg_sx, v); return 1;
		case 0xf880: gwara_attrs_w(v); return 1;
		case 0xf900: LO(b.sp16_sy, v); return 1;
		case 0xf940: LO(b.sp16_sx, v); return 1;
		case 0xf980: LO(b.sp32_sy, v); return 1;
		case 0xf9c0: LO(b.sp32_sx, v); return 1;
		case 0xfa80: sp_msb_w(v); return 1;
		case 0xfac0: b.split = v; return 1;
		}
		return 0;
	case M_TDFEVER: case M_TDFEVER2:
		if (a == 0xc8c0) { gwar_txbank_w(v); return 1; }
		if (cpu == 1) return 0;
		switch (a) {
		case 0xc500: soundlatch_w(v); return 1;
		case 0xc680: return 1;
		case 0xc800: LO(b.bg_sy, v); return 1;
		case 0xc840: LO(b.bg_sx, v); return 1;
		case 0xc880: gwara_attrs_w(v); return 1;
		case 0xc900:
			b.sp32_sy = (b.sp32_sy & 0xff) | ((v & 0x80) << 1);
			b.sp32_sx = (b.sp32_sx & 0xff) | ((v & 0x40) << 2);
			return 1;
		case 0xc980: LO(b.sp32_sy, v); return 1;
		case 0xc9c0: LO(b.sp32_sx, v); return 1;
		}
		return 0;
	default: {   // bermudat, psychos (bermudat maps on both), gwar, chopper1 / choppera
		if (a == 0xc8c0) { gwar_txbank_w(v); return 1; }
		const int bermuda = s_m == M_BERMUDAT || s_m == M_PSYCHOS || (s_m == M_CHOPPER1 && cpu == 0);
		if (bermuda) {   // (bermudat_common_map)
			switch (a) {
			case 0xc800: LO(b.bg_sy, v); return 1;
			case 0xc840: LO(b.bg_sx, v); return 1;
			case 0xc880: gwara_attrs_w(v); return 1;
			case 0xc900: LO(b.sp16_sy, v); return 1;
			case 0xc940: LO(b.sp16_sx, v); return 1;
			case 0xc980: LO(b.sp32_sy, v); return 1;
			case 0xc9c0: LO(b.sp32_sx, v); return 1;
			case 0xca80: sp_msb_w(v); return 1;
			}
		}
		if (cpu == 1) return 0;
		switch (a) {
		case 0xc300: return 1;
		case 0xc400: soundlatch_w(v); return 1;
		case 0xcac0: b.split = v; return 1;
		}
		if (bermuda)
			switch (a) {
			case 0xca00: LO(b.tc16_y, v); return 1;
			case 0xca40: LO(b.tc16_x, v); return 1;
			case 0xcc00: LO(b.tc32_y, v); return 1;
			case 0xcc40: LO(b.tc32_x, v); return 1;
			case 0xcc80:
				b.tc16_x = (b.tc16_x & 0xff) | ((v & 0x80) << 1);
				b.tc16_y = (b.tc16_y & 0xff) | ((v & 0x40) << 2);
				b.tc32_x = (b.tc32_x & 0xff) | ((v & 0x80) << 1);
				b.tc32_y = (b.tc32_y & 0xff) | ((v & 0x40) << 2);
				return 1;
			}
		else
			switch (a) {   // (gwar_cpuA_map)
			case 0xc800: LO(b.bg_sy, v); return 1;
			case 0xc840: LO(b.bg_sx, v); return 1;
			case 0xc880: gwar_attrs_w(v); return 1;
			case 0xc900: LO(b.sp16_sy, v); return 1;
			case 0xc940: LO(b.sp16_sx, v); return 1;
			case 0xc980: LO(b.sp32_sy, v); return 1;
			case 0xc9c0: LO(b.sp32_sx, v); return 1;
			}
		return 0;
	}
	}
}

static uint8_t ab_r(int cpu, uint16_t a)
{
	if (a < s_romend[cpu])
		return a < s_rom_size[cpu] ? s_rom[cpu][a] : 0xff;
	uint8_t v;
	if (io_r(cpu, a, &v))
		return v;
	const uint8_t *p = ram_at(cpu, a);
	return p ? *p : 0xff;
}
static void ab_w(int cpu, uint16_t a, uint8_t v)
{
	if (a < s_romend[cpu] && !(s_m == M_VANGRD2 && cpu == 1 && a == 0x8700))
		return;
	if (io_w(cpu, a, v))
		return;
	uint8_t *p = ram_at(cpu, a);
	if (p)
		*p = v;
}
static uint8_t a_r(void *u, uint16_t a) { (void)u; return ab_r(0, a); }
static void a_w(void *u, uint16_t a, uint8_t v) { (void)u; ab_w(0, a, v); }
static uint8_t b_r(void *u, uint16_t a) { (void)u; return ab_r(1, a); }
static void b_w(void *u, uint16_t a, uint8_t v) { (void)u; ab_w(1, a, v); }
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the SNK wave generator ----
static void wave_w(int offset, uint8_t data)
{
	if (offset == 0)
		b.wv_freq = (uint16_t)((b.wv_freq & 0x03f) | ((data & 0xfc) << 4));
	else if (offset == 1)
		b.wv_freq = (uint16_t)((b.wv_freq & 0xfc0) | (data & 0x3f));
	else if (offset <= 5) {   // (update_waveform)
		const int o = offset - 2;
		b.wv_form[o * 2] = (int16_t)(((data & 0x70) >> 4) << 4);
		b.wv_form[o * 2 + 1] = (int16_t)((data & 0x07) << 4);
		b.wv_form[14 - o * 2] = (int16_t)~b.wv_form[o * 2 + 1];
		b.wv_form[15 - o * 2] = (int16_t)~b.wv_form[o * 2];
	}
}
// the output over that many 8 MHz clocks (MAME's sample sums 256 of them, out of 32768)
static int wave_run(uint32_t clocks)
{
	if (b.wv_freq == 0xfff || !clocks)
		return 0;
	int32_t out = 0;
	uint32_t loops = clocks;
	while (loops > 0) {
		const uint32_t steps = 0x1000u - b.wv_counter;
		if (steps <= loops) {
			out += b.wv_form[b.wv_pos] * (int32_t)steps;
			b.wv_counter = b.wv_freq;
			b.wv_pos = (b.wv_pos + 1) & 15;
			loops -= steps;
		} else {
			out += b.wv_form[b.wv_pos] * (int32_t)loops;
			b.wv_counter = (uint16_t)(b.wv_counter + loops);
			loops = 0;
		}
	}
	return (int)((int64_t)out * 256 / (int32_t)clocks);
}

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	switch (s_s) {
	case S_MARVINS:
		if (a < 0x4000) break;
		if (a == 0x4000) { b.pending = 0; b.irq[2] = 0; return b.latch; }
		if (a == 0xa000) { nmi_set(2, 0); return 0xff; }
		if (a >= 0xe000 && a < 0xe800) return b.sram[a - 0xe000];
		return 0xff;
	case S_JCROSS: case S_HAL21:
		if (a < 0x4000) break;
		if (a >= 0x8000 && a < 0x8800) return b.sram[a - 0x8000];
		if (a == 0xa000) { b.status &= ~4; snd_update(); return b.latch; }
		if (a == 0xc000) { b.status &= ~8; snd_update(); return 0xff; }
		return 0xff;
	case S_TNK3: case S_ASO: {
		const int aso = s_s == S_ASO;
		if (a < (aso ? 0xc000 : 0x8000)) break;
		if (!aso && a >= 0x8000 && a < 0x8800) return b.sram[a - 0x8000];
		if (aso && a >= 0xc000 && a < 0xc800) return b.sram[a - 0xc000];
		const uint16_t base = aso ? 0xf000 : 0xe000;
		if (a == (aso ? 0xd000 : 0xa000)) return b.latch;
		if (a == (aso ? 0xe000 : 0xc000)) { b.latch = 0; b.status &= ~4; snd_update(); return 0xff; }   // (busy_clear)
		if (a == base || a == base + 1) return rbx_ym_read(0, a & 1);
		if (a == base + 4) { b.status &= ~8; snd_update(); return 0xff; }
		if (a == base + 6) { b.status &= ~1; snd_update(); return 0xff; }
		return 0xff;
	}
	default:
		if (a < 0xc000) break;
		if (a < 0xd000) return b.sram[a - 0xc000];
		if (a == 0xe000) return b.latch;
		if (a == 0xf800) return b.status;
		if (a == 0xe800 && s_ym_type[0] >= 0) return rbx_ym_read(0, 0);
		if (a == 0xf000 && s_ym_type[1] >= 0) return rbx_ym_read(s_ym_type[0] >= 0 ? 1 : 0, 0);
		return 0xff;
	}
	return a < s_rom_size[2] ? s_rom[2][a] : 0xff;
}

static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	switch (s_s) {
	case S_MARVINS:
		if (a == 0x8000 || a == 0x8001) ay8910_write(&s_ay[0], a & 1, v);
		else if (a >= 0x8002 && a <= 0x8007) wave_w(a - 0x8002, v);
		else if (a == 0x8008 || a == 0x8009) ay8910_write(&s_ay[1], a & 1, v);
		else if (a >= 0xe000 && a < 0xe800) b.sram[a - 0xe000] = v;
		return;
	case S_JCROSS: case S_HAL21:
		if (a >= 0x8000 && a < 0x8800) b.sram[a - 0x8000] = v;
		else if (a == 0xe000 || a == 0xe001) ay8910_write(&s_ay[0], a & 1, v);
		else if ((s_s == S_JCROSS && (a == 0xe004 || a == 0xe005)) || (s_s == S_HAL21 && (a == 0xe008 || a == 0xe009)))
			ay8910_write(&s_ay[1], a & 1, v);
		return;
	case S_TNK3: case S_ASO: {
		const int aso = s_s == S_ASO;
		if (!aso && a >= 0x8000 && a < 0x8800) b.sram[a - 0x8000] = v;
		else if (aso && a >= 0xc000 && a < 0xc800) b.sram[a - 0xc000] = v;
		else if (a == (aso ? 0xf000 : 0xe000) || a == (aso ? 0xf001 : 0xe001)) rbx_ym_write(0, a & 1, v);
		return;
	}
	default:
		if (a >= 0xc000 && a < 0xd000) { b.sram[a - 0xc000] = v; return; }
		if (a == 0xf800) {   // (sound_status_w)
			if (!(v & 0x10)) b.status &= ~1;
			if (!(v & 0x20)) b.status &= ~2;
			if (!(v & 0x40)) b.status &= ~4;
			if (!(v & 0x80)) b.status &= ~8;
			snd_update();
			return;
		}
		if (s_ym_type[0] >= 0 && (a == 0xe800 || a == 0xec00)) { rbx_ym_write(0, a == 0xec00, v); return; }
		if (s_ym_type[1] >= 0 && (a == 0xf000 || a == 0xf400)) {
			rbx_ym_write(s_ym_type[0] >= 0 ? 1 : 0, a == 0xf400, v);
			return;
		}
		return;
	}
}
static uint8_t s_in(z80 *z, uint8_t p)
{
	(void)z;
	if (s_s == S_JCROSS && p == 0)   // (sgladiat_sound_irq_ack_r)
		b.irq[2] = 0;
	return 0xff;
}

// ---- video ----
// a tile's pixels (the element number wrapped as MAME's gfx code % elements: no division when in range)
static inline const uint8_t *tile_px(const rbx_gfx *g, uint32_t code)
{
	return g->pix + (size_t)rbx_wrap(code, g->count) * (size_t)(g->width * g->height);
}

// a scrolling layer's line from the tilemap pixel column TX0 (width 512), a tile span at a time: GET(col, src, base)
// gives the tile's row pixels (NULL: all pen 15) and its pen base; TRANSPARENT: pen 15 not drawn
#define LAYER_LINE(D, TW, TX0, GET, TRANSPARENT) do { \
	int x_ = 0, tx_ = (TX0) & 511; \
	while (x_ < s_w) { \
		const int px0_ = tx_ & ((TW) - 1); \
		int n_ = (TW) - px0_; \
		if (n_ > s_w - x_) n_ = s_w - x_; \
		const uint8_t *src_; int base_; \
		GET(tx_ / (TW), src_, base_); \
		uint16_t *dp_ = (D) + x_; \
		if (!src_) { if (!(TRANSPARENT)) for (int k_ = 0; k_ < n_; k_++) dp_[k_] = (uint16_t)(base_ + 15); } \
		else { src_ += px0_; \
			if (TRANSPARENT) { for (int k_ = 0; k_ < n_; k_++) if (src_[k_] != 15) dp_[k_] = (uint16_t)(base_ + src_[k_]); } \
			else for (int k_ = 0; k_ < n_; k_++) dp_[k_] = (uint16_t)(base_ + src_[k_]); } \
		x_ += n_; tx_ = (tx_ + n_) & 511; \
	} } while (0)

// a sprite with MAME's drawmode table (transtable): source / shadow / none
static void draw_spr(const rbx_gfx *g, uint32_t code, int base, int flipx, int flipy, int sx, int sy)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, sz = g->width;
	const uint8_t *t = tile_px(g, code);
	const int xa = sx < 0 ? -sx : 0, xb = sx + sz > s_w ? s_w - sx : sz;   // (the columns on the screen)
	if (xa >= xb)
		return;
	for (int yy = 0; yy < sz; yy++) {
		const int y = sy + yy - s_y0;
		if (y < 0 || y >= s_h)
			continue;
		const uint8_t *row = t + (flipy ? sz - 1 - yy : yy) * sz;
		uint16_t *d = bm + y * pitch;
		for (int xx = xa; xx < xb; xx++) {
			const int x = sx + xx;
			const uint8_t p = row[flipx ? sz - 1 - xx : xx];
			const uint8_t m = s_dmode[p];
			if (m == 0)
				d[x] = (uint16_t)(base + p);
			else if (m == 1) {
				const uint16_t o = d[x];
				if (o >= s_shadow_lo && o < s_shadow_hi)
					d[x] = (uint16_t)(s_shadow_add ? o + s_shadow_add : (o | 0x200));
			}
		}
	}
}

// the 36 x 28 text layer (marvins_tx_scan_cols): pen 15 transparent, the side columns opaque
static void draw_tx36(int pal_base, int use_code_color)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < s_h; y++) {
		const int ty = (y + s_y0 - 8 + 224) % 224, row = ty >> 3;
		uint16_t *d = bm + y * pitch;
		for (int cx = 0; cx < s_w >> 3; cx++) {   // (36 columns, no scroll)
			const int col = cx - 2;
			const int idx = (col & 0x20) ? 0x400 + row + ((col & 0x1f) << 5) : row + (col << 5);
			const uint8_t c = s_snap->tx[idx];
			const uint8_t *src = tile_px(&s_tx, (uint32_t)(s_snap->tx_toff + c)) + (ty & 7) * 8;
			const int base = pal_base + s_snap->tx_pal + (use_code_color ? (c >> 5) * 16 : 0);
			uint16_t *dp = d + cx * 8;
			if (idx & 0x400)
				for (int k = 0; k < 8; k++)
					dp[k] = (uint16_t)(base + src[k]);
			else
				for (int k = 0; k < 8; k++)
					if (src[k] != 15)
						dp[k] = (uint16_t)(base + src[k]);
		}
	}
}

static void flip_picture(void)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < s_h / 2; y++) {
		uint16_t *p = bm + y * pitch, *q = bm + (s_h - 1 - y) * pitch;
		for (int x = 0; x < s_w; x++) {
			const uint16_t t = p[x];
			p[x] = q[s_w - 1 - x];
			q[s_w - 1 - x] = t;
		}
	}
}

static void marvins_sprites(int from, int to)
{
	const uint8_t *src = s_snap->spr;
	for (int i = from; i < to; i++) {
		const uint8_t *r = src + i * 4;
		const uint8_t attr = r[3];
		int sx = s_snap->sp16_sx + 301 - 15 - r[2] + ((attr & 0x80) ? 256 : 0);
		int sy = -s_snap->sp16_sy - 8 + r[0];
		sx &= 0x1ff;
		sy &= 0xff;
		if (sx > 512 - 16) sx -= 512;
		if (sy > 256 - 16) sy -= 256;
		draw_spr(&s_sp16, r[1], (attr & 0xf) * 8, 0, (attr >> 5) & 1, sx, sy);
	}
}

static void tnk3_sprites(int xs, int ys)
{
	const int n = (s_m == M_JCROSS || s_m == M_SGLADIAT) ? 25 : 50;
	const int ymask = s_m == M_SGLADIAT ? 0xff : 0x1ff;
	for (int offs = 0; offs < n * 4; offs += 4) {
		const uint8_t *r = s_snap->spr + offs;
		uint32_t tile = r[1];
		const uint8_t attr = r[3];
		int sx = xs + 301 - 16 - r[2], sy = -ys + 7 - 16 + r[0];
		sx += (attr & 0x80) << 1;
		sy += (attr & 0x10) << 4;
		int yflip = 0;
		if (s_sp16.count > 256)
			tile |= (attr & 0x40) << 2;
		if (s_sp16.count > 512)
			tile |= (attr & 0x20) << 4;
		else
			yflip = (attr >> 5) & 1;
		sx &= 0x1ff;
		sy &= ymask;
		if (sx > 512 - 16) sx -= 512;
		if (sy > (ymask + 1) - 16) sy -= ymask + 1;
		draw_spr(&s_sp16, tile, (attr & 0xf) * 8, 0, yflip, sx, sy);
	}
}

static void ikari_sprites(int start, int xs, int ys, const uint8_t *src, const rbx_gfx *g, int base)
{
	const int size = g->width;
	for (int w = start * 4; w < (start + 25) * 4; w += 4) {
		uint32_t tile = src[w + 1];
		const uint8_t attr = src[w + 3];
		int sx = xs + 300 - size - src[w + 2], sy = -ys + 7 - size + src[w];
		sx += (attr & 0x80) << 1;
		sy += (attr & 0x10) << 4;
		tile |= size == 16 ? (attr & 0x60) << 3 : (attr & 0x40) << 2;
		sx &= 0x1ff;
		sy &= 0x1ff;
		if (sx > 512 - size) sx -= 512;
		if (sy > 512 - size) sy -= 512;
		draw_spr(g, tile, base + (attr & 0xf) * 8, 0, 0, sx, sy);
	}
}

static void tdfever_sprites(int xs, int ys, const uint8_t *src, const rbx_gfx *g, int base, int hw_xflip, int from, int to)
{
	const int size = g->width;
	for (int w = from * 4; w < to * 4; w += 4) {
		uint32_t tile = src[w + 1];
		const uint8_t attr = src[w + 3];
		uint32_t color = attr & 0x0f;
		int sx = -xs - 9 + src[w + 2], sy = -ys + 1 - size + src[w];
		sx += (attr & 0x80) << 1;
		sy += (attr & 0x10) << 4;
		if (size == 16) {
			tile |= ((attr & 0x08) << 5) | ((attr & 0x60) << 4);
			color &= 7;
			if (from == 0)
				color |= 8;
		} else
			tile |= (attr & 0x60) << 3;
		if (hw_xflip)
			sx = 495 - size - sx;
		sx &= 0x1ff;
		sy &= 0x1ff;
		if (sx > 512 - size) sx -= 512;
		if (sy > 512 - size) sy -= 512;
		draw_spr(g, tile, base + (int)color * 16, hw_xflip, 0, sx, sy);
	}
}

static void sn_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	switch (s_v) {
	case V_MARVINS: {
		for (int layer = 0; layer < 2; layer++) {   // bg (opaque), sprites below the split, fg (pen 15 clear)
			const rbx_gfx *g = layer ? &s_fgt : &s_bgt;
			const uint8_t *ram = layer ? s_snap->fg : s_snap->bg;
			const int sxs = (layer ? s_snap->fg_sx : s_snap->bg_sx) - 15, sys = (layer ? s_snap->fg_sy : s_snap->bg_sy) - 8;
			const int base = layer ? 0x080 + s_snap->fg_pal : 0x100 + s_snap->bg_pal;
			for (int y = 0; y < s_h; y++) {
				const int ty = (y + s_y0 + sys) & 255;
				uint16_t *d = bm + y * pitch;
#define GET_M(col, src, b) do { src = tile_px(g, ram[(col) * 32 + (ty >> 3)]) + (ty & 7) * 8; b = base; } while (0)
				LAYER_LINE(d, 8, sxs, GET_M, layer);
#undef GET_M
			}
			if (!layer)
				marvins_sprites(0, s_snap->split >> 2);
			else
				marvins_sprites(s_snap->split >> 2, 25);
		}
		draw_tx36(0x180, 1);
		break;
	}
	case V_TNK3: {
		const int tnk3bg = s_m >= M_TNK3;
		const int hgt = s_m == M_SGLADIAT ? 256 : 512;
		const int dx = s_m == M_ASO ? 15 + 256 : 15;
		for (int y = 0; y < s_h; y++) {
			const int ty = (y + s_y0 + s_snap->bg_sy - 8) & (hgt - 1);
			uint16_t *d = bm + y * pitch;
#define GET_T(col, src, b) do { \
				const int i = (col) * (hgt >> 3) + (ty >> 3); \
				uint32_t code; int color; \
				if (tnk3bg) { \
					const uint8_t attr = s_snap->bg[2 * i + 1]; \
					code = s_snap->bg[2 * i] | ((attr & 0x30) << 4); \
					color = ((attr & 0xf) ^ 8) * 16; \
				} else { \
					code = s_snap->bg_toff + s_snap->bg[i]; \
					color = s_snap->bg_pal; \
				} \
				src = tile_px(&s_bgt, code) + (ty & 7) * 8; b = 0x080 + color; } while (0)
			LAYER_LINE(d, 8, s_snap->bg_sx - dx, GET_T, 0);
#undef GET_T
		}
		tnk3_sprites(s_snap->sp16_sx + (s_m == M_FITEGOLF2), s_snap->sp16_sy);
		draw_tx36(0x180, 1);
		break;
	}
	case V_IKARI:
		for (int y = 0; y < s_h; y++) {
			const int ty = (y + s_y0 + s_snap->bg_sy - 8) & 511;
			uint16_t *d = bm + y * pitch;
#define GET_I(col, src, b) do { \
				const int i = (col) * 32 + (ty >> 4); \
				const uint8_t attr = s_snap->bg[2 * i + 1]; \
				src = tile_px(&s_bgt, s_snap->bg[2 * i] | ((attr & 0x03) << 8)) + (ty & 15) * 16; \
				b = 0x100 + ((attr & 0x70) >> 4) * 16; } while (0)
			LAYER_LINE(d, 16, s_snap->bg_sx - 15, GET_I, 0);
#undef GET_I
		}
		ikari_sprites(0, s_snap->sp16_sx, s_snap->sp16_sy, s_snap->spr + 0x800, &s_sp16, 0x000);
		ikari_sprites(0, s_snap->sp32_sx, s_snap->sp32_sy, s_snap->spr, &s_sp32, 0x080);
		ikari_sprites(25, s_snap->sp16_sx, s_snap->sp16_sy, s_snap->spr + 0x800, &s_sp16, 0x000);
		draw_tx36(0x180, 0);
		break;
	default: {   // V_GWAR, V_TDFEVER
		const int td = s_v == V_TDFEVER;
		const int bgbase = td ? 0x200 : 0x300;
		for (int y = 0; y < s_h; y++) {
			const int ty = (y + s_snap->bg_sy) & 511;
			uint16_t *d = bm + y * pitch;
#define GET_G(col, src, b) do { \
				const int i = (col) * 32 + (ty >> 4); \
				const uint8_t attr = s_snap->bg[2 * i + 1]; \
				const uint32_t code = s_snap->bg[2 * i] | ((attr & 0x0f) << 8); \
				int color = (attr & 0xf0) >> 4; \
				if (s_m == M_PSYCHOS) \
					color &= 7; \
				src = code < s_bgt.count ? s_bgt.pix + (size_t)code * 256 + (ty & 15) * 16 : NULL; \
				b = bgbase + (s_m == M_PSYCHOS ? s_snap->bg_pal : 0) + color * 16; } while (0)
			LAYER_LINE(d, 16, s_snap->bg_sx - 16, GET_G, 0);
#undef GET_G
		}
		if (td)
			tdfever_sprites(s_snap->sp32_sx, s_snap->sp32_sy, s_snap->spr, &s_sp32, 0x100, 1, 0, 32);
		else {
			tdfever_sprites(s_snap->sp16_sx, s_snap->sp16_sy, s_snap->spr + 0x800, &s_sp16, 0x100, 0, 0, s_snap->split);
			tdfever_sprites(s_snap->sp32_sx, s_snap->sp32_sy, s_snap->spr, &s_sp32, 0x200, 0, 0, 32);
			tdfever_sprites(s_snap->sp16_sx, s_snap->sp16_sy, s_snap->spr + 0x800, &s_sp16, 0x100, 0, s_snap->split, 64);
		}
		for (int y = 0; y < s_h; y++) {   // the text layer (50 x 32, scan cols, pen 15 clear)
			uint16_t *d = bm + y * pitch;
			for (int cx = 0; cx < s_w >> 3; cx++) {   // (50 columns, no scroll)
				const uint8_t c = s_snap->tx[cx * 32 + (y >> 3)];
				const uint8_t *src = tile_px(&s_tx, (uint32_t)(s_snap->tx_toff + c)) + (y & 7) * 8;
				uint16_t *dp = d + cx * 8;
				for (int k = 0; k < 8; k++)
					if (src[k] != 15)
						dp[k] = (uint16_t)(s_snap->tx_pal + src[k]);
			}
		}
		break;
	}
	}
	if (s_snap->flip)
		flip_picture();
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->bg, b.bg, sizeof(b.bg));
	memcpy(s_snap->tx, b.tx, sizeof(b.tx));
	memcpy(s_snap->fg, b.fg, sizeof(b.fg));
	s_snap->bg_sx = b.bg_sx; s_snap->bg_sy = b.bg_sy; s_snap->fg_sx = b.fg_sx; s_snap->fg_sy = b.fg_sy;
	s_snap->sp16_sx = b.sp16_sx; s_snap->sp16_sy = b.sp16_sy; s_snap->sp32_sx = b.sp32_sx; s_snap->sp32_sy = b.sp32_sy;
	s_snap->split = b.split; s_snap->flip = b.flip; s_snap->bg_pal = b.bg_pal; s_snap->fg_pal = b.fg_pal;
	s_snap->tx_pal = b.tx_pal; s_snap->bg_toff = b.bg_toff; s_snap->tx_toff = b.tx_toff;
	rbx_video_frame_done();
}

// ---- frame ----
// A and B (the same clock) to t: the one behind runs, a pending NMI taken at its time
static void run_ab(unsigned long t)
{
	for (;;) {
		const int behind0 = (long)(s_cpu[0].cyc - t) < 0, behind1 = (long)(s_cpu[1].cyc - t) < 0;
		if (!behind0 && !behind1)
			break;
		const int k = !behind1 ? 0 : !behind0 ? 1 : (long)(s_cpu[0].cyc - s_cpu[1].cyc) <= 0 ? 0 : 1;
		unsigned long end = t;
		if (b.pend[k] && (long)(b.pend_t[k] - end) < 0)
			end = b.pend_t[k];
		if (b.pend[k] && (long)(s_cpu[k].cyc - end) >= 0) {
			b.pend[k] = 0;
			nmi_set(k, 1);
			continue;
		}
		z80_break = 0;
		z80_run(&s_cpu[k], end, &b.irq[k], 1);
		z80_break = 0;
	}
}

#define FPS_MHZ 60000
#define SND_CLOCK 4000000
static void sn_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int p = 0; p < 2; p++) {   // (the rotary joysticks: 12 positions a turn, a step a click: 8 directions)
		const uint8_t *m = s_face.mem[p];
		const int f = m ? (((s_face.dbl && m[0] == 0xff ? m[0x300] : m[0]) >> s_face.sh) - s_face.up) & 7 : -1;
		b.rot_val[p] = rbx_rotary_turn(&s_rot[p], p + 1, 12, b.rot_val[p], 1, f >= 0 ? 8 : 12, f);
	}
	b.irq[0] = b.irq[1] = 1;   // (irq0_line_hold at vblank)
	int n = 0;
	const int ay = s_s <= S_HAL21;
	// the sound CPU's timer: marvins NMI 4 MHz / 0x4000, jcross IRQ 244 Hz, hal21 IRQ 220 Hz
	const uint32_t tper = s_s == S_MARVINS ? 0x4000 : s_s == S_JCROSS ? SND_CLOCK / 244 : SND_CLOCK / 220;
	for (int sl = 0; sl < s_slices; sl++) {
		run_ab(b.ab_t += (unsigned long)rbx_line_cycles(&b.frac[0], s_clk, FPS_MHZ, s_slices));
		const uint32_t sc = (uint32_t)rbx_line_cycles(&b.frac[2], SND_CLOCK, FPS_MHZ, s_slices);
		if (s_s <= S_HAL21) {
			b.snd_timer += sc;
			while (b.snd_timer >= tper) {
				b.snd_timer -= tper;
				if (s_s == S_MARVINS)
					nmi_set(2, 1);
				else
					b.irq[2] = 1;
			}
		}
		z80_run(&s_cpu[2], s_cpu[2].cyc + sc, &b.irq[2], s_s == S_HAL21 || (s_s == S_MARVINS));
		if (ay) {
			const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, 2000000, FPS_MHZ, s_slices);
			const int k = ay8910_render(&s_ay[0], ac, s_mix + n, 4096 - n);
			ay8910_render(&s_ay[1], ac, s_mix + n, 4096 - n);
			if (s_s == S_MARVINS)   // (the wave generator, 0.30, over each output sample's 8 MHz clocks)
				for (int i = 0; i < k; i++) {
					b.wave_frac += 8000000;
					const uint32_t wc = (uint32_t)(b.wave_frac / s_ay_rate);
					b.wave_frac -= (uint64_t)wc * s_ay_rate;
					s_mix[n + i] += wave_run(wc) * 77 / 256;
				}
			n += k;
		} else {
			const uint32_t yc = (uint32_t)rbx_line_cycles(&b.ym_frac, SND_CLOCK, FPS_MHZ, s_slices);
			const int k = rbx_ym_advance(0, yc, s_mix + n, 4096 - n);
			if (s_nym > 1)
				rbx_ym_advance(1, yc, s_mix + n, 4096 - n);
			n += k;
		}
	}
	vblank_capture();
	if (!ay && s_ym_async)
		for (int k = 0; k < s_nym; k++)
			rbx_ym_async_take(k, s_mix, n);
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

static void cpu_setup(void)
{
	s_cpu[0].read_byte = a_r; s_cpu[0].write_byte = a_w;
	s_cpu[1].read_byte = b_r; s_cpu[1].write_byte = b_w;
	s_cpu[2].read_byte = snd_r; s_cpu[2].write_byte = snd_w;
	for (int c = 0; c < 3; c++) {
		s_cpu[c].port_in = c == 2 ? s_in : no_in;
		s_cpu[c].port_out = no_out;
		s_cpu[c].userdata = NULL;
	}
}

static void sn_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int c = 0; c < 3; c++) {
		z80_init(&s_cpu[c]);
		s_cpu[c].int_data = 0xff;
	}
	cpu_setup();
	maps_setup();
	ay8910_reset(&s_ay[0]);
	ay8910_reset(&s_ay[1]);
	for (int i = 0; i < s_nym; i++)
		rbx_ym_reset(i);
	memset(s_rot, 0, sizeof(s_rot));
}

static int sn_supported(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(machine, s_mnames[i]))
			return 1;
	return 0;
}

static void sn_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < s_nym; i++)
		rbx_ym_exit(i);
	s_nym = 0;
	rbx_gfx_free(&s_tx);
	rbx_gfx_free(&s_fgt);
	rbx_gfx_free(&s_bgt);
	rbx_gfx_free(&s_sp16);
	rbx_gfx_free(&s_sp32);
	free(s_snap);
	s_snap = NULL;
}

static int decode(rbx_gfx *g, const char *region, int kind)
{
	uint32_t size = 0;
	const uint8_t *r = rbx_region(region, &size);
	if (!r)
		return 1;
	static const uint32_t pl4[4] = { 0, 1, 2, 3 };
	static const uint32_t x8[8] = { 4, 0, 12, 8, 20, 16, 28, 24 };
	static const uint32_t y8[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
	static const uint32_t x16p[16] = { 4, 0, 12, 8, 20, 16, 28, 24, 36, 32, 44, 40, 52, 48, 60, 56 };
	uint32_t y16[16], x16a[16], x16b[16], x32a[32], x32b[32], y32[32], y16p[16];
	for (int i = 0; i < 16; i++) {
		y16[i] = (uint32_t)i * 16;
		y16p[i] = (uint32_t)i * 64;
		x16a[i] = (uint32_t)(i < 8 ? 7 - i : 15 - (i - 8));          // STEP8(7,-1), STEP8(15,-1)
		x16b[i] = (uint32_t)(i < 8 ? 8 + i : i - 8);                 // STEP8(8,1), STEP8(0,1)
	}
	for (int i = 0; i < 32; i++) {
		y32[i] = (uint32_t)i * 32;
		x32a[i] = (uint32_t)(8 * (i >> 3) + 7 - (i & 7));            // STEP8(8k+7,-1)
		x32b[i] = (uint32_t)(8 * (3 - (i >> 3)) + (i & 7));          // STEP8(24,1), STEP8(16,1) ...
	}
	switch (kind) {
	case 0: {   // gfx_8x8x4_packed_lsb
		const rbx_gfx_layout l = { 8, 8, 4, pl4, x8, y8, 256 };
		return rbx_gfx_decode(g, &l, r, size);
	}
	case 1: {   // gfx_16x16x4_packed_lsb
		const rbx_gfx_layout l = { 16, 16, 4, pl4, x16p, y16p, 1024 };
		return rbx_gfx_decode(g, &l, r, size);
	}
	case 2: case 3: {   // spritelayout_3bpp, bigspritelayout_3bpp
		const uint32_t f = size / 3 * 8;
		const uint32_t pl[3] = { 2 * f, f, 0 };
		const rbx_gfx_layout l16 = { 16, 16, 3, pl, x16a, y16, 256 }, l32 = { 32, 32, 3, pl, x32a, y32, 1024 };
		return rbx_gfx_decode(g, kind == 2 ? &l16 : &l32, r, size / 3);
	}
	default: {   // spritelayout_4bpp, bigspritelayout_4bpp
		const uint32_t f = size / 4 * 8;
		const uint32_t pl[4] = { 3 * f, 2 * f, f, 0 };
		const rbx_gfx_layout l16 = { 16, 16, 4, pl, x16b, y16, 256 }, l32 = { 32, 32, 4, pl, x32b, y32, 1024 };
		return rbx_gfx_decode(g, kind == 4 ? &l16 : &l32, r, size / 4);
	}
	}
}

static int sn_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	s_v = s_m <= M_MADCRUSH ? V_MARVINS : s_m <= M_COUNTRYC ? V_TNK3 : s_m <= M_VICTROAD ? V_IKARI
	    : s_m <= M_CHOPPERA ? V_GWAR : V_TDFEVER;
	s_s = s_m <= M_MADCRUSH ? S_MARVINS : (s_m == M_JCROSS || s_m == M_SGLADIAT) ? S_JCROSS : s_m == M_HAL21 ? S_HAL21
	    : s_m == M_TNK3 ? S_TNK3 : s_m == M_ASO ? S_ASO : S_COMMON;
	s_big = s_v >= V_GWAR;
	s_w = s_big ? 400 : 288;
	s_h = s_big ? 224 : 216;
	s_y0 = s_big ? 0 : 8;
	s_slices = s_v == V_GWAR ? 400 : 100;
	s_clk = s_m <= M_MADCRUSH ? 3360000 : s_m <= M_HAL21 ? 3350000 : s_v >= V_GWAR ? 4000000 : 3350000;
	static const char *const cpus[3] = { "maincpu", "sub", "audiocpu" };
	for (int c = 0; c < 3; c++)
		if (!(s_rom[c] = rbx_region(cpus[c], &s_rom_size[c]))) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
	uint32_t ps = 0;
	const uint8_t *prom = rbx_region("proms", &ps);
	if (!prom || ps < 0xc00) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 0x400; i++) {
		int r, gg, bb;
		if (s_v <= V_TNK3) {   // (tnk3_palette)
			const uint8_t c0 = prom[i], c1 = prom[i + 0x400], c2 = prom[i + 0x800];
			r = 0x0e * ((c2 >> 3) & 1) + 0x1f * ((c0 >> 1) & 1) + 0x43 * ((c0 >> 2) & 1) + 0x8f * ((c0 >> 3) & 1);
			gg = 0x0e * ((c2 >> 2) & 1) + 0x1f * ((c1 >> 2) & 1) + 0x43 * ((c1 >> 3) & 1) + 0x8f * (c0 & 1);
			bb = 0x0e * (c2 & 1) + 0x1f * ((c2 >> 1) & 1) + 0x43 * (c1 & 1) + 0x8f * ((c1 >> 1) & 1);
		} else {   // (RGB_444_PROMS)
			r = (prom[i] & 0xf) * 0x11;
			gg = (prom[i + 0x400] & 0xf) * 0x11;
			bb = (prom[i + 0x800] & 0xf) * 0x11;
		}
		s_pens[i] = (uint32_t)(r << 16 | gg << 8 | bb);
	}
	// the drawmode tables (_3bpp_shadow, _4bpp_shadow, gwar)
	memset(s_dmode, 0, sizeof(s_dmode));
	s_shadow_lo = 0; s_shadow_hi = 0x400; s_shadow_add = 0;
	if (s_v <= V_IKARI) {
		s_dmode[6] = 1;
		s_dmode[7] = 2;
	} else if (s_v == V_GWAR)
		s_dmode[15] = 2;
	else {
		s_dmode[14] = 1;
		s_dmode[15] = 2;
		s_shadow_lo = 0x200; s_shadow_hi = 0x300; s_shadow_add = 0x100;
	}
	int rc = decode(&s_tx, "tx_tiles", 0);
	switch (s_v) {
	case V_MARVINS: rc |= decode(&s_fgt, "fg_tiles", 0) | decode(&s_bgt, "bg_tiles", 0) | decode(&s_sp16, "sp16_tiles", 2); break;
	case V_TNK3: rc |= decode(&s_bgt, "bg_tiles", 0) | decode(&s_sp16, "sp16_tiles", 2); break;
	case V_IKARI: rc |= decode(&s_bgt, "bg_tiles", 1) | decode(&s_sp16, "sp16_tiles", 2) | decode(&s_sp32, "sp32_tiles", 3); break;
	case V_GWAR: rc |= decode(&s_bgt, "bg_tiles", 1) | decode(&s_sp16, "sp16_tiles", 4) | decode(&s_sp32, "sp32_tiles", 5); break;
	default: rc |= decode(&s_bgt, "bg_tiles", 1) | decode(&s_sp32, "sp32_tiles", 5); break;
	}
	if (rc) {
		rbx_fail("%s: graphics missing or out of memory", g->set);
		sn_exit();
		return -1;
	}
	// inputs: the custom fields (sound busy, bonus, rotary, trackball)
	static const char *const in_names[10] = { "IN0", "IN1", "IN2", "IN3", "IN4", "IN5", "IN6", "IN7", "IN8", "IN9" };
	for (int i = 0; i < 10; i++)
		s_port[i] = rbx_port_find(in_names[i]);
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_bonus = rbx_port_find("BONUS");
	s_port_rot[0] = rbx_port_find("P1ROT");
	s_port_rot[1] = rbx_port_find("P2ROT");
	s_port_joymode = rbx_port_find("JOYSTICK_MODE");
	s_port_tb[0] = rbx_port_find("TRACKBALLX1");
	s_port_tb[1] = rbx_port_find("TRACKBALLY1");
	s_port_tb[2] = rbx_port_find("TRACKBALLX2");
	s_port_tb[3] = rbx_port_find("TRACKBALLY2");
	memset(s_cust, 0, sizeof(s_cust));
	for (int n = 0; n < 12; n++) {
		const int p = n < 10 ? s_port[n] : n == 10 ? s_port_dsw1 : s_port_dsw2;
		if (p < 0)
			continue;
		const rbx_ipt_port *pt = &g->ports[p];
		for (int i = pt->first; i < pt->first + pt->count; i++)
			if (g->fields[i].type == RBX_IPT_CUSTOM || g->fields[i].type == RBX_IPT_POSITIONAL)
				s_cust[n] |= g->fields[i].mask;
	}
	// the rotary joysticks on the right stick (its left / right, or the frontend's Rotate keys: a step a click; where
	// the facing is known the stick aims, rbx_rotary_turn)
	s_rotgame = (s_port[1] >= 0 && rbx_port_has(s_port[1], RBX_IPT_POSITIONAL)) ||
	            (s_port_rot[0] >= 0 && rbx_port_has(s_port_rot[0], RBX_IPT_POSITIONAL));
	rbx_set_rstick_dial(s_rotgame);
	memset(&s_face, 0, sizeof(s_face));
	if (s_rotgame) {
		static const struct { const char *set; uint8_t tx, sh, up; uint16_t off[2]; } faces[] = {
			{ "ikari", 1, 0, 4, { 0x5b2, 0x602 } }, { "victroad", 1, 0, 2, { 0x5b2, 0x602 } },
			{ "tnk3", 1, 0, 0, { 0x543, 0 } },   // (P2 not found: 0 = not known)
			{ "bermudat", 0, 0, 0, { 0x041, 0x055 } }, { "bermudatj", 0, 0, 0, { 0x041, 0x055 } },
			{ "worldwar", 0, 0, 0, { 0x041, 0x049 } }, { "bermudata", 0, 0, 0, { 0x041, 0x049 } },
			{ "gwar", 0, 1, 0, { 0x00d, 0x019 } },
		};
		const char *pn = g->parent && g->parent[0] ? g->parent : g->set;
		for (unsigned k = 0; k < sizeof(faces) / sizeof(faces[0]); k++)
			if (!strcmp(g->set, faces[k].set) || (!strcmp(pn, faces[k].set) && strcmp(faces[k].set, "bermudat") &&
			                                      strcmp(faces[k].set, "worldwar"))) {
				for (int p = 0; p < 2; p++)
					s_face.mem[p] = faces[k].off[p] ? (faces[k].tx ? b.tx : b.spr) + faces[k].off[p] : NULL;
				s_face.sh = faces[k].sh;
				s_face.up = faces[k].up;
				s_face.dbl = !faces[k].tx;
				break;
			}
	}
	// sound
	s_nym = 0;
	s_ym_type[0] = s_ym_type[1] = -1;
	if (s_s <= S_HAL21) {
		for (int i = 0; i < 2; i++)   // (0.35 each)
			ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, 2000000, AY8910_LEGACY_OUTPUT, 90, 5, 0);
		s_ay_rate = ay8910_rate(&s_ay[0]);
	} else {
		int g0 = 512, g1 = 512;
		switch (s_m) {
		case M_TNK3: case M_ASO: s_ym_type[0] = RBX_YM3526; break;
		case M_ATHENA: case M_IKARI: s_ym_type[0] = s_ym_type[1] = RBX_YM3526; break;
		case M_FITEGOLF: case M_FITEGOLF2: case M_COUNTRYC: s_ym_type[0] = RBX_YM3812; break;
		case M_CHOPPER1: case M_CHOPPERA: s_ym_type[0] = RBX_YM3812; s_ym_type[1] = RBX_Y8950; g0 = 256; break;
		case M_TDFEVER: s_ym_type[0] = RBX_YM3526; s_ym_type[1] = RBX_Y8950; g0 = g1 = 256; break;
		case M_TDFEVER2: s_ym_type[1] = RBX_Y8950; g1 = 256; break;
		default: s_ym_type[0] = RBX_YM3526; s_ym_type[1] = RBX_Y8950; break;   // victroad, bermudat ...
		}
		s_ym2rom = rbx_region_opt("ym2", &s_ym2rom_size);
		for (int k = 0; k < 2; k++) {
			if (s_ym_type[k] < 0)
				continue;
			rbx_ym_config cfg;
			memset(&cfg, 0, sizeof(cfg));
			cfg.type = s_ym_type[k];
			cfg.clock = SND_CLOCK;
			cfg.gain[0] = k ? g1 : g0;
			cfg.irq = k ? ym_irq1 : ym_irq0;
			if (s_ym_type[k] == RBX_Y8950) {
				cfg.adpcmb = s_ym2rom;
				cfg.adpcmb_size = s_ym2rom_size;
			}
			if (rbx_ym_init(s_nym, &cfg)) {
				rbx_fail("%s: out of memory", g->set);
				sn_exit();
				return -1;
			}
			s_nym++;
		}
		// the chips' samples on the rbx_aux worker (the YM3526 / YM3812 / Y8950 here keep the timers and status; the same
		// samples). RBX_SNK_NOTHREAD=1 keeps them on this thread
		s_ym_async = !getenv("RBX_SNK_NOTHREAD");
		for (int k = 0; k < s_nym && s_ym_async; k++)
			if (rbx_ym_set_async(k, 1)) {
				rbx_fail("%s: out of memory", g->set);
				sn_exit();
				return -1;
			}
		if (s_ym_async && s_nym > 1)
			rbx_ym_async_help(1);
	}
	s_snap = calloc(1, sizeof(*s_snap));
	const uint32_t rate = s_s <= S_HAL21 ? s_ay_rate : rbx_ym_rate(0);
	if (!s_snap || rbx_audio_setup(rate) || rbx_video_setup(s_w, s_h, 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		sn_exit();
		return -1;
	}
	sn_reset();
	return 0;
}

static int sn_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "snk", &b, (uint32_t)offsetof(struct snk_state, state_end));
	rc |= rbx_state_io(ctx, "ay0", &s_ay[0], ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay1", &s_ay[1], ay8910_state_size());
	for (int i = 0; i < s_nym; i++)
		rc |= rbx_ym_state(i, ctx, load);
	z80 c[3];
	memcpy(c, s_cpu, sizeof(c));
	rc |= rbx_state_io(ctx, "cpus", c, sizeof(c));
	if (!rc && load) {
		memcpy(s_cpu, c, sizeof(c));
		cpu_setup();
		maps_setup();
	}
	return rc ? -1 : 0;
}

static int sn_save(void *ctx) { return sn_state(ctx, 0); }
static int sn_load(void *ctx) { return sn_state(ctx, 1); }

const rbx_driver rbx_drv_snk = { "SNK Triple Z80", sn_init, sn_exit, sn_reset, sn_frame, sn_save, sn_load,
                                 sn_supported, sn_render, NULL };
