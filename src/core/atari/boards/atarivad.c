/*  Atari VAD boards: ThunderJaws, Batman, Relief Pitcher, Off the Wall, Shuuz. Ported from MAME
    src/mame/atari/atarivad.cpp, atarivad.h (the VAD video controller), thunderj.cpp, batman.cpp, relief.cpp,
    offtwall.cpp, shuuz.cpp and the apply_stain of atarimo.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    68000 at 7.16 MHz (Batman 14.3 MHz; ThunderJaws: a second 68000 sharing 0x160000-0x16ffff, held in reset by the
    latch); the VAD: one or two 64x64 playfields of 8x8 tiles (by columns; 62x64 on Off the Wall / Shuuz) with the
    latched upper bytes, the Atari motion objects (atarimo.c), a 64x30 alphanumerics layer whose rows hold scroll
    commands (ThunderJaws, Batman), the end-of-frame register list, the scanline IRQ 4; IRGB_1555 palette; a 2816
    parallel EEPROM. Sound: the JSA II (ThunderJaws) / JSA III (Batman, Off the Wall: no OKI) on IRQ 6, an OKIM6295
    and a YM2413 (Relief Pitcher), an OKIM6295 (Shuuz). The screen is drawn as it goes (MAME's partial updates).
    Off the Wall's "son of slapstic" workarounds are MAME's.
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the watchdogs.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k_multi.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../video/atarimo.h"
#include "../machine/atarijsa.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 262                  // set_raw(14.318181 MHz / 2, 456, 0, 336, 262, 0, 240)
#define VIS_W 336
#define VIS_H 240
#define FRAME_MHZ 59923
#define SLICES 4

enum { G_THUNDERJ, G_BATMAN, G_RELIEF, G_OFFTWALL, G_SHUUZ };
static int s_game, s_ncpu, s_line_cyc, s_lshift;   // s_lshift: log2(s_line_cyc / 456) (456 / 912 clocks a line)
static uint8_t *s_rom, *s_xrom;
static uint32_t s_rom_size, s_xrom_size;
static rbx_gfx s_gfx_pf, s_gfx_mo, s_gfx_an;
static amo_t s_mo;

// memory (host-order words)
static uint16_t *s_hi;               // 0x3e0000-0x3fffff (batman: also 0x2e0000-)
static uint16_t *s_low;              // batman 0x100000-0x10ffff, thunderj 0x160000-0x16ffff (shared)
#define HI(a) (s_hi + (((a) - 0x3e0000) >> 1))
static uint16_t *s_pal, *s_pf, *s_pf2, *s_ext, *s_mob, *s_alpha, *s_eof, *s_slip;
static uint8_t s_eeprom[0x800];
static int s_eep_unlocked;
static char s_nv_path[512];
static int s_port[8];
static int s_line;
static int64_t s_mdebt[2];
static int s_sndacc;
static int s_extra_held, s_extra_release;
static int s_hpos_base;              // the CPU's cycle in the line when its slice started (hblank)

// the VAD (atari_vad_device)
static struct {
	uint16_t control[0x20];
	int pf0_xscroll_raw, pf0_yscroll, pf1_xscroll_raw, pf1_yscroll, mo_xscroll, mo_yscroll;
	int pf0_scrollx, pf1_scrollx;
	int int_line;                    // the scanline timer's line (-1: off)
	int tilerow_next;
	uint32_t latch;                  // the board's latch (alpha bank ...)
	int alpha_bank;
	uint32_t bank_offset;            // offtwall's SoS bank
	int16_t cur[2];                  // shuuz's LETA values
	uint8_t dial[3], track[4];
	int adpcm_bank, ym_vol, overall_vol;
	int oki_bank;
	int32_t oki_cur;
	uint32_t oki_frac;
} v;
static int s_pf_xoffset, s_pf2_xoffset;

// sound (relief, shuuz)
static okim6295_t s_oki;
static const uint8_t *s_okirom;
static uint32_t s_oki_size;
static int32_t *s_mix;
static int s_mix_cap, s_mix_n;
static uint64_t s_ym_frac, s_oki_frac;

// video
static uint16_t *s_frame;            // VIS_W x VIS_H
static uint16_t *s_mobm;             // the MO bitmap
static uint8_t *s_pri;               // the priority bitmap
static int s_last_drawn;
static struct { uint16_t frame[VIS_W * VIS_H]; uint32_t pal[0x800]; } *s_snap;

// a band of lines to draw and the video state it is drawn with (update_partial's)
typedef struct {
	int16_t y0, y1;
	int16_t pf0_scrollx, pf1_scrollx, pf0_yscroll, pf1_yscroll, mo_xscroll, mo_yscroll;
	uint8_t alpha_bank, mo_bank;
	uint32_t jpos;                   // (deferred) the journal's length when the band was taken
} vad_band;

// what drawing reads: the emulation's RAM, or (deferred) the drawing side's copy
static struct { const uint16_t *pf, *pf2, *ext, *mob, *alpha, *slip; amo_t *mo; } s_src;

// ThunderJaws / Batman: drawn by vad_render (the render thread with one) from a journal. The writes to 0x3f0000-0x3f8fff
// (the playfields, their upper bytes, the MO, the alphanumerics, the SLIP) go through the handlers, which log each word
// written to the journal of the frame being emulated; update_partial logs a band with the journal's length. The
// drawing side keeps its own copy of that RAM (as it was at the last frame's vblank): for each band it applies the
// journal up to the band's position and draws the lines, as update_partial did on the emulation thread. A full journal
// is drawn up to there by the emulation thread (after waiting for the render), then started again.
// RBX_VAD_NODEFER=1: every band drawn at once on the emulation thread (the same way)
#define DR_A0 0x3f0000
#define DR_W 0x4800                  // words of 0x3f0000-0x3f8fff
typedef struct {
	uint32_t *j;                     // (word index << 16 | value)
	uint32_t jn;
	int nb;
	vad_band b[VIS_H];
	uint16_t pal[0x800];             // the palette RAM at the vblank
	int pending;                     // posted, not drawn yet
} vad_slot;
static struct {
	uint16_t ram[DR_W];
	vad_slot s[2];
	amo_t mo;                        // (the drawing side's: its active list)
	uint32_t pal[0x800];
} *s_dr;
static int s_defer, s_nodefer, s_cur, s_rslot;
static uint32_t s_jcap;

static inline uint8_t pal6bit(uint8_t x) { return (uint8_t)((x << 2) | (x >> 4)); }
static inline uint32_t irgb_1555(uint16_t raw)   // IRRRRRGGGGGBBBBB_decoder
{
	const uint8_t i = (raw >> 15) & 1;
	const uint32_t r = pal6bit((uint8_t)(((raw >> 9) & 0x3e) | i));
	const uint32_t g = pal6bit((uint8_t)(((raw >> 4) & 0x3e) | i));
	const uint32_t b = pal6bit((uint8_t)(((raw << 1) & 0x3e) | i));
	return r << 16 | g << 8 | b;
}

// ---- drawing ----
static void draw_playfield(const vad_band *bd, int which, int y)
{
	const int wide = s_game == G_OFFTWALL || s_game == G_SHUUZ ? 0 : 1;
	const int width = wide ? 512 : 496;   // (62 or 64 columns)
	const uint16_t *base = which ? s_src.pf2 : s_src.pf;
	const uint16_t *const ext = s_src.ext;
	const int sx = which ? bd->pf1_scrollx : bd->pf0_scrollx;
	const int sy = which ? bd->pf1_yscroll : bd->pf0_yscroll;
	const int ty = (y + sy) & 511, row = ty >> 3, py = ty & 7;
	uint16_t *d = s_frame + y * VIS_W;
	uint8_t *pr = s_pri + y * VIS_W;
	int tx = sx % width;
	if (tx < 0)
		tx += width;
	int x = 0;
	while (x < VIS_W) {
		const int idx = (tx >> 3) * 64 + row;
		const uint16_t data1 = base[idx];
		uint32_t code;
		int color, cat = 0, gfxbase;
		const uint16_t e = ext[idx];
		switch (s_game) {
		case G_THUNDERJ:
		case G_BATMAN:
			code = data1 & 0x7fff;
			if (!which) { color = 0x10 + (e & 0x0f); cat = (e >> 4) & 3; }
			else { color = (e >> 8) & 0x0f; cat = (e >> 12) & 3; }
			gfxbase = 512;
			break;
		case G_RELIEF:
			code = data1 & 0x7fff;
			color = which ? (e >> 8) & 0x0f : 0x20 + (e & 0x0f);
			gfxbase = 0;
			break;
		case G_OFFTWALL:
			code = data1 & 0x7fff;
			color = 0x10 + ((e >> 8) & 0x0f);
			gfxbase = 256;
			break;
		default:   // G_SHUUZ
			code = data1 & 0x3fff;
			color = (e >> 8) & 0x0f;
			gfxbase = 256;
			break;
		}
		code = rbx_wrap(code, s_gfx_pf.count);
		const int px0 = tx & 7;
		const int n = 8 - px0 < VIS_W - x ? 8 - px0 : VIS_W - x;   // (the tile's pixels on this line)
		if (!which || s_gfx_pf.used[code]) {   // (the upper layer: a tile without a set pixel draws nothing)
			const uint8_t *src = s_gfx_pf.pix + code * 64 + py * 8;
			const uint16_t cb = (uint16_t)(gfxbase + color * 16);
			uint8_t pcode;
			if (s_game == G_RELIEF)
				pcode = (uint8_t)which;
			else
				pcode = (uint8_t)(which ? 0x80 | cat << 2 : cat);
			uint8_t row[8];
			const uint8_t *sp;
			if (data1 >> 15) {   // (flipped: the row reversed once)
				for (int k = 0; k < 8; k++)
					row[k] = src[7 - k];
				sp = row + px0;
			} else
				sp = src + px0;
			uint16_t *dp = d + x;
			uint8_t *pp = pr + x;
			if (!which) {
				for (int k = 0; k < n; k++) {   // (no memset call for these few bytes)
					dp[k] = (uint16_t)(cb + sp[k]);
					pp[k] = pcode;
				}
			} else
				for (int k = 0; k < n; k++)
					if (sp[k]) {
						dp[k] = (uint16_t)(cb + sp[k]);
						pp[k] |= pcode;
					}
		}
		x += n;
		tx += n;
		if (tx >= width)
			tx -= width;
	}
}

static void draw_alpha(const vad_band *bd, int y)
{
	const int row = y >> 3, py = y & 7;
	if (row >= 30)
		return;
	uint16_t *d = s_frame + y * VIS_W;
	for (int col = 0; col < VIS_W / 8; col++) {
		const uint16_t data = s_src.alpha[row * 64 + col];
		int code, color;
		if (s_game == G_THUNDERJ) {
			code = ((data & 0x200) ? bd->alpha_bank * 0x200 : 0) + (data & 0x1ff);
			color = ((data >> 10) & 0x0f) | ((data >> 9) & 0x20);
		} else {
			code = ((data & 0x400) ? bd->alpha_bank * 0x400 : 0) + (data & 0x3ff);
			color = (data >> 11) & 0x0f;
		}
		const uint32_t c = rbx_wrap((uint32_t)code, s_gfx_an.count);
		const int opaque = data & 0x8000;
		if (!opaque && !s_gfx_an.used[c])
			continue;
		const uint8_t *src = s_gfx_an.pix + c * 64 + py * 8;
		uint16_t *dd = d + col * 8;
		for (int k = 0; k < 8; k++)
			if (src[k] || opaque)
				dd[k] = (uint16_t)(color * 4 + src[k]);
	}
}

// four MO pixels at x all clear (0xffff): the mixing passes skip them (x a multiple of 4, VIS_W too)
static inline int mo_clear4(const uint16_t *mo, int x)
{
	uint64_t q;
	memcpy(&q, mo + x, 8);
	return q == ~(uint64_t)0;
}

static void apply_stain(uint16_t *pf, const uint16_t *mo, int x)
{
	const uint16_t START_MARKER = (4 << AMO_PRIORITY_SHIFT) | 2, END_MARKER = (4 << AMO_PRIORITY_SHIFT) | 4;
	int offnext = 0;
	for (; x < VIS_W; x++) {
		pf[x] |= 0x400;
		if (offnext && (mo[x] == 0xffff || (mo[x] & START_MARKER) != START_MARKER))
			break;
		offnext = mo[x] != 0xffff && (mo[x] & END_MARKER) == END_MARKER;
	}
}

static void draw_lines(const vad_band *bd)   // screen_update on [y0, y1]
{
	const int y0 = bd->y0, y1 = bd->y1;
	const int two = s_game == G_THUNDERJ || s_game == G_BATMAN || s_game == G_RELIEF;
	for (int y = y0; y <= y1; y++) {
		draw_playfield(bd, 0, y);
		if (two)
			draw_playfield(bd, 1, y);
	}
	amo_t *const amo = s_src.mo;
	amo->xscroll = bd->mo_xscroll;
	amo->yscroll = bd->mo_yscroll;
	amo->bank = bd->mo_bank;
	amo_draw(amo, s_src.mob, s_src.slip, s_mobm, VIS_W, 0, VIS_W - 1, y0, y1);
	for (int y = y0; y <= y1; y++) {
		const uint16_t *mo = s_mobm + y * VIS_W;
		uint16_t *pf = s_frame + y * VIS_W;
		const uint8_t *pri = s_pri + y * VIS_W;
		if (s_game == G_THUNDERJ) {   // (the per-pixel switch below hoisted for the two boards that draw most)
			for (int x = 0; x < VIS_W; x++) {
				if (!(x & 3) && mo_clear4(mo, x)) {
					x += 3;
					continue;
				}
				const uint16_t m = mo[x];
				if (m == 0xffff)
					continue;
				const int mopri = m >> AMO_PRIORITY_SHIFT;
				if (mopri & 4)
					continue;
				int pfm = 0;
				if ((m & 0xff) == 1)
					pfm = 1;
				else if (pf[x] & 8) {
					const int pfpri = (pri[x] & 0x80) ? ((pri[x] >> 2) & 3) : (pri[x] & 3);
					if ((pfpri == 3 && !(mopri & 1)) || ((pfpri & 1) && mopri == 0) || ((pfpri & 2) && !(mopri & 2)))
						pfm = 1;
				}
				if (!pfm)
					pf[x] = m & 0x0fff;
			}
			continue;
		}
		if (s_game == G_BATMAN) {
			for (int x = 0; x < VIS_W; x++) {
				if (!(x & 3) && mo_clear4(mo, x)) {
					x += 3;
					continue;
				}
				const uint16_t m = mo[x];
				if (m == 0xffff)
					continue;
				const int mopri = m >> AMO_PRIORITY_SHIFT;
				if (mopri & 4)
					continue;
				if (pri[x] & 0x80) {
					const int pfpri = (pri[x] >> 2) & 3;
					if (pfpri != 3 && ((pf[x] & 0x08) || mopri >= pfpri))
						pf[x] = m & 0x0fff;
				} else if ((pri[x] & 3) != 3)
					pf[x] = m & 0x0fff;
			}
			continue;
		}
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t m = mo[x];
			if (m == 0xffff)
				continue;
			const int mopri = m >> AMO_PRIORITY_SHIFT;
			switch (s_game) {
			case G_THUNDERJ: {
				if (mopri & 4)
					break;
				int pfm = 0;
				if ((m & 0xff) == 1)
					pfm = 1;
				else if (pf[x] & 8) {
					const int pfpri = (pri[x] & 0x80) ? ((pri[x] >> 2) & 3) : (pri[x] & 3);
					if ((pfpri == 3 && !(mopri & 1)) || ((pfpri & 1) && mopri == 0) || ((pfpri & 2) && !(mopri & 2)))
						pfm = 1;
				}
				if (!pfm)
					pf[x] = m & 0x0fff;
				break;
			}
			case G_BATMAN:
				if (mopri & 4)
					break;
				if (pri[x] & 0x80) {
					const int pfpri = (pri[x] >> 2) & 3;
					if (pfpri != 3 && ((pf[x] & 0x08) || mopri >= pfpri))
						pf[x] = m & 0x0fff;
				} else if ((pri[x] & 3) != 3)
					pf[x] = m & 0x0fff;
				break;
			case G_RELIEF: {
				const int cs0 = (m & 0x0f) == 0;
				int cs1 = 1;
				if ((!cs0 && (m & 0xe0) == 0xe0) || ((m & 0xf0) == 0xe0) || (!pri[x] && !cs0) ||
				    (!pri[x] && !(m & 0x10)))
					cs1 = 0;
				if (!cs1)
					pf[x] = m;
				break;
			}
			case G_OFFTWALL:
				pf[x] = m;
				break;
			default: {   // G_SHUUZ
				const int o13 = (pf[x] & 0xf0) == 0xf0;
				const int mopf = ((pf[x] & 0x80) ? ((m & 0xc0) == 0xc0) : ((m & 0xc0) != 0xc0)) && !o13;
				if (mopf) {
					if (m & 0x0e)
						pf[x] = m;
					else if (m & 0x01)
						pf[x] |= 0x200;
				}
				break;
			}
			}
		}
	}
	if (s_game != G_THUNDERJ && s_game != G_BATMAN)
		return;
	for (int y = y0; y <= y1; y++)
		draw_alpha(bd, y);
	for (int y = y0; y <= y1; y++) {   // the upper bit of the MO priority
		const uint16_t *mo = s_mobm + y * VIS_W;
		uint16_t *pf = s_frame + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			if (!(x & 3) && mo_clear4(mo, x)) {
				x += 3;
				continue;
			}
			if (mo[x] != 0xffff && ((mo[x] >> AMO_PRIORITY_SHIFT) & 4) && (mo[x] & 2))
				apply_stain(pf, mo, x);
		}
	}
}

// (deferred) the slot's bands drawn (each after the journal up to its position), then the rest of the journal applied:
// the drawing side's RAM is the emulation's of the slot's end
static void draw_slot(vad_slot *sl)
{
	uint16_t *const ram = s_dr->ram;
	uint32_t p = 0;
	for (int i = 0; i < sl->nb; i++) {
		const vad_band *b = &sl->b[i];
		for (; p < b->jpos; p++)
			ram[sl->j[p] >> 16] = (uint16_t)sl->j[p];
		draw_lines(b);
	}
	for (; p < sl->jn; p++)
		ram[sl->j[p] >> 16] = (uint16_t)sl->j[p];
	sl->nb = 0;
	sl->jn = 0;
}

// (the emulation thread) the slot being filled drawn now: the journal full, or RBX_VAD_NODEFER
static void flush_bands(void)
{
	rbx_video_wait_idle();   // (the drawing side's RAM and bitmaps free: the last frame drawn)
	draw_slot(&s_dr->s[s_cur]);
}

static inline void jlog(const uint16_t *p)   // a word of 0x3f0000-0x3f8fff written (p: in s_hi)
{
	vad_slot *sl = &s_dr->s[s_cur];
	if (sl->jn == s_jcap)
		flush_bands();
	const uint32_t w = (uint32_t)(p - HI(DR_A0));
	sl->j[sl->jn++] = w << 16 | *p;
}

// (deferred) the drawing side's RAM set to the emulation's, nothing pending (reset, state load: the render idle)
static void draw_sync(void)
{
	memcpy(s_dr->ram, HI(DR_A0), sizeof(s_dr->ram));
	for (int i = 0; i < 2; i++) {
		s_dr->s[i].nb = 0;
		s_dr->s[i].jn = 0;
		s_dr->s[i].pending = 0;
	}
	s_dr->mo = s_mo;
	s_cur = s_rslot = 0;
}

static void update_partial(int vpos)   // screen().update_partial(vpos)
{
	if (vpos > VIS_H - 1)
		vpos = VIS_H - 1;
	if (vpos <= s_last_drawn)
		return;
	if (rbx_video_skipping()) {   // (a skipped frame: no band; its writes stay in the journal for the next frame drawn)
		s_last_drawn = vpos;
		return;
	}
	vad_band tmp, *b = s_defer ? &s_dr->s[s_cur].b[s_dr->s[s_cur].nb++] : &tmp;   // (at most VIS_H bands a slot)
	b->y0 = (int16_t)(s_last_drawn + 1);
	b->y1 = (int16_t)vpos;
	b->pf0_scrollx = (int16_t)v.pf0_scrollx;
	b->pf1_scrollx = (int16_t)v.pf1_scrollx;
	b->pf0_yscroll = (int16_t)v.pf0_yscroll;
	b->pf1_yscroll = (int16_t)v.pf1_yscroll;
	b->mo_xscroll = (int16_t)s_mo.xscroll;
	b->mo_yscroll = (int16_t)s_mo.yscroll;
	b->mo_bank = (uint8_t)s_mo.bank;
	b->alpha_bank = (uint8_t)v.alpha_bank;
	s_last_drawn = vpos;
	if (!s_defer) {
		draw_lines(b);
		return;
	}
	b->jpos = s_dr->s[s_cur].jn;
	if (s_nodefer)
		flush_bands();
}

// ---- the VAD ----
static void scanline_int(int state)
{
	for (int c = 0; c < s_ncpu; c++)
		m68k_multi_set_line(c, 4, state);
}

static void update_pf_xscrolls(void)
{
	v.pf0_scrollx = v.pf0_xscroll_raw + (v.pf1_xscroll_raw & 7) + s_pf_xoffset;
	v.pf1_scrollx = v.pf1_xscroll_raw + s_pf2_xoffset;
}

static void update_parameter(uint16_t w)
{
	switch (w & 15) {
	case 9: v.mo_xscroll = (w >> 7) & 0x1ff; amo_set_xscroll(&s_mo, v.mo_xscroll); break;
	case 10: v.pf1_xscroll_raw = (w >> 7) & 0x1ff; update_pf_xscrolls(); break;
	case 11: v.pf0_xscroll_raw = (w >> 7) & 0x1ff; update_pf_xscrolls(); break;
	case 13: v.mo_yscroll = (w >> 7) & 0x1ff; amo_set_yscroll(&s_mo, v.mo_yscroll); break;
	case 14: v.pf1_yscroll = (w >> 7) & 0x1ff; break;
	case 15: v.pf0_yscroll = (w >> 7) & 0x1ff; break;
	}
}

static void control_write(int offset, uint16_t w)   // internal_control_write
{
	const uint16_t old = v.control[offset];
	v.control[offset] = w;
	switch (offset) {
	case 0x03:   // the scanline timer (fires at that line: this frame if still ahead)
		if (old != w || v.int_line < 0)
			v.int_line = w & 0x1ff;
		break;
	case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15:
	case 0x16: case 0x17: case 0x18: case 0x19: case 0x1a: case 0x1b:
		update_parameter(w);
		break;
	case 0x1e:
		scanline_int(0);
		break;
	}
}

static uint16_t control_read(int offset)
{
	if (offset == 0) {
		int r = s_line;
		if (r > 255)
			r = 255;
		if (r > VIS_H - 1)
			r |= 0x4000;
		return (uint16_t)r;
	}
	return v.control[offset];
}

static void update_tilerow(int scanline)
{
	if (scanline <= VIS_H - 1 && (v.control[0x0a] & 0x2000) && s_alpha) {
		int offset = scanline / 8 * 64 + 48 + 2 * (scanline % 8);
		const uint16_t d0 = s_alpha[offset++], d1 = s_alpha[offset++];
		if (scanline > 0 && ((d0 | d1) & 15))
			update_partial(scanline - 1);
		if (d0 & 15)
			update_parameter(d0);
		if (d1 & 15)
			update_parameter(d1);
	}
	scanline += (v.control[0x0a] & 0x2000) ? 1 : 8;
	if (scanline >= LINES)
		scanline = 0;
	v.tilerow_next = scanline;
}

static void eof_update(void)
{
	for (int i = 0; i < 0x1c; i++)
		if (s_eof[i])
			control_write(i, s_eof[i]);
}

// ---- the buses ----
static void main_irq6(int state) { m68k_multi_set_line(0, 6, state); }

static int hpos(void) { return s_hpos_base + (m68k_cycles_run() >> s_lshift); }   // (x * 456 / s_line_cyc)

static uint16_t eep_r(uint32_t off) { return s_eeprom[off & 0x7ff]; }
static void eep_w(uint32_t off, uint8_t d)
{
	if (s_eep_unlocked) {
		s_eeprom[off & 0x7ff] = d;
		s_eep_unlocked = 0;   // (lock_after_write)
	}
}

static uint16_t ports_260010(int pi, int vbl_bit, int s2m_bit, int m2s_bit)   // a port with the VBLANK / comm customs
{
	uint16_t r = (uint16_t)rbx_port_read(s_port[pi]);
	r = (uint16_t)(r & ~(vbl_bit | s2m_bit | m2s_bit));
	if (s_line < VIS_H) r |= (uint16_t)vbl_bit;                       // (active low)
	if (s2m_bit && !jsa_sound_to_main_ready()) r |= (uint16_t)s2m_bit;
	if (m2s_bit && !jsa_main_to_sound_ready()) r |= (uint16_t)m2s_bit;
	return r;
}

static uint16_t offtwall_ram(uint32_t a) { return *HI(a); }

static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	const int cpu = m68k_multi_current();
	switch (s_game) {
	case G_THUNDERJ:
		if (cpu == 1) {   // extra_map
			if (a < 0x40000 || (a >= 0x60000 && a < 0x80000)) return a < s_xrom_size ? *(const uint16_t *)(s_xrom + a) : 0;
		}
		if (cpu == 0 && a >= 0x0e0000 && a < 0x0e1000) return (uint16_t)(0xff00 | eep_r((a & 0xfff) >> 1));   // (unmapped high: 0)
		if (a >= 0x260000 && a < 0x260010) return (uint16_t)rbx_port_read(s_port[0]);
		if (a == 0x260010) return (uint16_t)rbx_port_read(s_port[1]);
		if (a == 0x260012) return (uint16_t)(ports_260010(2, 0x01, 0x04, 0x08) ^ 0x0010);
		if (a == 0x260030) return (uint16_t)(0xff00 | jsa_main_response_r());
		if (cpu == 0 && a >= 0x3effc0 && a < 0x3f0000) return control_read((int)((a >> 1) & 0x1f));
		return 0;
	case G_BATMAN:
		a &= 0x3fffff;
		if ((a & 0x3e0000) == 0x120000) return (uint16_t)(0xff00 | eep_r((a & 0xfff) >> 1));
		if ((a & 0x2e0000) == 0x260000) {
			switch (a & 0x70) {
			case 0x00: return (uint16_t)rbx_port_read(s_port[(a & 2) ? 1 : 0]);
			case 0x10: return ports_260010(2, 0x80, 0x10, 0x20);
			case 0x30: return (uint16_t)(0xff00 | jsa_main_response_r());
			}
			return 0xffff;
		}
		if ((a & 0x2fffc0) == 0x2effc0) return control_read((int)((a >> 1) & 0x1f));
		return 0xffff;
	case G_RELIEF:
		a &= 0x3fffff;
		if (a >= 0x180000 && a < 0x181000) return (uint16_t)(eep_r((a & 0xfff) >> 1) << 8 | 0xff);
		if (a == 0x140010) return (uint16_t)(0xff00 | oki_read(&s_oki));
		if (a == 0x260000) return (uint16_t)rbx_port_read(s_port[0]);
		if (a == 0x260002) return (uint16_t)rbx_port_read(s_port[1]);
		if (a == 0x260010) {   // special_port2_r
			uint16_t r = ports_260010(2, 0x80, 0, 0);
			if (!(r & 0x80) || hpos() >= VIS_W) r ^= 0x0001;
			return r;
		}
		if (a == 0x260012) return (uint16_t)rbx_port_read(s_port[3]);
		if (a >= 0x3effc0 && a < 0x3f0000) return control_read((int)((a >> 1) & 0x1f));
		return 0xffff;
	case G_OFFTWALL: {
		const uint32_t bsw = s_xrom ? 0x037eca : 0x037ec2, bsw_end = s_xrom ? 0x037f43 : 0x037f39;   // (s_xrom: offtwallc)
		const uint32_t uv = s_xrom ? 0x3fdf24 : 0x3fdf1e;
		const uint32_t pc = m68k_get_reg(NULL, M68K_REG_PPC);
		if (a >= bsw && a <= bsw_end) {   // bankswitch_r
			v.bank_offset = (((a - bsw) >> 1) & 3) * 0x1000;
			return *(const uint16_t *)(s_rom + a);
		}
		if (a < 0x38000) return *(const uint16_t *)(s_rom + a);
		if (a < 0x40000) {   // bankrom_r
			const uint32_t off = (a - 0x38000) >> 1;
			if ((off == 0x3000 || off == 0x3001) && pc > 0x37000) {
				const uint32_t checksum = (uint32_t)offtwall_ram(0x3fd210) << 16 | offtwall_ram(0x3fd212);
				const uint32_t us = 0xaaaa5555u - checksum;
				return (uint16_t)(off == 0x3001 ? us & 0xffff : us >> 16);
			}
			return *(const uint16_t *)(s_rom + 2 * ((0x38000 / 2) | ((v.bank_offset + off) & 0x3fff)));
		}
		if (a == 0x3fde42) {   // spritecache_count_r
			uint16_t *cnt = HI(0x3fde42);
			if (pc == 0x99f8 || pc == 0x9992) {
				uint16_t *data = cnt - 0x100;
				const int oldword = cnt[0];
				int count = oldword >> 8, width = 0;
				for (int i = 0; i < count; i++)
					width += 1 + ((data[i * 4 + 1] >> 4) & 7);
				if (width <= 38) {
					while (width <= 38 && count < 0x40) {
						data[count * 4 + 0] = (42 * 8) << 7;
						data[count * 4 + 1] = (uint16_t)(((30 * 8) << 7) | (7 << 4));
						data[count * 4 + 2] = 0;
						width += 8;
						count++;
					}
					cnt[0] = (uint16_t)((count << 8) | (oldword & 0xff));
				}
			}
			return cnt[0];
		}
		if (a == uv) {   // unknown_verify_r
			const uint16_t r = *HI(uv);
			return (pc < 0x5c5e || pc > 0xc432) ? r : (uint16_t)(r | 0x100);
		}
		if (a >= 0x120000 && a < 0x121000) return eep_r((a & 0xfff) >> 1);
		switch (a) {
		case 0x260000: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x260002: return (uint16_t)rbx_port_read(s_port[1]);
		case 0x260010: return ports_260010(2, 0x80, 0, 0x20);
		case 0x260012: return (uint16_t)rbx_port_read(s_port[3]);
		case 0x260020: return (uint16_t)((rbx_port_read(s_port[4]) & 0xff00) | v.dial[0]);
		case 0x260022: return (uint16_t)((rbx_port_read(s_port[5]) & 0xff00) | v.dial[1]);
		case 0x260024: return (uint16_t)((rbx_port_read(s_port[6]) & 0xff00) | v.dial[2]);
		case 0x260030: return jsa_main_response_r();
		}
		if (a >= 0x3effc0 && a < 0x3f0000) return control_read((int)((a >> 1) & 0x1f));
		return 0;
	}
	default:   // G_SHUUZ
		if (a >= 0x100000 && a < 0x101000) return eep_r((a & 0xfff) >> 1);
		if (a == 0x103000 || a == 0x103002) {   // leta_r
			const int which = (a >> 1) & 1;
			if (!which) {
				const int dx = (int8_t)v.track[0], dy = (int8_t)v.track[1];
				v.cur[0] = (int16_t)(dx + dy);
				v.cur[1] = (int16_t)(dx - dy);
			}
			return (uint16_t)v.cur[which];
		}
		if (a == 0x105000) {   // special_port0_r
			uint16_t r = (uint16_t)(rbx_port_read(s_port[0]) & ~0x0800);
			if (s_line < VIS_H) r |= 0x0800;
			if ((r & 0x0800) && hpos() > 456 * 9 / 10) r &= (uint16_t)~0x0800;
			return r;
		}
		if (a == 0x105002) return (uint16_t)rbx_port_read(s_port[1]);
		if (a == 0x106000) return oki_read(&s_oki);
		if (a >= 0x3effc0 && a < 0x3f0000) return control_read((int)((a >> 1) & 0x1f));
		return 0;
	}
}

static uint8_t main_read8(uint32_t a)
{
	const uint16_t w = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? w : w >> 8);
}

static void wmask(uint16_t *p, uint16_t d, uint16_t mask) { *p = (uint16_t)((*p & ~mask) | (d & mask)); }

// the playfields' latched writes (playfield_latched_lsb_w / msb_w, playfield2_latched_msb_w)
static void pf_write(uint16_t *base, int off, uint16_t d, uint16_t mask, int lsb)
{
	wmask(&base[off], d, mask);
	if (s_defer)
		jlog(&base[off]);
	if (v.control[0x0a] & 0x80) {
		if (lsb) wmask(&s_ext[off], v.control[0x1d], 0x00ff);
		else wmask(&s_ext[off], v.control[0x1c], 0xff00);
		if (s_defer)
			jlog(&s_ext[off]);
	}
}

// (deferred) a write to 0x3f4000-0x3f8fff (o: the offset in s_hi): to the RAM and the journal
static void hi_write(uint32_t o, uint16_t d, uint16_t mask)
{
	uint16_t *p = s_hi + (o >> 1);
	wmask(p, d, mask);
	jlog(p);
}

static void latch_thunderj(uint16_t d, uint16_t mask)
{
	if (!(mask & 0x00ff))
		return;
	if (d & 1) {   // the extra CPU's reset released
		if (s_extra_held)
			s_extra_release = 1;
		s_extra_held = 0;
	} else {
		s_extra_held = 1;
		if (m68k_multi_current() == 1)
			m68k_end_timeslice();
	}
	if (v.alpha_bank != ((d >> 2) & 7)) {
		update_partial(s_line);
		v.alpha_bank = (d >> 2) & 7;
	}
}

static void main_write16m(uint32_t a, uint16_t d, uint16_t mask)
{
	a &= 0xffffff;
	switch (s_game) {
	case G_THUNDERJ:
		if (m68k_multi_current() == 0) {
			if (a >= 0x3f4000 && a < 0x3f9000 && s_defer) { hi_write(a - 0x3e0000, d, mask); return; }
			if (a >= 0x0e0000 && a < 0x0e1000) { if (mask & 0xff) eep_w((a & 0xfff) >> 1, (uint8_t)d); return; }
			if ((a & 0xff0000) == 0x1f0000) { s_eep_unlocked = 1; return; }
			if (a >= 0x3effc0 && a < 0x3f0000) {
				const int o = (int)((a >> 1) & 0x1f);
				uint16_t w = v.control[o];
				wmask(&w, d, mask);
				control_write(o, w);
				return;
			}
			if (a >= 0x3f0000 && a < 0x3f2000) { pf_write(s_pf2, (int)((a & 0x1fff) >> 1), d, mask, 0); return; }
			if (a >= 0x3f2000 && a < 0x3f4000) { pf_write(s_pf, (int)((a & 0x1fff) >> 1), d, mask, 1); return; }
		}
		if (a == 0x360010) latch_thunderj(d, mask);
		else if (a == 0x360020) { jsa_sound_reset_w(); m68k_end_timeslice(); }
		else if (a == 0x360030 && (mask & 0xff)) { jsa_main_command_w((uint8_t)d); m68k_end_timeslice(); }
		return;
	case G_BATMAN:
		a &= 0x3fffff;
		if ((a & 0x2e0000) == 0x2e0000 && s_defer && (a & 0x1ffff) >= 0x14000 && (a & 0x1ffff) < 0x19000) {
			hi_write(a & 0x1ffff, d, mask);
			return;
		}
		if ((a & 0x3e0000) == 0x120000) { if (mask & 0xff) eep_w((a & 0xfff) >> 1, (uint8_t)d); return; }
		if ((a & 0x2e0000) == 0x260000) {
			switch (a & 0x70) {
			case 0x40: if (mask & 0xff) { jsa_main_command_w((uint8_t)d); m68k_end_timeslice(); } break;
			case 0x50: {   // latch_w
				const uint32_t old = v.latch;
				v.latch = (v.latch & ~mask) | (d & mask);
				jsa_cpu_reset_line(!(v.latch & 0x10));
				if ((old ^ v.latch) & 0x7000) {
					update_partial(s_line);
					v.alpha_bank = (v.latch >> 12) & 7;
				}
				break;
			}
			case 0x60: s_eep_unlocked = 1; break;
			}
			return;
		}
		if ((a & 0x2fffc0) == 0x2effc0) {
			const int o = (int)((a >> 1) & 0x1f);
			uint16_t w = v.control[o];
			wmask(&w, d, mask);
			control_write(o, w);
			return;
		}
		if ((a & 0x2fe000) == 0x2f0000) { pf_write(s_pf2, (int)((a & 0x1fff) >> 1), d, mask, 0); return; }
		if ((a & 0x2fe000) == 0x2f2000) { pf_write(s_pf, (int)((a & 0x1fff) >> 1), d, mask, 1); return; }
		return;
	case G_RELIEF:
		a &= 0x3fffff;
		if (a >= 0x180000 && a < 0x181000) { if (mask & 0xff00) eep_w((a & 0xfff) >> 1, (uint8_t)(d >> 8)); return; }
		if (a == 0x1c0030) { s_eep_unlocked = 1; return; }
		if (a == 0x140000 || a == 0x140002) { if (mask & 0xff) rbx_ym_write(0, (a >> 1) & 1, (uint8_t)d); return; }
		if (a == 0x140010) { if (mask & 0xff) oki_write(&s_oki, (uint8_t)d); return; }
		if (a == 0x140020) {   // audio_volume_w
			if (mask & 0xff) {
				v.overall_vol = d & 127;
				rbx_ym_set_volume(0, v.ym_vol * v.overall_vol * 256 / (127 * 15));
				s_oki.gain = 128 * v.overall_vol / 127;   // (route 0.50)
			}
			return;
		}
		if (a == 0x140030) {   // audio_control_w
			if (mask & 0xff) {
				v.ym_vol = (d >> 1) & 15;
				rbx_ym_set_volume(0, v.ym_vol * v.overall_vol * 256 / (127 * 15));
				v.adpcm_bank = ((d >> 6) & 3) | (v.adpcm_bank & 4);
			}
			if (mask & 0xff00)
				v.adpcm_bank = (((d >> 8) & 1) << 2) | (v.adpcm_bank & 3);
			return;
		}
		if (a >= 0x3effc0 && a < 0x3f0000) {
			const int o = (int)((a >> 1) & 0x1f);
			uint16_t w = v.control[o];
			wmask(&w, d, mask);
			control_write(o, w);
			return;
		}
		if (a >= 0x3f0000 && a < 0x3f2000) { pf_write(s_pf2, (int)((a & 0x1fff) >> 1), d, mask, 0); return; }
		if (a >= 0x3f2000 && a < 0x3f4000) { pf_write(s_pf, (int)((a & 0x1fff) >> 1), d, mask, 1); return; }
		return;
	case G_OFFTWALL:
	case G_SHUUZ:
		if (s_game == G_OFFTWALL) {
			if (a >= 0x120000 && a < 0x121000) { if (mask & 0xff) eep_w((a & 0xfff) >> 1, (uint8_t)d); return; }
			if (a == 0x260040) { if (mask & 0xff) { jsa_main_command_w((uint8_t)d); m68k_end_timeslice(); } return; }
			if (a == 0x260050) {   // io_latch_w
				if (mask & 0xff) {
					jsa_cpu_reset_line(!(d & 0x10));
					if (!(d & 0x10))
						jsa_reset();
				}
				return;
			}
			if (a == 0x260060) { s_eep_unlocked = 1; return; }
			if (a == 0x3fde42 || a == (s_xrom ? 0x3fdf24u : 0x3fdf1eu)) { wmask(HI(a), d, mask); return; }
		} else {
			if (a >= 0x100000 && a < 0x101000) { if (mask & 0xff) eep_w((a & 0xfff) >> 1, (uint8_t)d); return; }
			if (a >= 0x101000 && a < 0x102000) { s_eep_unlocked = 1; return; }
			if (a == 0x106000) { if (mask & 0xff) oki_write(&s_oki, (uint8_t)d); return; }
		}
		if (a >= 0x3effc0 && a < 0x3f0000) {
			const int o = (int)((a >> 1) & 0x1f);
			uint16_t w = v.control[o];
			wmask(&w, d, mask);
			control_write(o, w);
			return;
		}
		if (a >= 0x3f4000 && a < 0x3f5f00) { pf_write(s_pf, (int)((a - 0x3f4000) >> 1), d, mask, 0); return; }
		if (a >= 0x3f5f00 && a < 0x3f6000) { wmask(HI(a), d, mask); return; }
		return;
	}
}

static void main_write16(uint32_t a, uint16_t d) { main_write16m(a, d, 0xffff); }
static void main_write8(uint32_t a, uint8_t d)
{
	main_write16m(a & ~1u, (uint16_t)(d << 8 | d), a & 1 ? 0x00ff : 0xff00);
}

static void map_hi(uint32_t g, uint32_t base)   // RAM pages of 0x3e0000-0x3fffff mapped at base (+ g)
{
	(void)g;
	switch (s_game) {
	case G_THUNDERJ:
	case G_BATMAN:
	case G_RELIEF:
		m68k_bus_map(base + 0x00000, base + 0x0efff, s_hi, 0xf000, 1, 1);   // palette (and what follows)
		m68k_bus_map(base + 0x0f000, base + 0x0ffbf, s_hi + 0x7800, 0xfc0, 1, 1);
		m68k_bus_map(base + 0x10000, base + 0x13fff, s_hi + 0x8000, 0x4000, 1, 0);   // the playfields (latched writes)
		if (s_defer) {   // (the drawing's RAM: writes journaled)
			m68k_bus_map(base + 0x14000, base + 0x18fff, s_hi + 0xa000, 0x5000, 1, 0);
			m68k_bus_map(base + 0x19000, base + 0x1ffff, s_hi + 0xc800, 0x7000, 1, 1);
		} else
			m68k_bus_map(base + 0x14000, base + 0x1ffff, s_hi + 0xa000, 0xc000, 1, 1);
		break;
	default:   // (offtwall's 0x3fd000 page: map_main)
		m68k_bus_map(base + 0x00000, base + 0x0efff, s_hi, 0xf000, 1, 1);
		m68k_bus_map(base + 0x0f000, base + 0x0ffbf, s_hi + 0x7800, 0xfc0, 1, 1);
		m68k_bus_map(base + 0x10000, base + 0x13fff, s_hi + 0x8000, 0x4000, 1, 1);
		m68k_bus_map(base + 0x14000, base + 0x15eff, s_hi + 0xa000, 0x1f00, 1, 0);   // the playfield (latched)
		m68k_bus_map(base + 0x15f00, base + 0x1cfff, s_hi + 0xaf80, 0x7100, 1, 1);
		m68k_bus_map(base + 0x1e000, base + 0x1ffff, s_hi + 0xf000, 0x2000, 1, 1);
		if (s_game == G_SHUUZ)
			m68k_bus_map(base + 0x1d000, base + 0x1dfff, s_hi + 0xe800, 0x1000, 1, 1);
		break;
	}
}

static void map_main(void)
{
	for (int c = 0; c < s_ncpu; c++) {
		m68k_bus_reset_map();
		switch (s_game) {
		case G_THUNDERJ:
			if (c == 0) {
				m68k_bus_map(0x000000, 0x09ffff, s_rom, 0xa0000, 1, 0);
				map_hi(0, 0x3e0000);
			} else {   // extra_map
				m68k_bus_map(0x000000, 0x03ffff, s_xrom, 0x40000, 1, 0);
				m68k_bus_map(0x060000, 0x07ffff, s_xrom + 0x60000, 0x20000, 1, 0);
			}
			m68k_bus_map(0x160000, 0x16ffff, s_low, 0x10000, 1, 1);
			break;
		case G_BATMAN:
			for (uint32_t g = 0; g < 0x1000000; g += 0x400000) {
				m68k_bus_map(g, g + 0x0bffff, s_rom, 0xc0000, 1, 0);
				m68k_bus_map(g + 0x100000, g + 0x11ffff, s_low, 0x10000, 1, 1);
				map_hi(g, g + 0x2e0000);
				map_hi(g, g + 0x3e0000);
			}
			break;
		case G_RELIEF:
			for (uint32_t g = 0; g < 0x1000000; g += 0x400000) {
				m68k_bus_map(g, g + 0x07ffff, s_rom, 0x80000, 1, 0);
				map_hi(g, g + 0x3e0000);
			}
			break;
		case G_OFFTWALL: {
			const uint32_t bsw = s_xrom ? 0x037eca : 0x037ec2, uv = s_xrom ? 0x3fdf24 : 0x3fdf1e;
			m68k_bus_map(0x000000, bsw - 1, s_rom, 0x40000, 1, 0);   // (the bankswitch table and the banked ROM: handlers)
			map_hi(0, 0x3e0000);
			// the main RAM but the two words of the workarounds
			m68k_bus_map(0x3fd000, 0x3fde41, HI(0x3fd000), 0xe42, 1, 1);
			m68k_bus_map(0x3fde44, uv - 1, HI(0x3fde44), uv - 0x3fde44, 1, 1);
			m68k_bus_map(uv + 2, 0x3fdfff, HI(uv + 2), 0x3fe000 - (uv + 2), 1, 1);
			break;
		}
		default:
			m68k_bus_map(0x000000, 0x03ffff, s_rom, 0x40000, 1, 0);
			map_hi(0, 0x3e0000);
			break;
		}
		m68k_bus.read8 = main_read8;
		m68k_bus.read16 = main_read16;
		m68k_bus.write8 = main_write8;
		m68k_bus.write16 = main_write16;
		m68k_multi_capture(c);
	}
	m68k_multi_finish();
}

// ---- frame ----
static void capture(void)
{
	if (rbx_video_skipping())
		return;
	rbx_video_wait_idle();
	if (s_defer) {   // (the slot posted: drawn by vad_render)
		vad_slot *sl = &s_dr->s[s_cur];
		memcpy(sl->pal, s_pal, sizeof(sl->pal));
		sl->pending = 1;
		s_rslot = s_cur;
		s_cur ^= 1;   // (the other slot drawn and empty: the render is idle)
		rbx_video_frame_done();
		return;
	}
	memcpy(s_snap->frame, s_frame, sizeof(s_snap->frame));
	const int n = s_game == G_SHUUZ ? 0x400 : 0x800;
	for (int i = 0; i < n; i++)
		s_snap->pal[i] = irgb_1555(s_pal[i]);
	rbx_video_frame_done();
}

static void vad_render(void)
{
	if (s_defer) {
		vad_slot *sl = &s_dr->s[s_rslot];
		if (sl->pending) {   // (drawn once)
			sl->pending = 0;
			draw_slot(sl);
			for (int i = 0; i < 0x800; i++)
				s_dr->pal[i] = irgb_1555(sl->pal[i]);
		}
		for (int y = 0; y < VIS_H; y++)
			memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_frame + y * VIS_W, VIS_W * 2);
		memcpy(rbx_video.palette, s_dr->pal, sizeof(s_dr->pal));
		return;
	}
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->frame + y * VIS_W, VIS_W * 2);
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
}

static uint8_t relief_oki_read(void *user, uint32_t a)   // oki_map: 0-1ffff banked, 20000-3ffff fixed
{
	(void)user;
	a &= 0x3ffff;
	const uint32_t o = a < 0x20000 ? (uint32_t)v.adpcm_bank * 0x20000 + a : a;
	return o < s_oki_size ? s_okirom[o] : 0;
}

static void sound_line(void)   // relief / shuuz
{
	if (s_game == G_RELIEF) {
		const uint32_t rate = rbx_ym_rate(0);
		const int clocks = rbx_line_cycles(&s_ym_frac, 14318181 / 4, FRAME_MHZ, LINES);
		const int n0 = s_mix_n;
		s_mix_n += rbx_ym_advance(0, (uint32_t)clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (s_mix_n > s_mix_cap)
			s_mix_n = s_mix_cap;
		for (int i = n0; i < s_mix_n; i++) {
			v.oki_frac += s_oki.rate;
			while (v.oki_frac >= rate) {
				v.oki_frac -= rate;
				v.oki_cur = oki_sample(&s_oki);
			}
			s_mix[i] += v.oki_cur;
		}
	} else {
		int k = rbx_line_cycles(&s_oki_frac, s_oki.rate, FRAME_MHZ, LINES);
		for (; k > 0 && s_mix_n < s_mix_cap; k--)
			s_mix[s_mix_n++] = oki_sample(&s_oki);
	}
}

static void read_analog(void)
{
	if (s_game == G_OFFTWALL) {   // DIAL_V p1, DIAL p2, DIAL_V (reversed) p3
		v.dial[0] = (uint8_t)(v.dial[0] + rbx_analog_dpad(1, RBX_IPT_DIAL, 4));
		v.dial[1] = (uint8_t)(v.dial[1] + rbx_analog_dpad(2, RBX_IPT_DIAL, 4));
		v.dial[2] = (uint8_t)(v.dial[2] - rbx_analog_dpad(3, RBX_IPT_DIAL, 4));
	} else if (s_game == G_SHUUZ) {
		v.track[0] = (uint8_t)(v.track[0] + rbx_analog_dpad(1, RBX_IPT_TRACKBALL_X, 8));
		v.track[1] = (uint8_t)(v.track[1] - rbx_analog_dpad(1, RBX_IPT_TRACKBALL_Y, 8));
	}
}

static void vad_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int jsa = s_game == G_THUNDERJ || s_game == G_BATMAN || s_game == G_OFFTWALL;
	if (jsa) {
		if (s_game == G_THUNDERJ)
			jsa_set_test((rbx_port_read(s_port[2]) >> 1) & 1);
		else
			jsa_set_test((rbx_port_read(s_port[2]) >> 6) & 1);
		jsa_frame_begin();
	}
	read_analog();
	s_last_drawn = -1;
	s_mix_n = 0;
	const int jsh = 2 + s_lshift;   // (the 6502 at 1.79 MHz: a quarter / an eighth of the 68000's clock, s_line_cyc / 114)
	const int step_boost = s_line_cyc / 12, step_norm = s_line_cyc / (s_ncpu > 1 ? 12 : SLICES);
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == 0)
			eof_update();
		if (line == v.tilerow_next)
			update_tilerow(line);
		if (line == v.int_line) {
			v.int_line = -1;
			scanline_int(1);
		}
		if (line == VIS_H) {   // VIDEO_UPDATE_BEFORE_VBLANK
			update_partial(VIS_H - 1);
			capture();
		}
		for (int pos = 0; pos < s_line_cyc;) {
			int step = jsa && jsa_boosting() ? step_boost : step_norm;
			if (pos + step > s_line_cyc)
				step = s_line_cyc - pos;
			for (int c = 0; c < s_ncpu; c++) {
				s_mdebt[c] += step;
				if (c) {
					if (s_extra_release) {
						s_extra_release = 0;
						m68k_multi_reset_cpu(1);
					}
					if (s_extra_held) {
						s_mdebt[1] = 0;
						continue;
					}
				}
				if (s_mdebt[c] > 0) {
					if (s_ncpu > 1)
						m68k_multi_switch(c);
					s_hpos_base = pos >> s_lshift;
					s_mdebt[c] -= m68k_execute((int)s_mdebt[c]);
				}
			}
			if (s_ncpu > 1)
				m68k_multi_switch(0);
			pos += step;
			if (jsa) {
				s_sndacc += step;
				jsa_run(s_sndacc >> jsh);
				s_sndacc &= (1 << jsh) - 1;
			}
		}
		if (jsa)
			jsa_line();
		else
			sound_line();
	}
	if (jsa)
		jsa_frame_end();
	else {
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	}
}

// ---- init / reset ----
static void vad_reset(void)
{
	memset(s_hi, 0, 0x20000);
	if (s_low)
		memset(s_low, 0, 0x10000);
	memset(&v, 0, sizeof(v));
	v.int_line = -1;
	v.tilerow_next = 0;
	v.ym_vol = 15;
	v.overall_vol = 127;
	s_mo.bank = 0;
	amo_set_xscroll(&s_mo, 0);
	amo_set_yscroll(&s_mo, 0);
	s_eep_unlocked = 0;
	s_extra_held = s_extra_release = 0;
	s_mdebt[0] = s_mdebt[1] = 0;
	s_sndacc = 0;
	s_line = 0;
	s_last_drawn = -1;
	update_pf_xscrolls();
	if (s_game == G_THUNDERJ || s_game == G_BATMAN || s_game == G_OFFTWALL)
		jsa_reset();
	else {
		oki_reset(&s_oki);
		if (s_game == G_RELIEF) {
			rbx_ym_reset(0);
			rbx_ym_set_volume(0, 256);
			s_oki.gain = 128;
		}
	}
	s_ym_frac = s_oki_frac = 0;
	m68k_multi_reset();
	for (int c = 0; c < s_ncpu; c++)
		m68k_multi_set_asserted(c, 0);
	if (s_defer) {
		rbx_video_wait_idle();
		draw_sync();
	}
}

static void vad_exit(void);

// decode an 8x8 4bpp set: planes as MAME's planeoffset (bit offsets, the first the MSB)
static int decode(rbx_gfx *g, const uint8_t *rom, uint32_t frac_bytes, const uint32_t planes[], int nplanes,
                  const uint32_t xo[8], const uint32_t yo[8], uint32_t inc)
{
	const rbx_gfx_layout l = { 8, 8, nplanes, planes, xo, yo, inc };
	return rbx_gfx_decode(g, &l, rom, frac_bytes);
}

static int vad_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_game = !strncmp(m, "thunderj", 8) ? G_THUNDERJ : !strncmp(m, "batman", 6) ? G_BATMAN :
	         !strncmp(m, "relief", 6) ? G_RELIEF : !strncmp(m, "offtwall", 8) ? G_OFFTWALL : G_SHUUZ;
	s_ncpu = s_game == G_THUNDERJ ? 2 : 1;
	s_line_cyc = s_game == G_BATMAN ? 912 : 456;
	s_lshift = s_game == G_BATMAN ? 1 : 0;
	s_pf_xoffset = s_game == G_BATMAN ? 2 : 0;
	s_pf2_xoffset = s_game == G_BATMAN ? 6 : 4;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_xrom = NULL;
	s_xrom_size = 0;
	if (s_game == G_THUNDERJ)
		s_xrom = rbx_region("extra", &s_xrom_size);
	if (s_game == G_OFFTWALL && strstr(m, ":offtwalc"))
		s_xrom = s_rom;   // (marks the cocktail set's workaround addresses)
	if (!s_rom || (s_game == G_THUNDERJ && !s_xrom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (s_game == G_THUNDERJ)
		m68k_bus_swap16(s_xrom, s_xrom_size);
	static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	static const uint32_t x16[8] = { 0, 1, 2, 3, 8, 9, 10, 11 }, y16[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
	int rc = 0;
	uint32_t ts = 0, ss = 0, cs = 0;
	if (s_game == G_RELIEF) {
		uint8_t *gfx = rbx_region("gfx", &ts);
		if (!gfx) { rbx_fail("%s: ROM regions missing", g->set); return -1; }
		const uint32_t f = ts / 5, fb = f * 8;
		const uint32_t pp[4] = { 3 * fb, 2 * fb, fb, 0 }, mp[5] = { 4 * fb, 3 * fb, 2 * fb, fb, 0 };
		static const uint32_t ry[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
		rc |= decode(&s_gfx_pf, gfx, f, pp, 4, x8, ry, 128);
		rc |= decode(&s_gfx_mo, gfx + 1, f, mp, 5, x8, ry, 128);
	} else if (s_game == G_OFFTWALL) {
		uint8_t *spr = rbx_region("sprites", &ss);
		if (!spr) { rbx_fail("%s: ROM regions missing", g->set); return -1; }
		const uint32_t hb = ss / 2 * 8;
		const uint32_t pp[4] = { hb, hb + 4, 0, 4 };
		rc |= decode(&s_gfx_pf, spr, ss / 2, pp, 4, x16, y16, 128);
	} else if (s_game == G_SHUUZ) {
		uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss);
		if (!tiles || !spr) { rbx_fail("%s: ROM regions missing", g->set); return -1; }
		const uint32_t ht = ts / 2 * 8, hs = ss / 2 * 8;
		const uint32_t pt[4] = { 0, 4, ht, ht + 4 }, ps[4] = { 0, 4, hs, hs + 4 };
		rc |= decode(&s_gfx_pf, tiles, ts / 2, pt, 4, x16, y16, 128);
		rc |= decode(&s_gfx_mo, spr, ss / 2, ps, 4, x16, y16, 128);
	} else {
		uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss), *chars = rbx_region("chars", &cs);
		if (!tiles || !spr || !chars) { rbx_fail("%s: ROM regions missing", g->set); return -1; }
		const uint32_t qt = ts / 4 * 8, qs = ss / 4 * 8;
		if (s_game == G_THUNDERJ) {   // gfx_8x8x4_planar: RGN_FRAC(3,4) .. 0
			const uint32_t pt[4] = { 3 * qt, 2 * qt, qt, 0 }, ps[4] = { 3 * qs, 2 * qs, qs, 0 };
			rc |= decode(&s_gfx_pf, tiles, ts / 4, pt, 4, x8, y8, 64);
			rc |= decode(&s_gfx_mo, spr, ss / 4, ps, 4, x8, y8, 64);
		} else {   // batman pfmolayout: RGN_FRAC(0,4) .. 3
			const uint32_t pt[4] = { 0, qt, 2 * qt, 3 * qt }, ps[4] = { 0, qs, 2 * qs, 3 * qs };
			rc |= decode(&s_gfx_pf, tiles, ts / 4, pt, 4, x8, y8, 64);
			rc |= decode(&s_gfx_mo, spr, ss / 4, ps, 4, x8, y8, 64);
		}
		static const uint32_t ap[2] = { 0, 4 };
		const rbx_gfx_layout la = { 8, 8, 2, ap, x16, y16, 128 };
		rc |= rbx_gfx_decode(&s_gfx_an, &la, chars, cs);
	}
	if (rc) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		vad_exit();
		return -1;
	}
	// the motion objects
	amo_config moc = {
		1, 1, 0, 0, 0, 0,   // banks, linked, split, reverse, swapxy, nextneighbor
		8, 0, 0, 0x100, 0,  // slipheight, slipoffset, maxperline, palettebase, transpen
		{ 0x00ff, 0, 0, 0 }, { 0, 0x7fff, 0, 0 }, { 0, 0, 0x000f, 0 }, { 0, 0, 0xff80, 0 }, { 0, 0, 0, 0xff80 },
		{ 0, 0, 0, 0x0070 }, { 0, 0, 0, 0x0007 }, { 0, 0x8000, 0, 0 }, { 0 }, { 0 }, { 0 }, { 0 }, { 0 }, 0
	};
	if (s_game == G_THUNDERJ || s_game == G_BATMAN) {
		moc.reverse = 1;
		moc.link[0] = 0x03ff;
		moc.priority[2] = 0x0070;
	}
	if (s_game == G_SHUUZ)
		moc.palettebase = 0;
	if (amo_init(&s_mo, &moc, 8, 8)) {
		rbx_fail("%s: out of memory", g->set);
		vad_exit();
		return -1;
	}
	s_mo.gfx[0] = s_game == G_OFFTWALL ? &s_gfx_pf : &s_gfx_mo;
	s_mo.granularity[0] = 16;
	if (s_game == G_BATMAN)
		s_mo.xoffset = -1;
	// memory
	s_hi = (uint16_t *)calloc(1, 0x20000);
	s_low = s_game == G_THUNDERJ || s_game == G_BATMAN ? (uint16_t *)calloc(1, 0x10000) : NULL;
	s_frame = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_mobm = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_pri = (uint8_t *)calloc(VIS_W * VIS_H, 1);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_hi || ((s_game == G_THUNDERJ || s_game == G_BATMAN) && !s_low) || !s_frame || !s_mobm || !s_pri || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		vad_exit();
		return -1;
	}
	s_pal = HI(0x3e0000);
	if (s_game == G_OFFTWALL || s_game == G_SHUUZ) {
		s_pf = HI(0x3f4000);
		s_pf2 = s_pf;
		s_eof = HI(0x3f5f00);
		s_slip = HI(0x3f5f80);
		s_ext = HI(0x3f6000);
		s_mob = HI(0x3fd000);
		s_alpha = NULL;
	} else {
		s_pf2 = HI(0x3f0000);
		s_pf = HI(0x3f2000);
		s_ext = HI(0x3f4000);
		s_mob = HI(0x3f6000);
		s_alpha = s_game == G_RELIEF ? NULL : HI(0x3f8000);
		s_eof = HI(0x3f8f00);
		s_slip = HI(0x3f8f80);
	}
	// the drawing: deferred (ThunderJaws, Batman), or on the emulation's RAM
	s_defer = s_game == G_THUNDERJ || s_game == G_BATMAN;
	s_nodefer = getenv("RBX_VAD_NODEFER") != NULL;
	// (RBX_VAD_JCAP: the journal's size in words; small to test the full journal's path)
	s_jcap = getenv("RBX_VAD_JCAP") ? (uint32_t)atoi(getenv("RBX_VAD_JCAP")) : 0x8000;
	if (s_jcap < 1)
		s_jcap = 1;
	if (s_defer) {
		s_dr = calloc(1, sizeof(*s_dr));
		if (s_dr)
			for (int i = 0; i < 2; i++)
				if (!(s_dr->s[i].j = (uint32_t *)malloc(s_jcap * sizeof(uint32_t)))) {
					rbx_fail("%s: out of memory", g->set);
					vad_exit();
					return -1;
				}
		if (!s_dr) {
			rbx_fail("%s: out of memory", g->set);
			vad_exit();
			return -1;
		}
		uint16_t *r = s_dr->ram;
		s_src.pf2 = r;
		s_src.pf = r + 0x1000;
		s_src.ext = r + 0x2000;
		s_src.mob = r + 0x3000;
		s_src.alpha = r + 0x4000;
		s_src.slip = r + 0x47c0;
		s_src.mo = &s_dr->mo;
	} else {
		s_src.pf = s_pf;
		s_src.pf2 = s_pf2;
		s_src.ext = s_ext;
		s_src.mob = s_mob;
		s_src.alpha = s_alpha;
		s_src.slip = s_slip;
		s_src.mo = &s_mo;
	}
	// ports
	static const char *const names[5][8] = {
		{ "260000", "260010", "260012", "JSA", NULL, NULL, NULL, NULL },
		{ "260000", "260002", "260010", "JSA", NULL, NULL, NULL, NULL },
		{ "260000", "260002", "260010", "260012", NULL, NULL, NULL, NULL },
		{ "260000", "260002", "260010", "260012", "260020", "260022", "260024", "JSA" },
		{ "SYSTEM", "BUTTONS", NULL, NULL, NULL, NULL, NULL, NULL },
	};
	for (int i = 0; i < 8; i++)
		s_port[i] = names[s_game][i] ? rbx_port_find(names[s_game][i]) : -1;
	// sound
	int src = 0;
	if (s_game == G_THUNDERJ || s_game == G_BATMAN || s_game == G_OFFTWALL) {
		uint32_t js, os = 0;
		uint8_t *jrom = rbx_region("jsa:cpu", &js);
		uint8_t *oki = s_game == G_OFFTWALL ? NULL : rbx_region("jsa:oki1", &os);
		if (!jrom || js < 0x10000 || (s_game != G_OFFTWALL && !oki)) {
			rbx_fail("%s: ROM regions missing", g->set);
			vad_exit();
			return -1;
		}
		jsa_config jc;
		memset(&jc, 0, sizeof(jc));
		jc.type = s_game == G_THUNDERJ ? 2 : 3;
		jc.out = JSA_OUT_MONO;
		jc.gain = s_game == G_THUNDERJ ? 205 : 256;   // (0.8 / 1.0)
		jc.rom = jrom;
		jc.oki = oki;
		jc.oki_size = os;
		jc.port = s_port[s_game == G_OFFTWALL ? 7 : 3];
		jc.main_int = main_irq6;
		src = jsa_init(&jc);
	} else {
		s_okirom = rbx_region("oki", &s_oki_size);
		if (!s_okirom) {
			rbx_fail("%s: ROM regions missing", g->set);
			vad_exit();
			return -1;
		}
		uint32_t rate;
		if (s_game == G_RELIEF) {
			oki_init(&s_oki, 14318181 / 12, 0, s_okirom, s_oki_size, 128);
			s_oki.read = relief_oki_read;
			rbx_ym_config yc;
			memset(&yc, 0, sizeof(yc));
			yc.type = RBX_YM2413;
			yc.clock = 14318181 / 4;
			yc.gain[0] = yc.gain[1] = 256;
			src = rbx_ym_init(0, &yc);
			rate = src ? 0 : rbx_ym_rate(0);
		} else {
			oki_init(&s_oki, 14318181 / 16, 1, s_okirom, s_oki_size, 256);
			rate = s_oki.rate;
		}
		s_mix_cap = (int)(rate / 40 + 64);
		s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		if (!src && (!s_mix || rbx_audio_setup(rate)))
			src = -1;
	}
	if (src || rbx_video_setup(VIS_W, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		vad_exit();
		return -1;
	}
	// the EEPROM: its region, else blank (0xff), then the saved file
	{
		uint32_t es;
		const uint8_t *e = rbx_region_opt("eeprom", &es);
		memset(s_eeprom, 0xff, sizeof(s_eeprom));
		if (e)
			memcpy(s_eeprom, e, es < sizeof(s_eeprom) ? es : sizeof(s_eeprom));
	}
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t tmp[0x800];
				if (fread(tmp, 1, sizeof(tmp), f) == sizeof(tmp))
					memcpy(s_eeprom, tmp, sizeof(tmp));
				fclose(f);
			}
		}
	}
	if (m68k_multi_init(s_ncpu)) {
		rbx_fail("%s: out of memory", g->set);
		vad_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	map_main();
	vad_reset();
	return 0;
}

static void vad_exit(void)
{
	rbx_video_wait_idle();
	if (s_nv_path[0]) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(s_eeprom, 1, sizeof(s_eeprom), f);
			fclose(f);
		}
		s_nv_path[0] = 0;
	}
	m68k_set_mame_timing(0);
	m68k_multi_exit();
	if (s_game == G_THUNDERJ || s_game == G_BATMAN || s_game == G_OFFTWALL)
		jsa_exit();
	else if (s_game == G_RELIEF)
		rbx_ym_exit(0);
	amo_exit(&s_mo);
	rbx_gfx_free(&s_gfx_pf);
	rbx_gfx_free(&s_gfx_mo);
	rbx_gfx_free(&s_gfx_an);
	free(s_hi);
	free(s_low);
	free(s_frame);
	free(s_mobm);
	free(s_pri);
	free(s_snap);
	free(s_mix);
	if (s_dr) {
		free(s_dr->s[0].j);
		free(s_dr->s[1].j);
		free(s_dr);
		s_dr = NULL;
	}
	s_defer = 0;
	s_hi = s_low = s_frame = s_mobm = NULL;
	s_pri = NULL;
	s_snap = NULL;
	s_mix = NULL;
}

// ---- save state ----
static int vad_state(void *ctx, int load)
{
	uint32_t asserted[2] = { m68k_multi_asserted(0), s_ncpu > 1 ? m68k_multi_asserted(1) : 0 };
	int32_t regs[8] = { s_eep_unlocked, (int32_t)s_mdebt[0], (int32_t)s_mdebt[1], s_sndacc, s_extra_held,
	                    s_extra_release, s_mo.xscroll, s_mo.yscroll };
	int rc = 0;
	rc |= m68k_multi_state(ctx, load);
	rc |= rbx_state_io(ctx, "asserted", asserted, sizeof(asserted));
	rc |= rbx_state_io(ctx, "hi", s_hi, 0x20000);
	if (s_low)
		rc |= rbx_state_io(ctx, "low", s_low, 0x10000);
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "vad", &v, sizeof(v));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	if (s_game == G_THUNDERJ || s_game == G_BATMAN || s_game == G_OFFTWALL)
		rc |= jsa_state(ctx, load);
	else {
		rc |= rbx_state_io(ctx, "oki", &s_oki.v, sizeof(s_oki.v));
		rc |= rbx_state_io(ctx, "okicmd", &s_oki.command, sizeof(s_oki.command));
		if (s_game == G_RELIEF)
			rc |= rbx_ym_state(0, ctx, load);
	}
	if (!rc && load) {
		for (int c = 0; c < s_ncpu; c++)
			m68k_multi_set_asserted(c, asserted[c]);
		s_eep_unlocked = regs[0];
		s_mdebt[0] = regs[1];
		s_mdebt[1] = regs[2];
		s_sndacc = regs[3];
		s_extra_held = regs[4];
		s_extra_release = regs[5];
		s_mo.xscroll = regs[6];
		s_mo.yscroll = regs[7];
		if (s_game == G_RELIEF) {
			rbx_ym_set_volume(0, v.ym_vol * v.overall_vol * 256 / (127 * 15));
			s_oki.gain = 128 * v.overall_vol / 127;
		}
		if (s_defer) {
			rbx_video_wait_idle();
			draw_sync();
		}
	}
	return rc ? -1 : 0;
}

static int vad_save(void *ctx) { return vad_state(ctx, 0); }
static int vad_load(void *ctx) { return vad_state(ctx, 1); }
static int vad_supported(const char *machine)
{
	return !strncmp(machine, "thunderj", 8) || !strncmp(machine, "batman", 6) || !strncmp(machine, "relief", 6) ||
	       !strncmp(machine, "offtwall", 8) || !strncmp(machine, "shuuz", 5);
}

const rbx_driver rbx_drv_atarivad = { "Atari VAD", vad_init, vad_exit, vad_reset, vad_frame, vad_save, vad_load,
                                      vad_supported, vad_render, NULL, .skip_ok = 1 };
