/*  Atari GX2 hardware: Space Lords, Moto Frenzy, Road Riot's Revenge. Ported from MAME src/mame/atari/atarigx2.cpp,
    atarigx2.h, atarigx2_v.cpp and the blend_gfx of atarigen.cpp (BSD-3-Clause, copyright-holders: Aaron Giles; the
    Moto Frenzy and Space Lords protection reverse engineered by Morten Shearman Kirkegaard, Samuel Neves, Peter
    Wilhelmsen).
    68EC020 at 14.318 MHz on a 32-bit bus; the G42's video: a 128x64 playfield of 8x8 6bpp tiles (16 banks, colour
    banks and a priority from the alphanumerics' scroll words), the RLE motion objects (atarirle.c), a 64x32
    alphanumerics layer whose last columns hold the playfield's scroll (read every 8 scanlines). The XGA protection
    FPGAs (atarixga.c: 136094-0072 on Moto Frenzy, 136095-0072 on Space Lords), Road Riot's Revenge's legacy (non
    working) protection RAM, an ADC0809, a 2816 parallel EEPROM. Sound: the JSA IIIs (atarijsa.c, type 4). IRQ 4 at
    the VBLANK, IRQ 5 from the sound response.
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the DSPCOM / Clarn link boards (ADSP-2105), the watchdog, the coin counters. Road Riot's Revenge's
    lookup table of protection_r is not taken: MAME's rrreveng_prot_r covers its only reader (0xca0fc0).
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/adc0808.h"
#include "../video/atarirle.h"
#include "../machine/atarijsa.h"
#include "../machine/atarixga.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_CYC 912               // set_raw(14.318181 MHz / 2, 456, 0, 336, 262, 0, 240): in 68EC020 clocks
#define LINES 262
#define VIS_W 336
#define VIS_H 240
#define FRAME_MHZ 59923
#define SLICES 4
#define NAN_ 0x1000                // (the alphanumerics: 0x20000 bytes, 32 bytes each)

enum { G_SPCLORDS, G_MOTOFREN, G_RRREVENG };
static int s_game;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static uint8_t *s_pfpix, *s_anpix;   // decoded, a byte a pixel
static uint32_t s_npf;
static arle_t s_rle;
static atarixga_t s_xga;
static adc0808_t s_adc;
static int s_playfield_base;

// main memory (host-order words)
static uint16_t s_ramc8[0x800];      // c80000-c80fff
static uint16_t s_pal[0x800];        // d40000-d40fff
static uint16_t s_vram[0x8000];      // d70000-d7ffff (the playfield at 0x1000, the alphanumerics at 0x3000, the RLE RAM
                                     // at 0x4000, the MO command at 0x5100)
static uint16_t s_wram[0x4000];      // ff8000-ffffff
#define PF_RAM (s_vram + 0x1000)
#define AN_RAM (s_vram + 0x3000)
#define RLE_RAM (s_vram + 0x4000)
static uint32_t s_prot_ram[0x400];   // Road Riot's Revenge: the legacy protection RAM (ca0000-ca0fff)
static uint16_t s_last_write, s_last_write_offset;
static uint8_t s_eeprom[0x800];
static int s_eep_unlocked;
static char s_nv_path[512];
static int s_port_p1p2, s_port_service, s_port_special, s_port_jsa, s_port_a2d[8];
static int s_line;
static int64_t s_mdebt;
static int s_sndacc, s_adcacc;
static int s_pf_tile_bank, s_pf_color_bank, s_pf_xscroll, s_pf_yscroll;
static int s_last_drawn;
static int s_first_frame;            // (the scanline timer's first expiry: time_until_pos(0) at the reset, a frame on)

// video
static uint16_t *s_frame;            // VIS_W x VIS_H being drawn

// a band of lines to draw and the video state it is drawn with (update_partial's)
typedef struct {
	int16_t y0, y1, xscroll, yscroll;
	uint8_t tile_bank, color_bank;
	uint32_t jpos;                   // the journal's length when the band was taken
} gx2_band;

// The drawing runs from a journal (on the render thread when there is one). The writes to d72000-d76fff (the
// playfield, the alphanumerics) go through the handlers, which log each word written to the journal of the frame
// being emulated; update_partial logs a band with the journal's length and copies the band's rows of the MO bitmap
// shown. The drawing side keeps its own copy of that RAM (as it was at the last frame drawn): for each band it applies
// the journal up to the band's position and draws the lines. A full journal is drawn up to there by the emulation
// thread (after waiting for the render), then started again.
// RBX_GX2_NODEFER=1: every band drawn at once on the emulation thread (the same way)
#define DR_W0 0x1000                 // the drawn RAM: s_vram's words 0x1000-0x37ff
#define DR_W 0x2800
typedef struct {
	uint32_t *j;                     // (word index << 16 | value)
	uint32_t jn;
	int nb;
	gx2_band b[VIS_H];
	uint16_t pal[0x800];             // the palette RAM at the vblank
	uint16_t *mo;                    // the MO bitmap's rows, each as its band saw it
	int pending;                     // posted, not drawn yet
} gx2_slot;
static struct {
	uint16_t ram[DR_W];
	gx2_slot s[2];
	uint32_t pal[0x800];
} *s_dr;
static int s_nodefer, s_cur, s_rslot;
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

static void draw_lines(const gx2_band *bd, const uint16_t *mo)   // screen_update on [y0, y1] (mo: the MO bitmap)
{
	const int y0 = bd->y0, y1 = bd->y1;
	const uint16_t *const pf_ram = s_dr->ram, *const an_ram = s_dr->ram + 0x2000;
	const int pfpri = (bd->color_bank >> 2) & 7;
	const int colbase = (s_playfield_base >> 5) + ((bd->color_bank << 3) & 0x18);
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = s_frame + y * VIS_W;
		// the playfield (128x64: atarigx2_playfield_scan, the left half from 0x1000)
		const int ty = (y + bd->yscroll) & 511;
		const int row = ty >> 3, py = ty & 7;
		int x = 0, tx = bd->xscroll & 1023;
		const uint16_t *pfrow = pf_ram + row * 64;
		while (x < VIS_W) {
			const int col = tx >> 3;
			const uint16_t data = pfrow[(1 - (col >> 6)) * 0x1000 + (col & 63)];
			const uint32_t code = rbx_wrap((uint32_t)((bd->tile_bank << 12) | (data & 0xfff)), s_npf);
			const uint16_t color = (uint16_t)((colbase + ((data >> 12) & 7)) * 32);
			const uint8_t *src = s_pfpix + code * 64 + py * 8;
			int px = tx & 7, n = 8 - px;
			if (n > VIS_W - x)
				n = VIS_W - x;
			if (n == 8) {   // (a whole tile: fixed-length loops the compiler vectorizes)
				uint16_t *dd = d + x;
				if (data >> 15)
					for (int k = 0; k < 8; k++)
						dd[k] = (uint16_t)(color + src[7 - k]);
				else
					for (int k = 0; k < 8; k++)
						dd[k] = (uint16_t)(color + src[k]);
			} else if (data >> 15) {
				for (int k = 0; k < n; k++)
					d[x + k] = (uint16_t)(color + src[7 - px - k]);
			} else {
				for (int k = 0; k < n; k++)
					d[x + k] = (uint16_t)(color + src[px + k]);
			}
			x += n;
			tx = (tx + n) & 1023;
		}
		// the motion objects against the playfield's priority (4 empty pixels skipped at once)
		const uint16_t *m = mo + y * VIS_W;
		for (x = 0; x < VIS_W; x += 4) {
			uint64_t q;
			memcpy(&q, m + x, 8);
			if (!q)
				continue;
			for (int k = x; k < x + 4; k++)
				if (m[k] && (m[k] >> ARLE_PRIORITY_SHIFT) >= pfpri)
					d[k] = m[k] & 0x0fff;
		}
		// the alphanumerics (64x32, by rows; pen 0 transparent unless opaque)
		const int arow = y >> 3, apy = y & 7;
		for (int c = 0; c < VIS_W / 8; c++) {
			const uint16_t data = an_ram[arow * 64 + c];
			const uint8_t *src = s_anpix + (uint32_t)(data & 0xfff) * 64 + apy * 8;
			uint64_t q;
			memcpy(&q, src, 8);
			const uint16_t color = (uint16_t)(((data >> 12) & 0x0f) * 16);
			uint16_t *dd = d + c * 8;
			if (data & 0x8000) {
				for (int k = 0; k < 8; k++)
					dd[k] = (uint16_t)(color + src[k]);
			} else if (q) {
				for (int k = 0; k < 8; k++)
					if (src[k])
						dd[k] = (uint16_t)(color + src[k]);
			}
		}
	}
}

// the slot's bands drawn (each after the journal up to its position), then the rest of the journal applied: the
// drawing side's RAM is the emulation's of the slot's end
static void draw_slot(gx2_slot *sl)
{
	uint16_t *const ram = s_dr->ram;
	const uint32_t *const j = sl->j;
	uint32_t p = 0;
	for (int i = 0; i < sl->nb; i++) {
		const gx2_band *b = &sl->b[i];
		for (; p < b->jpos; p++)
			ram[j[p] >> 16] = (uint16_t)j[p];
		draw_lines(b, sl->mo);
	}
	for (; p < sl->jn; p++)
		ram[j[p] >> 16] = (uint16_t)j[p];
	sl->nb = 0;
	sl->jn = 0;
}

// (the emulation thread) the slot being filled drawn now: the journal full, or RBX_GX2_NODEFER
static void flush_bands(void)
{
	rbx_video_wait_idle();   // (the drawing side's RAM and bitmap free: the last frame drawn)
	draw_slot(&s_dr->s[s_cur]);
}

static inline void jlog(uint32_t i)   // s_vram's word i (in the drawn RAM) written
{
	gx2_slot *sl = &s_dr->s[s_cur];
	if (sl->jn == s_jcap)
		flush_bands();
	sl->j[sl->jn++] = (i - DR_W0) << 16 | s_vram[i];
}

// the drawing side's RAM set to the emulation's, nothing pending (reset, state load: the render idle)
static void draw_sync(void)
{
	memcpy(s_dr->ram, s_vram + DR_W0, sizeof(s_dr->ram));
	for (int i = 0; i < 2; i++) {
		s_dr->s[i].nb = 0;
		s_dr->s[i].jn = 0;
		s_dr->s[i].pending = 0;
	}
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
	gx2_slot *sl = &s_dr->s[s_cur];
	gx2_band *b = &sl->b[sl->nb++];   // (at most VIS_H bands a slot)
	b->y0 = (int16_t)(s_last_drawn + 1);
	b->y1 = (int16_t)vpos;
	b->xscroll = (int16_t)s_pf_xscroll;
	b->yscroll = (int16_t)s_pf_yscroll;
	b->tile_bank = (uint8_t)s_pf_tile_bank;
	b->color_bank = (uint8_t)s_pf_color_bank;
	b->jpos = sl->jn;
	const int o = b->y0 * VIS_W;
	memcpy(sl->mo + o, arle_vram(&s_rle, 0) + o, (size_t)(vpos - b->y0 + 1) * VIS_W * sizeof(uint16_t));
	s_last_drawn = vpos;
	if (s_nodefer)
		flush_bands();
}

static void scanline_update(int scanline)   // the alphanumerics' scroll words, every 8 scanlines
{
	int offset = (scanline / 8) * 64 + 48;
	if (offset >= 0x800)
		return;
	for (int i = 0; i < 8; i++) {
		const int line = scanline + i;
		uint16_t word = AN_RAM[offset++];   // horizontal scroll and colour bank
		if (word & 0x8000) {
			const int newscroll = (word >> 5) & 0x3ff, newbank = word & 0x1f;
			if (newscroll != s_pf_xscroll) {
				if (line > 0)
					update_partial(line - 1);
				s_pf_xscroll = newscroll;
			}
			if (newbank != s_pf_color_bank) {
				if (line > 0)
					update_partial(line - 1);
				s_pf_color_bank = newbank;
			}
		}
		word = AN_RAM[offset++];   // vertical scroll and tile bank (4 bits on the GX2)
		if (word & 0x8000) {
			const int newscroll = ((word >> 6) - line) & 0x1ff, newbank = word & 15;
			if (newscroll != s_pf_yscroll) {
				if (line > 0)
					update_partial(line - 1);
				s_pf_yscroll = newscroll;
			}
			if (newbank != s_pf_tile_bank) {
				if (line > 0)
					update_partial(line - 1);
				s_pf_tile_bank = newbank;
			}
		}
	}
}

// ---- main bus: MAME's 32-bit accesses (a long-aligned, mem_mask) ----
static void main_irq5(int state) { m68k_bus_set_line(5, state); }

static inline uint32_t ram_r32(const uint16_t *w, uint32_t i) { return (uint32_t)w[i] << 16 | w[i + 1]; }
static inline void ram_w32(uint16_t *w, uint32_t i, uint32_t d, uint32_t mask)
{
	if (mask & 0xffff0000u)
		w[i] = (uint16_t)((w[i] & ~(mask >> 16)) | ((d & mask) >> 16));
	if (mask & 0x0000ffffu)
		w[i + 1] = (uint16_t)((w[i + 1] & ~mask) | (d & mask));
}

static uint8_t a2d_data_r(int offset)
{
	const uint8_t r = adc0808_data_r(&s_adc);
	adc0808_start(&s_adc, offset & 7);
	return r;
}

static uint32_t service_r(void)   // SERVICE: the custom bits
{
	uint32_t v = rbx_port_read(s_port_service) & ~0xb8u;
	if (s_adc.eoc) v |= 0x08;                          // A2D.EOC (active high)
	if (!jsa_sound_to_main_ready()) v |= 0x10;         // /AUDIRQ (active low)
	if (!jsa_main_to_sound_ready()) v |= 0x20;         // /AUDFULL (active low)
	if (s_line >= VIS_H) v |= 0x80;                    // VBLANK (active high)
	return v & 0xffff;
}

static uint32_t bus_r32(uint32_t a, uint32_t mask)
{
	if (a >= 0xc80000 && a < 0xc81000) {
		if (s_game == G_SPCLORDS && a >= 0xc80f00)
			return xga_polylsb_read(&s_xga, (a - 0xc80f00) >> 2, mask);
		return ram_r32(s_ramc8, (a - 0xc80000) >> 1);
	}
	if (a >= 0xca0000 && a < 0xca1000) {
		const uint32_t off = (a - 0xca0000) >> 2;
		if (s_game != G_RRREVENG)
			return xga_read(&s_xga, off, mask);
		if (off == 0x3f0)   // rrreveng_prot_r
			return 0;
		uint32_t r = s_prot_ram[off];   // atarigx2_protection_r
		if (off == 0x300)
			r |= 0x80000000u;
		return r;
	}
	if (a >= 0xd00000 && a < 0xd00010) {   // a2d_data_r (umask32 0xff00ff00)
		const int o = (int)((a - 0xd00000) >> 1);
		uint32_t r = 0x00ff00ffu;
		if (mask & 0xff000000u) r |= (uint32_t)a2d_data_r(o) << 24;
		if (mask & 0x0000ff00u) r |= (uint32_t)a2d_data_r(o + 1) << 8;
		return r;
	}
	if (a >= 0xd20000 && a < 0xd21000) {   // the EEPROM (umask32 0xff00ff00)
		const uint32_t o = (a - 0xd20000) >> 1;
		return 0x00ff00ffu | (uint32_t)s_eeprom[o & 0x7ff] << 24 | (uint32_t)s_eeprom[(o + 1) & 0x7ff] << 8;
	}
	switch (a) {
	case 0xe80000: return rbx_port_read(s_port_p1p2);
	case 0xe82000: { const uint32_t t = service_r(); return t << 16 | t; }
	case 0xe82004: { const uint32_t t = rbx_port_read(s_port_special) & 0xffff; return t << 16 | t; }
	case 0xe86000: {
		uint32_t r = 0x00ffffffu;
		if (mask & 0xff000000u)
			r |= (uint32_t)jsa_main_response_r() << 24;
		return r;
	}
	default: return 0xffffffffu;   // (unmap_value_high)
	}
}

static void latch_w(uint32_t data, uint32_t mask)
{
	if (mask & 0xff000000u)   // bits 13-11: the MO control bits
		arle_control_write(&s_rle, (uint8_t)((data >> 27) & 7), s_line);
	if (mask & 0x00ff0000u)   // /SNDRES: the sound CPU's reset line
		jsa_cpu_reset_line(!((data >> 20) & 1));
}

static void bus_w32(uint32_t a, uint32_t d, uint32_t mask)
{
	if (a >= 0xc80000 && a < 0xc81000) {
		if (s_game == G_SPCLORDS && a >= 0xc80f00)
			xga_polylsb_write(&s_xga, (a - 0xc80f00) >> 2, d);
		else
			ram_w32(s_ramc8, (a - 0xc80000) >> 1, d, mask);
		return;
	}
	if (a >= 0xca0000 && a < 0xca1000) {
		const uint32_t off = (a - 0xca0000) >> 2;
		if (s_game != G_RRREVENG) {
			xga_write(&s_xga, off, d, mask);
			return;
		}
		s_prot_ram[off] = (s_prot_ram[off] & ~mask) | (d & mask);   // atarigx2_protection_w
		if (mask & 0xffff0000u) {
			s_last_write = (uint16_t)(s_prot_ram[off] >> 16);
			s_last_write_offset = (uint16_t)(off * 2);
		}
		if (mask & 0x0000ffffu) {
			s_last_write = (uint16_t)(s_prot_ram[off] & 0xffff);
			s_last_write_offset = (uint16_t)(off * 2 + 1);
		}
		return;
	}
	if (a >= 0xd20000 && a < 0xd21000) {   // the EEPROM (umask32 0xff00ff00, lock_after_write)
		const uint32_t o = (a - 0xd20000) >> 1;
		if ((mask & 0xff000000u) && s_eep_unlocked) {
			s_eeprom[o & 0x7ff] = (uint8_t)(d >> 24);
			s_eep_unlocked = 0;
		}
		if ((mask & 0x0000ff00u) && s_eep_unlocked) {
			s_eeprom[(o + 1) & 0x7ff] = (uint8_t)(d >> 8);
			s_eep_unlocked = 0;
		}
		return;
	}
	if (a >= 0xd72000 && a < 0xd77000) {   // the playfield, the alphanumerics: to the RAM and the journal
		const uint32_t i = (a - 0xd70000) >> 1;
		ram_w32(s_vram, i, d, mask);
		if (mask & 0xffff0000u)
			jlog(i);
		if (mask & 0x0000ffffu)
			jlog(i + 1);
		return;
	}
	if (a >= 0xd7a000 && a < 0xd7b000) {   // (the page of mo_command_w)
		ram_w32(s_vram, (a - 0xd70000) >> 1, d, mask);
		if (a == 0xd7a200 && (mask & 0xffff))
			arle_command_write(&s_rle, ((d & mask & 0xffff) == 2) ? ARLE_COMMAND_CHECKSUM : ARLE_COMMAND_DRAW);
		return;
	}
	if (a >= 0xd80000 && a < 0xda0000) {   // unlock_write32
		s_eep_unlocked = 1;
		return;
	}
	switch (a) {
	case 0xe06000:
		if (mask & 0xff000000u) {
			jsa_main_command_w((uint8_t)(d >> 24));
			m68k_end_timeslice();
		}
		break;
	case 0xe08000: latch_w(d, mask); break;
	case 0xe0c000: m68k_bus_set_line(4, 0); break;   // video_int_ack_w
	default: break;   // the ROM, the watchdog
	}
}


static uint16_t main_read16(uint32_t a)
{
	a &= 0xfffffe;
	const uint32_t r = bus_r32(a & ~3u, a & 2 ? 0x0000ffffu : 0xffff0000u);
	return (uint16_t)(a & 2 ? r : r >> 16);
}

static uint8_t main_read8(uint32_t a)
{
	a &= 0xffffff;
	const int sh = (3 - (int)(a & 3)) * 8;
	return (uint8_t)(bus_r32(a & ~3u, 0xffu << sh) >> sh);
}

static uint32_t main_read32(uint32_t a)
{
	if (a & 2)
		return (uint32_t)main_read16(a) << 16 | main_read16(a + 2);
	return bus_r32(a & 0xfffffc, 0xffffffffu);
}

static void main_write16(uint32_t a, uint16_t v)
{
	a &= 0xfffffe;
	if (a & 2)
		bus_w32(a & ~3u, (uint32_t)v << 16 | v, 0x0000ffffu);   // (the data on every lane, as MAME passes it)
	else
		bus_w32(a & ~3u, (uint32_t)v << 16 | v, 0xffff0000u);
}

static void main_write8(uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	const int sh = (3 - (int)(a & 3)) * 8;
	bus_w32(a & ~3u, v * 0x01010101u, 0xffu << sh);
}

static void main_write32(uint32_t a, uint32_t v)
{
	if (a & 2) {
		main_write16(a, (uint16_t)(v >> 16));
		main_write16(a + 2, (uint16_t)v);
		return;
	}
	bus_w32(a & 0xfffffc, v, 0xffffffffu);
}

static void map_main(void)
{
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x07ffff, s_rom, 0x80000, 1, 0);
	if (s_game != G_SPCLORDS)   // (Space Lords: the XGA's polynomial registers at c80f00: the page by the handlers)
		m68k_bus_map(0xc80000, 0xc80fff, s_ramc8, sizeof(s_ramc8), 1, 1);
	m68k_bus_map(0xd40000, 0xd40fff, s_pal, sizeof(s_pal), 1, 1);
	m68k_bus_map(0xd70000, 0xd71fff, s_vram, 0x2000, 1, 1);
	m68k_bus_map(0xd72000, 0xd76fff, (uint8_t *)s_vram + 0x2000, 0x5000, 1, 0);   // (writes: journaled)
	m68k_bus_map(0xd77000, 0xd79fff, (uint8_t *)s_vram + 0x7000, 0x3000, 1, 1);
	m68k_bus_map(0xd7a000, 0xd7afff, (uint8_t *)s_vram + 0xa000, 0x1000, 1, 0);   // (writes: the MO command)
	m68k_bus_map(0xd7b000, 0xd7ffff, (uint8_t *)s_vram + 0xb000, 0x5000, 1, 1);
	m68k_bus_map(0xff8000, 0xffffff, s_wram, sizeof(s_wram), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.read32 = main_read32;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	m68k_bus.write32 = main_write32;
}

// ---- frame ----
static void capture(void)
{
	if (rbx_video_skipping())
		return;
	rbx_video_wait_idle();
	gx2_slot *sl = &s_dr->s[s_cur];   // (the slot posted: drawn by gx2_render)
	memcpy(sl->pal, s_pal, sizeof(sl->pal));
	sl->pending = 1;
	s_rslot = s_cur;
	s_cur ^= 1;   // (the other slot drawn and empty: the render is idle)
	rbx_video_frame_done();
}

static void gx2_render(void)
{
	gx2_slot *sl = &s_dr->s[s_rslot];
	if (sl->pending) {   // (drawn once)
		sl->pending = 0;
		draw_slot(sl);
		for (int i = 0; i < 0x800; i++)
			s_dr->pal[i] = irgb_1555(sl->pal[i]);
	}
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_frame + y * VIS_W, VIS_W * 2);
	memcpy(rbx_video.palette, s_dr->pal, sizeof(s_dr->pal));
}

static void gx2_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	jsa_set_test((rbx_port_read(s_port_service) >> 6) & 1);
	jsa_frame_begin();
	s_last_drawn = -1;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == VIS_H) {   // VIDEO_UPDATE_BEFORE_VBLANK, the RLE's VBLANK, then the VBLANK IRQ
			update_partial(VIS_H - 1);
			capture();
			arle_vblank(&s_rle);
			m68k_bus_set_line(4, 1);
		}
		if (!(line & 7) && !s_first_frame)   // (configure_scanline(.., 0, 8): from the second frame's line 0)
			scanline_update(line);
		for (int pos = 0; pos < LINE_CYC;) {
			int step = jsa_boosting() ? 72 : LINE_CYC / SLICES;
			if (pos + step > LINE_CYC)
				step = LINE_CYC - pos;
			s_mdebt += step;
			if (s_mdebt > 0)
				s_mdebt -= m68k_execute((int)s_mdebt);
			pos += step;
			s_sndacc += step;   // (the 6502 at an eighth of the 68EC020's clock)
			jsa_run(s_sndacc >> 3);
			s_sndacc &= 7;
			s_adcacc += step;   // (the ADC at 14.318181 MHz / 16)
			if (adc0808_advance(&s_adc, s_adcacc >> 4)) {
				const int p = s_port_a2d[s_adc.addr & 7];
				s_adc.sar = (uint8_t)(p >= 0 ? rbx_port_read(p) : 0xff);
			}
			s_adcacc &= 15;
		}
		jsa_line();
	}
	jsa_frame_end();
	s_first_frame = 0;
}

// ---- init / reset ----
static void gx2_reset(void)
{
	memset(s_ramc8, 0, sizeof(s_ramc8));
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_vram, 0, sizeof(s_vram));
	memset(s_wram, 0, sizeof(s_wram));
	memset(s_prot_ram, 0, sizeof(s_prot_ram));
	s_last_write = s_last_write_offset = 0;
	arle_reset(&s_rle);
	xga_reset(&s_xga);
	s_pf_tile_bank = s_pf_color_bank = s_pf_xscroll = s_pf_yscroll = 0;
	s_eep_unlocked = 0;
	adc0808_reset(&s_adc);
	m68k_bus_irq_reset();
	jsa_reset();
	s_mdebt = 0;
	s_sndacc = s_adcacc = 0;
	s_line = 0;
	s_last_drawn = -1;
	s_first_frame = 1;
	m68k_pulse_reset();
	rbx_video_wait_idle();
	draw_sync();
}

static void gx2_exit(void);

// pflayout (planes 0-3: the nibbles of 16-bit rows, two halves RGN_FRAC(1,3) apart) blended with pftoplayout (bits
// 5-4 from RGN_FRAC(2,3)): blend_gfx(0, 2, 0x0f, 0x30)
static void decode_pf(const uint8_t *t, uint32_t size)
{
	const uint32_t third = size / 3 * 8, top = size / 3 * 2 * 8;
	static const uint32_t xo[8] = { 0, 4, 0, 4, 8, 12, 8, 12 };
	static const int half[8] = { 1, 1, 0, 0, 1, 1, 0, 0 };   // (RGN_FRAC(1,3) + 0, + 4, 0, 4, ...)
	static const uint32_t txo[8] = { 3, 2, 1, 0, 11, 10, 9, 8 };
	for (uint32_t c = 0; c < s_npf; c++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint32_t base = c * 128 + (uint32_t)y * 16;
				const uint32_t b = base + xo[x] + (half[x] ? third : 0);
				int p = 0;
				for (int pl = 0; pl < 4; pl++) {   // (planes 0, 1, 2, 3: the pixel's bits 3-0)
					const uint32_t o = b + (uint32_t)pl;
					p = p << 1 | ((t[o >> 3] >> (7 - (o & 7))) & 1);
				}
				const uint32_t o5 = top + base + 0 + txo[x], o4 = top + base + 4 + txo[x];
				p |= ((t[o5 >> 3] >> (7 - (o5 & 7))) & 1) << 5;
				p |= ((t[o4 >> 3] >> (7 - (o4 & 7))) & 1) << 4;
				s_pfpix[c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)p;
			}
}

static int gx2_init(const rbx_game *g)
{
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	s_game = !strcmp(init, "motofren") ? G_MOTOFREN : !strcmp(init, "rrreveng") ? G_RRREVENG : G_SPCLORDS;
	s_playfield_base = s_game == G_MOTOFREN ? 0x400 : 0x000;
	const int mo200 = !strncmp(g->machine, "atarigx2_0x200", 14);
	uint32_t ts, cs, rs, js, os, os2 = 0, es = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *tiles = rbx_region("tiles", &ts), *chars = rbx_region("chars", &cs), *rle = rbx_region("rle", &rs);
	uint8_t *jrom = rbx_region("jsa:cpu", &js), *oki = rbx_region("jsa:oki1", &os);
	uint8_t *oki2 = rbx_region_opt("jsa:oki2", &os2), *eep = rbx_region_opt("eeprom", &es);
	if (!s_rom || s_rom_size < 0x80000 || !tiles || ts < 0x30000 || !chars || cs < 0x20000 || !rle || rs < 0x20000 ||
	    !jrom || js < 0x10000 || !oki) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_npf = ts / 3 / 16;
	s_pfpix = (uint8_t *)malloc((size_t)s_npf * 64);
	s_anpix = (uint8_t *)malloc(NAN_ * 64);
	s_frame = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_nodefer = getenv("RBX_GX2_NODEFER") != NULL;
	// (RBX_GX2_JCAP: the journal's size in words; small to test the full journal's path)
	s_jcap = getenv("RBX_GX2_JCAP") ? (uint32_t)atoi(getenv("RBX_GX2_JCAP")) : 0x4000;
	if (s_jcap < 1)
		s_jcap = 1;
	s_dr = calloc(1, sizeof(*s_dr));
	if (s_dr)
		for (int i = 0; i < 2; i++) {
			s_dr->s[i].j = (uint32_t *)malloc(s_jcap * sizeof(uint32_t));
			s_dr->s[i].mo = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
		}
	if (!s_pfpix || !s_anpix || !s_frame || !s_dr || !s_dr->s[0].j || !s_dr->s[1].j || !s_dr->s[0].mo ||
	    !s_dr->s[1].mo) {
		rbx_fail("%s: out of memory", g->set);
		gx2_exit();
		return -1;
	}
	decode_pf(tiles, ts);
	for (uint32_t c = 0; c < NAN_; c++)   // gfx_8x8x4_packed_msb
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint8_t b = chars[c * 32 + (uint32_t)(y * 4 + x / 2)];
				s_anpix[c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)((x & 1) ? b & 0x0f : b >> 4);
			}
	for (uint32_t i = 0; i + 1 < rs; i += 2) {   // the RLE ROM (ROM_REGION16_BE) as host-order words
		const uint16_t w = (uint16_t)(rle[i] << 8 | rle[i + 1]);
		*(uint16_t *)(rle + i) = w;
	}
	static const arle_config mo_0x200 = {
		0, 0, 0x200,
		{ 0x7fff }, { 0, 0x01f0 }, { 0, 0, 0xffc0 }, { 0, 0, 0, 0xffc0 }, { 0, 0, 0, 0, 0xffff }, { 0x8000 },
		{ 0, 0, 0, 0, 0, 0, 0x00ff }, { 0, 0x0e00 }, { 0 }
	};
	static const arle_config mo_0x400 = {
		0, 0, 0x400,
		{ 0x7fff }, { 0, 0x03f0 }, { 0, 0, 0xffc0 }, { 0, 0, 0, 0xffc0 }, { 0, 0, 0, 0, 0xffff }, { 0x8000 },
		{ 0, 0, 0, 0, 0, 0, 0x00ff }, { 0, 0x0e00 }, { 0 }
	};
	if (arle_init(&s_rle, mo200 ? &mo_0x200 : &mo_0x400, (uint16_t *)rle, rs / 2, RLE_RAM, VIS_W, VIS_H)) {
		rbx_fail("%s: out of memory", g->set);
		gx2_exit();
		return -1;
	}
	s_rle.update_partial = update_partial;
	xga_init(&s_xga, mo200 ? XGA_136094_0072 : XGA_136095_0072);   // (atarigx2_0x200: 136094, 0x400: 136095)
	s_port_p1p2 = rbx_port_find("P1_P2");
	s_port_service = rbx_port_find("SERVICE");
	s_port_special = rbx_port_find("SPECIAL");
	s_port_jsa = rbx_port_find("JSA");
	for (int i = 0; i < 8; i++) {
		char name[8];
		snprintf(name, sizeof(name), "A2D%d", i);
		s_port_a2d[i] = rbx_port_find(name);
	}
	jsa_config jc;
	memset(&jc, 0, sizeof(jc));
	jc.type = 4;
	jc.out = JSA_OUT_STEREO;
	jc.gain = 179;   // add_route(0 / 1, "speaker", 0.7, 0 / 1)
	jc.rom = jrom;
	jc.oki = oki;
	jc.oki_size = os;
	jc.oki2 = oki2 ? oki2 : oki;
	jc.oki2_size = oki2 ? os2 : os;
	jc.port = s_port_jsa;
	jc.main_int = main_irq5;
	if (jsa_init(&jc) || rbx_video_setup(VIS_W, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		gx2_exit();
		return -1;
	}
	// the EEPROM: the region's data (or blank), then the saved file
	memset(s_eeprom, 0xff, sizeof(s_eeprom));
	if (eep && es >= sizeof(s_eeprom))
		memcpy(s_eeprom, eep, sizeof(s_eeprom));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t tmp[sizeof(s_eeprom)];
				if (fread(tmp, 1, sizeof(tmp), f) == sizeof(tmp))
					memcpy(s_eeprom, tmp, sizeof(tmp));
				fclose(f);
			}
		}
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_set_mame_timing(1);   // (MAME's 68EC020 times: m68k.h)
	map_main();
	gx2_reset();
	return 0;
}

static void gx2_exit(void)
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
	jsa_exit();
	arle_exit(&s_rle);
	free(s_pfpix);
	free(s_anpix);
	free(s_frame);
	if (s_dr) {
		for (int i = 0; i < 2; i++) {
			free(s_dr->s[i].j);
			free(s_dr->s[i].mo);
		}
		free(s_dr);
		s_dr = NULL;
	}
	s_pfpix = s_anpix = NULL;
	s_frame = NULL;
}

// ---- save state ----
static int gx2_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int32_t regs[16] = { s_eep_unlocked, (int32_t)s_mdebt, s_sndacc, s_adcacc, s_pf_tile_bank, s_pf_color_bank,
	                     s_pf_xscroll, s_pf_yscroll, s_rle.partial_scanline, s_rle.control_bits, s_rle.command,
	                     s_last_write, s_last_write_offset, s_first_frame, 0, 0 };
	const uint32_t vsz = VIS_W * VIS_H * sizeof(uint16_t);
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "ramc8", s_ramc8, sizeof(s_ramc8));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "vram", s_vram, sizeof(s_vram));
	rc |= rbx_state_io(ctx, "wram", s_wram, sizeof(s_wram));
	rc |= rbx_state_io(ctx, "prot", s_prot_ram, sizeof(s_prot_ram));
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= rbx_state_io(ctx, "xga", &s_xga, sizeof(s_xga));
	rc |= rbx_state_io(ctx, "adc", &s_adc, sizeof(s_adc));
	rc |= rbx_state_io(ctx, "rle0", s_rle.vram[0][0], vsz);
	rc |= rbx_state_io(ctx, "rle1", s_rle.vram[0][1], vsz);
	rc |= jsa_state(ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_eep_unlocked = regs[0];
		s_mdebt = regs[1];
		s_sndacc = regs[2];
		s_adcacc = regs[3];
		s_pf_tile_bank = regs[4];
		s_pf_color_bank = regs[5];
		s_pf_xscroll = regs[6];
		s_pf_yscroll = regs[7];
		s_rle.partial_scanline = regs[8];
		s_rle.control_bits = (uint8_t)regs[9];
		s_rle.command = (uint8_t)regs[10];
		s_last_write = (uint16_t)regs[11];
		s_last_write_offset = (uint16_t)regs[12];
		s_first_frame = regs[13];
		rbx_video_wait_idle();
		draw_sync();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gx2_save(void *ctx) { return gx2_state(ctx, 0); }
static int gx2_load(void *ctx) { return gx2_state(ctx, 1); }
static int gx2_supported(const char *machine)
{
	return !strncmp(machine, "atarigx2_0x200", 14) || !strncmp(machine, "atarigx2_0x400", 14);
}

const rbx_driver rbx_drv_atarigx2 = { "Atari GX2", gx2_init, gx2_exit, gx2_reset, gx2_frame, gx2_save, gx2_load,
                                      gx2_supported, gx2_render, NULL, .skip_ok = 1 };
