/*  Atari G42 hardware: Road Riot 4WD, Danger Express, Guardians of the 'Hood. Ported from MAME
    src/mame/atari/atarig42.cpp, atarig42.h, atarig42_v.cpp and the blend_gfx of atarigen.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles).
    68000 at 14.318 MHz; a 128x64 playfield of 8x8 6bpp tiles (two 64x64 halves, 8 banks, colour banks and a priority
    from the alphanumerics' scroll words), the RLE motion objects (atarirle.c) with their priority against the
    playfield's, a 64x32 alphanumerics layer whose last columns hold the playfield's scroll for each scanline (read
    every 8); the ASIC65 (asic65.c: Road Riot's runs its TMS32015 program, the others' simulated), the SLOOP ROM
    banking (Road Riot's sequences, Guardians' access patterns), an ADC0809 on Road Riot's wheel and pedal, a 2816
    parallel EEPROM. Sound: the JSA III (atarijsa.c). IRQ 4 at the VBLANK, IRQ 5 from the sound response.
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: Road Riot's link (the ADSP-2105 comm board, the twin cabinet's dual port RAM), the watchdog, the coin
    counters.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/adc0808.h"
#include "../video/atarirle.h"
#include "../machine/atarijsa.h"
#include "../machine/asic65.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 14318181
#define LINE_CYC 912               // set_raw(14.318181 MHz / 2, 456, 0, 336, 262, 0, 240): in 68000 clocks
#define LINES 262
#define VIS_W 336
#define VIS_H 240
#define FRAME_MHZ 59923
#define SLICES 4
#define NAN_ 0x1000                // (the alphanumerics: 0x20000 bytes, 32 bytes each)

enum { G_ROADRIOT, G_DANGEREX, G_GUARDIAN };
static int s_game;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static uint16_t *s_romw;             // (the ROM as words: the SLOOP banks)
static uint8_t *s_pfpix, *s_anpix;   // decoded, a byte a pixel
static uint32_t s_npf;
static arle_t s_rle;
static asic65_t s_asic;
static adc0808_t s_adc;
static int s_playfield_base;

// main memory (host-order words)
static uint16_t s_pal[0x800];        // fc0000-fc0fff
static uint16_t s_ram[0x8000];       // ff0000-ffffff (the RLE RAM at 0, the playfield at 0x1000, the alphanumerics at
                                     // 0x3000, the MO command at 0x3800)
static uint16_t s_ram2[0x800];       // e80000-e80fff
#define RLE_RAM (s_ram)
#define PF_RAM (s_ram + 0x1000)
#define AN_RAM (s_ram + 0x3000)
static uint8_t s_eeprom[0x800];
static int s_eep_unlocked;
static char s_nv_path[512];
static int s_port[6];
static int s_line;
static int64_t s_mdebt;
static int s_sndacc, s_adcacc;
static int s_snd_held;
static int s_pf_tile_bank, s_pf_color_bank, s_pf_xscroll, s_pf_yscroll;
static int32_t s_sloop_bank, s_sloop_next_bank, s_sloop_offset, s_sloop_state;
static uint32_t s_last_accesses[8];
static int s_last_drawn;
static int s_first_frame;            // (the scanline timer's first expiry: time_until_pos(0) at the reset, a frame on)

// video
static uint16_t *s_frame;            // VIS_W x VIS_H being drawn
static struct { uint16_t frame[VIS_W * VIS_H]; uint32_t pal[0x800]; } *s_snap;

static inline uint8_t pal6bit(uint8_t x) { return (uint8_t)((x << 2) | (x >> 4)); }

static inline uint32_t irgb_1555(uint16_t raw)   // IRRRRRGGGGGBBBBB_decoder
{
	const uint8_t i = (raw >> 15) & 1;
	const uint32_t r = pal6bit((uint8_t)(((raw >> 9) & 0x3e) | i));
	const uint32_t g = pal6bit((uint8_t)(((raw >> 4) & 0x3e) | i));
	const uint32_t b = pal6bit((uint8_t)(((raw << 1) & 0x3e) | i));
	return r << 16 | g << 8 | b;
}

static void draw_lines(int y0, int y1)   // screen_update on [y0, y1]
{
	const uint16_t *mo = arle_vram(&s_rle, 0);
	const int pfpri = (s_pf_color_bank >> 2) & 7;
	const int colbase = (s_playfield_base >> 5) + ((s_pf_color_bank << 3) & 0x18);
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = s_frame + y * VIS_W;
		// the playfield (128x64: atarig42_playfield_scan, the left half from 0x1000)
		const int ty = (y + s_pf_yscroll) & 511;
		const int row = ty >> 3, py = ty & 7;
		int x = 0, tx = s_pf_xscroll & 1023;
		while (x < VIS_W) {
			const int col = tx >> 3;
			const uint16_t data = PF_RAM[(1 - (col >> 6)) * 0x1000 + row * 64 + (col & 63)];
			const uint32_t code = (uint32_t)((s_pf_tile_bank << 12) | (data & 0xfff)) % s_npf;
			const uint16_t color = (uint16_t)((colbase + ((data >> 12) & 7)) * 32);
			const uint8_t *src = s_pfpix + code * 64 + py * 8;
			const int flip = data >> 15;
			for (int px = tx & 7; px < 8 && x < VIS_W; px++, x++, tx++)
				d[x] = (uint16_t)(color + src[flip ? 7 - px : px]);
			tx &= 1023;
		}
		// the motion objects against the playfield's priority
		const uint16_t *m = mo + y * VIS_W;
		for (x = 0; x < VIS_W; x++)
			if (m[x] && (m[x] >> ARLE_PRIORITY_SHIFT) >= pfpri)
				d[x] = m[x] & 0x0fff;
		// the alphanumerics (64x32, by rows; pen 0 transparent unless opaque)
		const int arow = y >> 3, apy = y & 7;
		for (int c = 0; c < VIS_W / 8; c++) {
			const uint16_t data = AN_RAM[arow * 64 + c];
			const int opaque = data & 0x8000;
			const uint16_t color = (uint16_t)(((data >> 12) & 0x0f) * 16);
			const uint8_t *src = s_anpix + (uint32_t)(data & 0xfff) * 64 + apy * 8;
			uint16_t *dd = d + c * 8;
			for (int k = 0; k < 8; k++)
				if (src[k] || opaque)
					dd[k] = (uint16_t)(color + src[k]);
		}
	}
}

static void update_partial(int vpos)   // screen().update_partial(vpos)
{
	if (vpos > VIS_H - 1)
		vpos = VIS_H - 1;
	if (vpos <= s_last_drawn)
		return;
	draw_lines(s_last_drawn + 1, vpos);
	s_last_drawn = vpos;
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
		word = AN_RAM[offset++];   // vertical scroll and tile bank
		if (word & 0x8000) {
			const int newscroll = ((word >> 6) - line) & 0x1ff, newbank = word & 7;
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

// ---- the SLOOP ----
static void roadriot_sloop_tweak(uint32_t offset)
{
	switch (offset) {
	case 0x68000/2: s_sloop_state = 1; break;   // standard 68000 -> 68eee -> (bank) addressing
	case 0x68eee/2: if (s_sloop_state == 1) s_sloop_state = 2; break;
	case 0x00124/2: if (s_sloop_state == 2) { s_sloop_next_bank = 0; s_sloop_state = 3; } break;
	case 0x00678/2: if (s_sloop_state == 2) { s_sloop_next_bank = 1; s_sloop_state = 3; } break;
	case 0x00abc/2: if (s_sloop_state == 2) { s_sloop_next_bank = 2; s_sloop_state = 3; } break;
	case 0x01024/2: if (s_sloop_state == 2) { s_sloop_next_bank = 3; s_sloop_state = 3; } break;
	case 0x69158/2: case 0x6a690/2: case 0x6e708/2: case 0x71166/2:   // lock in the change
		if (s_sloop_state == 3)
			s_sloop_bank = s_sloop_next_bank;
		s_sloop_state = 0;
		break;
	case 0x5edb4/2:   // bank offsets
		if (s_sloop_state == 0) {
			s_sloop_state = 10;
			s_sloop_offset = 0;
		}
		s_sloop_offset += 2;
		break;
	case 0x5db0a/2:
		if (s_sloop_state == 0) {
			s_sloop_state = 10;
			s_sloop_offset = 0;
		}
		s_sloop_offset += 1;
		break;
	case 0x5f042/2:   // apply the offset
		if (s_sloop_state == 10) {
			s_sloop_bank = (s_sloop_bank + s_sloop_offset) & 3;
			s_sloop_offset = 0;
			s_sloop_state = 0;
		}
		break;
	default: break;
	}
}

static void guardians_sloop_tweak(uint32_t offset)
{
	if (offset < 0x7f7c0/2)
		return;
	uint32_t *l = s_last_accesses;
	memmove(l, l + 1, 7 * sizeof(l[0]));
	l[7] = offset;
	for (int b = 0; b < 4; b++) {
		const uint32_t s = (0x7f7c0 + b * 0x10) / 2;
		if (l[0] == s && l[1] == s + 7 && l[2] == s + 1 && l[3] == s + 6 && l[4] == s + 2 && l[5] == s + 5 &&
		    l[6] == s + 3 && l[7] == s + 4)
			s_sloop_bank = b;
	}
}

static void sloop_tweak(uint32_t offset)
{
	if (s_game == G_ROADRIOT)
		roadriot_sloop_tweak(offset);
	else if (s_game == G_GUARDIAN)
		guardians_sloop_tweak(offset);
}

// ---- main bus ----
static void main_irq5(int state) { m68k_bus_set_line(5, state); }

static uint16_t sloop_r(uint32_t a)   // (the ROM's words through the SLOOP handler: offset in words)
{
	const uint32_t offset = (a >> 1) & 0x3ffff;
	sloop_tweak(offset);
	if (offset < 0x78000/2)
		return s_romw[offset];
	return s_romw[0x78000/2 + s_sloop_bank * 0x1000 + (offset & 0xfff)];
}

static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a < 0x80000)
		return s_game != G_DANGEREX ? sloop_r(a) : s_romw[a >> 1];
	if (a < 0x80004)
		return s_romw[a >> 1];
	if (a >= 0xfa0000 && a < 0xfa1000)
		return s_eeprom[((a - 0xfa0000) >> 1) & 0x7ff];
	switch (a) {
	case 0xe00000: return (uint16_t)rbx_port_read(s_port[0]);
	case 0xe00002: return (uint16_t)rbx_port_read(s_port[1]);
	case 0xe00010: {
		uint16_t v = (uint16_t)(rbx_port_read(s_port[2]) & ~0xb8u);
		if (s_game == G_ROADRIOT && s_adc.eoc) v |= 0x08;   // the ADC's EOC (active high)
		if (!jsa_sound_to_main_ready()) v |= 0x10;        // (custom, active low)
		if (!jsa_main_to_sound_ready()) v |= 0x20;
		if (s_line < VIS_H) v |= 0x80;                     // VBLANK (custom, active low)
		return v;
	}
	case 0xe00012: {   // the JSA III's port: the coins, the self test (low), the comm bits
		uint16_t v = (uint16_t)(rbx_port_read(s_port[5]) & 0x0f);
		if (jsa_sound_to_main_ready()) v |= 0x20;
		if (!jsa_main_to_sound_ready()) v |= 0x40;
		return v;
	}
	case 0xe00020: case 0xe00022: case 0xe00024: case 0xe00026:   // a2d_data_r (umask 0xff00)
	case 0xe00028: case 0xe0002a: case 0xe0002c: case 0xe0002e: {
		if (s_game != G_ROADRIOT)
			return 0xff00;
		const uint8_t r = adc0808_data_r(&s_adc);
		adc0808_start(&s_adc, (int)((a >> 1) & 7));
		return (uint16_t)(r << 8);
	}
	case 0xe00030: return jsa_main_response_r();
	case 0xf40000: return asic65_io_r(&s_asic);
	case 0xf60000: return asic65_read(&s_asic);
	default: return 0;
	}
}

static uint8_t main_read8(uint32_t a)
{
	a &= 0xffffff;
	if (a == 0xe00031)
		return jsa_main_response_r();
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void io_latch_w(uint16_t data, uint16_t mask)
{
	if (mask & 0xff00) {
		asic65_reset_line(&s_asic, !((data >> 14) & 1));   // bit 14: the ASIC65's reset line
		arle_control_write(&s_rle, (uint8_t)((data >> 11) & 7), s_line);   // bits 13-11: the MO control
	}
	if (mask & 0x00ff) {   // bit 4 resets the sound CPU
		if (!(data & 0x10)) {
			jsa_reset();
			s_snd_held = 1;
		} else
			s_snd_held = 0;
	}
}

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a < 0x80000) {
		if (s_game != G_DANGEREX)
			sloop_tweak((a >> 1) & 0x3ffff);
		return;
	}
	if (a >= 0xff7000 && a < 0xff8000) {   // (the page of mo_command_w)
		uint16_t *p = &s_ram[(a - 0xff0000) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		if ((a & 0xfffffe) == 0xff7000)
			arle_command_write(&s_rle, (v & mask) == 0 ? ARLE_COMMAND_CHECKSUM : ARLE_COMMAND_DRAW);
		return;
	}
	if (a >= 0xfa0000 && a < 0xfa1000) {
		if ((mask & 0x00ff) && s_eep_unlocked) {
			s_eeprom[((a - 0xfa0000) >> 1) & 0x7ff] = (uint8_t)v;
			s_eep_unlocked = 0;   // (lock_after_write)
		}
		return;
	}
	switch (a & 0xfffffe) {
	case 0xe00020: case 0xe00022: case 0xe00024: case 0xe00026:   // a2d_select_w (umask 0xff00)
	case 0xe00028: case 0xe0002a: case 0xe0002c: case 0xe0002e:
		if (s_game == G_ROADRIOT && (mask & 0xff00))
			adc0808_start(&s_adc, (int)((a >> 1) & 7));
		break;
	case 0xe00040:
		if (mask & 0x00ff) {
			jsa_main_command_w((uint8_t)v);
			m68k_end_timeslice();
		}
		break;
	case 0xe00050: io_latch_w(v, mask); break;
	case 0xe00060: s_eep_unlocked = 1; break;
	case 0xe03000: m68k_bus_set_line(4, 0); break;   // video_int_ack_w
	case 0xf80000: asic65_data_w(&s_asic, 0, v); m68k_end_timeslice(); break;
	case 0xf80002: asic65_data_w(&s_asic, 1, v); m68k_end_timeslice(); break;
	default: break;   // the watchdog
	}
}

static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	main_write16m(a & ~1u, (uint16_t)(v << 8 | v), a & 1 ? 0x00ff : 0xff00);
}

static void map_main(void)
{
	m68k_bus_reset_map();
	if (s_game == G_DANGEREX)
		m68k_bus_map(0x000000, 0x07ffff, s_rom, 0x80000, 1, 0);
	else if (s_game == G_GUARDIAN)   // (the SLOOP's handler on the banks and the pattern's page)
		m68k_bus_map(0x000000, 0x077fff, s_rom, 0x78000, 1, 0);
	// (Road Riot: the whole ROM through the handler, the sequences touch it anywhere)
	m68k_bus_map(0xe80000, 0xe80fff, s_ram2, sizeof(s_ram2), 1, 1);
	m68k_bus_map(0xfc0000, 0xfc0fff, s_pal, sizeof(s_pal), 1, 1);
	m68k_bus_map(0xff0000, 0xff6fff, s_ram, 0x7000, 1, 1);
	m68k_bus_map(0xff7000, 0xff7fff, s_ram + 0x3800, 0x1000, 1, 0);   // (writes: the MO command)
	m68k_bus_map(0xff8000, 0xffffff, s_ram + 0x4000, 0x8000, 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
}

// ---- frame ----
static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->frame, s_frame, sizeof(s_snap->frame));
	for (int i = 0; i < 0x800; i++)
		s_snap->pal[i] = irgb_1555(s_pal[i]);
	rbx_video_frame_done();
}

static void g42_render(void)
{
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->frame + y * VIS_W, VIS_W * 2);
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
}

static void g42_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	jsa_set_test((rbx_port_read(s_port[2]) >> 6) & 1);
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
			asic65_run(&s_asic, step, CPU_HZ);
			pos += step;
			s_sndacc += step;   // (the 6502 at an eighth of the 68000's clock)
			if (!s_snd_held)
				jsa_run(s_sndacc >> 3);
			s_sndacc &= 7;
			if (s_game == G_ROADRIOT) {
				s_adcacc += step;   // (the ADC at 14.318181 MHz / 16)
				if (adc0808_advance(&s_adc, s_adcacc >> 4)) {
					const int ch = s_adc.addr & 7;
					s_adc.sar = (uint8_t)(ch < 2 && s_port[3 + ch] >= 0 ? rbx_port_read(s_port[3 + ch]) : 0xff);
				}
				s_adcacc &= 15;
			}
		}
		jsa_line();
	}
	jsa_frame_end();
	s_first_frame = 0;
}

// ---- init / reset ----
static void g42_reset(void)
{
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_ram2, 0, sizeof(s_ram2));
	arle_reset(&s_rle);
	asic65_reset(&s_asic);
	s_pf_tile_bank = s_pf_color_bank = s_pf_xscroll = s_pf_yscroll = 0;
	s_sloop_bank = s_sloop_next_bank = s_sloop_offset = s_sloop_state = 0;
	memset(s_last_accesses, 0, sizeof(s_last_accesses));
	s_eep_unlocked = 0;
	adc0808_reset(&s_adc);
	m68k_bus_irq_reset();
	jsa_reset();
	s_snd_held = 0;
	s_mdebt = 0;
	s_sndacc = s_adcacc = 0;
	s_line = 0;
	s_last_drawn = -1;
	s_first_frame = 1;
	m68k_pulse_reset();
}

static void g42_exit(void);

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

static int g42_init(const rbx_game *g)
{
	s_game = !strcmp(g->set, "dangerex") ? G_DANGEREX : !strncmp(g->machine, "atarig42_0x200", 14) ? G_ROADRIOT : G_GUARDIAN;
	s_playfield_base = s_game == G_ROADRIOT ? 0x400 : 0x000;
	uint32_t ts, cs, rs, js, os, as = 0, es = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *tiles = rbx_region("tiles", &ts), *chars = rbx_region("chars", &cs), *rle = rbx_region("rle", &rs);
	uint8_t *jrom = rbx_region("jsa:cpu", &js), *oki = rbx_region("jsa:oki1", &os);
	uint8_t *arom = rbx_region_opt("asic65:asic65cpu", &as), *eep = rbx_region_opt("eeprom", &es);
	if (!s_rom || s_rom_size < 0x80004 || !tiles || ts < 0x30000 || !chars || cs < 0x20000 || !rle || rs < 0x20000 ||
	    !jrom || js < 0x10000 || !oki) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_game == G_GUARDIAN) {   // they jsr to $80000 as some kind of protection: put an RTS there
		s_rom[0x80000] = 0x4e;
		s_rom[0x80001] = 0x75;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_romw = (uint16_t *)s_rom;
	s_npf = ts / 3 / 16;
	s_pfpix = (uint8_t *)malloc((size_t)s_npf * 64);
	s_anpix = (uint8_t *)malloc(NAN_ * 64);
	s_frame = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_pfpix || !s_anpix || !s_frame || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		g42_exit();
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
	if (arle_init(&s_rle, s_game == G_ROADRIOT ? &mo_0x200 : &mo_0x400, (uint16_t *)rle, rs / 2, RLE_RAM, VIS_W, VIS_H) ||
	    asic65_init(&s_asic, s_game == G_ROADRIOT ? ASIC65_ROMBASED : ASIC65_GUARDIANS, arom, as)) {
		rbx_fail("%s: out of memory", g->set);
		g42_exit();
		return -1;
	}
	s_rle.update_partial = update_partial;
	static const char *const names[6] = { "IN0", "IN1", "IN2", "A2D0", "A2D1", "JSA" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(names[i]);
	jsa_config jc;
	memset(&jc, 0, sizeof(jc));
	jc.type = 3;
	jc.out = JSA_OUT_MONO;
	jc.gain = 205;   // add_route(ALL_OUTPUTS, "mono", 0.8)
	jc.rom = jrom;
	jc.oki = oki;
	jc.oki_size = os;
	jc.port = s_port[5];
	jc.main_int = main_irq5;
	if (jsa_init(&jc) || rbx_video_setup(VIS_W, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		g42_exit();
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
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	map_main();
	g42_reset();
	return 0;
}

static void g42_exit(void)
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
	asic65_exit(&s_asic);
	free(s_pfpix);
	free(s_anpix);
	free(s_frame);
	free(s_snap);
	s_pfpix = s_anpix = NULL;
	s_frame = NULL;
	s_snap = NULL;
}

// ---- save state ----
static int g42_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int32_t regs[18] = { s_eep_unlocked, (int32_t)s_mdebt, s_sndacc, s_adcacc, s_pf_tile_bank, s_pf_color_bank,
	                     s_pf_xscroll, s_pf_yscroll, s_rle.partial_scanline, s_rle.control_bits, s_rle.command,
	                     s_sloop_bank, s_sloop_next_bank, s_sloop_offset, s_sloop_state, s_snd_held, 0, 0 };
	const uint32_t vsz = VIS_W * VIS_H * sizeof(uint16_t);
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "ram2", s_ram2, sizeof(s_ram2));
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= rbx_state_io(ctx, "last", s_last_accesses, sizeof(s_last_accesses));
	rc |= rbx_state_io(ctx, "adc", &s_adc, sizeof(s_adc));
	rc |= rbx_state_io(ctx, "rle0", s_rle.vram[0][0], vsz);
	rc |= rbx_state_io(ctx, "rle1", s_rle.vram[0][1], vsz);
	rc |= asic65_state(&s_asic, ctx, load);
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
		s_sloop_bank = regs[11];
		s_sloop_next_bank = regs[12];
		s_sloop_offset = regs[13];
		s_sloop_state = regs[14];
		s_snd_held = regs[15];
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int g42_save(void *ctx) { return g42_state(ctx, 0); }
static int g42_load(void *ctx) { return g42_state(ctx, 1); }
static int g42_supported(const char *machine)
{
	return !strncmp(machine, "atarig42_0x200", 14) || !strncmp(machine, "atarig42_0x400", 14);
}

const rbx_driver rbx_drv_atarig42 = { "Atari G42", g42_init, g42_exit, g42_reset, g42_frame, g42_save, g42_load,
                                      g42_supported, g42_render, NULL };
