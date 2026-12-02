/*  Atari G1 hardware: Hydra, Pit Fighter. Ported from MAME src/mame/atari/atarig1.cpp, atarig1.h, atarig1_v.cpp and
    the blend_gfx of atarigen.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    68000 at 14.318 MHz; a 64x64 playfield of 8x8 5bpp tiles (8 banks), the RLE motion objects (atarirle.c), a 64x32
    alphanumerics layer whose last columns hold the playfield's scroll and bank for each scanline (read every 8);
    a slapstic (Pit Fighter 111-114 by revision, Hydra 116; none on the prototypes and the bootleg), an ADC0809 on
    Hydra's controls, a 2816 parallel EEPROM. Sound: the JSA II (atarijsa.c). IRQ 1 at the VBLANK, IRQ 2 from the
    sound response. The screen is drawn as it goes (MAME's partial updates at the scroll changes and the MO control).
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the watchdog. (MAME 0.289 runs Hydra without its ASIC65, as here.)
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/adc0808.h"
#include "../video/atarirle.h"
#include "../machine/atarijsa.h"
#include "../machine/slapstic.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_CYC 912               // set_raw(14.318181 MHz / 2, 456, 0, 336, 262, 0, 240): in 68000 clocks
#define LINES 262
#define VIS_W 336
#define VIS_H 240
#define FRAME_MHZ 59923
#define SLICES 4
#define NPF 0x4000                 // (the playfield's elements: RGN_FRAC(2,5) of 0xa0000 bytes, 16 bytes each)
#define NAN_ 0x1000                // (the alphanumerics: 0x20000 bytes, 32 bytes each)

static uint8_t *s_rom;
static uint32_t s_rom_size;
static uint8_t *s_pfpix, *s_anpix;  // decoded, a byte a pixel
static uint8_t s_an_rowset[NAN_];   // (an alphanumeric's rows with a pixel set, a bit each: empty rows skipped)
static arle_t s_rle;
static slapstic_t s_slap;
static int s_chip;                  // (the slapstic: 0 none)
static uint32_t s_slap_base;        // 0x38000 (Pit Fighter) or 0x78000 (Hydra)
static int s_pitfight, s_hydra_adc;
static adc0808_t s_adc;

// main memory (host-order words)
static uint16_t s_pal[0x500];        // fe8000-fe89ff
static uint16_t s_ram[0x8000];       // ff0000-ffffff (the RLE RAM at 0, the MO command at 0x1000, the playfield at
                                     // 0x2000, the alphanumerics at 0x3000)
#define RLE_RAM (s_ram)
#define PF_RAM (s_ram + 0x2000)
#define AN_RAM (s_ram + 0x3000)
static uint8_t s_eeprom[0x800];
static int s_eep_unlocked;
static char s_nv_path[512];
static int s_port[6];
static int s_line;
static int64_t s_mdebt;
static int s_sndacc, s_adcacc;
static uint32_t s_slices;
static int s_pf_bank, s_pf_xscroll, s_pf_yscroll, s_pfscroll_xoffset;
static int s_last_drawn;
static int s_first_frame;            // (the scanline timer's first expiry: time_until_pos(0) at the reset, a frame on)

// video
static uint16_t *s_frame;            // VIS_W x VIS_H being drawn
static struct { uint16_t frame[VIS_W * VIS_H]; uint32_t pal[0x500]; } *s_snap;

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
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = s_frame + y * VIS_W;
		// the playfield (64x64 tiles, by rows)
		const int ty = (y + s_pf_yscroll) & 511;
		const int row = ty >> 3, py = ty & 7;
		int x = 0, tx = s_pf_xscroll & 511;
		const uint16_t *prow = PF_RAM + row * 64;
		const uint32_t bank = (uint32_t)s_pf_bank << 12;
		while (x < VIS_W) {
			const uint16_t data = prow[tx >> 3];
			const uint32_t code = (bank | (data & 0xfff)) % NPF;
			const uint16_t color = (uint16_t)(0x300 + ((data >> 12) & 7) * 32);
			const uint8_t *src = s_pfpix + code * 64 + py * 8;
			if (!(tx & 7) && x + 8 <= VIS_W) {   // (a whole tile: the flip chosen once)
				uint16_t *dd = d + x;
				if (data & 0x8000)
					for (int k = 0; k < 8; k++)
						dd[k] = (uint16_t)(color + src[7 - k]);
				else
					for (int k = 0; k < 8; k++)
						dd[k] = (uint16_t)(color + src[k]);
				x += 8;
				tx = (tx + 8) & 511;
				continue;
			}
			const int flip = data >> 15;
			for (int px = tx & 7; px < 8 && x < VIS_W; px++, x++, tx++)
				d[x] = (uint16_t)(color + src[flip ? 7 - px : px]);
			tx &= 511;
		}
		// the motion objects (copybitmap_trans, pen 0)
		const uint16_t *m = mo + y * VIS_W;
		for (x = 0; x < VIS_W; x += 4) {   // (four pens at a time: most of the line has no object)
			uint64_t q;
			memcpy(&q, m + x, 8);
			if (!q)
				continue;
			for (int k = x; k < x + 4; k++)
				if (m[k])
					d[k] = m[k];
		}
		// the alphanumerics (64x32, by rows; pen 0 transparent unless opaque)
		const int arow = y >> 3, apy = y & 7;
		for (int col = 0; col < VIS_W / 8; col++) {
			const uint16_t data = AN_RAM[arow * 64 + col];
			const int opaque = data & 0x8000;
			if (!opaque && !(s_an_rowset[data & 0xfff] & (1u << apy)))
				continue;
			const uint16_t color = (uint16_t)(0x100 + ((data >> 12) & 0x0f) * 16);
			const uint8_t *src = s_anpix + (uint32_t)(data & 0xfff) * 64 + apy * 8;
			uint16_t *dd = d + col * 8;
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
	update_partial(scanline - 1 > 0 ? scanline - 1 : 0);
	for (int i = 0; i < 8; i++) {
		const int up = scanline + i - 1 > 0 ? scanline + i - 1 : 0;
		uint16_t word = AN_RAM[offset++];   // horizontal scroll
		if (word & 0x8000) {
			const int newscroll = ((word >> 6) + s_pfscroll_xoffset) & 0x1ff;
			if (newscroll != s_pf_xscroll) {
				update_partial(up);
				s_pf_xscroll = newscroll;
			}
		}
		word = AN_RAM[offset++];   // vertical scroll and tile bank
		if (word & 0x8000) {
			const int newscroll = ((word >> 6) - (scanline + i)) & 0x1ff;
			const int newbank = word & 7;
			if (newscroll != s_pf_yscroll) {
				update_partial(up);
				s_pf_yscroll = newscroll;
			}
			if (newbank != s_pf_bank) {
				update_partial(up);
				s_pf_bank = newbank;
			}
		}
	}
}

// ---- main bus ----
static void main_irq2(int state) { m68k_bus_set_line(2, state); }

static void slap_tap(uint32_t a)
{
	const uint32_t pc = m68k_get_reg(NULL, M68K_REG_PC) & 0xffffff;
	const uint32_t inst = s_slices * 4096u + (uint32_t)m68k_cycles_remaining();
	slapstic_tap(&s_slap, a & 0xffffff, pc, pc >= s_slap_base && pc < s_slap_base + 0x8000, inst);
}

static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a < 0x80000) {
		if (s_slap_base && a >= s_slap_base && a < s_slap_base + 0x8000) {   // the slapstic's bank (mirror 0x6000)
			const uint16_t v = *(const uint16_t *)(s_rom + s_slap_base + s_slap.current_bank * 0x2000 + (a & 0x1ffe));
			if (s_chip)
				slap_tap(a);
			return v;
		}
		return a < s_rom_size ? *(const uint16_t *)(s_rom + a) : 0;
	}
	if (a >= 0xfd8000 && a < 0xfe0000)
		return s_eeprom[((a - 0xfd8000) >> 1) & 0x7ff];
	switch (a & 0xfffffe) {
	case 0xfc0000: {   // IN0
		uint16_t v = (uint16_t)rbx_port_read(s_port[0]);
		v &= (uint16_t)~0x9000u;
		if (!jsa_main_to_sound_ready()) v |= 0x1000;   // (custom, active low)
		if (s_hydra_adc) {
			v &= (uint16_t)~0x2000u;
			if (s_adc.eoc) v |= 0x2000;                 // the ADC's EOC (active high)
		}
		if (s_line >= VIS_H) v |= 0x8000;               // VBLANK (active high)
		return v;
	}
	case 0xfc8000: case 0xfc8002: case 0xfc8004: case 0xfc8006:   // a2d_data_r
		if (s_hydra_adc)
			return (uint16_t)(adc0808_data_r(&s_adc) << 8);
		return (uint16_t)rbx_port_read(s_port[1]);
	case 0xfd0000: return (uint16_t)(jsa_main_response_r() << 8);
	default: return 0;
	}
}

static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a < 0x80000) {
		if (s_chip && a >= s_slap_base && a < s_slap_base + 0x8000)
			slap_tap(a);
		return;
	}
	if (a >= 0xff2000 && a < 0xff3000) {   // (the page of mo_command_w)
		uint16_t *p = &s_ram[(a - 0xff0000) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		if ((a & 0xfffffe) == 0xff2000)
			arle_command_write(&s_rle, ((v & mask) == 0 && s_pitfight) ? ARLE_COMMAND_CHECKSUM : ARLE_COMMAND_DRAW);
		return;
	}
	if (a >= 0xfd8000 && a < 0xfe0000) {
		if ((mask & 0x00ff) && s_eep_unlocked) {
			s_eeprom[((a - 0xfd8000) >> 1) & 0x7ff] = (uint8_t)v;
			s_eep_unlocked = 0;   // (lock_after_write)
		}
		return;
	}
	if (a >= 0xf88000 && a < 0xf90000) {
		s_eep_unlocked = 1;
		return;
	}
	switch (a & 0xfffffe) {
	case 0xf90000:
		if (mask & 0xff00) {
			jsa_main_command_w((uint8_t)(v >> 8));
			m68k_end_timeslice();
		}
		break;
	case 0xf98000: jsa_sound_reset_w(); m68k_end_timeslice(); break;
	case 0xfa0000:
		if (mask & 0x00ff)
			arle_control_write(&s_rle, (uint8_t)v, s_line);
		break;
	case 0xfb0000: m68k_bus_set_line(1, 0); break;   // video_int_ack_w
	case 0xfc8000: case 0xfc8002: case 0xfc8004: case 0xfc8006:   // a2d_select_w
		if (s_hydra_adc)
			adc0808_start(&s_adc, (int)((a >> 1) & 3));
		break;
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
	if (s_slap_base) {
		m68k_bus_map(0x000000, s_slap_base - 1, s_rom, s_slap_base, 1, 0);
		if (s_slap_base + 0x8000 < 0x80000)
			m68k_bus_map(s_slap_base + 0x8000, 0x7ffff, s_rom + s_slap_base + 0x8000, 0x80000 - (s_slap_base + 0x8000), 1, 0);
	} else
		m68k_bus_map(0x000000, 0x07ffff, s_rom, 0x80000, 1, 0);
	m68k_bus_map(0xfe8000, 0xfe89ff, s_pal, sizeof(s_pal), 1, 1);
	m68k_bus_map(0xff0000, 0xff1fff, s_ram, 0x2000, 1, 1);
	m68k_bus_map(0xff2000, 0xff2fff, s_ram + 0x1000, 0x1000, 1, 0);   // (writes: the MO command)
	m68k_bus_map(0xff3000, 0xffffff, s_ram + 0x1800, 0xd000, 1, 1);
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
	for (int i = 0; i < 0x500; i++)
		s_snap->pal[i] = irgb_1555(s_pal[i]);
	rbx_video_frame_done();
}

static void g1_render(void)
{
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->frame + y * VIS_W, VIS_W * 2);
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
}

static void g1_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	jsa_set_test((rbx_port_read(s_port[0]) >> 14) & 1);
	jsa_frame_begin();
	s_last_drawn = -1;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == VIS_H) {   // VIDEO_UPDATE_BEFORE_VBLANK, the RLE's VBLANK, then the VBLANK IRQ
			update_partial(VIS_H - 1);
			capture();
			arle_vblank(&s_rle);
			m68k_bus_set_line(1, 1);
		}
		if (!(line & 7) && !s_first_frame)   // (configure_scanline(.., 0, 8): from the second frame's line 0)
			scanline_update(line);
		for (int pos = 0; pos < LINE_CYC;) {
			int step = jsa_boosting() ? 72 : LINE_CYC / SLICES;
			if (pos + step > LINE_CYC)
				step = LINE_CYC - pos;
			s_mdebt += step;
			if (s_mdebt > 0) {
				s_slices++;
				s_mdebt -= m68k_execute((int)s_mdebt);
			}
			pos += step;
			s_sndacc += step;   // (the 6502 at an eighth of the 68000's clock)
			jsa_run(s_sndacc >> 3);
			s_sndacc &= 7;
			if (s_hydra_adc) {
				s_adcacc += step;   // (the ADC at 14.318181 MHz / 16)
				if (adc0808_advance(&s_adc, s_adcacc >> 4)) {
					const int p = s_port[2 + (s_adc.addr & 3)];
					s_adc.sar = (uint8_t)(p >= 0 && (s_adc.addr & 3) < 3 ? rbx_port_read(p) : 0xff);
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
static void g1_reset(void)
{
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_ram, 0, sizeof(s_ram));
	arle_reset(&s_rle);
	s_pf_bank = s_pf_xscroll = s_pf_yscroll = 0;
	s_eep_unlocked = 0;
	if (s_chip)
		slapstic_reset(&s_slap);
	else
		s_slap.current_bank = 0;
	adc0808_reset(&s_adc);
	m68k_bus_irq_reset();
	jsa_reset();
	s_mdebt = 0;
	s_sndacc = s_adcacc = 0;
	s_slices = 0;
	s_line = 0;
	s_last_drawn = -1;
	s_first_frame = 1;
	m68k_pulse_reset();
}

static void g1_exit(void);

// pflayout (planes 0-3: the nibbles of 16-bit rows, two halves RGN_FRAC(2,5) apart) blended with pftoplayout
// (plane 4 at RGN_FRAC(4,5)): blend_gfx(0, 2, 0x0f, 0x10)
static void decode_pf(const uint8_t *t, uint32_t size)
{
	const uint32_t frac2 = size / 5 * 2 * 8, top = size / 5 * 4 * 8;
	static const uint32_t xo[8] = { 0, 4, 0, 4, 8, 12, 8, 12 };
	for (uint32_t c = 0; c < NPF; c++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				static const int half[8] = { 1, 1, 0, 0, 1, 1, 0, 0 };   // (RGN_FRAC(2,5) + 0, + 4, 0, 4, ...)
				const uint32_t base = c * 128 + (uint32_t)y * 16 + xo[x] + (half[x] ? frac2 : 0);
				int p = 0;
				for (int pl = 0; pl < 4; pl++) {   // (planes 0, 1, 2, 3: the pixel's bits 3-0)
					const uint32_t o = base + (uint32_t)pl;
					p = p << 1 | ((t[o >> 3] >> (7 - (o & 7))) & 1);
				}
				const uint32_t ot = top + c * 64 + (uint32_t)y * 8 + (uint32_t)x;
				p |= ((t[ot >> 3] >> (7 - (ot & 7))) & 1) << 4;
				s_pfpix[c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)p;
			}
}

static int g1_init(const rbx_game *g)
{
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	if (colon)
		*colon = 0;
	s_chip = !strncmp(mach, "pfslap", 6) ? atoi(mach + 6) : !strcmp(mach, "hydra") ? 116 : 0;
	s_pitfight = !strncmp(mach, "pfslap", 6) || !strcmp(mach, "pitfightb");
	s_slap_base = s_pitfight ? 0x38000 : !strcmp(mach, "hydra") ? 0x78000 : 0;
	s_hydra_adc = !s_pitfight;
	s_pfscroll_xoffset = s_pitfight ? 2 : 0;
	uint32_t ts, cs, rs, js, os;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *tiles = rbx_region("tiles", &ts), *chars = rbx_region("chars", &cs), *rle = rbx_region("rle", &rs);
	uint8_t *jrom = rbx_region("jsa:cpu", &js), *oki = rbx_region("jsa:oki1", &os);
	if (!s_rom || s_rom_size < 0x80000 || !tiles || ts < 0xa0000 || !chars || cs < 0x20000 || !rle || rs < 0x20000 ||
	    !jrom || js < 0x10000 || !oki) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_pfpix = (uint8_t *)malloc(NPF * 64);
	s_anpix = (uint8_t *)malloc(NAN_ * 64);
	s_frame = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_pfpix || !s_anpix || !s_frame || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		g1_exit();
		return -1;
	}
	decode_pf(tiles, ts);
	memset(s_an_rowset, 0, sizeof(s_an_rowset));
	for (uint32_t c = 0; c < NAN_; c++)   // gfx_8x8x4_packed_msb
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint8_t b = chars[c * 32 + (uint32_t)(y * 4 + x / 2)];
				s_anpix[c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)((x & 1) ? b & 0x0f : b >> 4);
				if (s_anpix[c * 64 + (uint32_t)(y * 8 + x)])
					s_an_rowset[c] |= (uint8_t)(1u << y);
			}
	// the RLE ROM (ROM_REGION16_BE) as host-order words
	for (uint32_t i = 0; i + 1 < rs; i += 2) {
		const uint16_t w = (uint16_t)(rle[i] << 8 | rle[i + 1]);
		*(uint16_t *)(rle + i) = w;
	}
	static const arle_config mo_hydra = {
		0, 255, 0x200,
		{ 0x7fff }, { 0, 0x00f0 }, { 0, 0, 0xffc0 }, { 0, 0, 0, 0xffc0 }, { 0, 0, 0, 0, 0xffff }, { 0x8000 },
		{ 0, 0, 0, 0, 0, 0x00ff }, { 0 }, { 0 }
	};
	static const arle_config mo_pitfight = {
		40, 295, 0x200,
		{ 0x7fff }, { 0, 0x00f0 }, { 0, 0, 0xffc0 }, { 0, 0, 0, 0xffc0 }, { 0, 0, 0, 0, 0xffff }, { 0x8000 },
		{ 0, 0, 0, 0, 0, 0, 0x00ff }, { 0 }, { 0 }
	};
	if (arle_init(&s_rle, s_pitfight ? &mo_pitfight : &mo_hydra, (uint16_t *)rle, rs / 2, RLE_RAM, VIS_W, VIS_H) ||
	    (s_chip && slapstic_init(&s_slap, s_chip, s_slap_base, s_slap_base + 0x1fff, 0x6000, 16))) {
		rbx_fail("%s: out of memory", g->set);
		g1_exit();
		return -1;
	}
	s_rle.update_partial = update_partial;
	static const char *const names[6] = { "IN0", "IN1", "ADC0", "ADC1", "ADC2", "JSA" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(names[i]);
	jsa_config jc;
	memset(&jc, 0, sizeof(jc));
	jc.type = 2;
	jc.out = JSA_OUT_MONO;
	jc.gain = 154;   // add_route(ALL_OUTPUTS, "mono", 0.6)
	jc.rom = jrom;
	jc.oki = oki;
	jc.oki_size = os;
	jc.port = s_port[5];
	jc.main_int = main_irq2;
	if (jsa_init(&jc) || rbx_video_setup(VIS_W, VIS_H, 0x500)) {
		rbx_fail("%s: out of memory", g->set);
		g1_exit();
		return -1;
	}
	// the EEPROM: blank (0xff), then the saved file
	memset(s_eeprom, 0xff, sizeof(s_eeprom));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(s_eeprom, 1, sizeof(s_eeprom), f) != sizeof(s_eeprom))
					memset(s_eeprom, 0xff, sizeof(s_eeprom));
				fclose(f);
			}
		}
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	map_main();
	g1_reset();
	return 0;
}

static void g1_exit(void)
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
	free(s_snap);
	s_pfpix = s_anpix = NULL;
	s_frame = NULL;
	s_snap = NULL;
}

// ---- save state ----
static int g1_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int32_t regs[12] = { s_eep_unlocked, (int32_t)s_mdebt, s_sndacc, s_adcacc, s_pf_bank, s_pf_xscroll, s_pf_yscroll,
	                     s_rle.partial_scanline, s_rle.control_bits, s_rle.command, 0, 0 };
	uint8_t slap[3] = { s_slap.state, s_slap.current_bank, s_slap.loaded_bank };
	const uint32_t vsz = VIS_W * VIS_H * sizeof(uint16_t);
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= rbx_state_io(ctx, "slap", slap, sizeof(slap));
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
		s_pf_bank = regs[4];
		s_pf_xscroll = regs[5];
		s_pf_yscroll = regs[6];
		s_rle.partial_scanline = regs[7];
		s_rle.control_bits = (uint8_t)regs[8];
		s_rle.command = (uint8_t)regs[9];
		s_slap.state = slap[0];
		s_slap.current_bank = slap[1];
		s_slap.loaded_bank = slap[2];
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int g1_save(void *ctx) { return g1_state(ctx, 0); }
static int g1_load(void *ctx) { return g1_state(ctx, 1); }
static int g1_supported(const char *machine)
{
	static const char *const names[] = { "hydra", "hydrap", "pfslap111", "pfslap112", "pfslap113", "pfslap114", "pitfightb" };
	const char *colon = strchr(machine, ':');
	const size_t n = colon ? (size_t)(colon - machine) : strlen(machine);
	for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++)
		if (strlen(names[i]) == n && !strncmp(machine, names[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_atarig1 = { "Atari G1", g1_init, g1_exit, g1_reset, g1_frame, g1_save, g1_load,
                                     g1_supported, g1_render, NULL };
