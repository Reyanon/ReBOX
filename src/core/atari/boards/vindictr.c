/*  Atari Vindicators hardware. Ported from MAME src/mame/atari/vindictr.cpp and the apply_stain of atarimo.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles).
    68010 at 7.16 MHz; a 64x64 playfield of 8x8 tiles (by columns, 8 banks), the Atari motion objects (atarimo.c), a
    64x31 alphanumerics layer whose last columns hold the commands read every 8 scanlines (playfield bank, X / Y
    scroll, MO X scroll, the scanline IRQ); the palette RAM at 8 intensities (2048 x 8 pens); a 2804 parallel EEPROM.
    Sound: the JSA I with its POKEY, without the TMS5220 (atarijsa.c). IRQ 4 from the scanline commands, IRQ 6 from
    the sound response. The screen is drawn as it goes (MAME's partial updates at the commands' changes).
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the watchdog.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../video/gfxlayout.h"
#include "../video/atarimo.h"
#include "../machine/atarijsa.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_CYC 456               // set_raw(14.318181 MHz / 2, 456, 0, 336, 262, 0, 240)
#define LINES 262
#define VIS_W 336
#define VIS_H 240
#define FRAME_MHZ 59923
#define SLICES 4
#define NPENS (2048 * 8)

static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_gfx_pf, s_gfx_an;
static amo_t s_mo;

// main memory (host-order words)
static uint16_t s_pal[0x800];        // 3e0000-3e0fff
static uint16_t s_pf[0x1000];        // 3f0000-3f1fff
static uint16_t s_mob[0x1000];       // 3f2000-3f3fff
static uint16_t s_alpha[0x800];      // 3f4000-3f4fff (the SLIP RAM at 0xf80)
static uint16_t s_ram[0x1800];       // 3f5000-3f7fff
static uint8_t s_eeprom[0x200];
static int s_eep_unlocked;
static char s_nv_path[512];
static int s_port[4];
static int s_line;
static int64_t s_mdebt;
static int s_sndacc;
static int s_pf_bank, s_pf_xscroll, s_pf_scrollx, s_pf_scrolly;
static int s_last_drawn;
static int s_first_frame;        // (the scanline timer's first expiry: time_until_pos(0) at the reset, a frame on)

// video
static uint16_t *s_frame;            // VIS_W x VIS_H being drawn
static uint16_t *s_mobm;             // the MO bitmap
static uint32_t *s_rgb;              // the 16384 pens (paletteram_w)
static uint16_t s_pal_done[0x800];   // (the palette words s_rgb holds)
static struct { uint16_t frame[VIS_W * VIS_H]; uint32_t pal[NPENS]; } *s_snap;

static void draw_lines(int y0, int y1)   // screen_update on [y0, y1]
{
	for (int y = y0; y <= y1; y++) {   // the playfield (64x64 tiles, by columns)
		uint16_t *d = s_frame + y * VIS_W;
		const int ty = (y + s_pf_scrolly) & 511;
		const int row = ty >> 3, py = ty & 7;
		int x = 0, tx = s_pf_scrollx & 511;
		while (x < VIS_W) {
			const uint16_t data = s_pf[(tx >> 3) * 64 + row];
			const uint32_t code = rbx_wrap((uint32_t)(s_pf_bank * 0x1000 + (data & 0xfff)), s_gfx_pf.count);
			const uint16_t color = (uint16_t)(256 + (0x10 + 2 * ((data >> 12) & 7)) * 16);
			const uint8_t *src = s_gfx_pf.pix + code * 64 + py * 8;
			const int flip = data >> 15;
			for (int px = tx & 7; px < 8 && x < VIS_W; px++, x++, tx++)
				d[x] = (uint16_t)(color + src[flip ? 7 - px : px]);
			tx &= 511;
		}
	}
	amo_draw(&s_mo, s_mob, &s_alpha[0xf80 / 2], s_mobm, VIS_W, 0, VIS_W - 1, y0, y1);
	for (int y = y0; y <= y1; y++) {   // the MO merged
		const uint16_t *mo = s_mobm + y * VIS_W;
		uint16_t *pf = s_frame + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			if (mo[x] == 0xffff)
				continue;
			if ((mo[x] >> AMO_PRIORITY_SHIFT) & 4)   // (special rendering, below)
				continue;
			if ((mo[x] & 0x0f) == 1) {   // MO pen 1 doesn't draw but sets the SHADE flag
				if (mo[x] & 0xf0)
					pf[x] |= 0x100;
			} else
				pf[x] = mo[x] & 0x0fff;
		}
	}
	for (int y = y0; y <= y1; y++) {   // the alphanumerics (64x31, by rows; pen 0 transparent unless opaque)
		uint16_t *d = s_frame + y * VIS_W;
		const int row = y >> 3, py = y & 7;
		if (row >= 31)
			continue;
		for (int col = 0; col < VIS_W / 8; col++) {
			const uint16_t data = s_alpha[row * 64 + col];
			const uint32_t code = rbx_wrap(data & 0x3ff, s_gfx_an.count);
			const int opaque = data & 0x8000;
			if (!opaque && !s_gfx_an.used[code])
				continue;
			const uint16_t color = (uint16_t)((((data >> 10) & 0x0f) | ((data >> 9) & 0x20)) * 4);
			const uint8_t *src = s_gfx_an.pix + code * 64 + py * 8;
			uint16_t *dd = d + col * 8;
			for (int k = 0; k < 8; k++)
				if (src[k] || opaque)
					dd[k] = (uint16_t)(color + src[k]);
		}
	}
	for (int y = y0; y <= y1; y++) {   // the upper bit of the MO priority: apply_stain, the intensity
		const uint16_t *mo = s_mobm + y * VIS_W;
		uint16_t *pf = s_frame + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			if (mo[x] == 0xffff || !((mo[x] >> AMO_PRIORITY_SHIFT) & 4))
				continue;
			if (mo[x] & 2) {
				const uint16_t START_MARKER = (4 << AMO_PRIORITY_SHIFT) | 2, END_MARKER = (4 << AMO_PRIORITY_SHIFT) | 4;
				int offnext = 0;
				for (int sx = x; sx < VIS_W; sx++) {
					pf[sx] |= 0x400;
					if (offnext && (mo[sx] == 0xffff || (mo[sx] & START_MARKER) != START_MARKER))
						break;
					offnext = mo[sx] != 0xffff && (mo[sx] & END_MARKER) == END_MARKER;
				}
			}
			if (mo[x] & 8)
				pf[x] |= (uint16_t)((~mo[x] & 0xe0) << 6);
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

static void scanline_update(int scanline)   // the alphanumerics' commands, every 8 scanlines
{
	int offset = ((scanline - 8) / 8) * 64 + 42;
	if (offset < 0)
		offset += 0x7c0;
	else if (offset >= 0x7c0)
		return;
	for (int x = 42; x < 64; x++) {
		const uint16_t data = s_alpha[offset++];
		switch ((data >> 9) & 7) {
		case 2:   // /PFB
			if (s_pf_bank != (data & 7)) {
				update_partial(scanline - 1);
				s_pf_bank = data & 7;
			}
			break;
		case 3:   // /PFHSLD
			if (s_pf_xscroll != (data & 0x1ff)) {
				update_partial(scanline - 1);
				s_pf_scrollx = data & 0x1ff;
				s_pf_xscroll = data & 0x1ff;
			}
			break;
		case 4:   // /MOHS
			if (s_mo.xscroll != (data & 0x1ff)) {
				update_partial(scanline - 1);
				amo_set_xscroll(&s_mo, data & 0x1ff);
			}
			break;
		case 6:   // /VIRQ
			m68k_bus_set_line(4, 1);
			break;
		case 7: {   // /PFVS: a new vscroll latches the offset into a counter
			int o = scanline;
			if (o > VIS_H - 1)
				o -= VIS_H;
			// (MAME compares with m_playfield_yscroll, never written: 0)
			if (((data - o) & 0x1ff) != 0) {
				update_partial(scanline - 1);
				s_pf_scrolly = (data - o) & 0x1ff;
				amo_set_yscroll(&s_mo, (data - o) & 0x1ff);
			}
			break;
		}
		default: break;
		}
	}
}

// ---- main bus ----
static void main_irq6(int state) { m68k_bus_set_line(6, state); }

static uint16_t main_read16(uint32_t a)
{
	a &= 0x3fffff;
	if (a < 0x60000)
		return *(const uint16_t *)(s_rom + a);
	if (a >= 0x0e0000 && a < 0x0e0400)
		return (uint16_t)(0xff00 | s_eeprom[(a & 0x3ff) >> 1]);
	if ((a & 0xffffc0) == 0x260000) {
		switch (a & 0x30) {
		case 0x00: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x10: {   // port1_r
			uint16_t v = (uint16_t)(rbx_port_read(s_port[1]) & ~0x0du);
			if (s_line < VIS_H) v |= 0x01;               // VBLANK (custom, active low)
			if (!jsa_sound_to_main_ready()) v |= 0x04;   // (custom, active low)
			if (!jsa_main_to_sound_ready()) v |= 0x08;
			return (uint16_t)(v ^ 0x0010);
		}
		case 0x20: return (uint16_t)rbx_port_read(s_port[2]);
		default: return (uint16_t)(0xff00 | jsa_main_response_r());
		}
	}
	return 0xffff;
}

static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0x3fffff;
	if (a >= 0x0e0000 && a < 0x0e0400) {
		if ((mask & 0x00ff) && s_eep_unlocked) {
			s_eeprom[(a & 0x3ff) >> 1] = (uint8_t)v;
			s_eep_unlocked = 0;   // (lock_after_write)
		}
		return;
	}
	if ((a & 0xff0000) == 0x1f0000) {
		s_eep_unlocked = 1;
		return;
	}
	switch (a & 0xfffffe) {
	case 0x360000: m68k_bus_set_line(4, 0); break;   // scanline_int_ack_w
	case 0x360020: jsa_sound_reset_w(); m68k_end_timeslice(); break;
	case 0x360030:
		if (mask & 0x00ff) {
			jsa_main_command_w((uint8_t)v);
			m68k_end_timeslice();
		}
		break;
	default: break;   // the watchdog, 0x360010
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
	for (uint32_t g = 0; g < 0x1000000; g += 0x400000) {   // (global_mask 0x3fffff)
		m68k_bus_map(g + 0x000000, g + 0x05ffff, s_rom, 0x60000, 1, 0);
		m68k_bus_map(g + 0x3e0000, g + 0x3e0fff, s_pal, sizeof(s_pal), 1, 1);
		for (uint32_t m = g; m <= g + 0x8000; m += 0x8000) {   // (mirror 0x8000)
			m68k_bus_map(0x3f0000 + m, 0x3f1fff + m, s_pf, sizeof(s_pf), 1, 1);
			m68k_bus_map(0x3f2000 + m, 0x3f3fff + m, s_mob, sizeof(s_mob), 1, 1);
			m68k_bus_map(0x3f4000 + m, 0x3f4fff + m, s_alpha, sizeof(s_alpha), 1, 1);
			m68k_bus_map(0x3f5000 + m, 0x3f7fff + m, s_ram, sizeof(s_ram), 1, 1);
		}
	}
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
}

// ---- frame ----
static void update_palette(void)   // paletteram_w: each entry at the 8 intensities
{
	static const int ztable[16] = { 0x0, 0x3, 0x4, 0x5, 0x6, 0x7, 0x8, 0x9, 0xa, 0xb, 0xc, 0xd, 0xe, 0xf, 0x10, 0x11 };
	for (int o = 0; o < 0x800; o++) {
		const uint16_t data = s_pal[o];
		if (data == s_pal_done[o])
			continue;
		s_pal_done[o] = data;
		for (int c = 0; c < 8; c++) {
			const int i = ztable[((data >> 12) + c * 2) & 15];
			const uint32_t r = (uint32_t)(((data >> 8) & 15) * i), g = (uint32_t)(((data >> 4) & 15) * i);
			const uint32_t b = (uint32_t)((data & 15) * i);
			s_rgb[o + c * 2048] = r << 16 | g << 8 | b;
		}
	}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->frame, s_frame, sizeof(s_snap->frame));
	update_palette();
	memcpy(s_snap->pal, s_rgb, sizeof(s_snap->pal));
	rbx_video_frame_done();
}

static void vd_render(void)
{
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->frame + y * VIS_W, VIS_W * 2);
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
}

static void vd_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	jsa_set_test((rbx_port_read(s_port[1]) >> 12) & 1);
	jsa_frame_begin();
	s_last_drawn = -1;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == VIS_H) {   // VIDEO_UPDATE_BEFORE_VBLANK
			update_partial(VIS_H - 1);
			capture();
		}
		if (!(line & 7) && !s_first_frame)   // (configure_scanline(.., 0, 8): from the second frame's line 0)
			scanline_update(line);
		for (int pos = 0; pos < LINE_CYC;) {
			int step = jsa_boosting() ? 36 : LINE_CYC / SLICES;
			if (pos + step > LINE_CYC)
				step = LINE_CYC - pos;
			s_mdebt += step;
			if (s_mdebt > 0)
				s_mdebt -= m68k_execute((int)s_mdebt);
			pos += step;
			s_sndacc += step;   // (the 6502 at a quarter of the 68010's clock)
			jsa_run(s_sndacc >> 2);
			s_sndacc &= 3;
		}
		jsa_line();
	}
	jsa_frame_end();
	s_first_frame = 0;
}

// ---- init / reset ----
static void vd_reset(void)
{
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_pf, 0, sizeof(s_pf));
	memset(s_mob, 0, sizeof(s_mob));
	memset(s_alpha, 0, sizeof(s_alpha));
	memset(s_ram, 0, sizeof(s_ram));
	s_mo.bank = 0;
	amo_set_xscroll(&s_mo, 0);
	amo_set_yscroll(&s_mo, 0);
	s_pf_bank = s_pf_xscroll = s_pf_scrollx = s_pf_scrolly = 0;
	s_eep_unlocked = 0;
	m68k_bus_irq_reset();
	jsa_reset();
	s_mdebt = 0;
	s_sndacc = 0;
	s_line = 0;
	s_last_drawn = -1;
	s_first_frame = 1;
	m68k_pulse_reset();
}

static void vd_exit(void);

static int vd_init(const rbx_game *g)
{
	uint32_t ps, cs, js;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *pf = rbx_region("sprites_pf", &ps), *chars = rbx_region("chars", &cs), *jrom = rbx_region("jsa:cpu", &js);
	if (!s_rom || s_rom_size < 0x60000 || !pf || !chars || !jrom || js < 0x10000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{   // pfmolayout (RGN_FRAC(1,4) planes, the lowest first), anlayout
		static const uint32_t px[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, py[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t ap[2] = { 0, 4 }, ax[8] = { 0, 1, 2, 3, 8, 9, 10, 11 };
		static const uint32_t ay[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
		const uint32_t q = ps / 4 * 8;
		const uint32_t pp[4] = { 0, q, 2 * q, 3 * q };
		const rbx_gfx_layout lp = { 8, 8, 4, pp, px, py, 64 };
		const rbx_gfx_layout la = { 8, 8, 2, ap, ax, ay, 128 };
		if (rbx_gfx_decode(&s_gfx_pf, &lp, pf, ps / 4) || rbx_gfx_decode(&s_gfx_an, &la, chars, cs)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			vd_exit();
			return -1;
		}
	}
	static const amo_config moc = {
		1, 1, 0, 0, 0, 0,   // banks, linked, split, reverse, swapxy, nextneighbor
		8, 0, 0, 0x100, 0,  // slipheight, slipoffset, maxperline, palettebase, transpen
		{ 0, 0, 0, 0x03ff }, { 0x7fff, 0, 0, 0 }, { 0, 0x000f, 0, 0 }, { 0, 0xff80, 0, 0 }, { 0, 0, 0xff80, 0 },
		{ 0, 0, 0x0038, 0 }, { 0, 0, 0x0007, 0 }, { 0, 0, 0x0040, 0 }, { 0 }, { 0, 0x0070, 0, 0 }, { 0 }, { 0 }, { 0 }, 0
	};
	if (amo_init(&s_mo, &moc, 8, 8)) {
		rbx_fail("%s: out of memory", g->set);
		vd_exit();
		return -1;
	}
	s_mo.gfx[0] = &s_gfx_pf;
	s_mo.granularity[0] = 16;
	s_frame = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_mobm = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_rgb = (uint32_t *)calloc(NPENS, sizeof(uint32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	memset(s_pal_done, 0, sizeof(s_pal_done));   // (s_rgb all 0: the words 0's colours)
	static const char *const names[4] = { "260000", "260010", "260020", "JSA" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	jsa_config jc;
	memset(&jc, 0, sizeof(jc));
	jc.type = 1;
	jc.pokey = 1;
	jc.out = JSA_OUT_STEREO;
	jc.gain = 256;
	jc.rom = jrom;
	jc.port = s_port[3];
	jc.main_int = main_irq6;
	if (!s_frame || !s_mobm || !s_rgb || !s_snap || jsa_init(&jc) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		vd_exit();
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
	m68k_set_cpu_type(M68K_CPU_TYPE_68010);
	m68k_set_mame_timing(2);   // (and MAME 0.260's 68010 DBcc cycles)
	map_main();
	vd_reset();
	return 0;
}

static void vd_exit(void)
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
	amo_exit(&s_mo);
	rbx_gfx_free(&s_gfx_pf);
	rbx_gfx_free(&s_gfx_an);
	free(s_frame);
	free(s_mobm);
	free(s_rgb);
	free(s_snap);
	s_frame = s_mobm = NULL;
	s_rgb = NULL;
	s_snap = NULL;
}

// ---- save state ----
static int vd_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int32_t regs[9] = { s_eep_unlocked, (int32_t)s_mdebt, s_sndacc, s_pf_bank, s_pf_xscroll, s_pf_scrollx,
	                    s_pf_scrolly, s_mo.xscroll, s_mo.yscroll };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "pf", s_pf, sizeof(s_pf));
	rc |= rbx_state_io(ctx, "mob", s_mob, sizeof(s_mob));
	rc |= rbx_state_io(ctx, "alpha", s_alpha, sizeof(s_alpha));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= jsa_state(ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_eep_unlocked = regs[0];
		s_mdebt = regs[1];
		s_sndacc = regs[2];
		s_pf_bank = regs[3];
		s_pf_xscroll = regs[4];
		s_pf_scrollx = regs[5];
		s_pf_scrolly = regs[6];
		s_mo.xscroll = regs[7];
		s_mo.yscroll = regs[8];
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int vd_save(void *ctx) { return vd_state(ctx, 0); }
static int vd_load(void *ctx) { return vd_state(ctx, 1); }
static int vd_supported(const char *machine) { return !strcmp(machine, "vindictr"); }

const rbx_driver rbx_drv_vindictr = { "Atari Vindicators", vd_init, vd_exit, vd_reset, vd_frame, vd_save, vd_load,
                                      vd_supported, vd_render, NULL };
