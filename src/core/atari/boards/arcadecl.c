/*  Atari Arcade Classics / Sparkz hardware. Ported from MAME src/mame/atari/arcadecl.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles).
    68000 at 14.3 MHz; a 512x256 8-bit bitmap, the Atari motion objects on Arcade Classics (atarimo.c, no SLIPs);
    IRGB_1555 palette in byte-wide RAM; IRQ 4 every 64 scanlines; a 2804 parallel EEPROM; an OKIM6295 with two
    banks and a volume latch; two trackballs.
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the watchdog.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"
#include "../video/atarimo.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_CYC 912               // set_raw(14.318181 MHz / 2, 456, 12, 348, 262, 0, 240), the CPU at 14.3 MHz
#define LINES 262
#define VIS_X0 12
#define VIS_W 336
#define VIS_H 240
#define FRAME_MHZ 59923
#define SLICES 4

static int s_sparkz;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_gfx;
static amo_t s_mo;
static uint16_t *s_bitmap;           // 0x200000-0x21ffff
static uint16_t s_pal[0x400];        // 0x3c0000-0x3c07ff (the high bytes)
static uint16_t *s_mob;              // 0x3e0000-0x3effff (the MO RAM at 0, the SLIPs at 0xffc0)
static uint8_t s_eeprom[0x200];
static int s_eep_unlocked;
static char s_nv_path[512];
static int s_port[8];
static int s_line;
static int64_t s_mdebt;
static uint8_t s_track[4];
static okim6295_t s_oki;
static const uint8_t *s_okirom;
static uint32_t s_oki_size;
static int s_okibank;
static uint64_t s_oki_frac;
static int32_t s_mix[512];
static uint16_t *s_frame, *s_mobm;
static struct { uint16_t frame[VIS_W * VIS_H]; uint32_t pal[0x200]; } *s_snap;

static inline uint8_t pal6bit(uint8_t x) { return (uint8_t)((x << 2) | (x >> 4)); }
static inline uint32_t irgb_1555(uint16_t raw)
{
	const uint8_t i = (raw >> 15) & 1;
	const uint32_t r = pal6bit((uint8_t)(((raw >> 9) & 0x3e) | i));
	const uint32_t g = pal6bit((uint8_t)(((raw >> 4) & 0x3e) | i));
	const uint32_t b = pal6bit((uint8_t)(((raw << 1) & 0x3e) | i));
	return r << 16 | g << 8 | b;
}

static uint8_t oki_bank_read(void *user, uint32_t a)
{
	(void)user;
	const uint32_t o = (uint32_t)s_okibank * 0x40000 + (a & 0x3ffff);
	return o < s_oki_size ? s_okirom[o] : 0;
}

static void draw_frame(void)
{
	for (int y = 0; y < VIS_H; y++) {   // sparkz screen_update: the bitmap from x 8
		const uint16_t *src = s_bitmap + 256 * y;
		uint16_t *d = s_frame + y * VIS_W;
		for (int x = VIS_X0; x < VIS_X0 + VIS_W; x += 2) {
			const uint16_t bits = src[(x - 8) / 2];
			d[x - VIS_X0] = bits >> 8;
			d[x - VIS_X0 + 1] = bits & 0xff;
		}
	}
	if (s_sparkz)
		return;
	amo_draw(&s_mo, s_mob, NULL, s_mobm, VIS_X0 + VIS_W, VIS_X0, VIS_X0 + VIS_W - 1, 0, VIS_H - 1);
	for (int y = 0; y < VIS_H; y++) {
		const uint16_t *mo = s_mobm + y * (VIS_X0 + VIS_W) + VIS_X0;
		uint16_t *pf = s_frame + y * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			if (mo[x] != 0xffff)
				pf[x] = mo[x];
	}
}

static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	switch (a) {
	case 0x640000: return (uint16_t)rbx_port_read(s_port[0]);
	case 0x640002: return (uint16_t)rbx_port_read(s_port[1]);
	case 0x640010: {
		uint16_t r = (uint16_t)(rbx_port_read(s_port[2]) & ~0x80);
		if (s_line >= VIS_H) r |= 0x80;   // VBLANK (active high)
		return r;
	}
	case 0x640012: return (uint16_t)rbx_port_read(s_port[3]);
	case 0x640020: case 0x640022: case 0x640024: case 0x640026: {
		const int i = (int)((a - 0x640020) >> 1);   // TRACKX2, TRACKY2, TRACKX1, TRACKY1
		if (s_sparkz) return 0xffff;
		return (uint16_t)((rbx_port_read(s_port[4 + i]) & 0xff00) | s_track[i]);
	}
	case 0x642000: return (uint16_t)(oki_read(&s_oki) << 8 | 0xff);
	}
	if (a >= 0x641000 && a < 0x641400) return (uint16_t)(0xff00 | s_eeprom[(a & 0x3ff) >> 1]);
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t w = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? w : w >> 8);
}

static void main_write16m(uint32_t a, uint16_t d, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x641000 && a < 0x641400) {
		if ((mask & 0xff) && s_eep_unlocked) {
			s_eeprom[(a & 0x3ff) >> 1] = (uint8_t)d;
			s_eep_unlocked = 0;
		}
		return;
	}
	if (a >= 0x640060 && a < 0x640070) { s_eep_unlocked = 1; return; }
	if ((a & ~0xeu) == 0x640040) {   // latch_w (0x640041, mirror 0xe)
		if (mask & 0xff) {
			s_okibank = (d >> 7) & 1;
			s_oki.gain = (d & 0x1f) * 256 / 31;
		}
		return;
	}
	if (a == 0x642000) { if (mask & 0xff00) oki_write(&s_oki, (uint8_t)(d >> 8)); return; }
	if ((a & ~0xffeu) == 0x646000) { m68k_bus_set_line(4, 0); return; }
}
static void main_write16(uint32_t a, uint16_t d) { main_write16m(a, d, 0xffff); }
static void main_write8(uint32_t a, uint8_t d) { main_write16m(a & ~1u, (uint16_t)(d << 8 | d), a & 1 ? 0x00ff : 0xff00); }

static void capture(void)
{
	rbx_video_wait_idle();
	draw_frame();
	memcpy(s_snap->frame, s_frame, sizeof(s_snap->frame));
	for (int i = 0; i < 0x200; i++)   // (8-bit palette RAM: the entry's two bytes, big-endian)
		s_snap->pal[i] = irgb_1555((uint16_t)((s_pal[2 * i] & 0xff00) | (s_pal[2 * i + 1] >> 8)));
	rbx_video_frame_done();
}

static void ac_render(void)
{
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->frame + y * VIS_W, VIS_W * 2);
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
}

static void ac_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	if (!s_sparkz) {   // (TRACKX reversed)
		s_track[0] = (uint8_t)(s_track[0] - rbx_analog_dpad(2, RBX_IPT_TRACKBALL_X, 8));
		s_track[1] = (uint8_t)(s_track[1] + rbx_analog_dpad(2, RBX_IPT_TRACKBALL_Y, 8));
		s_track[2] = (uint8_t)(s_track[2] - rbx_analog_dpad(1, RBX_IPT_TRACKBALL_X, 8));
		s_track[3] = (uint8_t)(s_track[3] + rbx_analog_dpad(1, RBX_IPT_TRACKBALL_Y, 8));
	}
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if ((line & 63) == 0)   // scanline_interrupt (every 32 lines, those with bit 5 clear)
			m68k_bus_set_line(4, 1);
		if (line == VIS_H)
			capture();
		s_mdebt += LINE_CYC;
		if (s_mdebt > 0)
			s_mdebt -= m68k_execute((int)s_mdebt);
		int k = rbx_line_cycles(&s_oki_frac, s_oki.rate, FRAME_MHZ, LINES);
		for (; k > 0 && n < (int)(sizeof(s_mix) / sizeof(s_mix[0])); k--)
			s_mix[n++] = oki_sample(&s_oki);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
}

static void ac_reset(void)
{
	memset(s_bitmap, 0, 0x20000);
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_mob, 0, 0x10000);
	s_eep_unlocked = 0;
	s_okibank = 0;
	s_oki_frac = 0;
	oki_reset(&s_oki);
	s_oki.gain = 256;
	s_mdebt = 0;
	s_line = 0;
	memset(s_track, 0, sizeof(s_track));
	m68k_bus_irq_reset();
	m68k_bus_set_line(4, 0);
	m68k_pulse_reset();
}

static void ac_exit(void);

static int ac_init(const rbx_game *g)
{
	s_sparkz = !strcmp(g->machine, "sparkz");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_okirom = rbx_region("oki", &s_oki_size);
	if (!s_rom || !s_okirom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (!s_sparkz) {
		uint32_t gs;
		uint8_t *gfx = rbx_region("gfx1", &gs);
		if (!gfx) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		// gfx_8x8x4_packed_msb
		static const uint32_t pp[4] = { 0, 1, 2, 3 }, px[8] = { 0, 4, 8, 12, 16, 20, 24, 28 };
		static const uint32_t py[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		const rbx_gfx_layout l = { 8, 8, 4, pp, px, py, 256 };
		if (rbx_gfx_decode(&s_gfx, &l, gfx, gs)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			return -1;
		}
		static const amo_config moc = {
			1, 1, 0, 0, 0, 0,   // banks, linked, split, reverse, swapxy, nextneighbor
			0, 0, 0, 0x100, 0,  // slipheight, slipoffset, maxperline, palettebase, transpen
			{ 0x00ff, 0, 0, 0 }, { 0, 0x7fff, 0, 0 }, { 0, 0, 0x000f, 0 }, { 0, 0, 0xff80, 0 }, { 0, 0, 0, 0xff80 },
			{ 0, 0, 0, 0x0070 }, { 0, 0, 0, 0x0007 }, { 0, 0x8000, 0, 0 }, { 0 }, { 0 }, { 0 }, { 0 }, { 0 }, 0
		};
		if (amo_init(&s_mo, &moc, 8, 8)) {
			rbx_fail("%s: out of memory", g->set);
			ac_exit();
			return -1;
		}
		s_mo.gfx[0] = &s_gfx;
		s_mo.granularity[0] = 16;
		amo_set_xscroll(&s_mo, -12);   // set_scroll(-12, 0x110)
		amo_set_yscroll(&s_mo, 0x110);
	}
	s_bitmap = (uint16_t *)calloc(1, 0x20000);
	s_mob = (uint16_t *)calloc(1, 0x10000);
	s_frame = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_mobm = (uint16_t *)calloc((VIS_X0 + VIS_W) * VIS_H, sizeof(uint16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	oki_init(&s_oki, 14318181 / 12, 0, s_okirom, s_oki_size, 256);
	s_oki.read = oki_bank_read;
	if (!s_bitmap || !s_mob || !s_frame || !s_mobm || !s_snap || rbx_video_setup(VIS_W, VIS_H, 0x200) ||
	    rbx_audio_setup(s_oki.rate)) {
		rbx_fail("%s: out of memory", g->set);
		ac_exit();
		return -1;
	}
	static const char *const names[8] = { "PLAYER1", "PLAYER2", "STATUS", "COIN", "TRACKX2", "TRACKY2", "TRACKX1", "TRACKY1" };
	for (int i = 0; i < 8; i++)
		s_port[i] = rbx_port_find(names[i]);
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
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x200000, 0x21ffff, s_bitmap, 0x20000, 1, 1);
	m68k_bus_map(0x3c0000, 0x3c07ff, s_pal, sizeof(s_pal), 1, 1);
	m68k_bus_map(0x3e0000, 0x3effff, s_mob, 0x10000, 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	ac_reset();
	return 0;
}

static void ac_exit(void)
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
	amo_exit(&s_mo);
	rbx_gfx_free(&s_gfx);
	free(s_bitmap);
	free(s_mob);
	free(s_frame);
	free(s_mobm);
	free(s_snap);
	s_bitmap = s_mob = s_frame = s_mobm = NULL;
	s_snap = NULL;
}

static int ac_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int32_t regs[4] = { s_eep_unlocked, (int32_t)s_mdebt, s_okibank, s_oki.gain };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "bitmap", s_bitmap, 0x20000);
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "mob", s_mob, 0x10000);
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "track", s_track, sizeof(s_track));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= rbx_state_io(ctx, "oki", &s_oki.v, sizeof(s_oki.v));
	rc |= rbx_state_io(ctx, "okicmd", &s_oki.command, sizeof(s_oki.command));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_eep_unlocked = regs[0];
		s_mdebt = regs[1];
		s_okibank = regs[2];
		s_oki.gain = regs[3];
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int ac_save(void *ctx) { return ac_state(ctx, 0); }
static int ac_load(void *ctx) { return ac_state(ctx, 1); }
static int ac_supported(const char *machine) { return !strcmp(machine, "arcadecl") || !strcmp(machine, "sparkz"); }

const rbx_driver rbx_drv_arcadecl = { "Atari Arcade Classics", ac_init, ac_exit, ac_reset, ac_frame, ac_save, ac_load,
                                      ac_supported, ac_render, NULL };
