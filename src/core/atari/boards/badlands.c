/*  Atari Bad Lands hardware: Bad Lands (the original set; the bootleg is not supported). Ported from MAME
    src/mame/atari/badlands.cpp, badlands_v.cpp, badlands_m.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    68000 at 7.16 MHz; a 64x32 playfield of 8x8 tiles (by rows, a tile bank bit), the Atari motion objects (atarimo.c);
    a 6502 at 1.79 MHz with a YM2151 at 3.58 MHz and a 4 KB ROM bank window; a 2816 parallel EEPROM. The main CPU's
    IRQ 1 at the VBLANK, IRQ 2 from the sound CPU's latch; the sound CPU's IRQ from the 32V timer, NMI from its latch.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../video/atarimo.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_CLOCK 7159090         // 14.318181 MHz / 2
#define LINE_CYC 456               // set_raw(14.318181 MHz / 2, 456, 0, 336, 262, 0, 240)
#define SND_LINE_CYC 114           // the 6502 at 14.318181 MHz / 8
#define YM_LINE_CLK 228            // the YM2151 at 14.318181 MHz / 4
#define LINES 262
#define VIS_W 336
#define VIS_H 240
#define FRAME_MHZ 59923
#define SLICES 4

static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_gfx_pf, s_gfx_mo;
static amo_t s_mo;
static m6502_t s_snd;

// main memory (host-order words)
static uint16_t s_pal[0x200];        // ffc000-ffc3ff (the high bytes)
static uint16_t s_pf[0x800];         // ffe000-ffefff
static uint16_t s_ram[0x800];        // fff000-ffffff: the MO RAM at fff000-fff1ff, then RAM
static uint8_t s_sram[0x2000];       // the 6502's RAM
static uint8_t s_eeprom[0x800];
static int s_eep_unlocked;
static char s_nv_path[512];
static int s_port[6];                // FE4000, FE6000, FE6002, AUDIO, PEDALS
static int s_line;
static int64_t s_mdebt, s_sdebt;
static uint8_t s_soundlatch, s_mainlatch;
static int s_snd_pending, s_main_pending;
static int s_bank, s_pf_bank, s_ym_reset;
static uint8_t s_pedal[2];

#define MOB (s_ram)

// video
static uint16_t *s_frame;            // VIS_W x VIS_H
static uint16_t *s_mobm;             // the MO bitmap
static struct { uint16_t frame[VIS_W * VIS_H]; uint32_t pal[0x100]; } *s_snap;
static int s_last_drawn;             // (the last line drawn this frame: the bank switch's partial update)
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static inline uint8_t pal6bit(uint8_t x) { return (uint8_t)((x << 2) | (x >> 4)); }

static inline uint32_t irgb_1555(uint16_t raw)   // IRRRRRGGGGGBBBBB_decoder
{
	const uint8_t i = (raw >> 15) & 1;
	const uint32_t r = pal6bit((uint8_t)(((raw >> 9) & 0x3e) | i));
	const uint32_t g = pal6bit((uint8_t)(((raw >> 4) & 0x3e) | i));
	const uint32_t b = pal6bit((uint8_t)(((raw << 1) & 0x3e) | i));
	return r << 16 | g << 8 | b;
}

static void draw_pf(int y0, int y1)   // the playfield on [y0, y1]
{
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = s_frame + y * VIS_W;
		const int row = y >> 3, py = y & 7;
		for (int col = 0; col < VIS_W / 8; col++) {
			const uint16_t data = s_pf[row * 64 + col];
			const uint32_t code = rbx_wrap((data & 0x1fff) + ((data & 0x1000) ? (uint32_t)s_pf_bank << 12 : 0),
			                               s_gfx_pf.count);
			const uint16_t color = (uint16_t)(((data >> 13) & 7) * 16);
			const uint8_t *src = s_gfx_pf.pix + code * 64 + py * 8;
			uint16_t *dd = d + col * 8;
			for (int k = 0; k < 8; k++)
				dd[k] = (uint16_t)(color + src[k]);
		}
	}
}

static void update_partial(int vpos)
{
	if (vpos > VIS_H - 1)
		vpos = VIS_H - 1;
	if (vpos <= s_last_drawn)
		return;
	draw_pf(s_last_drawn + 1, vpos);
	s_last_drawn = vpos;
}

static void draw_frame(void)   // screen_update: the playfield drawn by now, the MOs merged
{
	update_partial(VIS_H - 1);
	amo_draw(&s_mo, MOB, NULL, s_mobm, VIS_W, 0, VIS_W - 1, 0, VIS_H - 1);
	for (int i = 0; i < VIS_W * VIS_H; i++) {
		const uint16_t mo = s_mobm[i];
		if (mo != 0xffff && ((mo & 0xf000) || !(s_frame[i] & 8)))
			s_frame[i] = mo & 0x0fff;
	}
}

// ---- sound CPU ----
static void main_irq2_update(void) { m68k_bus_set_line(2, s_main_pending); }

// the 6502's I/O: 2000-27ff the YM2151 (mirror 0x5fe: bit 9 clear), 2800-2fff by bits 9, 2 and 1 (mirror 0x5f9)
static uint8_t snd_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x2000)
		return s_sram[a];
	if (a < 0x2800)
		return !(a & 0x200) && !s_ym_reset ? rbx_ym_read(0, a & 1) : 0xff;
	if (a < 0x3000) {
		switch (a & 0x206) {
		case 0x002:   // the sound latch
			s_snd_pending = 0;
			m6502_set_nmi(&s_snd, 0);
			return s_soundlatch;
		case 0x004: {   // audio_io_r
			uint8_t r = (uint8_t)rbx_port_read(s_port[3]);
			r &= (uint8_t)~0x60;
			if (s_main_pending) r |= 0x20;     // response buffer full
			if (!s_snd_pending) r |= 0x40;     // command buffer full, active low
			if (rbx_port_read(s_port[0]) & 0x80) r ^= 0x90;
			r ^= 0x10;
			return r;
		}
		case 0x006:   // audio_irqack_r
			m6502_set_irq(&s_snd, 0);
			return 0xff;
		}
		return 0xff;
	}
	if (a < 0x4000)
		return s_srom[(uint32_t)s_bank * 0x1000 + (a & 0xfff)];
	return s_srom[a];
}

static void snd_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x2000) {
		s_sram[a] = v;
		return;
	}
	if (a < 0x2800) {
		if (!(a & 0x200) && !s_ym_reset)
			rbx_ym_write(0, a & 1, v);
		return;
	}
	if (a >= 0x3000)
		return;
	switch (a & 0x206) {
	case 0x006: m6502_set_irq(&s_snd, 0); break;   // audio_irqack_w
	case 0x202:   // the main latch
		s_mainlatch = v;
		s_main_pending = 1;
		main_irq2_update();
		break;
	case 0x204:   // audio_io_w
		s_bank = (v >> 6) & 3;
		if (!(v & 1) && !s_ym_reset)
			rbx_ym_reset(0);
		s_ym_reset = !(v & 1);
		break;
	}
}

static void sound_reset(void)   // sound_reset_w: the 6502 reset, audio_io_w(0)
{
	m6502_reset(&s_snd);
	s_bank = 0;
	rbx_ym_reset(0);
	s_ym_reset = 1;
}

// ---- main bus ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a < 0x40000)
		return *(const uint16_t *)(s_rom + a);
	if (a >= 0xfc0000 && a < 0xfc2000)   // sound_busy_r
		return (uint16_t)(s_snd_pending ? 0xfeff ^ 0x0100 : 0xfeff);
	if (a >= 0xfd0000 && a < 0xfd2000)
		return (uint16_t)(0xff00 | s_eeprom[((a & 0x1fff) >> 1) & 0x7ff]);
	if (a >= 0xfe4000 && a < 0xfe6000) {
		uint16_t v = (uint16_t)(rbx_port_read(s_port[0]) & ~0x40u);
		if (s_line >= VIS_H) v |= 0x40;   // VBLANK, active high
		return v;
	}
	switch (a & ~1u) {
	case 0xfe6000: return (uint16_t)rbx_port_read(s_port[1]);
	case 0xfe6002: return (uint16_t)rbx_port_read(s_port[2]);
	case 0xfe6004: return s_pedal[0];
	case 0xfe6006: return s_pedal[1];
	}
	if (a >= 0xfea000 && a < 0xfec000) {   // the main latch, the high byte
		s_main_pending = 0;
		main_irq2_update();
		return (uint16_t)(s_mainlatch << 8 | 0xff);
	}
	if (a >= 0xffc000 && a < 0xffc400)
		return s_pal[(a & 0x3ff) >> 1];
	if (a >= 0xffe000 && a < 0xfff000)
		return s_pf[(a & 0xfff) >> 1];
	if (a >= 0xfff000)
		return s_ram[(a & 0xfff) >> 1];
	return 0xffff;
}

static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0xfc0000 && a < 0xfc2000) {
		sound_reset();
		return;
	}
	if (a >= 0xfd0000 && a < 0xfd2000) {
		if ((mask & 0x00ff) && s_eep_unlocked) {
			s_eeprom[((a & 0x1fff) >> 1) & 0x7ff] = (uint8_t)v;
			s_eep_unlocked = 0;   // (lock_after_write)
		}
		return;
	}
	if (a >= 0xfe2000 && a < 0xfe4000) {   // video_int_ack_w
		m68k_bus_set_line(1, 0);
		return;
	}
	if (a >= 0xfe8000 && a < 0xfea000) {   // the sound latch, the high byte
		if (mask & 0xff00) {
			s_soundlatch = (uint8_t)(v >> 8);
			s_snd_pending = 1;
			m6502_set_nmi(&s_snd, 1);
		}
		return;
	}
	if (a >= 0xfec000 && a < 0xfee000) {   // badlands_pf_bank_w
		if ((mask & 0x00ff) && s_pf_bank != (v & 1)) {
			update_partial(s_line < VIS_H ? s_line : VIS_H - 1);
			s_pf_bank = v & 1;
		}
		return;
	}
	if (a >= 0xfee000 && a < 0xff0000) {
		s_eep_unlocked = 1;
		return;
	}
	if (a >= 0xffc000 && a < 0xffc400) {
		uint16_t *p = &s_pal[(a & 0x3ff) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (a >= 0xffe000 && a < 0xfff000) {
		uint16_t *p = &s_pf[(a & 0xfff) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (a >= 0xfff000) {
		uint16_t *p = &s_ram[(a & 0xfff) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	}
	// (the watchdog)
}

static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	main_write16m(a & ~1u, (uint16_t)(v << 8 | v), a & 1 ? 0x00ff : 0xff00);
}

static void map_main(void)
{
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x03ffff, s_rom, 0x40000, 1, 0);
	m68k_bus_map(0xfff000, 0xffffff, s_ram, sizeof(s_ram), 1, 1);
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
	for (int i = 0; i < 0x100; i++)   // (palette_device::write8 on the high bytes: two bytes a colour)
		s_snap->pal[i] = irgb_1555((uint16_t)((s_pal[i * 2] & 0xff00) | (s_pal[i * 2 + 1] >> 8)));
	rbx_video_frame_done();
}

static void bl_render(void)
{
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->frame + y * VIS_W, VIS_W * 2);
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
}

static void bl_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	s_last_drawn = -1;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line < VIS_H && !(line & 63))   // sound_scanline: the 32V IRQ
			m6502_set_irq(&s_snd, 1);
		if (line == VIS_H) {   // VIDEO_UPDATE_BEFORE_VBLANK, then the VBLANK interrupt
			draw_frame();
			capture();
			const int pedals = (int)rbx_port_read(s_port[4]);
			for (int i = 0; i < 2; i++) {
				s_pedal[i]--;
				if (pedals & (1 << i))
					s_pedal[i]++;
			}
			m68k_bus_set_line(1, 1);
		}
		for (int s = 0; s < SLICES; s++) {
			s_mdebt += LINE_CYC / SLICES;
			if (s_mdebt > 0)
				s_mdebt -= m68k_execute((int)s_mdebt);
			s_sdebt += SND_LINE_CYC / SLICES;
			if (s_sdebt > 0) {
				const int64_t t0 = s_snd.cycles;
				m6502_run_until(&s_snd, s_snd.cycles + s_sdebt);
				s_sdebt -= s_snd.cycles - t0;
			}
		}
		s_mix_n += rbx_ym_advance(0, YM_LINE_CLK, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);   // (rbx_ym_advance adds to the buffer)
	s_mix_n = 0;
}

// ---- init / reset ----
static void bl_reset(void)
{
	memset(s_pf, 0, sizeof(s_pf));
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_sram, 0, sizeof(s_sram));
	s_mo.bank = 0;
	amo_set_xscroll(&s_mo, 0);
	amo_set_yscroll(&s_mo, 0);
	s_eep_unlocked = 0;
	s_pedal[0] = s_pedal[1] = 0x80;
	s_pf_bank = 0;
	s_soundlatch = s_mainlatch = 0;
	s_snd_pending = s_main_pending = 0;
	m68k_bus_irq_reset();
	s_mdebt = s_sdebt = 0;
	s_line = 0;
	s_mix_n = 0;
	m6502_reset(&s_snd);
	m6502_set_irq(&s_snd, 0);
	m6502_set_nmi(&s_snd, 0);
	s_bank = 0;
	rbx_ym_reset(0);
	s_ym_reset = 1;
	m68k_pulse_reset();
}

static void bl_exit(void);

static int bl_init(const rbx_game *g)
{
	uint32_t ts, ss;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss);
	if (!s_rom || s_rom_size < 0x40000 || !s_srom || s_srom_size < 0x10000 || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{   // pflayout (8x8, 4 bpp packed) and badlands_molayout (16x8)
		static const uint32_t pp[4] = { 0, 1, 2, 3 };
		static const uint32_t px[16] = { 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60 };
		static const uint32_t py8[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		static const uint32_t py16[8] = { 0, 64, 128, 192, 256, 320, 384, 448 };
		const rbx_gfx_layout lp = { 8, 8, 4, pp, px, py8, 256 };
		const rbx_gfx_layout lm = { 16, 8, 4, pp, px, py16, 512 };
		if (rbx_gfx_decode(&s_gfx_pf, &lp, tiles, ts) || rbx_gfx_decode(&s_gfx_mo, &lm, spr, ss)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			bl_exit();
			return -1;
		}
	}
	static const amo_config moc = {
		1, 0, 1, 0, 0, 0,   // banks, linked, split, reverse, swapxy, nextneighbor
		0, 0, 0, 0x80, 0,   // slipheight, slipoffset, maxperline, palettebase, transpen
		{ 0x003f, 0, 0, 0 }, { 0x0fff, 0, 0, 0 }, { 0, 0, 0, 0x0007 }, { 0, 0, 0, 0xff80 }, { 0, 0xff80, 0, 0 },
		{ 0 }, { 0, 0x000f, 0, 0 }, { 0 }, { 0 }, { 0, 0, 0, 0x0008 }, { 0 }, { 0 }, { 0 }, 0
	};
	if (amo_init(&s_mo, &moc, 16, 8)) {
		rbx_fail("%s: out of memory", g->set);
		bl_exit();
		return -1;
	}
	s_mo.gfx[0] = &s_gfx_mo;
	s_mo.granularity[0] = 16;
	s_frame = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_mobm = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2151;
	yc.clock = 3579545;
	yc.gain[0] = yc.gain[1] = 77;   // 0.30 each, to mono
	int rc = !s_frame || !s_mobm || !s_snap || rbx_ym_init(0, &yc);
	if (!rc) {
		s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
		s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		rc = !s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x100);
	}
	if (rc) {
		rbx_fail("%s: out of memory", g->set);
		bl_exit();
		return -1;
	}
	static const char *const ports[5] = { "FE4000", "FE6000", "FE6002", "AUDIO", "PEDALS" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(ports[i]);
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
	m6502_init(&s_snd, M6502_NMOS);
	s_snd.read = snd_r;
	s_snd.write = snd_w;
	s_snd.cycles = 0;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	map_main();
	bl_reset();
	return 0;
}

static void bl_exit(void)
{
	if (s_nv_path[0]) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(s_eeprom, 1, sizeof(s_eeprom), f);
			fclose(f);
		}
		s_nv_path[0] = 0;
	}
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	amo_exit(&s_mo);
	rbx_gfx_free(&s_gfx_pf);
	rbx_gfx_free(&s_gfx_mo);
	free(s_frame);
	free(s_mobm);
	free(s_snap);
	free(s_mix);
	s_frame = s_mobm = NULL;
	s_snap = NULL;
	s_mix = NULL;
}

// ---- save state ----
static int bl_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int32_t regs[12] = { s_eep_unlocked, (int32_t)s_mdebt, (int32_t)s_sdebt, s_soundlatch, s_mainlatch, s_snd_pending,
	                     s_main_pending, s_bank, s_pf_bank, s_ym_reset, s_pedal[0], s_pedal[1] };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "m6502", &s_snd, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "pf", s_pf, sizeof(s_pf));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "sram", s_sram, sizeof(s_sram));
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_eep_unlocked = regs[0];
		s_mdebt = regs[1];
		s_sdebt = regs[2];
		s_soundlatch = (uint8_t)regs[3];
		s_mainlatch = (uint8_t)regs[4];
		s_snd_pending = regs[5];
		s_main_pending = regs[6];
		s_bank = regs[7];
		s_pf_bank = regs[8];
		s_ym_reset = regs[9];
		s_pedal[0] = (uint8_t)regs[10];
		s_pedal[1] = (uint8_t)regs[11];
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int bl_save(void *ctx) { return bl_state(ctx, 0); }
static int bl_load(void *ctx) { return bl_state(ctx, 1); }
static int bl_supported(const char *machine) { return !strcmp(machine, "badlands"); }

const rbx_driver rbx_drv_badlands = { "Atari Bad Lands", bl_init, bl_exit, bl_reset, bl_frame, bl_save, bl_load,
                                      bl_supported, bl_render, NULL };
