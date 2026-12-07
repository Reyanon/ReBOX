/*  Two Minute Drill (Taito, 1993), ported from MAME src/mame/taito/2mindril.cpp (BSD-3-Clause, copyright-holders:
    Angelo Salese, Tomasz Slanina, David Haywood). A 68000 with the F3 display processor (TC0630FDP, video/tc0630fdp.c,
    MAME's TMDRILL configuration: extend, no sprite lag; no sprite ROMs on the board), a 16-bit RRRRGGGGBBBBRGBx
    palette, TC0510NIO inputs (DIP switches, the throw sensor, the shutter / defender sensors) and a YM2610B.
    The mechanical parts (ball sensors) are as MAME's guesses: the game is MACHINE_NOT_WORKING there too.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/rbx_ym.h"
#include "../video/tc0630fdp.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

// MAME: 60 Hz, 256 lines, visible y 24..247 (vblank at 248), 68000 16 MHz, YM2610B 8 MHz
#define FRAME_MHZ 60000
#define LINES 256
#define VIS_Y0 24
#define VIS_Y1 247
#define CPU_CLOCK 16000000
#define YM_CLOCK 8000000

typedef struct {
	uint8_t ram[0x10000];        // 0x200000
	uint8_t ram3[0x100];         // 0x300000
	uint8_t spr[0x10000];        // 0x400000
	uint8_t vram[0x10000];       // 0x410000 (playfields, text, characters)
	uint8_t line[0x10000];       // 0x420000
	uint8_t pivot[0x10000];      // 0x430000
	uint8_t pal[0x2000];         // 0x500000
	uint16_t ctrl0[8], ctrl1[8];
	uint16_t irq_reg, ram60e;
	uint8_t nio[8];
	uint8_t defender, shutter;
	int32_t watchdog;
	uint64_t cpu_frac, ym_frac;
	uint8_t state_end;
} board_t;
static board_t *s_bp;   // (calloc at the init: ADR-040)
#define b (*s_bp)

static uint8_t *s_rom;
static uint32_t s_rom_size;
static f3v_t *s_v;
static int s_port_dsw, s_port_in0, s_port_coins;
static int32_t *s_mix;
static int s_mix_cap, s_mix_n;

// ---- the TC0510NIO and the sensors ----
static uint8_t arm_pwr_r(void)
{
	const int arm_pwr = (int)(rbx_port_read(s_port_in0) & 0xff);   // throw
	if (arm_pwr > 0xe0) return (uint8_t)~0x18;
	if (arm_pwr > 0xc0) return (uint8_t)~0x14;
	if (arm_pwr > 0x80) return (uint8_t)~0x12;
	if (arm_pwr > 0x40) return (uint8_t)~0x10;
	return (uint8_t)~0x00;
}

static uint8_t nio_read(int offset)
{
	switch (offset) {
	case 0: return (uint8_t)rbx_port_read(s_port_dsw);
	case 1: return arm_pwr_r();
	case 2: return (uint8_t)(b.defender | b.shutter);
	case 3: return 0;   // (not connected)
	case 4: return b.nio[4];
	case 7: return (uint8_t)rbx_port_read(s_port_coins);
	}
	return 0xff;
}

static void nio_write(int offset, uint8_t data)
{
	b.nio[offset] = data;
	if (offset == 0)   // MAME watchdog_timer_device without a configured time: the first kick arms a 3 second timeout
		b.watchdog = 3 * FRAME_MHZ / 1000 + 1;
	// 4: coin counters / lockout
}

static void sensors_w(uint16_t data)
{
	if (data & 1)
		b.shutter = 0x01;
	else if (data & 2)
		b.shutter = 0x02;
	if ((data & 0x1000) || (data & 0x4000))
		b.defender = 0x08;
	else if ((data & 0x2000) || (data & 0x8000))
		b.defender = 0x04;
}

static void irq_w(uint16_t data, uint16_t mask)
{
	// bit 3: IRQ 4 acknowledge on 0 -> 1, bit 4: IRQ 5 (MAME: data, not the masked value)
	if (!(b.irq_reg & 8) && (data & 8))
		m68k_bus_set_line(4, 0);
	if (!(b.irq_reg & 0x10) && (data & 0x10))
		m68k_bus_set_line(5, 0);
	b.irq_reg = (uint16_t)((b.irq_reg & ~mask) | (data & mask));
}

// ---- the main CPU's devices ----
static uint16_t r16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x600000 && a <= 0x600007) return rbx_ym_read(0, (a - 0x600000) >> 1);
	if (a == 0x60000c) return b.irq_reg;
	if (a == 0x60000e) return b.ram60e;
	if (a >= 0x700000 && a <= 0x70000f) return (uint16_t)(nio_read((int)((a - 0x700000) >> 1)) << 8);
	return 0;
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = r16(a & ~1u);
	return (uint8_t)((a & 1) ? v : v >> 8);
}

static void w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x460000 && a <= 0x46001f) {
		uint16_t *r = a < 0x460010 ? &b.ctrl0[(a >> 1) & 7] : &b.ctrl1[(a >> 1) & 7];
		*r = (uint16_t)((*r & ~mask) | (v & mask));
	} else if (a >= 0x600000 && a <= 0x600007) {
		if (mask & 0x00ff)
			rbx_ym_write(0, (a - 0x600000) >> 1, (uint8_t)v);
	} else if (a == 0x60000c)
		irq_w(v, mask);
	else if (a == 0x60000e)
		b.ram60e = (uint16_t)((b.ram60e & ~mask) | (v & mask));
	else if (a >= 0x700000 && a <= 0x70000f) {
		if (mask & 0xff00)
			nio_write((int)((a - 0x700000) >> 1), (uint8_t)(v >> 8));
	} else if (a == 0x800000)
		sensors_w(v);
	// 0x502022: nop
}

static void w16(uint32_t a, uint16_t v) { w16m(a, v, 0xffff); }
static void w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		w16m(a & ~1u, v, 0x00ff);
	else
		w16m(a, (uint16_t)(v << 8), 0xff00);
}

// ---- video ----
static void td_render(void)
{
	rbx_video.palette_used = f3v_render(s_v, rbx_video.bitmap, rbx_video.pitch, rbx_video.palette);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_v->ctrl0, b.ctrl0, sizeof(b.ctrl0));
	memcpy(s_v->ctrl1, b.ctrl1, sizeof(b.ctrl1));
	memcpy(s_v->spriteram, b.spr, sizeof(b.spr));
	memcpy(s_v->vram, b.vram, sizeof(b.vram));
	memcpy(s_v->lineram, b.line, sizeof(b.line));
	memcpy(s_v->pivotram, b.pivot, sizeof(b.pivot));
	// RRRRGGGGBBBBRGBx (0x1000 entries written) as the F3 palette's 32-bit 0x00RRGGBB entries
	const uint16_t *p = (const uint16_t *)b.pal;
	for (int i = 0; i < 0x1000; i++) {
		const uint32_t c = p[i];
		const uint32_t r = ((c >> 11) & 0x1e) | ((c >> 3) & 1);
		const uint32_t g = ((c >> 7) & 0x1e) | ((c >> 2) & 1);
		const uint32_t bl = ((c >> 3) & 0x1e) | ((c >> 1) & 1);
		const uint32_t rgb = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
		s_v->palram[i * 2] = (uint16_t)(rgb >> 16);
		s_v->palram[i * 2 + 1] = (uint16_t)rgb;
	}
	memset(s_v->palram + 0x2000, 0, sizeof(s_v->palram) - 0x2000 * sizeof(uint16_t));
	rbx_video_frame_done();
}

// ---- init / frame ----
static void machine_reset(int hard)
{
	if (hard) {
		rbx_video_wait_idle();
		memset(&b, 0, offsetof(__typeof__(b), state_end));
		f3v_reset(s_v);
		rbx_ym_reset(0);
		s_mix_n = 0;
	} else {
		b.defender = b.shutter = 0;
		b.irq_reg = 0;
		memset(b.nio, 0, sizeof(b.nio));
		b.watchdog = 0;
	}
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void td_reset(void) { machine_reset(1); }

static void td_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	if (s_v) {
		f3v_exit(s_v);
		free(s_v);
		s_v = NULL;
	}
	free(s_bp);
	s_bp = NULL;
	free(s_mix);
	s_mix = NULL;
}

static int td_init(const rbx_game *g)
{
	uint32_t ssz = 0, shsz = 0, tsz = 0, thsz = 0, asz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *spr = rbx_region("sprites", &ssz), *sprh = rbx_region("sprites_hi", &shsz);
	uint8_t *til = rbx_region("tilemap", &tsz), *tilh = rbx_region("tilemap_hi", &thsz);
	uint8_t *adpcma = rbx_region("ymsnd:adpcma", &asz);
	if (!s_rom || s_rom_size < 0x80000 || !spr || ssz < 128 || !sprh || shsz < 64 || !til || !tilh || !adpcma) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(board_t));
	s_v = (f3v_t *)calloc(1, sizeof(f3v_t));
	if (!s_bp || !s_v) {
		rbx_fail("%s: out of memory", g->set);
		td_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	// MAME f3_config_table TMDRILL: extend 1, sprite lag 0. The sprite regions are empty (ROMREGION_ERASE00): one
	// blank element is the same picture as 0x400000 bytes of them
	s_v->extend = 1;
	s_v->sprite_lag = 0;
	s_v->pal12 = 0;
	s_v->vis_y0 = VIS_Y0;
	s_v->vis_y1 = VIS_Y1;
	if (f3v_init(s_v, spr, 128, sprh, 64, til, tsz, tilh, thsz)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		td_exit();
		return -1;
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2610B;
	yc.clock = YM_CLOCK;
	yc.adpcma = adpcma;
	yc.adpcma_size = asz;
	yc.gain[0] = 192;   // MAME stereo: SSG 0.75 to both sides, FM L / R 1.0 each; mono = (left + right) / 2
	yc.gain[1] = yc.gain[2] = 128;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: sound init failed", g->set);
		td_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(320, VIS_Y1 - VIS_Y0 + 1, F3V_PALETTE_SIZE)) {
		rbx_fail("%s: out of memory", g->set);
		td_exit();
		return -1;
	}
	s_port_dsw = rbx_port_find("DSW");
	s_port_in0 = rbx_port_find("IN0");
	s_port_coins = rbx_port_find("COINS");
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x07ffff, s_rom, 0x80000, 1, 0);
	m68k_bus_map(0x200000, 0x20ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x300000, 0x3000ff, b.ram3, sizeof(b.ram3), 1, 1);
	m68k_bus_map(0x400000, 0x40ffff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x410000, 0x41ffff, b.vram, sizeof(b.vram), 1, 1);
	m68k_bus_map(0x420000, 0x42ffff, b.line, sizeof(b.line), 1, 1);
	m68k_bus_map(0x430000, 0x43ffff, b.pivot, sizeof(b.pivot), 1, 1);
	m68k_bus_map(0x500000, 0x501fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	td_reset();
	return 0;
}

static void td_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 0)   // (the frame from vblank start to vblank start: MAME's time 0 is a vblank start)
			vblank_capture();
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		s_mix_n += rbx_ym_advance(0, (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES), s_mix + s_mix_n,
		                          s_mix_cap - s_mix_n);
	}
	m68k_bus_set_line(4, 1);   // vblank: IRQ 4 asserted (acknowledged through 0x60000c), the first a frame after the start
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	if (b.watchdog && --b.watchdog == 0)
		machine_reset(0);   // MAME: watchdog_fired -> soft reset
}

static int td_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus.irq_asserted };
	int rc = rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "tmdrill", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus.irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int td_save(void *ctx) { return td_state(ctx, 0); }
static int td_load(void *ctx) { return td_state(ctx, 1); }
static int td_supported(const char *m) { return !strcmp(m, "drill"); }

const rbx_driver rbx_drv_tmdrill = { "Two Minute Drill", td_init, td_exit, td_reset, td_frame, td_save, td_load,
                                     td_supported, td_render, f3v_help };
