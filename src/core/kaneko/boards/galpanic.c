/*  Kaneko Gals Panic (first release, PAMERA-04 board with the PANDORA). Ported from MAME 0.289
    src/mame/kaneko/galpanic.cpp and galpnipt.h (BSD-3-Clause, copyright-holders: Nicola Salmoria), with the shared
    PANDORA (kan_pand.c) and CALC1 (kaneko_calc1.c, the ULA-protected sets).
    A 68000 at 12 MHz (interrupt 3 at line 224, 5 at line 32, both held until taken); a 256x256 15-bit RGB bitmap under
    a 256x256 bitmap of the 1024-colour palette (pen 0 transparent), the PANDORA's sprites over them; one OKI M6295 at
    2 MHz (pin 7 low) with a banked top 64 KB. Screen 256x256 at 60 Hz, 224 lines shown. The ULA sets' watchdog
    (3 seconds, never kicked) resets the board once, as in MAME.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"
#include "../machine/kaneko_calc1.h"
#include "../video/kan_pand.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 12000000
#define FRAME_MHZ 60000
#define LINES 256
#define VIS_W 256
#define VIS_H 224
#define NPENS (1024 + 32768)

static int s_ula;   // (galpanica machine: the CALC1 and the watchdog)
static uint8_t *s_rom, *s_oki_rom;
static uint32_t s_rom_size, s_oki_size;
static int s_port_dsw1, s_port_dsw2, s_port_sys;
static okim6295_t s_oki;
static rbx_gfx s_spr;
static kan_pand s_pand;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t *s_bgpens;   // the 32768 fixed colours of the 15-bit bitmap (pens 1024 +)

static struct gp_state {   // (on the heap while the game runs, ADR-040)
	uint16_t fg[0x20000 / 2];       // 0x500000
	uint16_t bg[0x20000 / 2];       // 0x520000 (+ work RAM)
	uint16_t pal[0x800 / 2];        // 0x600000
	uint16_t ram[0x3000 / 2];       // 0x702000
	uint8_t oki_bank;
	kaneko_calc1 calc1;
	uint32_t wd_lines;
	uint8_t wd_fired;
	uint64_t cpu_frac;
	uint64_t cpu_total, oki_done;   // (68000 cycles of the lines before this one; OKI samples made)
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {   // what render draws (composed at vblank)
	uint16_t pix[256 * VIS_H];
	uint32_t pens[1024];
} *s_snap;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- sound: 0x00000-0x2ffff fixed, 0x30000-0x3ffff one of 16 banks of 64 KB from the ROM's start ----
static uint8_t oki_read_bank(void *user, uint32_t a)
{
	(void)user;
	const uint32_t off = a < 0x30000 ? a : (uint32_t)b.oki_bank * 0x10000 + (a - 0x30000);
	return off < s_oki_size ? s_oki_rom[off] : 0;
}

// the OKI brought up to the 68000's time (MAME updates the stream at each access: the busy bits, a voice's start)
static void oki_catch_up_at(uint64_t now)
{
	const uint64_t due = now * 2000000u / (132u * (uint64_t)CPU_CLOCK);
	while (b.oki_done < due) {
		const int32_t v = oki_sample(&s_oki);
		if (s_mix_n < s_mix_cap)
			s_mix[s_mix_n++] = v;
		b.oki_done++;
	}
}
static int s_slice;   // (the cycles of the line being run)
static void oki_catch_up(void)   // (in the 68000: the line's start + the cycles run, at most the line's)
{
	const int run = m68k_cycles_run();
	oki_catch_up_at(b.cpu_total + (uint64_t)(run < s_slice ? run : s_slice));
}

// ---- memory ----
static uint16_t io_r16(uint32_t a)
{
	if (a == 0x400000) {
		oki_catch_up();
		return oki_read(&s_oki);
	}
	if (a >= 0x700000 && a < 0x702000) return kan_pand_lsb_r(&s_pand, (a - 0x700000) >> 1);
	switch (a) {
	case 0x800000: return (uint16_t)rbx_port_read(s_port_dsw1);
	case 0x800002: return (uint16_t)rbx_port_read(s_port_dsw2);
	case 0x800004: return (uint16_t)rbx_port_read(s_port_sys);
	}
	if (s_ula && a >= 0xe00000 && a < 0xe00016)
		return kaneko_calc1_r(&b.calc1, (int)((a - 0xe00000) >> 1));
	return 0;
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a == 0x400000) {
		if (mask & 0x00ff) {
			oki_catch_up();
			oki_write(&s_oki, (uint8_t)data);
		}
		return;
	}
	if (a >= 0x700000 && a < 0x702000) {
		kan_pand_lsb_w(&s_pand, (a - 0x700000) >> 1, data, mask);
		return;
	}
	if (a == 0x900000) {   // m6295_bankswitch_w (the even byte)
		if (mask & 0xff00) {
			oki_catch_up();
			b.oki_bank = (uint8_t)((data >> 8) & 0x0f);
			s_pand.st.clear_bitmap = (data >> 15) & 1;
		}
		return;
	}
	if (s_ula && a >= 0xe00000 && a < 0xe00016)
		kaneko_calc1_w(&b.calc1, (int)((a - 0xe00000) >> 1), data, mask);
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		io_w16(a & 0xfffffe, v, 0x00ff);
	else
		io_w16(a & 0xfffffe, (uint16_t)(v << 8), 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, (s_rom_size < 0x400000 ? s_rom_size : 0x400000) - 1, s_rom,
	             s_rom_size < 0x400000 ? s_rom_size : 0x400000, 1, 0);
	m68k_bus_map(0x500000, 0x51ffff, b.fg, sizeof(b.fg), 1, 1);
	m68k_bus_map(0x520000, 0x53ffff, b.bg, sizeof(b.bg), 1, 1);
	m68k_bus_map(0x600000, 0x6007ff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x702000, 0x704fff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- video: the screen update at vblank (bitmap, fg bitmap, the PANDORA's frame), then the PANDORA's eof ----
static void vblank_capture(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 1024; i++) {   // GRBx 555
		const uint16_t v = b.pal[i];
		s_snap->pens[i] = (uint32_t)(pal5((v >> 6) & 31) << 16 | pal5((v >> 11) & 31) << 8 | pal5((v >> 1) & 31));
	}
	const uint16_t *spr = kan_pand_frame(&s_pand);
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = s_snap->pix + y * 256;
		const uint16_t *bg = b.bg + y * 256, *fg = b.fg + y * 256, *sp = spr + y * 256;
		for (int x = 0; x < VIS_W; x++) {
			uint16_t c = (uint16_t)(1024 + (bg[x] >> 1));
			if (fg[x])
				c = (uint16_t)(fg[x] % NPENS);
			if (sp[x])
				c = sp[x];
			d[x] = c;
		}
	}
	rbx_video_frame_done();
}

static void gp_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(uint32_t) * 1024);
	memcpy(rbx_video.palette + 1024, s_bgpens, sizeof(uint32_t) * 0x8000);
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->pix + y * 256, sizeof(uint16_t) * VIS_W);
}

// ---- frame ----
static void soft_reset(void)   // (the watchdog: MAME's soft reset, every device reset, the RAM kept)
{
	oki_catch_up_at(b.cpu_total);
	b.wd_lines = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	oki_reset(&s_oki);
	kan_pand_reset(&s_pand);
}

static void gp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (s_ula && !b.wd_fired && ++b.wd_lines >= (uint32_t)(3 * FRAME_MHZ / 1000 * LINES)) {
			b.wd_fired = 1;
			soft_reset();
		}
		if (line == 224) {
			vblank_capture();
			kan_pand_eof(&s_pand);
			m68k_bus_hold_irq(3);
		} else if (line == 32)
			m68k_bus_hold_irq(5);
		s_slice = rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		m68k_execute(s_slice);
		b.cpu_total += (uint64_t)s_slice;   // (the OKI's time base: nominal)
		oki_catch_up_at(b.cpu_total);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void gp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	kaneko_calc1_reset(&b.calc1, 0x9d14abd7);
	kan_pand_reset(&s_pand);
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	oki_reset(&s_oki);
	s_mix_n = 0;
}

static void gp_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	kan_pand_exit(&s_pand);
	rbx_gfx_free(&s_spr);
	free(s_snap);
	s_snap = NULL;
	free(s_bgpens);
	s_bgpens = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int gp_init(const rbx_game *g)
{
	s_ula = !strcmp(g->machine, "galpanica");
	if (!s_bp && !(s_bp = (struct gp_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t ss;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	const uint8_t *sr = rbx_region("sprites", &ss);
	if (!s_rom || !s_oki_rom || !sr) {
		rbx_fail("%s: ROM regions missing", g->set);
		gp_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	static uint32_t xm[16], yo[16];
	for (int i = 0; i < 8; i++) {   // (gfx_8x8x4_row_2x2_group_packed_msb)
		xm[i] = (uint32_t)i * 4;
		xm[i + 8] = 256 + (uint32_t)i * 4;
		yo[i] = (uint32_t)i * 32;
		yo[i + 8] = 512 + (uint32_t)i * 32;
	}
	const rbx_gfx_layout ls = { 16, 16, 4, planes, xm, yo, 1024 };
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_sys = rbx_port_find("SYSTEM");
	oki_init(&s_oki, 2000000, 0, s_oki_rom, s_oki_size, 256);   // (pin 7 low, 1.0)
	s_oki.read = oki_read_bank;
	s_oki.user = NULL;
	s_mix_cap = (int)(s_oki.rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_bgpens = (uint32_t *)malloc(sizeof(uint32_t) * 0x8000);
	if (!s_mix || !s_snap || !s_bgpens || rbx_gfx_decode(&s_spr, &ls, sr, ss) ||
	    kan_pand_init(&s_pand, &s_spr, 256, 0, -16) || rbx_audio_setup(s_oki.rate) ||
	    rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		gp_exit();
		return -1;
	}
	for (int i = 0; i < 0x8000; i++)   // (pen 1024 + i: GRB 555)
		s_bgpens[i] = (uint32_t)(pal5((i >> 5) & 31) << 16 | pal5((i >> 10) & 31) << 8 | pal5(i & 31));
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	gp_reset();
	return 0;
}

static int gp_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "galpanic", &b, (uint32_t)offsetof(struct gp_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= kan_pand_state_io(&s_pand, ctx);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gp_save(void *ctx) { return gp_state(ctx, 0); }
static int gp_load(void *ctx) { return gp_state(ctx, 1); }
static int gp_supported(const char *machine) { return !strcmp(machine, "galpanic") || !strcmp(machine, "galpanica"); }

const rbx_driver rbx_drv_galpanic = { "Kaneko Gals Panic", gp_init, gp_exit, gp_reset, gp_frame, gp_save, gp_load,
                                      gp_supported, gp_render, NULL };
