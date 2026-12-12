/*  Comad Zero Zone / Las Vegas Girl (Girl '94). Ported from MAME 0.289 src/mame/comad/zerozone.cpp (BSD-3-Clause,
    copyright-holders: Brad Oliver).
    A 68000 at 10 MHz (IRQ 1 held at vblank), a 64x32 tilemap (column-major) of 8x8 4bpp tiles with a tile bank,
    256 colours RRRRGGGGBBBBRGBx; a Z80 at 4 MHz (IM 1 held by the sound latch write) with an OKI M6295 at 1 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 10000000
#define Z80_CLOCK 4000000
#define OKI_CLOCK 1000000
#define LINES 256
#define VIS_X 8
#define VIS_Y 16
#define VIS_W 368
#define VIS_H 224
#define FRAME_MHZ 60000

static uint8_t *s_rom, *s_zrom, *s_gfx, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_gfx_n, s_oki_size;
static okim6295_t s_oki;
static z80 s_z80;
static int s_port_sys, s_port_in, s_port_dswa, s_port_dswb;

static struct zz_state {
	uint16_t ram[0x8000];      // 0x0c0000 - 0x0cffff
	uint16_t ram2[0x400];      // 0x0f8000 - 0x0f87ff
	uint16_t vram[0x1900];     // 0x09ce00 - 0x09ffff
	uint16_t pal[0x100];
	uint16_t wd;               // 0x098000
	uint8_t zram[0x800];
	uint8_t tilebank, latch;
	int zirq;
	uint64_t cpu_frac, z80_frac, snd_frac;
	uint8_t state_end;
} *t;

static struct { uint16_t pal[0x100], vram[0x800]; uint8_t tilebank; } *s_snap;

// ---- main CPU ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xfffffe;
	switch (a) {
	case 0x080000: return (uint16_t)rbx_port_read(s_port_sys);
	case 0x080002: return (uint16_t)rbx_port_read(s_port_in);
	case 0x080008: return (uint16_t)rbx_port_read(s_port_dswb);
	case 0x08000a: return (uint16_t)rbx_port_read(s_port_dswa);
	}
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void main_write8(uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	if (a == 0x084000) {   // the sound latch, the Z80's IRQ held
		t->latch = v;
		t->zirq = 1;
	} else if (a == 0x0b4001)
		t->tilebank = v & 0x07;
}
static void main_write16(uint32_t a, uint16_t v)
{
	a &= 0xfffffe;
	if (a == 0x084000)
		main_write8(a, (uint8_t)(v >> 8));
	else if (a == 0x0b4000)
		main_write8(a + 1, (uint8_t)v);
}

// ---- sound CPU ----
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (a < 0x8800)
		return t->zram[a - 0x8000];
	if (a == 0x9800)
		return oki_read(&s_oki);
	if (a == 0xa000)
		return t->latch;
	return 0;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		t->zram[a - 0x8000] = v;
	else if (a == 0x9800)
		oki_write(&s_oki, v);
}
static uint8_t z80_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0; }
static void z80_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }
static void z80_hook(void)
{
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
}

// ---- video ----
static void zz_render(void)
{
	for (int i = 0; i < 0x100; i++) {   // RRRRGGGGBBBBRGBx
		const unsigned p = s_snap->pal[i];
		const unsigned r = ((p >> 11) & 0x1e) | ((p >> 3) & 1), g = ((p >> 7) & 0x1e) | ((p >> 2) & 1),
		               b = ((p >> 3) & 0x1e) | ((p >> 1) & 1);
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int ly = y + VIS_Y;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = x + VIS_X;
			const uint16_t e = s_snap->vram[(lx >> 3) * 32 + (ly >> 3)];
			uint32_t code = e & 0x07ff;
			if (e & 0x0800)
				code += (uint32_t)s_snap->tilebank << 11;
			code %= s_gfx_n;
			const uint8_t by = s_gfx[code * 32 + (ly & 7) * 4 + ((lx & 7) >> 1)];
			d[x] = (uint16_t)((e >> 12) * 16 + ((lx & 1) ? (by & 0x0f) : (by >> 4)));
		}
	}
}

// ---- init / frame ----
static void zz_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct zz_state, state_end));
	oki_reset(&s_oki);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_z80);
	z80_hook();
}

static void zz_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int zz_supported(const char *machine) { return !strcmp(machine, "zerozone"); }

static int zz_init(const rbx_game *g)
{
	uint32_t gs = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_gfx = rbx_region("gfx", &gs);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	if (!s_rom || s_rom_size < 0x20000 || !s_zrom || !s_gfx || gs < 32 || !s_oki_rom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_gfx_n = gs / 32;
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	oki_init(&s_oki, OKI_CLOCK, 1, s_oki_rom, s_oki_size, 256);
	if (!t || !s_snap || rbx_audio_setup(s_oki.rate) || rbx_video_setup(VIS_W, VIS_H, 0x100)) {
		rbx_fail("%s: out of memory", g->set);
		zz_exit();
		return -1;
	}
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_in = rbx_port_find("INPUTS");
	s_port_dswa = rbx_port_find("DSWA");
	s_port_dswb = rbx_port_find("DSWB");
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x01ffff, s_rom, 0x20000, 1, 0);
	m68k_bus_map(0x088000, 0x0881ff, t->pal, sizeof(t->pal), 1, 1);
	m68k_bus_map(0x098000, 0x098001, &t->wd, 2, 1, 1);
	m68k_bus_map(0x09ce00, 0x09ffff, t->vram, sizeof(t->vram), 1, 1);
	m68k_bus_map(0x0c0000, 0x0cffff, t->ram, sizeof(t->ram), 1, 1);
	m68k_bus_map(0x0f8000, 0x0f87ff, t->ram2, sizeof(t->ram2), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	zz_reset();
	return 0;
}

static void zz_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// as MAME's screen (vblank time 0), a frame runs from one vblank (line 240) to the next
	for (int line = 0; line < LINES; line++) {
		m68k_execute(rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		const int zc = rbx_line_cycles(&t->z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &t->zirq, 1);
		t->snd_frac += (uint64_t)s_oki.rate * 1000;
		const uint64_t den = (uint64_t)FRAME_MHZ * LINES;
		while (t->snd_frac >= den) {
			t->snd_frac -= den;
			rbx_audio_put(oki_sample(&s_oki));
		}
	}
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t->pal, sizeof(s_snap->pal));
	memcpy(s_snap->vram, t->vram, sizeof(s_snap->vram));
	s_snap->tilebank = t->tilebank;
	rbx_video_frame_done();
	m68k_bus_hold_irq(1);
}

static int zz_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "zerozone", t, (uint32_t)offsetof(struct zz_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		s_z80 = z;
		z80_hook();
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int zz_save(void *ctx) { return zz_state(ctx, 0); }
static int zz_load(void *ctx) { return zz_state(ctx, 1); }

const rbx_driver rbx_drv_zerozone = { "Comad Zero Zone", zz_init, zz_exit, zz_reset, zz_frame, zz_save, zz_load,
                                      zz_supported, zz_render, NULL };
