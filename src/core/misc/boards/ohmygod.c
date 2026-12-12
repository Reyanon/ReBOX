/*  Atlus Oh My God! / Naname de Magic!. Ported from MAME 0.289 src/mame/atlus/ohmygod.cpp (BSD-3-Clause,
    copyright-holders: Nicola Salmoria).
    A 68000 at 12 MHz (IRQ 1 held at vblank), a 64x64 tilemap of 8x8 4bpp tiles scrolled, 16x16 4bpp sprites from
    one of two banks, 1024 colours xGRB 555, an OKI M6295 at 2 MHz (pin 7 high) whose upper 128 KB is banked.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"

#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 12000000
#define OKI_CLOCK (12000000 / 6)
#define LINES 256
#define VIS_X 96
#define VIS_W 320
#define VIS_H 240
#define FRAME_MHZ 60000

static uint8_t *s_rom, *s_chars, *s_sprites, *s_oki_rom;
static uint32_t s_rom_size, s_chars_n, s_sprites_n, s_oki_size;
static int s_bank_shift;
static okim6295_t s_oki;
static int s_port_p1, s_port_p2, s_port_dsw1, s_port_dsw2;

static struct og_state {
	uint16_t ram[0x8000];    // 0x300000 - 0x30ffff (0x304000 - 0x307fff: the tilemap)
	uint16_t sram[0x8000];   // 0x700000 - 0x70ffff (0x700000 - 0x703fff: the sprites)
	uint16_t pal[0x400];
	uint16_t scrollx, scrolly, spritebank, sndbank;
	uint64_t cpu_frac, snd_frac;
	uint32_t wd;             // (CPU clocks since the watchdog was last kicked)
} *t;

static struct { uint16_t pal[0x400], vram[0x2000], spr[0x1000]; uint16_t scrollx, scrolly; } *s_snap;

// ---- bus ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xfffffe;
	switch (a) {
	case 0x800000: return (uint16_t)rbx_port_read(s_port_p1);
	case 0x800002: return (uint16_t)rbx_port_read(s_port_p2);
	case 0xa00000: return (uint16_t)rbx_port_read(s_port_dsw1);
	case 0xa00002: return (uint16_t)rbx_port_read(s_port_dsw2);
	case 0xb00000: return oki_read(&s_oki);
	case 0xc00000: t->wd = 0; return 0;   // (the watchdog)
	}
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	switch (a) {
	case 0x400000: t->scrollx = (uint16_t)((t->scrollx & ~mask) | (v & mask)); break;
	case 0x400002: t->scrolly = (uint16_t)((t->scrolly & ~mask) | (v & mask)); break;
	case 0x900000:
		if (mask & 0x00ff)
			t->sndbank = (uint16_t)((v >> s_bank_shift) & 0x0f);
		break;
	case 0xb00000:
		if (mask & 0x00ff)
			oki_write(&s_oki, (uint8_t)v);
		break;
	case 0xd00000:
		if (mask & 0xff00)
			t->spritebank = (uint16_t)((v >> 15) & 1);
		break;
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}
static uint8_t oki_rom_read(void *user, uint32_t a)
{
	(void)user;
	a &= 0x3ffff;
	if (a >= 0x20000)
		a = t->sndbank * 0x20000u + (a - 0x20000);
	return a < s_oki_size ? s_oki_rom[a] : 0;
}

// ---- video ----
static void og_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // xGRB_555
		const unsigned p = s_snap->pal[i], g = (p >> 10) & 31, r = (p >> 5) & 31, b = p & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int sx0 = (s_snap->scrollx - 0x81ec) & 511, sy0 = (s_snap->scrolly - 0x81ef) & 511;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		const int ty = (y + sy0) & 511;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = (x + VIS_X + sx0) & 511;
			const int idx = (ty >> 3) * 64 + (tx >> 3);
			const uint32_t code = s_snap->vram[2 * idx + 1] % s_chars_n;
			const int color = (s_snap->vram[2 * idx] >> 8) & 0x0f;
			const uint8_t by = s_chars[code * 32 + (ty & 7) * 4 + ((tx & 7) >> 1)];
			d[x] = (uint16_t)(color * 16 + ((tx & 1) ? (by & 0x0f) : (by >> 4)));
		}
	}
	for (int offs = 0; offs < 0x1000; offs += 4) {
		const uint16_t *sr = s_snap->spr + offs;
		const uint32_t code = (sr[3] & 0x0fff) % s_sprites_n;
		const int color = sr[2] & 0x0f, flipx = sr[3] & 0x8000;
		const int sx = sr[0] - 29 - VIS_X, sy = (int16_t)sr[1];
		const uint8_t *g = s_sprites + code * 128;
		for (int py = 0; py < 16; py++) {
			const int y = sy + py;
			if (y < 0 || y >= VIS_H)
				continue;
			uint16_t *d = bm + y * pitch;
			for (int px = 0; px < 16; px++) {
				const int x = sx + (flipx ? 15 - px : px);
				if (x < 0 || x >= VIS_W)
					continue;
				const uint8_t by = g[py * 8 + (px >> 1)];
				const int p = (px & 1) ? (by & 0x0f) : (by >> 4);
				if (p)
					d[x] = (uint16_t)(512 + color * 16 + p);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t->pal, sizeof(s_snap->pal));
	memcpy(s_snap->vram, t->ram + 0x2000, sizeof(s_snap->vram));
	memcpy(s_snap->spr, t->sram + (t->spritebank ? 0x1000 : 0), sizeof(s_snap->spr));
	s_snap->scrollx = t->scrollx;
	s_snap->scrolly = t->scrolly;
	rbx_video_frame_done();
}

static void sound_line(void)
{
	t->snd_frac += (uint64_t)s_oki.rate * 1000;
	const uint64_t den = (uint64_t)FRAME_MHZ * LINES;
	while (t->snd_frac >= den) {
		t->snd_frac -= den;
		rbx_audio_put(oki_sample(&s_oki));
	}
}

// ---- init / frame ----
static void og_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, sizeof(*t));
	oki_reset(&s_oki);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void og_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int og_supported(const char *machine) { return !strcmp(machine, "ohmygod"); }

static int og_init(const rbx_game *g)
{
	s_bank_shift = !strcmp(g->set, "naname") ? 0 : 4;
	uint32_t cs = 0, ss = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_chars = rbx_region("chars", &cs);
	s_sprites = rbx_region("sprites", &ss);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	if (!s_rom || s_rom_size < 0x80000 || !s_chars || cs < 32 || !s_sprites || ss < 128 || !s_oki_rom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_chars_n = cs / 32;
	s_sprites_n = ss / 128;
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	oki_init(&s_oki, OKI_CLOCK, 1, s_oki_rom, s_oki_size, 256);
	s_oki.read = oki_rom_read;
	if (!t || !s_snap || rbx_audio_setup(s_oki.rate) || rbx_video_setup(VIS_W, VIS_H, 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		og_exit();
		return -1;
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x07ffff, s_rom, 0x80000, 1, 0);
	m68k_bus_map(0x300000, 0x30ffff, t->ram, sizeof(t->ram), 1, 1);
	m68k_bus_map(0x600000, 0x6007ff, t->pal, sizeof(t->pal), 1, 1);
	m68k_bus_map(0x700000, 0x70ffff, t->sram, sizeof(t->sram), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	og_reset();
	return 0;
}

static void og_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// as MAME's screen (vblank time 0), a frame runs from one vblank to the next
	for (int line = 0; line < LINES; line++) {
		const int c = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		m68k_execute(c);
		sound_line();
		// the watchdog (MAME: 3 seconds): Oh My God! sets a flag in RAM at power on and waits for it to reset the
		// machine (a soft reset: RAM is kept)
		t->wd += (uint32_t)c;
		if (t->wd >= 3u * CPU_CLOCK) {
			t->wd = 0;
			t->sndbank = t->spritebank = t->scrollx = t->scrolly = 0;
			oki_reset(&s_oki);
			m68k_bus_irq_reset();
			m68k_pulse_reset();
		}
	}
	vblank_capture();
	m68k_bus_hold_irq(1);
}

static int og_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "ohmygod", t, sizeof(*t));
	rc |= rbx_state_io(ctx, "oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int og_save(void *ctx) { return og_state(ctx, 0); }
static int og_load(void *ctx) { return og_state(ctx, 1); }

const rbx_driver rbx_drv_ohmygod = { "Atlus Oh My God!", og_init, og_exit, og_reset, og_frame, og_save, og_load,
                                     og_supported, og_render, NULL };
