/*  Comad Gals Pinball / Hot Pinball (bootleg-style Super Pinball Action hardware). Ported from MAME 0.289
    src/mame/comad/galspnbl.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria) and src/mame/shared/tecmo_spr.cpp
    (BSD-3-Clause, copyright-holders: David Haywood; its bootleg mode).
    A 68000 at 11.0592 MHz (IRQ 3 held at vblank); a 512x256 15-bit RGB bitmap, a 64x32 layer of 16x8 4bpp tiles and
    the Ninja Gaiden sprites (two priorities; the bootleg flickers the sprites with attribute bit 6 every other
    frame); 1024 colours xBGR 444. A Z80 at 4 MHz (NMI on each sound command) with a YM3812 (its IRQ) and an OKI
    M6295 at 1 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../video/tecmo_spr.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 11059200
#define Z80_CLOCK 4000000
#define YM_CLOCK 4000000
#define OKI_CLOCK 1000000
#define FRAME_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224
#define VIS_W 512
#define PAL_N (1024 + 32768)

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static rbx_gfx s_gfxtile, s_gfxspr;
static int s_port[5];
static z80 s_z80;
static okim6295_t s_oki;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct gp_state {
	uint16_t ram[4][0x4000];   // 0x700000 (0x4000 bytes), 0x708000 (0x8000), 0x800000, 0x808000
	uint16_t spr[0x800];
	uint16_t color[0x800], video[0x800];
	uint16_t bg[0x20000];
	uint16_t pal[0x400];
	uint8_t zram[0x800];
	uint8_t latch;
	int ym_irq;
	uint32_t frame, oki_acc;
	int32_t oki_hold;
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint8_t state_end;
} *t;

static struct {
	uint16_t spr[0x800], color[0x800], video[0x800], bg[0x20000], pal[0x400];
	uint32_t frame;
} *s_snap;
static uint16_t *s_sprbmp;   // VIS_W x VIS_H

// ---- sound ----
static void ym_irq(int state) { t->ym_irq = state; }
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xf000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0xf800) return t->zram[a - 0xf000];
	if (a == 0xf800) return oki_read(&s_oki);
	if (a == 0xfc20) return t->latch;
	return 0;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf000 && a < 0xf800) t->zram[a - 0xf000] = v;
	else if (a == 0xf800) oki_write(&s_oki, v);
	else if (a == 0xf810 || a == 0xf811) rbx_ym_write(0, a & 1, v);
}
static uint8_t z80_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z80_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }
static void z80_hook(void)
{
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
	s_z80.userdata = NULL;
}

static void sound_line(void)
{
	const int cycles = rbx_line_cycles(&t->z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
	z80_run(&s_z80, s_z80.cyc + (unsigned long)cycles, &t->ym_irq, 0);
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	const uint32_t yr = rbx_ym_rate(0);
	for (int i = 0; i < n; i++) {   // (the OKI held to the YM3812's samples)
		t->oki_acc += s_oki.rate;
		while (t->oki_acc >= yr) {
			t->oki_acc -= yr;
			t->oki_hold = oki_sample(&s_oki);
		}
		s_mix[s_mix_n + i] += t->oki_hold;
	}
	s_mix_n += n;
}

// ---- main CPU ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0xa80000 && a < 0xa80050 && !(a & 0xe))   // IN0, IN1, SYSTEM, DSW1, DSW2
		return (uint16_t)rbx_port_read(s_port[(a - 0xa80000) >> 4]);
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0xa01000 && a < 0xa01800) {   // the palette (write only)
		uint16_t *p = &t->pal[(a - 0xa01000) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	} else if (a == 0xa80010 && (mask & 0x00ff)) {   // the sound command, the Z80's NMI
		t->latch = (uint8_t)v;
		z80_gen_nmi(&s_z80);
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static void mix_sprites(int pri)
{
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint16_t *s = s_sprbmp + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t p = s[x];
			if ((p & 0x0f) && ((p >> 9) & 1) == pri)
				d[x] = p & 0xff;
		}
	}
}
static void gp_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // xBGR_444
		const uint16_t p = s_snap->pal[i];
		rbx_video.palette[i] = (uint32_t)(((p & 15) * 17) << 16 | (((p >> 4) & 15) * 17) << 8 | (((p >> 8) & 15) * 17));
	}
	static uint16_t spr[0x800];
	memcpy(spr, s_snap->spr, sizeof(spr));
	if (s_snap->frame & 1)   // (the bootleg: sprites with attribute bit 6 shown every other frame)
		for (int i = 0; i < 256; i++)
			if ((spr[i * 8] & 0x44) == 0x44)
				spr[i * 8] &= (uint16_t)~4;
	tecmo_spr_gaiden_draw(&s_gfxspr, spr, 0, 0, 0, VIS_W, s_sprbmp, VIS_W, VIS_H, VIS_Y0);
	for (int y = 0; y < VIS_H; y++) {   // the bitmap: pens 1024 + (data >> 1)
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint16_t *s = s_snap->bg + (y + VIS_Y0) * 512;
		for (int x = 0; x < VIS_W; x++)
			d[x] = (uint16_t)(1024 + (s[x] >> 1));
	}
	mix_sprites(0);
	for (int offs = 0; offs < 0x800; offs++) {
		const uint16_t attr = s_snap->color[offs];
		if (attr & 0x0008)
			continue;
		const uint32_t code = s_snap->video[offs] % s_gfxtile.count;
		if (!s_gfxtile.used[code])
			continue;
		const int sx = 16 * (offs % 64), sy = 8 * (offs / 64) - VIS_Y0;
		if (sx >= VIS_W || sy >= VIS_H || sy + 8 <= 0)
			continue;
		const uint16_t c0 = (uint16_t)(512 + ((attr & 0xf0) >> 4) * 16);
		const uint8_t *g = s_gfxtile.pix + code * 128;
		for (int j = 0; j < 8; j++) {
			const int y = sy + j;
			if (y < 0 || y >= VIS_H)
				continue;
			uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch + sx;
			for (int k = 0; k < 16; k++)
				if (g[j * 16 + k])
					d[k] = (uint16_t)(c0 + g[j * 16 + k]);
		}
	}
	mix_sprites(1);
}

// ---- init / frame ----
static void gp_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct gp_state, state_end));
	z80_init(&s_z80);
	z80_hook();
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void gp_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gfxtile);
	rbx_gfx_free(&s_gfxspr);
	free(s_sprbmp);
	s_sprbmp = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int gp_init(const rbx_game *g)
{
	uint32_t ts = 0, ss = 0, os = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss), *oki = rbx_region("oki", &os);
	if (!s_rom || s_rom_size < 0x100000 || !s_zrom || !tiles || !spr || !oki) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_sprbmp = calloc(VIS_W * VIS_H, sizeof(uint16_t));
	{	// tilelayout (16x8: two 8x8 halves), gfx_8x8x4_packed_msb
		static uint32_t xt[16], yt[8], x8[8], y8[8];
		for (int i = 0; i < 8; i++) {
			xt[i] = (uint32_t)(i * 4);
			xt[8 + i] = (uint32_t)(4 * 8 * 8 + i * 4);
			yt[i] = (uint32_t)(i * 4 * 8);
			x8[i] = (uint32_t)(i * 4);
			y8[i] = (uint32_t)(i * 32);
		}
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		const rbx_gfx_layout lt = { 16, 8, 4, pl, xt, yt, 16 * 8 * 4 };
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 32 * 8 };
		if (!t || !s_snap || !s_sprbmp || rbx_gfx_decode(&s_gfxtile, &lt, tiles, ts) ||
		    rbx_gfx_decode(&s_gfxspr, &l8, spr, ss)) {
			rbx_fail("%s: out of memory", g->set);
			gp_exit();
			return -1;
		}
	}
	rbx_ym_config yc;   // YM3812 4 MHz 1.0, OKI 0.50
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = YM_CLOCK;
	yc.gain[0] = 256;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		gp_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N)) {
		rbx_fail("%s: out of memory", g->set);
		gp_exit();
		return -1;
	}
	for (int i = 0; i < 32768; i++) {   // the bitmap's fixed colours (R bits 5-9, G 10-14, B 0-4)
		const unsigned r = (i >> 5) & 31, gg = (i >> 10) & 31, b = i & 31;
		rbx_video.palette[1024 + i] = (r << 3 | r >> 2) << 16 | (gg << 3 | gg >> 2) << 8 | (b << 3 | b >> 2);
	}
	oki_init(&s_oki, OKI_CLOCK, 1, oki, os, 128);
	static const char *const names[5] = { "IN0", "IN1", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x3fffff, s_rom, s_rom_size < 0x400000 ? s_rom_size : 0x400000, 1, 0);
	m68k_bus_map(0x700000, 0x703fff, t->ram[0], 0x4000, 1, 1);
	m68k_bus_map(0x708000, 0x70ffff, t->ram[1], 0x8000, 1, 1);
	m68k_bus_map(0x800000, 0x803fff, t->ram[2], 0x4000, 1, 1);
	m68k_bus_map(0x808000, 0x80ffff, t->ram[3], 0x8000, 1, 1);
	m68k_bus_map(0x880000, 0x880fff, t->spr, sizeof(t->spr), 1, 1);
	m68k_bus_map(0x900000, 0x900fff, t->color, sizeof(t->color), 1, 1);
	m68k_bus_map(0x904000, 0x904fff, t->video, sizeof(t->video), 1, 1);
	m68k_bus_map(0x980000, 0x9bffff, t->bg, sizeof(t->bg), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	gp_reset();
	return 0;
}

static void gp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// as MAME's screen (vblank time 0), a frame runs from one vblank (line 240) to the next
	for (int line = 0; line < LINES; line++) {
		m68k_execute(rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		sound_line();
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	rbx_video_wait_idle();
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->color, t->color, sizeof(t->color));
	memcpy(s_snap->video, t->video, sizeof(t->video));
	memcpy(s_snap->bg, t->bg, sizeof(t->bg));
	memcpy(s_snap->pal, t->pal, sizeof(t->pal));
	s_snap->frame = t->frame++;
	rbx_video_frame_done();
	m68k_bus_hold_irq(3);
}

static int gp_state(void *ctx, int load)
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
	z80 z = s_z80;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "galspnbl", t, (uint32_t)offsetof(struct gp_state, state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_z80 = z;
		z80_hook();
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int gp_save(void *ctx) { return gp_state(ctx, 0); }
static int gp_load(void *ctx) { return gp_state(ctx, 1); }
static int gp_supported(const char *machine) { return !strcmp(machine, "galspnbl"); }

const rbx_driver rbx_drv_galspnbl = { "Comad Gals Pinball", gp_init, gp_exit, gp_reset, gp_frame, gp_save, gp_load,
                                      gp_supported, gp_render, NULL };
