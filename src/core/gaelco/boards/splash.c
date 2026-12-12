/*  Gaelco Splash! / Painted Lady and Microhard The Return of Lady Frog. Ported from MAME 0.289
    src/mame/gaelco/splash.cpp and splash_v.cpp (BSD-3-Clause, copyright-holders: Manuel Abadia, David Haywood).
    A 68000 at 12 MHz (IRQ 6 held at vblank): a 512x256 8bpp bitmap, a 16x16 tile layer, sprites and an 8x8 tile layer
    (2048 colours xRGB 555). Splash: a Z80 at 3.75 MHz (IRQ from the sound latch, NMI at 3840 Hz) with a YM3812 and an
    MSM5205 at 384 kHz (1/48); Lady Frog: a Z80 at 3 MHz with banked ROM (NMI from the latch, IRQs from the YM2203 and
    the vblank as RST vectors) and a YM2203, the bitmap's colours scrambled by a mode register.
    (Rebus, Funny Strip, Puck People and Ring & Ball, not working in MAME, are not here.)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/msm5205.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 12000000
#define LINES 512
#define VIS_X0 16
#define VIS_Y0 16
#define VIS_W 368
#define VIS_H 240
#define VBL_LINE 256

static int s_frog, s_attr2_shift;
static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size, s_snd_clock, s_frame_mhz;
static rbx_gfx s_gfx8, s_gfx16;
static z80 s_z80;
static msm5205_t s_msm;
static int s_port[4];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct sp_state {
	uint16_t pixel[0x20000];   // 0x800000 - 0x83ffff
	uint16_t vram[0x1000];     // 0x880000 - 0x881fff (the layers, the scroll registers at 0xc00, work RAM)
	uint16_t pal[0x800];       // 0x8c0000
	uint16_t spr[0x800];       // 0x900000 (Lady Frog: 0xd00000)
	uint16_t ram[0x2000];      // 0xffc000
	uint16_t xram[0x400];      // 0x408000 (Lady Frog)
	uint16_t bitmap_mode, ret;
	uint8_t zram[0x1000];
	uint8_t latch, latch_pending, adpcm_data, bank;
	int zirq, vblank_irq, ym_irq;
	uint32_t msm_acc, nmi_acc;
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint8_t state_end;
} *t;

static struct { uint16_t pixel[0x20000], vram[0x1000], pal[0x800], spr[0x800], mode; } *s_snap;

// ---- sound ----
static void frog_irq(void)
{
	const int irq = (t->ym_irq ? 0x08 : 0) | (t->vblank_irq ? 0x18 : 0);
	t->zirq = irq != 0;
	s_z80.int_data = (uint8_t)(0xc7 | irq);
}
static void ym_irq(int state)
{
	t->ym_irq = state;
	frog_irq();
}
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (s_frog) {
		if (a < 0x7000) return s_zrom[a];
		if (a < 0x8000) return t->zram[a - 0x7000];
		const uint32_t o = 0x10000u + t->bank * 0x8000u + (a - 0x8000u);
		return o < s_zrom_size ? s_zrom[o] : 0xff;
	}
	if (a < 0xd800) return s_zrom[a];
	if (a == 0xe800) {   // (the generic latch: its read clears the data pending, the IRQ line)
		t->latch_pending = 0;
		t->zirq = 0;
		return t->latch;
	}
	if (a == 0xf000 || a == 0xf001) return rbx_ym_read(0, a & 1);
	if (a >= 0xf800) return t->zram[a - 0xf800];
	return 0;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_frog) {
		if (a >= 0x7000 && a < 0x8000)
			t->zram[a - 0x7000] = v;
		return;
	}
	if (a == 0xd800)
		t->adpcm_data = v;
	else if (a == 0xe000)
		msm5205_reset_w(&s_msm, !(v & 1));
	else if (a == 0xf000 || a == 0xf001)
		rbx_ym_write(0, a & 1, v);
	else if (a >= 0xf800)
		t->zram[a - 0xf800] = v;
}
static uint8_t z80_in(z80 *z, uint8_t p)
{
	(void)z;
	if (!s_frog) return 0xff;
	if (p == 0x10 || p == 0x11) return rbx_ym_read(0, p & 1);
	if (p >= 0x20 && p <= 0x23) return 0xff;
	if (p == 0x70) return t->latch;
	return 0;
}
static void z80_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (!s_frog) return;
	if (p == 0x10 || p == 0x11) rbx_ym_write(0, p & 1, v);
	else if (p == 0x31) t->bank = v & 0x0f;
	else if (p == 0x37) {
		t->vblank_irq = 0;
		frog_irq();
	} else if (p == 0x40)
		t->latch_pending = 0;   // (acknowledge_w)
}
static void z80_hook(void)
{
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
	s_z80.userdata = NULL;
}
static void msm_vck(void)
{
	msm5205_data_w(&s_msm, (uint8_t)(t->adpcm_data >> 4));
	t->adpcm_data = (uint8_t)((t->adpcm_data << 4) & 0xf0);
}

static void sound_line(void)
{
	const int cycles = rbx_line_cycles(&t->z80_frac, s_snd_clock, s_frame_mhz, LINES);
	if (!s_frog) {   // (nmi_line_pulse at 60 * 64 Hz from the start)
		t->nmi_acc += 3840u * 1000u;
		if (t->nmi_acc >= s_frame_mhz * LINES) {
			t->nmi_acc -= s_frame_mhz * LINES;
			z80_gen_nmi(&s_z80);
		}
	}
	z80_run(&s_z80, s_z80.cyc + (unsigned long)cycles, &t->zirq, 0);
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ym_frac, s_snd_clock, s_frame_mhz, LINES);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	if (!s_frog) {
		const uint32_t yr = rbx_ym_rate(0);
		for (int i = 0; i < n; i++) {   // (the MSM5205 at the YM3812's samples, 0.80)
			t->msm_acc += 384000;
			const uint32_t k = t->msm_acc / yr;
			t->msm_acc -= k * yr;
			msm5205_advance(&s_msm, k);
			s_mix[s_mix_n + i] += msm5205_output(&s_msm) * 4 / 5;
		}
	}
	s_mix_n += n;
}

// ---- main CPU ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0x840000 && a < 0x840008)
		return (uint16_t)rbx_port_read(s_port[(a - 0x840000) >> 1]);
	if (s_frog && a == 0xa00000) {
		t->ret ^= 0x100;
		return t->ret;
	}
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void main_write8(uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	if (a == 0x84000f) {   // the sound latch
		t->latch = v;
		if (s_frog) {
			if (!t->latch_pending)
				z80_gen_nmi(&s_z80);
		} else
			t->zirq = 1;
		t->latch_pending = 1;
	} else if (s_frog && (a & ~1u) == 0xe00000)
		t->bitmap_mode = (uint16_t)(a & 1 ? (t->bitmap_mode & 0xff00) | v : (t->bitmap_mode & 0x00ff) | v << 8);
}
static void main_write16(uint32_t a, uint16_t v)
{
	a &= 0xfffffe;
	if (a == 0x84000e)
		main_write8(a + 1, (uint8_t)v);
	else if (s_frog && a == 0xe00000)
		t->bitmap_mode = v;
}

// ---- video ----
static uint8_t frog_color(uint8_t c, uint16_t mode)
{
	int swaps = 0, x = 0;
	switch (mode) {
	case 0x0000: x = 0x7f; break;
	case 0x0100: swaps = 1; break;
	case 0x0200: x = 0x55; break;
	case 0x0300: swaps = 2; x = 0x7f; break;
	case 0x0400: swaps = 3; break;
	case 0x0500: swaps = 4; break;
	case 0x0600: swaps = 5; x = 0x7f; break;
	case 0x0700: swaps = 6; x = 0x55; break;
	}
	static const uint8_t sw[6][7] = {   // bitswap<8>(c, 7, these): source bits of bits 6..0
		{ 0, 1, 2, 3, 4, 5, 6 }, { 4, 6, 5, 1, 0, 3, 2 }, { 3, 2, 1, 0, 6, 5, 4 },
		{ 6, 4, 2, 0, 5, 3, 1 }, { 0, 6, 5, 4, 3, 2, 1 }, { 4, 3, 2, 1, 0, 6, 5 } };
	if (swaps) {
		uint8_t r = c & 0x80;
		for (int i = 0; i < 7; i++)
			r |= (uint8_t)(((c >> sw[swaps - 1][i]) & 1) << (6 - i));
		c = r;
	}
	return (uint8_t)(c ^ x);
}

static void sp_render(void)
{
	for (int i = 0; i < 0x800; i++) {   // xRGB_555
		const unsigned p = s_snap->pal[i], r = (p >> 10) & 31, g = (p >> 5) & 31, b = p & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint8_t lut[256];
	for (int c = 0; c < 256; c++)
		lut[c] = s_frog ? frog_color((uint8_t)c, s_snap->mode) : (uint8_t)c;
	const uint16_t *vr = s_snap->vram;
	const int sy0 = vr[0xc00], sy1 = vr[0xc01];
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int sy = y + VIS_Y0;
		const uint16_t *px = s_snap->pixel + ((sy & 0xff) << 9);
		for (int x = 0; x < VIS_W; x++)
			d[x] = (uint16_t)(0x300 + lut[px[(x + VIS_X0 + 9) & 0x1ff] & 0xff]);
		const int ty = (sy + sy1) & 511;   // the 16x16 layer (32x32), no x scroll; a tile's pixels at a time
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + VIS_X0) & 511;
			const uint16_t e = vr[0x800 + (ty >> 4) * 32 + (tx >> 4)];
			const int attr = e >> 8, code8 = e & 0xff;
			const uint32_t code = ((uint32_t)(code8 >> 2) + ((0x30u + (attr & 0x0f)) << 6)) % s_gfx16.count;
			const int fx = (code8 >> 1) & 1, fy = code8 & 1;
			const uint8_t *row = s_gfx16.pix + code * 256 + (fy ? 15 - (ty & 15) : (ty & 15)) * 16;
			const uint16_t c0 = (uint16_t)(((attr & 0xf0) >> 4) * 16);
			int k = tx & 15, n = 16 - k;
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int i = 0; i < n; i++, k++) {
				const uint8_t p = row[fx ? 15 - k : k];
				if (p)
					d[x + i] = (uint16_t)(c0 + p);
			}
			x += n;
		}
	}
	for (int i = 0x400 - 4; i >= 0; i -= 4) {   // the sprites
		const uint16_t *s = s_snap->spr;
		int sx = s[i + 2] & 0xff;
		const int sy = (240 - (s[i + 1] & 0xff)) & 0xff, attr = s[i + 3] & 0xff, attr2 = s[i + 0x400] >> s_attr2_shift;
		const uint32_t number = ((uint32_t)(s[i] & 0xff) + ((uint32_t)(attr & 0xf) << 8)) % s_gfx16.count;
		if (attr2 & 0x80)
			sx += 256;
		if (!s_gfx16.used[number])
			continue;
		const int fx = (attr >> 6) & 1, fy = (attr >> 7) & 1, x0 = sx - 8 - VIS_X0, y0 = sy - VIS_Y0;
		const uint16_t c0 = (uint16_t)((0x10 + (attr2 & 0x0f)) * 16);
		const uint8_t *g = s_gfx16.pix + number * 256;
		for (int j = 0; j < 16; j++) {
			const int yy = y0 + j;
			if (yy < 0 || yy >= VIS_H)
				continue;
			uint16_t *d = rbx_video.bitmap + yy * rbx_video.pitch;
			const uint8_t *r = g + (fy ? 15 - j : j) * 16;
			for (int k = 0; k < 16; k++) {
				const int xx = x0 + k;
				const uint8_t p = r[fx ? 15 - k : k];
				if (p && xx >= 0 && xx < VIS_W)
					d[xx] = (uint16_t)(c0 + p);
			}
		}
	}
	for (int y = 0; y < VIS_H; y++) {   // the 8x8 layer (64x32), x scroll 4
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int ty = (y + VIS_Y0 + sy0) & 255;
		for (int x = 0; x < VIS_W;) {   // (a tile's pixels at a time)
			const int tx = (x + VIS_X0 + 4) & 511;
			const uint16_t e = vr[(ty >> 3) * 64 + (tx >> 3)];
			const int attr = e >> 8;
			const uint32_t code = ((uint32_t)(e & 0xff) + ((0x20u + (attr & 0x0f)) << 8)) % s_gfx8.count;
			const uint8_t *row = s_gfx8.pix + code * 64 + (ty & 7) * 8;
			const uint16_t c0 = (uint16_t)(((attr & 0xf0) >> 4) * 16);
			int k = tx & 7, n = 8 - k;
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int i = 0; i < n; i++, k++) {
				const uint8_t p = row[k];
				if (p)
					d[x + i] = (uint16_t)(c0 + p);
			}
			x += n;
		}
	}
}

// ---- init / frame ----
static void sp_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct sp_state, state_end));
	t->ret = 0x100;
	z80_init(&s_z80);
	z80_hook();
	s_z80.int_data = 0xff;
	rbx_ym_reset(0);
	msm5205_reset(&s_msm);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void sp_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gfx8);
	rbx_gfx_free(&s_gfx16);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int sp_supported(const char *machine)
{
	return !strcmp(machine, "splash:splash") || !strcmp(machine, "splash:splash10") ||
	       !strcmp(machine, "roldfrog:roldfrog");
}

static int sp_init(const rbx_game *g)
{
	uint32_t gs = 0;
	s_frog = !strncmp(g->machine, "roldfrog", 8);
	s_attr2_shift = !strcmp(g->machine, "splash:splash10") ? 0 : 8;
	s_snd_clock = s_frog ? 3000000 : 3750000;
	s_frame_mhz = s_frog ? 60000 : 58000;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *gfx = rbx_region("gfx", &gs);
	if (!s_rom || s_rom_size < 0x400000 || !s_zrom || s_zrom_size < 0x10000 || !gfx || gs < 0x80000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	{	// tilelayout8, tilelayout16: four planes of 0x20000 bytes
		static const uint32_t pl[4] = { 0, 0x20000 * 8, 0x40000 * 8, 0x60000 * 8 };
		static uint32_t x8[8], y8[8], x16[16], y16[16];
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)i;
			y8[i] = (uint32_t)(i * 8);
			x16[i] = (uint32_t)i;
			x16[8 + i] = (uint32_t)(16 * 8 + i);
		}
		for (int i = 0; i < 16; i++)
			y16[i] = (uint32_t)(i * 8);
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 8 * 8 }, l16 = { 16, 16, 4, pl, x16, y16, 32 * 8 };
		if (!t || !s_snap || rbx_gfx_decode(&s_gfx8, &l8, gfx, 0x20000) || rbx_gfx_decode(&s_gfx16, &l16, gfx, 0x20000)) {
			rbx_fail("%s: out of memory", g->set);
			sp_exit();
			return -1;
		}
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	if (s_frog) {   // YM2203 3 MHz: SSG 0.20 each, FM 1.0
		yc.type = RBX_YM2203;
		yc.clock = 3000000;
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 51;
		yc.gain[3] = 256;
		yc.irq = ym_irq;
	} else {   // YM3812 3.75 MHz 0.80
		yc.type = RBX_YM3812;
		yc.clock = 3750000;
		yc.gain[0] = 205;
	}
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		sp_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		sp_exit();
		return -1;
	}
	msm5205_init(&s_msm, 384000, MSM5205_S48_4B, msm_vck);
	static const char *const names[4] = { "DSW1", "DSW2", "P1", "P2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, s_frog ? 0x407fff : 0x3fffff, s_rom, s_frog ? 0x408000 : 0x400000, 1, 0);
	if (s_frog)
		m68k_bus_map(0x408000, 0x4087ff, t->xram, 0x800, 1, 1);
	m68k_bus_map(0x800000, 0x83ffff, t->pixel, sizeof(t->pixel), 1, 1);
	m68k_bus_map(0x880000, 0x881fff, t->vram, sizeof(t->vram), 1, 1);
	m68k_bus_map(0x8c0000, 0x8c0fff, t->pal, sizeof(t->pal), 1, 1);
	m68k_bus_map(s_frog ? 0xd00000 : 0x900000, s_frog ? 0xd00fff : 0x900fff, t->spr, sizeof(t->spr), 1, 1);
	m68k_bus_map(0xffc000, 0xffffff, t->ram, sizeof(t->ram), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	sp_reset();
	return 0;
}

static void sp_frame(void)
{
	rbx_audio.frame_mhz = s_frame_mhz;
	// as MAME's screen, a frame runs from one vblank (line 256 of 512) to the next
	for (int line = 0; line < LINES; line++) {
		m68k_execute(rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, s_frame_mhz, LINES));
		sound_line();
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	rbx_video_wait_idle();
	memcpy(s_snap->pixel, t->pixel, sizeof(t->pixel));
	memcpy(s_snap->vram, t->vram, sizeof(t->vram));
	memcpy(s_snap->pal, t->pal, sizeof(t->pal));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	s_snap->mode = t->bitmap_mode;
	rbx_video_frame_done();
	m68k_bus_hold_irq(6);
	if (s_frog) {   // (roldfrog_interrupt)
		t->vblank_irq = 1;
		frog_irq();
	}
}

static int sp_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "splash", t, (uint32_t)offsetof(struct sp_state, state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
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
static int sp_save(void *ctx) { return sp_state(ctx, 0); }
static int sp_load(void *ctx) { return sp_state(ctx, 1); }

const rbx_driver rbx_drv_splash = { "Gaelco Splash", sp_init, sp_exit, sp_reset, sp_frame, sp_save, sp_load,
                                    sp_supported, sp_render, NULL };
