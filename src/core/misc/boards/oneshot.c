/*  Promat VISYS board (One Shot One Kill, Mad Donna, Komo Como). Ported from MAME 0.289 src/mame/misc/oneshot.cpp
    (BSD-3-Clause, copyright-holders: David Haywood, Paul Priest).
    A 68000 at 12 MHz (IRQ 4 at vblank); three 512 x 512 layers of 16x16x8 tiles and 8x8x8 sprite blocks from one
    graphics ROM. Sound: a Z80 at 3.375 MHz with a YM3812 (its IRQ; only a timer) and an OKI M6295 at 1.25 MHz (four
    256 KB banks); the sound latch is read by the Z80 without an interrupt. 320 x 240 at 56 Hz. One Shot One Kill:
    two light guns.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { M_MADDONNA, M_KOMOCOMO, M_ONESHOT, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "maddonna", "komocomo", "oneshot" };

#define CPU_CLOCK 12000000
#define Z80_CLOCK (27000000 / 8)
#define LINES 512
#define VBL_LINE 69        // (MAME: the first vblank 0.135 frames after the start, measured)
#define VIS_W 320
#define VIS_H 240
#define FRAME_MHZ 56000
#define PAL_BLACK 0x400    // (MAME's black pen past the palette)

static int s_m;
static uint8_t *s_rom, *s_zrom, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_oki_size;
static rbx_gfx s_gfx;      // 8x8x8 blocks; a 16x16 tile n is blocks 4n (top left), 4n+1, 4n+2, 4n+3 (bottom right)
static uint32_t s_tiles16;
static int s_port_dsw1, s_port_dsw2, s_port_credits, s_port_p1, s_port_p2;
static okim6295_t s_oki;
static z80 s_z80;
static int s_ym_irq;
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;

static struct os_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000 / 2];
	uint16_t pal[0x800 / 2];
	uint16_t spr[0x1000 / 2];
	uint16_t vram[3][0x1000 / 2];   // mid, fg, bg
	uint16_t scroll[8];
	uint8_t latch, bank;
	uint8_t zram[0x800];
	uint16_t gun_x[2], gun_y[2];
	uint8_t gun_x_shift, wobble[2];
	int16_t gun_raw[2][2];
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t pal[0x400];
	uint16_t spr[0x800];
	uint16_t vram[3][0x800];
	uint16_t scroll[8];
} *s_snap;

// ---- the main CPU ----
static uint16_t port8(int p) { return (uint16_t)(rbx_port_read(p) & 0xff); }   // (MAME reads the bits no field has as 0)

static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0x190002: return b.latch;
	case 0x19c020: {
		const uint16_t d = port8(s_port_dsw1);
		if (s_m == M_ONESHOT) {   // in0_word_r: the DIP's gun X shift
			static const uint8_t sh[4] = { 35, 30, 40, 50 };
			b.gun_x_shift = sh[(d >> 2) & 3];
		}
		return d;
	}
	case 0x19c024: return port8(s_port_dsw2);
	case 0x19c02c: return port8(s_port_credits);
	case 0x19c030: return port8(s_port_p1);
	case 0x19c034: return port8(s_port_p2);
	}
	if (s_m == M_ONESHOT)
		switch (a) {
		case 0x190026: b.wobble[0] ^= 1; return (uint16_t)(b.gun_x[0] ^ b.wobble[0]);   // (shots must move to register)
		case 0x19002e: b.wobble[1] ^= 1; return (uint16_t)(b.gun_x[1] ^ b.wobble[1]);
		case 0x190036: return b.gun_y[0];
		case 0x19003e: return b.gun_y[1];
		}
	return 0;
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0x188000 && a < 0x188010) {
		uint16_t *r = &b.scroll[(a - 0x188000) >> 1];
		*r = (uint16_t)((*r & ~mask) | (data & mask));
		return;
	}
	if (!(mask & 0x00ff))
		return;
	switch (a) {
	case 0x190010: b.latch = (uint8_t)data; break;
	case 0x190018:   // soundbank_w
		b.bank = (uint8_t)((data & 3) ^ 3);
		s_oki.bank = (uint32_t)b.bank * 0x40000;
		break;
	}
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
		io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), 0x00ff);
	else
		io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x03ffff, s_rom, s_rom_size < 0x40000 ? s_rom_size : 0x40000, 1, 0);
	m68k_bus_map(0x080000, 0x087fff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x0c0000, 0x0c07ff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x120000, 0x120fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x180000, 0x180fff, b.vram[0], sizeof(b.vram[0]), 1, 1);
	m68k_bus_map(0x181000, 0x181fff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	m68k_bus_map(0x182000, 0x182fff, b.vram[2], sizeof(b.vram[2]), 1, 1);
}

// ---- sound ----
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (a == 0x8000)
		return b.latch;
	if (a < 0x8800)
		return b.zram[a - 0x8000];
	if (a == 0xe000 || a == 0xe001)
		return rbx_ym_read(0, a & 1);
	if (a == 0xe010)
		return oki_read(&s_oki);
	return 0;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a == 0x8000)
		b.latch = v;
	else if (a < 0x8800 && a > 0x8000)
		b.zram[a - 0x8000] = v;
	else if (a == 0xe000 || a == 0xe001)
		rbx_ym_write(0, a & 1, v);
	else if (a == 0xe010)
		oki_write(&s_oki, v);
}
static uint8_t z80_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z80_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }
static void ym_irq(int state) { s_ym_irq = state; }

// ---- video ----
// layer l (0 mid, 1 fg, 2 bg) with pen 0 transparent, colour bank cb (x 256)
static void draw_layer(int l, int cb, int sx, int sy, uint16_t *bm, int pitch)
{
	if (!s_tiles16)
		return;
	const uint16_t *vram = s_snap->vram[l];
	const uint16_t pb = (uint16_t)(cb * 256);
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + sy) & 511;
		const uint16_t *row = vram + (ty >> 4) * 64;
		const int sub = (ty & 8) ? 2 : 0;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & 511;
			const uint32_t code = rbx_wrap(row[(tx >> 4) * 2 + 1], s_tiles16);
			int n = 8 - (tx & 7);
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint8_t *p = s_gfx.pix + (code * 4 + sub + ((tx >> 3) & 1)) * 64 + (ty & 7) * 8 + (tx & 7);
			for (int i = 0; i < n; i++) {
				const uint8_t pix = p[i];
				if (pix)
					d[x + i] = (uint16_t)(pb + pix);
			}
			x += n;
		}
	}
}

static void draw_block(uint32_t code, int sx, int sy, uint16_t *bm, int pitch)
{
	if (sx <= -8 || sx >= VIS_W || sy <= -8 || sy >= VIS_H)
		return;
	const uint8_t *p = s_gfx.pix + rbx_wrap(code, s_gfx.count) * 64;
	for (int y = 0; y < 8; y++) {
		const int py = sy + y;
		if (py < 0 || py >= VIS_H)
			continue;
		uint16_t *d = bm + py * pitch;
		const uint8_t *s = p + y * 8;
		for (int x = 0; x < 8; x++) {
			const int px = sx + x;
			if (px >= 0 && px < VIS_W && s[x])
				d[px] = (uint16_t)(0x100 + s[x]);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	if (!s_gfx.count)
		return;
	const uint16_t *src = s_snap->spr;
	for (int i = 0; i < 0x800; i += 4) {
		const uint16_t attr = src[i];
		if (attr & 1)   // end of sprites
			break;
		if (!(attr & 0x8000))
			continue;
		const uint32_t num = src[i + 1];
		const int xsize = (src[i + 2] & 0x0f) + 1, ysize = (src[i + 3] & 0x0f) + 1;
		const int xpos = ((src[i + 2] & 0xff80) >> 7) - 8, ypos = ((src[i + 3] & 0xff80) >> 7) - 6;
		for (int bx = 0; bx < xsize; bx++)
			for (int by = 0; by < ysize; by++) {
				const uint32_t c = num + (uint32_t)(by * xsize + bx);
				draw_block(c, xpos + bx * 8, ypos + by * 8, bm, pitch);
				draw_block(c, xpos + bx * 8 - 0x200, ypos + by * 8, bm, pitch);
			}
	}
}

static void os_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // xBGR 555
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = v & 31, g = (v >> 5) & 31, bl = (v >> 10) & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	rbx_video.palette[PAL_BLACK] = 0;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = PAL_BLACK;
	const int my = s_snap->scroll[1];
	switch (s_m) {
	case M_ONESHOT:
		draw_layer(2, 0, 0, 0, bm, pitch);
		draw_layer(0, 2, (int)s_snap->scroll[0] - 0x1f5, my, bm, pitch);
		draw_sprites(bm, pitch);
		draw_layer(1, 3, 0, 0, bm, pitch);
		break;
	case M_MADDONNA:
		draw_layer(0, 2, 0, my, bm, pitch);
		draw_layer(1, 3, 0, 0, bm, pitch);
		draw_layer(2, 0, 0, 0, bm, pitch);
		draw_sprites(bm, pitch);
		break;
	default:   // komocomo
		draw_layer(2, 0, 0, 0, bm, pitch);
		draw_layer(0, 2, 0, my, bm, pitch);
		draw_layer(1, 3, 0, 0, bm, pitch);
		draw_sprites(bm, pitch);
		break;
	}
}

// draw_crosshairs: the guns' coordinates as the game reads them (computed at the screen update)
static void gun_update(void)
{
	for (int p = 0; p < 2; p++) {
		const uint32_t x = (uint32_t)(b.gun_raw[p][0] & 0xff) * 320 / 256;
		const uint32_t y = (uint32_t)(b.gun_raw[p][1] & 0xff) * 240 / 256;
		b.gun_x[p] = (uint16_t)(x + b.gun_x_shift);
		b.gun_y[p] = (uint16_t)y;
	}
	b.gun_y[0] = b.gun_y[0] >= 0x0a ? (uint16_t)(b.gun_y[0] - 0x0a) : 0;
	b.gun_x[1] = b.gun_x[1] >= 0x0a ? (uint16_t)(b.gun_x[1] - 0x0a) : 0;   // (MAME: player 2's x, not y)
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	rbx_video_frame_done();
	if (s_m == M_ONESHOT)
		gun_update();
}

// ---- frame ----
static void os_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	if (s_m == M_ONESHOT)
		for (int p = 0; p < 2; p++)
			for (int a = 0; a < 2; a++) {
				const int t = a ? RBX_IPT_LIGHTGUN_Y : RBX_IPT_LIGHTGUN_X;
				int v;
				if (!rbx_gun_abs(p + 1, t, &v))   // (the frontend's aim, else its moves)
					v = b.gun_raw[p][a] + rbx_analog(p + 1, t);
				b.gun_raw[p][a] = (int16_t)(v < 0 ? 0 : v > 255 ? 255 : v);
			}
	const uint32_t rate = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {
			vblank_capture();
			m68k_bus_hold_irq(4);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		int k = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (k > s_mix_cap - s_mix_n)
			k = s_mix_cap - s_mix_n;
		for (int i = 0; i < k; i++) {   // (the OKI held to the YM3812's samples)
			b.oki_frac += s_oki.rate;
			while (b.oki_frac >= rate) {
				b.oki_frac -= rate;
				b.oki_cur = oki_sample(&s_oki);
			}
			s_okib[s_mix_n + i] = b.oki_cur;
		}
		s_mix_n += k;
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i] + s_okib[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void os_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int p = 0; p < 2; p++)
		b.gun_raw[p][0] = b.gun_raw[p][1] = 0x80;
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_z80);
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
	s_ym_irq = 0;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_oki.bank = 0;
	s_mix_n = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int os_supported(const char *machine) { return machine_of(machine) >= 0; }

static void os_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_gfx);
	s_tiles16 = 0;
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int os_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct os_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	uint32_t gsize = 0;
	const uint8_t *gfx = rbx_region("sprites", &gsize);
	if (!s_rom || !s_zrom || !s_oki_rom || !gfx) {
		rbx_fail("%s: ROM regions missing", g->set);
		os_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		// oneshot8x8_layout: 8 planes RGN_FRAC(n,8), x STEP8(0,1), y STEP8(0,8)
		uint32_t pl[8], xx[8], yy[8];
		const uint32_t frac = gsize / 8 * 8;
		for (int i = 0; i < 8; i++) {
			pl[i] = frac * (uint32_t)i;
			xx[i] = (uint32_t)i;
			yy[i] = (uint32_t)(i * 8);
		}
		const rbx_gfx_layout l8 = { 8, 8, 8, pl, xx, yy, 8 * 8 };
		if (rbx_gfx_decode(&s_gfx, &l8, gfx, gsize / 8)) {
			rbx_fail("%s: out of memory", g->set);
			os_exit();
			return -1;
		}
		s_tiles16 = s_gfx.count / 4;
	}
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_credits = rbx_port_find("CREDITS");
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = Z80_CLOCK;
	yc.gain[0] = 256;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		os_exit();
		return -1;
	}
	oki_init(&s_oki, 5000000 / 4, 0, s_oki_rom, s_oki_size, 256);
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_okib || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x401)) {
		rbx_fail("%s: out of memory", g->set);
		os_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	os_reset();
	return 0;
}

static int os_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "oneshot", &b, (uint32_t)offsetof(struct os_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_state_io(ctx, "ymirq", &s_ym_irq, sizeof(s_ym_irq));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = z80_read;
		z.write_byte = z80_write;
		z.port_in = z80_in;
		z.port_out = z80_out;
		s_z80 = z;
		s_oki.bank = (uint32_t)b.bank * 0x40000;
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int os_save(void *ctx) { return os_state(ctx, 0); }
static int os_load(void *ctx) { return os_state(ctx, 1); }

const rbx_driver rbx_drv_oneshot = { "Promat VISYS", os_init, os_exit, os_reset, os_frame, os_save, os_load,
                                     os_supported, os_render, NULL };
