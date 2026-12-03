/*  Yun Sung 16-bit boards (Magic Bubble, Paparazzi, Shocking, Bomb Kick). Ported from MAME 0.289
    src/mame/yunsung/yunsun16.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    A 68000 at 16 MHz (IRQ 2 held from vblank until acknowledged); two 1024 x 1024 layers of 16x16x8 tiles laid out
    in pages of 16 x 16 tiles (columns of 16), their order from a register; 512 sprites 16x16x4 (pen 15 transparent)
    with a priority mask from the same register. Sound: Magic Bubble a Z80 at 4 MHz with a YM3812 and an OKI (an NMI with
    each command), the others an OKI on the main CPU with 128 KB banks.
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

enum { Y_MAGICBUB, Y_SHOCKING, Y_COUNT };
static const char *const s_mnames[Y_COUNT] = { "magicbub", "shocking" };

#define CPU_CLOCK 16000000
#define LINES 260
#define FPS_MHZ 60096   // (8 MHz / 512 / 260)
#define VIS_H 224

static int s_m, s_vis_x0, s_vis_w;
static uint8_t *s_rom, *s_zrom, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_oki_size;
static rbx_gfx s_tiles, s_sprites;
static int s_port_in, s_port_sys, s_port_dsw1, s_port_dsw2;
static okim6295_t s_oki;
static z80 s_z80;
static int s_ym_irq;
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;
static uint32_t s_out_rate;

static struct yunsun16_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];      // 0xff0000
	uint16_t pal[0x4000 / 2];
	uint16_t vram[2][0x4000 / 2];
	uint16_t spr[0x1000 / 2];
	uint16_t scroll[2][2];          // (layer 0 at 0x800114, layer 1 at 0x80010c)
	uint16_t priority;
	uint8_t latch, okibank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, ym_frac, out_frac;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t pal[0x2000];
	uint16_t vram[2][0x2000];
	uint16_t spr[0x800];
	uint16_t scroll[2][2];
	uint16_t priority;
} *s_snap;
static uint8_t *s_pri;

// ---- the main CPU ----
static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0x800000: return (uint16_t)rbx_port_read(s_port_in);
	case 0x800018: return (uint16_t)rbx_port_read(s_port_sys);
	case 0x80001a: return (uint16_t)rbx_port_read(s_port_dsw1);
	case 0x80001c: return (uint16_t)rbx_port_read(s_port_dsw2);
	case 0x80010c: return b.scroll[1][0];
	case 0x80010e: return b.scroll[1][1];
	case 0x800114: return b.scroll[0][0];
	case 0x800116: return b.scroll[0][1];
	case 0x800154: return b.priority;
	case 0x800188: return s_m == Y_SHOCKING ? (uint16_t)(0xff00 | oki_read(&s_oki)) : 0xffff;
	}
	return 0xffff;
}

static void set16(uint16_t *r, uint16_t data, uint16_t mask) { *r = (uint16_t)((*r & ~mask) | (data & mask)); }

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	switch (a) {
	case 0x80010c: set16(&b.scroll[1][0], data, mask); return;
	case 0x80010e: set16(&b.scroll[1][1], data, mask); return;
	case 0x800114: set16(&b.scroll[0][0], data, mask); return;
	case 0x800116: set16(&b.scroll[0][1], data, mask); return;
	case 0x800154: set16(&b.priority, data, mask); return;
	case 0x8001fe:   // (the even byte: the interrupt acknowledged)
		if (mask & 0xff00)
			m68k_bus_set_line(2, 0);
		return;
	case 0x800180:   // (Shocking: the odd byte, the OKI bank)
		if (s_m == Y_SHOCKING && (mask & 0x00ff))
			b.okibank = (uint8_t)(data & 3);
		return;
	case 0x800188:   // (the odd byte: Magic Bubble's sound command, the others' OKI)
		if (!(mask & 0x00ff))
			return;
		if (s_m == Y_SHOCKING)
			oki_write(&s_oki, (uint8_t)data);
		else if ((uint8_t)data != 0x3a) {
			b.latch = (uint8_t)data;
			z80_gen_nmi(&s_z80);
		}
		return;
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
	m68k_bus_map(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
	m68k_bus_map(0x900000, 0x903fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x908000, 0x90bfff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	m68k_bus_map(0x90c000, 0x90ffff, b.vram[0], sizeof(b.vram[0]), 1, 1);
	m68k_bus_map(0x910000, 0x910fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0xff0000, 0xffffff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- sound ----
static uint8_t oki_read_bank(void *user, uint32_t a)
{
	(void)user;
	const uint32_t o = a < 0x20000 ? a : (uint32_t)b.okibank * 0x20000 + (a - 0x20000);
	return o < s_oki_size ? s_oki_rom[o] : 0;
}
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xe000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (a < 0xe800)
		return b.zram[a - 0xe000];
	return 0xff;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000 && a < 0xe800)
		b.zram[a - 0xe000] = v;
}
static uint8_t z80_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x10: case 0x11: return rbx_ym_read(0, port & 1);
	case 0x18: return b.latch;
	case 0x1c: return oki_read(&s_oki);
	default: return 0xff;
	}
}
static void z80_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x10: case 0x11: rbx_ym_write(0, port & 1, v); break;
	case 0x1c: oki_write(&s_oki, v); break;
	}
}
static void ym_irq(int state) { s_ym_irq = state; }

// ---- video ----
static inline int wrapn(int v, int n) { return v < 0 ? n - 1 - (-v - 1) % n : v % n; }

// a layer (MAME tilemap: scrolldx / dy, pen 0xff transparent unless opaque) with its priority value
static void draw_layer(int l, int opaque, uint8_t prival, uint16_t *bm, int pitch)
{
	if (!s_tiles.count)
		return;
	const int dx = l == 0 ? -0x34 : -0x38, dy = -0x10;
	const int scx = s_snap->scroll[l][0], scy = s_snap->scroll[l][1];
	const uint16_t *vram = s_snap->vram[l];
	for (int y = 0; y < VIS_H; y++) {
		const int ty = wrapn(y - dy + scy, 1024);
		const int row = ty >> 4;
		uint16_t *d = bm + y * pitch;
		uint8_t *pr = s_pri + y * pitch;
		for (int x = 0; x < s_vis_w; x++) {
			const int tx = wrapn(x + s_vis_x0 - dx + scx, 1024);
			const int col = tx >> 4;
			const int idx = ((row & 0x30) << 6) | ((col & 0x3f) << 4) | (row & 0xf);
			const uint16_t code = vram[2 * idx], attr = vram[2 * idx + 1];
			const int fx = (attr & 0x20) ? 15 - (tx & 15) : (tx & 15);
			const uint8_t pix = s_tiles.pix[rbx_wrap(code, s_tiles.count) * 256 + (ty & 15) * 16 + fx];
			if (opaque || pix != 0xff) {
				d[x] = (uint16_t)(0x1000 + (attr & 0xf) * 256 + pix);
				pr[x] = prival;
			}
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	if (!s_sprites.count)
		return;
	const int pri = s_snap->priority & 3;
	const uint32_t pmask = pri == 1 ? 0xe : pri == 2 ? 0xc : 0;
	const uint16_t *ram = s_snap->spr;
	for (int offs = 0x800 - 4; offs >= 0; offs -= 4) {   // (MAME pdrawgfx: the first drawn stays on top)
		const int x = (int)ram[offs] - 0x40 - s_vis_x0, y = (int)ram[offs + 1] - 0x0f;
		const uint32_t code = rbx_wrap(ram[offs + 2], s_sprites.count);
		const int attr = ram[offs + 3], flipx = attr & 0x20, flipy = attr & 0x40;
		const uint16_t cb = (uint16_t)((attr & 0x1f) * 16);
		const uint8_t *g = s_sprites.pix + code * 256;
		for (int yy = 0; yy < 16; yy++) {
			const int py = y + yy;
			if (py < 0 || py >= VIS_H)
				continue;
			const uint8_t *r = g + (flipy ? 15 - yy : yy) * 16;
			uint16_t *d = bm + py * pitch;
			uint8_t *pr = s_pri + py * pitch;
			for (int xx = 0; xx < 16; xx++) {
				const int px = x + xx;
				if (px < 0 || px >= s_vis_w)
					continue;
				const uint8_t c = r[flipx ? 15 - xx : xx];
				if (c == 15)
					continue;
				if (!((1u << pr[px]) & (pmask | 0x80000000u)))
					d[px] = (uint16_t)(cb + c);
				pr[px] = 31;
			}
		}
	}
}

static void ys_render(void)
{
	for (int i = 0; i < 0x2000; i++) {   // xRGB 555
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = (v >> 10) & 31, g = (v >> 5) & 31, bl = v & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	memset(s_pri, 0, (size_t)pitch * VIS_H);
	const int order = s_snap->priority & 0x0c;
	if (order == 4 || order == 8) {
		const int back = order == 4 ? 0 : 1;
		draw_layer(back, 1, 0, bm, pitch);
		draw_layer(back, 0, 1, bm, pitch);
		draw_layer(back ^ 1, 0, 2, bm, pitch);
	} else
		for (int y = 0; y < VIS_H; y++)
			memset(bm + y * pitch, 0, sizeof(uint16_t) * (size_t)s_vis_w);
	draw_sprites(bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	s_snap->priority = b.priority;
	rbx_video_frame_done();
}

// ---- frame ----
static void ys_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank_capture();
			m68k_bus_set_line(2, 1);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
		int k;
		if (s_m == Y_MAGICBUB) {
			const int zc = rbx_line_cycles(&b.z80_frac, 4000000, FPS_MHZ, LINES);
			z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
			const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 4000000, FPS_MHZ, LINES);
			k = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		} else
			k = rbx_line_cycles(&b.out_frac, s_out_rate, FPS_MHZ, LINES);
		if (k > s_mix_cap - s_mix_n)
			k = s_mix_cap - s_mix_n;
		for (int i = 0; i < k; i++) {   // (the OKI held to the output's samples)
			b.oki_frac += s_oki.rate;
			while (b.oki_frac >= s_out_rate) {
				b.oki_frac -= s_out_rate;
				b.oki_cur = oki_sample(&s_oki);
			}
			s_okib[s_mix_n + i] = b.oki_cur;
		}
		s_mix_n += k;
	}
	if (s_m == Y_MAGICBUB)
		rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i] + s_okib[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void ys_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	if (s_m == Y_MAGICBUB) {
		z80_init(&s_z80);
		s_z80.read_byte = z80_read;
		s_z80.write_byte = z80_write;
		s_z80.port_in = z80_in;
		s_z80.port_out = z80_out;
		s_ym_irq = 0;
		rbx_ym_reset(0);
	}
	oki_reset(&s_oki);
	s_mix_n = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < Y_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int ys_supported(const char *machine) { return machine_of(machine) >= 0; }

static void ys_exit(void)
{
	rbx_video_wait_idle();
	if (s_m == Y_MAGICBUB)
		rbx_ym_exit(0);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int ys_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct yunsun16_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_vis_x0 = s_m == Y_MAGICBUB ? 0x20 : 0;
	s_vis_w = s_m == Y_MAGICBUB ? 0x140 : 0x17c;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	uint32_t tsize = 0, ssize = 0;
	const uint8_t *tiles = rbx_region("tiles", &tsize), *spr = rbx_region("sprites", &ssize);
	if (!s_rom || !s_oki_rom || !tiles || !spr || (s_m == Y_MAGICBUB && !s_zrom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{   // layout_16x16x8, layout_16x16x4 (RGN_FRAC(1,4) planes)
		const uint32_t tp[8] = { 6 * 8, 4 * 8, 2 * 8, 0 * 8, 7 * 8, 5 * 8, 3 * 8, 1 * 8 };
		uint32_t tx[16], ty[16], sx[16], sy[16];
		for (int i = 0; i < 8; i++) {
			tx[i] = (uint32_t)i;
			tx[8 + i] = (uint32_t)(64 + i);
		}
		for (int i = 0; i < 16; i++) {
			ty[i] = (uint32_t)(i * 128);
			sx[i] = (uint32_t)i;
			sy[i] = (uint32_t)(i * 16);
		}
		const uint32_t q = ssize / 4 * 8;
		const uint32_t sp[4] = { q * 3, q, q * 2, 0 };
		const rbx_gfx_layout lt = { 16, 16, 8, tp, tx, ty, 16 * 16 * 8 };
		const rbx_gfx_layout ls = { 16, 16, 4, sp, sx, sy, 16 * 16 };
		if (rbx_gfx_decode(&s_tiles, &lt, tiles, tsize) || rbx_gfx_decode(&s_sprites, &ls, spr, ssize / 4)) {
			rbx_fail("%s: out of memory", g->set);
			ys_exit();
			return -1;
		}
	}
	s_port_in = rbx_port_find("INPUTS");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	if (s_m == Y_MAGICBUB) {
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM3812;
		yc.clock = 4000000;
		yc.gain[0] = 205;   // (0.80)
		yc.irq = ym_irq;
		if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
			rbx_fail("%s: out of memory", g->set);
			ys_exit();
			return -1;
		}
		s_out_rate = rbx_ym_rate(0);
		oki_init(&s_oki, 1000000, 1, s_oki_rom, s_oki_size, 205);
	} else {
		oki_init(&s_oki, 1000000, 1, s_oki_rom, s_oki_size, 256);
		s_oki.read = oki_read_bank;
		s_oki.user = NULL;
		s_out_rate = s_oki.rate;
	}
	s_mix_cap = (int)(s_out_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_okib || !s_snap || rbx_audio_setup(s_out_rate) || rbx_video_setup(s_vis_w, VIS_H, 0x2000)) {
		rbx_fail("%s: out of memory", g->set);
		ys_exit();
		return -1;
	}
	s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1);
	if (!s_pri) {
		rbx_fail("%s: out of memory", g->set);
		ys_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	ys_reset();
	return 0;
}

static int ys_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "yunsun16", &b, (uint32_t)offsetof(struct yunsun16_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	if (s_m == Y_MAGICBUB) {
		z80 z = s_z80;
		rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
		rc |= rbx_state_io(ctx, "ymirq", &s_ym_irq, sizeof(s_ym_irq));
		rc |= rbx_ym_state(0, ctx, load);
		if (!rc && load) {
			z.read_byte = z80_read;
			z.write_byte = z80_write;
			z.port_in = z80_in;
			z.port_out = z80_out;
			s_z80 = z;
		}
	}
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int ys_save(void *ctx) { return ys_state(ctx, 0); }
static int ys_load(void *ctx) { return ys_state(ctx, 1); }

const rbx_driver rbx_drv_yunsun16 = { "Yun Sung 16", ys_init, ys_exit, ys_reset, ys_frame, ys_save, ys_load,
                                      ys_supported, ys_render, NULL };
