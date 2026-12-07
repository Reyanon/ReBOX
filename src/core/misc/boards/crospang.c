/*  F2 System "bootleg Tumble Pop" boards (Cross Pang, Heuk Sun Baek Sa, Bestri, Pitapat Puzzle). Ported from MAME 0.289
    src/mame/f32/crospang.cpp (BSD-3-Clause, copyright-holders: Pierpaolo Prazzoli, David Haywood) and
    src/mame/shared/decospr.cpp (src/core/video/decospr.c).
    A 68000 at 7.16 MHz (Pitapat: 14.32 MHz; IRQ 6 at vblank); two 512 x 512 layers of 16x16x4 tiles (four tile bank
    registers), a bootleg DECO 52 sprite chip (16x16x4). Sound: a Z80 at 3.58 MHz with a YM3812 (its IRQ) and an OKI
    M6295 at 0.89 MHz; the sound latch is read by the Z80 without an interrupt. 320 x 240 at 60 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decospr.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { M_CROSPANG, M_BESTRI, M_BESTRIA, M_PITAPAT, M_PITAPATA, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "crospang", "bestri", "bestria", "pitapat", "pitapata" };

#define Z80_CLOCK 3579545
#define LINES 262
#define VIS_W 320
#define VIS_H 240
#define FRAME_MHZ 60000

static int s_m;
static uint32_t s_cpu_clock, s_ram_base;
static uint8_t *s_rom, *s_zrom, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_oki_size;
static rbx_gfx s_tiles, s_sprites;
static decospr_t s_spr;
static int s_port_in, s_port_coin, s_port_dsw;
static okim6295_t s_oki;
static z80 s_z80;
static int s_ym_irq;
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;

static struct cp_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t pal[0x600 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t vram[2][0x800 / 2];   // fg, bg
	int32_t scrollx[2], scrolly[2];   // fg, bg (MAME's tilemap scroll values)
	uint8_t tilebank[4], tilebankselect;
	uint8_t latch;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t pal[0x300];
	uint16_t spr[0x400];
	uint16_t vram[2][0x400];
	int32_t scrollx[2], scrolly[2];
	uint8_t tilebank[4];
} *s_snap;

// ---- the main CPU ----
static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0x280000: return (uint16_t)rbx_port_read(s_port_in);
	case 0x280002: return (uint16_t)rbx_port_read(s_port_coin);
	case 0x280004: return (uint16_t)rbx_port_read(s_port_dsw);
	default: return 0;
	}
}

// the scroll registers of each map (0: fg y, 1: bg x, 2: bg y, 3: fg x; the Bestri ones scrambled)
static void scroll_w(int which, uint16_t data)
{
	const int d = data;
	switch (which) {
	case 0: b.scrolly[0] = d + 8; break;
	case 1: b.scrollx[1] = d + 4; break;
	case 2: b.scrolly[1] = d + 8; break;
	case 3: b.scrollx[0] = d; break;
	case 4: b.scrolly[1] = -((d & 0x3ff) ^ 0x0155) + 7; break;   // bestri_bg_scrolly_w
	case 5: b.scrolly[0] = -((d & 0x3ff) ^ 0x00ab) + 7; break;   // bestri_fg_scrolly_w
	case 6: b.scrollx[0] = ((d & 0x3ff) ^ 0x1e1) - 1; break;     // bestri_fg_scrollx_w
	case 7: b.scrollx[1] = ((d & 0x3ff) ^ 0x3c1) + 3; break;     // bestri_bg_scrollx_w
	}
}

static int scroll_reg(uint32_t a)
{
	switch (s_m) {
	case M_CROSPANG: case M_PITAPAT:
		switch (a) { case 0x100002: return 0; case 0x100004: return 1; case 0x100006: return 2; case 0x100008: return 3; }
		break;
	case M_PITAPATA:
		switch (a) { case 0x100002: return 3; case 0x100004: return 0; case 0x100006: return 1; case 0x100008: return 2; }
		break;
	case M_BESTRI:
		switch (a) { case 0x100004: return 6; case 0x100006: return 5; case 0x10000a: return 4; case 0x10000c: return 7; }
		break;
	case M_BESTRIA:
		switch (a) { case 0x100006: return 6; case 0x100008: return 5; case 0x10000a: return 7; case 0x10000c: return 4; }
		break;
	}
	return -1;
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a == 0x100000) {
		b.tilebankselect = (uint8_t)((data >> 8) & 3);
		return;
	}
	if (a == 0x10000e) {
		b.tilebank[b.tilebankselect] = (uint8_t)(data >> 8);
		return;
	}
	if (a == 0x270000) {
		if (mask & 0x00ff)
			b.latch = (uint8_t)data;
		return;
	}
	const int r = scroll_reg(a);
	if (r >= 0)
		scroll_w(r, data);
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v)
{
	// (a byte write: MAME hands the 16-bit handlers the byte on both halves of the data bus)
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
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size < 0x100000 ? s_rom_size : 0x100000, 1, 0);
	m68k_bus_map(0x120000, 0x1207ff, b.vram[0], sizeof(b.vram[0]), 1, 1);
	m68k_bus_map(0x122000, 0x1227ff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	m68k_bus_map(0x200000, 0x2005ff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x210000, 0x2107ff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(s_ram_base, s_ram_base + 0xffff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- sound ----
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (a < 0xc800)
		return b.zram[a - 0xc000];
	return 0xff;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800)
		b.zram[a - 0xc000] = v;
}
static uint8_t z80_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x00: case 0x01: return rbx_ym_read(0, port & 1);
	case 0x02: return oki_read(&s_oki);
	case 0x06: return b.latch;
	default: return 0xff;
	}
}
static void z80_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x00: case 0x01: rbx_ym_write(0, port & 1, v); break;
	case 0x02: oki_write(&s_oki, v); break;
	}
}
static void ym_irq(int state) { s_ym_irq = state; }

// ---- video ----
static void draw_layer(int l, uint16_t *bm, int pitch)   // l: 0 fg (pen 0 transparent, colours 0x10+), 1 bg (opaque, 0x20+)
{
	if (!s_tiles.count)
		return;
	const uint16_t *vram = s_snap->vram[l];
	const int cb = l ? 0x20 : 0x10;
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + s_snap->scrolly[l]) & 511;
		const uint16_t *row = vram + (ty >> 4) * 32;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + s_snap->scrollx[l]) & 511;
			const uint16_t data = row[tx >> 4];
			const uint32_t code = rbx_wrap((uint32_t)(data & 0x3ff) + ((uint32_t)s_snap->tilebank[(data >> 10) & 3] << 10),
			                               s_tiles.count);
			const uint16_t pb = (uint16_t)((cb + ((data >> 12) & 0x0f)) * 16);
			const uint8_t *p = s_tiles.pix + code * 256 + (ty & 15) * 16;
			int n = 16 - (tx & 15);
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int i = 0, fx = tx & 15; i < n; i++, fx++) {
				const uint8_t pix = p[fx];
				if (l || pix)
					d[x + i] = (uint16_t)(pb + pix);
			}
			x += n;
		}
	}
}

static void cp_render(void)
{
	for (int i = 0; i < 0x300; i++) {   // xRGB 555
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = (v >> 10) & 31, g = (v >> 5) & 31, bl = v & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	draw_layer(1, bm, pitch);
	draw_layer(0, bm, pitch);
	decospr_t spr = s_spr;
	decospr_draw(&spr, s_snap->spr, 0x400, bm, NULL, pitch, VIS_W, VIS_H, 0, 1, 0);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->scrollx, b.scrollx, sizeof(b.scrollx));
	memcpy(s_snap->scrolly, b.scrolly, sizeof(b.scrolly));
	memcpy(s_snap->tilebank, b.tilebank, sizeof(b.tilebank));
	rbx_video_frame_done();
}

// ---- frame ----
static void cp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint32_t rate = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank_capture();
			m68k_bus_hold_irq(6);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, s_cpu_clock, FRAME_MHZ, LINES));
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

static void cp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int i = 0; i < 4; i++)
		b.tilebank[i] = (uint8_t)i;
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
static int cp_supported(const char *machine) { return machine_of(machine) >= 0; }

static void cp_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int cp_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct cp_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	static const uint32_t ram_base[M_COUNT] = { 0x320000, 0x3a0000, 0x340000, 0x300000, 0x300000 };
	s_ram_base = ram_base[s_m];
	s_cpu_clock = (s_m == M_PITAPAT || s_m == M_PITAPATA) ? 14318181 : 14318181 / 2;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	uint32_t tsize = 0, ssize = 0;
	const uint8_t *tiles = rbx_region("tiles", &tsize), *spr = rbx_region("sprites", &ssize);
	if (!s_rom || !s_zrom || !s_oki_rom || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		cp_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		uint32_t xa[16], xs[16], yy[16];
		for (int i = 0; i < 8; i++) {
			xa[i] = (uint32_t)i;              // tlayout_alt: { STEP8(0,1), STEP8(8*2*16,1) }
			xa[8 + i] = (uint32_t)(256 + i);
			xs[i] = (uint32_t)(256 + i);      // tlayout: { STEP8(8*2*16,1), STEP8(0,1) }
			xs[8 + i] = (uint32_t)i;
		}
		for (int i = 0; i < 16; i++)
			yy[i] = (uint32_t)(i * 16);
		const uint32_t th = tsize / 2 * 8, sh = ssize / 2 * 8;
		const uint32_t tp[4] = { 8, 0, th + 8, th };
		const uint32_t sp[4] = { sh + 8, sh, 8, 0 };
		const rbx_gfx_layout lt = { 16, 16, 4, tp, xa, yy, 64 * 8 };
		const rbx_gfx_layout ls = { 16, 16, 4, sp, xs, yy, 64 * 8 };
		if (rbx_gfx_decode(&s_tiles, &lt, tiles, tsize / 2) || rbx_gfx_decode(&s_sprites, &ls, spr, ssize / 2)) {
			rbx_fail("%s: out of memory", g->set);
			cp_exit();
			return -1;
		}
	}
	memset(&s_spr, 0, sizeof(s_spr));
	s_spr.gfx = &s_sprites;
	s_spr.bootleg = 1;
	s_spr.x_offset = 5;
	s_spr.y_offset = 7;
	s_spr.color_base = 0;
	s_port_in = rbx_port_find("P1_P2");
	s_port_coin = rbx_port_find("COIN");
	s_port_dsw = rbx_port_find("DSW");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = Z80_CLOCK;
	yc.gain[0] = 256;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		cp_exit();
		return -1;
	}
	oki_init(&s_oki, 14318181 / 16, 1, s_oki_rom, s_oki_size, 256);
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_okib || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x300)) {
		rbx_fail("%s: out of memory", g->set);
		cp_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	cp_reset();
	return 0;
}

static int cp_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "crospang", &b, (uint32_t)offsetof(struct cp_state, state_end));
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
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int cp_save(void *ctx) { return cp_state(ctx, 0); }
static int cp_load(void *ctx) { return cp_state(ctx, 1); }

const rbx_driver rbx_drv_crospang = { "F2 System Cross Pang", cp_init, cp_exit, cp_reset, cp_frame, cp_save, cp_load,
                                      cp_supported, cp_render, NULL };
