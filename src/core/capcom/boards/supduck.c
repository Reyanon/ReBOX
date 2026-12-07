/*  Comad Super Duck. Ported from MAME 0.289 src/mame/capcom/supduck.cpp (BSD-3-Clause, copyright-holders: David
    Haywood) and src/mame/capcom/tigeroad_spr.cpp (BSD-3-Clause, copyright-holders: Phil Stroffolino, David Haywood).
    A 68000 at 8 MHz (IRQ 2 at vblank, HOLD) with Tiger Road style video: two 4096x2048 maps of 32x32x4 tiles from RAM
    (paged scan), an 8x8x2 text layer, 16x16x4 sprites from a buffer copied at vblank. Sound: a Z80 at 2 MHz (IRQ while
    the latch is full) with an OKI M6295 at 1 MHz (the upper 128 KB banked). 256 x 224 at 59.64 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 8000000
#define Z80_CLOCK 2000000
#define OKI_CLOCK 1000000
#define LINES 262
#define VBL_LINE 240
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define FRAME_MHZ 59637u   // (6 MHz / 384 / 262)

static uint8_t *s_rom, *s_zrom;
static const uint8_t *s_okirom, *s_okibank;
static uint32_t s_rom_size, s_zrom_size, s_okirom_size, s_okibank_size;
static rbx_gfx s_gtx, s_gfg, s_gbg, s_gspr;
static int s_port_p, s_port_sys, s_port_dsw;
static z80 s_z80;
static okim6295_t s_oki;

static struct sd_state {
	uint16_t spr[0x1000];      // fe0000-fe1fff
	uint16_t sprbuf[0x1000];
	uint16_t text[0x800];      // fec000-fecfff
	uint16_t back[0x2000];     // ff0000-ff3fff
	uint16_t fore[0x2000];     // ff4000-ff7fff
	uint16_t pal[0x400];       // ff8000-ff87ff
	uint16_t wram[0x2000];     // ffc000-ffffff
	uint8_t zram[0x800];
	uint16_t scroll[4];
	int latch_pending;
	uint32_t irq_pending;
	uint8_t latch, okibank;
	uint64_t cpu_frac, z80_frac, oki_frac;
	unsigned long z_end;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t spr[0x1000], text[0x800], back[0x2000], fore[0x2000], pal[0x400];
	uint16_t scroll[4];
} *s_snap;

// ---- the main CPU ----
static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0xfe4000: return (uint16_t)rbx_port_read(s_port_p);
	case 0xfe4002: return (uint16_t)rbx_port_read(s_port_sys);
	case 0xfe4004: return (uint16_t)rbx_port_read(s_port_dsw);
	default: return 0;
	}
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0xfe8000 && a < 0xfe8008) {
		b.scroll[(a - 0xfe8000) >> 1] = data & mask;   // (scroll_w: data &= mem_mask)
		return;
	}
	if (a == 0xfe4002 && (mask & 0xff00)) {   // the sound latch (the upper byte)
		b.latch = (uint8_t)(data >> 8);
		b.latch_pending = 1;
	}
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v) { io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00); }
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x03ffff, s_rom, s_rom_size < 0x40000 ? s_rom_size : 0x40000, 1, 0);
	m68k_bus_map(0xfe0000, 0xfe1fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0xfec000, 0xfecfff, b.text, sizeof(b.text), 1, 1);
	m68k_bus_map(0xff0000, 0xff3fff, b.back, sizeof(b.back), 1, 1);
	m68k_bus_map(0xff4000, 0xff7fff, b.fore, sizeof(b.fore), 1, 1);
	m68k_bus_map(0xff8000, 0xff87ff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0xffc000, 0xffffff, b.wram, sizeof(b.wram), 1, 1);
}

// ---- sound ----
static uint8_t oki_rd(void *u, uint32_t a)
{
	(void)u;
	if (a < 0x20000)
		return a < s_okirom_size ? s_okirom[a] : 0;
	const uint32_t o = (uint32_t)b.okibank * 0x20000 + (a - 0x20000);
	return o < s_okibank_size ? s_okibank[o] : 0;
}

static uint8_t z_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0x8800)
		return b.zram[a - 0x8000];
	if (a == 0x9800)
		return oki_read(&s_oki);
	if (a == 0xa000) {
		b.latch_pending = 0;
		return b.latch;
	}
	return 0;
}
static void z_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		b.zram[a - 0x8000] = v;
	else if (a == 0x9000)
		b.okibank = v & 3;
	else if (a == 0x9800)
		oki_write(&s_oki, v);
}
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

static void z_hook(void)
{
	s_z80.read_byte = z_rd;
	s_z80.write_byte = z_wr;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_oki.read = oki_rd;
	s_oki.user = NULL;
}

// ---- video ----
// the paged 128 x 64 map of 32x32 tiles (tilemap_scan)
static inline uint32_t map_index(int col, int row)
{
	const int r = row ^ 0x3f;
	return (uint32_t)(((col >> 3) * 64 + (r & 7) * 8 + (col & 7)) & 0x3ff) + (uint32_t)(r >> 3) * 0x400;
}

static void draw_layer(uint16_t *bm, int pitch, const uint16_t *ram, const rbx_gfx *g, int sx0, int sy0, int base,
                       int opaque)
{
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + VIS_Y0 + sy0) & 2047;
		uint16_t *d = bm + y * pitch;
		int x = 0;
		while (x < VIS_W) {
			const int tx = (x + sx0) & 4095;
			const uint16_t data = ram[map_index(tx >> 5, ty >> 5)];
			uint32_t code = (uint32_t)(data & 0xff) | ((data & 0x4000) ? 0x100 : 0) | ((data & 0x8000) ? 0x200 : 0);
			if (code >= g->count)
				code %= g->count;
			const int fx = (data & 0x2000) != 0, fy = (data & 0x1000) != 0;
			const uint16_t c0 = (uint16_t)(base + ((data >> 8) & 0x0f) * 16);
			const uint8_t *row = g->pix + code * 1024 + (fy ? 31 - (ty & 31) : (ty & 31)) * 32;
			int px = tx & 31;
			for (; px < 32 && x < VIS_W; px++, x++) {
				const uint8_t p = row[fx ? 31 - px : px];
				if (opaque || p != 15)
					d[x] = (uint16_t)(c0 + p);
			}
		}
	}
}

static void sd_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // xRGBRRRRGGGGBBBB_bit4
		const uint16_t v = s_snap->pal[i];
		const uint32_t r = ((v >> 8) & 0x0f) | ((v >> 10) & 0x10), g = ((v >> 4) & 0x0f) | ((v >> 9) & 0x10);
		const uint32_t bl = (v & 0x0f) | ((v >> 8) & 0x10);
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (!s_gtx.count || !s_gfg.count || !s_gbg.count || !s_gspr.count)
		return;
	const uint16_t *sc = s_snap->scroll;
	draw_layer(bm, pitch, s_snap->back, &s_gbg, sc[0], -sc[1] - 256, 256, 1);
	draw_layer(bm, pitch, s_snap->fore, &s_gfg, sc[2], -sc[3] - 256, 0, 0);
	// sprites (tigeroad_spr_device::draw_sprites, rev_y): from the end, pen 15 transparent
	for (int o = 0x1000 - 4; o >= 0; o -= 4) {
		const uint16_t *s = s_snap->spr + o;
		uint32_t code = s[0];
		const uint16_t attr = s[1];
		int sy = (int)((s[2] & 0x1ff) ^ 0x100) - 0x100, sx = (int)((s[3] & 0x1ff) ^ 0x100) - 0x100;
		const int flipx = attr & 0x02, flipy = attr & 0x01;
		sy = 240 - sy - VIS_Y0;
		if (sx >= VIS_W || sx + 16 <= 0 || sy >= VIS_H || sy + 16 <= 0)
			continue;
		if (code >= s_gspr.count)
			code %= s_gspr.count;
		const uint16_t c0 = (uint16_t)(512 + ((attr >> 2) & 0x0f) * 16);
		const uint8_t *g = s_gspr.pix + code * 256;
		for (int j = 0; j < 16; j++) {
			const int yy = sy + j;
			if ((unsigned)yy >= VIS_H)
				continue;
			const uint8_t *src = g + (flipy ? 15 - j : j) * 16;
			uint16_t *d = bm + yy * pitch;
			for (int i = 0; i < 16; i++) {
				const int xx = sx + i;
				if ((unsigned)xx >= VIS_W)
					continue;
				const uint8_t p = src[flipx ? 15 - i : i];
				if (p != 15)
					d[xx] = (uint16_t)(c0 + p);
			}
		}
	}
	// text: 32 x 32 of 8x8x2, pen 3 transparent
	for (int y = 0; y < VIS_H; y++) {
		const int ty = y + VIS_Y0;
		uint16_t *d = bm + y * pitch;
		for (int col = 0; col < 32; col++) {
			const uint16_t data = s_snap->text[(ty >> 3) * 32 + col];
			const int attr = data >> 8;
			uint32_t code = (uint32_t)((data & 0xff) + ((attr & 0xc0) << 2) + ((attr & 0x20) << 5));
			if (code >= s_gtx.count)
				code %= s_gtx.count;
			const int ry = (attr & 0x10) ? 7 - (ty & 7) : (ty & 7);
			const uint8_t *row = s_gtx.pix + code * 64 + ry * 8;
			const uint16_t c0 = (uint16_t)(768 + (attr & 0x0f) * 4);
			for (int i = 0; i < 8; i++)
				if (row[i] != 3)
					d[col * 8 + i] = (uint16_t)(c0 + row[i]);
		}
	}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.sprbuf, sizeof(b.sprbuf));   // (the screen is drawn before the vblank copy)
	memcpy(s_snap->text, b.text, sizeof(b.text));
	memcpy(s_snap->back, b.back, sizeof(b.back));
	memcpy(s_snap->fore, b.fore, sizeof(b.fore));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	rbx_video_frame_done();
}

// ---- frame ----
static void sd_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {
			capture();
			memcpy(b.sprbuf, b.spr, sizeof(b.spr));   // (vblank_copy_rising)
			m68k_bus_hold_irq(2);
		}
		rbx_port_custom(s_port_sys, 0x400, line >= VBL_LINE || line < VIS_Y0 ? 0x400 : 0);
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		b.z_end += (unsigned long)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, b.z_end, &b.latch_pending, 0);   // (the latch's data_pending: a level)
		const int n = rbx_line_cycles(&b.oki_frac, s_oki.rate, FRAME_MHZ, LINES);
		for (int i = 0; i < n; i++)
			rbx_audio_put(oki_sample(&s_oki));
	}
}

static void sd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct sd_state, state_end));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_z80);
	s_z80.int_data = 0xff;
	oki_reset(&s_oki);
	z_hook();
}

static int sd_supported(const char *machine) { return !strcmp(machine, "supduck"); }

static void sd_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gtx);
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int sd_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct sd_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_okirom = rbx_region("oki", &s_okirom_size);
	s_okibank = rbx_region("okibank", &s_okibank_size);
	uint32_t cs = 0, fs = 0, bs = 0, ss = 0;
	const uint8_t *chars = rbx_region("chars", &cs), *fg = rbx_region("fgtiles", &fs), *bg = rbx_region("bgtiles", &bs);
	const uint8_t *spr = rbx_region("spritegen", &ss);
	if (!s_rom || !s_zrom || !s_okirom || !s_okibank || !chars || !fg || !bg || !spr || fs != bs) {
		rbx_fail("%s: ROM regions missing", g->set);
		sd_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		static const uint32_t cx[8] = { 0, 1, 2, 3, 8, 9, 10, 11 }, cy[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
		static const uint32_t cp[2] = { 4, 0 };   // vramlayout
		static const uint32_t sp[4] = { 0, 8, 16, 24 };   // tigeroad_spr 16x16x4
		static const uint32_t sx[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 512, 513, 514, 515, 516, 517, 518, 519 };
		uint32_t sy[16], tx[32], ty[32];
		for (int i = 0; i < 16; i++)
			sy[i] = (uint32_t)i * 32;
		static const uint32_t tg[8] = { 0, 8, 512, 520, 1024, 1032, 1536, 1544 };
		for (int i = 0; i < 32; i++) {
			tx[i] = tg[i >> 2] + (uint32_t)(i & 3);
			ty[i] = (uint32_t)i * 16;
		}
		const uint32_t h = fs / 2 * 8, tp[4] = { h + 4, h, 4, 0 };   // tile_layout
		const rbx_gfx_layout lc = { 8, 8, 2, cp, cx, cy, 128 }, lt = { 32, 32, 4, tp, tx, ty, 2048 };
		const rbx_gfx_layout ls = { 16, 16, 4, sp, sx, sy, 1024 };
		if (rbx_gfx_decode(&s_gtx, &lc, chars, cs) || rbx_gfx_decode(&s_gfg, &lt, fg, fs / 2)
		    || rbx_gfx_decode(&s_gbg, &lt, bg, bs / 2) || rbx_gfx_decode(&s_gspr, &ls, spr, ss)) {
			rbx_fail("%s: out of memory", g->set);
			sd_exit();
			return -1;
		}
	}
	s_port_p = rbx_port_find("P1_P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw = rbx_port_find("DSW");
	oki_init(&s_oki, OKI_CLOCK, 1, s_okirom, s_okirom_size, 256);   // (1.0)
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(s_oki.rate) || rbx_video_setup(VIS_W, VIS_H, 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		sd_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	sd_reset();
	return 0;
}

static int sd_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else {
		m68k_get_context(cpu);
		b.irq_pending = m68k_bus_irq_pending();
	}
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "supduck", &b, (uint32_t)offsetof(struct sd_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		s_z80 = z;
		z_hook();
		m68k_set_context(cpu);
		m68k_bus_irq_reset();
		m68k_bus_set_irq_pending(b.irq_pending);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int sd_save(void *ctx) { return sd_state(ctx, 0); }
static int sd_load(void *ctx) { return sd_state(ctx, 1); }

const rbx_driver rbx_drv_supduck = { "Comad Super Duck", sd_init, sd_exit, sd_reset, sd_frame, sd_save, sd_load,
                                     sd_supported, sd_render, NULL };
