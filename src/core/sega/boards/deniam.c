/*  Deniam-16 boards (Croquis, Logic Pro, Karian Cross, Logic Pro 2). Ported from MAME 0.289 src/mame/sega/deniam.cpp
    (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    A 68000 at 12.5 MHz (IRQ 4 asserted at vblank, cleared by a write); two 1024 x 512 layers of 8x8x3 tiles in four
    pages each out of 16 (bg opaque, fg), a 512 x 256 text layer, System 16 style run-length sprites read straight from
    the sprite ROM. deniam-16b: a Z80 at 6.25 MHz (NMI on the sound latch) with a YM3812 (its IRQ) and an OKI M6295 at
    1.04 MHz (two 256 KB banks). deniam-16c (logicpr2): the 68000 drives the YM3812 and the OKI itself.
    320 x 224 at 60 Hz.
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

#define CPU_CLOCK 12500000
#define Z80_CLOCK 6250000
#define YM_CLOCK (25000000 / 6)
#define OKI_CLOCK (25000000 / 24)
#define LINES 256
#define VIS_W 320
#define VIS_H 224
#define VIS_X 188   // (visarea 24*8-4 .. 64*8-5)
#define FRAME_MHZ 60000
#define PENS 2048
#define BLACK_PEN PENS

static uint8_t *s_rom, *s_zrom, *s_oki_rom, *s_sprrom;
static uint32_t s_rom_size, s_zrom_size, s_oki_size, s_sprrom_size;
static rbx_gfx s_tiles;
static int s_port_sys, s_port_p1, s_port_p2, s_port_dsw;
static int s_has_z80;   // deniam-16b
static int s_bgx_offs, s_bgy_offs, s_fgx_offs, s_fgy_offs;
static okim6295_t s_oki;
static z80 s_z80;
static int s_ym_irq;
static int32_t *s_mix, *s_okib;
static int s_mix_n, s_mix_cap;
static uint8_t *s_pri;   // (VIS_W * VIS_H, on the heap)

static struct dn_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t vram[0x10000 / 2];
	uint16_t text[0x1000 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t pal[0x1000 / 2];
	uint16_t coinctrl;
	uint8_t irq4, latch, latch_pending, okibank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t oki_frac;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t vram[0x8000];
	uint16_t text[0x800];
	uint16_t spr[0x400];
	uint16_t pal[0x800];
	uint16_t coinctrl;
} *s_snap;

// ---- the main CPU ----
static void latch_w(uint8_t v)
{
	b.latch = v;
	if (!b.latch_pending) {   // (data_pending: the NMI line asserted)
		b.latch_pending = 1;
		z80_gen_nmi(&s_z80);
	}
}

static uint16_t io_r16(uint32_t a)
{
	switch (a) {
	case 0xc40002: return b.coinctrl;
	case 0xc44000: return (uint16_t)(rbx_port_read(s_port_sys) & 0xff);   // (MAME reads the bits no field has as 0)
	case 0xc44002: return (uint16_t)(rbx_port_read(s_port_p1) & 0xff);
	case 0xc44004: return (uint16_t)(rbx_port_read(s_port_p2) & 0xff);
	case 0xc4400a: return (uint16_t)(rbx_port_read(s_port_dsw) & 0xff);
	case 0xc40000:
		return s_has_z80 ? 0 : (uint16_t)oki_read(&s_oki);   // (16c: the OKI at the odd byte)
	default: return 0;
	}
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	switch (a) {
	case 0xc40000:
		if (s_has_z80) {
			if (mask & 0xff00)
				latch_w((uint8_t)(data >> 8));
		} else if (mask & 0x00ff)
			oki_write(&s_oki, (uint8_t)data);
		break;
	case 0xc40002:
		b.coinctrl = (uint16_t)((b.coinctrl & ~mask) | (data & mask));
		break;
	case 0xc40004:
		b.irq4 = 0;
		m68k_bus_set_line(4, 0);
		break;
	case 0xc40006:
		if (!s_has_z80 && (mask & 0x00ff)) {
			b.okibank = (uint8_t)(data & 1);
			s_oki.bank = (uint32_t)b.okibank * 0x40000;
		}
		break;
	case 0xc40008: case 0xc4000a:
		if (!s_has_z80 && (mask & 0xff00))
			rbx_ym_write(0, (int)((a - 0xc40008) >> 1), (uint8_t)(data >> 8));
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
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size < 0x100000 ? s_rom_size : 0x100000, 1, 0);
	m68k_bus_map(0x400000, 0x40ffff, b.vram, sizeof(b.vram), 1, 1);
	m68k_bus_map(0x410000, 0x410fff, b.text, sizeof(b.text), 1, 1);
	m68k_bus_map(0x440000, 0x4407ff, b.spr, sizeof(b.spr), 0, 1);   // (write only)
	m68k_bus_map(0x840000, 0x840fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0xff0000, 0xffffff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- sound (deniam-16b) ----
static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0xf800)
		return b.zram[a - 0xf800];
	return a < s_zrom_size ? s_zrom[a] : 0xff;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf800)
		b.zram[a - 0xf800] = v;
}
static uint8_t z80_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x01:
		b.latch_pending = 0;
		return b.latch;
	case 0x05: return oki_read(&s_oki);
	default: return 0;
	}
}
static void z80_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x02: case 0x03: rbx_ym_write(0, port & 1, v); break;
	case 0x05: oki_write(&s_oki, v); break;
	case 0x07:
		b.okibank = (uint8_t)((v >> 6) & 1);
		s_oki.bank = (uint32_t)b.okibank * 0x40000;
		break;
	}
}
static void ym_irq(int state) { s_ym_irq = state; }

// ---- video ----
// bg (l 1, opaque, priority 1) / fg (l 0, pen 0 transparent, priority 2): 128 x 64 tiles in four pages of 64 x 32
static void draw_layer(int l, uint16_t *bm, int pitch)
{
	const uint16_t *text = s_snap->text;
	const int sxr = l ? 0xa4 / 2 : 0xa2 / 2, syr = l ? 0xa8 / 2 : 0xa6 / 2, pgr = l ? 0xac / 2 : 0xaa / 2;
	const int scrollx = (text[sxr] - (l ? s_bgx_offs : s_fgx_offs)) & 0x1ff;
	const int scrolly = ((text[syr] & 0xff) - (l ? s_bgy_offs : s_fgy_offs)) & 0xff;
	const uint16_t pg = text[pgr];
	const uint16_t *page[4];
	for (int i = 0; i < 4; i++)
		page[i] = s_snap->vram + ((pg >> (i * 4)) & 15) * 0x800;
	const uint8_t prio = l ? 1 : 2;
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + scrolly) & 511;
		const int row = ty >> 3;
		uint16_t *d = bm + y * pitch;
		uint8_t *pr = s_pri + y * VIS_W;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + VIS_X + scrollx) & 1023;
			const int col = tx >> 3;
			const uint16_t *pp = page[((col >> 6) & 1) | ((row >> 4) & 2)];
			const uint16_t attr = pp[(col & 0x3f) | ((row & 0x1f) << 6)];
			const uint32_t code = attr < s_tiles.count ? attr : attr % s_tiles.count;
			const uint16_t cb = (uint16_t)(((attr & 0x1fc0) >> 6) * 8);
			const uint8_t *p = s_tiles.pix + code * 64 + (ty & 7) * 8;
			int n = 8 - (tx & 7);
			if (n > VIS_W - x)
				n = VIS_W - x;
			if (l) {
				for (int i = 0, fx = tx & 7; i < n; i++, fx++) {
					d[x + i] = (uint16_t)(cb + p[fx]);
					pr[x + i] = 1;
				}
			} else if (s_tiles.used[code]) {
				for (int i = 0, fx = tx & 7; i < n; i++, fx++) {
					const uint8_t pix = p[fx];
					if (pix) {
						d[x + i] = (uint16_t)(cb + pix);
						pr[x + i] |= prio;
					}
				}
			}
			x += n;
		}
	}
}

static void draw_text(uint16_t *bm, int pitch)
{
	for (int y = 0; y < VIS_H; y++) {
		const uint16_t *row = s_snap->text + (y >> 3) * 64;
		uint16_t *d = bm + y * pitch;
		uint8_t *pr = s_pri + y * VIS_W;
		for (int x = 0; x < VIS_W;) {
			const int tx = x + VIS_X;
			const uint16_t attr = row[tx >> 3];
			uint32_t code = attr & 0xf1ff;
			if (code >= s_tiles.count)
				code %= s_tiles.count;
			int n = 8 - (tx & 7);
			if (n > VIS_W - x)
				n = VIS_W - x;
			if (s_tiles.used[code]) {
				const uint16_t cb = (uint16_t)(((attr & 0x0e00) >> 9) * 8);
				const uint8_t *p = s_tiles.pix + code * 64 + (y & 7) * 8;
				for (int i = 0, fx = tx & 7; i < n; i++, fx++) {
					const uint8_t pix = p[fx];
					if (pix) {
						d[x + i] = (uint16_t)(cb + pix);
						pr[x + i] |= 4;
					}
				}
			}
			x += n;
		}
	}
}

// one pixel of a sprite at absolute x (MAME: drawn where (priority & primask) == 0, the priority becomes 8 either way)
static inline void spr_pix(int x, uint16_t *d, uint8_t *pr, int primask, uint16_t pen)
{
	if (x >= VIS_X && x < VIS_X + VIS_W) {
		x -= VIS_X;
		if (!(pr[x] & primask))
			d[x] = pen;
		pr[x] = 8;
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	const uint16_t *spr = s_snap->spr;
	const uint32_t rmask = s_sprrom_size - 1;   // (0x400000)
	for (int offs = 0x400 - 8; offs >= 0; offs -= 8) {
		int sx = (spr[offs + 1] & 0x01ff) + 16 * 8 - 1;
		if (sx >= 512)
			sx -= 512;
		const int starty = spr[offs + 0] & 0xff;
		const int endy = spr[offs + 0] >> 8;
		if (endy <= starty)
			continue;
		const int width = spr[offs + 2] & 0x007f;
		const int flipx = spr[offs + 2] & 0x0100;
		if (flipx)
			sx++;
		const uint16_t color = (uint16_t)((0x40 + (spr[offs + 4] & 0x3f)) * 16);
		int primask = 8;
		switch (spr[offs + 4] & 0xc0) {
		case 0x00: primask |= 4 | 2 | 1; break;
		case 0x40: primask |= 4 | 2; break;
		case 0x80: primask |= 4; break;
		}
		const uint32_t start = spr[offs + 3] + ((uint32_t)(spr[offs + 4] & 0x1f00) << 8);
		uint32_t rom = 2 * start;
		for (int y = starty + 1; y <= endy; y++) {
			rom += 2 * (uint32_t)width;   // (the first line is skipped)
			if (y >= VIS_H)
				break;
			uint16_t *d = bm + y * pitch;
			uint8_t *pr = s_pri + y * VIS_W;
			int drawing = 0, x = 0;
			if (flipx) {
				for (int i = 0; i > -512; i--) {
					const uint8_t v = s_sprrom[(rom + (uint32_t)i) & rmask];
					if ((v & 0x0f) == 0x0f) {
						if (drawing)
							break;
						drawing = 1;
					} else {
						if (v & 0x0f)
							spr_pix(sx + x, d, pr, primask, (uint16_t)(color + (v & 0x0f)));
						x++;
					}
					if ((v & 0xf0) == 0xf0) {
						if (drawing)
							break;
						drawing = 1;
					} else {
						if (v & 0xf0)
							spr_pix(sx + x, d, pr, primask, (uint16_t)(color + (v >> 4)));
						x++;
					}
				}
			} else {
				for (int i = 0; i < 512; i++) {
					const uint8_t v = s_sprrom[(rom + (uint32_t)i) & rmask];
					if ((v & 0xf0) == 0xf0) {
						if (drawing)
							break;
						drawing = 1;
					} else {
						if (v & 0xf0)
							spr_pix(sx + x, d, pr, primask, (uint16_t)(color + (v >> 4)));
						x++;
					}
					if ((v & 0x0f) == 0x0f) {
						if (drawing)
							break;
						drawing = 1;
					} else {
						if (v & 0x0f)
							spr_pix(sx + x, d, pr, primask, (uint16_t)(color + (v & 0x0f)));
						x++;
					}
				}
			}
		}
	}
}

static void dn_render(void)
{
	for (int i = 0; i < PENS; i++) {   // xBGRBBBBGGGGRRRR_bit0
		const uint32_t v = s_snap->pal[i];
		const uint32_t r = ((v << 1) & 0x1e) | ((v >> 12) & 1);
		const uint32_t g = ((v >> 3) & 0x1e) | ((v >> 13) & 1);
		const uint32_t bl = ((v >> 7) & 0x1e) | ((v >> 14) & 1);
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	rbx_video.palette[BLACK_PEN] = 0;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (!(s_snap->coinctrl & 0x20)) {   // (display disabled: black)
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < VIS_W; x++)
				bm[y * pitch + x] = BLACK_PEN;
		return;
	}
	if (!s_tiles.count)
		return;
	draw_layer(1, bm, pitch);
	draw_layer(0, bm, pitch);
	draw_text(bm, pitch);
	draw_sprites(bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->text, b.text, sizeof(b.text));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	s_snap->coinctrl = b.coinctrl;
	rbx_video_frame_done();
}

// ---- frame ----
static void dn_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint32_t rate = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank_capture();
			b.irq4 = 1;
			m68k_bus_set_line(4, 1);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		if (s_has_z80) {
			const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
			z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		}
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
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

static void z80_hook(void)
{
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
}

static void dn_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_z80);
	z80_hook();
	s_ym_irq = 0;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_oki.bank = 0;
	s_mix_n = 0;
}

static int dn_supported(const char *machine)
{
	return !strcmp(machine, "deniam16b:logicpro") || !strcmp(machine, "deniam16b:karianx")
	    || !strcmp(machine, "deniam16c:logicpro");
}

static void dn_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_tiles);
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

static int dn_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct dn_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_has_z80 = !strncmp(g->machine, "deniam16b", 9);
	const int karianx = strstr(g->machine, ":karianx") != NULL;
	s_bgx_offs = karianx ? 0x10d : 0x00d;
	s_bgy_offs = karianx ? 0x080 : 0x000;
	s_fgx_offs = karianx ? 0x109 : 0x009;
	s_fgy_offs = karianx ? 0x080 : 0x000;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = s_has_z80 ? rbx_region("audiocpu", &s_zrom_size) : NULL;
	s_oki_rom = rbx_region("oki", &s_oki_size);
	s_sprrom = rbx_region("spritegfx", &s_sprrom_size);
	uint32_t csize = 0;
	const uint8_t *chars = rbx_region("chars", &csize);
	if (!s_rom || (s_has_z80 && !s_zrom) || !s_oki_rom || !s_sprrom || !chars || s_sprrom_size != 0x400000) {
		rbx_fail("%s: ROM regions missing", g->set);
		dn_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		static const uint32_t xo[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, yo[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		const uint32_t q = csize / 3 * 8;
		const uint32_t pl[3] = { q * 2, q, 0 };   // gfx_8x8x3_planar
		const rbx_gfx_layout l = { 8, 8, 3, pl, xo, yo, 64 };
		if (rbx_gfx_decode(&s_tiles, &l, chars, csize / 3)) {
			rbx_fail("%s: out of memory", g->set);
			dn_exit();
			return -1;
		}
	}
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw = rbx_port_find("DSW");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = YM_CLOCK;
	yc.gain[0] = 154;   // (0.60)
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		dn_exit();
		return -1;
	}
	oki_init(&s_oki, OKI_CLOCK, 1, s_oki_rom, s_oki_size, 256);   // (1.0)
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_pri = (uint8_t *)calloc(VIS_W * VIS_H, 1);
	if (!s_mix || !s_okib || !s_snap || !s_pri || rbx_audio_setup(rbx_ym_rate(0))
	    || rbx_video_setup(VIS_W, VIS_H, PENS + 1)) {
		rbx_fail("%s: out of memory", g->set);
		dn_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	dn_reset();
	return 0;
}

static int dn_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "deniam", &b, (uint32_t)offsetof(struct dn_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_state_io(ctx, "ymirq", &s_ym_irq, sizeof(s_ym_irq));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		s_z80 = z;
		z80_hook();
		s_oki.bank = (uint32_t)b.okibank * 0x40000;
		m68k_set_context(cpu);
		m68k_bus_irq_reset();
		m68k_bus_set_line(4, b.irq4);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int dn_save(void *ctx) { return dn_state(ctx, 0); }
static int dn_load(void *ctx) { return dn_state(ctx, 1); }

const rbx_driver rbx_drv_deniam = { "Deniam 16", dn_init, dn_exit, dn_reset, dn_frame, dn_save, dn_load,
                                    dn_supported, dn_render, NULL };
