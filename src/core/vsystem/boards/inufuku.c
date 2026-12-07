/*  Video System 3 On 3 Dunk Madness (the Sukusuku Inufuku board). Ported from MAME 0.289 src/mame/vsystem/inufuku.cpp
    and vsystem_spr.cpp (BSD-3-Clause, copyright-holders: Takahiro Nogi, David Haywood).
    A 68000 at 16 MHz (IRQ 1 at the vblank); two 8x8 8bpp tile layers of 64x64 tiles (the background with an optional
    scroll for each line from the raster RAM, the text above it), the VS9108 sprites (16x16 4bpp through the cell table,
    the attribute RAM buffered at the vblank, three priorities against the text) and a palette of 4096 xGBR 555.
    A Z80 at 8 MHz with a YM2610 (latch on the NMI), a 93C46 EEPROM. (The quiz game of the board is not offered.)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../machine/eeprom93c46.h"
#include "../../video/decoband.h"
#include "../video/vsystem_gfx.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 16000000
#define Z80_CLOCK 8000000
#define YM_CLOCK 8000000
#define FPS_MHZ 60000
#define LINES 256
#define VIS_W 320
#define VIS_H 224
#define PAL_N 4097   // + the black pen
#define BLACK 4096
#define BANDS 8
#define MAX_OPS 40000

static uint8_t *s_rom, *s_zrom, *s_bgt, *s_txt, *s_spr;
static uint32_t s_rom_size, s_zrom_size, s_bgt_count, s_txt_count, s_spr_count;   // (tile counts, powers of two)
static uint8_t *s_spr_use;   // a sprite tile has a pen other than 15
static int s_ports[6];
static z80 s_z80;
static int s_zirq;
static const uint8_t *s_zmap[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static eeprom93c46_t s_eeprom;
static char s_nv_path[256];
static uint8_t *s_pri;   // the priority bitmap (VIS_W x VIS_H)

// ---- the state (saved) ----
static struct inufuku_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];         // 0xfd0000-0xfdffff
	uint16_t vram[0x8000];        // 0x400000-0x40ffff: bg 0x0000, text 0x1000, the rest RAM
	uint16_t pal[0x1000];         // 0x300000-0x301fff
	uint16_t raster[0x100];       // 0x380000-0x3801ff
	uint16_t spr[0x1000];         // 0x580000-0x581fff
	uint16_t sprbuf[0x1000];      // (buffered_spriteram16)
	uint16_t cell[0x10000];       // 0x600000-0x61ffff
	int32_t bg_sx, bg_sy, tx_sx, tx_sy;
	uint8_t bg_raster, bg_bank, tx_bank;
	uint8_t latch, pending, zbank;
	uint16_t eep_out;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t bg[0x1000], tx[0x1000];
	int16_t bg_sx[VIS_H];
	int32_t bg_sy, tx_sx, tx_sy;
	uint16_t bg_col, tx_col;
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[0x1000];
static int s_pal_valid;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- the sound latch (separate acknowledge; its flag on the Z80's NMI) ----
static void z80_catchup(void)
{
	const uint64_t now = b.z80_target + (uint64_t)rbx_muldiv((uint32_t)m68k_cycles_run(), Z80_CLOCK / 1000, CPU_CLOCK / 1000);
	if ((long)(s_z80.cyc - (unsigned long)now) < 0)
		z80_run(&s_z80, (unsigned long)now, &s_zirq, 0);
}
static void latch_w(uint8_t v)
{
	z80_catchup();
	b.latch = v;
	if (!b.pending)
		z80_gen_nmi(&s_z80);
	b.pending = 1;
}

// ---- the 68000 ----
static uint16_t port16(int i) { return s_ports[i] >= 0 ? (uint16_t)rbx_port_read(s_ports[i]) : 0xffff; }

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0x180000 && a < 0x18000c) {
		const int i = (int)((a - 0x180000) >> 1);
		if (i == 4) {   // EXTRA: bit 6 the EEPROM's data out, bit 7 no sound command pending
			z80_catchup();
			return (uint16_t)((port16(4) & ~0x00c0) | (eeprom_do(&s_eeprom) ? 0x40 : 0) | (b.pending ? 0 : 0x80));
		}
		return (uint16_t)(port16(i) & 0x00ff);   // (8-bit ports: MAME reads the bits no field covers as 0)
	}
	return 0;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a);
	return (uint8_t)((a & 1) ? w : w >> 8);
}
static void main_w(uint32_t a, uint16_t d, uint16_t m)
{
	a &= 0xfffffe;
	if (a == 0x200000) {   // EEPROMOUT: DI bit 11, CLK bit 12, CS bit 13
		b.eep_out = (uint16_t)((b.eep_out & ~m) | (d & m));
		eeprom_write_lines(&s_eeprom, (b.eep_out >> 13) & 1, (b.eep_out >> 12) & 1, (b.eep_out >> 11) & 1);
	} else if (a == 0x280000) {
		if (m & 0x00ff)
			latch_w((uint8_t)d);
	} else if (a >= 0x780000 && a < 0x780014) {   // palettereg_w
		const int o = (int)((a - 0x780000) >> 1);
		if (o == 2)
			b.bg_bank = (uint8_t)((d & 0xf000) >> 12);
		else if (o == 3)
			b.tx_bank = (uint8_t)((d & 0xf000) >> 12);
	} else if (a >= 0x7a0000 && a < 0x7a0024) {   // scrollreg_w
		switch ((a - 0x7a0000) >> 1) {
		case 0: b.bg_sx = (int32_t)d + 1; break;
		case 1: b.bg_sy = (int32_t)d; break;
		case 2: b.tx_sx = (int32_t)d - 3; break;
		case 3: b.tx_sy = (int32_t)d + 1; break;
		case 4: b.bg_raster = !(d & 0x0200); break;
		default: break;
		}
	}
}
static void main_w16(uint32_t a, uint16_t v) { main_w(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		main_w(a, v, 0x00ff);
	else
		main_w(a, (uint16_t)(v << 8), 0xff00);
}

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, 0x100000, 1, 0);
	m68k_bus_map(0x300000, 0x301fff, b.pal, 0x2000, 1, 1);
	m68k_bus_map(0x380000, 0x3801ff, b.raster, 0x200, 0, 1);
	m68k_bus_map(0x400000, 0x40ffff, b.vram, 0x10000, 1, 1);
	m68k_bus_map(0x580000, 0x581fff, b.spr, 0x2000, 1, 1);
	m68k_bus_map(0x600000, 0x61ffff, b.cell, 0x20000, 1, 1);
	m68k_bus_map(0x800000, 0xbfffff, s_rom + 0x100000, 0x400000, 1, 0);
	m68k_bus_map(0xfd0000, 0xfdffff, b.ram, 0x10000, 1, 1);
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
}

// ---- the Z80 ----
static void z_bank(void)
{
	for (int p = 0x80; p < 0x100; p++) {
		const uint32_t o = (uint32_t)b.zbank * 0x8000 + (uint32_t)(p - 0x80) * 256;
		s_zmap[p] = o + 256 <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a >= 0x7800 && a < 0x8000)
		return b.zram[a - 0x7800];
	return 0;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x7800 && a < 0x8000)
		b.zram[a - 0x7800] = v;
}
static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p == 0x04) return b.latch;
	if (p >= 0x08 && p <= 0x0b) return rbx_ym_read(0, p & 3);
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00) { b.zbank = v & 3; z_bank(); }
	else if (p == 0x04) b.pending = 0;
	else if (p >= 0x08 && p <= 0x0b) rbx_ym_write(0, p & 3, v);
}
static void ym_irq(int state) { s_zirq = state; }
static void z_start(void)
{
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x78 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	z_bank();
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = s_zmap;
}

// ---- the video ----
static uint32_t tile_cb(uint32_t code)   // (tile_callback: the cell table)
{
	const uint32_t i = (code * 2) & 0xffff;
	return ((uint32_t)(b.cell[i] & 7) << 16) + b.cell[i + 1];
}

// vsystem_spr_device::draw_sprites with the board's priority callback: the list from its end, prio_zoom_transpen
static void sprites(const uint16_t *ram)
{
	vsg_oplist *o = &s_snap->ol;
	o->n = 0;
	int end;
	for (end = 0; end < 0x1000 / 8; end++)
		if (ram[end] & 0x4000)
			break;
	for (int offs = end - 1; offs >= 0; offs--) {
		if (ram[offs] & 0x8000)
			continue;
		const uint16_t *r = ram + 4 * (ram[offs] & 0x03ff);
		const int oy = (r[0] & 0x01ff) + 1, ysize = (r[0] & 0x0e00) >> 9, zoomy = 32 - ((r[0] & 0xf000) >> 12);
		const int ox = (r[1] & 0x01ff), xsize = (r[1] & 0x0e00) >> 9, zoomx = 32 - ((r[1] & 0xf000) >> 12);
		const int flipx = (r[2] >> 14) & 1, flipy = (r[2] >> 15) & 1;
		const uint32_t c = (uint32_t)(r[2] & 0x3f00) >> 8;
		static const uint32_t pm[4] = { 0x00, 0xf0, 0xfc, 0xfe };   // (pri_callback)
		const uint32_t pmask = pm[(c >> 4) & 3];
		uint32_t map = (uint32_t)(r[2] & 1) << 16 | r[3];
		const uint32_t zx = (uint32_t)zoomx << 11, zy = (uint32_t)zoomy << 11;
		const int ystart = flipy ? ysize : 0, yend = flipy ? -1 : ysize + 1, yinc = flipy ? -1 : 1;
		const int xstart = flipx ? xsize : 0, xend = flipx ? -1 : xsize + 1, xinc = flipx ? -1 : 1;
		for (int yc = ystart; yc != yend; yc += yinc) {
			const int yo = oy + yc * zoomy / 2;
			for (int xc = xstart; xc != xend; xc += xinc) {
				const uint32_t code = tile_cb(map++);
				const int xo = ox + xc * zoomx / 2;
				vsg_op_add(o, 0, code, c, flipx, flipy, xo, yo, zx, zy, 1, pmask);
				vsg_op_add(o, 0, code, c, flipx, flipy, -0x200 + xo, yo, zx, zy, 1, pmask);
				vsg_op_add(o, 0, code, c, flipx, flipy, xo, -0x200 + yo, zx, zy, 1, pmask);
				vsg_op_add(o, 0, code, c, flipx, flipy, -0x200 + xo, -0x200 + yo, zx, zy, 1, pmask);
			}
		}
	}
}

static void vblank(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 0x1000; i++) {   // (xGBR 555)
		const uint16_t v = b.pal[i];
		if (s_pal_valid && s_pal_conv[i] == v)
			continue;
		s_pal_conv[i] = v;
		s_snap->pens[i] = (uint32_t)(pal5(v & 31) << 16 | pal5((v >> 10) & 31) << 8 | pal5((v >> 5) & 31));
	}
	s_pal_valid = 1;
	s_snap->pens[BLACK] = 0;
	memcpy(s_snap->bg, b.vram, sizeof(s_snap->bg));
	memcpy(s_snap->tx, b.vram + 0x1000, sizeof(s_snap->tx));
	for (int y = 0; y < VIS_H; y++)
		s_snap->bg_sx[y] = (int16_t)((b.bg_sx + (b.bg_raster ? b.raster[y] : 0)) & 0x1ff);
	s_snap->bg_sy = b.bg_sy;
	s_snap->tx_sx = b.tx_sx;
	s_snap->tx_sy = b.tx_sy;
	s_snap->bg_col = (uint16_t)(b.bg_bank * 256);
	s_snap->tx_col = (uint16_t)(b.tx_bank * 256);
	sprites(b.sprbuf);
	rbx_video_frame_done();
}

// a tile layer's line (8x8 8bpp tiles, pen 255 transparent); pri: ORed where drawn
static void layer_line(const uint16_t *vram, const uint8_t *gfx, uint32_t count, uint16_t col, int sx, int sy, int y,
                       uint16_t *d, uint8_t *p, uint8_t pri)
{
	const int row = (y + sy) & 511;
	const uint16_t *vr = vram + (row >> 3) * 64;
	const int py = (row & 7) * 8;
	int px = sx & 511;
	for (int x = 0; x < VIS_W;) {
		const int sub = px & 7;
		const uint8_t *src = gfx + (size_t)(vr[px >> 3] & (count - 1)) * 64 + py;
		int n = 8 - sub;
		if (n > VIS_W - x)
			n = VIS_W - x;
		for (int i = 0; i < n; i++) {
			const uint8_t pen = src[sub + i];
			if (pen != 255) {
				d[x + i] = (uint16_t)(col + pen);
				p[x + i] |= pri;
			}
		}
		x += n;
		px = (px + n) & 511;
	}
}

// prio_zoom_transpen of a 16x16 4bpp tile read straight from the ROM (gfx_16x16x4_packed_lsb)
static void spr_zoom(const vsg_target *t, uint32_t code, uint32_t color, int flipx, int flipy, int sx, int sy,
                     uint32_t scalex, uint32_t scaley, uint32_t pmask)
{
	code &= s_spr_count - 1;
	if (!s_spr_use[code])
		return;
	const uint16_t col = (uint16_t)(16 * color);
	pmask |= 1u << 31;
	const int32_t dstw = (int32_t)((scalex * 16 + 0x8000) >> 16), dsth = (int32_t)((scaley * 16 + 0x8000) >> 16);
	if (dstw < 1 || dsth < 1)
		return;
	int32_t dx = (16 << 16) / dstw, dy = (16 << 16) / dsth;
	int32_t ex = sx + dstw - 1;
	if (sx > t->cx1 || ex < t->cx0)
		return;
	int32_t srcx = 0;
	if (sx < t->cx0) {
		srcx = (t->cx0 - sx) * dx;
		sx = t->cx0;
	}
	if (ex > t->cx1)
		ex = t->cx1;
	int32_t ey = sy + dsth - 1;
	if (sy > t->cy1 || ey < t->cy0)
		return;
	int32_t srcy = 0;
	if (sy < t->cy0) {
		srcy = (t->cy0 - sy) * dy;
		sy = t->cy0;
	}
	if (ey > t->cy1)
		ey = t->cy1;
	if (flipx) {
		srcx = (dstw - 1) * dx - srcx;
		dx = -dx;
	}
	if (flipy) {
		srcy = (dsth - 1) * dy - srcy;
		dy = -dy;
	}
	const uint8_t *src = s_spr + (size_t)code * 128;
	const int n = ex - sx + 1;
	for (int y = sy; y <= ey; y++, srcy += dy) {
		const uint8_t *row = src + (srcy >> 16) * 8;
		uint16_t *d = t->bm + (y - t->y0) * t->pitch + (sx - t->x0);
		uint8_t *p = t->pri + (y - t->y0) * VIS_W + (sx - t->x0);
		int32_t cx = srcx;
		for (int i = 0; i < n; i++, cx += dx) {
			const uint8_t pen = (uint8_t)((row[cx >> 17] >> ((cx >> 14) & 4)) & 15);
			if (pen != 15) {
				if (!((1u << (p[i] & 0x1f)) & pmask))
					d[i] = (uint16_t)(col + pen);
				p[i] = 31;
			}
		}
	}
}

static void band(int j)
{
	const int y0 = VIS_H * j / BANDS, y1 = VIS_H * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = rbx_video.bitmap + y * pitch;
		uint8_t *p = s_pri + y * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = BLACK;
		memset(p, 0, VIS_W);
		layer_line(s_snap->bg, s_bgt, s_bgt_count, s_snap->bg_col, s_snap->bg_sx[y], s_snap->bg_sy, y, d, p, 0);
		layer_line(s_snap->tx, s_txt, s_txt_count, s_snap->tx_col, s_snap->tx_sx, s_snap->tx_sy, y, d, p, 4);
	}
	const vsg_target t = { rbx_video.bitmap, s_pri, pitch, 0, 0, 0, VIS_W - 1, y0, y1 };
	const vsg_op *o = s_snap->ol.ops;
	for (int i = 0; i < s_snap->ol.n; i++, o++) {
		if (o->sy > y1 || o->sy + 16 < y0)
			continue;
		spr_zoom(&t, o->code, o->color, o->flags & 1, (o->flags >> 1) & 1, o->sx, o->sy, o->zx, o->zy, o->pmask);
	}
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int in_help(int helper) { return decoband_help(&s_bands, helper); }

static void in_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

static void in_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {   // the screen (frame_update), then the sprite buffer (vblank_copy_rising), IRQ 1
			vblank();
			memcpy(b.sprbuf, b.spr, sizeof(b.sprbuf));
			m68k_bus_hold_irq(1);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
		b.z80_target += (uint64_t)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_z80, (unsigned long)b.z80_target, &s_zirq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FPS_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void in_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	map_mem();
	z_start();
	s_zirq = 0;
	rbx_ym_reset(0);
	s_pal_valid = 0;
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void in_exit(void)
{
	rbx_video_wait_idle();
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	free(s_spr_use);
	free(s_snap);
	free(s_pri);
	free(s_mix);
	free(s_bp);
	s_spr_use = NULL;
	s_snap = NULL;
	s_pri = NULL;
	s_mix = NULL;
	s_bp = NULL;
}

static int in_supported(const char *machine) { return !strcmp(machine, "_3on3dunk"); }

static uint32_t pow2_count(uint32_t size, uint32_t bytes)
{
	uint32_t n = 1;
	while (n * 2 <= size / bytes)
		n *= 2;
	return n;
}

static int in_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct inufuku_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t bsz = 0, tsz = 0, ssz = 0, asz = 0, bbsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_bgt = rbx_region("bgtile", &bsz);
	s_txt = rbx_region("txtile", &tsz);
	s_spr = rbx_region("sprtile", &ssz);
	uint8_t *pa = rbx_region("ymsnd:adpcma", &asz), *pb = rbx_region("ymsnd:adpcmb", &bbsz);
	if (!s_rom || s_rom_size < 0x500000 || !s_zrom || !s_bgt || !s_txt || !s_spr || bsz < 64 || tsz < 64 || ssz < 128) {
		rbx_fail("%s: ROM regions missing", g->set);
		in_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_bgt_count = pow2_count(bsz, 64);
	s_txt_count = pow2_count(tsz, 64);
	s_spr_count = pow2_count(ssz, 128);
	s_spr_use = (uint8_t *)malloc(s_spr_count);
	s_pri = (uint8_t *)calloc(VIS_W * VIS_H, 1);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_spr_use || !s_pri || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		in_exit();
		return -1;
	}
	for (uint32_t c = 0; c < s_spr_count; c++) {   // (a pen other than 15: a byte other than 0xff)
		const uint8_t *s = s_spr + (size_t)c * 128;
		uint8_t u = 0;
		for (int i = 0; i < 128 && !u; i++)
			u = s[i] != 0xff;
		s_spr_use[c] = u;
	}
	static const char *const tags[6] = { "P1", "P2", "SYSTEM", "P4", "EXTRA", "P3" };
	for (int i = 0; i < 6; i++)
		s_ports[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2610;
	yc.clock = YM_CLOCK;
	yc.adpcma = pa;
	yc.adpcma_size = asz;
	yc.adpcmb = pb ? pb : pa;
	yc.adpcmb_size = pb ? bbsz : asz;
	yc.gain[0] = 128;   // (SSG 0.50, FM 0.25 a side, one speaker)
	yc.gain[1] = yc.gain[2] = 64;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		in_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N)) {
		rbx_fail("%s: out of memory", g->set);
		in_exit();
		return -1;
	}
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	s_snap->ol.vx0 = 0;
	s_snap->ol.vx1 = VIS_W - 1;
	s_snap->ol.vy0 = 0;
	s_snap->ol.vy1 = VIS_H - 1;
	// the EEPROM (no default contents): the saved file
	s_nv_path[0] = 0;
	eeprom_init(&s_eeprom);
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			eeprom_load(&s_eeprom, s_nv_path);
		}
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	in_reset();
	return 0;
}

static int in_state(void *ctx, int load)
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
	z80 z = s_z80;
	eeprom93c46_t e = s_eeprom;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "inufuku", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "zirq", &s_zirq, sizeof(s_zirq));
	rc |= rbx_state_io(ctx, "eeprom", &e, sizeof(e));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		s_z80 = z;
		s_eeprom = e;
		z_bank();
		s_pal_valid = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int in_save(void *ctx) { return in_state(ctx, 0); }
static int in_load(void *ctx) { return in_state(ctx, 1); }

const rbx_driver rbx_drv_inufuku = { "Video System 3 On 3 Dunk Madness", in_init, in_exit, in_reset, in_frame, in_save,
                                     in_load, in_supported, in_render, in_help };
