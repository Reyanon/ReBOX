/*  Tecmo World Cup '94 (Video System's Grand Striker hardware). Ported from MAME 0.289 src/mame/vsystem/gstriker.cpp,
    mb60553.cpp (MB60553 zooming tilemap), vs920a.cpp (VS920A text tilemap), vsystem_spr.cpp (CG10103 sprites) and
    vs9209.cpp (VS9209 I/O) (BSD-3-Clause, copyright-holders: Farfetch'd, David Haywood, Tomasz Slanina, AJR).
    A 68000 at 16 MHz (IRQ 1 at the vblank); a 512-line 60 Hz screen of 320x224; the MB60553 layer (16x16 tiles of a
    2048x1024 map drawn line by line through the line RAM's zoom terms, as MAME's still guessed draw), the VS920A text
    layer, the sprites two frames late (pen 0 transparent, behind the text unless colour bit 5) and a palette of 2048
    xRGB 555. A Z80 at 5 MHz with a YM2610. The MCU is not dumped: MAME's simulation of its commands (the jumps it makes
    the 68000 take) is used, the three sets apart.
    The Grand Striker and V Goal Soccer sets of the driver are NOT_WORKING in MAME and not offered.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decoband.h"
#include "../video/vsystem_gfx.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 16000000
#define Z80_CLOCK 5000000
#define YM_CLOCK 8000000
#define FPS_MHZ 60000
#define LINES 512
#define VIS_W 320
#define VIS_H 224
#define PAL_N 0x800
#define BANDS 8
#define MAX_OPS 40000

enum { WC94 = 1, WC94A, WC94B };

static uint8_t *s_rom, *s_zrom, *s_spr;
static uint32_t s_rom_size, s_zrom_size, s_spr_count;
static uint8_t *s_spr_use;   // a sprite tile has a pen other than 0
static vsg_t s_bgg, s_txg;
static int s_ports[5];
static int s_type;
static z80 s_z80;
static int s_zirq;
static const uint8_t *s_zmap[256];
static int32_t *s_mix_l, *s_mix_r;
static int s_mix_n, s_mix_cap;
static uint8_t *s_pri;

// ---- the state (saved) ----
static struct gstriker_state {   // (on the heap while the game runs, ADR-040)
	uint16_t wram[0x2000];        // 0xffc000-0xffffff
	uint16_t bgvram[0x2000];      // 0x100000-0x103fff (MB60553)
	uint16_t spr[0x1000];         // 0x140000-0x141fff
	uint16_t spr_b0[0x1000], spr_b1[0x1000];
	uint16_t txvram[0x800];       // 0x180000-0x180fff (VS920A)
	uint16_t line[0x800];         // 0x181000-0x181fff (MB60553 line RAM)
	uint16_t pal[0x800];          // 0x1c0000-0x1c0fff
	uint16_t regs[8];             // 0x200000-0x20000f (MB60553)
	uint16_t mixer[0x10];         // 0x200040-0x20005f
	uint8_t io_latch[8], io_dir[8];
	uint8_t latch, pending, zbank;
	uint8_t prot[2];
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t bg[0x2000], tx[0x800];
	uint32_t bank[8];
	uint32_t x0[VIS_H], y0[VIS_H];
	int32_t dxx[VIS_H], dxy[VIS_H];
	uint16_t bgbase, txbase, fill;
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[PAL_N];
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

// ---- the MCU simulation (twcup94_prot_reg_w) ----
static void pc_set(uint32_t pc)
{
	b.wram[0] = (uint16_t)(pc >> 16);
	b.wram[1] = (uint16_t)pc;
}
static void prot_w(uint8_t data)
{
	b.prot[1] = b.prot[0];
	b.prot[0] = data;
	const uint8_t cmd = (uint8_t)b.wram[0x00f / 2];
	if ((b.prot[1] & 4) || !(b.prot[0] & 4))
		return;
	if (s_type == WC94) {
		const uint32_t nul = 0x828e;
		switch (cmd) {
		case 0x53: pc_set(0x0a4c); break;
		case 0x61: pc_set(0x3af4); break;
		case 0x65: pc_set(0x3f26); break;
		case 0x72: pc_set(0x409e); break;
		case 0x6e: pc_set(0x10e28); break;
		case 0x6b: pc_set(0x10eec); break;
		case 0x69: pc_set(0x1120a); break;
		case 0x75: pc_set(0x5088); break;
		default: pc_set(nul); break;   // (0x68, 0x62, 0x6a, 0x79, 0x6f and the unknown ones)
		}
	} else if (s_type == WC94A) {
		const uint32_t nul = 0x829e;
		switch (cmd) {
		case 0x53: pc_set(0x0a5c); break;
		case 0x61: pc_set(0x3b04); break;
		case 0x65: pc_set(0x3f36); break;
		case 0x72: pc_set(0x40ae); break;
		case 0x75: pc_set(0x5098); break;
		case 0x6e: pc_set(0x10e38); break;
		case 0x6b: pc_set(0x10efc); break;
		case 0x69: pc_set(0x1121a); break;
		default: pc_set(nul); break;
		}
	} else {
		const uint32_t nul = 0x830a;
		switch (cmd) {
		case 0x53: pc_set(0x0a80); break;
		case 0x61: pc_set(0x3b72); break;
		case 0x65: pc_set(0x3fa4); break;
		case 0x72: pc_set(0x411c); break;
		case 0x75: pc_set(0x5106); break;
		case 0x6e: pc_set(0x10ef0); break;
		case 0x6b: pc_set(0x10fb4); break;
		case 0x69: pc_set(0x112d2); break;
		default: pc_set(nul); break;
		}
	}
}

// ---- the VS9209 (ports A-E inputs, H: bit 0 the sound latch's flag in, the MCU strobe out) ----
static uint8_t io_read(int off)
{
	const int port = off & 7;
	if (off & 8)
		return 0;
	uint8_t mask = (uint8_t)~b.io_dir[port];
	if (port == 7)
		mask &= 0x0f;
	uint8_t in = 0;
	if (mask) {
		if (port == 7) {
			z80_catchup();
			in = (uint8_t)(b.pending & mask);
		} else if (port < 5 && s_ports[port] >= 0)
			in = (uint8_t)(rbx_port_read(s_ports[port]) & mask);
	}
	return (uint8_t)(in | (b.io_latch[port] & b.io_dir[port]));
}
static void io_write(int off, uint8_t v)
{
	const int port = off & 7;
	if (port == 7)
		v &= 0x0f;
	if (!(off & 8)) {
		b.io_latch[port] = v;
		if (port == 7 && b.io_dir[7])
			prot_w((uint8_t)(v & b.io_dir[7]));   // (bit 3 also the MB3773 watchdog, not emulated)
	} else {
		const uint8_t old = b.io_dir[port];
		b.io_dir[port] = v;
		if (port == 7 && v && (v & ~old))
			prot_w(b.io_latch[7]);
	}
}

// ---- the 68000 ----
static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0x200000 && a < 0x200010)
		return b.regs[(a >> 1) & 7];
	if (a >= 0x200080 && a < 0x2000a0)
		return io_read((int)((a - 0x200080) >> 1));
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
	if (a >= 0x200000 && a < 0x200010) {
		uint16_t *r = &b.regs[(a >> 1) & 7];
		*r = (uint16_t)((*r & ~m) | (d & m));
	} else if (a >= 0x200080 && a < 0x2000a0) {
		if (m & 0x00ff)
			io_write((int)((a - 0x200080) >> 1), (uint8_t)d);
	} else if (a == 0x2000a0 && (m & 0x00ff))
		latch_w((uint8_t)d);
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
	const uint32_t n = s_rom_size < 0x100000 ? s_rom_size : 0x100000;
	m68k_bus_map(0x000000, n - 1, s_rom, n, 1, 0);
	m68k_bus_map(0x100000, 0x103fff, b.bgvram, 0x4000, 1, 1);
	m68k_bus_map(0x140000, 0x141fff, b.spr, 0x2000, 1, 1);
	m68k_bus_map(0x180000, 0x180fff, b.txvram, 0x1000, 1, 1);
	m68k_bus_map(0x181000, 0x181fff, b.line, 0x1000, 1, 1);
	m68k_bus_map(0x1c0000, 0x1cffff, b.pal, 0x1000, 1, 1);
	m68k_bus_map(0x200040, 0x20005f, b.mixer, 0x20, 1, 1);
	m68k_bus_map(0xffc000, 0xffffff, b.wram, 0x4000, 1, 1);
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
	if (p <= 0x03) return rbx_ym_read(0, p & 3);
	if (p == 0x0c) return b.latch;
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 0x03) rbx_ym_write(0, p & 3, v);
	else if (p == 0x04) { b.zbank = v & 7; z_bank(); }
	else if (p == 0x08) b.pending = 0;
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
// vsystem_spr_device::draw_sprites with the priority callback (from the list's end; behind the text unless colour bit 5)
static void sprites(const uint16_t *ram, uint32_t pal_base)
{
	vsg_oplist *o = &s_snap->ol;
	o->n = 0;
	int end;
	for (end = 0; end < 0x2000 / 16; end++)
		if (ram[end] & 0x4000)
			break;
	for (int offs = end - 1; offs >= 0; offs--) {
		if (ram[offs] & 0x8000)
			continue;
		const uint16_t *r = ram + 4 * (ram[offs] & 0x03ff);
		const int oy = r[0] & 0x01ff, ysize = (r[0] & 0x0e00) >> 9, zoomy = 32 - ((r[0] & 0xf000) >> 12);
		const int ox = r[1] & 0x01ff, xsize = (r[1] & 0x0e00) >> 9, zoomx = 32 - ((r[1] & 0xf000) >> 12);
		const int flipx = (r[2] >> 14) & 1, flipy = (r[2] >> 15) & 1;
		const uint32_t c = (uint32_t)(r[2] & 0x3f00) >> 8;
		const uint32_t pmask = (c & 0x20) ? 0 : 0xcccc;   // (GFX_PMASK_2)
		const uint32_t color = (c & 0x1f) + pal_base;
		uint32_t map = (uint32_t)(r[2] & 1) << 16 | r[3];
		const uint32_t zx = (uint32_t)zoomx << 11, zy = (uint32_t)zoomy << 11;
		const int ystart = flipy ? ysize : 0, yend = flipy ? -1 : ysize + 1, yinc = flipy ? -1 : 1;
		const int xstart = flipx ? xsize : 0, xend = flipx ? -1 : xsize + 1, xinc = flipx ? -1 : 1;
		for (int yc = ystart; yc != yend; yc += yinc) {
			const int yo = oy + yc * zoomy / 2;
			for (int xc = xstart; xc != xend; xc += xinc) {
				const uint32_t code = map++;
				const int xo = ox + xc * zoomx / 2;
				vsg_op_add(o, 0, code, color, flipx, flipy, xo, yo, zx, zy, 1, pmask);
				vsg_op_add(o, 0, code, color, flipx, flipy, -0x200 + xo, yo, zx, zy, 1, pmask);
				vsg_op_add(o, 0, code, color, flipx, flipy, xo, -0x200 + yo, zx, zy, 1, pmask);
				vsg_op_add(o, 0, code, color, flipx, flipy, -0x200 + xo, -0x200 + yo, zx, zy, 1, pmask);
			}
		}
	}
}

static void vblank(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < PAL_N; i++) {   // (xRGB 555)
		const uint16_t v = b.pal[i];
		if (s_pal_valid && s_pal_conv[i] == v)
			continue;
		s_pal_conv[i] = v;
		s_snap->pens[i] = (uint32_t)(pal5((v >> 10) & 31) << 16 | pal5((v >> 5) & 31) << 8 | pal5(v & 31));
	}
	s_pal_valid = 1;
	memcpy(s_snap->bg, b.bgvram, sizeof(s_snap->bg));
	memcpy(s_snap->tx, b.txvram, sizeof(s_snap->tx));
	for (int i = 0; i < 4; i++) {
		s_snap->bank[2 * i] = (uint32_t)((b.regs[4 + i] >> 8) & 0x1f) * 0x200;
		s_snap->bank[2 * i + 1] = (uint32_t)(b.regs[4 + i] & 0x1f) * 0x200;
	}
	for (int y = 0; y < VIS_H; y++) {   // (mb60553 draw: the line's terms, draw_roz_core's start of the line)
		const int32_t incyy = (int32_t)(int16_t)b.line[y * 8 + 0] * 16, incxx = (int32_t)(int16_t)b.line[y * 8 + 3] * 16;
		const int32_t incyx = (int32_t)(int16_t)b.line[y * 8 + 7] * 16, incxy = (int32_t)(int16_t)b.line[y * 8 + 4] * 16;
		const int32_t xoffset = (int32_t)((int64_t)incyy * 384 / 65536);   // ((float)incyy / 0x10000 * 384.0, truncated)
		const uint32_t startx = (uint32_t)b.regs[0] + (uint32_t)xoffset, starty = b.regs[1];
		s_snap->x0[y] = (startx << 12) + (uint32_t)y * (uint32_t)(-incyx);
		s_snap->y0[y] = (starty << 12) + (uint32_t)y * (uint32_t)incyy;
		s_snap->dxx[y] = incxx;
		s_snap->dxy[y] = incxy;
	}
	s_snap->bgbase = (uint16_t)((b.mixer[1] & 0xf000) >> 8);
	s_snap->txbase = (uint16_t)((b.mixer[2] & 0xf000) >> 8);
	s_snap->fill = (uint16_t)(b.mixer[8] & 0x07ff);
	sprites(b.spr_b1, (b.mixer[0] & 0xf000) >> 8);
	rbx_video_frame_done();
}

static void bg_line(int y, uint16_t *d)
{
	uint32_t x = s_snap->x0[y], yy = s_snap->y0[y];
	const uint32_t dx = (uint32_t)s_snap->dxx[y], dy = (uint32_t)s_snap->dxy[y];
	const uint16_t *vr = s_snap->bg;
	const uint32_t cmask = s_bgg.count - 1;
	for (int i = 0; i < VIS_W; i++, x += dx, yy += dy) {
		const uint32_t px = (x >> 16) & 2047, py = (yy >> 16) & 1023;
		const uint32_t col = px >> 4;
		const uint16_t v = vr[((py >> 4) << 6) + (col & 63) + ((col & 64) << 6)];
		const uint32_t tile = ((v & 0x1ff) + s_snap->bank[(v >> 9) & 7]) & cmask;
		const uint8_t pen = s_bgg.pix[tile * 256 + (py & 15) * 16 + (px & 15)];
		if (pen != 15)
			d[i] = (uint16_t)((((v >> 12) + s_snap->bgbase) * 16 + pen) & 0x7ff);
	}
}

static void tx_line(int y, uint16_t *d, uint8_t *p)
{
	const uint16_t *vr = s_snap->tx + (y >> 3) * 64;
	const uint32_t cmask = s_txg.count - 1;
	for (int c = 0; c < VIS_W / 8; c++) {
		const uint16_t v = vr[c];
		const uint8_t *src = s_txg.pix + (size_t)(v & 0xfff & cmask) * 64 + (y & 7) * 8;
		const uint16_t col = (uint16_t)(((v >> 12) + s_snap->txbase) * 16);
		for (int i = 0; i < 8; i++)
			if (src[i] != 15) {
				d[c * 8 + i] = (uint16_t)((col + src[i]) & 0x7ff);
				p[c * 8 + i] |= 2;
			}
	}
}

// prio_zoom_transpen at pen 0 of a 16x16 4bpp tile read straight from the ROM (gfx_16x16x4_packed_msb)
static void spr_zoom(const vsg_target *t, uint32_t code, uint32_t color, int flipx, int flipy, int sx, int sy,
                     uint32_t scalex, uint32_t scaley, uint32_t pmask)
{
	code &= s_spr_count - 1;
	if (!s_spr_use[code])
		return;
	const uint32_t col = color * 16;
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
			const uint8_t pen = (uint8_t)((row[cx >> 17] >> (~(cx >> 14) & 4)) & 15);
			if (pen) {
				if (!((1u << (p[i] & 0x1f)) & pmask))
					d[i] = (uint16_t)((col + pen) & 0x7ff);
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
			d[x] = s_snap->fill;
		memset(p, 0, VIS_W);
		if (y < VIS_H - 1)   // (MAME's draw stops a line short of the visible area's end)
			bg_line(y, d);
		tx_line(y, d, p);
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
static int gs_help(int helper) { return decoband_help(&s_bands, helper); }

static void gs_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

static void gs_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {   // the screen, then the sprite buffers (screen_vblank), IRQ 1
			vblank();
			memcpy(b.spr_b1, b.spr_b0, sizeof(b.spr_b1));
			memcpy(b.spr_b0, b.spr, sizeof(b.spr_b0));
			m68k_bus_hold_irq(1);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
		b.z80_target += (uint64_t)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_z80, (unsigned long)b.z80_target, &s_zirq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FPS_MHZ, LINES);
		s_mix_n += rbx_ym_advance_lr(0, clocks, s_mix_l + s_mix_n, s_mix_r + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put_stereo(s_mix_l[i], s_mix_r[i]);
	memset(s_mix_l, 0, sizeof(int32_t) * (size_t)s_mix_n);
	memset(s_mix_r, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void gs_reset(void)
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

static void gs_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	vsg_free(&s_bgg);
	vsg_free(&s_txg);
	free(s_spr_use);
	free(s_snap);
	free(s_pri);
	free(s_mix_l);
	free(s_mix_r);
	free(s_bp);
	s_spr_use = NULL;
	s_snap = NULL;
	s_pri = NULL;
	s_mix_l = s_mix_r = NULL;
	s_bp = NULL;
}

static int gs_supported(const char *machine) { return !strncmp(machine, "twc94:", 6); }

static int gs_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct gstriker_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_type = !strcmp(g->machine, "twc94:twcup94a") ? WC94A : !strcmp(g->machine, "twc94:twcup94b") ? WC94B : WC94;
	uint32_t fsz = 0, tsz = 0, ssz = 0, asz = 0, bsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *fix = rbx_region("fix_tiles", &fsz), *scr = rbx_region("scroll_tiles", &tsz);
	s_spr = rbx_region("sprites", &ssz);
	uint8_t *pa = rbx_region("ymsnd:adpcma", &asz), *pb = rbx_region("ymsnd:adpcmb", &bsz);
	if (!s_rom || !s_zrom || !fix || !scr || !s_spr || ssz < 128) {
		rbx_fail("%s: ROM regions missing", g->set);
		gs_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&s_bgg, 0, sizeof(s_bgg));
	memset(&s_txg, 0, sizeof(s_txg));
	s_spr_count = 1;
	while (s_spr_count * 2 <= ssz / 128)
		s_spr_count *= 2;
	s_spr_use = (uint8_t *)malloc(s_spr_count);
	s_pri = (uint8_t *)calloc(VIS_W * VIS_H, 1);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_spr_use || !s_pri || !s_snap || vsg_packed(&s_bgg, scr, tsz, 16, 1, 0, 256) ||
	    vsg_packed(&s_txg, fix, fsz, 8, 0, 0, 256)) {
		rbx_fail("%s: out of memory", g->set);
		gs_exit();
		return -1;
	}
	for (uint32_t c = 0; c < s_spr_count; c++) {
		const uint8_t *s = s_spr + (size_t)c * 128;
		uint8_t u = 0;
		for (int i = 0; i < 128 && !u; i++)
			u = s[i] != 0;
		s_spr_use[c] = u;
	}
	static const char *const tags[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_ports[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2610;
	yc.clock = YM_CLOCK;
	yc.adpcma = pa;
	yc.adpcma_size = asz;
	yc.adpcmb = pb ? pb : pa;
	yc.adpcmb_size = pb ? bsz : asz;
	yc.gain[0] = 192;   // (SSG 0.75 to both sides, FM 1.0)
	yc.gain[1] = yc.gain[2] = 256;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		gs_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix_l = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix_l || !s_mix_r || rbx_audio_setup_stereo(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N)) {
		rbx_fail("%s: out of memory", g->set);
		gs_exit();
		return -1;
	}
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	s_snap->ol.vx0 = 0;
	s_snap->ol.vx1 = VIS_W - 1;
	s_snap->ol.vy0 = 0;
	s_snap->ol.vy1 = VIS_H - 1;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	gs_reset();
	return 0;
}

static int gs_state(void *ctx, int load)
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
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "gstriker", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "zirq", &s_zirq, sizeof(s_zirq));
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
		z_bank();
		s_pal_valid = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gs_save(void *ctx) { return gs_state(ctx, 0); }
static int gs_load(void *ctx) { return gs_state(ctx, 1); }

const rbx_driver rbx_drv_gstriker = { "Video System Tecmo World Cup '94", gs_init, gs_exit, gs_reset, gs_frame, gs_save,
                                      gs_load, gs_supported, gs_render, gs_help };
