/*  UPL Nova 2001 hardware: Nova 2001, Ninjakun Majou no Bouken, Penguin-Kun Wars, Raiders5. Ported from MAME 0.289
    src/mame/upl/nova2001.cpp, nova2001_v.cpp, nova2001.h (BSD-3-Clause, copyright-holders: Howie Cohen, Frank Palazzolo,
    Alex Pasadyn, David Haywood, Phil Stroffolino, Uki).
    Z80s at 3 MHz (the main one's IRQ held at vblank; Ninjakun and Raiders5 a second one with a 240 Hz IRQ, the two run
    in MAME's quanta: 1/6000 s and 1/24000 s), two AY-3-8910 (their ports: DIP switches, inputs, or the background's
    scroll), 32x32 tilemaps of 8x8 4bpp tiles and 64 sprites of 16x16. Nova 2001 and Penguin-Kun Wars take their
    colours from a PROM (BBGGRRII, colour 1 of each palette the PROM's second half), Ninjakun and Raiders5 from palette
    RAM (the first 16 entries copied to the sprites' palettes). Ninjakun's and Raiders5's background RAM is addressed
    through the scroll registers.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3000000
#define FRAME_CYC 50000     // 3 MHz / 60
#define VBSTART 224         // (visible lines 32 .. 223)
#define VBEND 32
#define VIS_H (VBSTART - VBEND)
#define VB_CYC (FRAME_CYC * VBSTART / 256)

enum { M_NOVA2001, M_NINJAKUN, M_PKUNWAR, M_RAIDERS5 };

static int s_mach;
static uint8_t *s_rom, *s_sub;
static uint32_t s_rom_size, s_sub_size;
static const uint8_t *s_prom;
static rbx_gfx s_spr, s_fgt, s_bgt;
static z80 s_m, s_s;
static ay8910_t s_ay[2];
static uint32_t s_ay_hz;
static int s_quantum;              // (cycles; the line for one CPU)
static int s_spr_base;             // (the sprites' colour base)
static int s_port[5];              // IN0 IN1 IN2 DSW1 DSW2
static uint32_t s_pen[768];        // (the PROM boards' fixed colours)
static int32_t s_mix[4096];
static int s_mix_n;

static struct nv_state {
	uint8_t ram[0x800], share[2][0x400], fg[0x800], bg[0x800], spr[0x800], pal[0x300];
	uint8_t scrollx, scrolly, flip, ctrl;
	int irq_m, irq_s;
	int64_t fstart;                // (the frame's first cycle)
	uint64_t ay_acc;
	uint8_t state_end;
} t;

static struct { uint8_t fg[0x800], bg[0x800], spr[0x800], pal[0x300], scrollx, scrolly, flip; } *s_snap;

static uint32_t bbggrrii(uint8_t raw)
{
	const unsigned i = raw & 3, r = (raw & 0x0c) | i, g = ((raw >> 2) & 0x0c) | i, b = ((raw >> 4) & 0x0c) | i;
	return (r | r << 4) << 16 | (g | g << 4) << 8 | (b | b << 4);
}

// ---- inputs ----
static int in_vblank(const z80 *z)
{
	const long off = (long)(z->cyc - (unsigned long)t.fstart);
	const long line = off * 256 / FRAME_CYC;
	return line >= VBSTART || line < VBEND;
}

static uint8_t port_in(int n, const z80 *z)
{
	if (n == 2 && s_mach == M_NINJAKUN) {
		rbx_port_custom(s_port[2], 0x02, in_vblank(z) ? 0x02 : 0);
		rbx_port_custom(s_port[2], 0x0c, (uint32_t)t.ctrl << 2);
		return (uint8_t)(rbx_port_read(s_port[2]) & 0x0e);   // (the port's other bits: no field, 0 in MAME)
	} else if ((n == 2 && s_mach == M_NOVA2001) || (n == 0 && (s_mach == M_PKUNWAR || s_mach == M_RAIDERS5)))
		rbx_port_custom(s_port[n], 0x80, in_vblank(z) ? 0x80 : 0);
	return (uint8_t)rbx_port_read(s_port[n]);
}

static const z80 *s_cur;   // (the CPU of an AY port read)
static uint8_t ay_pa(void *u)
{
	const int c = (int)(intptr_t)u;
	switch (s_mach) {
	case M_NOVA2001: return c ? port_in(3, s_cur) : 0xff;
	case M_NINJAKUN: return c ? 0xff : port_in(3, s_cur);
	default: return c ? port_in(2, s_cur) : port_in(0, s_cur);
	}
}
static uint8_t ay_pb(void *u)
{
	const int c = (int)(intptr_t)u;
	switch (s_mach) {
	case M_NOVA2001: return c ? port_in(4, s_cur) : 0xff;
	case M_NINJAKUN: return c ? 0xff : port_in(4, s_cur);
	default: return c ? port_in(3, s_cur) : port_in(1, s_cur);
	}
}
static void ay_wa(void *u, uint8_t v) { (void)u; t.scrollx = v; }
static void ay_wb(void *u, uint8_t v) { (void)u; t.scrolly = v; }

// ---- video RAM through the scroll registers (ninjakun_bg_videoram_r / w) ----
static int bg_addr(uint16_t off)
{
	return ((off + (t.scrollx >> 3) + ((t.scrolly >> 3) << 5)) & 0x3ff) + (off & 0x400);
}

// (paletteram_w: the sprites' palettes made from the first 16 entries)
static void pal_w(int off, uint8_t v)
{
	t.pal[off] = v;
	if (off < 16) {
		t.pal[0x200 + off * 16 + 1] = v;
		if (off != 1)
			for (int i = 0; i < 16; i++)
				t.pal[0x200 + off + i * 16] = v;
	}
}

static uint8_t ay_rd(int c, const z80 *z) { s_cur = z; return ay8910_data_r(&s_ay[c]); }

// ---- the memory maps ----
static uint8_t rd(void *u, uint16_t a)
{
	const z80 *z = (const z80 *)u;
	const int sub = z == &s_s;
	switch (s_mach) {
	case M_NOVA2001:
		if (a < 0x8000) return s_rom[a];
		if (a >= 0xa000 && a < 0xa800) return t.fg[a & 0x7ff];
		if (a >= 0xa800 && a < 0xb000) return t.bg[a & 0x7ff];
		if (a >= 0xb000 && a < 0xb800) return t.spr[a & 0x7ff];
		if (a >= 0xe000 && a < 0xe800) return t.ram[a & 0x7ff];
		switch (a) {
		case 0xc000: return ay_rd(0, z);
		case 0xc001: return ay_rd(1, z);
		case 0xc006: return port_in(0, z);
		case 0xc007: return port_in(1, z);
		case 0xc00e: return port_in(2, z);
		default: return 0;
		}
	case M_NINJAKUN:
		if (a < 0x2000) return sub ? (a < s_sub_size ? s_sub[a] : 0) : s_rom[a];
		if (a < 0x8000) return s_rom[a];
		if (a >= 0xc000 && a < 0xc800) return t.fg[a & 0x7ff];
		if (a >= 0xc800 && a < 0xd000) return t.bg[bg_addr(a & 0x7ff)];
		if (a >= 0xd000 && a < 0xd800) return t.spr[a & 0x7ff];
		if (a >= 0xd800 && a < 0xda00) return t.pal[a & 0x1ff];
		if (a >= 0xe000 && a < 0xe800) return t.share[((a >> 10) & 1) ^ sub][a & 0x3ff];
		switch (a) {
		case 0x8001: return ay_rd(0, z);
		case 0x8003: return ay_rd(1, z);
		case 0xa000: return port_in(0, z);
		case 0xa001: return port_in(1, z);
		case 0xa002: return port_in(2, z);
		default: return 0;
		}
	case M_PKUNWAR:
		if (a < 0x8000 || a >= 0xe000) return a < s_rom_size ? s_rom[a] : 0;
		if (a < 0x8800) return t.spr[a & 0x7ff];
		if (a < 0x9000) return t.bg[a & 0x7ff];
		if (a >= 0xc000 && a < 0xc800) return t.ram[a & 0x7ff];
		if (a == 0xa001) return ay_rd(0, z);
		if (a == 0xa003) return ay_rd(1, z);
		return 0;
	default:   // M_RAIDERS5
		if (sub) {
			if (a < 0x4000) return a < s_sub_size ? s_sub[a] : 0;
			if (a >= 0xa000 && a < 0xa800) return t.ram[a & 0x7ff];
			if (a == 0x8001) return ay_rd(0, z);
			if (a == 0x8003) return ay_rd(1, z);
			return 0;
		}
		if (a < 0x8000) return s_rom[a];
		if (a < 0x8800) return t.spr[a & 0x7ff];
		if (a < 0x9000) return t.fg[a & 0x7ff];
		if (a < 0x9800) return t.bg[bg_addr(a & 0x7ff)];
		if (a >= 0xd000 && a < 0xd200) return t.pal[a & 0x1ff];
		if (a >= 0xe000 && a < 0xe800) return t.ram[a & 0x7ff];
		if (a == 0xc001) return ay_rd(0, z);
		if (a == 0xc003) return ay_rd(1, z);
		return 0;
	}
}

static void flip_nova(uint8_t v) { t.flip = (uint8_t)(~v & 1); }
static void flip_pkun(uint8_t v) { t.flip = v & 1; }

static void ay_w(int c, int off, uint8_t v, const z80 *z) { s_cur = z; ay8910_write(&s_ay[c], off, v); }

static void wr(void *u, uint16_t a, uint8_t v)
{
	const z80 *z = (const z80 *)u;
	const int sub = z == &s_s;
	switch (s_mach) {
	case M_NOVA2001:
		if (a >= 0xa000 && a < 0xa800) t.fg[a & 0x7ff] = v;
		else if (a >= 0xa800 && a < 0xb000) t.bg[a & 0x7ff] = v;
		else if (a >= 0xb000 && a < 0xb800) t.spr[a & 0x7ff] = v;
		else if (a >= 0xb800 && a < 0xc000) flip_nova(v);
		else if (a >= 0xe000 && a < 0xe800) t.ram[a & 0x7ff] = v;
		else if (a == 0xc000) { s_cur = z; ay8910_data_w(&s_ay[0], v); }
		else if (a == 0xc001) { s_cur = z; ay8910_data_w(&s_ay[1], v); }
		else if (a == 0xc002) ay8910_address_w(&s_ay[0], v);
		else if (a == 0xc003) ay8910_address_w(&s_ay[1], v);
		break;
	case M_NINJAKUN:
		if (a >= 0x8000 && a < 0x8004) ay_w((a >> 1) & 1, a & 1, v, z);
		else if (a >= 0xc000 && a < 0xc800) t.fg[a & 0x7ff] = v;
		else if (a >= 0xc800 && a < 0xd000) t.bg[bg_addr(a & 0x7ff)] = v;
		else if (a >= 0xd000 && a < 0xd800) t.spr[a & 0x7ff] = v;
		else if (a >= 0xd800 && a < 0xda00) pal_w(a & 0x1ff, v);
		else if (a >= 0xe000 && a < 0xe800) t.share[((a >> 10) & 1) ^ sub][a & 0x3ff] = v;
		else if (a == 0xa002) {   // (ninjakun_cpu1 / cpu2_io_A002_w)
			if (!sub) {
				if (v == 0x80) t.ctrl |= 0x01;
				if (v == 0x40) t.ctrl &= (uint8_t)~0x02;
			} else {
				if (v == 0x40) t.ctrl |= 0x02;
				if (v == 0x80) t.ctrl &= (uint8_t)~0x01;
			}
		} else if (a == 0xa003) {
			if (sub) flip_nova(v); else flip_pkun(v);
		}
		break;
	case M_PKUNWAR:
		if (a >= 0x8000 && a < 0x8800) t.spr[a & 0x7ff] = v;
		else if (a >= 0x8800 && a < 0x9000) t.bg[a & 0x7ff] = v;
		else if (a >= 0xa000 && a < 0xa004) ay_w((a >> 1) & 1, a & 1, v, z);
		else if (a >= 0xc000 && a < 0xc800) t.ram[a & 0x7ff] = v;
		break;
	default:   // M_RAIDERS5
		if (sub) {
			if (a >= 0x8000 && a < 0x8004) ay_w((a >> 1) & 1, a & 1, v, z);
			else if (a >= 0xa000 && a < 0xa800) t.ram[a & 0x7ff] = v;
			else if (a == 0xe000) t.scrollx = v;
			else if (a == 0xe001) t.scrolly = v;
			else if (a == 0xe002) flip_pkun(v);
			break;
		}
		if (a >= 0x8000 && a < 0x8800) t.spr[a & 0x7ff] = v;
		else if (a >= 0x8800 && a < 0x9000) t.fg[a & 0x7ff] = v;
		else if (a >= 0x9000 && a < 0x9800) t.bg[bg_addr(a & 0x7ff)] = v;
		else if (a == 0xa000) t.scrollx = v;
		else if (a == 0xa001) t.scrolly = v;
		else if (a == 0xa002) flip_pkun(v);
		else if (a >= 0xc000 && a < 0xc004) ay_w((a >> 1) & 1, a & 1, v, z);
		else if (a >= 0xd000 && a < 0xd200) pal_w(a & 0x1ff, v);
		else if (a >= 0xe000 && a < 0xe800) t.ram[a & 0x7ff] = v;
		break;
	}
}

static uint8_t io_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_mach == M_PKUNWAR && p == 0)
		flip_pkun(v);
}

// ---- video ----
// a 32x32 layer of 8x8 tiles at (x, y) of the screen, MAME's flip and scrolldx (dx, dx when flipped)
static inline int layer_x(int x, int fl, int scroll, int dx, int dxf)
{
	return ((fl ? 255 - x : x) + scroll - (fl ? dxf : dx)) & 255;
}

static void draw_spr(uint16_t *bm, int pitch, uint32_t code, int color, int fx, int fy, int sx, int sy)
{
	const uint8_t *src = s_spr.pix + (size_t)(code % s_spr.count) * 256;
	const int base = s_spr_base + color * 16;
	for (int y = 0; y < 16; y++) {
		const int dy = sy + y;
		if (dy < VBEND || dy >= VBSTART) continue;
		const uint8_t *row = src + (fy ? 15 - y : y) * 16;
		uint16_t *d = bm + (dy - VBEND) * pitch;
		for (int x = 0; x < 16; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx > 255) continue;
			const uint8_t p = row[fx ? 15 - x : x];
			if (p) d[dx] = (uint16_t)(base + p);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch, int pkun)
{
	const uint8_t *sr = s_snap->spr;
	for (int offs = 0; offs < 0x800; offs += 32) {
		const uint8_t attr = sr[offs + 3];
		int fx, fy, sx = sr[offs + 1], sy = sr[offs + 2], color;
		uint32_t tile;
		if (pkun) {
			if (attr & 0x08) continue;
			fx = sr[offs] & 1;
			fy = (sr[offs] >> 1) & 1;
			tile = (uint32_t)((sr[offs] & 0xfc) >> 2) + ((attr & 7u) << 6);
			color = attr >> 4;
		} else {
			if (attr & 0x80) continue;
			fx = (attr >> 4) & 1;
			fy = (attr >> 5) & 1;
			sx -= (attr & 0x40) << 2;
			tile = sr[offs];
			color = attr & 0x0f;
		}
		if (s_snap->flip) {
			sx = 240 - sx;
			sy = 240 - sy;
			fx = !fx;
			fy = !fy;
		}
		draw_spr(bm, pitch, tile, color, fx, fy, sx, sy);
		if (pkun)
			draw_spr(bm, pitch, tile, color, fx, fy, sx - 256, sy);
	}
}

// one layer pass: mode 0 opaque, 1 pen 0 clear; cat < 0 all categories, else only that one
static void draw_layer(uint16_t *bm, int pitch, int bg, int mode, int cat)
{
	const uint8_t *vr = bg ? s_snap->bg : s_snap->fg;
	const int fl = s_snap->flip;
	int sx = 0, sy = 0, dx = 0, dxf = 0;
	if (bg) {
		sx = s_snap->scrollx;
		sy = s_snap->scrolly;
		if (s_mach == M_NOVA2001) dxf = -7;
		else if (s_mach != M_PKUNWAR) dx = 7;
	}
	const rbx_gfx *g = (bg && s_mach != M_PKUNWAR) ? &s_bgt : &s_fgt;
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = ((fl ? 255 - y : y) + sy) & 255;
		uint16_t *d = bm + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = layer_x(x, fl, sx, dx, dxf);
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t c0 = vr[ti], attr = vr[ti + 0x400];
			uint32_t code = c0;
			int color, base, category = 0;
			switch (s_mach) {
			case M_NOVA2001:
				color = attr & 0x0f; base = bg ? 0x100 : 0;
				if (!bg) category = (attr >> 4) & 1;
				break;
			case M_NINJAKUN:
				if (bg) { code += (attr & 0xc0u) << 2; base = 0x100; }
				else { code += (attr & 0x20u) << 3; base = 0; category = (attr >> 4) & 1; }
				color = attr & 0x0f;
				break;
			case M_PKUNWAR:
				code += (attr & 7u) << 8; color = attr >> 4; base = 0x100; category = (attr >> 3) & 1;
				break;
			default:
				if (bg) { code += (attr & 1u) << 8; base = 0x100; } else base = 0;
				color = attr >> 4;
				break;
			}
			if (cat >= 0 && category != cat) continue;
			const uint8_t p = g->pix[(size_t)(code % g->count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (mode && !p) continue;
			d[x] = (uint16_t)(base + color * 16 + p);
		}
	}
}

static void nv_render(void)
{
	if (s_mach == M_NINJAKUN || s_mach == M_RAIDERS5)
		for (int i = 0; i < 768; i++)
			rbx_video.palette[i] = bbggrrii(s_snap->pal[i]);
	else
		memcpy(rbx_video.palette, s_pen, sizeof(uint32_t) * 512);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	switch (s_mach) {
	case M_NOVA2001:
		draw_layer(bm, pitch, 1, 0, -1);
		draw_sprites(bm, pitch, 0);
		draw_layer(bm, pitch, 0, 1, -1);
		break;
	case M_NINJAKUN:
		draw_layer(bm, pitch, 1, 0, -1);
		draw_layer(bm, pitch, 0, 1, 1);
		draw_sprites(bm, pitch, 0);
		draw_layer(bm, pitch, 0, 1, 0);
		break;
	case M_PKUNWAR:
		draw_layer(bm, pitch, 1, 0, -1);
		draw_sprites(bm, pitch, 1);
		draw_layer(bm, pitch, 1, 1, 1);
		break;
	default:
		draw_layer(bm, pitch, 1, 0, -1);
		draw_sprites(bm, pitch, 1);
		draw_layer(bm, pitch, 0, 1, -1);
		break;
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, t.fg, sizeof(t.fg));
	memcpy(s_snap->bg, t.bg, sizeof(t.bg));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	s_snap->scrollx = t.scrollx;
	s_snap->scrolly = t.scrolly;
	s_snap->flip = t.flip;
	rbx_video_frame_done();
}

// ---- frame: the CPUs in quanta from the frame's start; events at vblank and at the sub CPU's 240 Hz ----
static void run_to(int off)
{
	const unsigned long end = (unsigned long)(t.fstart + off);
	if ((long)(s_m.cyc - end) < 0)
		z80_run(&s_m, end, &t.irq_m, 1);
	if (s_mach == M_NINJAKUN || s_mach == M_RAIDERS5) {
		if ((long)(s_s.cyc - end) < 0)
			z80_run(&s_s, end, &t.irq_s, 1);
	}
}

static void sound_to(int cycles)
{
	t.ay_acc += (uint64_t)cycles * s_ay_hz;
	const uint32_t n = (uint32_t)(t.ay_acc / CPU_HZ);
	t.ay_acc %= CPU_HZ;
	if (!n) return;
	int32_t buf[64];
	memset(buf, 0, sizeof(buf));
	const int k0 = ay8910_render(&s_ay[0], n, buf, 64);
	const int k1 = ay8910_render(&s_ay[1], n, buf, 64);
	const int k = k0 > k1 ? k0 : k1;
	for (int j = 0; j < k && s_mix_n < 4096; j++)
		s_mix[s_mix_n++] = buf[j];
}

static void nv_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	const int dual = s_mach == M_NINJAKUN || s_mach == M_RAIDERS5;
	int pos = 0, q = 0, vb = 0, si = 1;
	while (pos < FRAME_CYC) {
		// the next boundary: a quantum, vblank, a sub IRQ
		int next = (int)((int64_t)(q + 1) * FRAME_CYC / (FRAME_CYC / s_quantum));
		if (next > FRAME_CYC) next = FRAME_CYC;
		if (!vb && VB_CYC < next) next = VB_CYC;
		if (dual && si < 4 && si * (FRAME_CYC / 4) < next) next = si * (FRAME_CYC / 4);
		if (next > pos) {
			run_to(next);
			sound_to(next - pos);
			pos = next;
		}
		if (pos >= (int)((int64_t)(q + 1) * FRAME_CYC / (FRAME_CYC / s_quantum))) q++;
		if (!vb && pos == VB_CYC) {
			vb = 1;
			vblank_capture();
			s_m.int_data = 0xff;
			t.irq_m = 1;
		}
		if (dual && si < 4 && pos == si * (FRAME_CYC / 4)) {
			s_s.int_data = 0xff;
			t.irq_s = 1;
			si++;
		}
	}
	t.fstart += FRAME_CYC;
	if (dual) {   // (the 240 Hz IRQ at the frame's end)
		s_s.int_data = 0xff;
		t.irq_s = 1;
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = io_in;
	z->port_out = io_out;
	z->userdata = z;
	z->int_data = 0xff;
}

static void nv_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	cpu_setup(&s_m);
	cpu_setup(&s_s);
	for (int c = 0; c < 2; c++)
		ay8910_reset(&s_ay[c]);
	s_cur = &s_m;
	s_mix_n = 0;
}

static int find_machine(const char *m)
{
	static const char *const names[4] = { "nova2001", "ninjakun", "pkunwar", "raiders5" };
	const char *colon = strchr(m, ':');   // ("machine:init")
	const size_t n = colon ? (size_t)(colon - m) : strlen(m);
	for (int i = 0; i < 4; i++)
		if (strlen(names[i]) == n && !strncmp(m, names[i], n)) return i;
	return -1;
}
static int nv_supported(const char *m) { return find_machine(m) >= 0; }

static void nv_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_spr); rbx_gfx_free(&s_fgt); rbx_gfx_free(&s_bgt);
	free(s_snap); s_snap = NULL;
}

// (lineswap_gfx_roms: address bit `bit` to bit 0, the bits below it up by one)
static int lineswap(uint8_t *src, uint32_t len, int bit)
{
	uint8_t *tmp = malloc(len);
	if (!tmp) return -1;
	const uint32_t mask = (1u << (bit + 1)) - 1;
	for (uint32_t sa = 0; sa < len; sa++)
		tmp[(sa & ~mask) | ((sa << 1) & mask) | ((sa >> bit) & 1)] = src[sa];
	memcpy(src, tmp, len);
	free(tmp);
	return 0;
}

static int decode8(rbx_gfx *g, const uint8_t *rom, uint32_t len)   // (gfx_8x8x4_packed_msb, layout8x8_part)
{
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xo[8], yo[8];
	for (int i = 0; i < 8; i++) { xo[i] = (uint32_t)i * 4; yo[i] = (uint32_t)i * 32; }
	const rbx_gfx_layout l = { 8, 8, 4, planes, xo, yo, 256 };
	return rbx_gfx_decode(g, &l, rom, len);
}

static int decode16(rbx_gfx *g, const uint8_t *rom, uint32_t len)   // (gfx_8x8x4_row_2x2_group_packed_msb)
{
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xo[16], yo[16];
	for (int i = 0; i < 8; i++) {
		xo[i] = (uint32_t)i * 4; xo[i + 8] = 4 * 8 * 8 + (uint32_t)i * 4;
		yo[i] = (uint32_t)i * 32; yo[i + 8] = 4 * 8 * 8 * 2 + (uint32_t)i * 32;
	}
	const rbx_gfx_layout l = { 16, 16, 4, planes, xo, yo, 1024 };
	return rbx_gfx_decode(g, &l, rom, len);
}

static int nv_init(const rbx_game *g)
{
	s_mach = find_machine(g->machine);
	uint32_t g1 = 0, g2 = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *gfx1 = rbx_region("gfx1", &g1), *gfx2 = NULL;
	const int dual = s_mach == M_NINJAKUN || s_mach == M_RAIDERS5;
	s_sub = dual ? rbx_region("sub", &s_sub_size) : NULL;
	if (dual) gfx2 = rbx_region("gfx2", &g2);
	s_prom = dual ? NULL : rbx_region("proms", &ps);
	if (s_mach < 0 || !s_rom || s_rom_size < 0x8000 || !gfx1 || (dual && (!s_sub || !gfx2)) || (!dual && (!s_prom || ps < 0x20))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_mach == M_PKUNWAR || s_mach == M_RAIDERS5) {   // (init_pkunwar / init_raiders5)
		if (lineswap(gfx1, g1, 13) || (gfx2 && lineswap(gfx2, g2, 13))) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
	}
	int rc = decode16(&s_spr, gfx1, g1);
	switch (s_mach) {
	case M_NOVA2001:   // (fg and bg: a quarter of the ROM each, from 0 and 0x4000)
		rc |= decode8(&s_fgt, gfx1, g1 / 4) | decode8(&s_bgt, gfx1 + 0x4000, g1 / 4);
		break;
	case M_NINJAKUN: rc |= decode8(&s_fgt, gfx1, g1) | decode8(&s_bgt, gfx2, g2); break;
	case M_PKUNWAR: rc |= decode8(&s_fgt, gfx1, g1); break;
	default: rc |= decode8(&s_fgt, gfx1, g1 / 4) | decode8(&s_bgt, gfx2, g2); break;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (rc || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		nv_exit();
		return -1;
	}
	if (!dual)   // (nova2001_palette)
		for (int i = 0; i < 0x200; i++) {
			const int e = (i & 0xf) == 1 ? (((i & 0xf0) >> 4) | ((i & 0x100) >> 4)) : ((i & 0x0f) | ((i & 0x100) >> 4));
			s_pen[i] = bbggrrii(s_prom[e]);
		}
	s_spr_base = dual ? 0x200 : 0;
	s_quantum = s_mach == M_NINJAKUN ? FRAME_CYC / 100 : s_mach == M_RAIDERS5 ? FRAME_CYC / 400 : FRAME_CYC / 256;
	static const char *const tags[5] = { "IN0", "IN1", "IN2", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	// AY clocks and gains: nova2001 2 MHz 0.25, ninjakun 3 MHz 0.20, pkunwar / raiders5 1.5 MHz 0.25
	s_ay_hz = s_mach == M_NOVA2001 ? 2000000 : s_mach == M_NINJAKUN ? 3000000 : 1500000;
	const int gain = s_mach == M_NINJAKUN ? 51 : 64;
	for (int c = 0; c < 2; c++) {
		ay8910_init(&s_ay[c], AY8910_TYPE_AY8910, s_ay_hz, AY8910_LEGACY_OUTPUT, gain, 4, 0);
		s_ay[c].user = (void *)(intptr_t)c;
		s_ay[c].port_a_read = ay_pa;
		s_ay[c].port_b_read = ay_pb;
	}
	const int scroll_ay = s_mach == M_NOVA2001 ? 0 : s_mach == M_NINJAKUN ? 1 : -1;
	if (scroll_ay >= 0) {
		s_ay[scroll_ay].port_a_write = ay_wa;
		s_ay[scroll_ay].port_b_write = ay_wb;
	}
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(256, VIS_H, dual ? 768 : 512)) {
		rbx_fail("%s: out of memory", g->set);
		nv_exit();
		return -1;
	}
	nv_reset();
	return 0;
}

static int nv_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "nv", &t, (uint32_t)offsetof(struct nv_state, state_end));
	z80 *zs[2] = { &s_m, &s_s };
	static const char *const tag[2] = { "main", "sub" };
	for (int i = 0; i < 2; i++) {
		z80 z = *zs[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			z.read_byte = rd; z.write_byte = wr; z.port_in = io_in; z.port_out = io_out;
			z.userdata = zs[i]; z.read_map = NULL; z.op_rom = NULL;
			*zs[i] = z;
		}
	}
	static const char *const at[2] = { "ay0", "ay1" };
	for (int c = 0; c < 2; c++)
		rc |= rbx_state_io(ctx, at[c], &s_ay[c], ay8910_state_size());
	return rc ? -1 : 0;
}
static int nv_save(void *ctx) { return nv_state(ctx, 0); }
static int nv_load(void *ctx) { return nv_state(ctx, 1); }

const rbx_driver rbx_drv_nova2001 = { "UPL Nova 2001", nv_init, nv_exit, nv_reset, nv_frame, nv_save, nv_load,
                                      nv_supported, nv_render, NULL };
