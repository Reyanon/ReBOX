/*  Fuuki FG-3 boards (Asura Blade, Asura Buster). Ported from MAME src/mame/fuuki/fuukifg3.cpp, fuukitmap.cpp,
    fuukispr.cpp (BSD-3-Clause, copyright-holders: Paul Priest, David Haywood, Luca Elia).
    A 68EC020 at 20 MHz; three tilemaps (16x16x8, 16x16x8, 8x8x4 double-buffered; their order from a register), zooming
    sprites of 16x16x4 tiles with 4 priorities against the layers and tile banks, both buffered by two frames;
    xRGB_555 palette of 8192; IRQ 1 at line 248, 3 at the vblank, 5 at a programmed line (the raster effects: the
    screen drawn up to that line with the registers of then, MAME's update_partial). A Z80 at 6 MHz with a YMF278B
    (its IRQ), talking with the 68EC020 through 16 bytes of shared RAM.
    320x240 of 256 lines at 60 Hz. (Flip screen not done.)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_prof.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../video/fuukispr.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 20000000
#define Z80_CLOCK 6000000
#define YMF_CLOCK 33868800
#define VIS_W 320
#define VIS_H 240
#define LINES 256
#define FRAME_MHZ 60000
#define HPOS_IRQ16 10   // (the raster IRQ at hpos 320 of 512: 10/16 of a line; the two CPUs run in turns of a line's parts)

static uint8_t *s_rom, *s_zrom, *s_spr, *s_t[3], *s_ymf;
static uint32_t s_rom_size, s_zrom_size, s_spr_size, s_t_size[3], s_ymf_size, s_nt[3], s_nspr;
static int s_port_sys, s_port_in, s_port_dsw1, s_port_dsw2;

static struct fg3_state {   // (on the heap while the game runs)
	uint16_t ram[0x10000];         // 0x400000-0x41ffff
	uint16_t vram[4][0x1000];      // 0x500000-0x507fff (layers 0, 1; layer 2's two buffers)
	uint16_t ram2[0x8000];         // 0x508000-0x517fff
	uint16_t spr[0x1000];          // 0x600000-0x601fff
	uint16_t pal[0x2000];          // 0x700000-0x703fff
	uint16_t buf_spr[2][0x1000];   // (the sprites buffered by two frames)
	uint16_t vregs[0x10], unknown[2], priority;
	uint32_t tilebank, buf_tilebank[2];
	uint8_t shared[0x10];          // Z80 0x7ff0-0x7fff
	uint8_t zram[0x1000];
	uint8_t zbank;
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static z80 s_z80;
static const uint8_t *s_zmap[256];
static int s_ym_irq;
static int32_t *s_mix_l, *s_mix_r;
static int s_mix_n, s_mix_cap;
static unsigned s_vdirty;   // (bit per tile RAM bank written since its last copy)

// the raster effects (MAME: update_partial at the level 5 IRQ): the screen in segments of lines, each with the
// registers of the time it was due and copies of the tile RAM banks (a new copy only when one changed)
#define MAX_LCOPY 96
typedef struct {
	int16_t y0, y1;
	uint16_t vregs[0x10], priority;
	uint8_t vr[4];                 // its copies of the four banks
} fg3_seg;
typedef struct {
	fg3_seg seg[VIS_H];
	int nseg, ncopy;
	uint8_t cur[4];
	uint16_t lay[MAX_LCOPY][0x1000];
} fg3_frame_t;
static fg3_frame_t *s_fr[2];        // [0] the frame being run, [1] the one drawn (swapped at the vblank)
static int s_next_line;
static struct {
	uint16_t spr[0x1000];
	uint16_t pal[0x2000];
	uint32_t tilebank;
} *s_snap;
enum { FG3_PA_68K = RBX_PA_DRV, FG3_PA_Z80, FG3_PA_YMF, FG3_PA_SEG, FG3_PA_END };
static const char *const s_fg3_pa_names[] = { "68020", "z80", "ymf278b", "raster seg" };
static uint8_t *s_pri;   // (the priority map, VIS_W x VIS_H)

// ---- the 68EC020 ----
static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	switch (a & 0xfffffc) {   // (16-bit ports: the same value in both halves of the 32-bit bus)
	case 0x800000: return (uint16_t)rbx_port_read(s_port_sys);
	case 0x810000: return (uint16_t)rbx_port_read(s_port_in);
	case 0x880000: return (uint16_t)rbx_port_read(s_port_dsw1);
	case 0x890000: return (uint16_t)rbx_port_read(s_port_dsw2);
	}
	if (a >= 0x8c0000 && a <= 0x8c001f) return b.vregs[(a - 0x8c0000) >> 1];
	if (a >= 0x8d0000 && a <= 0x8d0003) return b.unknown[(a - 0x8d0000) >> 1];
	if (a == 0x8e0000) return b.priority;
	if (a >= 0x903fe0 && a <= 0x903fff) return b.shared[(a - 0x903fe0) >> 1];   // (umask 0x00ff00ff)
	if (a >= 0x500000 && a <= 0x507fff) return b.vram[(a >> 13) & 3][(a & 0x1fff) >> 1];
	return 0;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a & ~1u);
	return (uint8_t)((a & 1) ? w : w >> 8);
}
static void main_w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
#define COMBINE(x) ((x) = (uint16_t)((v & mask) | ((x) & ~mask)))
	if (a >= 0x500000 && a <= 0x507fff) {   // the tile RAM (written through here to know what changed)
		const int k = (a >> 13) & 3;
		COMBINE(b.vram[k][(a & 0x1fff) >> 1]);
		s_vdirty |= 1u << k;
	} else if (a >= 0x8c0000 && a <= 0x8c001f)
		COMBINE(b.vregs[(a - 0x8c0000) >> 1]);
	else if (a >= 0x8d0000 && a <= 0x8d0003)
		COMBINE(b.unknown[(a - 0x8d0000) >> 1]);
	else if (a == 0x8e0000)
		COMBINE(b.priority);
	else if (a >= 0x903fe0 && a <= 0x903fff) {
		if (mask & 0xff)
			b.shared[(a - 0x903fe0) >> 1] = (uint8_t)v;
	} else if (a == 0xa00000)
		b.tilebank = (b.tilebank & ~((uint32_t)mask << 16)) | ((uint32_t)(v & mask) << 16);
	else if (a == 0xa00002)
		b.tilebank = (b.tilebank & ~(uint32_t)mask) | (uint32_t)(v & mask);
#undef COMBINE
}
static void main_w16(uint32_t a, uint16_t v) { main_w16m(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	main_w16m(a & ~1u, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
}

// ---- the Z80 ----
static void z_bank(void)
{
	for (int p = 0x80; p < 0x100; p++) {
		const uint32_t o = (uint32_t)(b.zbank & 0x0f) * 0x8000 + (uint32_t)(p - 0x80) * 256;
		s_zmap[p] = o + 256 <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x7ff0 && a < 0x8000)
		return b.shared[a - 0x7ff0];
	const uint8_t *p = s_zmap[a >> 8];
	return p ? p[a & 0xff] : 0;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x6000 && a < 0x7000)
		b.zram[a - 0x6000] = v;
	else if (a >= 0x7ff0 && a < 0x8000)
		b.shared[a - 0x7ff0] = v;
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port >= 0x40 && port <= 0x45)
		return rbx_ym_read(0, (uint32_t)(port - 0x40));
	return 0;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port == 0x00) {   // sound_bw_w
		b.zbank = v & 0x0f;
		z_bank();
	} else if (port >= 0x40 && port <= 0x45)
		rbx_ym_write(0, (uint32_t)(port - 0x40), v);
}
static void ym_irq(int state) { s_ym_irq = state; }
static void z_start(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = s_zmap;
}
static void z_map(void)
{
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x60 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (int p = 0x60; p < 0x70; p++)
		s_zmap[p] = b.zram + (p - 0x60) * 256;
	z_bank();
}

// ---- the layers (fuukitmap_device::prepare / draw_layer with tmap_colour_cb), one line ----
static void layer_line(const fg3_frame_t *f, const fg3_seg *sg, int l, int y, uint16_t sx, uint16_t sy, uint8_t pri,
                       uint16_t *d, uint8_t *pp)
{
	if (!s_nt[l])
		return;
	const uint16_t *vram = f->lay[sg->vr[l < 2 ? l : 2 | ((sg->vregs[0x1e / 2] & 0x40) >> 6)]];
	if (l < 2) {   // 16x16x8, 64 x 32 tiles; colour (attr & 0x3f) >> 4 of 256 pens, pen 0xff clear
		const uint8_t *gfx = s_t[l];
		const uint32_t nt = s_nt[l];
		const uint16_t lbase = (uint16_t)(l * 0x400);
		const int ty = (y + sy) & 511;
		const uint16_t *row = vram + (ty >> 4) * 128;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & 1023;
			int n = 16 - (tx & 15);
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t idx = (uint32_t)(tx >> 4);
			const uint16_t attr = row[idx * 2 + 1];
			const uint32_t code = rbx_wrap(row[idx * 2], nt);
			const int py = (attr & 0x80) ? 15 - (ty & 15) : (ty & 15);
			const uint16_t base = (uint16_t)(lbase + ((attr & 0x3f) >> 4) * 256);
			const uint8_t *src = gfx + code * 256 + (uint32_t)py * 16;
			if (attr & 0x40) {
				for (int k = 0, px = 15 - (tx & 15); k < n; k++, px--) {
					const uint8_t pen = src[px];
					if (pen != 0xff) {
						d[x + k] = (uint16_t)(base + pen);
						pp[x + k] |= pri;
					}
				}
			} else {
				for (int k = 0, px = tx & 15; k < n; k++, px++) {
					const uint8_t pen = src[px];
					if (pen != 0xff) {
						d[x + k] = (uint16_t)(base + pen);
						pp[x + k] |= pri;
					}
				}
			}
			x += n;
		}
	} else {   // 8x8x4, 64 x 32 tiles, pen 0x0f clear
		const int ty = (y + sy) & 255;
		const uint16_t *row = vram + (ty >> 3) * 128;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & 511;
			int n = 8 - (tx & 7);
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t idx = (uint32_t)(tx >> 3);
			const uint16_t attr = row[idx * 2 + 1];
			const uint32_t code = rbx_wrap(row[idx * 2], s_nt[2]);
			const int py = (attr & 0x80) ? 7 - (ty & 7) : (ty & 7);
			const int fx = (attr & 0x40) != 0;
			const uint16_t base = (uint16_t)(0xc00 + (attr & 0x3f) * 16);
			const uint8_t *src = s_t[2] + code * 32 + (uint32_t)py * 4;
			for (int k = 0, px0 = tx & 7; k < n; k++, px0++) {
				const int px = fx ? 7 - px0 : px0;
				const uint8_t v = src[px >> 1];
				const uint8_t pen = (px & 1) ? (v & 15) : (v >> 4);
				if (pen == 0x0f)
					continue;
				d[x + k] = (uint16_t)(base + pen);
				pp[x + k] |= pri;
			}
			x += n;
		}
	}
}

// the screen's lines up to upto (inclusive): a segment with the registers and tiles of now (MAME: update_partial)
static void partial(int upto)
{
	if (upto >= VIS_H)
		upto = VIS_H - 1;
	if (upto < s_next_line)
		return;
	fg3_frame_t *f = s_fr[0];
	fg3_seg *sg = &f->seg[f->nseg++];
	sg->y0 = (int16_t)s_next_line;
	sg->y1 = (int16_t)upto;
	memcpy(sg->vregs, b.vregs, sizeof(sg->vregs));
	sg->priority = b.priority;
	const int first = !f->ncopy;   // (the frame's first segment copies all four banks)
	for (int k = 0; k < 4; k++) {
		if (first || (s_vdirty >> k & 1)) {
			if (f->ncopy < MAX_LCOPY)
				f->cur[k] = (uint8_t)f->ncopy++;   // (when full the bank's last copy is rewritten: earlier segments see the new tiles)
			memcpy(f->lay[f->cur[k]], b.vram[k], sizeof(b.vram[k]));
		}
		sg->vr[k] = f->cur[k];
	}
	s_vdirty = 0;
	s_next_line = upto + 1;
}

// one line of the three layers from its segment
static void layers_line(const fg3_frame_t *f, const fg3_seg *sg, int y, uint16_t *d, uint8_t *pp)
{
	static const uint8_t pri_table[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const int pt = (sg->priority & 0x0f) < 6 ? (sg->priority & 0x0f) : 0;
	const int front = pri_table[pt][0], middle = pri_table[pt][1], back = pri_table[pt][2];
	const uint16_t *vr = sg->vregs;
	const uint16_t sy_off = (uint16_t)(vr[0xc / 2] - 0x1f3), sx_off = (uint16_t)(vr[0xe / 2] - 0x3f6);
	uint16_t sx[3], sy[3];
	sy[0] = (uint16_t)(vr[0] + sy_off);
	sx[0] = (uint16_t)(vr[1] + sx_off);
	sy[1] = (uint16_t)(vr[2] + sy_off);
	sx[1] = (uint16_t)(vr[3] + sx_off);
	sy[2] = vr[4];
	sx[2] = vr[5];
	for (int x = 0; x < VIS_W; x++)   // the last pen
		d[x] = 0x800 * 4 - 1;
	memset(pp, 0, VIS_W);
	layer_line(f, sg, back, y, sx[back], sy[back], 1, d, pp);
	layer_line(f, sg, middle, y, sx[middle], sy[middle], 2, d, pp);
	layer_line(f, sg, front, y, sx[front], sy[front], 4, d, pp);
}

#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const fg3_frame_t *f = s_fr[1];
	int k = 0;
	for (int y = y0; y < y1; y++) {
		while (k < f->nseg && f->seg[k].y1 < y)
			k++;
		if (k < f->nseg)
			layers_line(f, &f->seg[k], y, bm + y * pitch, s_pri + y * VIS_W);
	}
	fuukispr_t sc = { s_spr, s_nspr, 0x800, 1, s_snap->tilebank };
	fuukispr_draw(&sc, s_snap->spr, bm, pitch, s_pri, VIS_W, y0, y1);
}

static void fg3_render(void)
{
	for (int i = 0; i < 0x2000; i++) {   // xRGB_555
		const uint16_t c = s_snap->pal[i];
		const int r = (c >> 10) & 31, g = (c >> 5) & 31, bb = c & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bb << 3 | bb >> 2));
	}
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= BANDS)
			break;
		run_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int fg3_render_help(int helper)
{
	const int one = helper & 0x100;
	helper &= 0xff;
	if (helper < 1 || helper > 2 || !__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		for (;;) {
			const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
			if (bnd >= BANDS)
				break;
			run_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

// the vblank: the screen's last lines (sprites from the buffer of two frames ago), the copy for the render, the
// buffers moved on (screen_vblank), IRQ 3
static void vblank(void)
{
	partial(VIS_H - 1);
	s_next_line = 0;
	if (!rbx_video_skipping()) {
		rbx_video_wait_idle();
		fg3_frame_t *t = s_fr[1];   // (the render's frame becomes the next one run)
		s_fr[1] = s_fr[0];
		s_fr[0] = t;
		memcpy(s_snap->spr, b.buf_spr[1], sizeof(b.buf_spr[1]));
		memcpy(s_snap->pal, b.pal, sizeof(b.pal));
		s_snap->tilebank = b.buf_tilebank[1];
	}
	s_fr[0]->nseg = s_fr[0]->ncopy = 0;
	rbx_video_frame_done();
	b.buf_tilebank[1] = b.buf_tilebank[0];
	b.buf_tilebank[0] = b.tilebank;
	memcpy(b.buf_spr[1], b.buf_spr[0], sizeof(b.buf_spr[0]));
	memcpy(b.buf_spr[0], b.spr, sizeof(b.spr));
	m68k_bus_hold_irq(3);
}

static void fg3_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			rbx_prof_set(RBX_PA_DRIVER);
			vblank();
		}
		if (line == 248)
			m68k_bus_hold_irq(1);
		for (int s = 0; s < 2; s++) {   // (hpos 0-319, then 320-511)
			const uint32_t part = s ? 16 - HPOS_IRQ16 : HPOS_IRQ16;
			rbx_prof_set(FG3_PA_68K);
			m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK * part, FRAME_MHZ, LINES * 16));
			rbx_prof_set(FG3_PA_Z80);
			const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK * part, FRAME_MHZ, LINES * 16);
			z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
			// the raster IRQ at hpos 320, the screen drawn up to its line first (screen time_until_pos takes the line
			// modulo the height)
			if (!s && line == b.vregs[0x1c / 2] % LINES) {
				rbx_prof_set(FG3_PA_SEG);
				partial(line);
				m68k_bus_hold_irq(5);
			}
		}
		rbx_prof_set(FG3_PA_YMF);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YMF_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += rbx_ym_advance_lr(0, clocks, s_mix_l + s_mix_n, s_mix_r + s_mix_n, s_mix_cap - s_mix_n);
	}
	rbx_ym_async_take_lr(0, s_mix_l, s_mix_r, s_mix_n);
	rbx_prof_set(RBX_PA_DRIVER);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put_stereo(s_mix_l[i], s_mix_r[i]);
	if (s_mix_n > 0) {
		memset(s_mix_l, 0, sizeof(int32_t) * (size_t)s_mix_n);
		memset(s_mix_r, 0, sizeof(int32_t) * (size_t)s_mix_n);
	}
	s_mix_n = 0;
	b.frame++;
}

static void fg3_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	s_ym_irq = 0;
	s_next_line = 0;
	s_vdirty = 0;
	s_fr[0]->nseg = s_fr[0]->ncopy = s_fr[1]->nseg = s_fr[1]->ncopy = 0;
	z_map();
	z_start();
	rbx_ym_reset(0);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void fg3_exit(void)
{
	rbx_ym_exit(0);
	free(s_mix_l);
	s_mix_l = NULL;
	free(s_mix_r);
	s_mix_r = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_fr[0]);
	free(s_fr[1]);
	s_fr[0] = s_fr[1] = NULL;
	free(s_bp);   // (last: the render thread and the saves are done with it)
	s_bp = NULL;
}

static int fg3_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct fg3_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("soundcpu", &s_zrom_size);
	s_spr = rbx_region("fuukispr", &s_spr_size);
	s_t[0] = rbx_region("tiles_l0", &s_t_size[0]);
	s_t[1] = rbx_region("tiles_l1", &s_t_size[1]);
	s_t[2] = rbx_region("tiles_bg", &s_t_size[2]);
	s_ymf = rbx_region("ymf", &s_ymf_size);
	if (!s_rom || !s_zrom || !s_spr || !s_t[0] || !s_t[1] || !s_t[2] || !s_ymf) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_nt[0] = s_t_size[0] / 256;
	s_nt[1] = s_t_size[1] / 256;
	s_nt[2] = s_t_size[2] / 32;
	s_nspr = s_spr_size / 128;
	fuuki_decode_16x16x8(s_t[0], s_t_size[0]);
	fuuki_decode_16x16x8(s_t[1], s_t_size[1]);
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&b, 0, sizeof(b));
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_bus_reset_map();
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	m68k_bus_map(0, 0x1fffff, s_rom, s_rom_size < 0x200000 ? s_rom_size : 0x200000, 1, 0);
	m68k_bus_map(0x400000, 0x41ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x500000, 0x507fff, b.vram, sizeof(b.vram), 1, 0);   // (written through main_w16m)
	m68k_bus_map(0x508000, 0x517fff, b.ram2, sizeof(b.ram2), 1, 1);
	m68k_bus_map(0x600000, 0x601fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x700000, 0x703fff, b.pal, sizeof(b.pal), 1, 1);
	rbx_prof_name(RBX_PA_DRV, s_fg3_pa_names, FG3_PA_END - RBX_PA_DRV);
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_in = rbx_port_find("INPUTS");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_snap = calloc(1, sizeof(*s_snap));
	s_pri = (uint8_t *)calloc(VIS_W * VIS_H, 1);
	s_fr[0] = (fg3_frame_t *)calloc(1, sizeof(fg3_frame_t));
	s_fr[1] = (fg3_frame_t *)calloc(1, sizeof(fg3_frame_t));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YMF278B;
	yc.clock = YMF_CLOCK;
	yc.adpcma = s_ymf;
	yc.adpcma_size = s_ymf_size;
	yc.gain[0] = 128;   // DO0 0.50
	yc.gain[1] = 102;   // DO1 0.40
	yc.gain[2] = 128;   // DO2 0.50
	yc.irq = ym_irq;
	if (!s_snap || !s_pri || !s_fr[0] || !s_fr[1] || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 2)) {
		rbx_fail("%s: out of memory", g->set);
		fg3_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix_l = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix_l || !s_mix_r || rbx_audio_setup_stereo(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x2000)) {
		rbx_fail("%s: out of memory", g->set);
		fg3_exit();
		return -1;
	}
	fg3_reset();
	return 0;
}

static int fg3_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	z80 z = s_z80;
	int32_t ymirq = s_ym_irq;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "fg3", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "ymirq", &ymirq, sizeof(ymirq));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		s_z80 = z;
		s_ym_irq = ymirq;
		z_map();
		s_next_line = 0;
		s_vdirty = 0;
		s_fr[0]->nseg = s_fr[0]->ncopy = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int fg3_save(void *ctx) { return fg3_state(ctx, 0); }
static int fg3_load(void *ctx) { return fg3_state(ctx, 1); }
static int fg3_supported(const char *machine) { return !strcmp(machine, "fuuki32"); }

const rbx_driver rbx_drv_fuukifg3 = { "Fuuki FG-3", fg3_init, fg3_exit, fg3_reset, fg3_frame, fg3_save, fg3_load,
                                      fg3_supported, fg3_render, fg3_render_help, .skip_ok = 1 };
