/*  Galactic Storm, ported from MAME src/mame/taito/galastrm.cpp (BSD-3-Clause, copyright-holders: Hau; based on
    gunbustr.cpp by Bryan McPhail and David Graves).
    68EC020 16 MHz (Musashi), TC0510NIO I/O, EEPROM 93C46, ADC0809 stick, TC0480SCP tilemaps, TC0100SCN (text layer only:
    its tile ROM is blank), TC0110PCR palette, zoomed 16x16 sprite chunks built through the sprite map ROM, and the
    TC0610: the TC0480SCP layers with the sprites behind are drawn to a work bitmap that the TC0610 maps through one
    rotated / zoomed quad (MAME tc0610_rotate_draw; an affine map here, no per pixel division) onto the screen of the
    next frame. Sound: Taito EN board (machine/taito_en.c).
    MAME's screen is 512x400 with the visible area at (96, 84): the chips draw with their x offsets moved by 96 so
    bitmap column 0 is screen x 96, and the work bitmap is drawn only where the quad reads it (per row: its columns
    the quad reads). The drawing is split into row bands for the render thread and its helpers (ADR-562), and the main
    CPU's vblank wait loop is skipped within a slice (m68k_spin: the same cycles and state).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m68k_spin.h"
#include "../../machine/eeprom93c46.h"
#include "../../machine/adc0808.h"
#include "../machine/taito_en.h"
#include "../video/tc0480scp.h"
#include "../video/tc0100scn.h"
#include "../../video/zoomgfx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define RATE_MHZ 60000
#define MAIN_CLOCK 16000000
#define FULL_W 512                // (MAME's screen bitmap)
#define FULL_H 400
#define VIS_X0 96
#define VIS_Y0 84
#define SCREEN_W 320
#define VIS_H 232
#define TMP_PITCH 640             // (the work bitmap: two 320 pixel passes of the TC0480SCP cover 512)
#define MAX_SPR 0x4000

static uint8_t *s_rom;
static uint32_t s_rom_size;
static const uint16_t *s_sprmap;   // (little-endian words: ROM_REGION16_LE)
static uint32_t s_sprmap_words;
static struct {
	uint8_t ram[0x20000];       // 0x200000-0x21ffff
	uint16_t spr[0x2000];       // 0x300000-0x303fff
	uint16_t pcr[0x1000];       // TC0110PCR
	uint16_t pcr_addr;
	int16_t tc0610[2][8];
	uint16_t tc0610_addr[2];
	uint8_t nio[8];
	int frame_counter;
} *s_m;
static tc0480scp_t *s_scp, *s_snap_scp;
static tc0100scn_t *s_scn, *s_snap_scn;
static m68k_spin_t s_spin;          // (the main CPU's polling loops: its vblank wait at 0xfae)
static zoomgfx_t s_gfx;
static eeprom93c46_t s_eeprom;
static char s_nv_path[512];
static adc0808_t s_adc;
static int s_port_in0, s_port_in1, s_port_in2, s_port_stick[2];
static uint64_t s_cpu_frac, s_adc_frac;
static struct {
	uint16_t spr[0x2000];
	uint16_t pcr[0x1000];
	int16_t rot[8];
} *s_snap;
static uint8_t *s_pribuf;
static uint16_t *s_tmp, *s_poly;   // (the work bitmap; the quad's output shown in the next frame)
static uint8_t *s_tpri;

typedef struct { uint32_t code, color; int flipx, flipy, x, y, zx, zy, pri; } tempsprite_t;
static tempsprite_t *s_list, *s_list_end;

static inline uint16_t w16(const uint8_t *m, uint32_t o) { return *(const uint16_t *)(m + (o & ~1u)); }

// ---- TC0510NIO: 2 IN0 (frame counter at bit 1), 3 IN1 (EEPROM DO at bit 7), 4 coin latch, 7 IN2 ----
static uint8_t nio_read(int o)
{
	switch (o) {
	case 2:
		rbx_port_custom(s_port_in0, 0x02, s_m->frame_counter ? 0x02 : 0);
		return (uint8_t)rbx_port_read(s_port_in0);
	case 3:   // (bit 0, MAME's commented out freeze input, reads 0)
		rbx_port_custom(s_port_in1, 0x80, eeprom_do(&s_eeprom) ? 0x80 : 0);
		return (uint8_t)(rbx_port_read(s_port_in1) & 0xfe);
	case 4: return s_m->nio[4];
	case 7: return (uint8_t)rbx_port_read(s_port_in2);
	}
	return 0;
}

static void nio_write(int o, uint8_t v)
{
	s_m->nio[o & 7] = v;
	if (o == 3)   // EEPROM: bit 4 chip select, bit 5 clock, bit 6 data in
		eeprom_write_lines(&s_eeprom, (v >> 4) & 1, (v >> 5) & 1, (v >> 6) & 1);
}

static uint8_t dev_read8(uint32_t a)
{
	if (a >= 0x400000 && a <= 0x400007) return nio_read((int)(a & 7));
	if (a >= 0x500000 && a <= 0x500007) {
		uint8_t v = adc0808_data_r(&s_adc);
		m68k_bus_set_line(6, 0);   // (the EOC flip-flop cleared)
		return v;
	}
	return 0;
}

static void dev_write8(uint32_t a, uint8_t v)
{
	if (a >= 0x400000 && a <= 0x400007) { nio_write((int)(a & 7), v); return; }
	if (a >= 0x500000 && a <= 0x500007) { adc0808_start(&s_adc, (int)(a & 7)); return; }
}

static uint16_t read16(uint32_t a)
{
	if (a >= 0x830000 && a <= 0x83002f) return tc0480scp_ctrl_r(s_scp, (int)((a - 0x830000) >> 1));
	if (a >= 0xd20000 && a <= 0xd2000f) return tc0100scn_ctrl_r(s_scn, (int)((a - 0xd20000) >> 1));
	if (a >= 0x900000 && a <= 0x900003) return (a & 2) ? s_m->pcr[s_m->pcr_addr] : 0xff;
	return (uint16_t)(dev_read8(a) << 8 | dev_read8(a + 1));
}

static uint8_t read8(uint32_t a)
{
	if ((a >= 0x830000 && a <= 0x83002f) || (a >= 0xd20000 && a <= 0xd2000f) || (a >= 0x900000 && a <= 0x900003)) {
		uint16_t v = read16(a & ~1u);
		return (uint8_t)((a & 1) ? v : v >> 8);
	}
	return dev_read8(a);
}

static void write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	if (a >= 0x830000 && a <= 0x83002f) { tc0480scp_ctrl_w(s_scp, (int)((a - 0x830000) >> 1), v, mask); return; }
	if (a >= 0xd20000 && a <= 0xd2000f) { tc0100scn_ctrl_w(s_scn, (int)((a - 0xd20000) >> 1), v, mask); return; }
	if (a >= 0x600000 && a <= 0x6007ff) { ten_dpram_w((a - 0x600000) & ~1u, v, mask); return; }
	if (a >= 0x900000 && a <= 0x900003) {   // TC0110PCR (shift 0; the data taken whole, as MAME)
		if (!(a & 2))
			s_m->pcr_addr = (uint16_t)(v & 0xfff);
		else
			s_m->pcr[s_m->pcr_addr] = v;
		return;
	}
	if ((a >= 0xb00000 && a <= 0xb00003) || (a >= 0xc00000 && a <= 0xc00003)) {   // TC0610 x2
		const int chip = a >= 0xc00000;
		if (!(a & 2))
			s_m->tc0610_addr[chip] = v;
		else if (s_m->tc0610_addr[chip] < 8)
			s_m->tc0610[chip][s_m->tc0610_addr[chip]] = (int16_t)v;
		return;
	}
	if (mask & 0xff00) dev_write8(a, (uint8_t)(v >> 8));
	if (mask & 0x00ff) dev_write8(a + 1, (uint8_t)v);
}

static void write16(uint32_t a, uint16_t v) { write16m(a, v, 0xffff); }
static void write8(uint32_t a, uint8_t v)
{
	if (a & 1)
		write16m(a & ~1u, v, 0x00ff);
	else
		write16m(a, (uint16_t)(v << 8), 0xff00);
}

// ---- video (MAME galastrm.cpp) ----
static void sprites_pre(int x_offs, int y_offs)
{
	const uint16_t *sp = s_snap->spr;
	tempsprite_t *s = s_list;
	for (int offs = 0x1000 - 4; offs >= 0; offs -= 4) {
		uint32_t data = (uint32_t)sp[offs * 2] << 16 | sp[offs * 2 + 1];
		int flipx = (data & 0x00800000) >> 23;
		int zoomx = (data & 0x007f0000) >> 16;
		const uint32_t tilenum = data & 0x00007fff;
		if (!tilenum)
			continue;
		data = (uint32_t)sp[(offs + 2) * 2] << 16 | sp[(offs + 2) * 2 + 1];
		const int priority = (data & 0x000c0000) >> 18;
		const uint32_t color = (data & 0x0003fc00) >> 10;
		int x = data & 0x000003ff;
		data = (uint32_t)sp[(offs + 3) * 2] << 16 | sp[(offs + 3) * 2 + 1];
		const int dblsize = (data & 0x00040000) >> 18;
		int flipy = (data & 0x00020000) >> 17;
		int zoomy = (data & 0x0001fc00) >> 10;
		int y = data & 0x000003ff;
		const int dimension = dblsize * 2 + 2;
		const int total_chunks = (dblsize * 3 + 1) << 2;
		const uint32_t map_offset = tilenum << 2;
		zoomx += 1;
		zoomy += 1;
		if (x > 713) x -= 1024;
		if (y < 117) y += 512;
		y = -y & 0x3ff;
		x -= x_offs;
		y += y_offs;
		if (flipy)
			y += 128 - zoomy;
		for (int chunk = 0; chunk < total_chunks; chunk++) {
			const int j = chunk / dimension, k = chunk % dimension;
			const int px = flipx ? dimension - 1 - k : k;
			const int py = flipy ? dimension - 1 - j : j;
			const uint32_t mo = map_offset + (uint32_t)px + ((uint32_t)py << (dblsize + 1));
			const uint32_t code = mo < s_sprmap_words ? s_sprmap[mo] : 0xffff;
			if (code == 0xffff)
				continue;
			const int curx = x + ((k * zoomx) / dimension);
			const int cury = y + ((j * zoomy) / dimension);
			const int zx = x + (((k + 1) * zoomx) / dimension) - curx;
			const int zy = y + (((j + 1) * zoomy) / dimension) - cury;
			if (s >= s_list + MAX_SPR)
				break;
			s->code = code; s->color = color; s->flipx = !flipx; s->flipy = flipy;
			s->x = curx; s->y = cury; s->zx = zx << 12; s->zy = zy << 12; s->pri = priority;
			s++;
		}
	}
	s_list_end = s;
}

// the sprites of one pass (priority 0: those with primask 0, else the others), back to front; target x0 = screen x of
// the bitmap's column 0
static void draw_sprites(const zoomgfx_target *t, int x0, int priority)
{
	static const uint32_t primasks[4] = { 0xfffc, 0xfff0, 0xff00, 0x0 };
	for (tempsprite_t *s = s_list_end; s != s_list;) {
		s--;
		if ((priority != 0) != (s->pri != 0))
			continue;
		if (s->y > t->y1 || s->y + (s->zy >> 12) < t->y0)   // (outside the band's rows: zy >> 12 lines high)
			continue;
		zoomgfx_draw(&s_gfx, t, s->code, s->color * 16, s->flipx, s->flipy, s->x - x0, s->y, (uint32_t)s->zx,
		             (uint32_t)s->zy, 1, primasks[s->pri] | 1u << 31);
	}
}

// MAME's zoom search: the steps of (sx, sy) / 4096 until the length reaches half (the loops counted, not iterated)
static int zoom_steps(int sx, int sy, float half)
{
	if (sx == 0 && sy == 0)
		return 0;
	const double len = sqrt((double)sx * sx + (double)sy * sy) / 4096.0;
	int n = (int)(half / len);
	if (n > 2)
		n -= 2;
	else
		n = 0;
	for (;;) {
		const float px = (float)(n * sx), py = (float)(n * sy);
		if (!(sqrtf(powf(px / 4096.0f, 2.0f) + powf(py / 4096.0f, 2.0f)) < half))
			return n;
		n++;
	}
}

// the work bitmap (screen x bx0..bx1, y by0..by1) through the quad onto s_poly; MAME tc0610_rotate_draw with
// tc0610_draw_scanline (u, v at pixel centres, 16.16)
static void rotate_draw(const int16_t *reg, int *out_bx0, int *out_by0, int *out_bw, int *out_bh, float m[6])
{
	const int rzx = reg[2], rzy = reg[3];
	const int lx = FULL_W, ly = FULL_H;
	int zx = 0, zy = 0, pxx = 0, pyx = 0;
	if (rzx != 0 || rzy != 0) {
		zx = zoom_steps(rzx, rzy, (float)(lx / 2));
		pxx = zx * rzx;
		zy = zoom_steps(rzx, -rzy, (float)(ly / 2));
		pyx = zy * -rzy;
	}
	const float zsn = ((float)pyx / 4096.0f) / (float)(ly / 2);
	const float zcs = ((float)pxx / 4096.0f) / (float)(lx / 2);
	*out_bw = 0;
	// the quad: (a, b) in [-zx, zx - 1] x [-zy, zy - 1] at (a zcs - b zsn, a zsn + b zcs) + the centre, u along a
	// over 0 .. lx - 1, v along b over 0 .. ly - 1: invert that affine map
	const float det = zcs * zcs + zsn * zsn;
	if (det == 0.0f || zx < 1 || zy < 1 || 2 * zx - 1 <= 0 || 2 * zy - 1 <= 0)
		return;
	const float su = (float)(lx - 1) * 65536.0f / (float)(2 * zx - 1), sv = (float)(ly - 1) * 65536.0f / (float)(2 * zy - 1);
	// a = (dx zcs + dy zsn) / det, b = (dy zcs - dx zsn) / det; u = (a + zx) su, v = (b + zy) sv
	m[0] = zcs / det * su; m[1] = zsn / det * su; m[2] = (float)zx * su;
	m[3] = -zsn / det * sv; m[4] = zcs / det * sv; m[5] = (float)zy * sv;
	// the texture rectangle the visible pixels can read
	float umin = 1e30f, umax = -1e30f, vmin = 1e30f, vmax = -1e30f;
	for (int c = 0; c < 4; c++) {
		const float dx = (float)((c & 1) ? VIS_X0 + SCREEN_W : VIS_X0) - (float)(lx / 2);
		const float dy = (float)((c & 2) ? VIS_Y0 + VIS_H : VIS_Y0) - (float)(ly / 2);
		const float u = m[0] * dx + m[1] * dy + m[2], v = m[3] * dx + m[4] * dy + m[5];
		if (u < umin) umin = u;
		if (u > umax) umax = u;
		if (v < vmin) vmin = v;
		if (v > vmax) vmax = v;
	}
	int x0 = (int)floorf(umin / 65536.0f) - 1, x1 = (int)floorf(umax / 65536.0f) + 1;
	int y0 = (int)floorf(vmin / 65536.0f) - 1, y1 = (int)floorf(vmax / 65536.0f) + 1;
	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 > lx - 1) x1 = lx - 1;
	if (y1 > ly - 1) y1 = ly - 1;
	if (x1 < x0 || y1 < y0)
		return;
	*out_bx0 = x0;
	*out_by0 = y0;
	*out_bw = x1 - x0 + 1;
	*out_bh = y1 - y0 + 1;
}

// The frame is drawn in two passes of row bands (the render thread and the threads waiting for it or helping take the
// bands, as jchan.c / lordgun.c): A, the work bitmap's rows (its layers and sprites); then, once all of A is done, B,
// the screen's rows (the previous quad shown, this frame's quad sampled from the whole work bitmap, the front layers).
// Each band does the same per row work as the whole frame did, in the same order: the same pixels.
#define GS_BANDS 8
static struct {
	int bx0, by0, bw, bh;
	float m[6];
	int layer[5];
	uint8_t pr[4];
	int prifix;
} s_fr;   // (the frame being drawn: set before the bands start)
static int s_band_next, s_band_a_left, s_band_left, s_band_active, s_band_helpers;
static int16_t s_span[FULL_H][2];   // (the work bitmap's columns the quad reads, per row: first, last; empty first > last)

// the columns each work bitmap row is read at: the screen's pixel centres map to a parallelogram of the work bitmap;
// its slice by the row (widened by 2 rows and 2 columns each way: the quad's 16.16 stepping is within a pixel of
// the exact map) bounds the reads
static void quad_spans(void)
{
	const float *m = s_fr.m;
	float cu[4], cv[4];
	for (int c = 0; c < 4; c++) {
		const int i = c == 1 || c == 2, j = c >= 2;   // (in order round the rectangle)
		const float dx = (float)(VIS_X0 + (i ? SCREEN_W - 1 : 0)) + 0.5f - (float)(FULL_W / 2);
		const float dy = (float)(VIS_Y0 + (j ? VIS_H - 1 : 0)) + 0.5f - (float)(FULL_H / 2);
		cu[c] = (m[0] * dx + m[1] * dy + m[2]) / 65536.0f;
		cv[c] = (m[3] * dx + m[4] * dy + m[5]) / 65536.0f;
	}
	for (int r = 0; r < s_fr.bh; r++) {
		const float lo = (float)(s_fr.by0 + r - 2), hi = (float)(s_fr.by0 + r + 3);
		float umin = 1e30f, umax = -1e30f;
		for (int c = 0; c < 4; c++) {   // (each edge's part within lo <= v <= hi)
			const int d = (c + 1) & 3;
			float u0 = cu[c], v0 = cv[c], u1 = cu[d], v1 = cv[d];
			if (v0 > v1) {
				float t = u0; u0 = u1; u1 = t;
				t = v0; v0 = v1; v1 = t;
			}
			if (v1 < lo || v0 > hi)
				continue;
			float ua = u0, ub = u1;
			if (v1 - v0 > 1e-6f) {
				const float k = (u1 - u0) / (v1 - v0);
				if (v0 < lo) ua = u0 + (lo - v0) * k;
				if (v1 > hi) ub = u0 + (hi - v0) * k;
			}
			if (ua < umin) umin = ua;
			if (ua > umax) umax = ua;
			if (ub < umin) umin = ub;
			if (ub > umax) umax = ub;
		}
		int xa = 1, xb = 0;
		if (umin <= umax) {
			xa = (int)floorf(umin) - s_fr.bx0 - 2;
			xb = (int)floorf(umax) - s_fr.bx0 + 2;
			if (xa < 0) xa = 0;
			if (xb > s_fr.bw - 1) xb = s_fr.bw - 1;
		}
		s_span[r][0] = (int16_t)xa;
		s_span[r][1] = (int16_t)xb;
	}
}

static void band_a(int band)
{
	const tc0480scp_t *scp = s_snap_scp;
	const int ra = s_fr.bh * band / GS_BANDS, rb = s_fr.bh * (band + 1) / GS_BANDS;
	if (ra >= rb)
		return;
	// a row at a time, its four layers (the row stays in the cache), only the columns the quad reads in that row (one
	// call of that width: the same pixels as the 320 pixel passes; the other columns are never read)
	for (int r = ra; r < rb; r++) {
		const int xa = s_span[r][0], n = s_span[r][1] - xa + 1;
		if (n <= 0)
			continue;
		uint16_t *t = s_tmp + r * TMP_PITCH + xa;
		uint8_t *p = s_tpri + r * TMP_PITCH + xa;
		memset(t, 0, (size_t)n * 2);
		memset(p, 0, (size_t)n);
		for (int l = 0; l < 4; l++)
			tc0480scp_draw_at(scp, s_fr.layer[l], scp->x_offset + s_fr.bx0 + xa, n, t, p, TMP_PITCH, s_fr.by0 + r, 1,
			                  s_fr.pr[l], 0);
		if (s_fr.prifix)
			for (int x = 0; x < n; x++)
				if (!(p[x] & 0x02) && t[x])
					p[x] |= 0x04;
	}
	const zoomgfx_target tt = { s_tmp, s_tpri, TMP_PITCH, 0, s_fr.by0 + ra, s_fr.bw - 1, s_fr.by0 + rb - 1, s_fr.by0, 0 };
	draw_sprites(&tt, s_fr.bx0, 1);
}

static void band_b(int band)
{
	const tc0480scp_t *scp = s_snap_scp;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int ya = VIS_H * band / GS_BANDS, yb = VIS_H * (band + 1) / GS_BANDS;
	// the screen: the TC0100SCN background layers (blank tile ROM: nothing), the previous frame's quad
	for (int y = ya; y < yb; y++) {
		memcpy(bm + y * pitch, s_poly + y * SCREEN_W, SCREEN_W * 2);   // (copybitmap_trans over 0: the same)
		memset(s_poly + y * SCREEN_W, 0, SCREEN_W * 2);
	}
	if (s_fr.bw > 0) {
		// the quad: u, v at the pixel centres, 16.16, as MAME's scanline loop (u += dudx)
		const float *m = s_fr.m;
		const int bx0 = s_fr.bx0, by0 = s_fr.by0, bw = s_fr.bw, bh = s_fr.bh;
		const int32_t dudx = (int32_t)m[0], dvdx = (int32_t)m[3];
		const uint32_t umax = (uint32_t)(FULL_W - 1) << 16, vmax = (uint32_t)(FULL_H - 1) << 16;
		for (int y = ya; y < yb; y++) {
			const float dy = (float)(VIS_Y0 + y) + 0.5f - (float)(FULL_H / 2);
			const float dx = (float)VIS_X0 + 0.5f - (float)(FULL_W / 2);
			int32_t u = (int32_t)(m[0] * dx + m[1] * dy + m[2]);
			int32_t v = (int32_t)(m[3] * dx + m[4] * dy + m[5]);
			uint16_t *d = s_poly + y * SCREEN_W;
			for (int x = 0; x < SCREEN_W; x++, u += dudx, v += dvdx) {
				if ((uint32_t)u > umax || (uint32_t)v > vmax)
					continue;
				int tx = (u >> 16) - bx0, ty = (v >> 16) - by0;
				if (tx < 0 || ty < 0 || tx >= bw || ty >= bh)
					continue;
				d[x] = s_tmp[ty * TMP_PITCH + tx];
			}
		}
	}
	// over it: the sprites with primask 0, the TC0480SCP text layer, the TC0100SCN text layer
	memset(s_pribuf + ya * pitch, 0, (size_t)pitch * (yb - ya));
	const zoomgfx_target t = { bm, s_pribuf, pitch, 0, VIS_Y0 + ya, SCREEN_W - 1, VIS_Y0 + yb - 1, VIS_Y0, 0 };
	draw_sprites(&t, VIS_X0, 0);
	tc0480scp_draw_at(scp, s_fr.layer[4], scp->x_offset + VIS_X0, SCREEN_W, bm + ya * pitch, s_pribuf + ya * pitch, pitch,
	                  VIS_Y0 + ya, yb - ya, 0, 0);
	tc0100scn_draw(s_snap_scn, 2, bm + ya * pitch, s_pribuf + ya * pitch, pitch, VIS_Y0 + ya, yb - ya, 0);
}

// one band (pass B's wait for pass A to end: all of A's bands were taken before, only those being drawn are left)
static void band_do(int bnd)
{
	if (bnd < GS_BANDS) {
		band_a(bnd);
		__atomic_sub_fetch(&s_band_a_left, 1, __ATOMIC_ACQ_REL);
	} else {
		while (__atomic_load_n(&s_band_a_left, __ATOMIC_ACQUIRE) > 0)
			;
		band_b(bnd - GS_BANDS);
	}
	__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
}

static void galastrm_render(void)
{
	for (int i = 0; i < 4096; i++) {   // xRGB_555
		uint16_t d = s_snap->pcr[i];
		int r = (d >> 10) & 31, g = (d >> 5) & 31, b = d & 31;
		rbx_video.palette[i] = (uint32_t)(((r << 3) | (r >> 2)) << 16 | ((g << 3) | (g >> 2)) << 8 | ((b << 3) | (b >> 2)));
	}
	const int priority = tc0480scp_bg_priority(s_snap_scp);
	int *layer = s_fr.layer;
	layer[0] = (priority >> 12) & 15;
	layer[1] = (priority >> 8) & 15;
	layer[2] = (priority >> 4) & 15;
	layer[3] = priority & 15;
	layer[4] = 4;
	if (layer[0] == 0 && layer[1] == 3 && layer[2] == 2 && layer[3] == 1) {
		s_fr.pr[0] = 1; s_fr.pr[1] = 4; s_fr.pr[2] = 4; s_fr.pr[3] = 4;
	} else {
		s_fr.pr[0] = 1; s_fr.pr[1] = 2; s_fr.pr[2] = 4; s_fr.pr[3] = 8;
	}
	s_fr.prifix = layer[0] == 3 && layer[1] == 0 && layer[2] == 1 && layer[3] == 2;
	sprites_pre(42 - 96, -571 + 60);   // (MAME X_OFFSET 96, Y_OFFSET 60: full screen coordinates)
	// the work bitmap, only where the quad reads it
	s_fr.bx0 = s_fr.by0 = s_fr.bw = s_fr.bh = 0;
	rotate_draw(s_snap->rot, &s_fr.bx0, &s_fr.by0, &s_fr.bw, &s_fr.bh, s_fr.m);
	if (s_fr.bw > 0)
		quad_spans();
	const int na = s_fr.bw > 0 ? GS_BANDS : 0;   // (no work bitmap: pass B only)
	__atomic_store_n(&s_band_a_left, na, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, na + GS_BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_next, GS_BANDS - na, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= 2 * GS_BANDS)
			break;
		band_do(bnd);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int galastrm_render_help(int helper)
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
			if (bnd >= 2 * GS_BANDS)
				break;
			band_do(bnd);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, s_m->spr, sizeof(s_m->spr));
	memcpy(s_snap->pcr, s_m->pcr, sizeof(s_m->pcr));
	memcpy(s_snap->rot, s_m->tc0610[1], sizeof(s_snap->rot));
	tc0480scp_copy(s_snap_scp, s_scp);
	tc0100scn_copy(s_snap_scn, s_scn);
	rbx_video_frame_done();
}

// ---- init / frame ----
static void galastrm_reset(void)
{
	memset(s_m, 0, sizeof(*s_m));
	rbx_video_wait_idle();
	if (s_poly)
		memset(s_poly, 0, (size_t)SCREEN_W * VIS_H * 2);
	tc0480scp_reset(s_scp);
	tc0100scn_reset(s_scn);
	adc0808_reset(&s_adc);
	ten_reset(1);
	ten_set_reset_line(0);   // (the sound CPU runs from power on)
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	m68k_spin_clear(&s_spin);
	s_cpu_frac = s_adc_frac = 0;
}

static void galastrm_exit(void);

static int galastrm_init(const rbx_game *g)
{
	if (!s_m && !(s_m = calloc(1, sizeof(*s_m)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t ssize = 0, gsize = 0, msize = 0, nsize = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *scp_gfx = rbx_region("tc0480scp", &gsize);
	uint8_t *scn_gfx = rbx_region("tc0100scn", &nsize);
	uint8_t *spr = rbx_region("sprites", &ssize);
	s_sprmap = (const uint16_t *)rbx_region("sprmaprom", &msize);
	s_sprmap_words = msize / 2;
	if (!s_rom || !scp_gfx || !scn_gfx || !spr || !s_sprmap) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_snap_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_scn = (tc0100scn_t *)calloc(1, sizeof(tc0100scn_t));
	s_snap_scn = (tc0100scn_t *)calloc(1, sizeof(tc0100scn_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_list = (tempsprite_t *)malloc(sizeof(tempsprite_t) * MAX_SPR);
	s_list_end = s_list;
	s_tmp = (uint16_t *)calloc((size_t)TMP_PITCH * FULL_H, 2);
	s_tpri = (uint8_t *)calloc((size_t)TMP_PITCH, FULL_H);
	s_poly = (uint16_t *)calloc((size_t)SCREEN_W * VIS_H, 2);
	if (!s_scp || !s_snap_scp || !s_scn || !s_snap_scn || !s_snap || !s_list || !s_tmp || !s_tpri || !s_poly ||
	    tc0480scp_init(s_scp, scp_gfx, gsize) || tc0100scn_init(s_scn, scn_gfx, nsize, TC0100SCN_4BPP) ||
	    zoomgfx_decode(&s_gfx, spr, ssize, ZGFX_16x16_PLANAR64)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		galastrm_exit();
		return -1;
	}
	s_scp->x_offset = -40;   // set_offsets(-40, -3) (the visible area's 96 added when drawing)
	s_scp->y_offset = -3;
	*s_snap_scp = *s_scp;
	s_snap_scp->owned = NULL;
	s_scn->x_offset = -48 + VIS_X0;   // set_offsets(-48, -56), bitmap column 0 = screen x 96
	s_scn->y_offset = -56;
	*s_snap_scn = *s_scn;
	s_snap_scn->owned = NULL;
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_in2 = rbx_port_find("IN2");
	s_port_stick[0] = rbx_port_find("STICKX");
	s_port_stick[1] = rbx_port_find("STICKY");
	eeprom_init(&s_eeprom);
	uint32_t esize;
	uint8_t *e = rbx_region("eeprom", &esize);
	for (uint32_t i = 0; e && i < 64 && i * 2 + 1 < esize; i++)
		s_eeprom.data[i] = rbx_be16(e + i * 2);
	s_nv_path[0] = 0;
	extern const char *rbx_nvram_dir(void);
	const char *dir = rbx_nvram_dir();
	if (dir) {
		snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
		eeprom_load(&s_eeprom, s_nv_path);
	}
	if (rbx_video_setup(SCREEN_W, VIS_H, 4096)) {
		galastrm_exit();
		return -1;
	}
	s_pribuf = (uint8_t *)calloc((size_t)rbx_video.pitch, VIS_H);
	if (!s_pribuf) {
		galastrm_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_bus_select(NULL);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x200000, 0x21ffff, s_m->ram, sizeof(s_m->ram), 1, 1);
	m68k_bus_map(0x300000, 0x303fff, s_m->spr, sizeof(s_m->spr), 1, 1);
	m68k_bus_map(0x600000, 0x600fff, ten_dpram(), 0x1000, 1, 0);   // (written through ten_dpram_w)
	m68k_bus_map(0x800000, 0x80ffff, s_scp->ram, sizeof(s_scp->ram), 1, 1);
	m68k_bus_map(0xd00000, 0xd0ffff, s_scn->ram, 0x10000, 1, 1);
	m68k_bus.read8 = read8;
	m68k_bus.read16 = read16;
	m68k_bus.write8 = write8;
	m68k_bus.write16 = write16;
	ten_config tc;
	tc.frame_rate_mhz = RATE_MHZ;
	tc.lines = LINES;
	if (ten_init(&tc)) {
		galastrm_exit();
		return -1;
	}
	galastrm_reset();
	return 0;
}

static void galastrm_exit(void)
{
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	ten_exit();
	if (s_scp)
		tc0480scp_exit(s_scp);
	if (s_scn)
		tc0100scn_exit(s_scn);
	free(s_scp);
	free(s_snap_scp);
	s_scp = s_snap_scp = NULL;
	free(s_scn);
	free(s_snap_scn);
	s_scn = s_snap_scn = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_list);
	s_list = s_list_end = NULL;
	free(s_pribuf);
	s_pribuf = NULL;
	free(s_tmp);
	s_tmp = NULL;
	free(s_tpri);
	s_tpri = NULL;
	free(s_poly);
	s_poly = NULL;
	zoomgfx_free(&s_gfx);
	m68k_spin_free(&s_spin);
	free(s_m);
	s_m = NULL;
}

static void galastrm_frame(void)
{
	rbx_audio.frame_mhz = RATE_MHZ;
	ten_frame_begin();
	for (int line = 0; line < LINES; line++) {
		m68k_spin_execute(&s_spin, rbx_line_cycles(&s_cpu_frac, MAIN_CLOCK, RATE_MHZ, LINES), 0);
		if (adc0808_advance(&s_adc, rbx_line_cycles(&s_adc_frac, 500000, RATE_MHZ, LINES))) {
			const int ch = s_adc.addr;
			s_adc.sar = ch < 2 ? (uint8_t)rbx_port_read(s_port_stick[ch]) : 0;
			m68k_bus_set_line(6, 1);   // eoc_ff_callback
		}
		ten_line();
	}
	ten_frame_end();
	// vblank (vblank_time 0: the frame's end)
	vblank_capture();
	s_m->frame_counter ^= 1;   // galastrm_state::interrupt
	m68k_bus_hold_irq(5);
}

static int galastrm_state(void *ctx, int load)
{
	uint8_t cpu[1024];
	uint32_t csize = m68k_context_size();
	if (csize > sizeof(cpu))
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	uint64_t fr[2] = { s_cpu_frac, s_adc_frac };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, 4);
	rc |= rbx_state_io(ctx, "irqline", &m68k_bus.irq_asserted, sizeof(m68k_bus.irq_asserted));
	rc |= rbx_state_io(ctx, "mem", s_m, sizeof(*s_m));
	rc |= rbx_state_io(ctx, "scp", s_scp->ram, sizeof(s_scp->ram));
	rc |= rbx_state_io(ctx, "scpc", s_scp->ctrl, sizeof(s_scp->ctrl));
	rc |= rbx_state_io(ctx, "scn", s_scn->ram, sizeof(s_scn->ram));
	rc |= rbx_state_io(ctx, "scnc", s_scn->ctrl, sizeof(s_scn->ctrl));
	rc |= rbx_state_io(ctx, "eeprom", &s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "adc", &s_adc, sizeof(s_adc));
	rc |= rbx_state_io(ctx, "frac", fr, sizeof(fr));
	rc |= ten_state(ctx, load);
	if (rc)
		return -1;
	if (load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
		s_cpu_frac = fr[0];
		s_adc_frac = fr[1];
		tc0480scp_post_load(s_scp);
	}
	return 0;
}

static int galastrm_save(void *ctx) { return galastrm_state(ctx, 0); }
static int galastrm_load(void *ctx) { return galastrm_state(ctx, 1); }
static int galastrm_supported(const char *machine) { return !strcmp(machine, "galastrm"); }

const rbx_driver rbx_drv_galastrm = { "Galactic Storm", galastrm_init, galastrm_exit, galastrm_reset, galastrm_frame,
                                      galastrm_save, galastrm_load, galastrm_supported, galastrm_render,
                                      galastrm_render_help };
