/*  Nakanihon / Dynax "Real Break" hardware: Billiard Academy Real Break, Pachinko Gindama Shoubu (DX), Dai-Dai-Kakumei.
    Ported from MAME 0.289 src/mame/dynax/realbrk.cpp, realbrk_v.cpp, realbrk.h (BSD-3-Clause, copyright-holders:
    Luca Elia).
    A TMP68301 at 16 MHz (machine/tmp68301: vblank on its external line 1, the parallel port's outputs the flip and
    video off bits), a YMZ280B at 16.9344 MHz and a YM2413 at 3.579545 MHz. Video: two 1024x512 layers of 16x16 tiles
    of 256 colours (Dai-Dai-Kakumei: with a scroll value per line), a 512x256 text layer of 8x8 4bpp tiles, and up to
    0x300 zoomed sprites of 16x16 tiles of 256 or 16 colours (Real Break: rotated by 90, 180 or 270 degrees), with
    MAME's priority bitmap (back layer 1, front 2, text 4). 32768 colours xBGR 555. 60 Hz, 320x224, vblank 2500 us.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/tmp68301.h"
#include "../../sound/ymz280b.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../../video/zoomgfx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern void (*rbx_m68k_int_hook)(int level);   // (m68kcpu.h)

#define VIS_W 320
#define VIS_H 224
#define SLICES 256
#define CPU_HZ 16000000u
#define YM_HZ 3579545u
#define FRAME_MHZ 60000
#define VBL_CYC (CPU_HZ / 1000000u * 2500u)   // (set_vblank_time(2500 us))
#define PENS 0x8000

enum { M_REALBRK, M_PKGNSH, M_PKGNSHDX, M_DAI2KAKU };
static int s_m;
static uint8_t *s_rom, *s_bg, *s_spr0, *s_tx_rom, *s_ymz_rom;
static uint32_t s_rom_size, s_bg_count, s_ymz_size;
static uint8_t *s_bg_used;
static zoomgfx_t s_zspr0, s_zspr1;
static rbx_gfx s_gtx, s_gspr1;
static int s_have_spr1;
static tmp68301_t s_tmp;
static ymz280b_t s_ymz;
static int s_port_in0, s_port_in1, s_port_sw[4], s_port_pad[2], s_port_p[2];
static int s_in_exec;
static int32_t *s_ymz_l, *s_ymz_r, *s_opll;
static int s_ymz_cap, s_opll_cap;
static uint8_t *s_pri;
static uint16_t *s_tmp0, *s_tmp1;   // (the rotated sprite tiles: MAME's m_tmpbitmap0 / 1, 32x32)

static struct rb_state {
	uint16_t spr[0x2000];     // 200000-203fff
	uint16_t pal[PENS];       // 400000-40ffff
	uint16_t vid[0x10000];    // 600000-61ffff (layers, raster info, video registers)
	uint16_t ram1[0x8000];    // fe0000-feffff
	uint16_t ram2[0x8000];    // ff0000-fffbff (pkgnsh: the backup RAM)
	uint16_t dsw_select;
	uint8_t disable_video, flip;
	uint8_t pad;
	uint64_t cyc, fstart, vbl_end_at;
	uint32_t fcyc;
	uint64_t frame_frac, ymz_frac, ym_frac;
	uint32_t pal_dirty[PENS / 256 / 32];
} *t;

// word offsets in t->vid
#define O_VRAM0 0x0000
#define O_VRAM1 0x1000
#define O_VRAM2 0x2000
#define O_RAS0 0x2800
#define O_RAS1 0x2a00
#define O_VREGS 0x3000

static struct {
	uint16_t vid[0x3008], spr[0x2000], pal[PENS];
	uint32_t pal_dirty[PENS / 256 / 32];
	uint8_t disable_video, flip;
} *s_snap;

static uint64_t cpu_now(void) { return t->cyc + (s_in_exec ? (uint64_t)m68k_cycles_run() : 0); }
static void end_slice(void)
{
	if (s_in_exec)
		m68k_end_timeslice();
}

// ---- the TMP68301's parallel port and interrupts ----
static void par_w(uint16_t data)
{
	const uint16_t mask = s_tmp.pdir;   // (parallel_w_cb(0, pdr & pdir, pdir))
	if (s_m == M_REALBRK) {   // (realbrk_flipscreen_w)
		if (mask & 0x00ff)
			t->flip = (data >> 7) & 1;
		if (mask & 0xff00)
			t->disable_video = (data >> 15) & 1;
	} else if (s_m == M_DAI2KAKU)   // (dai2kaku_flipscreen_w)
		t->disable_video = 0;
}

static void tmp_level(int level) { m68k_set_irq((unsigned)level); }

static void tmp_int_hook(int level)
{
	(void)level;
	const uint8_t vec = tmp68301_ack(&s_tmp);
	uint32_t pc = m68k_read_memory_32((uint32_t)vec << 2);
	if (pc == 0)
		pc = m68k_read_memory_32(15 << 2);
	m68k_set_reg(M68K_REG_PC, pc);
	m68k_set_irq(s_tmp.level);
}

// ---- sound ----
static uint32_t s_ymz_done;   // (YMZ280B samples made in this frame)

// the YM2413's clocks advanced so far this frame (its samples kept in s_opll)
static uint64_t s_ym_clk_done;
static int s_opll_n;

static void ym_to(uint64_t cyc)
{
	const uint64_t in_frame = cyc - t->fstart;
	const uint64_t ymc = (in_frame * YM_HZ + t->ym_frac) / CPU_HZ;
	if (ymc > s_ym_clk_done) {
		s_opll_n += rbx_ym_advance(0, (uint32_t)(ymc - s_ym_clk_done), s_opll + s_opll_n, s_opll_cap - s_opll_n);
		s_ym_clk_done = ymc;
	}
}

static void ymz_to(uint64_t cyc)
{
	const uint64_t in_frame = cyc - t->fstart;
	uint32_t nz = (uint32_t)((in_frame * ymz280b_rate(&s_ymz) + t->ymz_frac) / CPU_HZ);
	if ((int)nz > s_ymz_cap)
		nz = (uint32_t)s_ymz_cap;
	if (nz > s_ymz_done) {
		ymz280b_render(&s_ymz, s_ymz_l + s_ymz_done, s_ymz_r + s_ymz_done, (int)(nz - s_ymz_done));
		s_ymz_done = nz;
	}
}

// ---- memory ----
static uint16_t port(int p) { return p >= 0 ? (uint16_t)rbx_port_read(p) : 0xffff; }

static uint16_t dsw_r(void)   // (realbrk_dsw_r: four 10-bit DIP switches)
{
	uint16_t ret = 0xffff;
	const uint16_t sel = (uint16_t)~t->dsw_select;
	for (int i = 0; i <= 4; i++)
		if ((sel >> i) & 1) {
			if (i == 4)
				ret &= (uint16_t)(((port(s_port_sw[0]) & 0x0300) << 0) | ((port(s_port_sw[1]) & 0x0300) << 2) |
				                  ((port(s_port_sw[2]) & 0x0300) << 4) | ((port(s_port_sw[3]) & 0x0300) << 6));
			else
				ret &= (uint16_t)((port(s_port_sw[i]) & 0x00ff) << 8);
		}
	return ret;
}

static uint16_t main_read16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0xfffc00)
		return tmp68301_read(&s_tmp, a);
	if (a >= 0xff0000) {   // (pkgnsh / pkgnshdx backup_ram_r: 0xffff at one PC)
		const uint32_t pc = m68k_get_reg(NULL, M68K_REG_PPC);
		if (pc == (s_m == M_PKGNSH ? 0x02c08eu : 0x02f046u))
			return 0xffff;
		return t->ram2[(a - 0xff0000) >> 1];
	}
	if (a == 0x800000 || a == 0x800002) {
		ymz_to(cpu_now());
		return (uint16_t)(ymz280b_read(&s_ymz, (int)((a >> 1) & 1)) << 8 | 0xff);
	}
	if (a >= 0xc00000 && a < 0xc00014) {
		const uint32_t o = (a - 0xc00000) >> 1;
		switch (s_m) {
		case M_PKGNSH:
			switch (o) {
			case 2: return port(s_port_in0);
			case 3: return port(s_port_sw[0]);
			case 4: return port(s_port_sw[1]);
			case 5: return port(s_port_sw[2]);
			case 6: return port(s_port_pad[0]);
			case 7: return port(s_port_p[0]);
			case 8: return port(s_port_pad[1]);
			case 9: return port(s_port_p[1]);
			default: return 0xffff;
			}
		case M_PKGNSHDX:
			switch (o) {
			case 1: return port(s_port_in0);
			case 2: return dsw_r();
			case 3: return port(s_port_p[1]);
			case 4: return port(s_port_p[0]);
			default: return 0xffff;
			}
		default:
			switch (o) {
			case 0: return port(s_port_in0);
			case 1: return port(s_port_in1);
			case 2: return dsw_r();
			default: return 0xffff;
			}
		}
	}
	return 0;   // (unmapped: MAME reads 0, the M6242 clock at a00000 included)
}

static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

#define COMBINE(d, v, m) ((d) = (uint16_t)(((d) & ~(m)) | ((v) & (m))))

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	if (a >= 0xfffc00) {
		tmp68301_write(&s_tmp, a, v, mask);
		return;
	}
	if (a >= 0xff0000) {
		COMBINE(t->ram2[(a - 0xff0000) >> 1], v, mask);
		return;
	}
	if (a >= 0x400000 && a < 0x410000) {   // (the palette: its 256-colour blocks marked for the drawing)
		const uint32_t i = (a - 0x400000) >> 1;
		COMBINE(t->pal[i], v, mask);
		t->pal_dirty[i >> 13] |= 1u << ((i >> 8) & 31);
		return;
	}
	if (a == 0x800000 || a == 0x800002) {   // (YMZ280B, umask 0xff00)
		if (mask & 0xff00) {
			ymz_to(cpu_now());
			ymz280b_write(&s_ymz, (int)((a >> 1) & 1), (uint8_t)(v >> 8));
		}
		return;
	}
	if (a == 0x800008 || a == 0x80000a) {   // (YM2413: pkgnsh umask 0xff00, the others 0x00ff)
		const uint16_t lane = s_m == M_PKGNSH ? 0xff00 : 0x00ff;
		if (mask & lane) {
			ym_to(cpu_now());
			rbx_ym_write(0, (a >> 1) & 1, (uint8_t)(lane == 0xff00 ? v >> 8 : v));
		}
		return;
	}
	if (a == 0xc00004 && s_m != M_PKGNSH) {   // (DSW select)
		COMBINE(t->dsw_select, v, mask);
		return;
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
// a background layer (64x32 tiles of 16x16, 256 colours, pen 0 clear) into the lines' pixels, by runs of a tile's row;
// rowscroll: a scroll value per tilemap line (NULL: sx for all)
static void draw_bg(uint16_t *bm, int pitch, const uint16_t *vram, int sx, int sy, const uint16_t *ras, uint8_t pcode)
{
	const uint32_t cnt = s_bg_count;
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + sy) & 511;
		const int rs = ras ? sx - (ras[ty] & 0x3ff) : sx;
		const uint16_t *row = vram + (ty >> 4) * 128;
		uint16_t *d = bm + y * pitch;
		uint8_t *p = s_pri + y * VIS_W;
		int x = 0, tx = rs & 1023;
		while (x < VIS_W) {
			const int off = tx & 15;
			int n = 16 - off;
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint16_t attr = row[(tx >> 4) * 2], c = row[(tx >> 4) * 2 + 1];
			const uint32_t code = c < cnt ? c : c % cnt;
			if (s_bg_used[code]) {
				const int fy = (attr >> 15) & 1, fx = (attr >> 14) & 1;
				const uint8_t *src = s_bg + (size_t)code * 256 + (fy ? 15 - (ty & 15) : ty & 15) * 16;
				const uint16_t cb = (uint16_t)((attr & 0x7f) << 8);
				uint16_t *dd = d + x;
				uint8_t *pp = p + x;
				if (fx) {
					for (int i = 0; i < n; i++) {
						const uint8_t px = src[15 - off - i];
						if (px) {
							dd[i] = (uint16_t)(cb | px);
							pp[i] |= pcode;
						}
					}
				} else {
					for (int i = 0; i < n; i++) {
						const uint8_t px = src[off + i];
						if (px) {
							dd[i] = (uint16_t)(cb | px);
							pp[i] |= pcode;
						}
					}
				}
			}
			x += n;
			tx = (tx + n) & 1023;
		}
	}
}

static void draw_text(uint16_t *bm, int pitch, const uint16_t *vram, uint16_t hi)
{
	const uint16_t cbase = (uint16_t)((hi & 0x7f) << 4);
	for (int y = 0; y < VIS_H; y++) {
		const uint16_t *row = vram + (y >> 3) * 64;
		uint16_t *d = bm + y * pitch;
		uint8_t *p = s_pri + y * VIS_W;
		for (int tx = 0; tx < VIS_W / 8; tx++) {
			const uint16_t c = row[tx];
			const uint32_t code = c & 0x0fff;
			if (code >= s_gtx.count || !s_gtx.used[code])
				continue;
			const uint8_t *src = s_gtx.pix + (size_t)code * 64 + (y & 7) * 8;
			const uint16_t cb = (uint16_t)(((cbase | (c >> 12)) & 0x7ff) << 4);
			for (int i = 0; i < 8; i++)
				if (src[i]) {
					d[tx * 8 + i] = (uint16_t)(cb | src[i]);
					p[tx * 8 + i] |= 4;
				}
		}
	}
}

// copyrozbitmap_trans of the 32x32 tile buffers: dest (x, y) from src (startx + x incxx + y incyx, starty + x incxy +
// y incyy), whole pixels here
static void rot_copy(int rot)
{
	memset(s_tmp1, 0, 32 * 32 * 2);
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			int sx, sy;
			switch (rot) {
			case 1: sx = y; sy = 16 - x; break;
			case 2: sx = 16 - x; sy = 16 - y; break;
			default: sx = 16 - y; sy = x; break;
			}
			if ((unsigned)sx >= 32 || (unsigned)sy >= 32)
				continue;
			const uint16_t v = s_tmp0[sy * 32 + sx];
			if (v)
				s_tmp1[y * 32 + x] = v;
		}
}

static void draw_sprites(uint16_t *bm, int pitch, int rotatable)
{
	static const uint32_t PRI_MAP[4] = { 0xf0f0, 0xf0f0 | 0xcccc, 0xf0f0 | 0xcccc | 0xaaaa, 0xf0f0 | 0xcccc | 0xaaaa };
	const uint16_t *spr = s_snap->spr;
	zoomgfx_target tg = { bm, s_pri, pitch, 0, 0, VIS_W - 1, VIS_H - 1, 0, VIS_W };
	zoomgfx_target tt = { s_tmp0, NULL, 32, 0, 0, 31, 31, 0, 0 };
	for (int offs = (0x3600 - 2) / 2; offs >= 0x3000 / 2; offs--) {
		if (spr[offs] & 0x8000)
			continue;
		const uint16_t *s = spr + (spr[offs] & 0x3ff) * 8;
		const int xnum = (s[2] & 0x1f) + 1, ynum = ((s[2] >> 8) & 0x1f) + 1;
		const int xdim = (s[3] & 0xff) << 14, ydim = ((s[3] >> 8) & 0xff) << 14;
		const int flipx = (s[4] >> 8) & 1, flipy = (s[4] >> 9) & 1;
		const int rot = (s[4] >> 4) & 3, pri = s[4] & 3;
		const uint32_t color = s[5];
		const int use1 = s_have_spr1 && (s[6] & 1);
		const zoomgfx_t *g = use1 ? &s_zspr1 : &s_zspr0;
		const uint32_t cbase = use1 ? (color & 0x7ff) * 16 : (color & 0x7f) * 256;
		uint32_t code = s[7];
		const int sx = ((int)((s[1] & 0x3ff) ^ 0x200) - 0x200) * 65536;
		const int sy = ((int)((s[0] & 0x1ff) ^ 0x100) - 0x100) * 65536;
		const int xstart = flipx ? xnum - 1 : 0, xend = flipx ? -1 : xnum, xinc = flipx ? -1 : 1;
		const int ystart = flipy ? ynum - 1 : 0, yend = flipy ? -1 : ynum, yinc = flipy ? -1 : 1;
		const uint32_t pmask = PRI_MAP[pri] | 0x80000000u;
		for (int y = ystart; y != yend; y += yinc)
			for (int x = xstart; x != xend; x += xinc) {
				int currx = (sx + x * xdim) / 0x10000;
				int curry = (sy + y * ydim) / 0x10000;
				const int scalex = (sx + (x + 1) * xdim) / 0x10000 - currx;
				const int scaley = (sy + (y + 1) * ydim) / 0x10000 - curry;
				if (rotatable && rot) {
					memset(s_tmp0, 0, 32 * 32 * 2);
					zoomgfx_draw(g, &tt, code++, cbase, flipx, flipy, 0, 0,
					             (uint32_t)(((rot & 1) ? scaley : scalex) << 12),
					             (uint32_t)(((rot & 1) ? scalex : scaley) << 12), 0, 0);
					rot_copy(rot);
					switch (rot) {
					case 1:
						currx = (sx - (y + 1) * ydim) / 0x10000;
						curry = (sy + x * xdim) / 0x10000;
						break;
					case 2:
						currx = (sx - (x + 1) * xdim) / 0x10000;
						curry = (sy - (y + 1) * ydim) / 0x10000;
						break;
					default:
						currx = (sx + y * ydim) / 0x10000;
						curry = (sy - (x + 1) * xdim) / 0x10000;
						break;
					}
					for (int yy = 0; yy < 32; yy++) {   // (prio_copybitmap_trans)
						const int dy = curry + yy;
						if (dy < 0 || dy >= VIS_H)
							continue;
						const uint16_t *src = s_tmp1 + yy * 32;
						uint16_t *d = bm + dy * pitch;
						uint8_t *p = s_pri + dy * VIS_W;
						for (int xx = 0; xx < 32; xx++) {
							const int dx = currx + xx;
							if (dx < 0 || dx >= VIS_W || !src[xx])
								continue;
							if (!((1u << (p[dx] & 0x1f)) & pmask))
								d[dx] = src[xx];
							p[dx] = 31;
						}
					}
				} else
					zoomgfx_draw(g, &tg, code++, cbase, flipx, flipy, currx, curry, (uint32_t)(scalex << 12),
					             (uint32_t)(scaley << 12), 1, pmask);
			}
	}
}

static void rb_render(void)
{
	for (int w = 0; w < PENS / 256 / 32; w++) {   // (xBGR_555, the blocks written since the last drawing)
		uint32_t bits = s_snap->pal_dirty[w];
		s_snap->pal_dirty[w] = 0;
		while (bits) {
			const int b = __builtin_ctz(bits);
			bits &= bits - 1;
			const int base = (w * 32 + b) * 256;
			for (int i = base; i < base + 256; i++) {
				const unsigned c = s_snap->pal[i], r = c & 31, g = (c >> 5) & 31, bl = (c >> 10) & 31;
				rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
			}
		}
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint16_t *v = s_snap->vid, *vr = v + O_VREGS;
	if (s_snap->disable_video) {   // (the palette's black pen: 0 here)
		for (int y = 0; y < VIS_H; y++)
			memset(bm + y * pitch, 0, VIS_W * 2);
		return;
	}
	const uint16_t back = vr[6] & 0x7fff;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = back;
	}
	memset(s_pri, 0, VIS_W * VIS_H);
	if (s_m == M_DAI2KAKU) {
		const uint16_t *r0 = (vr[4] & 0x100) ? v + O_RAS1 : NULL, *r1 = (vr[4] & 1) ? v + O_RAS1 : NULL;
		if (vr[4] & 0x8000) {   // (bg 0 low)
			draw_bg(bm, pitch, v + O_VRAM0, vr[1], vr[0], r0, 1);
			draw_bg(bm, pitch, v + O_VRAM1, vr[3], vr[2], r1, 2);
		} else {
			draw_bg(bm, pitch, v + O_VRAM1, vr[3], vr[2], r1, 1);
			draw_bg(bm, pitch, v + O_VRAM0, vr[1], vr[0], r0, 2);
		}
		draw_text(bm, pitch, v + O_VRAM2, vr[5]);
		draw_sprites(bm, pitch, 0);
		return;
	}
	draw_bg(bm, pitch, v + O_VRAM1, vr[3], vr[2], NULL, 1);
	draw_bg(bm, pitch, v + O_VRAM0, vr[1], vr[0], NULL, 2);
	draw_text(bm, pitch, v + O_VRAM2, vr[5]);
	draw_sprites(bm, pitch, 1);
	if (s_snap->flip)   // (flip_screen: the whole picture turned, layers and sprites alike)
		for (int y = 0; y < VIS_H / 2; y++) {
			uint16_t *a = bm + y * pitch, *b = bm + (VIS_H - 1 - y) * pitch;
			for (int x = 0; x < VIS_W; x++) {
				const uint16_t c = a[x];
				a[x] = b[VIS_W - 1 - x];
				b[VIS_W - 1 - x] = c;
			}
		}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vid, t->vid, sizeof(s_snap->vid));
	memcpy(s_snap->spr, t->spr, sizeof(s_snap->spr));
	for (int w = 0; w < PENS / 256 / 32; w++) {
		uint32_t bits = t->pal_dirty[w];
		t->pal_dirty[w] = 0;
		s_snap->pal_dirty[w] |= bits;
		while (bits) {
			const int b = __builtin_ctz(bits);
			bits &= bits - 1;
			memcpy(s_snap->pal + (w * 32 + b) * 256, t->pal + (w * 32 + b) * 256, 512);
		}
	}
	s_snap->disable_video = t->disable_video;
	s_snap->flip = t->flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void run_until(uint64_t target)
{
	while (t->cyc < target) {
		uint64_t next = target;
		uint64_t ev = tmp68301_next_event(&s_tmp);
		if (ev && ev < next)
			next = ev;
		if (t->vbl_end_at && t->vbl_end_at < next)
			next = t->vbl_end_at;
		if (next > t->cyc) {
			uint64_t n = next - t->cyc;
			if (n > 0x40000000u)
				n = 0x40000000u;
			s_in_exec = 1;
			const int ran = m68k_execute((int)n);
			s_in_exec = 0;
			t->cyc += (uint64_t)(ran > 0 ? ran : 0);
		}
		if (t->vbl_end_at && t->cyc >= t->vbl_end_at) {
			t->vbl_end_at = 0;
			tmp68301_set_input(&s_tmp, 1, 0, 0);
		}
		if ((ev = tmp68301_next_event(&s_tmp)) != 0 && t->cyc >= ev)
			tmp68301_update(&s_tmp, t->cyc);
	}
}

static void mix_frame(void)
{
	// the YM2413's samples stretched to the YMZ280B's rate (linear), both at the MAME route gains (0.25 / 0.5)
	const int n = (int)s_ymz_done, m = s_opll_n;
	const uint64_t step = n > 0 && m > 0 ? ((uint64_t)m << 16) / (uint64_t)n : 0;
	uint64_t pos = 0;
	for (int i = 0; i < n; i++) {
		int32_t o = 0;
		if (m > 0) {
			const int k = (int)(pos >> 16);
			const int32_t a = s_opll[k < m ? k : m - 1], b = s_opll[k + 1 < m ? k + 1 : m - 1];
			o = a + (int32_t)(((int64_t)(b - a) * (int64_t)(pos & 0xffff)) >> 16);
			pos += step;
		}
		rbx_audio_put_stereo(s_ymz_l[i] / 2 + o, s_ymz_r[i] / 2 + o);
	}
	memset(s_ymz_l, 0, sizeof(int32_t) * (size_t)n);
	memset(s_ymz_r, 0, sizeof(int32_t) * (size_t)n);
	memset(s_opll, 0, sizeof(int32_t) * (size_t)m);
}

static void rb_frame(void)
{
	t->fcyc = (uint32_t)rbx_line_cycles(&t->frame_frac, CPU_HZ, FRAME_MHZ, 1);
	s_ymz_done = 0;
	s_opll_n = 0;
	s_ym_clk_done = 0;
	for (int i = 0; i < SLICES; i++) {
		const uint64_t end = t->fstart + (uint64_t)(i + 1) * t->fcyc / SLICES;
		run_until(end);
		ymz_to(end);
		ym_to(end);
	}
	// the frame's leftover fractions of the chips' samples carried over
	{
		const uint64_t zn = (uint64_t)t->fcyc * ymz280b_rate(&s_ymz) + t->ymz_frac;
		t->ymz_frac = zn - (zn / CPU_HZ) * CPU_HZ;
		const uint64_t yn = (uint64_t)t->fcyc * YM_HZ + t->ym_frac;
		t->ym_frac = yn - (yn / CPU_HZ) * CPU_HZ;
	}
	mix_frame();
	t->fstart += t->fcyc;
	// vblank (at the end of the frame's 224 lines): the picture, line 1 asserted for 2500 us
	capture();
	tmp68301_set_input(&s_tmp, 1, 1, 0);
	t->vbl_end_at = t->cyc + VBL_CYC;
}

// ---- init / exit ----
static void rb_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, sizeof(*t));
	for (int w = 0; w < PENS / 256 / 32; w++)
		t->pal_dirty[w] = 0xffffffffu;
	ymz280b_reset(&s_ymz);
	rbx_ym_reset(0);
	m68k_bus_irq_reset();
	rbx_m68k_int_hook = tmp_int_hook;
	tmp68301_reset(&s_tmp);
	m68k_pulse_reset();
}

static void rb_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_gtx);
	rbx_gfx_free(&s_gspr1);
	free(s_bg_used);
	s_bg_used = NULL;
	free(s_zspr0.opaque);
	memset(&s_zspr0, 0, sizeof(s_zspr0));
	memset(&s_zspr1, 0, sizeof(s_zspr1));
	free(s_ymz_l);
	free(s_ymz_r);
	free(s_opll);
	s_ymz_l = s_ymz_r = s_opll = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_tmp0);
	free(s_tmp1);
	s_tmp0 = s_tmp1 = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int find_machine(const char *m)
{
	if (!strcmp(m, "realbrk")) return M_REALBRK;
	if (!strcmp(m, "pkgnsh")) return M_PKGNSH;
	if (!strcmp(m, "pkgnshdx")) return M_PKGNSHDX;
	if (!strcmp(m, "dai2kaku")) return M_DAI2KAKU;
	return -1;
}
static int rb_supported(const char *m) { return find_machine(m) >= 0; }

static uint8_t *used_of(const uint8_t *pix, uint32_t count, uint32_t size)   // (1: a tile with a pen not 0)
{
	uint8_t *u = (uint8_t *)malloc(count ? count : 1);
	if (!u)
		return NULL;
	for (uint32_t i = 0; i < count; i++) {
		const uint32_t *p = (const uint32_t *)(pix + (size_t)i * size);
		uint32_t o = 0;
		for (uint32_t k = 0; k < size / 4; k++)
			o |= p[k];
		u[i] = o != 0;
	}
	return u;
}

static int rb_init(const rbx_game *g)
{
	s_m = find_machine(g->machine);
	uint32_t bgs = 0, s0s = 0, txs = 0, s1s = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_bg = rbx_region("bgtiles", &bgs);
	s_tx_rom = rbx_region("txtiles", &txs);
	s_spr0 = rbx_region("sprites0", &s0s);
	s_ymz_rom = rbx_region("ymz", &s_ymz_size);
	const uint8_t *s1 = s_m == M_DAI2KAKU ? NULL : rbx_region_opt("sprites1", &s1s);
	if (s_m < 0 || !s_rom || s_rom_size < 0x100000 || !s_bg || !s_tx_rom || !s_spr0 || !s_ymz_rom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_pri = calloc(1, VIS_W * VIS_H);
	s_tmp0 = calloc(32 * 32, 2);
	s_tmp1 = calloc(32 * 32, 2);
	s_bg_count = bgs / 256;
	s_bg_used = used_of(s_bg, s_bg_count, 256);
	// sprites: 256 colours straight from the ROM (gfx_16x16x8_raw), 16 colours decoded (gfx_16x16x4_packed_lsb)
	s_zspr0.pix = s_spr0;
	s_zspr0.count = s0s / 256;
	s_zspr0.w = s_zspr0.h = 16;
	s_zspr0.opaque = used_of(s_spr0, s_zspr0.count, 256);
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	static const uint32_t txo[8] = { 4, 0, 12, 8, 20, 16, 28, 24 }, tyo[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
	const rbx_gfx_layout lt = { 8, 8, 4, planes, txo, tyo, 256 };
	uint32_t sxo[16], syo[16];
	for (int i = 0; i < 16; i++) {
		sxo[i] = (uint32_t)((i ^ 1) * 4);
		syo[i] = (uint32_t)i * 64;
	}
	const rbx_gfx_layout ls = { 16, 16, 4, planes, sxo, syo, 1024 };
	s_have_spr1 = s1 != NULL;
	s_ymz_cap = 88200 / 50 + 64;
	s_opll_cap = 49716 / 50 + 64;
	s_ymz_l = calloc((size_t)s_ymz_cap, sizeof(int32_t));
	s_ymz_r = calloc((size_t)s_ymz_cap, sizeof(int32_t));
	s_opll = calloc((size_t)s_opll_cap + 1, sizeof(int32_t));
	if (!t || !s_snap || !s_pri || !s_tmp0 || !s_tmp1 || !s_bg_used || !s_zspr0.opaque || !s_ymz_l || !s_ymz_r ||
	    !s_opll || rbx_gfx_decode(&s_gtx, &lt, s_tx_rom, txs) || (s1 && rbx_gfx_decode(&s_gspr1, &ls, s1, s1s))) {
		rbx_fail("%s: out of memory", g->set);
		rb_exit();
		return -1;
	}
	if (s1) {
		s_zspr1.pix = s_gspr1.pix;
		s_zspr1.opaque = s_gspr1.used;
		s_zspr1.count = s_gspr1.count;
		s_zspr1.w = s_zspr1.h = 16;
	}
	ymz280b_init(&s_ymz, 16934400, s_ymz_rom, s_ymz_size, NULL, NULL);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2413;
	yc.clock = YM_HZ;
	yc.gain[0] = yc.gain[1] = 64;   // (0.25 to each side)
	if (rbx_ym_init(0, &yc) || rbx_audio_setup_stereo(ymz280b_rate(&s_ymz)) || rbx_video_setup(VIS_W, VIS_H, PENS)) {
		rbx_fail("%s: out of memory", g->set);
		rb_exit();
		return -1;
	}
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	for (int i = 0; i < 4; i++) {
		char tag[8];
		snprintf(tag, sizeof(tag), "SW%d", i + 1);
		s_port_sw[i] = rbx_port_find(tag);
	}
	s_port_pad[0] = rbx_port_find("PADDLE1");
	s_port_pad[1] = rbx_port_find("PADDLE2");
	s_port_p[0] = rbx_port_find("P1");
	s_port_p[1] = rbx_port_find("P2");

	tmp68301_init(&s_tmp, CPU_HZ);
	s_tmp.now = cpu_now;
	s_tmp.par_w = par_w;
	s_tmp.set_level = tmp_level;
	s_tmp.events_changed = end_slice;

	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, 0x100000, 1, 0);
	m68k_bus_map(0x200000, 0x203fff, t->spr, sizeof(t->spr), 1, 1);
	m68k_bus_map(0x400000, 0x40ffff, t->pal, sizeof(t->pal), 1, 0);
	m68k_bus_map(0x600000, 0x61ffff, t->vid, sizeof(t->vid), 1, 1);
	m68k_bus_map(0xfe0000, 0xfeffff, t->ram1, sizeof(t->ram1), 1, 1);
	if (s_m == M_PKGNSH || s_m == M_PKGNSHDX)   // (reads through backup_ram_r)
		m68k_bus_map(0xff0000, 0xfffbff, t->ram2, sizeof(t->ram2), 0, 1);
	else
		m68k_bus_map(0xff0000, 0xfffbff, t->ram2, sizeof(t->ram2), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	rb_reset();
	return 0;
}

static int rb_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	uint8_t cpu[1024];
	const uint32_t csize = m68k_context_size();
	if (csize > sizeof(cpu))
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus.irq_pending, m68k_bus.irq_asserted };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "tmp", &s_tmp, TMP68301_STATE_SIZE);
	rc |= rbx_state_io(ctx, "rb", t, sizeof(*t));
	rc |= rbx_state_io(ctx, "ymz", &s_ymz, YMZ280B_STATE_SIZE);
	rc |= rbx_ym_state(0, ctx, load);
	if (rc)
		return -1;
	if (load) {
		m68k_set_context(cpu);
		m68k_bus.irq_pending = irq[0];
		m68k_bus.irq_asserted = irq[1];
		rbx_m68k_int_hook = tmp_int_hook;
		m68k_set_irq(s_tmp.level);
		for (int w = 0; w < PENS / 256 / 32; w++)
			t->pal_dirty[w] = 0xffffffffu;
	}
	return 0;
}
static int rb_save(void *ctx) { return rb_state(ctx, 0); }
static int rb_load(void *ctx) { return rb_state(ctx, 1); }

const rbx_driver rbx_drv_realbrk = { "Nakanihon Real Break", rb_init, rb_exit, rb_reset, rb_frame, rb_save, rb_load,
                                     rb_supported, rb_render, NULL };
