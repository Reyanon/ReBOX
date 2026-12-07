/*  Tecmo System (Deroon DeroDero, Toukidenshou - Angel Eyes). Ported from MAME 0.289 src/mame/tecmo/tecmosys.cpp,
    tecmosys_v.cpp and tecmosys_m.cpp (BSD-3-Clause, copyright-holders: Farfetch'd, David Haywood, Tomasz Slanina).
    A 68000 at 16 MHz (IRQ 1 at vblank), a Z80 at 8 MHz (NMI: the sound latch's pending flag AND the NMI enable, IRQ:
    the YMF262) with a YMF262 at 14.32 MHz, a YMZ280B at 16.93 MHz and an OKI M6295 at 2 MHz (two 128 KB windows on its
    ROM). Video: four 512x512 tilemaps (an 8x8 fix layer and three 16x16 layers) composed with a priority each, 8bpp
    zoomed sprites from a linear ROM (one of four sprite lists, drawn after the frame's mix for the next one), and the
    final mix with half-transparent pens (bit 15 of both palette entries). The protection MCU is MAME's simulation.
    93C46 EEPROM (streaming). Screen 320x240, 512 lines at 57.4458 Hz, the update at the end of the 3 ms vblank.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/eepromser.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/ymz280b.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 16000000
#define Z80_HZ 8000000
#define YMF_HZ 14318181
#define LINES 512
#define VIS_W 320
#define VIS_H 240
#define FRAME_MHZ 57446
#define UPDATE_LINE 328   // (the vblank's end: line 240 + 3000 us)
#define NPAL (0x4000 + 0x800)

// ---- protection (tecmosys_m.cpp) ----
enum { DS_IDLE, DS_LOGIN, DS_SEND_CODE, DS_SEND_ADRS, DS_SEND_CHKSUMS, DS_DONE };
typedef struct {
	uint8_t passwd_len;
	const uint8_t *passwd, *code;
	uint8_t checksum_ranges[17], checksums[4];
} prot_data;
static const uint8_t deroon_passwd[] = { 'L', 'U', 'N', 'A', 0 };
static const uint8_t deroon_upload[] = { 0x02, 0x4e, 0x75, 0x00 };
static const uint8_t tkdensho_passwd[] = { 'A', 'G', 'E', 'P', 'R', 'O', 'T', 'E', 'C', 'T', ' ', 'S', 'T', 'A', 'R',
                                           'T', 0 };
static const uint8_t tkdensho_upload[] = { 0x06, 0x4e, 0xf9, 0x00, 0x00, 0x22, 0xc4, 0x00 };
static const prot_data s_prot[3] = {
	{ 5, deroon_passwd, deroon_upload,
	  { 0x10, 0x11, 0x12, 0x13, 0x24, 0x25, 0x26, 0x27, 0x38, 0x39, 0x3a, 0x3b, 0x4c, 0x4d, 0x4e, 0x4f, 0x00 },
	  { 0xa6, 0x29, 0x4b, 0x3f } },
	{ 0x11, tkdensho_passwd, tkdensho_upload,
	  { 0x10, 0x11, 0x12, 0x13, 0x24, 0x25, 0x26, 0x27, 0x38, 0x39, 0x3a, 0x3b, 0x4c, 0x4d, 0x4e, 0x4f, 0x00 },
	  { 0xbf, 0xfa, 0xda, 0xda } },
	{ 0x11, tkdensho_passwd, tkdensho_upload,
	  { 0x10, 0x11, 0x12, 0x13, 0x24, 0x25, 0x26, 0x27, 0x38, 0x39, 0x3a, 0x3b, 0x4c, 0x4d, 0x4e, 0x4f, 0x00 },
	  { 0xbf, 0xfa, 0x21, 0x5d } },
};
static const prot_data *s_pd;

static uint8_t *s_rom, *s_zrom, *s_oki_rom, *s_spr_gfx;
static uint32_t s_rom_size, s_zrom_size, s_oki_size, s_spr_mask;
static rbx_gfx s_gfx[4];
static z80 s_z80;
static okim6295_t s_oki;
static ymz280b_t s_ymz;
static eepser_t s_eeprom;
static int s_port_p1, s_port_p2;
static int64_t s_cyc_base;
static int s_line;
static unsigned long s_z80_line_start;   // (s_z80.cyc at the start of the line: z80.cyc wraps at 32 bits on the Vita)
static int32_t *s_l, *s_r, *s_fl, *s_fr;
static int s_n, s_cap;
static uint16_t *s_compose, *s_sprbm;

static struct ts_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];
	uint16_t vram0[0x2000], vram[3][0x800], lineram[3][0x200];
	uint16_t spr[0x8000];
	uint16_t pal[0x4000], tpal[0x800];
	uint16_t regs[0x18], scroll[4][3];
	uint16_t spr_prev[0x2000], spr_prev_x, spr_prev_y;   // (the sprite list drawn for the next frame, and its offsets)
	uint8_t zram[0x1800];
	uint8_t latch, latch_pending, nmi_enable, nmi_line;
	uint8_t z80_bank, oki_bank[2], spritelist;
	uint8_t dev_read_ptr, dev_status, dev_value;
	int ymf_irq;
	int wd_count;   // (the watchdog: vblanks since the last 880022 write; 400 = a soft reset)
	uint64_t cpu_frac, z80_frac, ymf_frac, oki_frac;
	uint64_t ymz_done, z80_time;   // (YMZ280B samples made; Z80 cycles to the start of the line)
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t vram0[0x2000], vram[3][0x800];
	uint16_t spr[0x2000], spr_x, spr_y;
	uint16_t pal[0x4000], tpal[0x800];
	uint16_t scroll[4][3];
} *s_snap;

static int64_t cpu_now(void) { return s_cyc_base + m68k_cycles_run(); }

// ---- the protection ----
static void prot_reset(void)
{
	b.dev_read_ptr = 0;
	b.dev_status = DS_IDLE;
	b.dev_value = 0xff;
}
static uint16_t prot_data_r(void)
{
	const uint8_t ret = b.dev_value;
	b.dev_value = 0xff;
	return (uint16_t)(ret << 8);
}
static void prot_data_w(uint16_t data)
{
	const uint8_t d = (uint8_t)(data >> 8);
	switch (b.dev_status) {
	case DS_IDLE:
		if (d == 0x13) {
			b.dev_status = DS_LOGIN;
			b.dev_value = s_pd->passwd_len;
			b.dev_read_ptr = 0;
		}
		break;
	case DS_LOGIN:
		if (b.dev_read_ptr >= s_pd->passwd_len) {
			b.dev_status = DS_SEND_CODE;
			b.dev_value = s_pd->code[0];
			b.dev_read_ptr = 1;
		} else
			b.dev_value = s_pd->passwd[b.dev_read_ptr++] == d ? 0 : 0xff;
		break;
	case DS_SEND_CODE:
		if (b.dev_read_ptr >= s_pd->code[0] + 2) {
			b.dev_status = DS_SEND_ADRS;
			b.dev_value = s_pd->checksum_ranges[0];
			b.dev_read_ptr = 1;
		} else
			b.dev_value = d == s_pd->code[b.dev_read_ptr - 1] ? s_pd->code[b.dev_read_ptr++] : 0xff;
		break;
	case DS_SEND_ADRS:
		if (b.dev_read_ptr >= 16 + 1) {
			b.dev_status = DS_SEND_CHKSUMS;
			b.dev_value = 0;
			b.dev_read_ptr = 0;
		} else
			b.dev_value = d == s_pd->checksum_ranges[b.dev_read_ptr - 1] ? s_pd->checksum_ranges[b.dev_read_ptr++] : 0xff;
		break;
	case DS_SEND_CHKSUMS:
		if (b.dev_read_ptr >= 4) {
			b.dev_status = DS_DONE;
			b.dev_value = 0;
		} else
			b.dev_value = d == s_pd->checksums[b.dev_read_ptr] ? s_pd->checksums[b.dev_read_ptr++] : 0xff;
		break;
	default:
		break;
	}
}

// ---- sound ----
static void nmi_update(void)   // (INPUT_MERGER_ALL_HIGH: the latch's pending flag and the enable, to the NMI)
{
	const uint8_t line = b.latch_pending && b.nmi_enable;
	if (line && !b.nmi_line)
		z80_gen_nmi(&s_z80);
	b.nmi_line = line;
}

static void ymz_sync(void)
{
	const uint64_t now = b.z80_time + (unsigned long)(s_z80.cyc - s_z80_line_start);
	const uint64_t due = now * ymz280b_rate(&s_ymz) / Z80_HZ;
	if (due > b.ymz_done) {
		int n = (int)(due - b.ymz_done);
		if (n > s_cap - s_n)
			n = s_cap - s_n;
		if (n > 0) {
			memset(s_l + s_n, 0, sizeof(int32_t) * (size_t)n);
			memset(s_r + s_n, 0, sizeof(int32_t) * (size_t)n);
			ymz280b_render(&s_ymz, s_l + s_n, s_r + s_n, n);
			s_n += n;
		}
		b.ymz_done = due;
	}
}

static uint8_t z80_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return s_zrom[a];
	if (a < 0xc000) {
		const uint32_t o = (uint32_t)b.z80_bank * 0x4000 + (a & 0x3fff);
		return o < s_zrom_size ? s_zrom[o] : 0;
	}
	if (a >= 0xe000 && a < 0xf800)
		return b.zram[a - 0xe000];
	return 0;
}
static void z80_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000 && a < 0xf800)
		b.zram[a - 0xe000] = v;
}
static uint8_t z80_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x00: case 0x01: case 0x02: case 0x03: return rbx_ym_read(0, port & 3);
	case 0x10: return oki_read(&s_oki);
	case 0x40:
		b.latch_pending = 0;
		nmi_update();
		return b.latch;
	case 0x60: case 0x61: ymz_sync(); return ymz280b_read(&s_ymz, port & 1);
	default: return 0;
	}
}
static void z80_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x00: case 0x01: case 0x02: case 0x03: rbx_ym_write(0, port & 3, v); break;
	case 0x10: oki_write(&s_oki, v); break;
	case 0x20: b.oki_bank[0] = v & 3; b.oki_bank[1] = (v >> 4) & 3; break;
	case 0x30: b.z80_bank = v & 15; break;
	case 0x50: b.nmi_enable = v == 0; nmi_update(); break;
	case 0x60: case 0x61: ymz_sync(); ymz280b_write(&s_ymz, port & 1, v); break;
	default: break;
	}
}
static uint8_t oki_rom_read(void *user, uint32_t a)
{
	(void)user;
	const uint32_t o = (uint32_t)b.oki_bank[a >> 17 & 1] * 0x20000 + (a & 0x1ffff);
	return o < s_oki_size ? s_oki_rom[o] : 0;
}
static void ymf_irq(int state) { b.ymf_irq = state != 0; }

// ---- video ----
static uint32_t pen_rgb(uint16_t v)   // (xGRB_555)
{
	const uint32_t g = (v >> 10) & 31, r = (v >> 5) & 31, bl = v & 31;
	return (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
}

// a tilemap into the compose bitmap (tilemap_copy_to_compose): its opaque pixels as (pen & 0x7ff) | pri
static void draw_layer(int layer, uint16_t pri, int y0, int y1)
{
	const rbx_gfx *g = &s_gfx[layer];
	if (!g->count)
		return;
	const int big = layer != 0;
	const int ts = big ? 16 : 8, cols = big ? 32 : 64;
	const uint16_t *vram = big ? s_snap->vram[layer - 1] : s_snap->vram0;
	int sx = 0, sy = 0;
	if (layer == 1) { sx = s_snap->scroll[1][0] + 104; sy = s_snap->scroll[1][1] + 16; }
	if (layer >= 2) { sx = s_snap->scroll[layer][0] + 106; sy = s_snap->scroll[layer][1] + 17; }
	const uint16_t cbase = big ? 0 : 0x400;
	for (int y = y0; y < y1; y++) {
		const int ly = (y + sy) & 511;
		uint16_t *d = s_compose + y * VIS_W;
		for (int x = 0; x < VIS_W;) {
			const int lx = (x + sx) & 511;
			const int ti = (ly / ts) * cols + lx / ts;
			const uint16_t attr = vram[ti * 2], code = vram[ti * 2 + 1];
			const int fx = (attr >> 6) & 1, fy = (attr >> 7) & 1;
			const int py = fy ? ts - 1 - (ly & (ts - 1)) : (ly & (ts - 1));
			const uint8_t *row = g->pix + (size_t)rbx_wrap(code, g->count) * (ts * ts) + py * ts;
			const uint16_t pb = (uint16_t)(cbase + (attr & 0x3f) * 16);
			int n = ts - (lx & (ts - 1));
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int i = 0, px = lx & (ts - 1); i < n; i++, px++) {
				const uint8_t p = row[fx ? ts - 1 - px : px];
				if (p)
					d[x + i] = (uint16_t)(((pb + p) & 0x7ff) | pri);
			}
			x += n;
		}
	}
}

static void render_sprites(void)   // (render_sprites_to_bitmap)
{
	memset(s_sprbm, 0, VIS_W * VIS_H * sizeof(uint16_t));
	const uint16_t *sr = s_snap->spr;
	const int maxx = VIS_W - 1, maxy = VIS_H - 1;
	for (int i = 0; i < 0x2000; i += 8) {
		if (sr[i + 4] & 0x8000)
			continue;
		int x = sr[i + 0] + 386 - s_snap->spr_x;
		int y = sr[i + 1] + 1 - s_snap->spr_y;
		y &= 0x1ff;
		x &= 0x3ff;
		if (x & 0x200) x -= 0x400;
		if (y & 0x100) y -= 0x200;
		const uint32_t address = (sr[i + 5] | (uint32_t)(sr[i + 4] & 0x000f) << 16) << 8;
		const int flipx = (sr[i + 4] >> 6) & 1, flipy = (sr[i + 4] >> 7) & 1;
		const int zoomx = sr[i + 2] & 0x0fff, zoomy = sr[i + 3] & 0x0fff;
		const int ysize = (sr[i + 6] & 0x00ff) * 16, xsize = ((sr[i + 6] & 0xff00) >> 8) * 16;
		const uint16_t colour = sr[i + 4] & 0x3f00, priority = (uint16_t)((sr[i + 4] & 0x0030) << 10);
		if (zoomx == 0x100 && zoomy == 0x100) {
			int drawx_base = x, srcx = 0;
			if (drawx_base < 0) { srcx -= drawx_base; drawx_base = 0; }
			if (srcx >= xsize || drawx_base > maxx)
				continue;
			int drawy = y, srcy = 0;
			if (drawy < 0) { srcy -= drawy; drawy = 0; }
			if (srcy >= ysize || drawy > maxy)
				continue;
			for (int ycnt = srcy; drawy <= maxy && ycnt < ysize; ycnt++, drawy++) {
				const int ressy = flipy ? ysize - 1 - ycnt : ycnt;
				const uint32_t srcoffs = address + (uint32_t)(ressy * xsize);
				uint16_t *dst = s_sprbm + drawy * VIS_W;
				for (int drawx = drawx_base, xcnt = srcx; drawx <= maxx && xcnt < xsize; xcnt++, drawx++) {
					const int ressx = flipx ? xsize - 1 - xcnt : xcnt;
					const uint8_t data = s_spr_gfx[(srcoffs + (uint32_t)ressx) & s_spr_mask];
					if (data)
						dst[drawx] = (uint16_t)((data + colour) | priority);
				}
			}
		} else if (zoomx > 0 && zoomy > 0) {
			const int smaxx = (maxx + 1) << 8, smaxy = (maxy + 1) << 8;
			int drawx_base = x << 8, srcx = 0;
			while (drawx_base < 0) {
				drawx_base += zoomx;
				if (++srcx >= xsize)
					break;
			}
			if (srcx >= xsize || drawx_base >= smaxx)
				continue;
			int drawy = y << 8, srcy = 0;
			while (drawy < 0) {
				drawy += zoomy;
				if (++srcy >= ysize)
					break;
			}
			if (srcy >= ysize || drawy >= smaxy)
				continue;
			for (int ycnt = srcy; drawy < smaxy && ycnt < ysize; ycnt++, drawy += zoomy) {
				const int ressy = flipy ? ysize - 1 - ycnt : ycnt;
				const uint32_t srcoffs = address + (uint32_t)(ressy * xsize);
				uint16_t *dst = s_sprbm + (drawy >> 8) * VIS_W;
				for (int drawx = drawx_base, xcnt = srcx; drawx < smaxx && xcnt < xsize; xcnt++, drawx += zoomx) {
					const int ressx = flipx ? xsize - 1 - xcnt : xcnt;
					const uint8_t data = s_spr_gfx[(srcoffs + (uint32_t)ressx) & s_spr_mask];
					if (data)
						dst[drawx >> 8] = (uint16_t)((data + colour) | priority);
				}
			}
		}
	}
}

static uint32_t blend(uint32_t c1, uint32_t c2)
{
	const uint32_t r = (((c1 >> 16) & 0xff) + ((c2 >> 16) & 0xff)) >> 1;
	const uint32_t g = (((c1 >> 8) & 0xff) + ((c2 >> 8) & 0xff)) >> 1;
	const uint32_t bl = ((c1 & 0xff) + (c2 & 0xff)) >> 1;
	return r << 16 | g << 8 | bl;
}

static uint32_t s_pens[NPAL];
static uint16_t *s_pen_src;   // (the palette words s_pens was made from; s_pen_ok 0 = none yet)
static int s_pen_ok;

#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band);
static void ts_render(void)
{
	if (!rbx_video.out)
		return;
	for (int i = 0; i < 0x4800; i++) {   // (the changed words)
		const uint16_t v = i < 0x4000 ? s_snap->pal[i] : s_snap->tpal[i - 0x4000];
		if (s_pen_ok && s_pen_src[i] == v)
			continue;
		s_pen_src[i] = v;
		s_pens[i] = pen_rgb(v);
	}
	s_pen_ok = 1;
	render_sprites();
	// the layers and the mix a band of rows at a time: the render thread's, and the helpers' (ts_render_help)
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
	rbx_video.out_done = 1;
}

static void run_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	memset(s_compose + y0 * VIS_W, 0, (size_t)(y1 - y0) * VIS_W * sizeof(uint16_t));
	draw_layer(1, 0x0000, y0, y1);
	draw_layer(2, 0x4000, y0, y1);
	draw_layer(3, 0x8000, y0, y1);
	draw_layer(0, 0xc000, y0, y1);
	const uint32_t back = s_pens[0x3f00];
	for (int y = y0; y < y1; y++) {   // (do_final_mix)
		const uint16_t *s1 = s_compose + y * VIS_W, *s2 = s_sprbm + y * VIS_W;
		uint8_t *op = (uint8_t *)rbx_video.out + (size_t)y * rbx_video.out_pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint16_t c1 = s1[x], c2 = s2[x];
			const uint16_t penvalue = s_snap->tpal[c1 & 0x7ff];
			const uint32_t colour = s_pens[(c1 & 0x7ff) | 0x4000];
			uint16_t penvalue2;
			uint32_t colour2, v;
			int mask = 0, transparent = 0;
			if (c2 & 0xff) {
				penvalue2 = s_snap->pal[c2 & 0x3fff];
				colour2 = s_pens[c2 & 0x3fff];
				mask = c2 & 0xff;
			} else if (c1 & 0xf) {
				penvalue2 = penvalue;
				colour2 = colour;
				mask = c1 & 0xf;
			} else {
				penvalue2 = s_snap->pal[0x3f00];
				colour2 = back;
				transparent = 1;
			}
			const int blendable = (penvalue & 0x8000) && (c1 & 0xf) && (penvalue2 & 0x8000);
			if (transparent)
				v = blendable ? blend(colour, colour2) : (c1 & 0xf) ? colour : back;
			else if (blendable && mask)
				v = blend(colour, colour2);
			else if ((c2 & 0xc000) >= (c1 & 0xc000) && mask)
				v = colour2;
			else
				v = (c1 & 0xf) ? colour : back;
			const int r = (int)(v >> 16) & 0xff, g = (int)(v >> 8) & 0xff, bl = (int)v & 0xff;
			if (rbx_video.out_bpp == 4)
				((uint32_t *)op)[x] = rbx_video.out_color(r, g, bl);
			else
				((uint16_t *)op)[x] = (uint16_t)rbx_video.out_color(r, g, bl);
		}
	}
}

static int ts_render_help(int helper)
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

static void screen_update(void)   // (at the vblank's end: VIDEO_UPDATE_AFTER_VBLANK)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram0, b.vram0, sizeof(b.vram0));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->tpal, b.tpal, sizeof(b.tpal));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	memcpy(s_snap->spr, b.spr_prev, sizeof(b.spr_prev));   // (the sprites drawn at the last update)
	s_snap->spr_x = b.spr_prev_x;
	s_snap->spr_y = b.spr_prev_y;
	memcpy(b.spr_prev, b.spr + b.spritelist * 0x2000, sizeof(b.spr_prev));
	b.spr_prev_x = b.regs[0];
	b.spr_prev_y = b.regs[1];
	rbx_video_frame_done();
}

// ---- the 68000's handlers ----
static void eeprom_w(uint16_t data)
{
	eepser_di_write(&s_eeprom, (data >> 11) & 1);
	eepser_cs_write(&s_eeprom, (data >> 9) & 1, cpu_now());
	eepser_clk_write(&s_eeprom, (data & 0x0400) ? 0 : 1, cpu_now());
}

static uint16_t io_r16(uint32_t a, uint16_t mask)
{
	switch (a) {
	case 0x880000: return s_line >= 240 ? 0 : 1;
	case 0xb80000: return (mask & 0xff00) ? 0 : 0xc0;
	case 0xd00000: return (uint16_t)rbx_port_read(s_port_p1);
	case 0xd00002: return (uint16_t)rbx_port_read(s_port_p2);
	case 0xd80000: return (uint16_t)((eepser_do_read_93cxx(&s_eeprom, cpu_now()) & 1) << 11);
	case 0xf00000: return b.latch_pending;
	case 0xf80000: return prot_data_r();
	default: return 0;
	}
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0x880000 && a < 0x880030) {
		const int o = (int)(a - 0x880000) >> 1;
		b.regs[o] = (uint16_t)((b.regs[o] & ~mask) | (data & mask));
		if (o == 4)
			b.spritelist = data & 3;
		else if (o == 0x11)
			b.wd_count = 0;   // (880022: watchdog_reset)
		return;
	}
	int sc = -1;
	switch (a & ~7u) {
	case 0xc00000: sc = 0; break;
	case 0xc80000: sc = 1; break;
	case 0xa80000: sc = 2; break;
	case 0xb00000: sc = 3; break;
	}
	if (sc >= 0 && (a & 7) < 6) {
		uint16_t *p = &b.scroll[sc][(a & 7) >> 1];
		*p = (uint16_t)((*p & ~mask) | (data & mask));
		return;
	}
	switch (a) {
	case 0xa00000: if (mask & 0xff00) eeprom_w(data); break;
	case 0xe00000:
		if (mask & 0x00ff) {   // (the sound latch)
			b.latch = (uint8_t)data;
			b.latch_pending = 1;
			nmi_update();
		}
		break;
	case 0xe80000: prot_data_w(data); break;
	default: break;
	}
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe, (a & 1) ? 0x00ff : 0xff00);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe, 0xffff); }
static void w8(uint32_t a, uint8_t v)
{
	io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x0fffff, s_rom, 0x100000, 1, 0);
	m68k_bus_map(0x200000, 0x20ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x300000, 0x300fff, b.vram[0], sizeof(b.vram[0]), 1, 1);
	m68k_bus_map(0x301000, 0x3013ff, b.lineram[0], sizeof(b.lineram[0]), 1, 1);
	m68k_bus_map(0x400000, 0x400fff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	m68k_bus_map(0x401000, 0x4013ff, b.lineram[1], sizeof(b.lineram[1]), 1, 1);
	m68k_bus_map(0x500000, 0x500fff, b.vram[2], sizeof(b.vram[2]), 1, 1);
	m68k_bus_map(0x501000, 0x5013ff, b.lineram[2], sizeof(b.lineram[2]), 1, 1);
	m68k_bus_map(0x700000, 0x703fff, b.vram0, sizeof(b.vram0), 1, 1);
	m68k_bus_map(0x800000, 0x80ffff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x900000, 0x907fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x980000, 0x980fff, b.tpal, sizeof(b.tpal), 1, 1);
}

// ---- frame (from line 0) ----
static void sound_line(void)
{
	const int z = rbx_line_cycles(&b.z80_frac, Z80_HZ, FRAME_MHZ, LINES);
	const int n0 = s_n;
	s_z80_line_start = s_z80.cyc;
	z80_run(&s_z80, s_z80.cyc + (unsigned long)z, &b.ymf_irq, 0);
	ymz_sync();
	b.z80_time += (unsigned long)(s_z80.cyc - s_z80_line_start);
	s_z80_line_start = s_z80.cyc;
	const int n = s_n - n0;
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ymf_frac, YMF_HZ, FRAME_MHZ, LINES);
	memset(s_fl, 0, 64 * sizeof(int32_t));
	memset(s_fr, 0, 64 * sizeof(int32_t));
	const int k = rbx_ym_advance_lr(0, clocks, s_fl, s_fr, 64);
	const int m = rbx_line_cycles(&b.oki_frac, s_oki.rate, FRAME_MHZ, LINES);
	for (int i = 0; i < m; i++)
		b.oki_cur = oki_sample(&s_oki);
	for (int i = 0; i < n; i++) {   // (the YMZ280B's rate: the YMF262 and the OKI held)
		const int j = k ? i * k / n : 0;
		const int32_t o = b.oki_cur;
		s_l[n0 + i] = s_l[n0 + i] * 77 / 256 + (k ? s_fl[j] : 0) + o;   // (YMZ 0.30, YMF 0.50, OKI 0.25)
		s_r[n0 + i] = s_r[n0 + i] * 77 / 256 + (k ? s_fr[j] : 0) + o;
	}
}

static void z80_setup(void)
{
	const unsigned long c = s_z80.cyc;
	z80_init(&s_z80);
	s_z80.cyc = c;   // (the time runs on)
	s_z80.read_byte = z80_read;
	s_z80.write_byte = z80_write;
	s_z80.port_in = z80_in;
	s_z80.port_out = z80_out;
	s_z80.int_data = 0xff;
}

// the watchdog's soft reset (the first power-on boot writes its signature to RAM and waits for it): every device
// reset, the RAM kept
static void soft_reset(void)
{
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_setup();
	b.ymf_irq = 0;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	ymz280b_reset(&s_ymz);
	prot_reset();
	b.latch_pending = 0;
	b.nmi_enable = 1;
	b.nmi_line = 0;
	b.wd_count = 0;
}

static void ts_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == 240) {
			m68k_bus_hold_irq(1);
			if (++b.wd_count >= 400)   // (set_vblank_count(screen, 400))
				soft_reset();
		}
		if (line == UPDATE_LINE)
			screen_update();
		s_cyc_base += m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_HZ, FRAME_MHZ, LINES));
		sound_line();
	}
	for (int i = 0; i < s_n; i++)
		rbx_audio_put_stereo(s_l[i], s_r[i]);
	s_n = 0;
}

static void ts_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.nmi_enable = 1;   // (the merger's inputs start high)
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	s_cyc_base = 0;
	s_z80.cyc = 0;
	z80_setup();
	s_z80_line_start = s_z80.cyc;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	ymz280b_reset(&s_ymz);
	prot_reset();
	s_n = 0;
}

static int ts_supported(const char *machine) { return !strcmp(machine, "tecmosys"); }

static void ts_exit(void)
{
	rbx_video_wait_idle();
	if (s_bp)
		eepser_nv_save(&s_eeprom);
	rbx_ym_exit(0);
	for (int i = 0; i < 4; i++)
		rbx_gfx_free(&s_gfx[i]);
	free(s_snap); s_snap = NULL;
	free(s_compose); s_compose = NULL;
	free(s_pen_src); s_pen_src = NULL;
	s_pen_ok = 0;
	free(s_sprbm); s_sprbm = NULL;
	free(s_l); free(s_r); free(s_fl); free(s_fr);
	s_l = s_r = s_fl = s_fr = NULL;
	free(s_bp); s_bp = NULL;
}

// gfx_sprite (16x1, 8bpp, planes { 0-3, 16-19 }) in place: each 16 bytes become 16 pixels, as descramble()
static void sprite_decode(uint8_t *p, uint32_t size)
{
	for (uint32_t e = 0; e + 16 <= size; e += 16) {
		uint8_t src[16], *d = p + e;
		memcpy(src, d, 16);
		for (int x = 0; x < 16; x++) {
			const int g = x >> 2, k = x & 3;
			const uint8_t hi = src[g * 4 + (k >> 1)], lo = src[g * 4 + 2 + (k >> 1)];
			const uint8_t h = (k & 1) ? (hi & 15) : (hi >> 4), l = (k & 1) ? (lo & 15) : (lo >> 4);
			d[x] = (uint8_t)(h << 4 | l);
		}
	}
}

static int ts_init(const rbx_game *g)
{
	uint32_t ss = 0, ys = 0;
	s_pd = &s_prot[!strcmp(g->set, "tkdenshoa") ? 2 : !strncmp(g->set, "tkdensho", 8) ? 1 : 0];
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	s_spr_gfx = rbx_region("sprites", &ss);
	uint8_t *ymz = rbx_region("ymz", &ys);
	static const char *const lname[4] = { "layer0", "layer1", "layer2", "layer3" };
	const uint8_t *lr[4];
	uint32_t ls[4];
	for (int i = 0; i < 4; i++)
		lr[i] = rbx_region(lname[i], &ls[i]);
	if (!s_rom || s_rom_size < 0x100000 || !s_zrom || !s_oki_rom || !s_spr_gfx || !ymz || !lr[0] || !lr[1] || !lr[2] ||
	    !lr[3]) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	s_compose = calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_pen_src = calloc(NPAL, sizeof(uint16_t));
	s_pen_ok = 0;
	s_sprbm = calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_cap = (int)(16934400 / 192 / 40) + 256;
	s_l = calloc((size_t)s_cap, sizeof(int32_t));
	s_r = calloc((size_t)s_cap, sizeof(int32_t));
	s_fl = calloc(64, sizeof(int32_t));
	s_fr = calloc(64, sizeof(int32_t));
	if (!s_bp || !s_snap || !s_compose || !s_pen_src || !s_sprbm || !s_l || !s_r || !s_fl || !s_fr) {
		rbx_fail("%s: out of memory", g->set);
		ts_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	sprite_decode(s_spr_gfx, ss);
	s_spr_mask = 1;
	while (s_spr_mask < ss)
		s_spr_mask <<= 1;
	s_spr_mask--;   // (the region's size is a power of two: the decoded pixels in place)
	{
		static const uint32_t pk[4] = { 0, 1, 2, 3 };
		uint32_t x8[8], y8[8], x16[16], y16[16];
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)i * 4; y8[i] = (uint32_t)i * 32;
			x16[i] = (uint32_t)i * 4; x16[i + 8] = 256u + (uint32_t)i * 4;
			y16[i] = (uint32_t)i * 32; y16[i + 8] = 512u + (uint32_t)i * 32;
		}
		const rbx_gfx_layout l8 = { 8, 8, 4, pk, x8, y8, 256 };
		const rbx_gfx_layout l16 = { 16, 16, 4, pk, x16, y16, 1024 };
		for (int i = 0; i < 4; i++)
			if (rbx_gfx_decode(&s_gfx[i], i ? &l16 : &l8, lr[i], ls[i])) {
				rbx_fail("%s: out of memory", g->set);
				ts_exit();
				return -1;
			}
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	oki_init(&s_oki, 2000000, 1, s_oki_rom, s_oki_size, 64);   // (0.25)
	s_oki.read = oki_rom_read;
	ymz280b_init(&s_ymz, 16934400, ymz, ys, NULL, NULL);
	eepser_init(&s_eeprom, EEPSER_93CXX, 64, 16, CPU_HZ);
	s_eeprom.streaming = 1;
	eepser_nv_load(&s_eeprom, g->set);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YMF262;
	yc.clock = YMF_HZ;
	yc.gain[0] = yc.gain[1] = 128;   // (0.50 each output)
	yc.irq = ymf_irq;
	if (rbx_ym_init(0, &yc) || rbx_audio_setup_stereo(ymz280b_rate(&s_ymz)) ||
	    rbx_video_setup(VIS_W, VIS_H, NPAL)) {
		rbx_fail("%s: out of memory", g->set);
		ts_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	ts_reset();
	return 0;
}

static int ts_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "tecmosys", &b, (uint32_t)offsetof(struct ts_state, state_end));
	rc |= rbx_state_io(ctx, "cyc", &s_cyc_base, sizeof(s_cyc_base));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_state_io(ctx, "ymz", &s_ymz, (uint32_t)YMZ280B_STATE_SIZE);
	rc |= rbx_ym_state(0, ctx, load);
	rc |= eepser_state(&s_eeprom, ctx, load, "eeprom");
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = z80_read;
		z.write_byte = z80_write;
		z.port_in = z80_in;
		z.port_out = z80_out;
		z.userdata = NULL;
		z.read_map = NULL;
		z.op_rom = NULL;
		s_z80 = z;
		s_z80_line_start = s_z80.cyc;
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int ts_save(void *ctx) { return ts_state(ctx, 0); }
static int ts_load(void *ctx) { return ts_state(ctx, 1); }

const rbx_driver rbx_drv_tecmosys = { "Tecmo System", ts_init, ts_exit, ts_reset, ts_frame, ts_save, ts_load,
                                      ts_supported, ts_render, ts_render_help };
