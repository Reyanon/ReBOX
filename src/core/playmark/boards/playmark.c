/*  Playmark boards. Ported from MAME src/mame/playmark/playmark.cpp, playmark.h, playmark_v.cpp (BSD-3-Clause,
    copyright-holders: Nicola Salmoria, Pierpaolo Prazzoli, Quench).
    Big Twin, Excelsior: 68000 at 12 MHz (IRQ 2 at vblank), a 16x16 foreground, a text layer, a 512x512 byte bitmap,
    32x32 (Excelsior 16x16) sprites. World Beach Volley: 6 bpp tiles, row scroll, 93C46 EEPROM. Hard Times, Hot Mind,
    Lucky Boom, Big Twin (no girls): the Hard Times board (IRQ 6), 16x16 background / foreground, 8x8 text.
    Sound: a PIC16C57 at 12 MHz (its program from the set, or decoded from the set's Intel HEX dump as MAME's init does)
    driving an OKI6295 at 1 MHz with a 128 KB bank; World Beach Volley (set 1, S87C751): an 87C51 instead.
    Screen: 58 Hz, 512 lines, 320x240 visible (Hard Times board: 320x224).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/pic16c5x/pic16c5x.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../machine/eepromser.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 58000
#define LINES 512
#define CPU_CLOCK 12000000
#define PIC_CYCLES (12000000 / 4)
#define MCS_CYCLES (12000000 / 12)
#define OKI_CLOCK 1000000
#define VIS_W 320

enum { M_BIGTWIN, M_BIGTWINB, M_WBEACHVL, M_WBEACHVLA, M_EXCELSR, M_HRDTIMES, M_HOTMIND, M_LUCKBOOMH };

typedef struct {   // a RAM tilemap
	const rbx_gfx *g;
	int tw, cols, rows, scan;        // tile size, size in tiles, scan (0 rows, 1 hrdtimes pages)
	int trans, dx;                   // pen 0 clear; scrolldx
	uint16_t colorbase, gran, colors;
} tmap;

// ---- configuration ----
static int s_m, s_vis_y0, s_vis_h, s_pal_n, s_pal555, s_bankmask, s_porta, s_codeshift, s_xoff, s_yoff;
static uint16_t s_pri_masks[3];
static uint32_t s_spr_bytes;
static uint8_t *s_rom, *s_oki_rom, *s_pic_rom;
static uint32_t s_rom_size, s_oki_size, s_numbanks;
static uint8_t s_picbuf[0x1000];
static rbx_gfx s_gspr, s_gtile, s_gfg, s_gtx;
static tmap s_tx, s_fg, s_bg;
static int s_port[5], s_eep_port, s_eep_bit;
static pic16c5x_t s_pic;
static mcs51_t s_mcs;
static okim6295_t s_oki;
static eepser_t s_eeprom;
static int s_has_eeprom;

// ---- state ----
static struct {
	uint16_t pal[0x800];
	uint16_t spr[0x800];
	uint16_t fgram[0x2000], txram[0x4000], bgram[0x2000];
	uint16_t rowscroll[0x800];
	uint64_t cyc;
	uint16_t wram[0x8000];        // 0xff0000-0xffffff
	uint16_t hwram[0x20000];      // hrdtimes 0x080000-0x0bffff
	uint16_t scroll[7];
	int32_t bgscrollx, bgscrolly;
	uint8_t bg_enable, bg_full, fg_rowscroll_enable;
	uint32_t fgscrollx, fg_row0;
	uint8_t latch, latch_pending, oki_control, oki_command, oki_bank, dispenser_latch, mcs_int1;
	uint64_t cpu_frac, pic_frac, oki_frac;
	uint8_t state_end;
} *t;
static uint16_t (*s_bitmap_hp)[0x40000];   // bigtwin / excelsr: 0x600000-0x67ffff (host words)

static struct {
	uint16_t pal[0x800], spr[0x800], fgram[0x2000], txram[0x4000], bgram[0x2000], rowscroll[0x800], scroll[7];
	int32_t bgscrollx, bgscrolly;
	uint8_t bg_enable, bg_full, fg_rowscroll_enable;
	uint32_t fgscrollx, fg_row0;
	uint16_t bitmap[0x40000];
} *s_snap;
static uint8_t *s_pri;

// ---- sound ----
static uint8_t oki_rd(void *u, uint32_t a)
{
	(void)u;
	if (a >= 0x20000)
		a = (a & 0x1ffff) + (uint32_t)(t->oki_bank & (s_numbanks - 1)) * 0x20000;
	return a < s_oki_size ? s_oki_rom[a] : 0;
}

static uint8_t snd_command_r(void)
{
	if ((t->oki_control & 0x38) == 0x30)
		return t->latch;
	if ((t->oki_control & 0x38) == 0x28)
		return (uint8_t)(oki_read(&s_oki) & 0x0f);
	return 0;
}
static uint8_t snd_flag_r(void)
{
	if (t->latch_pending) {
		t->latch_pending = 0;   // (acknowledge_w)
		return 0x00;
	}
	return 0x40;
}
static void snd_control_w(uint8_t data, uint8_t bankmask)
{
	if (bankmask)
		t->oki_bank = data & bankmask;
	t->oki_control = data;
	if ((data & 0x38) == 0x18)
		oki_write(&s_oki, t->oki_command);
}

static uint8_t pic_read(void *ctx, int port)
{
	(void)ctx;
	if (port == 1) return snd_command_r();
	if (port == 2) return snd_flag_r();
	return 0xff;
}
static void pic_write(void *ctx, int port, uint8_t data, uint8_t mask)
{
	(void)ctx;
	(void)mask;
	if (port == 0) {
		if (s_porta)
			t->oki_bank = data & 7;   // oki_bank_w
	} else if (port == 1)
		t->oki_command = data;    // oki_w
	else if (port == 2)
		snd_control_w(data, (uint8_t)s_bankmask);
}

static uint8_t mcs_in(void *u, int port)
{
	(void)u;
	return port == 3 ? snd_command_r() : 0xff;
}
static void mcs_out(void *u, int port, uint8_t data)
{
	(void)u;
	if (port == 1) snd_control_w(data, 7);
	else if (port == 3) t->oki_command = data;
}

// ---- 68000 bus ----
static int64_t now(void) { return (int64_t)(t->cyc + (uint64_t)m68k_cycles_run()); }

static uint16_t read_port(uint32_t off)   // the 0x..10-0x..1d ports by name per board
{
	int i = -1;
	switch (off) {
	case 0x10: i = 0; break;
	case 0x12: i = 1; break;
	case 0x14: i = 2; break;
	case 0x18: i = 3; break;   // (wbeachvl P3)
	case 0x1a: i = s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? 4 : 3; break;
	case 0x1c: i = 4; break;
	}
	if (s_m != M_WBEACHVL && s_m != M_WBEACHVLA && off == 0x18)
		i = -1;
	if (s_m == M_LUCKBOOMH && off == 0x1a)
		i = -1;
	if (i < 0)
		return 0;
	if (s_has_eeprom && i == s_eep_port)
		rbx_port_custom(s_port[i], (uint32_t)s_eep_bit, eepser_do_read_93cxx(&s_eeprom, now()) ? (uint32_t)s_eep_bit : 0);
	return (uint16_t)rbx_port_read(s_port[i]);
}

static uint32_t io_base(void) { return (s_m == M_BIGTWIN || s_m == M_EXCELSR) ? 0x700000 : (s_m == M_WBEACHVL || s_m == M_WBEACHVLA) ? 0x710000 : 0x300000; }

static uint16_t m_read16(uint32_t a)
{
	a &= 0xfffffe;
	const uint32_t io = io_base();
	if (a >= io + 0x10 && a < io + 0x20)
		return read_port(a - io);
	return 0;
}
static uint8_t m_read8(uint32_t a)
{
	const uint16_t v = m_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void scroll_w(int offset, uint16_t v, uint16_t mask)
{
	if (offset > 6)
		return;
	t->scroll[offset] = (uint16_t)((t->scroll[offset] & ~mask) | (v & mask));
	const uint16_t d = t->scroll[offset];
	if (s_m == M_BIGTWIN || s_m == M_EXCELSR) {
		if (offset == 2) t->bgscrollx = s_m == M_BIGTWIN ? -(int32_t)(d + 4) : -(int32_t)d;
		else if (offset == 3) {
			t->bgscrolly = s_m == M_BIGTWIN ? (int32_t)((-(int32_t)d) & 0x1ff) : (int32_t)((-(int32_t)d + 2) & 0x1ff);
			t->bg_enable = (d >> 9) & 1;
			t->bg_full = (d >> 10) & 1;
		}
	} else if (s_m == M_WBEACHVL || s_m == M_WBEACHVLA) {
		if (offset == 2) t->fgscrollx = (uint32_t)(d + 4);
		else if (offset == 3) t->fg_rowscroll_enable = (d >> 11) & 1;
	}
}

static void coin_byte_w(uint8_t v)
{
	if (s_m == M_WBEACHVL || s_m == M_WBEACHVLA) {   // coin_eeprom_w
		eepser_cs_write(&s_eeprom, (v >> 5) & 1, now());
		eepser_di_write(&s_eeprom, (v >> 7) & 1);
		eepser_clk_write(&s_eeprom, ((v >> 6) & 1) ? 0 : 1, now());
	} else if (s_m == M_HOTMIND) {   // hotmind_coin_eeprom_w
		eepser_cs_write(&s_eeprom, v & 1, now());
		eepser_di_write(&s_eeprom, (v >> 2) & 1);
		eepser_clk_write(&s_eeprom, (v >> 1) & 1, now());
	}
}

static void m_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	const uint32_t io = io_base();
	if (a >= io + 0x10 && a < io + 0x20) {
		const uint32_t off = a - io;
		if (off == 0x1e && (mask & 0xff)) {   // snd_command_w
			t->latch = (uint8_t)v;
			t->latch_pending = 1;
			if (s_m == M_WBEACHVLA)
				t->mcs_int1 = 1;
			m68k_end_timeslice();
		} else if (off == 0x16 && (mask & 0xff))   // 0x..17: coin control / EEPROM (wbeachvl, hrdtimes ...)
			coin_byte_w((uint8_t)v);
		else if (off == 0x14 && (mask & 0xff) && s_m == M_HOTMIND)   // 0x300015
			coin_byte_w((uint8_t)v);
		return;
	}
	if ((s_m == M_BIGTWIN || s_m == M_EXCELSR || s_m == M_WBEACHVL || s_m == M_WBEACHVLA) && a >= 0x510000 && a < 0x51000c)
		scroll_w((int)((a - 0x510000) >> 1), v, mask);
	else if (a >= 0x110000 && a < 0x11000e && !(s_m == M_BIGTWIN || s_m == M_EXCELSR || s_m == M_WBEACHVL || s_m == M_WBEACHVLA))
		scroll_w((int)((a - 0x110000) >> 1), v, mask);
	else if (s_m == M_LUCKBOOMH && a >= 0x280000 && a < 0x280800) {   // (the palette, write only here)
		uint16_t *p = &t->pal[(a >> 1) & 0x3ff];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	} else if (s_m == M_BIGTWIN && a >= 0x780000 && a < 0x780800) {
		uint16_t *p = &t->pal[(a >> 1) & 0x3ff];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	} else if (s_m == M_BIGTWIN && a >= 0x500000 && a < 0x501000) {
		uint16_t *p = &t->fgram[(a >> 1) & 0x7ff];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	} else if (s_m == M_BIGTWIN && a >= 0x502000 && a < 0x504000) {
		uint16_t *p = &t->txram[(a >> 1) & 0xfff];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	} else if ((s_m == M_WBEACHVL || s_m == M_WBEACHVLA) && a >= 0x780000 && a < 0x781000) {
		uint16_t *p = &t->pal[(a >> 1) & 0x7ff];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	}
}
static void m_write16(uint32_t a, uint16_t v) { m_write16m(a, v, 0xffff); }
static void m_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	m_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static inline uint32_t pal5(uint32_t v) { return (v << 3) | (v >> 2); }

static void draw_tmap(const tmap *L, const uint16_t *ram, int kind, uint32_t sx, uint32_t sy, const uint32_t *rowx, uint8_t pri)
{
	const int tw = L->tw, sh = tw == 16 ? 4 : 3;
	const uint32_t wmask = (uint32_t)(L->cols * tw - 1), hmask = (uint32_t)(L->rows * tw - 1);
	for (int vy = 0; vy < s_vis_h; vy++) {
		const uint32_t ty = ((uint32_t)(vy + s_vis_y0) + sy) & hmask;
		const uint32_t row = ty >> sh, py = ty & (uint32_t)(tw - 1);
		const uint32_t xs = rowx ? rowx[ty] : sx;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		uint8_t *p = s_pri + vy * rbx_video.pitch;
		int vx = 0;
		while (vx < VIS_W) {
			const uint32_t tx = ((uint32_t)(vx - L->dx) + xs) & wmask;
			int n = tw - (int)(tx & (uint32_t)(tw - 1));
			if (n > VIS_W - vx)
				n = VIS_W - vx;
			const uint32_t col = tx >> sh;
			const uint32_t idx = L->scan ? (col / 32) * 1024 + (col % 32) + row * 32 : row * (uint32_t)L->cols + col;
			uint32_t code, color;
			int fx = 0;
			switch (kind) {
			case 0: code = ram[2 * idx]; color = ram[2 * idx + 1]; break;                               // bigtwin tx / fg
			case 1: code = ram[2 * idx]; color = ram[2 * idx + 1] >> 2; break;                          // wbeachvl tx
			case 2: code = ram[2 * idx] & 0x7fff; color = (ram[2 * idx + 1] >> 2) + 8; fx = ram[2 * idx] >> 15; break;   // wbeachvl fg
			case 3: code = ram[2 * idx] & 0x7fff; color = ram[2 * idx + 1] >> 2; fx = ram[2 * idx] >> 15; break;         // wbeachvl bg
			case 4: code = ram[idx] & 0x0fff; color = ram[idx] >> 13; break;                           // hrdtimes tx
			case 5: code = ram[idx] & 0x1fff; color = (ram[idx] >> 13) + 8; break;                     // hrdtimes fg
			case 6: code = ram[idx] & 0x1fff; color = ram[idx] >> 13; break;                           // hrdtimes bg
			default: code = ram[idx] & 0x0fff; color = ram[idx] >> 12; break;                          // bigtwinb tx
			}
			const uint32_t base = L->colorbase + L->gran * (color % L->colors);
			const uint8_t *src = L->g->pix + rbx_wrap(code, L->g->count) * (uint32_t)(tw * tw) + py * (uint32_t)tw;
			uint32_t px = tx & (uint32_t)(tw - 1);
			for (int i = 0; i < n; i++, px++) {
				const uint8_t c = src[fx ? (uint32_t)tw - 1 - px : px];
				if (L->trans && !c)
					continue;
				d[vx + i] = (uint16_t)(base + c);
				p[vx + i] |= pri;
			}
			vx += n;
		}
	}
}

static void draw_bitmap(void)   // bigtwin_state::draw_bitmap
{
	const int shift = s_snap->bg_full ? 0 : 1;
	for (int vy = 0; vy < s_vis_h; vy++) {
		const uint32_t srcy = (uint32_t)(((vy + s_vis_y0) - s_snap->bgscrolly) & 0x1ff) << shift;
		if (srcy >= 512)
			continue;
		const uint16_t *src = s_snap->bitmap + srcy * 512;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		uint8_t *p = s_pri + vy * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint32_t srcx = (uint32_t)((x - s_snap->bgscrollx) & 0x1ff) << shift;
			if (srcx >= 512)
				continue;
			const uint8_t pix = (uint8_t)src[srcx];
			if (pix) {
				d[x] = (uint16_t)(0x100 | pix);
				p[x] |= 2;
			}
		}
	}
}

static void draw_sprites(void)
{
	const uint16_t *spr = s_snap->spr;
	const int nwords = (int)(s_spr_bytes / 2);
	int start = nwords - 4;
	const int height = s_gspr.height;
	for (int offs = 4; offs < nwords; offs += 4)
		if (spr[offs + 3 - 4] == 0x2000) {   // (end of the list)
			start = offs - 4;
			break;
		}
	const int colordiv = s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? 2 : 1;
	const uint16_t colorbase = s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? 0x600 : s_m == M_BIGTWINB ? 0x300 : 0x200;
	const uint32_t gran = s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? 32 : 16;
	for (int offs = start; offs >= 4; offs -= 4) {
		int sy = spr[offs + 3 - 4];
		const int flipx = (sy >> 14) & 1;
		const int sx = (spr[offs + 1] & 0x01ff) - 16 - 7;
		sy = (256 - 8 - height - sy) & 0xff;
		uint32_t code, color, pmask;
		if (s_m == M_BIGTWINB) {
			code = spr[offs + 2] >> 4;
			color = (spr[offs + 1] & 0xf000) >> 12;
			pmask = 0;
		} else {
			code = (uint32_t)(spr[offs + 2] >> s_codeshift);
			color = (uint32_t)(((spr[offs + 1] & 0x3e00) >> 9) / colordiv);
			int pri = (spr[offs + 1] & 0x8000) >> 15;
			if (!pri && (color & 0x0c) == 0x0c)
				pri = 2;
			pmask = s_pri_masks[pri];
		}
		const uint32_t ncol = s_m == M_BIGTWIN || s_m == M_BIGTWINB || s_m == M_EXCELSR || s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? 16 : 32;
		rbx_gfx_prio_transpen(&s_gspr, code, (uint16_t)(colorbase + gran * (color % ncol)), flipx, 0, sx + s_xoff,
		                      sy + s_yoff - s_vis_y0, rbx_video.bitmap, s_pri, rbx_video.pitch, VIS_W, s_vis_h, pmask);
	}
}

static void pm_render(void)
{
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < s_pal_n; i++) {
		const uint32_t e = s_snap->pal[i];
		if (s_pal555)   // RGBx_555
			pal[i] = pal5((e >> 11) & 31) << 16 | pal5((e >> 6) & 31) << 8 | pal5((e >> 1) & 31);
		else            // RRRRGGGGBBBBRGBx
			pal[i] = pal5(((e >> 11) & 0x1e) | ((e >> 3) & 1)) << 16 | pal5(((e >> 7) & 0x1e) | ((e >> 2) & 1)) << 8 |
			         pal5(((e >> 3) & 0x1e) | ((e >> 1) & 1));
	}
	pal[s_pal_n] = 0;
	memset(s_pri, 0, (size_t)rbx_video.pitch * (size_t)s_vis_h);
	const uint16_t *sc = s_snap->scroll;
	switch (s_m) {
	case M_BIGTWIN:
	case M_EXCELSR: {
		const int ex = s_m == M_EXCELSR;
		draw_tmap(&s_fg, s_snap->fgram, 0, (uint32_t)(sc[4] + 6), sc[5], NULL, ex ? 1 : 0);
		if (s_snap->bg_enable)
			draw_bitmap();
		if (ex) {
			draw_tmap(&s_tx, s_snap->txram, 0, (uint32_t)(sc[0] + 2), sc[1], NULL, 4);
			draw_sprites();
		} else {
			draw_sprites();
			draw_tmap(&s_tx, s_snap->txram, 0, (uint32_t)(sc[0] + 2), sc[1], NULL, 0);
		}
		break;
	}
	case M_WBEACHVL:
	case M_WBEACHVLA: {
		static uint32_t rowx[512];
		for (int i = 0; i < 512; i++)
			rowx[i] = i == 0 ? s_snap->fg_row0 : (i <= 256 ? s_snap->rowscroll[8 * (i - 1)] : 0);
		draw_tmap(&s_bg, s_snap->bgram, 3, (uint32_t)(sc[4] + 6), sc[5], NULL, 1);
		draw_tmap(&s_fg, s_snap->fgram, 2, s_snap->fgscrollx, sc[3] & 0x3ff, s_snap->fg_rowscroll_enable ? rowx : NULL, 2);
		draw_sprites();
		draw_tmap(&s_tx, s_snap->txram, 1, (uint32_t)(sc[0] + 2), sc[1], NULL, 0);
		break;
	}
	default:   // the Hard Times board
		if (!(sc[6] & 1)) {
			for (int y = 0; y < s_vis_h; y++)
				for (int x = 0; x < VIS_W; x++)
					rbx_video.bitmap[y * rbx_video.pitch + x] = (uint16_t)s_pal_n;
			break;
		}
		draw_tmap(&s_bg, s_snap->bgram, 6, sc[4], sc[5], NULL, 1);
		draw_tmap(&s_fg, s_snap->fgram, 5, sc[2], sc[3], NULL, 2);
		draw_sprites();
		draw_tmap(&s_tx, s_snap->txram, s_m == M_BIGTWINB ? 7 : 4, sc[0], sc[1], NULL, 0);
		break;
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t->pal, sizeof(t->pal));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->fgram, t->fgram, sizeof(t->fgram));
	memcpy(s_snap->txram, t->txram, sizeof(t->txram));
	memcpy(s_snap->bgram, t->bgram, sizeof(t->bgram));
	memcpy(s_snap->rowscroll, t->rowscroll, sizeof(t->rowscroll));
	memcpy(s_snap->scroll, t->scroll, sizeof(t->scroll));
	if (s_bitmap_hp)
		memcpy(s_snap->bitmap, *s_bitmap_hp, sizeof(s_snap->bitmap));
	if (!t->fg_rowscroll_enable)
		t->fg_row0 = t->fgscrollx;   // (row 0's scroll stays from the last single-scroll frame)
	s_snap->bgscrollx = t->bgscrollx;
	s_snap->bgscrolly = t->bgscrolly;
	s_snap->bg_enable = t->bg_enable;
	s_snap->bg_full = t->bg_full;
	s_snap->fg_rowscroll_enable = t->fg_rowscroll_enable;
	s_snap->fgscrollx = t->fgscrollx;
	s_snap->fg_row0 = t->fg_row0;
	rbx_video_frame_done();
}

// ---- init ----
static uint8_t asciitohex(uint8_t data)
{
	if (data >= 0x30 && data < 0x3a) data -= 0x30;
	data &= 0xdf;
	if (data >= 0x41 && data < 0x5b) data -= 0x37;
	return data;
}

// decode_pic_hex_dump: the program words (little-endian into s_picbuf) and the configuration word
static int decode_pic_hex(const uint8_t *hex, uint32_t hex_size, uint16_t *config)
{
	uint32_t src = 0, dst = 0;
	int have_config = 0;
	const uint32_t end = 0x2d4c < hex_size ? 0x2d4c : hex_size;
	memset(s_picbuf, 0, sizeof(s_picbuf));
	do {
		if (src + 3 < hex_size && hex[src] == ':' && hex[src + 1] == '1' && hex[src + 2] == '0') {
			src += 9;
			for (int offs = 0; offs < 32 && src + (uint32_t)offs + 3 < hex_size; offs += 4) {
				uint8_t hi = asciitohex(hex[src + offs]), lo = asciitohex(hex[src + offs + 1]);
				if (hi <= 0x0f && lo <= 0x0f) {
					uint32_t data = (uint32_t)(hi << 4 | lo);
					hi = asciitohex(hex[src + offs + 2]);
					lo = asciitohex(hex[src + offs + 3]);
					if (hi <= 0x0f && lo <= 0x0f) {
						data |= (uint32_t)(hi << 12 | lo << 8);
						if (dst < 0x800) {
							s_picbuf[dst * 2] = (uint8_t)data;
							s_picbuf[dst * 2 + 1] = (uint8_t)(data >> 8);
						}
						dst++;
					}
				}
			}
			src += 32;
		}
		if (src + 12 < hex_size && hex[src] == ':' && hex[src + 1] == '0' && hex[src + 2] == '2' && hex[src + 3] == '1') {
			src += 9;
			uint32_t data = (uint32_t)(asciitohex(hex[src]) << 4 | asciitohex(hex[src + 1]));
			data |= (uint32_t)(asciitohex(hex[src + 2]) << 12 | asciitohex(hex[src + 3]) << 8);
			*config = (uint16_t)data;
			have_config = 1;
			src = 0x7fff;
		}
		src++;
	} while (src < end);
	return have_config;
}

// decode with MAME's RGN_FRAC plane offsets of the whole region, from byte `start`, `count` elements
static int decode(rbx_gfx *g, int w, int h, int planes, const uint32_t *pl, const uint32_t *xo, const uint32_t *yo, uint32_t inc,
                  const uint8_t *region, uint32_t start, uint32_t count)
{
	const rbx_gfx_layout l = { w, h, planes, pl, xo, yo, inc };
	return rbx_gfx_decode(g, &l, region + start, (uint32_t)((uint64_t)count * inc / 8));
}

static void pm_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	if (s_bitmap_hp)
		memset(*s_bitmap_hp, 0, sizeof(*s_bitmap_hp));
	t->oki_bank = 1;   // (configure_oki_banks: entry 1)
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	if (s_m == M_WBEACHVLA)
		mcs51_reset(&s_mcs);
	else
		pic16c5x_reset(&s_pic);
	oki_reset(&s_oki);
}

static void pm_exit(void);

static int pm_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const int pic_decode = colon && !strcmp(colon + 1, "pic_decode");
	if (colon)
		*colon = 0;
	s_m = !strcmp(mach, "bigtwin") ? M_BIGTWIN : !strcmp(mach, "bigtwinb") ? M_BIGTWINB : !strcmp(mach, "wbeachvl_pic") ? M_WBEACHVL :
	      !strcmp(mach, "wbeachvl_mcs") ? M_WBEACHVLA : !strcmp(mach, "excelsr") ? M_EXCELSR : !strcmp(mach, "hrdtimes") ? M_HRDTIMES :
	      !strcmp(mach, "hotmind") ? M_HOTMIND : M_LUCKBOOMH;
	const int hrd_board = s_m == M_HRDTIMES || s_m == M_HOTMIND || s_m == M_LUCKBOOMH;
	s_vis_y0 = 16;
	s_vis_h = hrd_board ? 224 : 240;
	s_pal555 = s_m == M_WBEACHVL || s_m == M_WBEACHVLA;
	s_pal_n = s_pal555 ? 2048 : 1024;
	s_bankmask = hrd_board ? 3 : 0;
	s_porta = !(s_m == M_HOTMIND || s_m == M_LUCKBOOMH);
	s_codeshift = s_m == M_BIGTWIN ? 4 : s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? 0 : 2;
	s_xoff = s_m == M_BIGTWINB ? 1 : s_m == M_HRDTIMES ? -8 : (s_m == M_HOTMIND || s_m == M_LUCKBOOMH) ? -9 : 0;
	s_yoff = hrd_board ? -8 : 0;
	{
		static const uint16_t pm_none[3] = { 0, 0, 0 }, pm_ex[3] = { 0, 0xfffc, 0xfff0 }, pm_w[3] = { 0xfff0, 0xfffc, 0 };
		memcpy(s_pri_masks, s_m == M_BIGTWIN || s_m == M_BIGTWINB ? pm_none : s_m == M_EXCELSR ? pm_ex : pm_w, sizeof(s_pri_masks));
	}
	s_spr_bytes = s_m == M_BIGTWIN || s_m == M_BIGTWINB ? 0x400 : s_m == M_EXCELSR ? 0xd00 : 0x1000;

	uint32_t ts, ss = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	const uint8_t *tiles = rbx_region("tiles", &ts);
	const uint8_t *sprites = s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? NULL : rbx_region("sprites", &ss);
	if (!s_rom || !s_oki_rom || !tiles || (!sprites && !(s_m == M_WBEACHVL || s_m == M_WBEACHVLA))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_numbanks = s_oki_size / 0x20000;
	if (!s_numbanks)
		s_numbanks = 1;
	m68k_bus_swap16(s_rom, s_rom_size);

	// the sound CPU's program
	uint16_t pic_config = 0;
	int have_config = 0;
	if (s_m == M_WBEACHVLA) {
		const uint8_t *mr = rbx_region("audiomcs", &ps);
		if (!mr) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		mcs51_init(&s_mcs, mr, ps);
		s_mcs.port_in = mcs_in;
		s_mcs.port_out = mcs_out;
	} else {
		const uint8_t *pr = rbx_region("audiopic", &ps);
		if (pic_decode) {
			uint32_t hs;
			const uint8_t *hex = rbx_region("pic_hex", &hs);
			if (!hex) {
				rbx_fail("%s: ROM regions missing", g->set);
				return -1;
			}
			have_config = decode_pic_hex(hex, hs, &pic_config);
			s_pic_rom = s_picbuf;
			ps = sizeof(s_picbuf);
		} else {
			if (!pr) {
				rbx_fail("%s: ROM regions missing", g->set);
				return -1;
			}
			memset(s_picbuf, 0, sizeof(s_picbuf));
			memcpy(s_picbuf, pr, ps < sizeof(s_picbuf) ? ps : sizeof(s_picbuf));
			s_pic_rom = s_picbuf;
			ps = sizeof(s_picbuf);
		}
		pic16c5x_init(&s_pic, PIC16C57, s_pic_rom, ps, NULL);
		if (have_config)
			pic16c5x_set_config(&s_pic, pic_config);
		s_pic.read_port = pic_read;
		s_pic.write_port = pic_write;
	}

	// graphics
	{
		static uint32_t x8[8], y8[8], x16[16], y16[16], x32[32], y32[32], xh[16], yh[16], yc[8], pl[6];
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)i;
			y8[i] = (uint32_t)i * 8;
			x16[i] = (uint32_t)i;
			x16[8 + i] = (uint32_t)(128 + i);
			xh[i] = (uint32_t)i;
			xh[8 + i] = (uint32_t)(256 + i);
			yc[i] = (uint32_t)i * 16;
		}
		for (int i = 0; i < 16; i++) {
			y16[i] = (uint32_t)i * 8;
			yh[i] = (uint32_t)i * 16;
		}
		for (int k = 0; k < 4; k++)
			for (int i = 0; i < 8; i++)
				x32[8 * k + i] = (uint32_t)(k * 128 + i);
		for (int i = 0; i < 16; i++) {
			y32[i] = (uint32_t)i * 8;
			y32[16 + i] = (uint32_t)(64 + i) * 8;
		}
		int rc = 0;
		if (s_m == M_WBEACHVL || s_m == M_WBEACHVLA) {   // 6 bpp tiles, RGN_FRAC(1,6); sprites 5 bpp
			const uint32_t f = ts / 6 * 8;
			for (int i = 0; i < 6; i++)
				pl[i] = (uint32_t)(5 - i) * f;
			const uint32_t n16 = ts / 6 / 32, n8 = ts / 6 / 8;
			rc |= decode(&s_gspr, 16, 16, 5, pl + 1, x16, y16, 256, tiles, 0, n16);
			rc |= decode(&s_gtile, 16, 16, 6, pl, x16, y16, 256, tiles, 0, n16);
			rc |= decode(&s_gtx, 8, 8, 6, pl, x8, y8, 64, tiles, 0, n8);
			s_tx = (tmap){ &s_gtx, 8, 64, 32, 0, 1, 0, 0x400, 64, 8 };
			s_fg = (tmap){ &s_gtile, 16, 64, 32, 0, 1, 0, 0x000, 64, 16 };
			s_bg = (tmap){ &s_gtile, 16, 64, 32, 0, 0, 0, 0x000, 64, 16 };
		} else if (s_m == M_BIGTWIN || s_m == M_EXCELSR) {   // RGN_FRAC(1,4) planes 3/4 .. 0
			const uint32_t f = ts / 4 * 8, fs = ss / 4 * 8;
			const uint32_t plt[4] = { 3 * f, 2 * f, f, 0 }, pls[4] = { 3 * fs, 2 * fs, fs, 0 };
			static uint32_t pt[4], ps4[4];
			memcpy(pt, plt, sizeof(pt));
			memcpy(ps4, pls, sizeof(ps4));
			if (s_m == M_BIGTWIN) {
				rc |= decode(&s_gspr, 32, 32, 4, ps4, x32, y32, 1024, sprites, 0, ss / 4 / 128);
				rc |= decode(&s_gtile, 16, 16, 4, pt, x16, y16, 256, tiles, 0, ts / 4 / 32);
				rc |= decode(&s_gtx, 8, 8, 4, pt, x8, y8, 256, tiles, 0, ts / 4 / 32);
				s_tx = (tmap){ &s_gtx, 8, 64, 32, 0, 1, 0, 0x080, 16, 8 };
			} else {
				rc |= decode(&s_gspr, 16, 16, 4, ps4, x16, y16, 256, sprites, 0, ss / 4 / 32);
				rc |= decode(&s_gtile, 16, 16, 4, pt, x16, y16, 256, tiles, 0, ts / 4 / 32);
				s_tx = (tmap){ &s_gtile, 16, 32, 32, 0, 1, 0, 0x080, 16, 8 };
			}
			s_fg = (tmap){ &s_gtile, 16, 32, 32, 0, 0, 0, 0x000, 16, 8 };
			if (!(s_bitmap_hp = calloc(1, sizeof(*s_bitmap_hp))))
				rc |= 1;
		} else {   // the Hard Times board: planes { 2/4 + 8, 2/4, 0/4 + 8, 0/4 }
			const uint32_t f = ts / 4 * 8, fs = ss / 4 * 8;
			static uint32_t pt[4], ps4[4];
			pt[0] = 2 * f + 8; pt[1] = 2 * f; pt[2] = 8; pt[3] = 0;
			ps4[0] = 2 * fs + 8; ps4[1] = 2 * fs; ps4[2] = 8; ps4[3] = 0;
			if (s_m != M_BIGTWINB)
				rc |= decode(&s_gspr, 16, 16, 4, ps4, xh, yh, 512, sprites, 0, ss / 2 / 64);   // hrdtimes_full_layout
			const uint32_t ntile = ts / 4 / 64;
			if (s_m == M_LUCKBOOMH) {
				rc |= decode(&s_gtile, 16, 16, 4, pt, xh, yh, 512, tiles, 0, ts / 2 / 64);
				rc |= decode(&s_gfg, 16, 16, 4, pt, xh, yh, 512, tiles, 0, ts / 2 / 64);
			} else {
				const uint32_t fgstart = s_m == M_HRDTIMES ? 0x80000 : s_m == M_HOTMIND ? 0x20000 : 0x40000;
				rc |= decode(&s_gtile, 16, 16, 4, pt, xh, yh, 512, tiles, 0, ntile);
				rc |= decode(&s_gfg, 16, 16, 4, pt, xh, yh, 512, tiles, fgstart, ntile);
			}
			const uint32_t txstart = s_m == M_HRDTIMES ? 0xfc000 : s_m == M_BIGTWINB ? 0x40000 : 0x30000;
			rc |= decode(&s_gtx, 8, 8, 4, pt, xh, yc, 128, tiles, txstart, s_m == M_HRDTIMES ? 0x400 : 0x1000);
			const int dtx = s_m == M_HRDTIMES ? -14 : s_m == M_HOTMIND ? -14 : s_m == M_LUCKBOOMH ? -9 : 0;
			const int dfg = s_m == M_HRDTIMES ? -10 : s_m == M_HOTMIND ? -14 : s_m == M_LUCKBOOMH ? -11 : 0;
			const int dbg = s_m == M_HRDTIMES ? -12 : s_m == M_HOTMIND ? -14 : s_m == M_LUCKBOOMH ? -13 : -4;
			s_tx = (tmap){ &s_gtx, 8, 64, 64, 0, 1, dtx, (uint16_t)(s_m == M_BIGTWINB ? 0x200 : 0x100), 16, (uint16_t)(s_m == M_BIGTWINB ? 16 : 8) };
			s_fg = (tmap){ &s_gfg, 16, s_m == M_HRDTIMES ? 128 : 32, 32, s_m == M_HRDTIMES, 1, dfg, 0, 16, 16 };
			s_bg = (tmap){ &s_gtile, 16, 32, 32, 0, 0, dbg, 0, 16, 16 };
		}
		if (s_m == M_BIGTWINB) {   // spritelayout (32x32, RGN_FRAC(1,4) planes 3/4 .. 0)
			const uint32_t fs = ss / 4 * 8;
			static uint32_t ps4[4];
			ps4[0] = 3 * fs; ps4[1] = 2 * fs; ps4[2] = fs; ps4[3] = 0;
			rc = decode(&s_gspr, 32, 32, 4, ps4, x32, y32, 1024, sprites, 0, ss / 4 / 128) || rc;
		}
		if (rc) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			pm_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(OKI_CLOCK / 132) || rbx_video_setup(VIS_W, s_vis_h, s_pal_n + 1) ||
	    !(s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * 256, 1))) {
		rbx_fail("%s: out of memory", g->set);
		pm_exit();
		return -1;
	}
	oki_init(&s_oki, OKI_CLOCK, 1, s_oki_rom, s_oki_size, 256);   // (1.0)
	s_oki.read = oki_rd;
	s_has_eeprom = s_m == M_WBEACHVL || s_m == M_WBEACHVLA || s_m == M_HOTMIND;
	if (s_has_eeprom) {
		eepser_init(&s_eeprom, EEPSER_93CXX, 64, 16, CPU_CLOCK);
		eepser_default(&s_eeprom, NULL, 0);
		memset(s_eeprom.data, 0, sizeof(s_eeprom.data));   // (default_value(0))
		eepser_nv_load(&s_eeprom, g->set);
	}
	{
		static const char *const n_std[5] = { "SYSTEM", "P1", "P2", "DSW2", "DSW1" };
		static const char *const n_w[5] = { "SYSTEM", "P1", "P2", "P3", "P4" };
		static const char *const n_hm[5] = { "COINS", "P1", "DISPENSER", "DSW2", "DSW1" };
		static const char *const n_lb[5] = { "COINS", "P1", "DISPENSER", "", "SERVICE" };
		const char *const *n = s_m == M_WBEACHVL || s_m == M_WBEACHVLA ? n_w : s_m == M_HOTMIND ? n_hm : s_m == M_LUCKBOOMH ? n_lb : n_std;
		for (int i = 0; i < 5; i++)
			s_port[i] = n[i][0] ? rbx_port_find(n[i]) : -1;
		s_eep_port = s_m == M_HOTMIND ? 2 : 0;
		s_eep_bit = s_m == M_HOTMIND ? 0x40 : 0x80;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	uint8_t *w = (uint8_t *)t->wram;
	switch (s_m) {
	case M_BIGTWIN:
		m68k_bus_map(0, 0xfffff, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x440000, 0x4403ff, t->spr, 0x400, 1, 1);
		m68k_bus_map(0x600000, 0x67ffff, *s_bitmap_hp, sizeof(*s_bitmap_hp), 1, 1);
		m68k_bus_map(0xff0000, 0xffffff, w, 0x10000, 1, 1);
		break;
	case M_EXCELSR:
		m68k_bus_map(0, s_rom_size - 1, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x440000, 0x440cff, t->spr, 0xd00, 1, 1);
		m68k_bus_map(0x500000, 0x500fff, t->fgram, 0x1000, 1, 1);
		m68k_bus_map(0x501000, 0x501fff, t->txram, 0x1000, 1, 1);
		m68k_bus_map(0x600000, 0x67ffff, *s_bitmap_hp, sizeof(*s_bitmap_hp), 1, 1);
		m68k_bus_map(0x780000, 0x7807ff, t->pal, 0x800, 1, 1);
		m68k_bus_map(0xff0000, 0xffffff, w, 0x10000, 1, 1);
		break;
	case M_WBEACHVL:
	case M_WBEACHVLA:
		m68k_bus_map(0, s_rom_size - 1, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x440000, 0x440fff, t->spr, 0x1000, 1, 1);
		m68k_bus_map(0x500000, 0x501fff, t->bgram, 0x2000, 1, 1);
		m68k_bus_map(0x504000, 0x505fff, t->fgram, 0x2000, 1, 1);
		m68k_bus_map(0x508000, 0x509fff, t->txram, 0x2000, 1, 1);
		m68k_bus_map(0x50f000, 0x50ffff, t->rowscroll, 0x1000, 1, 1);
		m68k_bus_map(0xff0000, 0xffffff, w, 0x10000, 1, 1);
		break;
	case M_HRDTIMES:
		m68k_bus_map(0, 0x7ffff, s_rom, 0x80000, 1, 0);
		m68k_bus_map(0x80000, 0xbffff, t->hwram, sizeof(t->hwram), 1, 1);
		m68k_bus_map(0xc0000, 0xfffff, s_rom + 0xc0000, 0x40000, 1, 0);
		m68k_bus_map(0x100000, 0x103fff, t->bgram, 0x4000, 1, 1);
		m68k_bus_map(0x104000, 0x107fff, t->fgram, 0x4000, 1, 1);
		m68k_bus_map(0x108000, 0x10ffff, t->txram, 0x8000, 1, 1);
		m68k_bus_map(0x200000, 0x200fff, t->spr, 0x1000, 1, 1);
		m68k_bus_map(0x280000, 0x2807ff, t->pal, 0x800, 1, 1);
		break;
	default:   // bigtwinb, hotmind, luckboomh
		m68k_bus_map(0, s_rom_size - 1, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x100000, 0x103fff, t->bgram, 0x4000, 1, 1);
		m68k_bus_map(0x104000, 0x107fff, t->fgram, 0x4000, 1, 1);
		m68k_bus_map(0x108000, 0x10ffff, t->txram, 0x8000, 1, 1);
		if (s_m == M_BIGTWINB)
			m68k_bus_map(0x201000, 0x2013ff, t->spr, 0x400, 1, 1);
		else
			m68k_bus_map(0x200000, 0x200fff, t->spr, 0x1000, 1, 1);
		if (s_m != M_LUCKBOOMH)
			m68k_bus_map(0x280000, 0x2807ff, t->pal, 0x800, 1, 1);
		if (s_m == M_LUCKBOOMH) {
			m68k_bus_map(0xff0000, 0xff03ff, w, 0x400, 1, 1);
			m68k_bus_map(0xff8000, 0xffffff, w + 0x8000, 0x8000, 1, 1);
		} else
			m68k_bus_map(0xff0000, 0xffffff, w, 0x10000, 1, 1);
		break;
	}
	m68k_bus.read8 = m_read8;
	m68k_bus.read16 = m_read16;
	m68k_bus.write8 = m_write8;
	m68k_bus.write16 = m_write16;
	pm_reset();
	return 0;
}

static void pm_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	if (s_has_eeprom && t)
		eepser_nv_save(&s_eeprom);
	s_has_eeprom = 0;
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gtile);
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gtx);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_bitmap_hp);
	s_bitmap_hp = NULL;
	free(t);
	t = NULL;
}

static void pm_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int vbl = s_vis_y0 + s_vis_h;
	const int irq = (s_m == M_HRDTIMES || s_m == M_HOTMIND || s_m == M_LUCKBOOMH) ? 6 : 2;
	for (int line = 0; line < LINES; line++) {
		if (line == vbl) {
			vblank_capture();
			m68k_bus_hold_irq(irq);   // (irqN_line_hold)
		}
		const int cm = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		t->cyc += (uint64_t)m68k_execute(cm);
		if (s_m == M_WBEACHVLA) {
			if (t->mcs_int1) {   // (the latch's data pending: INT1, HOLD_LINE)
				mcs51_set_input(&s_mcs, MCS51_INT1_LINE, 1);
				t->mcs_int1 = 2;
			}
			mcs51_execute(&s_mcs, rbx_line_cycles(&t->pic_frac, MCS_CYCLES, FRAME_MHZ, LINES));
			if (t->mcs_int1 == 2 && (s_mcs.st.irq_active || (s_mcs.st.tcon & 4))) {
				mcs51_set_input(&s_mcs, MCS51_INT1_LINE, 0);
				t->mcs_int1 = 0;
			}
		} else
			pic16c5x_execute(&s_pic, rbx_line_cycles(&t->pic_frac, PIC_CYCLES, FRAME_MHZ, LINES));
		const int n = rbx_line_cycles(&t->oki_frac, OKI_CLOCK / 132, FRAME_MHZ, LINES);
		for (int i = 0; i < n; i++)
			rbx_audio_put(oki_sample(&s_oki));
	}
}

static int pm_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "pm", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	if (s_bitmap_hp)
		rc |= rbx_state_io(ctx, "pm_bitmap", *s_bitmap_hp, sizeof(*s_bitmap_hp));
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irqs[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	rc |= rbx_state_io(ctx, "pm_m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "pm_irq", irqs, sizeof(irqs));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irqs[0]);
		m68k_bus_cur->irq_asserted = irqs[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	if (s_m == M_WBEACHVLA)
		rc |= rbx_state_io(ctx, "pm_mcs", &s_mcs.st, sizeof(s_mcs.st));
	else
		rc |= rbx_state_io(ctx, "pm_pic", &s_pic, (uint32_t)pic16c5x_state_size());
	rc |= rbx_state_io(ctx, "pm_oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	if (s_has_eeprom)
		rc |= eepser_state(&s_eeprom, ctx, load, "pm_eep");
	return rc ? -1 : 0;
}

static int pm_save(void *ctx) { return pm_state(ctx, 0); }
static int pm_load(void *ctx) { return pm_state(ctx, 1); }
static int pm_supported(const char *machine)
{
	static const char *const ok[] = { "bigtwin", "bigtwinb", "wbeachvl_pic", "wbeachvl_mcs", "excelsr", "hrdtimes", "hotmind",
	                                  "luckboomh" };
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_playmark = { "Playmark", pm_init, pm_exit, pm_reset, pm_frame, pm_save, pm_load,
                                      pm_supported, pm_render, NULL };
