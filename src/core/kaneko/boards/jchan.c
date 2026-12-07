/*  Kaneko Jackie Chan - The Kung-Fu Master / Jackie Chan in Fists of Fire. Ported from MAME 0.289
    src/mame/kaneko/jchan.cpp (BSD-3-Clause, copyright-holders: David Haywood), with kaneko_tmap.cpp (VIEW2),
    kaneko_rlespr.cpp (kaneko_rlespr.inc) and kaneko_toybox.cpp (kaneko_toybox.inc, shared with kaneko16.c).
    Two 68000s at 16 MHz sharing 0x400000-0x403fff (a command word at 0x403ffe raises IRQ 4 on the sub CPU); the main
    CPU has the TOYBOX MCU (simulated) and the first RLE sprite chip, the sub CPU the VIEW2 tilemaps, the second RLE
    sprite chip (backgrounds) and the YMZ280B. Palette 32768 xGRB 555.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k_multi.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/eepromser.h"
#include "../../sound/ymz280b.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 320
#define VIS_H 240
#define LINES 261
#define CPU_HZ 16000000
// screen.set_raw(28.636363_MHz_XTAL / 4, 460, 0, 320, 261, 0, 240): a line is 460 * 4 / 28636363 s
#define LINE_NUM ((int64_t)CPU_HZ * 460 * 4)
#define LINE_DEN 28636363
#define FRAME_MHZ 59629

#define RLE_W VIS_W
#define RLE_H VIS_H
#include "kaneko_rlespr.inc"

// (kaneko_toybox.inc's game checks: none of these here)
enum { M_JCHAN, M_BONKADV = 100, M_GTMRE, M_GTMR2 };
static int s_m = M_JCHAN;

// (the sampled activity marks, ADR-155: RBX_PROF=1 on the harness, the device's profile lines)
enum { JC_PA_MAIN = RBX_PA_DRV, JC_PA_SUB, JC_PA_SOUND, JC_PA_SNAP, JC_PA_END };
static const char *const s_pa_names[] = { "main", "sub", "sound", "snap" };

static uint8_t *s_rom, *s_srom, *s_tiles, *s_ymzrom, *s_mcudata;
static uint32_t s_rom_size, s_srom_size, s_tiles_size, s_ymz_size, s_tile_count;
static int s_port_p1, s_port_p2, s_port_sys, s_port_extra, s_port_dsw1;
static eepser_t s_eeprom;
static ymz280b_t s_ymz;
static rlespr_t s_spr[2];
static int32_t *s_l, *s_r;
static int s_n, s_cap;

static struct jchan_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];      // main 200000
	uint16_t mcuram[0x10000 / 2];   // main 300000
	uint16_t shared[0x4000 / 2];    // 400000 (both)
	uint16_t spr[2][0x4000 / 2];    // main 500000, sub 700000
	uint16_t sprregs[2][0x40 / 2];  // main 600000, sub 780000
	uint16_t pal[0x10000 / 2];      // main 700000
	uint16_t sram[0x10000 / 2];     // sub 100000
	uint16_t view2[0x4000 / 2];     // sub 500000: vram_1, vram_0, scroll_1, scroll_0
	uint16_t v2regs[0x20 / 2];      // sub 600000
	uint16_t ctrl[4];
	uint16_t mcu_com[4];
	uint32_t spr32[2][0x4000 / 4];  // the sprite RAMs as copied at line 240 (one frame late)
	uint32_t regs32[2][0x40 / 4];
	int32_t irq_sub_enable;
	int32_t spr_buffer[2];
	int64_t debt[2], line_acc;
	uint64_t sub_cycles;            // the sub CPU's clock (for the YMZ280B)
	uint64_t ymz_done;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t view2[0x4000 / 2];
	uint16_t v2regs[0x20 / 2];
	uint32_t pens[0x8000];
	int buf[2];
	int pal_dirty;
	uint32_t spr32[2][0x4000 / 4];   // the sprite lists and registers the frame's sprites are drawn from
	uint32_t regs32[2][0x40 / 4];
	int pending[2];                  // 1: that chip's sprites not drawn yet (taken by whoever draws them)
} *s_snap;
static uint32_t *s_pens;   // the live pens (b.pal decoded)
static int s_pens_dirty;

static void jc_irq(int cpu, int level);   // (an interrupt for a CPU: held back while it owes lines)
static uint32_t port_read(int p) { return p >= 0 ? (rbx_port_read(p) & 0xff00) : 0; }   // (MAME: bits no field covers read 0)
#define rbx_port_read(p) port_read(p)
#include "kaneko_toybox.inc"
#undef rbx_port_read

// ---- sound ----
static uint64_t sub_now(void)
{
	return b.sub_cycles + (m68k_multi_current() == 1 ? (uint64_t)m68k_cycles_run() : 0);
}

static void ymz_sync(void)
{
	const uint64_t due = sub_now() * ymz280b_rate(&s_ymz) / CPU_HZ;
	if (due > b.ymz_done) {
		int n = (int)(due - b.ymz_done);
		if (n > s_cap - s_n)
			n = s_cap - s_n;
		if (n > 0) {
			const unsigned pa = rbx_prof_enter(JC_PA_SOUND);
			memset(s_l + s_n, 0, sizeof(int32_t) * (size_t)n);
			memset(s_r + s_n, 0, sizeof(int32_t) * (size_t)n);
			ymz280b_render(&s_ymz, s_l + s_n, s_r + s_n, n);
			s_n += n;
			rbx_prof_leave(pa);
		}
		b.ymz_done = due;
	}
}

// ---- palette (xGRB 555) ----
static inline int pal5(int v) { return (v << 3) | (v >> 2); }
static void pen_set(int i)
{
	const uint16_t d = b.pal[i];
	s_pens[i] = (uint32_t)pal5((d >> 5) & 31) << 16 | (uint32_t)pal5((d >> 10) & 31) << 8 | (uint32_t)pal5(d & 31);
	s_pens_dirty = 1;
}

// ---- buses ----
static inline void combine(uint16_t *p, uint16_t v, uint16_t mask) { *p = (uint16_t)((*p & ~mask) | (v & mask)); }

static uint16_t rd16(uint32_t a)
{
	a &= 0xfffffe;
	if (m68k_multi_current() == 0) {
		if (a >= 0x400000 && a < 0x404000)
			return b.shared[(a & 0x3fff) >> 1];
		if (a >= 0x600000 && a < 0x600040)
			return b.sprregs[0][(a & 0x3f) >> 1];
		if (a >= 0xf00000 && a < 0xf00008) {
			switch ((a >> 1) & 3) {
			case 0: return (uint16_t)port_read(s_port_p1);
			case 1: return (uint16_t)port_read(s_port_p2);
			case 2: return (uint16_t)port_read(s_port_sys);
			default: return (uint16_t)port_read(s_port_extra);
			}
		}
		if (a == 0x370000)
			return 0;   // mcu_status_r
		return 0xffff;
	}
	if (a >= 0x400000 && a < 0x404000)
		return b.shared[(a & 0x3fff) >> 1];
	if (a >= 0x600000 && a < 0x600020)
		return b.v2regs[(a & 0x1f) >> 1];
	if (a >= 0x780000 && a < 0x780040)
		return b.sprregs[1][(a & 0x3f) >> 1];
	return 0xffff;
}

static uint8_t rd8(uint32_t a)
{
	const uint16_t v = rd16(a);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void spriteregs_w(int chip, uint32_t off, uint16_t v, uint16_t mask)
{
	combine(&b.sprregs[chip][off], v, mask);
	off >>= 1;
	b.regs32[chip][off] = (uint32_t)b.sprregs[chip][off * 2 + 1] << 16 | b.sprregs[chip][off * 2];
}

static void wr16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	if (m68k_multi_current() == 0) {
		if (a >= 0x400000 && a < 0x404000) {
			combine(&b.shared[(a & 0x3fff) >> 1], v, mask);
			if (a == 0x403ffe) {   // main2sub_cmd_w
				jc_irq(1, 4);
			}
			return;
		}
		if (a >= 0x600000 && a < 0x600040) {
			spriteregs_w(0, (a & 0x3f) >> 1, v, mask);
			return;
		}
		if (a >= 0x700000 && a < 0x710000) {
			const int i = (int)((a & 0xffff) >> 1);
			combine(&b.pal[i], v, mask);
			pen_set(i);
			return;
		}
		if (a >= 0xf00000 && a < 0xf00008) {
			combine(&b.ctrl[(a >> 1) & 3], v, mask);
			b.irq_sub_enable = ((v & mask) >> 15) & 1;   // ctrl_w (hack / guess in MAME)
			return;
		}
		switch (a) {
		case 0x330000: toybox_com_w(0, v, mask); return;
		case 0x340000: toybox_com_w(1, v, mask); return;
		case 0x350000: toybox_com_w(2, v, mask); return;
		case 0x360000: toybox_com_w(3, v, mask); return;
		default: return;   // (the watchdog)
		}
	}
	if (a >= 0x400000 && a < 0x404000) {
		combine(&b.shared[(a & 0x3fff) >> 1], v, mask);
		if (a == 0x400000) {   // sub2main_cmd_w
			jc_irq(0, 3);
		}
		return;
	}
	if (a >= 0x600000 && a < 0x600020) {
		combine(&b.v2regs[(a & 0x1f) >> 1], v, mask);
		return;
	}
	if (a >= 0x780000 && a < 0x780040) {
		spriteregs_w(1, (a & 0x3f) >> 1, v, mask);
		return;
	}
	if (a >= 0x800000 && a < 0x800004) {   // YMZ280B (umask 0x00ff)
		if (mask & 0x00ff) {
			ymz_sync();
			ymz280b_write(&s_ymz, (int)((a >> 1) & 1), (uint8_t)v);
		}
		return;
	}
}

static void wr16(uint32_t a, uint16_t v) { wr16m(a, v, 0xffff); }
static void wr8(uint32_t a, uint8_t v) { wr16m(a & ~1u, (uint16_t)(v << 8 | v), a & 1 ? 0x00ff : 0xff00); }

static void map_cpus(void)
{
	// main
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x1fffff, s_rom, 0x200000, 1, 0);
	m68k_bus_map(0x200000, 0x20ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x300000, 0x30ffff, b.mcuram, sizeof(b.mcuram), 1, 1);
	m68k_bus_map(0x400000, 0x402fff, b.shared, 0x3000, 1, 1);
	m68k_bus_map(0x403000, 0x403fff, b.shared + 0x1800, 0x1000, 1, 0);   // (0x403ffe: the command)
	m68k_bus_map(0x500000, 0x503fff, b.spr[0], sizeof(b.spr[0]), 1, 1);
	m68k_bus_map(0x700000, 0x70ffff, b.pal, sizeof(b.pal), 1, 0);
	m68k_bus.read8 = rd8;
	m68k_bus.read16 = rd16;
	m68k_bus.write8 = wr8;
	m68k_bus.write16 = wr16;
	m68k_multi_capture(0);
	// sub
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_srom, 0x100000, 1, 0);
	m68k_bus_map(0x100000, 0x10ffff, b.sram, sizeof(b.sram), 1, 1);
	m68k_bus_map(0x400000, 0x400fff, b.shared, 0x1000, 1, 0);            // (0x400000: the command)
	m68k_bus_map(0x401000, 0x403fff, b.shared + 0x800, 0x3000, 1, 1);
	m68k_bus_map(0x500000, 0x503fff, b.view2, sizeof(b.view2), 1, 1);
	m68k_bus_map(0x700000, 0x703fff, b.spr[1], sizeof(b.spr[1]), 1, 1);
	m68k_bus.read8 = rd8;
	m68k_bus.read16 = rd16;
	m68k_bus.write8 = wr8;
	m68k_bus.write16 = wr16;
	m68k_multi_capture(1);
	m68k_multi_finish();
}

// ---- video ----
static inline int wrap(int v, int n) { return v < 0 ? n - (-v) % n : v % n; }

// one VIEW2 layer (l 0: vram_0 / scroll_0, 1: vram_1 / scroll_1) on screen line y: the opaque pixel of the highest key
// (category * 2 + layer) shows (MAME draws the categories 0-7 in turn, each over the two layers); the priority buffer
// gets the categories of every opaque pixel ORed (MAME's tilemap priority write)
static void draw_layer_line(int l, int y, uint8_t *best, uint16_t *d, uint8_t *pr)
{
	const uint16_t *regs = s_snap->v2regs;
	const uint16_t ctrl = regs[4];
	if (l == 0 ? (ctrl & 0x1000) : (ctrl & 0x0010))
		return;
	const int flipy = (ctrl >> 8) & 1, flipx = (ctrl >> 9) & 1;
	const uint16_t *vram = s_snap->view2 + (l == 0 ? 0x800 : 0x000);
	const uint16_t *lscroll = s_snap->view2 + (l == 0 ? 0x1800 : 0x1000);
	const int lsen = l == 0 ? (ctrl >> 11) & 1 : (ctrl >> 3) & 1;
	const uint16_t scx = l == 0 ? regs[2] : regs[0];
	const int scy = (l == 0 ? regs[3] : regs[1]) >> 6;
	const int ldx = 33 + (l ? 2 : 0);   // set_offset(33, 11, 320, 240)
	const int dx = -ldx, dxf = VIS_W + ldx - 1, dy = -11, dyf = VIS_H + 11 - 1;
	const int yv = wrap(!flipy ? dy - scy : VIS_H - 512 - (dyf - scy), 512);
	const int py = wrap(y - yv, 512);
	const int ly = flipy ? 511 - py : py;
	const int rs = (scx + (lsen ? lscroll[ly] : 0)) >> 6;
	const int xv = wrap(!flipx ? dx - rs : VIS_W - 512 - (dxf - rs), 512);
	if (!s_tile_count)
		return;
	const uint16_t *row = vram + (ly >> 4) * 64;
	for (int x = 0; x < VIS_W;) {
		const int px = (x - xv) & 511;
		const int lx = flipx ? 511 - px : px;
		const int fx0 = lx & 15;
		int n = flipx ? fx0 + 1 : 16 - fx0;
		if (n > VIS_W - x)
			n = VIS_W - x;
		const uint16_t attr = row[(lx >> 4) * 2], code = row[(lx >> 4) * 2 + 1];
		const int cat = (attr >> 8) & 7;
		const int key = cat * 2 + l + 1;
		const uint8_t *t = s_tiles + rbx_wrap(code, s_tile_count) * 128;
		const int tflipx = attr & 1;
		const int fy = (attr & 2) ? 15 - (ly & 15) : (ly & 15);
		const uint16_t pbase = (uint16_t)(((attr >> 2) & 0x3f) * 16);
		const uint8_t *r = t + ((fy & 8) << 3) + ((fy & 7) << 2);
		if (!(r[0] | r[1] | r[2] | r[3] | r[32] | r[33] | r[34] | r[35])) {
			x += n;
			continue;
		}
		// the tile's columns in screen order: screen pixel x + i shows column c0 + i (flipx ^ tflipx: tp reversed)
		uint8_t tp[16];
		const int c0 = tflipx ? 15 - fx0 : fx0;
		int s0;
		if (!(flipx ^ tflipx)) {
			for (int k = 0; k < 4; k++) {
				tp[2 * k] = (uint8_t)(r[k] & 15);
				tp[2 * k + 1] = (uint8_t)(r[k] >> 4);
				tp[8 + 2 * k] = (uint8_t)(r[32 + k] & 15);
				tp[8 + 2 * k + 1] = (uint8_t)(r[32 + k] >> 4);
			}
			s0 = c0;
		} else {
			for (int k = 0; k < 4; k++) {
				tp[15 - 2 * k] = (uint8_t)(r[k] & 15);
				tp[14 - 2 * k] = (uint8_t)(r[k] >> 4);
				tp[7 - 2 * k] = (uint8_t)(r[32 + k] & 15);
				tp[6 - 2 * k] = (uint8_t)(r[32 + k] >> 4);
			}
			s0 = 15 - c0;
		}
		const uint8_t *sp = tp + s0;
		uint8_t *bx = best + x, *px8 = pr + x;
		uint16_t *dx8 = d + x;
		if (l == 0) {   // (the first layer: nothing drawn under it yet)
			for (int i = 0; i < n; i++) {
				const int pix = sp[i];
				if (pix) {
					px8[i] = (uint8_t)cat;
					bx[i] = (uint8_t)key;
					dx8[i] = (uint16_t)(pbase + pix);
				}
			}
		} else {
			for (int i = 0; i < n; i++) {
				const int pix = sp[i];
				if (pix) {
					px8[i] |= (uint8_t)cat;
					if (key > bx[i]) {
						bx[i] = (uint8_t)key;
						dx8[i] = (uint16_t)(pbase + pix);
					}
				}
			}
		}
		x += n;
	}
}

// a band of lines (the render thread and the threads waiting for it or helping take the bands, as lordgun.c)
#define JC_BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void jc_band(int band)
{
	const int ya = VIS_H * band / JC_BANDS, yb = VIS_H * (band + 1) / JC_BANDS;
	const uint16_t *b1 = s_spr[0].bmp[s_snap->buf[0]], *b2 = s_spr[1].bmp[s_snap->buf[1]];
	for (int y = ya; y < yb; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		uint8_t pr[VIS_W], best[VIS_W];
		memset(pr, 0, sizeof(pr));
		memset(best, 0, sizeof(best));
		for (int x = 0; x < VIS_W; x++)
			d[x] = 0x7f00;
		draw_layer_line(0, y, best, d, pr);
		draw_layer_line(1, y, best, d, pr);
		const uint16_t *src1 = b1 + y * VIS_W, *src2 = b2 + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {   // (MAME jchan_state::screen_update's mix)
			const uint16_t p1 = src1[x], p2 = src2[x];
			if (!((p1 | p2) & 0xff))
				continue;
			const int pri1 = p1 >> 14, pri2 = p2 >> 14;
			const int bgpri = pr[x] >> 1;
			if (pri1 >= bgpri) {
				if (pri2 >= bgpri) {
					if (pri2 >= pri1) {
						if (p2 & 0xff) d[x] = (uint16_t)((p2 & 0x3fff) | 0x4000);
						else if (p1 & 0xff) d[x] = (uint16_t)((p1 & 0x3fff) | 0x4000);
					} else {
						if (p1 & 0xff) d[x] = (uint16_t)((p1 & 0x3fff) | 0x4000);
						else if (p2 & 0xff) d[x] = (uint16_t)((p2 & 0x3fff) | 0x4000);
					}
				} else if (p1 & 0xff)
					d[x] = (uint16_t)((p1 & 0x3fff) | 0x4000);
			} else if (pri2 >= bgpri && (p2 & 0xff))
				d[x] = (uint16_t)((p2 & 0x3fff) | 0x4000);
		}
	}
}

// The RLE sprites of a frame are drawn with the frame (on the render thread when there is one): its two chips are the
// first two tasks, the bands (which read their bitmaps) the next ones, taken by the render thread and the threads
// helping it. The sprite lists, registers and buffers are the frame's snapshot; a chip's draw is taken once
// (pending), and one the render thread has not drawn when the emulation needs the bitmaps (the next screen update, a
// save) is drawn there: every frame's sprites drawn once, in order, as at the screen update before
#define JC_TASKS (2 + JC_BANDS)
static int s_spr_left;
static void spr_draw(int c)
{
	if (!__atomic_exchange_n(&s_snap->pending[c], 0, __ATOMIC_ACQ_REL))
		return;
	rlespr_t t = s_spr[c];   // (rlespr_draw flips its buffer: into the snapshot's)
	t.buffer = s_snap->buf[c] ^ 1;
	rlespr_draw(&t, s_snap->spr32[c], 0x4000 / 4, s_snap->regs32[c]);
}

static void jc_task(int k)
{
	if (k < 2) {
		spr_draw(1 - k);   // (the backgrounds' chip first)
		__atomic_sub_fetch(&s_spr_left, 1, __ATOMIC_ACQ_REL);
	} else {
		while (__atomic_load_n(&s_spr_left, __ATOMIC_ACQUIRE) > 0)
			;
		jc_band(k - 2);
	}
	__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
}

static void jc_render(void)
{
	if (s_snap->pal_dirty) {
		memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
		s_snap->pal_dirty = 0;
	}
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_spr_left, 2, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, JC_TASKS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int k = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (k >= JC_TASKS)
			break;
		jc_task(k);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

static int jc_render_help(int helper)
{
	const int one = helper & 0x100;
	helper &= 0xff;
	if (helper < 1 || helper > 2 || !__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		for (;;) {
			const int k = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
			if (k >= JC_TASKS)
				break;
			jc_task(k);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

// the sprites the render thread has not drawn (it is idle: stopped, or no frame drawn since), on this thread
static void spr_catch_up(void)
{
	rbx_video_wait_idle();
	spr_draw(0);
	spr_draw(1);
}

// the screen update at the VBLANK's start: the sprites (drawn with the frame) from last frame's copies, the frame
// captured
static void screen_update(void)
{
	spr_catch_up();
	for (int c = 0; c < 2; c++) {
		s_spr[c].buffer ^= 1;
		s_snap->buf[c] = s_spr[c].buffer;
		memcpy(s_snap->spr32[c], b.spr32[c], sizeof(s_snap->spr32[c]));
		memcpy(s_snap->regs32[c], b.regs32[c], sizeof(s_snap->regs32[c]));
		__atomic_store_n(&s_snap->pending[c], 1, __ATOMIC_RELEASE);
	}
	memcpy(s_snap->view2, b.view2, sizeof(b.view2));
	memcpy(s_snap->v2regs, b.v2regs, sizeof(b.v2regs));
	if (s_pens_dirty) {
		memcpy(s_snap->pens, s_pens, sizeof(s_snap->pens));
		s_snap->pal_dirty = 1;
		s_pens_dirty = 0;
	}
	rbx_video_frame_done();
}

// ---- the idle loop skipped (the same cycles, registers and memory) ----
// Both CPUs wait for their interrupts in user mode in the same loop:
//   head: lea   $ram_a,a0          41f9 aaaa aaaa
//         move  sr,(a0)            40d0
//         move.w (a0),d0           3010
//         bmi   out                6b18
//         btst  #13,d0             0800 000d
//         bne   out                66xx
//         addq.w #1,$ram_c         5279 cccc cccc   (jchan, jchana; not in jchan2's main CPU)
//         nop x 4                  4e71 ...
//         jmp   head.w             4ef8 hhhh
// Nothing in it can raise an interrupt (they come only between slices) and it only touches the two RAM words. Once a
// turn has stored the SR the last addq left (d0.w = (a0) = SR, the CCR = the counter's addq flags, a0 = $ram_a), a turn
// only adds 1 to the counter for as long as the addq flags stay the same (without the counter: nothing at all): those
// turns are skipped at once, the rest of the slice (from the head, 1 to a turn's cycles) run by Musashi. A slice
// starting inside the loop runs to the head first (one m68k_execute ending there: a run split at an instruction
// boundary is the same run). RBX_JC_NOSKIP=1: off, RBX_JC_VERIFY=1: the turns run by Musashi and checked.
#define IDLE_WORDS 18
typedef struct {
	uint32_t head, a, ctr;   // head 0: no loop found; ctr 0: no counter
	uint32_t len;            // the loop's bytes
	int turn;                // a turn's cycles (0: not measured yet)
	int fails;
	uint8_t to_head[IDLE_WORDS];   // cycles from head + 2i to the head (0: not an instruction's start)
} jc_idle_t;
static jc_idle_t s_idle[2];
static int s_noskip, s_verify, s_nodefer;
static uint64_t s_skipped;   // (statistics: the cycles skipped)
static int s_stuck[2];          // the CPU left in its idle loop by its last run (jc_frame: its lines deferred)
static int s_owed[2];           // its lines not run yet (in b.debt)
static uint32_t s_irq_held[2];  // interrupts for it held back while it owes lines

static void idle_find(int c, const uint8_t *rom, uint32_t size)
{
	static const uint16_t pat[IDLE_WORDS] = { 0x41f9, 0, 0, 0x40d0, 0x3010, 0x6b00, 0x0800, 0x000d, 0x6600, 0x5279, 0, 0,
	                                          0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4ef8, 0 };
	static const uint16_t msk[IDLE_WORDS] = { 0xffff, 0, 0, 0xffff, 0xffff, 0xff00, 0xffff, 0xffff, 0xff00, 0xffff, 0, 0,
	                                          0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0 };
	const uint16_t *w = (const uint16_t *)rom;   // (byte swapped: native words)
	memset(&s_idle[c], 0, sizeof(s_idle[c]));
	for (uint32_t i = 0; i + IDLE_WORDS <= size / 2 && i < 0x8000 / 2; i++) {
		for (int ctr = 1; ctr >= 0; ctr--) {   // (with the counter: all 18 words; without: the addq's 3 left out)
			const int n = ctr ? IDLE_WORDS : IDLE_WORDS - 3;
			int k = 0;
			while (k < n && (w[i + k] & msk[k < 9 ? k : k + 3 * !ctr]) == pat[k < 9 ? k : k + 3 * !ctr])
				k++;
			const uint32_t a = ((uint32_t)w[i + 1] << 16 | w[i + 2]) & 0xffffff;
			const uint32_t ca = ctr ? ((uint32_t)w[i + 10] << 16 | w[i + 11]) & 0xffffff : 0;
			const uint32_t ram = c ? 0x100000 : 0x200000;   // (both words in the CPU's own RAM)
			if (k < n || w[i + n - 1] != i * 2 || (a & 1) || a - ram >= 0x10000 ||
			    (ctr && ((ca & 1) || ca - ram >= 0x10000 || ca == a)))
				continue;
			s_idle[c].head = i * 2;
			s_idle[c].len = (uint32_t)n * 2;
			s_idle[c].a = a;
			s_idle[c].ctr = ca;
			return;
		}
	}
}

static inline uint32_t addq_ccr(uint32_t v)   // the CCR addq.w #1 leaves for the result v (X N Z V C)
{
	return (v == 0 ? 0x15 : 0) | (v & 0x8000 ? 8 : 0) | (v == 0x8000 ? 2 : 0);
}

// at the head, a turn changes nothing but the counter (+1)
static int idle_settled(const jc_idle_t *t, uint32_t *sr)
{
	*sr = m68k_get_reg(NULL, M68K_REG_SR);
	if ((*sr & 0xa000) || m68k_get_reg(NULL, M68K_REG_A0) != t->a ||
	    (m68k_get_reg(NULL, M68K_REG_D0) & 0xffff) != *sr || m68k_read_memory_16(t->a) != *sr)
		return 0;
	return !t->ctr || (*sr & 0x1f) == addq_ccr(m68k_read_memory_16(t->ctr));
}

static int exec_run(int cycles, int done)
{
	rbx_m68k_next_base = done;   // (m68k_cycles_run counts the slice from its start, as one m68k_execute would)
	return m68k_execute(cycles);
}

// m68k_execute(budget) for CPU c (selected)
static int jc_execute(int c, int budget)
{
	jc_idle_t *t = &s_idle[c];
	s_stuck[c] = 0;
	if (s_noskip || !t->head || t->fails > 8)
		return m68k_execute(budget);
	int done = 0;
	uint32_t pc = m68k_get_reg(NULL, M68K_REG_PC);
	if (t->turn && pc > t->head && pc < t->head + t->len && t->to_head[(pc - t->head) >> 1]) {
		const int n = t->to_head[(pc - t->head) >> 1];
		done += exec_run(n < budget ? n : budget, 0);
		pc = m68k_get_reg(NULL, M68K_REG_PC);
	}
	uint32_t sr;
	if (done >= budget || pc != t->head || !idle_settled(t, &sr))
		return done < budget ? done + exec_run(budget - done, done) : done;
	if (!t->turn) {   // (one turn an instruction at a time: its cycles and where each instruction starts)
		const uint32_t v0 = t->ctr ? m68k_read_memory_16(t->ctr) : 0;
		uint32_t r0[16];
		for (int i = 0; i < 16; i++)
			r0[i] = m68k_get_reg(NULL, (m68k_register_t)(M68K_REG_D0 + i));
		uint8_t at[IDLE_WORDS];
		memset(at, 0, sizeof(at));
		int cyc = 0, steps = 0;
		do {
			const uint32_t p = m68k_get_reg(NULL, M68K_REG_PC);
			if (p < t->head || p >= t->head + t->len || cyc > 255)
				break;
			at[(p - t->head) >> 1] = (uint8_t)(cyc + 1);
			const int n = exec_run(1, done);
			done += n;
			cyc += n;
		} while (++steps < 16 && done < budget && m68k_get_reg(NULL, M68K_REG_PC) != t->head);
		int ok = m68k_get_reg(NULL, M68K_REG_PC) == t->head && cyc < 256 && idle_settled(t, &sr) &&
		         (!t->ctr || m68k_read_memory_16(t->ctr) == ((v0 + 1) & 0xffff));
		for (int i = 0; i < 16 && ok; i++)
			ok = r0[i] == m68k_get_reg(NULL, (m68k_register_t)(M68K_REG_D0 + i));
		if (ok) {
			t->turn = cyc;
			for (int i = 0; i < IDLE_WORDS; i++)
				t->to_head[i] = at[i] ? (uint8_t)(cyc - (at[i] - 1)) : 0;
			t->to_head[0] = 0;
		} else if (m68k_get_reg(NULL, M68K_REG_PC) == t->head || done < budget)
			t->fails++;
		if (!ok || done >= budget || !idle_settled(t, &sr))
			return done < budget ? done + exec_run(budget - done, done) : done;
	}
	// at the head, settled: whole turns skipped; where the counter's flags change, a turn or a few by Musashi
	int unsettled = 0;
	while (done < budget && unsettled <= 3) {
		if (!idle_settled(t, &sr)) {
			unsettled++;
		} else {
			unsettled = 0;
			s_stuck[c] = 1;
			const uint32_t v = t->ctr ? m68k_read_memory_16(t->ctr) : 0;
			int64_t k = (budget - done - 1) / t->turn;   // (leaving the last part of a turn, 1 to turn cycles, to Musashi)
			if (t->ctr) {   // (the addq's flags the same all the way)
				const int64_t room = v == 0 || v == 0x8000 ? 0 : (v & 0x8000 ? 0xffff : 0x7fff) - (int64_t)v;
				if (k > room)
					k = room;
			}
			if (k > 0 && s_verify) {
				uint32_t r0[18], r1[18];
				for (int i = 0; i < 18; i++)
					r0[i] = m68k_get_reg(NULL, (m68k_register_t)(M68K_REG_D0 + i));
				const int want = (int)k * t->turn;
				const int got = exec_run(want, done);
				for (int i = 0; i < 18; i++)
					r1[i] = m68k_get_reg(NULL, (m68k_register_t)(M68K_REG_D0 + i));
				const uint32_t v1 = t->ctr ? m68k_read_memory_16(t->ctr) : 0;
				if (got != want || memcmp(r0, r1, sizeof(r0)) || (t->ctr && v1 != ((v + k) & 0xffff)))
					rbx_log("jchan verify cpu %d: k %d want %d got %d pc %06x/%06x sr %04x/%04x ctr %04x->%04x\n", c,
					        (int)k, want, got, r0[16], r1[16], r0[17], r1[17], v, v1);
				done += got;
				k = 0;
			}
			if (k > 0) {
				if (t->ctr)
					m68k_write_memory_16(t->ctr, (uint32_t)(v + k) & 0xffff);
				done += (int)k * t->turn;
				s_skipped += (uint64_t)k * (uint64_t)t->turn;
			}
		}
		if (budget - done <= t->turn)
			break;
		done += exec_run(t->turn, done);   // (a whole turn: it ends at the head)
		if (m68k_get_reg(NULL, M68K_REG_PC) != t->head)
			break;
	}
	if (done < budget)
		done += exec_run(budget - done, done);
	const uint32_t end = m68k_get_reg(NULL, M68K_REG_PC);
	if (end < t->head || end >= t->head + t->len)
		s_stuck[c] = 0;
	return done;
}

// Deferred runs: a CPU left in its idle loop (s_stuck: it got to the settled head and is still in the loop: only an
// interrupt takes it out) is not run line by line: its lines' cycles are owed (debt) and run in one go when an
// interrupt comes for it (held back until the owed lines have run, then raised as at the switch to it), at the frame's
// end, or never in between: nothing it does is seen by the other CPU, the chips or the screen (its two RAM words
// only). One run of the summed cycles ends where the line by line runs end (runs split at instruction boundaries).
static void jc_irq(int cpu, int level)
{
	if (s_owed[cpu])
		s_irq_held[cpu] |= 1u << level;
	else
		m68k_multi_hold_irq(cpu, level);
}

static void run_debt(int c)
{
	s_owed[c] = 0;
	if (b.debt[c] <= 0)
		return;
	rbx_prof_set(c ? JC_PA_SUB : JC_PA_MAIN);
	const int ran = jc_execute(c, (int)b.debt[c]);
	b.debt[c] -= ran;
	if (c == 1)
		b.sub_cycles += (uint64_t)ran;
}

// CPU c (selected) with interrupts held back: its owed lines run, then they are raised together (as the switch does)
static void run_held(int c)
{
	run_debt(c);
	*m68k_multi_pending(c) |= s_irq_held[c];
	s_irq_held[c] = 0;
	m68k_bus_update_irq();
}

// ---- frame ----
static void scanline(int line)
{
	if (line == 240) {
		rbx_prof_set(JC_PA_SNAP);
		screen_update();
		for (int c = 0; c < 2; c++)   // sprites are 1 frame delayed
			for (int i = 0; i < 0x4000 / 4; i++)
				b.spr32[c][i] = (uint32_t)b.spr[c][i * 2 + 1] << 16 | b.spr[c][i * 2];
		jc_irq(0, 1);
	}
	if (line == 11)
		jc_irq(0, 2);
	if (b.irq_sub_enable) {
		if (line == 240) jc_irq(1, 1);
		if (line == 249) jc_irq(1, 2);
		if (line == 11) jc_irq(1, 3);
	}
}

static void jc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		scanline(line);
		// (line_acc stays in 0..LINE_DEN-1: the whole cycles LINE_NUM / LINE_DEN, and one more when the rest carries)
		b.line_acc += LINE_NUM % LINE_DEN;
		int cyc = (int)(LINE_NUM / LINE_DEN);
		if (b.line_acc >= LINE_DEN) {
			b.line_acc -= LINE_DEN;
			cyc++;
		}
		for (int c = 0; c < 2; c++) {
			if (!s_irq_held[c] && (s_owed[c] || (!s_nodefer && s_stuck[c] && !*m68k_multi_pending(c)))) {
				s_owed[c] = 1;   // (still idle: the line owed)
				b.debt[c] += cyc;
				continue;
			}
			if (s_irq_held[c]) {
				m68k_multi_switch(c);
				run_held(c);
			}
			s_owed[c] = 0;
			b.debt[c] += cyc;
			if (b.debt[c] > 0) {   // (as before: switched to only when it runs)
				m68k_multi_switch(c);
				run_debt(c);
			}
		}
		m68k_multi_switch(0);
		if (s_irq_held[0])   // (the sub CPU's command for an idle main CPU: raised at this switch, as it would be)
			run_held(0);
	}
	for (int c = 1; c >= 0; c--)   // (the owed lines run by the frame's end: the sub CPU's clock for the sound, the state)
		if (s_owed[c]) {
			m68k_multi_switch(c);
			if (s_irq_held[c])
				run_held(c);
			else
				run_debt(c);
		}
	m68k_multi_switch(0);
	rbx_prof_set(JC_PA_SOUND);
	ymz_sync();
	for (int i = 0; i < s_n; i++)
		rbx_audio_put_stereo(s_l[i], s_r[i]);
	s_n = 0;
}

// ---- init / reset ----
static void jc_reset(void)
{
	rbx_video_wait_idle();
	memset(s_bp, 0, offsetof(struct jchan_state, state_end));
	for (int i = 0; i < 0x8000; i++)
		pen_set(i);
	for (int c = 0; c < 2; c++) {
		memset(s_spr[c].bmp[0], 0, sizeof(uint16_t) * VIS_W * VIS_H);
		memset(s_spr[c].bmp[1], 0, sizeof(uint16_t) * VIS_W * VIS_H);
		s_spr[c].buffer = 0;
		s_snap->pending[c] = 0;
		s_stuck[c] = s_owed[c] = 0;
		s_irq_held[c] = 0;
	}
	ymz280b_reset(&s_ymz);
	s_n = 0;
	m68k_multi_reset();
}

static void jc_exit(void)
{
	rbx_video_wait_idle();
	if (s_bp)
		eepser_nv_save(&s_eeprom);
	if (s_bp && getenv("RBX_JC_STATS"))
		rbx_log("jchan: idle loops at %06x / %06x (turns %d / %d cycles), %llu cycles skipped\n", s_idle[0].head,
		        s_idle[1].head, s_idle[0].turn, s_idle[1].turn, (unsigned long long)s_skipped);
	m68k_set_mame_timing(0);
	m68k_multi_exit();
	for (int c = 0; c < 2; c++) {
		free(s_spr[c].decode);
		free(s_spr[c].bmp[0]);
		free(s_spr[c].bmp[1]);
	}
	memset(s_spr, 0, sizeof(s_spr));
	free(s_l);
	free(s_r);
	free(s_pens);
	free(s_snap);
	free(s_bp);
	s_l = s_r = NULL;
	s_pens = NULL;
	s_snap = NULL;
	s_bp = NULL;
}

static int jc_init(const rbx_game *g)
{
	uint32_t s1, s2, msz;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sub", &s_srom_size);
	uint8_t *g1 = rbx_region("spritegen1", &s1), *g2 = rbx_region("spritegen2", &s2);
	s_tiles = rbx_region("view2", &s_tiles_size);
	s_ymzrom = rbx_region("ymz", &s_ymz_size);
	s_mcudata = rbx_region("mcudata", &msz);
	if (!s_rom || s_rom_size < 0x200000 || !s_srom || s_srom_size < 0x100000 || !g1 || !g2 || (s1 & (s1 - 1)) ||
	    (s2 & (s2 - 1)) || !s_tiles || !s_ymzrom || !s_mcudata || msz < 0x20000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = (struct jchan_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	s_pens = (uint32_t *)calloc(0x8000, sizeof(uint32_t));
	for (int c = 0; c < 2; c++) {
		s_spr[c].rom = c ? g2 : g1;
		s_spr[c].size = c ? s2 : s1;
		s_spr[c].mask = s_spr[c].size - 1;
		s_spr[c].decode = (uint8_t *)calloc(RLE_DECODE_SIZE, 1);
		s_spr[c].bmp[0] = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
		s_spr[c].bmp[1] = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
		s_spr[c].kludge_x = s_spr[c].kludge_y = 0;   // set_sprite_kludge(0, 0)
	}
	ymz280b_init(&s_ymz, CPU_HZ, s_ymzrom, s_ymz_size, NULL, NULL);
	s_cap = (int)(ymz280b_rate(&s_ymz) / 40) + 64;
	s_l = (int32_t *)calloc((size_t)s_cap, sizeof(int32_t));
	s_r = (int32_t *)calloc((size_t)s_cap, sizeof(int32_t));
	if (!s_bp || !s_snap || !s_pens || !s_spr[0].decode || !s_spr[0].bmp[0] || !s_spr[0].bmp[1] || !s_spr[1].decode ||
	    !s_spr[1].bmp[0] || !s_spr[1].bmp[1] || !s_l || !s_r || m68k_multi_init(2) ||
	    rbx_audio_setup_stereo(ymz280b_rate(&s_ymz)) || rbx_video_setup(VIS_W, VIS_H, 0x8000)) {
		rbx_fail("%s: out of memory", g->set);
		jc_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_bus_swap16(s_srom, s_srom_size);
	idle_find(0, s_rom, s_rom_size);
	idle_find(1, s_srom, s_srom_size);
	s_noskip = getenv("RBX_JC_NOSKIP") != NULL;
	s_verify = getenv("RBX_JC_VERIFY") != NULL;
	s_nodefer = getenv("RBX_JC_NODEFER") != NULL;
	s_skipped = 0;
	rbx_prof_name(RBX_PA_DRV, s_pa_names, JC_PA_END - RBX_PA_DRV);
	s_tile_count = s_tiles_size / 128;
	toybox_decrypt();
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_extra = rbx_port_find("EXTRA");
	s_port_dsw1 = rbx_port_find("DSW1");
	eepser_init(&s_eeprom, EEPSER_93CXX, 64, 16, CPU_HZ);
	eepser_nv_load(&s_eeprom, g->set);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	map_cpus();
	jc_reset();
	return 0;
}

// ---- save state ----
static int jc_state(void *ctx, int load)
{
	if (load) {   // (the loaded bitmaps hold every frame's sprites up to the save)
		rbx_video_wait_idle();
		s_snap->pending[0] = s_snap->pending[1] = 0;
		s_stuck[0] = s_stuck[1] = 0;   // (owed lines and held interrupts: none between frames)
	} else
		spr_catch_up();   // (the bitmaps as the emulation has them: the last frame's sprites drawn)
	int32_t bufs[2] = { s_spr[0].buffer, s_spr[1].buffer };
	int rc = 0;
	rc |= m68k_multi_state(ctx, load);
	rc |= rbx_state_io(ctx, "jchan", s_bp, (uint32_t)offsetof(struct jchan_state, state_end));
	rc |= rbx_state_io(ctx, "ymz", &s_ymz, YMZ280B_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sprbuf", bufs, sizeof(bufs));
	for (int c = 0; c < 2; c++) {
		rc |= rbx_state_io(ctx, c ? "spr2a" : "spr1a", s_spr[c].bmp[0], sizeof(uint16_t) * VIS_W * VIS_H);
		rc |= rbx_state_io(ctx, c ? "spr2b" : "spr1b", s_spr[c].bmp[1], sizeof(uint16_t) * VIS_W * VIS_H);
	}
	rc |= eepser_state(&s_eeprom, ctx, load, "eeprom");
	if (!rc && load) {
		s_spr[0].buffer = bufs[0];
		s_spr[1].buffer = bufs[1];
		for (int i = 0; i < 0x8000; i++)
			pen_set(i);
	}
	return rc ? -1 : 0;
}

static int jc_save(void *ctx) { return jc_state(ctx, 0); }
static int jc_load(void *ctx) { return jc_state(ctx, 1); }
static int jc_supported(const char *machine) { return !strncmp(machine, "jchan", 5); }

const rbx_driver rbx_drv_jchan = { "Kaneko Jackie Chan", jc_init, jc_exit, jc_reset, jc_frame, jc_save, jc_load,
                                   jc_supported, jc_render, jc_render_help };
