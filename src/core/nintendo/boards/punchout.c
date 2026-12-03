/*  Nintendo Punch-Out!! / Super Punch-Out!! / Arm Wrestling. Ported from MAME src/mame/nintendo/punchout.cpp
    (BSD-3-Clause, copyright-holders: Nicola Salmoria), with the RP5C01 (src/devices/machine/rp5c01.cpp, BSD-3-Clause,
    Curt Coder) and the RP5H01 (src/devices/machine/rp5h01.cpp, BSD-3-Clause, Ernesto Corvi) of Super Punch-Out!!'s
    security board.
    A Z80 at 4 MHz, an RP2A03 at 1.79 MHz for the music (its APU: sound/nes_apu.c, a 6502 without decimal mode), a
    VLM5030 for the speech; two monitors (MAME's layout puts the top one over the bottom one: one 256 x 448 picture).
    The top monitor: a 32 x 32 tilemap and the big sprite #1; the bottom one: a 64 x 32 row-scrolled tilemap (Arm
    Wrestling: 32 x 32, and a foreground tilemap over the sprites), the big sprite #1 and #2. The big sprites are
    tilemaps drawn zoomed (tilemap_t::draw_roz without wraparound).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/vlm5030.h"
#include "../sound/nes_apu.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_CLOCK 4000000       // XTAL(8'000'000) / 2
#define SND_CLOCK 1789773        // NTSC_APU_CLOCK (21.477272 MHz / 12)
#define VLM_CLOCK 3579545        // RP2A03_NTSC_XTAL / 6
#define FRAME_MHZ 60000
#define LINES 256
#define VIS_TOP 16               // (visible: lines 16 .. 239 of each monitor)
#define VIS_H 224
#define SCR_W 256
#define APU_DIV 8                // (APU samples averaged: 55.9 kHz)

enum { K_PUNCH, K_SPUNCH, K_ARM };

// ---- configuration ----
static int s_kind;
static uint8_t *s_main, *s_snd, *s_vlmrom, *s_prom;
static uint32_t s_main_size, s_snd_size, s_vlm_size, s_prom_size;
static uint8_t *s_gfx[4];        // the tiles, a byte a pixel (8 x 8 = 64 bytes a tile)
static uint32_t s_ntiles[4];
static int s_port_in0, s_port_in1, s_port_dsw2, s_port_dsw1;
static z80 s_z80;
static m6502_t s_cpu;
static nesapu_t s_apu;
static vlm5030_t s_vlm;
static int32_t *s_mix;
static int s_mix_cap;
static int16_t *s_vbuf;          // the VLM5030's samples of this frame
static int s_vbuf_cap;
static uint16_t *s_pix1, *s_pix2;   // the big sprites' tilemaps drawn (0xffff = transparent)

// ---- state ----
static struct {
	uint8_t mem[0x4000];         // c000-ffff: NVRAM, RAM, video RAM (the big sprites' registers at dff0-dffd)
	uint8_t snd_ram[0x800];
	uint8_t latch[2];            // the sound latches (the 2A03's $4016 / $4017)
	uint8_t mainlatch;           // the LS259 (2B)
	uint8_t nmi_line;            // the Z80's NMI input
	uint8_t snd_reset;           // the 2A03 held in reset
	int32_t z80_int;
	// Super Punch-Out!!: the RP5C01 (clock 0: no timers) and the RP5H01
	uint8_t rtc_reg[2][13], rtc_ram[13], rtc_mode, rtc_reset, rtc_alarm;
	uint8_t otp_counter, otp_mode, otp_enabled, otp_old_reset, otp_old_clock;
	uint64_t cpu_frac, snd_frac, vlm_frac;
	int64_t frame_z80;           // the Z80's clock at the frame's start
	int32_t frame_cyc;           // Z80 clocks in this frame
	int32_t vlm_n, vlm_done;     // VLM5030 samples in this frame, rendered so far
	int32_t vlm_hold;
	uint32_t frame;
	uint8_t state_end;
} *t;

// ---- the frame drawn at vblank ----
static struct {
	uint8_t mem[0x4000];   // (the video RAM and the registers at vblank: drawn by po_render on the render thread)
	uint16_t fb[SCR_W * VIS_H * 2];
	uint32_t pal[0x200];
} *s_snap;
static const uint8_t *s_dm;   // (the RAM the drawing reads: the snapshot's)

// ---- the VLM5030 brought up to the Z80's time (MAME's stream update before rst / st / bsy) ----
static void vlm_catchup(void)
{
	int64_t d = (int64_t)s_z80.cyc - t->frame_z80;
	if (d < 0)
		d = 0;
	if (d > t->frame_cyc)
		d = t->frame_cyc;
	int due = t->frame_cyc ? (int)((int64_t)t->vlm_n * d / t->frame_cyc) : 0;
	if (due > s_vbuf_cap)
		due = s_vbuf_cap;
	if (due > t->vlm_done) {
		vlm5030_render(&s_vlm, s_vbuf + t->vlm_done, due - t->vlm_done);
		t->vlm_done = due;
	}
}

// ---- the RP5C01 / RP5H01 (Super Punch-Out!!) ----
static const uint8_t rtc_write_mask[2][16] = {
	{ 0xf, 0x7, 0xf, 0x7, 0xf, 0x3, 0x7, 0xf, 0x3, 0xf, 0x1, 0xf, 0xf, 0xf, 0xf, 0xf },
	{ 0x0, 0x0, 0xf, 0x7, 0xf, 0x3, 0x7, 0xf, 0x3, 0x0, 0x1, 0x3, 0x0, 0xf, 0xf, 0xf }
};
static uint8_t rtc_read(int offset)
{
	uint8_t data = 0;
	offset &= 0x0f;
	switch (offset) {
	case 13: data = t->rtc_mode; break;
	case 14: case 15: break;
	default:
		switch (t->rtc_mode & 3) {
		case 0: case 1: data = t->rtc_reg[t->rtc_mode & 3][offset]; break;
		case 2: data = t->rtc_ram[offset]; break;
		case 3: data = (uint8_t)(t->rtc_ram[offset] >> 4); break;
		}
		break;
	}
	return data & 0x0f;
}
static void rtc_write(int offset, uint8_t data)
{
	data &= 0x0f;
	offset &= 0x0f;
	switch (offset) {
	case 13: t->rtc_mode = data; break;
	case 14: break;
	case 15:
		t->rtc_reset = data;
		if (data & 1)   // RESET_ALARM
			for (int i = 2; i < 9; i++)
				t->rtc_reg[1][i] = 0;
		break;
	default:
		switch (t->rtc_mode & 3) {
		case 0: case 1: t->rtc_reg[t->rtc_mode & 3][offset] = data & rtc_write_mask[t->rtc_mode & 3][offset]; break;
		case 2: t->rtc_ram[offset] = (uint8_t)((t->rtc_ram[offset] & 0xf0) | data); break;
		case 3: t->rtc_ram[offset] = (uint8_t)((data << 4) | (t->rtc_ram[offset] & 0x0f)); break;
		}
		break;
	}
}
static const uint8_t otp_data[0x10] = {   // (rp5h01: unprogrammed)
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0xff, 0xff, 0x00, 0x00
};
static void otp_clock_w(int state)
{
	if (!t->otp_enabled)
		return;
	if (t->otp_old_clock && !state)
		t->otp_counter++;
	t->otp_old_clock = (uint8_t)state;
	t->otp_mode = state ? 0x7f : 0x3f;   // (test_w)
}
static void otp_reset_w(int state)
{
	if (t->otp_enabled) {
		if (!t->otp_old_reset && state)
			t->otp_counter = 0;
		t->otp_old_reset = (uint8_t)state;
	}
	if (state)
		otp_clock_w(0);
}

// ---- the Z80 ----
static uint8_t main_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0xc000)
		return s_main[a];
	if (a < 0xc400 || a >= 0xd000)
		return t->mem[a - 0xc000];
	return 0;
}
static void main_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0xd000 || (a >= 0xc000 && a < 0xc400))
		t->mem[a - 0xc000] = v;
}

static void latch_bit(int bit, int d)   // ls259_device::write_d0 (the outputs when they change)
{
	const int old = (t->mainlatch >> bit) & 1;
	if (old == d)
		return;
	t->mainlatch = (uint8_t)((t->mainlatch & ~(1 << bit)) | (d << bit));
	switch (bit) {
	case 0:   // nmi_mask_w
		if (!d)
			t->nmi_line = 0;
		break;
	case 3:   // the 2A03's RESET: held while 1, reset as it is released
		if (d)
			t->snd_reset = 1;
		else if (t->snd_reset) {
			t->snd_reset = 0;
			m6502_reset(&s_cpu);
			nesapu_reset(&s_apu, s_cpu.cycles);
		}
		break;
	case 4: vlm_catchup(); vlm5030_rst(&s_vlm, d); break;
	case 5: vlm_catchup(); vlm5030_st(&s_vlm, d); break;
	case 6: vlm_catchup(); vlm5030_vcu(&s_vlm, d); break;
	}
}

static uint8_t main_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x00: return (uint8_t)rbx_port_read(s_port_in0);
	case 0x01: return (uint8_t)rbx_port_read(s_port_in1);
	case 0x02: return (uint8_t)rbx_port_read(s_port_dsw2);
	case 0x03: {   // (bit 4: the VLM5030's BSY, IPT_CUSTOM read as it is)
		vlm_catchup();
		return (uint8_t)((rbx_port_read(s_port_dsw1) & ~0x10u) | (vlm5030_bsy(&s_vlm) ? 0x10 : 0));
	}
	}
	if (s_kind == K_SPUNCH && (port & 0x0f) == 0x07) {   // exp_r
		uint8_t ret = (uint8_t)(rtc_read((port >> 4) & 0xf) & 0xf);
		ret |= 0x10;
		ret |= t->rtc_alarm ? 0x00 : 0x20;
		const int en = t->otp_enabled;
		ret |= (en ? (t->otp_counter >> 5) & 1 : 1) ? 0x00 : 0x40;
		const int data = en ? (otp_data[(t->otp_counter & t->otp_mode) >> 3] >> (7 - (t->otp_counter & 7))) & 1 : 1;
		ret |= data ? 0x00 : 0x80;
		return ret;
	}
	return 0;
}
static void main_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port >= 0x08 && port <= 0x0f) {
		latch_bit(port & 7, v & 1);
		return;
	}
	switch (port) {
	case 0x02: t->latch[0] = v; return;
	case 0x03: t->latch[1] = v; return;
	case 0x04: vlm5030_data_w(&s_vlm, v); return;
	}
	if (s_kind == K_SPUNCH)
		switch (port & 0x0f) {
		case 0x05: otp_reset_w(v & 1); break;
		case 0x06: otp_clock_w(v & 1); break;
		case 0x07: rtc_write((port >> 4) & 0xf, v & 0xf); break;
		}
}

// ---- the 2A03 ----
static uint8_t snd_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x0800)
		return t->snd_ram[a];
	if (a == 0x4015)
		return nesapu_status_r(&s_apu, s_cpu.cycles);
	if (a == 0x4016)
		return t->latch[0];
	if (a == 0x4017)
		return t->latch[1];
	if (a >= 0xe000)
		return s_snd[a];
	return 0;
}
static void snd_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x0800)
		t->snd_ram[a] = v;
	else if (a >= 0x4000 && (a <= 0x4013 || a == 0x4015 || a == 0x4017))
		nesapu_write(&s_apu, s_cpu.cycles, a & 0x1f, v);
}
static uint8_t apu_mem_read(void *ctx, uint16_t a)
{
	const uint8_t *pg = s_cpu.rpage[a >> 8];
	return pg ? pg[a & 0xff] : snd_read(ctx, a);
}
static void apu_irq_cb(void *ctx, int state)
{
	(void)ctx;
	m6502_set_irq(&s_cpu, state);
}

// ---- video ----
static inline const uint8_t *tile(int g, uint32_t code)
{
	const uint32_t n = s_ntiles[g];   // (a power of 2 on every set: a mask, else MAME's modulo)
	return s_gfx[g] + (size_t)((n & (n - 1)) ? code % n : code & (n - 1)) * 64;
}

// a tilemap of 8 x 8 tiles, opaque, into a 256-pixel line: src_x = (x + scroll) wrapped to the tilemap's width
static void draw_bg(uint16_t *fb, int top)
{
	const uint8_t *m = s_dm;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_TOP;
		uint16_t *d = fb + y * SCR_W;
		const int row = sy >> 3, fy = sy & 7;
		if (top) {
			for (int col = 0; col < 32; col++) {
				int code, color, flipx;
				if (s_kind == K_ARM) {   // (armwrest top_get_info: f800-ffff)
					const int idx = (row * 32 + col) * 2;
					const int attr = m[0x3800 + idx + 1];
					code = m[0x3800 + idx] + ((attr & 0x03) << 8) + ((attr & 0x80) << 3);
					color = (attr & 0x7c) >> 2;
					flipx = 0;
				} else {   // (d800-dfef)
					const int idx = (row * 32 + col) * 2;
					const int attr = m[0x1800 + idx + 1];
					code = m[0x1800 + idx] + ((attr & 0x03) << 8);
					color = (attr & 0x7c) >> 2;
					flipx = attr & 0x80;
				}
				const uint8_t *p = tile(0, (uint32_t)code) + fy * 8;
				uint16_t *o = d + col * 8;
				const uint16_t base = (uint16_t)(color * 4);
				for (int x = 0; x < 8; x++)
					o[x] = (uint16_t)(base + p[flipx ? 7 - x : x]);
			}
		} else if (s_kind == K_ARM) {   // (armwrest bot_get_info: f000-f7ff, gfx1, colour + 0x40)
			for (int col = 0; col < 32; col++) {
				const int idx = (row * 32 + col) * 2;
				const int attr = m[0x3000 + idx + 1];
				const int code = m[0x3000 + idx] + ((attr & 0x03) << 8);
				const int color = ((attr & 0x7c) >> 2) + 0x40;
				const int flipx = attr & 0x80;
				const uint8_t *p = tile(0, (uint32_t)code) + fy * 8;
				uint16_t *o = d + col * 8;
				const uint16_t base = (uint16_t)(color * 4);
				for (int x = 0; x < 8; x++)
					o[x] = (uint16_t)(base + p[flipx ? 7 - x : x]);
			}
		} else {   // (bot_get_info: 64 x 32 at f000, gfx2, the row's scroll in its first two bytes)
			const int scroll = 58 + m[0x3000 + 2 * row] + 256 * (m[0x3000 + 2 * row + 1] & 0x01);
			for (int x = 0; x < SCR_W;) {
				const int sx = (x + scroll) & 511;
				const int idx = (row * 64 + (sx >> 3)) * 2;
				const int attr = m[0x3000 + idx + 1];
				const int code = m[0x3000 + idx] + ((attr & 0x03) << 8);
				const uint16_t base = (uint16_t)(0x100 + ((attr & 0x7c) >> 2) * 4);
				const uint8_t *p = tile(1, (uint32_t)code) + fy * 8;
				const int flip = (attr & 0x80) ? 7 : 0;
				for (int fx = sx & 7; fx < 8 && x < SCR_W; fx++, x++)
					d[x] = (uint16_t)(base + p[fx ^ flip]);
			}
		}
	}
}

// tilemap_t::draw_roz_core, no rotation, no wraparound: the cliprect is the visible area (x 0-255, y 16-239)
static void draw_roz(uint16_t *fb, const uint16_t *pix, int w, int h, uint32_t startx, uint32_t starty, int incxx, int incyy,
                     int pen_offset)
{
	const uint32_t ws = (uint32_t)w << 16, hs = (uint32_t)h << 16;
	starty += (uint32_t)(VIS_TOP * incyy);
	int sx = 0;
	const int ex = SCR_W - 1;
	while (startx >= ws && sx <= ex) {
		startx += (uint32_t)incxx;
		sx++;
	}
	if (sx > ex)
		return;
	for (int sy = 0; sy < VIS_H; sy++, starty += (uint32_t)incyy) {
		if (starty >= hs)
			continue;
		const uint16_t *src = pix + (starty >> 16) * (uint32_t)w;
		uint16_t *d = fb + sy * SCR_W;
		uint32_t cx = startx;
		for (int x = sx; x <= ex && cx < ws; x++, cx += (uint32_t)incxx) {
			const uint16_t v = src[cx >> 16];
			if (v != 0xffff)
				d[x] = (uint16_t)(v + pen_offset);
		}
	}
}

// the big sprite #1's tilemap (punchout: 16 x 32 tiles; armwrest: 32 x 16 in two halves, bs1_scan / bs1_scan_flipx)
static void build_bs1(int flipped)
{
	const uint8_t *v = s_dm + 0x2000;
	const int cols = s_kind == K_ARM ? 32 : 16, rows = s_kind == K_ARM ? 16 : 32, w = cols * 8;
	for (int row = 0; row < rows; row++)
		for (int col = 0; col < cols; col++) {
			int ti;
			if (s_kind == K_ARM) {
				const int c = flipped ? col ^ 0x10 : col;
				ti = (c / 16) * (16 * rows) + row * 16 + c % 16;
			} else
				ti = row * cols + col;
			const int attr = v[ti * 4 + 3];
			const int code = v[ti * 4] + ((v[ti * 4 + 1] & 0x1f) << 8);
			const int color = attr & 0x1f, flipx = attr & 0x80;
			const uint8_t *p = tile(2, (uint32_t)code);
			for (int y = 0; y < 8; y++) {
				uint16_t *o = s_pix1 + (row * 8 + y) * w + col * 8;
				for (int x = 0; x < 8; x++) {
					const uint8_t px = p[y * 8 + (flipx ? 7 - x : x)];
					o[x] = px == 7 ? 0xffff : (uint16_t)(color * 8 + px);
				}
			}
		}
}
static void build_bs2(void)
{
	const uint8_t *v = s_dm + 0x2800;
	for (int row = 0; row < 32; row++)
		for (int col = 0; col < 16; col++) {
			const int ti = row * 16 + col;
			const int attr = v[ti * 4 + 3];
			const int code = v[ti * 4] + ((v[ti * 4 + 1] & 0x0f) << 8);
			const int color = attr & 0x3f, flipx = attr & 0x80;
			const uint8_t *p = tile(3, (uint32_t)code);
			for (int y = 0; y < 8; y++) {
				uint16_t *o = s_pix2 + (row * 8 + y) * 128 + col * 8;
				for (int x = 0; x < 8; x++) {
					const uint8_t px = p[y * 8 + (flipx ? 7 - x : x)];
					o[x] = px == 3 ? 0xffff : (uint16_t)(0x100 + color * 4 + px);
				}
			}
		}
}

static void draw_big_sprite(uint16_t *fb, int palette)
{
	const uint8_t *c = s_dm + 0x1ff0;
	const int zoom = c[0] + 256 * (c[1] & 0x0f);
	if (!zoom)
		return;
	int sx = 4096 - (c[2] + 256 * (c[3] & 0x0f));
	if (s_kind == K_ARM) {
		if (sx > 2048)
			sx -= 4096;
	} else if (sx > 4096 - 4 * 127)
		sx -= 4096;
	int sy = -(c[4] + 256 * (c[5] & 1));
	if (sy <= -256 + zoom / 0x40)
		sy += 512;
	sy += 12;
	int incxx = zoom << 6;
	const int incyy = zoom << 6;
	uint32_t startx = (uint32_t)(-sx * 0x4000);
	uint32_t starty = (uint32_t)(-sy * 0x10000);
	startx += (uint32_t)(3740 * zoom);
	starty -= (uint32_t)(178 * zoom);
	const int flip = c[6] & 1;
	const int w = s_kind == K_ARM ? 256 : 128;
	if (flip) {
		startx = (uint32_t)((w << 16)) - startx - 1;
		incxx = -incxx;
	}
	build_bs1(flip);
	draw_roz(fb, s_pix1, w, s_kind == K_ARM ? 128 : 256, startx, starty + (uint32_t)(0x200 * 2 * zoom), incxx, incyy,
	         0x100 * palette);
}

static void drawbs2(uint16_t *fb)
{
	const uint8_t *c = s_dm + 0x1ff8;
	int sx = 512 - (c[0] + 256 * (c[1] & 1));
	if (sx > 512 - 127)
		sx -= 512;
	sx -= 55;
	int sy = -c[2] + 256 * (c[3] & 1);
	sy += 3;
	sx = (int)((uint32_t)-sx << 16);
	sy = (int)((uint32_t)-sy << 16);
	int incxx;
	if (c[4] & 1) {
		sx = ((16 * 8) << 16) - sx - 1;
		incxx = -1;
	} else
		incxx = 1;
	build_bs2();
	draw_roz(fb, s_pix2, 128, 256, (uint32_t)sx, (uint32_t)sy, incxx << 16, 1 << 16, 0);
}

static void draw_fg(uint16_t *fb)   // armwrest fg_get_info: d800-dfef, gfx2 (3 bpp) at 0x100, pen 7 transparent
{
	const uint8_t *m = s_dm + 0x1800;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_TOP, row = sy >> 3, fy = sy & 7;
		uint16_t *d = fb + y * SCR_W;
		for (int col = 0; col < 32; col++) {
			const int idx = (row * 32 + col) * 2;
			if (idx >= 0x7f0)
				continue;   // (dff0-dfff: not this RAM; the visible rows stop before it)
			const int attr = m[idx + 1];
			const int code = m[idx] + 256 * (attr & 0x07);
			const int color = (attr & 0xf8) >> 3, flipx = attr & 0x80;
			const uint8_t *p = tile(1, (uint32_t)code) + fy * 8;
			for (int x = 0; x < 8; x++) {
				const uint8_t px = p[flipx ? 7 - x : x];
				if (px != 7)
					d[col * 8 + x] = (uint16_t)(0x100 + color * 8 + px);
			}
		}
	}
}

static void palette_bank(uint32_t *pal, int bottom, int bank)   // copy_top_palette / copy_bot_palette (pink PROMs)
{
	const uint8_t *p = s_prom + (bottom ? 0x600 : 0) + 0x100 * bank;
	for (int i = 0; i < 0x100; i++) {
		const uint32_t r = 255 - (uint32_t)(p[i] & 15) * 0x11, g = 255 - (uint32_t)(p[i + 0x200] & 15) * 0x11,
		               b = 255 - (uint32_t)(p[i + 0x400] & 15) * 0x11;
		pal[i + (bottom ? 0x100 : 0)] = r << 16 | g << 8 | b;
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->mem, t->mem, sizeof(s_snap->mem));
	rbx_video_frame_done();
}

static void draw_frame(void)   // (screen_update_top / _bottom from the snapshot)
{
	s_dm = s_snap->mem;
	uint16_t *top = s_snap->fb, *bot = s_snap->fb + SCR_W * VIS_H;
	const uint8_t pb = s_dm[0x1ffd], ctl = s_dm[0x1ff7];
	palette_bank(s_snap->pal, 0, (pb >> 1) & 1);
	palette_bank(s_snap->pal, 1, pb & 1);
	draw_bg(top, 1);
	if (ctl & 1)
		draw_big_sprite(top, 0);
	draw_bg(bot, 0);
	if (ctl & 2)
		draw_big_sprite(bot, 1);
	drawbs2(bot);
	if (s_kind == K_ARM)
		draw_fg(bot);
}

static void po_render(void)
{
	draw_frame();
	memcpy(rbx_video.palette, s_snap->pal, sizeof(s_snap->pal));
	for (int y = 0; y < VIS_H * 2; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->fb + y * SCR_W, SCR_W * sizeof(uint16_t));
}

// ---- init ----
static void decode(int g, const char *region, int bpp)   // gfx_8x8x2_planar / gfx_8x8x3_planar (RGN_FRAC planes)
{
	uint32_t size;
	const uint8_t *r = rbx_region(region, &size);
	if (!r)
		return;
	const uint32_t frac = size / (uint32_t)bpp, n = frac / 8;
	s_gfx[g] = (uint8_t *)malloc((size_t)n * 64);
	if (!s_gfx[g])
		return;
	s_ntiles[g] = n;
	for (uint32_t c = 0; c < n; c++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				int v = 0;
				for (int pl = 0; pl < bpp; pl++)   // (the first plane is the high bit: RGN_FRAC(bpp-1, bpp))
					v = (v << 1) | ((r[(uint32_t)(bpp - 1 - pl) * frac + c * 8 + (uint32_t)y] >> (7 - x)) & 1);
				s_gfx[g][c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)v;
			}
}

static void cpu_setup(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = main_read;
	s_z80.write_byte = main_write;
	s_z80.port_in = main_in;
	s_z80.port_out = main_out;
	static const uint8_t *map[256];
	for (int p = 0; p < 256; p++)
		map[p] = p < 0xc0 ? s_main + p * 256 : (p < 0xc4 || p >= 0xd0) ? t->mem + (p - 0xc0) * 256 : NULL;
	s_z80.read_map = map;
	m6502_t *c = &s_cpu;
	m6502_init(c, M6502_NMOS);
	c->nodecimal = 1;
	c->read = snd_read;
	c->write = snd_write;
	for (int p = 0; p < 8; p++)
		c->rpage[p] = c->wpage[p] = t->snd_ram + p * 256;
	for (int p = 0xe0; p < 0x100; p++)
		c->rpage[p] = s_snd + p * 256;
}

static void po_reset(void)
{
	// (the RTC keeps its registers over a reset: rp5c01 has no device_reset)
	uint8_t reg[2][13], ram[13];
	memcpy(reg, t->rtc_reg, sizeof(reg));
	memcpy(ram, t->rtc_ram, sizeof(ram));
	const uint8_t mode = t->rtc_mode, rst = t->rtc_reset;
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	memcpy(t->rtc_reg, reg, sizeof(reg));
	memcpy(t->rtc_ram, ram, sizeof(ram));
	t->rtc_mode = mode;
	t->rtc_reset = rst;
	t->rtc_alarm = 1;   // (no timers and no alarm enabled: the _ALARM output stays high)
	t->otp_mode = 0x3f;
	t->otp_enabled = s_kind == K_SPUNCH;   // (machine_reset: enable_w(0), _CE to ground)
	cpu_setup();
	m6502_reset(&s_cpu);
	nesapu_init(&s_apu, APU_DIV, 16384);   // (0.50 of the APU's 0 .. 1)
	s_apu.mem_read = apu_mem_read;
	s_apu.irq = apu_irq_cb;
	s_apu.ctx = NULL;
	nesapu_reset(&s_apu, s_cpu.cycles);
	vlm5030_reset(&s_vlm);
}

static void po_exit(void);

static int po_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (t) {   // the RP5C01's device_start, then set_current_time: a fixed time (1985-01-01 00:00:00, a Tuesday)
		t->rtc_reg[1][10] = 1;        // REGISTER_12_24_SELECT
		t->rtc_reg[1][11] = 85 % 4;   // REGISTER_LEAP_YEAR
		t->rtc_reg[0][11] = 5;        // year 85
		t->rtc_reg[0][12] = 8;
		t->rtc_reg[0][9] = 1;         // month 1
		t->rtc_reg[0][7] = 1;         // day 1
		t->rtc_reg[0][6] = 3;         // day of the week (weekday + 1)
	}
	s_kind = !strncmp(g->machine, "spnchout", 8) ? K_SPUNCH : !strncmp(g->machine, "armwrest", 8) ? K_ARM : K_PUNCH;
	s_main = rbx_region("maincpu", &s_main_size);
	s_snd = rbx_region("audiocpu", &s_snd_size);
	s_vlmrom = rbx_region("vlm", &s_vlm_size);
	s_prom = rbx_region("proms", &s_prom_size);
	if (!t || !s_main || s_main_size < 0xc000 || !s_snd || s_snd_size < 0x10000 || !s_vlmrom || !s_prom || s_prom_size < 0xc00) {
		rbx_fail("%s: ROM regions missing", g->set);
		po_exit();
		return -1;
	}
	decode(0, "gfx1", 2);
	decode(1, "gfx2", s_kind == K_ARM ? 3 : 2);
	decode(2, "gfx3", 3);
	decode(3, "gfx4", 2);
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_dsw1 = rbx_port_find("DSW1");
	vlm5030_init(&s_vlm, VLM_CLOCK, s_vlmrom, s_vlm_size < 0x4000 ? s_vlm_size : 0x4000);
	s_snap = calloc(1, sizeof(*s_snap));
	s_pix1 = (uint16_t *)malloc(256 * 256 * sizeof(uint16_t));
	s_pix2 = (uint16_t *)malloc(128 * 256 * sizeof(uint16_t));
	const uint32_t rate = nesapu_rate(SND_CLOCK, APU_DIV);
	s_mix_cap = (int)(rate / 50) + 512;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_vbuf_cap = (int)(vlm5030_rate(&s_vlm) / 50) + 64;
	s_vbuf = (int16_t *)calloc((size_t)s_vbuf_cap, sizeof(int16_t));
	if (!s_gfx[0] || !s_gfx[1] || !s_gfx[2] || !s_gfx[3] || !s_snap || !s_pix1 || !s_pix2 || !s_mix || !s_vbuf ||
	    rbx_audio_setup_stereo(rate) || rbx_video_setup(SCR_W, VIS_H * 2, 0x200)) {
		rbx_fail("%s: out of memory", g->set);
		po_exit();
		return -1;
	}
	po_reset();
	return 0;
}

static void po_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 4; i++) {
		free(s_gfx[i]);
		s_gfx[i] = NULL;
		s_ntiles[i] = 0;
	}
	free(s_snap);
	s_snap = NULL;
	free(s_pix1);
	free(s_pix2);
	s_pix1 = s_pix2 = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_vbuf);
	s_vbuf = NULL;
	free(t);
	t = NULL;
}

// ---- the frame ----
static void po_frame(void)
{
	s_apu.out = s_mix;
	s_apu.out_cap = s_mix_cap;
	s_apu.out_n = 0;
	// the frame's clocks: the Z80's, and the VLM5030's samples over them
	uint64_t f = t->cpu_frac;
	int fc = 0;
	for (int l = 0; l < LINES; l++)
		fc += rbx_line_cycles(&f, MAIN_CLOCK, FRAME_MHZ, LINES);
	t->frame_cyc = fc;
	t->frame_z80 = (int64_t)s_z80.cyc;
	t->vlm_frac += (uint64_t)vlm5030_rate(&s_vlm) * 1000;
	t->vlm_n = (int32_t)(t->vlm_frac / FRAME_MHZ);
	t->vlm_frac -= (uint64_t)t->vlm_n * FRAME_MHZ;
	if (t->vlm_n > s_vbuf_cap)
		t->vlm_n = s_vbuf_cap;
	t->vlm_done = 0;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_TOP + VIS_H) {   // (vblank: the screens drawn, then the NMIs)
			vblank_capture();
			if ((t->mainlatch & 1) && !t->nmi_line) {
				t->nmi_line = 1;
				z80_gen_nmi(&s_z80);
			}
			if (!t->snd_reset) {
				m6502_set_nmi(&s_cpu, 1);
				m6502_set_nmi(&s_cpu, 0);
			}
		}
		const int zc = rbx_line_cycles(&t->cpu_frac, MAIN_CLOCK, FRAME_MHZ, LINES);
		const int sc = rbx_line_cycles(&t->snd_frac, SND_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &t->z80_int, 0);
		if (t->snd_reset)
			s_cpu.cycles += sc;   // (held in reset: the APU's time goes on)
		else
			m6502_run_until(&s_cpu, s_cpu.cycles + sc);
		nesapu_run(&s_apu, s_cpu.cycles);
	}
	vlm_catchup();
	if (t->vlm_done < t->vlm_n) {
		vlm5030_render(&s_vlm, s_vbuf + t->vlm_done, t->vlm_n - t->vlm_done);
		t->vlm_done = t->vlm_n;
	}
	const int n = s_apu.out_n, nv = t->vlm_n;
	for (int i = 0; i < n; i++) {
		const int vi = nv > 0 ? (int)((int64_t)i * nv / n) : -1;
		const int32_t l = vi >= 0 ? s_vbuf[vi] / 2 : 0;   // (the VLM5030: the left channel at 0.50)
		rbx_audio_put_stereo(l, s_mix[i]);   // (the 2A03: the right channel at 0.50)
	}
	t->frame++;
}

static int po_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "po", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	z80 c = s_z80;
	rc |= rbx_state_io(ctx, "po_z80", &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = s_z80.read_byte;
		c.write_byte = s_z80.write_byte;
		c.port_in = s_z80.port_in;
		c.port_out = s_z80.port_out;
		c.userdata = NULL;
		c.read_map = s_z80.read_map;
		c.op_rom = NULL;
		s_z80 = c;
	}
	rc |= rbx_state_io(ctx, "po_cpu", &s_cpu, M6502_STATE_SIZE);
	nesapu_state_floats(&s_apu, 1);
	rc |= rbx_state_io(ctx, "po_apu", (uint8_t *)&s_apu + NESAPU_STATE_OFFSET, (uint32_t)NESAPU_STATE_SIZE);
	nesapu_state_floats(&s_apu, 0);
	rc |= vlm5030_state(&s_vlm, ctx, load, "po_vlm");
	return rc ? -1 : 0;
}

static int po_save(void *ctx) { return po_state(ctx, 0); }
static int po_load(void *ctx) { return po_state(ctx, 1); }
static int po_supported(const char *machine)
{
	return !strcmp(machine, "punchout") || !strcmp(machine, "spnchout") || !strcmp(machine, "armwrest");
}

const rbx_driver rbx_drv_punchout = { "Nintendo Punch-Out!!", po_init, po_exit, po_reset, po_frame, po_save, po_load,
                                      po_supported, po_render, NULL };
