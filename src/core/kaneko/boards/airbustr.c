/*  Kaneko Air Buster hardware. Ported from MAME 0.289 src/mame/kaneko/airbustr.cpp (BSD-3-Clause, copyright-holders:
    Luca Elia), kan_pand.cpp (Kaneko PANDORA sprite generator, BSD-3-Clause, copyright-holders: David Haywood) and
    kaneko_hit.cpp (CALC1, BSD-3-Clause, copyright-holders: Luca Elia, David Haywood).
    Three Z80s at 6 MHz: the main one (IM2, vectors 0xfd at line 64 and 0xff at line 240; sprites and the CALC1
    protection), the sub one (tilemaps, palette, inputs; IRQ at vblank, NMI from the main CPU) and the sound one
    (YM2203 at 3 MHz, OKI M6295 at 3 MHz; NMI from the sound latch). Two 512x512 tilemaps of 16x16 tiles and the
    PANDORA's sprites, drawn at vblank into one of its two 256x256 frame buffers (shown the frame after; not cleared
    when the game asks, for trails). The bootleg has no CALC1.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 6000000
#define YM_HZ 3000000
#define OKI_HZ 3000000
#define FRAME_MHZ 57400
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224

enum { CPU_MAIN, CPU_SUB, CPU_SND };

static uint8_t *s_rom[3];
static uint32_t s_rom_size[3];
static rbx_gfx s_tiles, s_spr;
static z80 s_z[3];
static okim6295_t s_oki;
static int s_prot;                 // (the CALC1: not on the bootleg)
static int s_port[5];              // P1 P2 SYSTEM DSW1 DSW2
static const uint8_t *s_map[3][256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct ab_state {
	uint8_t main_ram[0x1000], devram[0x1000], share[0x1000], spr[0x1000];
	uint8_t vram[0x1000];          // c000 layer 1 code, c400 its colour, c800 layer 0 code, cc00 its colour
	uint8_t sub_ram[0x1000];       // d000-d5ff palette, d600-dfff RAM
	uint8_t sub_ram2[0x1000], snd_ram[0x2000];
	uint8_t bank[3];
	uint8_t scrollx[2], scrolly[2], highbits;
	uint8_t latch[2], pending[2];
	uint8_t flip, clear_bitmap, buffer;
	int irq[3];                    // (INT lines; the sound one: the YM's)
	struct { uint16_t x1p, y1p, x1s, y1s, x2p, y2p, x2s, y2s, mult_a, mult_b; } hit;
	uint32_t rng;
	uint32_t watchdog;             // (tenths of a line since the CALC1's watchdog was last read; 3 s resets)
	uint64_t frac[3], ym_frac;
	uint32_t oki_acc;
	int32_t oki_hold;
	uint8_t state_end;
} *T;

static uint16_t *s_bm;             // the PANDORA's two 256x256 frame buffers (pens, 0 = clear)

static struct {
	uint8_t vram[0x1000], pal[0x600];
	uint16_t scrollx[2], scrolly[2];
	uint8_t flip, buffer;
} *s_snap;

static void set_banks(void)
{
	for (int c = 0; c < 3; c++)
		for (int p = 0; p < 0x40; p++)
			s_map[c][0x80 + p] = s_rom[c] + (uint32_t)T->bank[c] * 0x4000 + (uint32_t)p * 256;
}

static void map_setup(void)
{
	memset(s_map, 0, sizeof(s_map));
	for (int c = 0; c < 3; c++)
		for (int p = 0; p < 0x80; p++)
			s_map[c][p] = s_rom[c] + p * 256;
	for (int p = 0; p < 0x10; p++) {
		s_map[CPU_MAIN][0xd0 + p] = T->main_ram + p * 256;
		s_map[CPU_MAIN][0xe0 + p] = T->devram + p * 256;
		s_map[CPU_MAIN][0xf0 + p] = T->share + p * 256;
		s_map[CPU_SUB][0xc0 + p] = T->vram + p * 256;
		s_map[CPU_SUB][0xd0 + p] = T->sub_ram + p * 256;
		s_map[CPU_SUB][0xe0 + p] = T->sub_ram2 + p * 256;
		s_map[CPU_SUB][0xf0 + p] = T->share + p * 256;
	}
	if (s_prot)
		s_map[CPU_MAIN][0xef] = NULL;   // (efe0-eff5: the CALC1)
	for (int p = 0; p < 0x20; p++)
		s_map[CPU_SND][0xc0 + p] = T->snd_ram + p * 256;
	set_banks();
	for (int c = 0; c < 3; c++)
		s_z[c].read_map = s_map[c];
}

// ---- CALC1 (kaneko_hit type 0) ----
static uint16_t rand16(void)   // MAME running_machine::rand
{
	T->rng = 1664525u * T->rng + 1013904223u;
	return (uint16_t)((T->rng >> 16) | (T->rng << 16));
}

static uint16_t hit_r(int off)
{
	uint16_t data = 0;
	switch (off) {
	case 0x04 / 2: {
		if (T->hit.x1p > T->hit.x2p) data |= 0x0200;
		else if (T->hit.x1p == T->hit.x2p) data |= 0x0400;
		else data |= 0x0800;
		if (T->hit.y1p > T->hit.y2p) data |= 0x2000;
		else if (T->hit.y1p == T->hit.y2p) data |= 0x4000;
		else data |= 0x8000;
		const int16_t x12 = (int16_t)(T->hit.x1p - (T->hit.x2p + T->hit.x2s)), y12 = (int16_t)(T->hit.y1p - (T->hit.y2p + T->hit.y2s));
		const int16_t x21 = (int16_t)(T->hit.x1p + T->hit.x1s - T->hit.x2p), y21 = (int16_t)(T->hit.y1p + T->hit.y1s - T->hit.y2p);
		if (x12 < 0 && y12 < 0 && x21 >= 0 && y21 >= 0)
			data |= 0x0001;
		return data;
	}
	case 0x10 / 2: return (uint16_t)(((uint32_t)T->hit.mult_a * T->hit.mult_b) >> 16);
	case 0x12 / 2: return (uint16_t)((uint32_t)T->hit.mult_a * T->hit.mult_b);
	case 0x14 / 2: return rand16();
	default: return 0;
	}
}

static void hit_w(int off, uint16_t data)
{
	uint16_t *r = NULL;
	switch (off) {
	case 0x00 / 2: r = &T->hit.x1p; break;
	case 0x02 / 2: r = &T->hit.x1s; break;
	case 0x04 / 2: r = &T->hit.y1p; break;
	case 0x06 / 2: r = &T->hit.y1s; break;
	case 0x08 / 2: r = &T->hit.x2p; break;
	case 0x0a / 2: r = &T->hit.x2s; break;
	case 0x0c / 2: r = &T->hit.y2p; break;
	case 0x0e / 2: r = &T->hit.y2s; break;
	case 0x10 / 2: r = &T->hit.mult_a; break;
	case 0x12 / 2: r = &T->hit.mult_b; break;
	}
	if (r)
		*r = data;
}

// ---- PANDORA ----
static inline uint32_t pand_addr(uint16_t off)   // (the address lines swapped: bitswap 15-11, 7-0, 10-8)
{
	return (off & 0xf800u) | ((off & 0xffu) << 3) | ((off >> 8) & 7u);
}

static inline int sext9(int v) { v &= 0x1ff; return (v & 0x100) ? v - 0x200 : v; }

static void pandora_eof(void)
{
	T->buffer ^= 1;
	uint16_t *bm = s_bm + (size_t)T->buffer * 256 * 256;
	if (T->clear_bitmap)
		memset(bm, 0, sizeof(uint16_t) * 256 * 256);
	const uint8_t *s = T->spr;
	int x = 0, y = 0;
	for (int offs = 0; offs < 0x1000; offs += 8) {
		int dx = s[offs + 4], dy = s[offs + 5];
		const uint8_t col = s[offs + 3], attr = s[offs + 7];
		int fx = (attr >> 7) & 1, fy = (attr >> 6) & 1;
		const uint32_t tile = ((attr & 0x3fu) << 8) + s[offs + 6];
		if (col & 1) dx |= 0x100;
		if (col & 2) dy |= 0x100;
		if (col & 4) { x += dx; y += dy; }
		else { x = dx; y = dy; }
		int sx = x, sy = y;
		if (T->flip) {
			sx = 240 - sx;
			sy = 240 - sy;
			fx = !fx;
			fy = !fy;
		}
		sx = sext9(sx);
		sy = sext9(sy);
		if (sx <= -16 || sx > 255 || sy <= -16 || sy > 255) continue;
		const uint8_t *src = s_spr.pix + (size_t)(tile % s_spr.count) * 256;
		const uint16_t base = (uint16_t)(512 + (col >> 4) * 16);
		for (int yy = 0; yy < 16; yy++) {
			const int py = sy + yy;
			if (py < 0 || py > 255) continue;
			const uint8_t *row = src + (fy ? 15 - yy : yy) * 16;
			uint16_t *d = bm + py * 256;
			for (int xx = 0; xx < 16; xx++) {
				const int px = sx + xx;
				if (px < 0 || px > 255) continue;
				const uint8_t p = row[fx ? 15 - xx : xx];
				if (p) d[px] = (uint16_t)(base + p);
			}
		}
	}
}

// ---- memory ----
static uint8_t rd(void *u, uint16_t a)
{
	const z80 *z = (const z80 *)u;
	if (z == &s_z[CPU_MAIN]) {
		if (a >= 0xc000 && a < 0xd000) {
			const uint32_t o = pand_addr(a & 0xfff);
			return o < 0x1000 ? T->spr[o] : 0;
		}
		if (a >= 0xefe0 && a <= 0xeff5 && s_prot) {
			if (a < 0xefe2)   // (register 0: the watchdog)
				T->watchdog = 0;
			const uint16_t r = hit_r((a - 0xefe0) / 2);
			return (uint8_t)((a & 1) ? r >> 8 : r);
		}
		if (a >= 0xe000 && a < 0xf000) return T->devram[a & 0xfff];
	}
	return 0;
}

static void wr(void *u, uint16_t a, uint8_t v)
{
	const z80 *z = (const z80 *)u;
	if (z == &s_z[CPU_MAIN]) {
		if (a >= 0xc000 && a < 0xd000) {
			const uint32_t o = pand_addr(a & 0xfff);
			if (o < 0x1000) T->spr[o] = v;
		} else if (a >= 0xd000 && a < 0xe000) T->main_ram[a & 0xfff] = v;
		else if (a >= 0xe000 && a < 0xf000) {
			T->devram[a & 0xfff] = v;
			if (s_prot && a >= 0xefe0 && a <= 0xeff5) {   // (calc1_w: the 16-bit pair to the CALC1)
				const uint32_t o = a & 0xfff;
				hit_w((int)((o & 0x1f) / 2), (uint16_t)(T->devram[o | 1] << 8 | T->devram[o & ~1u]));
			}
		} else if (a >= 0xf000) T->share[a & 0xfff] = v;
	} else if (z == &s_z[CPU_SUB]) {
		if (a >= 0xc000 && a < 0xd000) T->vram[a & 0xfff] = v;
		else if (a >= 0xd000 && a < 0xe000) T->sub_ram[a & 0xfff] = v;
		else if (a >= 0xe000 && a < 0xf000) T->sub_ram2[a & 0xfff] = v;
		else if (a >= 0xf000) T->share[a & 0xfff] = v;
	} else if (a >= 0xc000 && a < 0xe000)
		T->snd_ram[a & 0x1fff] = v;
}

static void latch_w(int n, uint8_t v)
{
	T->latch[n] = v;
	if (n == 0 && !T->pending[0])
		z80_gen_nmi(&s_z[CPU_SND]);   // (data pending: the sound CPU's NMI line, taken at its rising edge)
	T->pending[n] = 1;
}

static uint8_t latch_r(int n)
{
	T->pending[n] = 0;
	return T->latch[n];
}

static uint8_t io_in(z80 *z, uint8_t p)
{
	if (z == &s_z[CPU_SUB]) {
		switch (p) {
		case 0x02: return latch_r(1);
		case 0x0e: return (uint8_t)(4 | (T->pending[0] << 1) | !T->pending[1]);
		case 0x20: return (uint8_t)rbx_port_read(s_port[0]);
		case 0x22: return (uint8_t)rbx_port_read(s_port[1]);
		case 0x24: return (uint8_t)rbx_port_read(s_port[2]);
		default: return 0xff;
		}
	}
	if (z == &s_z[CPU_SND]) {
		switch (p) {
		case 0x02: case 0x03: return rbx_ym_read(0, p & 1);
		case 0x04: return oki_read(&s_oki);
		case 0x06: return latch_r(0);
		default: return 0xff;
		}
	}
	return 0xff;
}

static void scrollregs_w(int off, uint8_t v)
{
	switch (off) {
	case 0x00: case 0x04: T->scrolly[((off & 4) >> 2) ^ 1] = v; break;
	case 0x02: case 0x06: T->scrollx[((off & 4) >> 2) ^ 1] = v; break;
	case 0x08: T->highbits = (uint8_t)~v; break;
	}
}

static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	if (z == &s_z[CPU_MAIN]) {
		if (p == 0x00) { T->bank[CPU_MAIN] = v & 7; set_banks(); }
		else if (p == 0x02) z80_gen_nmi(&s_z[CPU_SUB]);
	} else if (z == &s_z[CPU_SUB]) {
		if (p == 0x00) {
			T->bank[CPU_SUB] = v & 7;
			set_banks();
			T->flip = (v >> 4) & 1;
			T->clear_bitmap = (v >> 5) & 1;
		} else if (p == 0x02) latch_w(0, v);
		else if (p >= 0x04 && p <= 0x0c) scrollregs_w(p - 4, v);
	} else {
		if (p == 0x00) { T->bank[CPU_SND] = v & 7; set_banks(); }
		else if (p == 0x02 || p == 0x03) rbx_ym_write(0, p & 1, v);
		else if (p == 0x04) oki_write(&s_oki, v);
		else if (p == 0x06) latch_w(1, v);
	}
}

static void ym_irq(int state) { T->irq[CPU_SND] = state; }
static uint8_t ym_pa(void) { return (uint8_t)rbx_port_read(s_port[3]); }
static uint8_t ym_pb(void) { return (uint8_t)rbx_port_read(s_port[4]); }

// ---- video ----
static void draw_layer(uint16_t *bm, int pitch, int layer, int trans)
{
	const uint8_t *code = s_snap->vram + (layer ? 0x000 : 0x800), *attr = code + 0x400;
	const int fl = s_snap->flip;
	const int sx = s_snap->scrollx[layer], sy = s_snap->scrolly[layer];
	const int cbase = (layer ^ 1) << 8;
	for (int y = 0; y < VIS_H; y++) {
		const int vy = VIS_Y0 + y;
		const int my = (fl ? 255 - vy + sy - 0x1ff : vy + sy - 0x100) & 511;
		uint16_t *d = bm + y * pitch;
		const int row = (my >> 4) * 32;
		for (int x = 0; x < 256; x++) {
			const int mx = (fl ? 255 - x + sx - 0x6a : x + sx - 0x94) & 511;
			const int ti = row + (mx >> 4);
			const uint8_t at = attr[ti];
			const uint32_t c = code[ti] + ((at & 0x0fu) << 8);
			const uint8_t p = s_tiles.pix[(size_t)(c % s_tiles.count) * 256 + (my & 15) * 16 + (mx & 15)];
			if (trans && !p) continue;
			d[x] = (uint16_t)(cbase + (at >> 4) * 16 + p);
		}
	}
}

static void ab_render(void)
{
	for (int i = 0; i < 768; i++) {   // (xGRB_555, little-endian pairs)
		const unsigned v = s_snap->pal[i * 2] | s_snap->pal[i * 2 + 1] << 8;
		const unsigned g = (v >> 10) & 31, r = (v >> 5) & 31, b = v & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2));
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	draw_layer(bm, pitch, 0, 0);
	draw_layer(bm, pitch, 1, 1);
	const uint16_t *spr = s_bm + (size_t)s_snap->buffer * 256 * 256;
	for (int y = 0; y < VIS_H; y++) {
		const uint16_t *s = spr + (VIS_Y0 + y) * 256;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++)
			if (s[x]) d[x] = s[x];
	}
}

static void vblank(void)
{
	// the screen update (tilemaps now, the frame buffer drawn at the last vblank), then the PANDORA's eof
	rbx_video_wait_idle();
	memcpy(s_snap->vram, T->vram, sizeof(s_snap->vram));
	memcpy(s_snap->pal, T->sub_ram, sizeof(s_snap->pal));
	for (int l = 0; l < 2; l++) {
		s_snap->scrolly[l] = (uint16_t)(((T->highbits << (5 + (l << 1))) & 0x100) + T->scrolly[l]);
		s_snap->scrollx[l] = (uint16_t)(((T->highbits << (6 + (l << 1))) & 0x100) + T->scrollx[l]);
	}
	s_snap->flip = T->flip;
	s_snap->buffer = T->buffer;
	rbx_video_frame_done();
	pandora_eof();
}

// ---- frame ----
static void sound_line(void)
{
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&T->ym_frac, YM_HZ, FRAME_MHZ, LINES);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	const uint32_t yr = rbx_ym_rate(0);
	for (int i = 0; i < n; i++) {
		T->oki_acc += s_oki.rate;
		while (T->oki_acc >= yr) {
			T->oki_acc -= yr;
			T->oki_hold = oki_sample(&s_oki);
		}
		s_mix[s_mix_n + i] += T->oki_hold;
	}
	s_mix_n += n;
}

static void cpu_setup(z80 *z);
static void map_setup(void);

// the watchdog's soft reset: the devices and the CPUs, RAM kept (MAME schedule_soft_reset)
static void soft_reset(void)
{
	for (int c = 0; c < 3; c++)
		cpu_setup(&s_z[c]);
	map_setup();
	memset(T->spr, 0, sizeof(T->spr));
	T->clear_bitmap = 1;
	T->pending[0] = T->pending[1] = 0;
	memset(T->scrollx, 0, sizeof(T->scrollx));
	memset(T->scrolly, 0, sizeof(T->scrolly));
	T->highbits = 0;
	memset(T->irq, 0, sizeof(T->irq));
	T->watchdog = 0;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
}

static void ab_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (s_prot) {
			T->watchdog += 10;
			if (T->watchdog >= 3 * FRAME_MHZ / 100 * LINES)   // (3 s: 3 x 57.4 x 256 lines)
				soft_reset();
		}
		if (line == 64) {
			s_z[CPU_MAIN].int_data = 0xfd;
			T->irq[CPU_MAIN] = 1;
		} else if (line == 240) {
			s_z[CPU_MAIN].int_data = 0xff;
			T->irq[CPU_MAIN] = 1;
			vblank();
			s_z[CPU_SUB].int_data = 0xfd;
			T->irq[CPU_SUB] = 1;
		}
		for (int c = 0; c < 3; c++) {
			const int cyc = rbx_line_cycles(&T->frac[c], CPU_HZ, FRAME_MHZ, LINES);
			// (the sound CPU's INT: the YM's line, level; the others held until taken)
			z80_run(&s_z[c], s_z[c].cyc + (unsigned long)cyc, &T->irq[c], c != CPU_SND);
			if (c == CPU_SND)
				sound_line();
		}
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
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

static void ab_reset(void)
{
	rbx_video_wait_idle();
	memset(T, 0, offsetof(struct ab_state, state_end));
	T->clear_bitmap = 1;
	T->rng = 0x9d14abd7;
	memset(s_bm, 0, sizeof(uint16_t) * 2 * 256 * 256);
	for (int c = 0; c < 3; c++)
		cpu_setup(&s_z[c]);
	map_setup();
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_mix_n = 0;
}

static int ab_supported(const char *m) { return !strcmp(m, "airbustr") || !strcmp(m, "airbustrb"); }

static void ab_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_spr);
	free(s_snap); s_snap = NULL;
	free(s_bm); s_bm = NULL;
	free(T); T = NULL;
	free(s_mix); s_mix = NULL;
}

static int ab_init(const rbx_game *g)
{
	static const char *const cpus[3] = { "maincpu", "subcpu", "audiocpu" };
	for (int c = 0; c < 3; c++)
		s_rom[c] = rbx_region(cpus[c], &s_rom_size[c]);
	uint32_t ts = 0, ss = 0, os = 0;
	const uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss), *oki = rbx_region("oki", &os);
	if (!s_rom[0] || !s_rom[1] || !s_rom[2] || s_rom_size[0] < 0x20000 || s_rom_size[1] < 0x20000 || s_rom_size[2] < 0x20000
	    || !tiles || !spr || !oki) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_prot = !strcmp(g->machine, "airbustr");
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xl[16], xm[16], yo[16];
	for (int i = 0; i < 8; i++) {   // (gfx_8x8x4_row_2x2_group_packed_lsb / _msb)
		xl[i] = (uint32_t)(i ^ 1) * 4; xl[i + 8] = 256 + (uint32_t)(i ^ 1) * 4;
		xm[i] = (uint32_t)i * 4; xm[i + 8] = 256 + (uint32_t)i * 4;
		yo[i] = (uint32_t)i * 32; yo[i + 8] = 512 + (uint32_t)i * 32;
	}
	const rbx_gfx_layout lt = { 16, 16, 4, planes, xl, yo, 1024 }, ls = { 16, 16, 4, planes, xm, yo, 1024 };
	T = calloc(1, sizeof(*T));
	s_snap = calloc(1, sizeof(*s_snap));
	s_bm = calloc(2 * 256 * 256, sizeof(uint16_t));
	if (!T || !s_snap || !s_bm || rbx_gfx_decode(&s_tiles, &lt, tiles, ts) || rbx_gfx_decode(&s_spr, &ls, spr, ss)) {
		rbx_fail("%s: out of memory", g->set);
		ab_exit();
		return -1;
	}
	static const char *const tags[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_HZ;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 64;   // (SSG 0.25, FM 0.50)
	yc.gain[3] = 128;
	yc.irq = ym_irq;
	yc.port_a_read = ym_pa;
	yc.port_b_read = ym_pb;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		ab_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(256, VIS_H, 768)) {
		rbx_fail("%s: out of memory", g->set);
		ab_exit();
		return -1;
	}
	oki_init(&s_oki, OKI_HZ, 0, oki, os, 205);   // (pin 7 low, 0.80)
	ab_reset();
	return 0;
}

static int ab_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "ab", T, (uint32_t)offsetof(struct ab_state, state_end));
	rc |= rbx_state_io(ctx, "pand", s_bm, (uint32_t)(sizeof(uint16_t) * 2 * 256 * 256));
	static const char *const tag[3] = { "main", "sub", "snd" };
	for (int i = 0; i < 3; i++) {
		z80 z = s_z[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			z.read_byte = rd; z.write_byte = wr; z.port_in = io_in; z.port_out = io_out;
			z.userdata = &s_z[i]; z.op_rom = NULL;
			s_z[i] = z;
		}
	}
	rc |= rbx_state_io(ctx, "oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load)
		map_setup();
	return rc ? -1 : 0;
}
static int ab_save(void *ctx) { return ab_state(ctx, 0); }
static int ab_load(void *ctx) { return ab_state(ctx, 1); }

const rbx_driver rbx_drv_airbustr = { "Kaneko Air Buster", ab_init, ab_exit, ab_reset, ab_frame, ab_save, ab_load,
                                      ab_supported, ab_render, NULL };
