/*  SunA 16 bit games (Best Of Best, SunA Quiz 6000 Academy, Back Street Soccer, Ultra Balloon). Ported from MAME 0.289
    src/mame/suna/suna16.cpp, suna16_v.cpp, suna16.h (BSD-3-Clause, copyright-holders: Luca Elia).
    A 68000 at 8 MHz (sunaq, bestbest: 6 MHz); sprites only (pages of 32 x 32 tile codes in sprite RAM, rectangular
    regions of them sent to the screen, as SunA 8), 8x8x4 tiles, banked xBGR 555 palette RAM. Sound: a Z80 with a
    YM2151 (bestbest: a YM3526 with its IRQ and an AY-3-8910) driving one or two "PCM" Z80s through latches; those play
    4 bit samples to two or four DACs. Stereo. 256 x 224 (256 x 256, rows 16-239) at 60 Hz (bestbest 59.17 Hz).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

extern void (*rbx_m68k_irqack_hook)(int level);   // (cpu/m68k_bus.c)

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { M_BSSOCCER, M_UBALLOON, M_SUNAQ, M_BESTBEST, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "bssoccer", "uballoon", "sunaq", "bestbest" };

#define LINES 256
#define VIS_W 256
#define VIS_Y0 16
#define VIS_H 224
#define MAX_EV 512

static int s_m, s_npcm;
static uint32_t s_cpu_clock, s_snd_clock, s_pcm_clock, s_ym_clock, s_frame_mhz, s_pal_n;
static uint8_t *s_rom, *s_user1, *s_zrom, *s_pcm_rom[2];
static uint32_t s_rom_size, s_user1_size, s_zrom_size, s_pcm_size[2];
static rbx_gfx s_gfx[2];
static int s_port[6];   // P1 P2 P3 P4 DSW1 DSW2 (bestbest: P1 P2 DSW)
static z80 s_snd, s_pcm[2];
static ay8910_t s_ay;
static int32_t *s_yl, *s_yr, *s_ay_buf;
static int s_mix_cap;
static struct { uint16_t cyc; uint8_t dac, v; } s_ev[2][MAX_EV];   // (a line's DAC writes of each PCM CPU)
static int s_nev[2];
static unsigned long s_line0[2];

static struct sn_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t ram2[0x10000 / 2];   // (the palette page's RAM after the palette, bestbest's 0x541000-0x54ffff)
	uint16_t pal[0x800];
	uint16_t spr[2][0x20000 / 2];
	uint8_t zram[0x1000];
	uint8_t latch[3];
	uint8_t flip, color_bank, prot, pcm_bank[2];
	uint8_t dac[4];
	int ym_irq;
	uint64_t cpu_frac, snd_frac, pcm_frac, ym_frac, ay_frac;
	unsigned long snd_tgt, pcm_tgt[2];
	int32_t debt;
	uint64_t cycles, last_vpa;   // (the 68000's clocks, m68000_device::m_last_vpa_time)
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t spr[2][0x20000 / 2];
	uint32_t pal[0x800];
	uint8_t flip, color_bank;
} *s_snap;

// ---- the main CPU ----
static uint16_t pal_r(uint32_t off) { return b.pal[(off + b.color_bank * 256u) & (s_pal_n - 1)]; }
static void pal_w(uint32_t off, uint16_t v, uint16_t mask)
{
	uint16_t *p = &b.pal[(off + b.color_bank * 256u) & (s_pal_n - 1)];
	*p = (uint16_t)((*p & ~mask) | (v & mask));
}

static void latch_w(uint16_t v, uint16_t mask)
{
	if (mask & 0x00ff)
		b.latch[0] = (uint8_t)v;
}
static void flip_w(uint16_t v, uint16_t mask)
{
	if (mask & 0x00ff) {
		b.flip = v & 1;
		b.color_bank = (uint8_t)((v & 4) >> 2);
	}
}

static uint16_t io_r16(uint32_t a)
{
	switch (s_m) {
	case M_BSSOCCER:
		if (a >= 0x400000 && a < 0x400200)
			return pal_r((a - 0x400000) >> 1);
		if (a >= 0xa00000 && a <= 0xa0000a)
			return (uint16_t)rbx_port_read(s_port[(a - 0xa00000) >> 1]);
		break;
	case M_UBALLOON:
		if (a >= 0x200000 && a < 0x200200)
			return pal_r((a - 0x200000) >> 1);
		switch (a) {
		case 0x600000: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x600002: return (uint16_t)rbx_port_read(s_port[1]);
		case 0x600004: return (uint16_t)rbx_port_read(s_port[4]);
		case 0x600006: return (uint16_t)rbx_port_read(s_port[5]);
		}
		if (a >= 0xa00000 && a <= 0xa0ffff) {   // (the protection, low bytes)
			uint8_t ret = 0;
			if (a == 0xa00010) {
				ret = ((b.prot & 0x03) == 0x03) ? 2 : 0;
				ret |= ((b.prot & 0x30) == 0x30) ? 1 : 0;
			} else if (a == 0xa00310)
				ret = 0x03;
			return (uint16_t)(0xff00 | ret);
		}
		break;
	case M_SUNAQ:
		if (a >= 0x540000 && a < 0x540200)
			return pal_r((a - 0x540000) >> 1);
		switch (a) {
		case 0x500000: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x500002: return (uint16_t)rbx_port_read(s_port[1]);
		case 0x500004: return (uint16_t)rbx_port_read(s_port[4]);
		case 0x500006: return (uint16_t)rbx_port_read(s_port[5]);
		}
		break;
	case M_BESTBEST:
		if (a >= 0x540000 && a < 0x541000)
			return pal_r((a - 0x540000) >> 1);
		switch (a) {
		case 0x500000: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x500002: return (uint16_t)rbx_port_read(s_port[1]);
		case 0x500004: return (uint16_t)rbx_port_read(s_port[4]);
		case 0x500018: return (uint16_t)(0xff00 | b.prot);
		}
		break;
	}
	return 0xffff;
}

static void io_w16(uint32_t a, uint16_t v, uint16_t mask)
{
	switch (s_m) {
	case M_BSSOCCER:
		if (a >= 0x400000 && a < 0x400200)
			pal_w((a - 0x400000) >> 1, v, mask);
		else if (a == 0xa00000)
			latch_w(v, mask);
		else if (a == 0xa00002)
			flip_w(v, mask);
		break;
	case M_UBALLOON:
		if (a >= 0x200000 && a < 0x200200)
			pal_w((a - 0x200000) >> 1, v, mask);
		else if (a == 0x600000)
			latch_w(v, mask);
		else if (a == 0x600004)
			flip_w(v, mask);
		else if (a == 0xa00000 && (mask & 0x00ff))
			b.prot = (uint8_t)v;
		break;
	case M_SUNAQ:
		if (a >= 0x540000 && a < 0x540200)
			pal_w((a - 0x540000) >> 1, v, mask);
		else if (a == 0x500000)
			latch_w(v, mask);
		else if (a == 0x500002)
			flip_w(v, mask);
		break;
	case M_BESTBEST:
		if (a >= 0x540000 && a < 0x541000)
			pal_w((a - 0x540000) >> 1, v, mask);
		else if (a == 0x500000)
			latch_w(v, mask);
		else if (a == 0x500002) {
			if (mask & 0x00ff)
				b.flip = (v & 0x10) != 0;
		} else if (a == 0x500008 && (mask & 0x00ff)) {
			switch (v & 0xff) {
			case 0x00: b.prot ^= 0x09; break;
			case 0x08: b.prot ^= 0x02; break;
			case 0x0c: b.prot ^= 0x03; break;
			}
		}
		break;
	}
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v) { io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00); }
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	switch (s_m) {
	case M_BSSOCCER:
		m68k_bus_map(0x000000, 0x1fffff, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x200000, 0x203fff, b.ram, 0x4000, 1, 1);
		m68k_bus_map(0x400200, 0x400fff, (uint8_t *)b.ram2 + 0x200, 0xe00, 1, 1);
		m68k_bus_map(0x600000, 0x61ffff, b.spr[0], 0x20000, 1, 1);
		break;
	case M_UBALLOON:
		m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x800000, 0x803fff, b.ram, 0x4000, 1, 1);
		m68k_bus_map(0x200200, 0x200fff, (uint8_t *)b.ram2 + 0x200, 0xe00, 1, 1);
		m68k_bus_map(0x400000, 0x5fffff, b.spr[0], 0x20000, 1, 1);
		break;
	case M_SUNAQ:
		m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x540200, 0x540fff, (uint8_t *)b.ram2 + 0x200, 0xe00, 1, 1);
		m68k_bus_map(0x580000, 0x583fff, b.ram, 0x4000, 1, 1);
		m68k_bus_map(0x5c0000, 0x5dffff, b.spr[0], 0x20000, 1, 1);
		break;
	case M_BESTBEST:
		m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size, 1, 0);
		m68k_bus_map(0x200000, 0x2fffff, s_user1, s_user1_size, 1, 0);
		m68k_bus_map(0x541000, 0x54ffff, (uint8_t *)b.ram2 + 0x1000, 0xf000, 1, 1);
		m68k_bus_map(0x580000, 0x58ffff, b.ram, 0x10000, 1, 1);
		m68k_bus_map(0x5c0000, 0x5dffff, b.spr[0], 0x20000, 1, 1);
		m68k_bus_map(0x5e0000, 0x5fffff, b.spr[1], 0x20000, 1, 1);
		break;
	}
}

// ---- the sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (s_m == M_BESTBEST) {
		if (a < 0xc000)
			return s_zrom[a];
		if (a >= 0xe000 && a < 0xe800)
			return b.zram[a - 0xe000];
		if (a == 0xf800)
			return b.latch[0];
		return 0xff;
	}
	const uint16_t rom_end = s_m == M_BSSOCCER ? 0x8000 : s_m == M_UBALLOON ? 0xf000 : 0xe830;
	if (a < rom_end)
		return s_zrom[a];
	if (a >= 0xe830 && a < 0xf800) {
		if (a >= 0xf000)
			return b.zram[a - 0xf000];
		if (s_m == M_SUNAQ)
			return b.zram[0x800 + ((a - 0xe830) & 0x7ff)];   // (sunaq's RAM from 0xe830: its program writes efxx)
		return 0xff;
	}
	if (a == 0xf800 || a == 0xf801)
		return rbx_ym_read(0, a & 1);
	if (a == 0xfc00)
		return b.latch[0];
	return 0xff;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m == M_BESTBEST) {
		if (a == 0xc000 || a == 0xc001)
			rbx_ym_write(0, a & 1, v);
		else if (a == 0xc002 || a == 0xc003)
			ay8910_write(&s_ay, a & 1, v);
		else if (a >= 0xe000 && a < 0xe800)
			b.zram[a - 0xe000] = v;
		else if (a == 0xf000)
			b.latch[1] = v;
		return;
	}
	if (a >= 0xf000 && a < 0xf800)
		b.zram[a - 0xf000] = v;
	else if (s_m == M_SUNAQ && a >= 0xe830 && a < 0xf000)
		b.zram[0x800 + ((a - 0xe830) & 0x7ff)] = v;
	else if (a == 0xf800 || a == 0xf801)
		rbx_ym_write(0, a & 1, v);
	else if (s_m == M_BSSOCCER) {
		if (a == 0xfd00)
			b.latch[1] = v;
		else if (a == 0xfe00)
			b.latch[2] = v;
	} else if (a == 0xfc00)
		b.latch[1] = v;
}
static uint8_t snd_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void snd_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }
static void ym_irq(int state) { b.ym_irq = state; }

// ---- the PCM CPUs (no RAM) ----
static uint8_t pcm_read(void *u, uint16_t a)
{
	const int n = u == &s_pcm[1];
	const uint8_t *r = s_pcm_rom[n];
	uint32_t o = a;
	switch (s_m) {
	case M_UBALLOON:
		if (a >= 0x400)
			o = 0x400 + (uint32_t)b.pcm_bank[n] * 0x10000 + (a - 0x400);
		break;
	case M_BESTBEST:
		break;
	default:
		if (a >= 0x1000)
			o = 0x1000 + (uint32_t)b.pcm_bank[n] * 0x10000 + (a - 0x1000);
		break;
	}
	return o < s_pcm_size[n] ? r[o] : 0xff;
}
static void pcm_write(void *u, uint16_t a, uint8_t v) { (void)u; (void)a; (void)v; }
static uint8_t pcm_in(z80 *z, uint8_t port)
{
	if (port == 0)
		return b.latch[z == &s_pcm[1] ? 2 : 1];
	return 0xff;
}
static void pcm_out(z80 *z, uint8_t port, uint8_t v)
{
	const int n = z == &s_pcm[1];
	int dac = -1;
	if (s_m == M_BESTBEST) {
		if (port < 4)
			dac = port;
	} else if (port < 2)
		dac = n * 2 + port;
	else if (port == 3)
		b.pcm_bank[n] = (uint8_t)(v & (s_m == M_UBALLOON ? 1 : 7));
	if (dac >= 0 && s_nev[n] < MAX_EV) {
		s_ev[n][s_nev[n]].cyc = (uint16_t)(z->cyc - s_line0[n]);
		s_ev[n][s_nev[n]].dac = (uint8_t)dac;
		s_ev[n][s_nev[n]].v = v;
		s_nev[n]++;
	}
}

// ---- video ----
static void draw_sprites(uint16_t *bm, int pitch, const uint16_t *sprites, const rbx_gfx *gfx, int flip, int color_bank)
{
	const int max_x = VIS_W - 8, max_y = 256 - 8;
	const uint32_t ncolors = s_m == M_BESTBEST ? 128 : 32;
	if (!gfx->count)
		return;
	for (int offs = 0xfc00 / 2; offs < 0x10000 / 2; offs += 4 / 2) {
		int y = sprites[offs + 0], x = sprites[offs + 1];
		const int dim = sprites[offs + 0x10000 / 2];
		const int bank = (x >> 12) & 0xf;
		const int srcpg = ((y & 0xf000) >> 12) + ((x & 0x0200) >> 5);
		int srcx = ((y >> 8) & 0xf) * 2;
		const int srcy = ((dim >> 0) & 0xf) * 2;
		int dimx, dimy, y0, flipx;
		switch ((dim >> 4) & 0xc) {
		case 0x0: dimx = 2; dimy = 2; y0 = 0x100; break;
		case 0x4: dimx = 4; dimy = 4; y0 = 0x100; break;
		case 0x8: dimx = 2; dimy = 32; y0 = 0x130; break;
		default: dimx = 4; dimy = 32; y0 = 0x120; break;
		}
		if (dimx == 4) {
			flipx = srcx & 2;
			srcx &= ~2;
		} else
			flipx = 0;
		x = (x & 0xff) - (x & 0x100);
		y = (y0 - (y & 0xff) - dimy * 8) & 0xff;
		const int tile_xstart = flipx ? dimx - 1 : 0, tile_xinc = flipx ? -1 : 1;
		for (int dy = 0, tile_y = 0; dy < dimy * 8; dy += 8, tile_y++) {
			for (int dx = 0, tile_x = tile_xstart; dx < dimx * 8; dx += 8, tile_x += tile_xinc) {
				const int addr = (srcpg * 0x20 * 0x20) + ((srcx + tile_x) & 0x1f) * 0x20 + ((srcy + tile_y) & 0x1f);
				const int tile = sprites[addr], attr = sprites[addr + 0x10000 / 2];
				int sx = x + dx, sy = (y + dy) & 0xff;
				int tfx = (tile & 0x4000) != 0, tfy = (tile & 0x8000) != 0;
				if (flipx)
					tfx = !tfx;
				if (flip) {
					sx = max_x - sx;
					sy = max_y - sy;
					tfx = !tfx;
					tfy = !tfy;
				}
				if (sx <= -8 || sx >= VIS_W || sy <= VIS_Y0 - 8 || sy >= VIS_Y0 + VIS_H)
					continue;
				const uint32_t code = rbx_wrap((uint32_t)(tile & 0x3fff) + (uint32_t)bank * 0x4000, gfx->count);
				if (gfx->used[code] == 2)   // (all pen 15: nothing drawn)
					continue;
				const uint16_t cb = (uint16_t)(((uint32_t)(attr + (color_bank << 4)) % ncolors) * 16);
				const uint8_t *t = gfx->pix + (size_t)code * 64;
				for (int py = 0; py < 8; py++) {
					const int yy = sy + py;
					if (yy < VIS_Y0 || yy >= VIS_Y0 + VIS_H)
						continue;
					const uint8_t *row = t + (tfy ? 7 - py : py) * 8;
					uint16_t *d = bm + (yy - VIS_Y0) * pitch;
					for (int px = 0; px < 8; px++) {
						const int xx = sx + px;
						if (xx < 0 || xx >= VIS_W)
							continue;
						const uint8_t pen = row[tfx ? 7 - px : px];
						if (pen != 15)
							d[xx] = (uint16_t)(cb + pen);
					}
				}
			}
		}
	}
}

static void sn_render(void)
{
	memcpy(rbx_video.palette, s_snap->pal, sizeof(uint32_t) * s_pal_n);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = 0xff;
	draw_sprites(bm, pitch, s_snap->spr[0], &s_gfx[0], s_snap->flip, s_snap->color_bank);
	if (s_m == M_BESTBEST)
		draw_sprites(bm, pitch, s_snap->spr[1], &s_gfx[1], s_snap->flip, s_snap->color_bank);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr[0], b.spr[0], sizeof(b.spr[0]));
	if (s_m == M_BESTBEST)
		memcpy(s_snap->spr[1], b.spr[1], sizeof(b.spr[1]));
	for (uint32_t i = 0; i < s_pal_n; i++) {   // xBBBBBGGGGGRRRRR
		const uint32_t v = b.pal[i], r = v & 31, g = (v >> 5) & 31, bl = (v >> 10) & 31;
		s_snap->pal[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	s_snap->flip = b.flip;
	s_snap->color_bank = b.color_bank;
	rbx_video_frame_done();
}

// MAME's autovector acknowledge: VPA, synchronized with the E clock (m68000_device::vpa_sync, vpa_after) at the
// vector read, 10 clocks into the interrupt's processing
static int s_in_exec;
static void vpa_ack(int level)
{
	(void)level;
	const uint64_t t = b.cycles + (s_in_exec ? (uint64_t)m68k_cycles_run() : 0) + 10;
	uint64_t at = b.last_vpa;
	if (at < t) {
		const uint64_t mod = t % 10;
		at = t - mod + (mod < 7 ? 10 : 20);
		b.last_vpa = at;
	}
	m68k_add_int_cycles((int)(at - t) + 1);
}

// ---- frame ----
static void run_line(int line, int32_t **yl, int32_t **yr, int *left)
{
	(void)line;
	const int want = rbx_line_cycles(&b.cpu_frac, s_cpu_clock, s_frame_mhz, LINES) - b.debt;
	s_in_exec = 1;
	const int ran = want > 0 ? m68k_execute(want) : 0;
	s_in_exec = 0;
	b.cycles += (uint64_t)ran;
	b.debt = ran - want;
	b.snd_tgt += (unsigned long)rbx_line_cycles(&b.snd_frac, s_snd_clock, s_frame_mhz, LINES);
	z80_run(&s_snd, b.snd_tgt, &b.ym_irq, 0);
	const int pc = rbx_line_cycles(&b.pcm_frac, s_pcm_clock, s_frame_mhz, LINES);
	for (int n = 0; n < s_npcm; n++) {
		s_line0[n] = b.pcm_tgt[n];
		s_nev[n] = 0;
		b.pcm_tgt[n] += (unsigned long)pc;
		int none = 0;
		z80_run(&s_pcm[n], b.pcm_tgt[n], &none, 0);
	}
	// the chips: the line's samples, the DACs as their writes fall
	const uint32_t yclk = (uint32_t)rbx_line_cycles(&b.ym_frac, s_ym_clock, s_frame_mhz, LINES);
	int k;
	if (s_m == M_BESTBEST)
		k = rbx_ym_advance(0, yclk, *yl, *left);
	else
		k = rbx_ym_advance_lr(0, yclk, *yl, *yr, *left);
	if (k > *left)
		k = *left;
	int m = 0;
	int32_t ayb[64];
	if (s_m == M_BESTBEST) {
		const uint32_t aclk = (uint32_t)rbx_line_cycles(&b.ay_frac, 1500000, s_frame_mhz, LINES);
		memset(ayb, 0, sizeof(ayb));
		m = ay8910_render(&s_ay, aclk, ayb, 64);
	}
	int ev[2] = { 0, 0 };
	const int dac_gain = s_m == M_UBALLOON || s_m == M_SUNAQ ? 25 : 20;   // (MAME route gains, %)
	for (int i = 0; i < k; i++) {
		for (int n = 0; n < s_npcm; n++)
			while (ev[n] < s_nev[n] && (int64_t)s_ev[n][ev[n]].cyc * 2 * k <= (int64_t)(2 * i + 1) * pc) {
				b.dac[s_ev[n][ev[n]].dac] = s_ev[n][ev[n]].v;
				ev[n]++;
			}
		// DAC_4BIT_R2R: unsigned, v / 16 of the -1 .. +1 range; ldac(2) left, rdac(2) right
		const int l = ((b.dac[0] & 15) - 8) + (s_npcm > 1 || s_m == M_BESTBEST ? ((b.dac[2] & 15) - 8) : 0);
		const int r = ((b.dac[1] & 15) - 8) + (s_npcm > 1 || s_m == M_BESTBEST ? ((b.dac[3] & 15) - 8) : 0);
		(*yl)[i] = l * 32767 * dac_gain / (100 * 8);
		(*yr)[i] = r * 32767 * dac_gain / (100 * 8);
		if (m) {
			(*yl)[i] += ayb[i * m / k];
			(*yr)[i] += ayb[i * m / k];
		}
	}
	for (int n = 0; n < s_npcm; n++)
		for (; ev[n] < s_nev[n]; ev[n]++)
			b.dac[s_ev[n][ev[n]].dac] = s_ev[n][ev[n]].v;
	*yl += k;
	*yr += k;
	*left -= k;
}

static void sn_frame(void)
{
	rbx_audio.frame_mhz = s_frame_mhz;
	const int scan = s_m == M_BSSOCCER || s_m == M_BESTBEST;
	// the DACs and the AY go to s_yl / s_yr first (the FM chip's samples are taken after the frame and added)
	int32_t *dl = s_yl, *dr = s_yr;
	int left = s_mix_cap;
	for (int line = 0; line < LINES; line++) {
		if (scan && line == 240)
			m68k_bus_hold_irq(1);
		run_line(line, &dl, &dr, &left);
	}
	const int n = s_mix_cap - left;
	if (s_m == M_BESTBEST) {
		rbx_ym_async_take(0, s_ay_buf, n);
		for (int i = 0; i < n; i++)
			rbx_audio_put_stereo(s_yl[i] + s_ay_buf[i], s_yr[i] + s_ay_buf[i]);
	} else {
		int32_t *fl = s_ay_buf, *fr = s_ay_buf + s_mix_cap;
		rbx_ym_async_take_lr(0, fl, fr, n);
		for (int i = 0; i < n; i++)
			rbx_audio_put_stereo(s_yl[i] + fl[i], s_yr[i] + fr[i]);
	}
	memset(s_ay_buf, 0, sizeof(int32_t) * (size_t)s_mix_cap * 2);
	// vblank (time 0): the screen; bssoccer / bestbest: IRQ 2 at line 0, the others IRQ 1 at vblank
	vblank_capture();
	m68k_bus_hold_irq(scan ? 2 : 1);
}

static void sn_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	map_mem();
	rbx_m68k_irqack_hook = vpa_ack;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_snd);
	s_snd.read_byte = snd_read;
	s_snd.write_byte = snd_write;
	s_snd.port_in = snd_in;
	s_snd.port_out = snd_out;
	for (int n = 0; n < 2; n++) {
		z80_init(&s_pcm[n]);
		s_pcm[n].read_byte = pcm_read;
		s_pcm[n].write_byte = pcm_write;
		s_pcm[n].port_in = pcm_in;
		s_pcm[n].port_out = pcm_out;
		s_pcm[n].userdata = &s_pcm[n];
		s_nev[n] = 0;
	}
	b.snd_tgt = s_snd.cyc;
	b.pcm_tgt[0] = s_pcm[0].cyc;
	b.pcm_tgt[1] = s_pcm[1].cyc;
	for (int i = 0; i < 4; i++)
		b.dac[i] = 0;
	rbx_ym_reset(0);
	if (s_m == M_BESTBEST)
		ay8910_reset(&s_ay);
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int sn_supported(const char *machine) { return machine_of(machine) >= 0; }

static void sn_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	rbx_gfx_free(&s_gfx[0]);
	rbx_gfx_free(&s_gfx[1]);
	free(s_snap);
	s_snap = NULL;
	free(s_yl);
	s_yl = NULL;
	free(s_yr);
	s_yr = NULL;
	free(s_ay_buf);
	s_ay_buf = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int decode(rbx_gfx *g, const uint8_t *rom, uint32_t size)
{
	// layout_8x8x4: planes { 8, 12, 0, 4 }, x { 3, 2, 1, 0, 19, 18, 17, 16 }, y { STEP8(0, 32) }, 256 bits a tile
	static const uint32_t planes[4] = { 8, 12, 0, 4 }, xs[8] = { 3, 2, 1, 0, 19, 18, 17, 16 };
	uint32_t ys[8];
	for (int i = 0; i < 8; i++)
		ys[i] = (uint32_t)(i * 32);
	const rbx_gfx_layout l = { 8, 8, 4, planes, xs, ys, 256 };
	if (rbx_gfx_decode(g, &l, rom, size))
		return -1;
	for (uint32_t c = 0; c < g->count; c++) {   // used: 2 = every pixel the transparent pen 15
		const uint8_t *p = g->pix + (size_t)c * 64;
		int all = 1;
		for (int i = 0; i < 64 && all; i++)
			all = p[i] == 15;
		g->used[c] = all ? 2 : 1;
	}
	return 0;
}

static int sn_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct sn_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_npcm = s_m == M_BSSOCCER ? 2 : 1;
	s_cpu_clock = (s_m == M_SUNAQ || s_m == M_BESTBEST) ? 6000000 : 8000000;
	s_snd_clock = s_m == M_BESTBEST ? 6000000 : 3579545;
	s_pcm_clock = (s_m == M_SUNAQ || s_m == M_BESTBEST) ? 6000000 : 32000000 / 6;
	s_ym_clock = s_m == M_BESTBEST ? 3000000 : 3579545;
	s_frame_mhz = s_m == M_BESTBEST ? 59173 : 60000;
	s_pal_n = s_m == M_BESTBEST ? 0x800 : 0x200;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_user1 = s_m == M_BESTBEST ? rbx_region("user1", &s_user1_size) : NULL;
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_pcm_rom[0] = rbx_region("pcm1", &s_pcm_size[0]);
	s_pcm_rom[1] = s_npcm > 1 ? rbx_region("pcm2", &s_pcm_size[1]) : NULL;
	uint32_t gs[2] = { 0, 0 };
	const uint8_t *g1 = rbx_region("gfx1", &gs[0]);
	const uint8_t *g2 = s_m == M_BESTBEST ? rbx_region("gfx2", &gs[1]) : NULL;
	if (!s_rom || !s_zrom || s_zrom_size < 0x10000 || !s_pcm_rom[0] || (s_npcm > 1 && !s_pcm_rom[1]) || !g1 ||
	    (s_m == M_BESTBEST && (!s_user1 || !g2))) {
		rbx_fail("%s: ROM regions missing", g->set);
		sn_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (s_user1)
		m68k_bus_swap16(s_user1, s_user1_size);
	if (decode(&s_gfx[0], g1, gs[0]) || (g2 && decode(&s_gfx[1], g2, gs[1]))) {
		rbx_fail("%s: out of memory", g->set);
		sn_exit();
		return -1;
	}
	if (s_m == M_BESTBEST) {
		s_port[0] = rbx_port_find("P1");
		s_port[1] = rbx_port_find("P2");
		s_port[4] = rbx_port_find("DSW");
		s_port[2] = s_port[3] = s_port[5] = -1;
	} else {
		static const char *const tags[6] = { "P1", "P2", "P3", "P4", "DSW1", "DSW2" };
		for (int i = 0; i < 6; i++)
			s_port[i] = rbx_port_find(tags[i]);
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.clock = s_ym_clock;
	if (s_m == M_BESTBEST) {
		yc.type = RBX_YM3526;
		yc.gain[0] = 256;
		yc.irq = ym_irq;
	} else {
		yc.type = RBX_YM2151;
		yc.gain[0] = yc.gain[1] = s_m == M_BSSOCCER ? 51 : 128;   // 0.2 / 0.5
	}
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, s_m == M_BESTBEST ? 1 : 2)) {
		rbx_fail("%s: out of memory", g->set);
		sn_exit();
		return -1;
	}
	if (s_m == M_BESTBEST)
		ay8910_init(&s_ay, AY8910_TYPE_AY8910, 1500000, AY8910_LEGACY_OUTPUT, 85, 1, 0);   // (MAME: A left, B right, C nowhere: the three mixed at 1/3 to both sides)
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_yl = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_yr = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_ay_buf = (int32_t *)calloc((size_t)s_mix_cap * 2, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_yl || !s_yr || !s_ay_buf || !s_snap || rbx_audio_setup_stereo(rbx_ym_rate(0)) ||
	    rbx_video_setup(VIS_W, VIS_H, (int)s_pal_n)) {
		rbx_fail("%s: out of memory", g->set);
		sn_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	sn_reset();
	return 0;
}

static int sn_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "suna16", &b, (uint32_t)offsetof(struct sn_state, state_end));
	rc |= rbx_ym_state(0, ctx, load);
	if (s_m == M_BESTBEST)
		rc |= rbx_state_io(ctx, "ay", &s_ay, (uint32_t)AY8910_STATE_END);
	z80 z[3] = { s_snd, s_pcm[0], s_pcm[1] };
	rc |= rbx_state_io(ctx, "z80", z, sizeof(z));
	if (!rc && load) {
		for (int i = 0; i < 3; i++) {
			z80 *d = i ? &s_pcm[i - 1] : &s_snd;
			const z80 keep = *d;
			*d = z[i];
			d->read_byte = keep.read_byte;
			d->write_byte = keep.write_byte;
			d->port_in = keep.port_in;
			d->port_out = keep.port_out;
			d->userdata = keep.userdata;
			d->read_map = keep.read_map;
			d->op_rom = keep.op_rom;
		}
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int sn_save(void *ctx) { return sn_state(ctx, 0); }
static int sn_load(void *ctx) { return sn_state(ctx, 1); }

const rbx_driver rbx_drv_suna16 = { "SunA 16 Bit", sn_init, sn_exit, sn_reset, sn_frame, sn_save, sn_load,
                                    sn_supported, sn_render, NULL };
