/*  Unico boards (Burglar X, Zero Point, Zero Point 2). Ported from MAME 0.289 src/mame/unico/unico.cpp
    (BSD-3-Clause, copyright-holders: Luca Elia).
    A 68000 at 16 MHz (Zero Point 2: a 68EC020 at 16 MHz; IRQ 2 held at vblank), three 1024 x 1024 layers of
    16x16x8 tiles, 512 sprites (rows of 1-16 16x16x8 tiles, four priorities against the layers), 8192 R6G6B6 colours.
    Sound straight on the main CPU: a YM3812 at 3.58 MHz and an OKI M6295 at 1 MHz (Zero Point 2: a YM2151 and two
    M6295, stereo; its 93C46 EEPROM). Zero Point and Zero Point 2 have two light guns. 384 x 224 at 60 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/eepromser.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { M_BURGLARX, M_ZEROPNT, M_ZEROPNT2, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "burglarx", "zeropnt", "zeropnt2" };

#define CPU_CLOCK 16000000
#define YM_CLOCK 3579545
#define VIS_W 384
#define VIS_H 224
#define FRAME_MHZ 60000
#define SLICES 64   // (the sound chips are written by the main CPU: their time kept to 1/64 of a frame)

static int s_m;
static uint8_t *s_rom, *s_oki_rom[2];
static uint32_t s_rom_size, s_oki_size[2];
static rbx_gfx s_tiles, s_sprites;
static int s_port[8];   // INPUTS / SYSTEM, SYSTEM, DSW1, DSW2, BUTTONS, Y0, X0, Y1 (X1 below)
static int s_port_x1;
static okim6295_t s_oki[2];
static eepser_t s_eeprom;
static int32_t *s_mix, *s_mixr, *s_okib;
static int s_mix_n, s_mix_cap;
static uint8_t *s_pri;

static struct un_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x20000 / 2];
	uint16_t vram[0xc000 / 2];
	uint16_t ram2[0x4000 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t pal[0x8000 / 2];
	uint16_t scroll[12];
	uint8_t okibank;
	uint32_t frame;
	uint64_t cpu_frac, ym_frac, cycles;
	int32_t debt;
	uint32_t oki_frac[2];
	int32_t oki_cur[2];
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t vram[0xc000 / 2];
	uint16_t spr[0x800 / 2];
	uint16_t pal[0x8000 / 2];
	uint16_t scroll[12];
} *s_snap;

static int64_t now(void) { return (int64_t)(b.cycles + (uint64_t)m68k_cycles_run()); }

// ---- the OKI's sample ROM (Zero Point's: 0x20000-0x3ffff banked) ----
static uint8_t oki_banked(void *user, uint32_t a)
{
	(void)user;
	a &= 0x3ffff;
	if (a >= 0x20000)
		a = 0x20000 + (uint32_t)b.okibank * 0x20000 + (a - 0x20000);
	return a < s_oki_size[0] ? s_oki_rom[0][a] : 0;   // (zeropnt: the region's second half is empty)
}

// ---- light guns ----
static int gunx_msb(int which)   // (Which: X0 = player 2's, X1 = player 1's)
{
	int x = (int)rbx_port_read(which ? s_port_x1 : s_port[6]) & 0xff;
	x = x * 384 / 256;
	if (x < 0x160)
		x = 0x30 + (x * 0xd0 / 0x15f);
	else
		x = ((x - 0x160) * 0x20) / 0x1f;
	return ((x & 0xff) ^ (int)(b.frame & 1)) << 8;
}
static int guny_msb(int which)
{
	int y = (int)rbx_port_read(which ? s_port[7] : s_port[5]) & 0xff;
	y = 0x18 + ((y * 0xe0) / 0xff);
	return ((y & 0xff) ^ (int)(b.frame & 1)) << 8;
}

// ---- the 68000 boards' registers (16-bit) ----
static uint16_t io16_r(uint32_t a)
{
	if (a >= 0x80010c && a <= 0x800121)
		return b.scroll[(a - 0x80010c) >> 1];
	if (s_m == M_BURGLARX) {
		switch (a) {
		case 0x800000: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x800018: return (uint16_t)rbx_port_read(s_port[1]);
		case 0x80001a: return (uint16_t)rbx_port_read(s_port[2]);
		case 0x80001c: return (uint16_t)rbx_port_read(s_port[3]);
		}
	} else {
		switch (a) {
		case 0x800018: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x80001a: return (uint16_t)rbx_port_read(s_port[2]);
		case 0x80001c: return (uint16_t)rbx_port_read(s_port[3]);
		case 0x800170: return (uint16_t)guny_msb(0);
		case 0x800174: return (uint16_t)gunx_msb(0);
		case 0x800178: return (uint16_t)guny_msb(1);
		case 0x80017c: return (uint16_t)gunx_msb(1);
		}
	}
	switch (a) {
	case 0x800188: return (uint16_t)(0xff00 | oki_read(&s_oki[0]));
	case 0x80018c: return (uint16_t)(rbx_ym_read(0, 0) << 8 | 0xff);
	}
	return 0xffff;
}

static void io16_w(uint32_t a, uint16_t v, uint16_t mask)
{
	if (a >= 0x80010c && a <= 0x800121) {
		uint16_t *r = &b.scroll[(a - 0x80010c) >> 1];
		*r = (uint16_t)((*r & ~mask) | (v & mask));
		return;
	}
	switch (a) {
	case 0x800188:
		if (mask & 0x00ff)
			oki_write(&s_oki[0], (uint8_t)v);
		break;
	case 0x80018a:
		if (mask & 0xff00)
			rbx_ym_write(0, 1, (uint8_t)(v >> 8));
		break;
	case 0x80018c:
		if (mask & 0xff00)
			rbx_ym_write(0, 0, (uint8_t)(v >> 8));
		break;
	case 0x80018e:
		if (mask & 0xff00) {
			const uint8_t d = (uint8_t)(v >> 8);
			if (s_m == M_BURGLARX)
				s_oki[0].bank = (uint32_t)(d & 1) * 0x40000;   // (set_rom_bank: the region's 256 KB halves)
			else
				b.okibank = d & 1;
		}
		break;
	}
}

// ---- Zero Point 2's registers (32-bit) ----
static uint32_t io32_r(uint32_t a)
{
	if (a >= 0x80010c && a <= 0x800123) {
		const uint32_t i = (a - 0x80010c) >> 1;   // (a dword: two of the 16-bit registers)
		return (uint32_t)b.scroll[i] << 16 | (i + 1 < 12 ? b.scroll[i + 1] : 0xffff);
	}
	switch (a) {
	case 0x800018: return rbx_port_read(s_port[1]);
	case 0x800024: return 0xff00ffffu | (uint32_t)oki_read(&s_oki[0]) << 16;   // (byte 0x800025)
	case 0x800028: return 0xff00ffffu | (uint32_t)rbx_ym_read(0, 0) << 16;
	case 0x80002c: return 0xff00ffffu | (uint32_t)rbx_ym_read(0, 1) << 16;
	case 0x800030: return 0xff00ffffu | (uint32_t)oki_read(&s_oki[1]) << 16;   // (byte 0x800031)
	case 0x800140: return (uint32_t)(guny_msb(0) + 0x0800) << 16;
	case 0x800144: return (uint32_t)(gunx_msb(0) - 0x0800) << 16;
	case 0x800148: return (uint32_t)(guny_msb(1) + 0x0800) << 16;
	case 0x80014c: return (uint32_t)(gunx_msb(1) - 0x0800) << 16;
	case 0x800150: return rbx_port_read(s_port[2]);
	case 0x800154: return rbx_port_read(s_port[3]);
	case 0x80015c:
		rbx_port_custom(s_port[4], 0x80000000u, eepser_do_read(&s_eeprom) ? 0x80000000u : 0);
		return rbx_port_read(s_port[4]);
	}
	return 0xffffffffu;
}

static void io32_w(uint32_t a, uint32_t v, uint32_t mask)
{
	if (a >= 0x80010c && a <= 0x800123) {
		for (int h = 0; h < 2; h++) {
			const uint32_t i = ((a - 0x80010c) >> 1) + (uint32_t)h;
			const uint16_t m = (uint16_t)(h ? mask : mask >> 16), d = (uint16_t)(h ? v : v >> 16);
			if (i < 12 && m)
				b.scroll[i] = (uint16_t)((b.scroll[i] & ~m) | (d & m));
		}
		return;
	}
	switch (a) {
	case 0x800024:
		if (mask & 0x00ff0000)
			oki_write(&s_oki[0], (uint8_t)(v >> 16));
		break;
	case 0x800028: case 0x80002c:
		if (mask & 0x00ff0000)
			rbx_ym_write(0, a == 0x80002c, (uint8_t)(v >> 16));
		break;
	case 0x800030:
		if (mask & 0x00ff0000)
			oki_write(&s_oki[1], (uint8_t)(v >> 16));
		break;
	case 0x800034:
		if (mask & 0xff000000)
			b.okibank = (uint8_t)((v >> 24) & 3);
		break;
	case 0x8001f0:
		if (mask & 0xff000000) {
			const int64_t t = now();
			eepser_di_write(&s_eeprom, (int)((v >> 26) & 1));
			eepser_cs_write(&s_eeprom, (int)((v >> 24) & 1), t);
			eepser_clk_write(&s_eeprom, (int)((v >> 25) & 1), t);
		}
		break;
	}
}

static uint16_t r16(uint32_t a)
{
	a &= 0xfffffe;
	if (s_m != M_ZEROPNT2)
		return io16_r(a);
	const uint32_t d = io32_r(a & ~3u);
	return (uint16_t)((a & 2) ? d : d >> 16);
}
static uint8_t r8(uint32_t a)
{
	const uint16_t v = r16(a);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint32_t r32(uint32_t a)
{
	if (s_m == M_ZEROPNT2 && !(a & 3))
		return io32_r(a & 0xffffff);
	return (uint32_t)r16(a) << 16 | r16(a + 2);
}
static void wmask(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	if (s_m != M_ZEROPNT2) {
		io16_w(a, v, mask);
		return;
	}
	const int sh = (a & 2) ? 0 : 16;
	io32_w(a & ~3u, (uint32_t)v << sh, (uint32_t)mask << sh);
}
static void w8(uint32_t a, uint8_t v) { wmask(a, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00); }
static void w16(uint32_t a, uint16_t v) { wmask(a, v, 0xffff); }
static void w32(uint32_t a, uint32_t v)
{
	if (s_m == M_ZEROPNT2 && !(a & 3)) {
		io32_w(a & 0xffffff, v, 0xffffffffu);
		return;
	}
	w16(a, (uint16_t)(v >> 16));
	w16(a + 2, (uint16_t)v);
}

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.read32 = r32;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus.write32 = w32;
	const uint32_t rom_end = s_m == M_ZEROPNT2 ? 0x1fffff : 0x0fffff;
	m68k_bus_map(0x000000, rom_end, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x904000, 0x90ffff, b.vram, sizeof(b.vram), 1, 1);
	m68k_bus_map(0x920000, 0x923fff, b.ram2, sizeof(b.ram2), 1, 1);
	m68k_bus_map(0x930000, 0x9307ff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x940000, 0x947fff, b.pal, sizeof(b.pal), 1, 1);
	switch (s_m) {
	case M_BURGLARX: m68k_bus_map(0xff0000, 0xffffff, b.ram, 0x10000, 1, 1); break;
	case M_ZEROPNT: m68k_bus_map(0xef0000, 0xefffff, b.ram, 0x10000, 1, 1); break;
	default: m68k_bus_map(0xfe0000, 0xffffff, b.ram, 0x20000, 1, 1); break;
	}
}

// ---- video ----
// a layer (0..2: MAME's tilemaps; vram words 0x4000, 0x0000, 0x2000), pen 0 transparent, its priority bit in s_pri
static void draw_layer(int l, uint16_t *bm, int pitch)
{
	static const int base[3] = { 0x4000, 0x0000, 0x2000 };
	static const int dx[3] = { -0x32, -0x30, -0x2e };
	static const int sxr[3] = { 0x00, 0x05, 0x04 }, syr[3] = { 0x01, 0x0a, 0x02 };
	const uint16_t *vram = s_snap->vram + base[l];
	const int scx = (int)s_snap->scroll[sxr[l]] - dx[l], scy = (int)s_snap->scroll[syr[l]] + 0x0f;   // (MAME: scroll - dx)
	const uint8_t pbit = (uint8_t)(1 << l);
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + scy) & 1023;
		const uint16_t *row = vram + (ty >> 4) * 64 * 2;
		uint16_t *d = bm + y * pitch;
		uint8_t *pr = s_pri + y * pitch;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + scx) & 1023;
			const uint16_t code = row[(tx >> 4) * 2], attr = row[(tx >> 4) * 2 + 1];
			int n = 16 - (tx & 15);
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t c = rbx_wrap(code, s_tiles.count);
			if (s_tiles.used[c]) {
				const int fy = (attr & 0x40) ? 15 - (ty & 15) : (ty & 15);
				const uint8_t *p = s_tiles.pix + (size_t)c * 256 + fy * 16;
				const uint16_t cb = (uint16_t)((attr & 0x1f) << 8);
				const int fx = (attr & 0x20) != 0;
				for (int i = 0, px = tx & 15; i < n; i++, px++) {
					const uint8_t pix = p[fx ? 15 - px : px];
					if (pix) {
						d[x + i] = (uint16_t)(cb + pix);
						pr[x + i] |= pbit;
					}
				}
			}
			x += n;
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	const uint16_t *spr = s_snap->spr;
	for (int offs = (0x800 - 8) / 2; offs >= 0; offs -= 8 / 2) {
		int sx = spr[offs + 0], sy = spr[offs + 1];
		uint32_t code = spr[offs + 2];
		const int attr = spr[offs + 3];
		const int flipx = attr & 0x020, flipy = attr & 0x040;
		const int dimx = ((attr >> 8) & 0xf) + 1;
		uint32_t pri_mask;
		switch ((attr >> 12) & 3) {
		case 0: pri_mask = 0xfe; break;
		case 1: pri_mask = 0xf0; break;
		case 2: pri_mask = 0xfc; break;
		default: pri_mask = 0x00; break;
		}
		sx += -0x3f;
		sy += -0x0e;
		sx = (sx & 0x1ff) - (sx & 0x200);
		sy = (sy & 0x1ff) - (sy & 0x200);
		int startx, endx, incx;
		if (flipx) {
			startx = sx + (dimx - 1) * 16;
			endx = sx - 16;
			incx = -16;
		} else {
			startx = sx;
			endx = sx + dimx * 16;
			incx = 16;
		}
		for (int x = startx; x != endx; x += incx)
			rbx_gfx_prio_transpen(&s_sprites, code++ & 0xffff, (uint16_t)((attr & 0x1f) << 8), flipx != 0, flipy != 0, x,
			                      sy, bm, s_pri, pitch, VIS_W, VIS_H, pri_mask);
	}
}

static void un_render(void)
{
	for (int i = 0; i < 0x2000; i++) {   // R6G6B6X: R G B - bytes
		const uint32_t w0 = s_snap->pal[i * 2], w1 = s_snap->pal[i * 2 + 1];
		const uint32_t r = (w0 >> 8) & 0xfc, g = w0 & 0xfc, bl = (w1 >> 8) & 0xfc;
		rbx_video.palette[i] = (r | r >> 6) << 16 | (g | g >> 6) << 8 | (bl | bl >> 6);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = 0x1f00;
		memset(s_pri + y * pitch, 0, VIS_W);
	}
	for (int l = 0; l < 3; l++)
		draw_layer(l, bm, pitch);
	draw_sprites(bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	rbx_video_frame_done();
}

// ---- frame ----
static void oki_hold(int k, int32_t *dst, int which, uint32_t rate)   // (an OKI held to the FM chip's samples)
{
	for (int i = 0; i < k; i++) {
		b.oki_frac[which] += s_oki[which].rate;
		while (b.oki_frac[which] >= rate) {
			b.oki_frac[which] -= rate;
			b.oki_cur[which] = oki_sample(&s_oki[which]);
		}
		dst[i] = b.oki_cur[which];
	}
}

static void un_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint32_t rate = rbx_ym_rate(0);
	const int st = s_m == M_ZEROPNT2;
	for (int sl = 0; sl < SLICES; sl++) {
		const int want = rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, SLICES) - b.debt;
		const int ran = want > 0 ? m68k_execute(want) : 0;
		b.cycles += (uint64_t)ran;
		b.debt = ran - want;
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, SLICES);
		int k;
		if (st)
			k = rbx_ym_advance_lr(0, clocks, s_mix + s_mix_n, s_mixr + s_mix_n, s_mix_cap - s_mix_n);
		else
			k = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (k > s_mix_cap - s_mix_n)
			k = s_mix_cap - s_mix_n;
		oki_hold(k, s_okib + s_mix_n, 0, rate);
		if (st) {   // (the second OKI added to the first's samples)
			for (int i = 0; i < k; i++) {
				const int32_t o1 = s_okib[s_mix_n + i];
				oki_hold(1, s_okib + s_mix_n + i, 1, rate);
				s_okib[s_mix_n + i] += o1;
			}
		}
		s_mix_n += k;
	}
	if (st) {
		rbx_ym_async_take_lr(0, s_mix, s_mixr, s_mix_n);
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put_stereo(s_mix[i] + s_okib[i], s_mixr[i] + s_okib[i]);
		memset(s_mixr, 0, sizeof(int32_t) * (size_t)s_mix_n);
	} else {
		rbx_ym_async_take(0, s_mix, s_mix_n);
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put(s_mix[i] + s_okib[i]);
	}
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	// vblank (MAME: vblank time 0, so at the frame's end): the screen, IRQ 2 held
	vblank_capture();
	b.frame++;
	m68k_bus_hold_irq(2);
}

static void un_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	rbx_ym_reset(0);
	oki_reset(&s_oki[0]);
	oki_reset(&s_oki[1]);
	s_oki[0].bank = 0;
	s_mix_n = 0;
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
static int un_supported(const char *machine) { return machine_of(machine) >= 0; }

static void un_exit(void)
{
	rbx_video_wait_idle();
	if (s_m == M_ZEROPNT2 && s_bp)
		eepser_nv_save(&s_eeprom);
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_mixr);
	s_mixr = NULL;
	free(s_okib);
	s_okib = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int decode(rbx_gfx *g, const uint8_t *rom, uint32_t size)
{
	// layout_16x16x8: planes { RGN_FRAC(3,4)+8, +0, (2,4)+8, +0, (1,4)+8, +0, (0,4)+8, +0 }, x { STEP8(0,1),
	// STEP8(16,1) }, y { STEP16(0,32) }, 512 bits a tile
	const uint32_t q = size / 4 * 8;
	uint32_t planes[8], xs[16], ys[16];
	for (int i = 0; i < 4; i++) {
		planes[i * 2] = q * (uint32_t)(3 - i) + 8;
		planes[i * 2 + 1] = q * (uint32_t)(3 - i);
	}
	for (int i = 0; i < 8; i++) {
		xs[i] = (uint32_t)i;
		xs[8 + i] = (uint32_t)(16 + i);
	}
	for (int i = 0; i < 16; i++)
		ys[i] = (uint32_t)(i * 32);
	const rbx_gfx_layout l = { 16, 16, 8, planes, xs, ys, 512 };
	return rbx_gfx_decode(g, &l, rom, size / 4);
}

static int un_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct un_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_oki_rom[0] = rbx_region(s_m == M_ZEROPNT2 ? "oki1" : "oki", &s_oki_size[0]);
	s_oki_rom[1] = s_m == M_ZEROPNT2 ? rbx_region("oki2", &s_oki_size[1]) : NULL;
	uint32_t tsize = 0, ssize = 0;
	const uint8_t *tiles = rbx_region("tiles", &tsize), *spr = rbx_region("sprites", &ssize);
	if (!s_rom || !s_oki_rom[0] || (s_m == M_ZEROPNT2 && !s_oki_rom[1]) || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		un_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (decode(&s_tiles, tiles, tsize) || decode(&s_sprites, spr, ssize)) {
		rbx_fail("%s: out of memory", g->set);
		un_exit();
		return -1;
	}
	if (s_m == M_BURGLARX) {
		s_port[0] = rbx_port_find("INPUTS");
		s_port[1] = rbx_port_find("SYSTEM");
	} else if (s_m == M_ZEROPNT) {
		s_port[0] = rbx_port_find("INPUTS");
		s_port[1] = -1;
	} else {
		s_port[0] = -1;
		s_port[1] = rbx_port_find("SYSTEM");
	}
	s_port[2] = rbx_port_find("DSW1");
	s_port[3] = rbx_port_find("DSW2");
	s_port[4] = rbx_port_find("BUTTONS");
	s_port[5] = rbx_port_find("Y0");
	s_port[6] = rbx_port_find("X0");
	s_port[7] = rbx_port_find("Y1");
	s_port_x1 = rbx_port_find("X1");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.clock = YM_CLOCK;
	if (s_m == M_ZEROPNT2) {
		yc.type = RBX_YM2151;
		yc.gain[0] = yc.gain[1] = 179;   // 0.70
	} else {
		yc.type = RBX_YM3812;
		yc.gain[0] = 102;   // 0.40
	}
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, s_m == M_ZEROPNT2 ? 2 : 1)) {
		rbx_fail("%s: out of memory", g->set);
		un_exit();
		return -1;
	}
	memset(s_oki, 0, sizeof(s_oki));
	if (s_m == M_ZEROPNT2) {
		oki_init(&s_oki[0], 32000000 / 32, 1, s_oki_rom[0], s_oki_size[0], 102);   // 0.40
		oki_init(&s_oki[1], YM_CLOCK, 1, s_oki_rom[1], s_oki_size[1], 51);         // 0.20
	} else {
		oki_init(&s_oki[0], 32000000 / 32, 1, s_oki_rom[0], s_oki_size[0], 205);   // 0.80
	}
	if (s_m != M_BURGLARX) {
		s_oki[0].read = oki_banked;
		s_oki[0].user = NULL;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mixr = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okib = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	const int aerr = s_m == M_ZEROPNT2 ? rbx_audio_setup_stereo(rbx_ym_rate(0)) : rbx_audio_setup(rbx_ym_rate(0));
	if (!s_mix || !s_mixr || !s_okib || !s_snap || aerr || rbx_video_setup(VIS_W, VIS_H, 0x2000)) {
		rbx_fail("%s: out of memory", g->set);
		un_exit();
		return -1;
	}
	s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1);
	if (!s_pri) {
		rbx_fail("%s: out of memory", g->set);
		un_exit();
		return -1;
	}
	if (s_m == M_ZEROPNT2) {
		eepser_init(&s_eeprom, EEPSER_93CXX, 128, 8, CPU_CLOCK);
		eepser_nv_load(&s_eeprom, g->set);
	}
	m68k_init();
	m68k_set_cpu_type(s_m == M_ZEROPNT2 ? M68K_CPU_TYPE_68EC020 : M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);   // (MAME's MULU / DIVU times: the demo's random numbers depend on the main loop's speed)
	un_reset();
	return 0;
}

static int un_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "unico", &b, (uint32_t)offsetof(struct un_state, state_end));
	rc |= rbx_state_io(ctx, "oki", &s_oki[0], (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_state_io(ctx, "okibank", &s_oki[0].bank, sizeof(s_oki[0].bank));
	rc |= rbx_state_io(ctx, "oki2", &s_oki[1], (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	if (s_m == M_ZEROPNT2)
		rc |= eepser_state(&s_eeprom, ctx, load, "eeprom");
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int un_save(void *ctx) { return un_state(ctx, 0); }
static int un_load(void *ctx) { return un_state(ctx, 1); }

const rbx_driver rbx_drv_unico = { "Unico", un_init, un_exit, un_reset, un_frame, un_save, un_load, un_supported,
                                   un_render, NULL };
