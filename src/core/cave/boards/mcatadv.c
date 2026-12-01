/*  Face LINDA boards (Magical Cat Adventure, Nostradamus). Ported from MAME src/mame/misc/mcatadv.cpp and
    src/devices/video/tmap038.cpp (BSD-3-Clause, copyright-holders: Paul Priest, David Haywood, Luca Elia).
    A 68000 at 16 MHz; two 038 tilemap chips (one 512x512 layer of 16x16 tiles each, 4 priorities, row-scroll and
    row-select from their line RAM, a colour bank in the third register), sprites of 16x16 blocks straight from a 4 bpp
    ROM (a RAM list of two halves buffered at the vblank), xGRB_555 palette of 4096; a Z80 at 4 MHz with a YM2610
    (8 MHz) and two latches (the 68000's write an NMI). 320x224 of 256 lines at 60 Hz, IRQ 1 at the vblank.
    (Flip screen / cocktail not done: MAME's TODO too.)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 16000000
#define Z80_CLOCK 4000000
#define YM_CLOCK 8000000
#define VIS_W 320
#define VIS_H 224
#define LINES 256
#define FRAME_MHZ 60000

static int s_nost;   // nost's sound map (else mcatadv's)
static uint8_t *s_rom, *s_zrom, *s_spr, *s_bg[2], *s_adpcma;
static uint32_t s_rom_size, s_zrom_size, s_spr_size, s_bg_size[2], s_adpcma_size, s_nbg[2];
static int s_port_p1, s_port_p2, s_port_dsw1, s_port_dsw2;

static struct mcat_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];          // 0x100000-0x10ffff
	uint16_t vram[2][0x1000];      // 0x400000 / 0x500000: 16x16 tiles (0x800 words), line RAM (0x400), scratch
	uint16_t pal[0x1800];          // 0x600000-0x602fff
	uint16_t spr[0x8000];          // 0x700000-0x70ffff (the list: the first 0x4000 words, two halves)
	uint16_t spr_buf[0x4000];      // (buffered_spriteram16)
	uint16_t vregs[2][3];          // the 038s' registers
	uint16_t vid[8], vid_buf[8];   // 0xb00000-0xb0000f and its copy at the vblank
	uint8_t zram[0x2000];
	uint8_t latch, latch2, zbank;
	uint32_t watchdog;             // frames since the watchdog was last fed
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static z80 s_z80;
static const uint8_t *s_zmap[256];
static int s_ym_irq;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct {   // what the render reads (the vblank's copy)
	uint16_t vram[2][0x1000];
	uint16_t vregs[2][3];
	uint16_t vid0, vid1, vid2buf;
	uint16_t spr[0x4000];
	uint16_t pal[0x1000];
} *s_snap;
static uint8_t s_pri[VIS_W * VIS_H];

// ---- the 68000 ----
static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0x200000 && a <= 0x200005) return b.vregs[0][(a - 0x200000) >> 1];
	if (a >= 0x300000 && a <= 0x300005) return b.vregs[1][(a - 0x300000) >> 1];
	if (a == 0x800000) return (uint16_t)rbx_port_read(s_port_p1);
	if (a == 0x800002) return (uint16_t)rbx_port_read(s_port_p2);
	if (a == 0xa00000) return (uint16_t)rbx_port_read(s_port_dsw1);
	if (a == 0xa00002) return (uint16_t)rbx_port_read(s_port_dsw2);
	if (a >= 0xb00000 && a <= 0xb0000f) return b.vid[(a - 0xb00000) >> 1];
	if (a == 0xb0001e) {   // mcatadv_wd_r (feeds the watchdog)
		b.watchdog = 0;
		return 0x0c00;
	}
	if (a == 0xc00000) return (uint16_t)(0xff00 | b.latch2);   // (soundlatch2 on the low byte)
	return 0xffff;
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
	if (a >= 0x200000 && a <= 0x200005) COMBINE(b.vregs[0][(a - 0x200000) >> 1]);
	else if (a >= 0x300000 && a <= 0x300005) COMBINE(b.vregs[1][(a - 0x300000) >> 1]);
	else if (a >= 0xb00000 && a <= 0xb0000f) COMBINE(b.vid[(a - 0xb00000) >> 1]);
	else if (a == 0xb00018) b.watchdog = 0;   // (nost's watchdog)
	else if (a == 0xc00000 && (mask & 0xff)) {   // soundlatch: the Z80's NMI
		b.latch = (uint8_t)v;
		z80_gen_nmi(&s_z80);
	}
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
	// nost: 0x8000-0xbfff the bank; mcatadv: 0x4000-0xbfff from the bank's start (entries of 0x4000)
	const int p0 = s_nost ? 0x80 : 0x40;
	for (int p = p0; p < 0xc0; p++) {
		const uint32_t o = (uint32_t)b.zbank * 0x4000 + (uint32_t)(p - p0) * 256;
		s_zmap[p] = o + 256 <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (!s_nost && a >= 0xe000 && a <= 0xe003)
		return rbx_ym_read(0, a & 3);
	return 0xff;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xe000)
		b.zram[a - 0xc000] = v;
	else if (!s_nost && a >= 0xe000 && a <= 0xe003)
		rbx_ym_write(0, a & 3, v);
	else if (!s_nost && a == 0xf000) {
		b.zbank = v;
		z_bank();
	}
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	if (s_nost && port >= 0x04 && port <= 0x07)
		return rbx_ym_read(0, port & 3);
	if (port == 0x80)
		return b.latch;
	return 0xff;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (s_nost && port <= 0x03)
		rbx_ym_write(0, port & 3, v);
	else if (s_nost && port == 0x40) {
		b.zbank = v;
		z_bank();
	} else if (port == 0x80)
		b.latch2 = v;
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
	const int rom_end = s_nost ? 0x80 : 0x40;
	for (int p = 0; p < rom_end && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (int p = 0xc0; p < 0xe0; p++)
		s_zmap[p] = b.zram + (p - 0xc0) * 256;
	z_bank();
}

// ---- drawing ----
// gfx_8x8x4_packed_msb: 32 bytes a tile, the left pixel in the high nibble
static inline uint8_t bgpix(int layer, uint32_t code, int x, int y)
{
	const uint8_t v = s_bg[layer][code * 32 + (uint32_t)y * 4 + (uint32_t)(x >> 1)];
	return (x & 1) ? (v & 15) : (v >> 4);
}

// draw_tilemap_part for one line: the tiles of category (i | 8); the priority bitmap ORs in (i | 8)
static void draw_line(int layer, int i, int y, uint16_t *d, uint8_t *pp)
{
	const uint16_t *vr = s_snap->vregs[layer];
	if ((vr[2] >> 4) & 1)   // (layer disabled)
		return;
	if (!s_nbg[layer])
		return;
	const uint16_t *vram = s_snap->vram[layer], *line = s_snap->vram[layer] + 0x800;
	int scrollx = (vr[0] & 0x1ff) - 0x194;
	int scrolly = (vr[1] & 0x1ff) - 0x1df;
	if ((vr[1] >> 14) & 1)   // row-select
		scrolly = line[((y + scrolly) & 0x1ff) * 2 + 1] - y;
	if ((vr[0] >> 14) & 1)   // row-scroll
		scrollx += line[((y + scrolly) & 0x1ff) * 2 + 0];
	const int ty = (y + scrolly) & 511;
	const uint32_t bank = (uint32_t)(vr[2] & 0xf) * 0x40;
	for (int x = 0; x < VIS_W;) {
		const int tx = (x + scrollx) & 511;
		int n = 8 - (tx & 7);
		if (n > VIS_W - x)
			n = VIS_W - x;
		const uint32_t idx = (uint32_t)(ty >> 4) * 32 + (uint32_t)(tx >> 4);
		const uint32_t tile = (uint32_t)vram[idx * 2] << 16 | vram[idx * 2 + 1];
		if ((int)(tile >> 30) == i) {
			uint32_t code = (tile & 0xffff) * 4;
			code ^= (uint32_t)(tx >> 3) & 1;
			code ^= ((uint32_t)(ty >> 3) & 1) * 2;
			code = rbx_wrap(code, s_nbg[layer]);
			const uint32_t color = (((tile >> 24) & 0x3f) + bank) % 0x200;
			for (int k = 0, px = tx & 7; k < n; k++, px++) {
				const uint8_t pen = bgpix(layer, code, px, ty & 7);
				if (pen) {
					d[x + k] = (uint16_t)((color * 16 + pen) & 0xfff);
					pp[x + k] |= (uint8_t)(i | 8);
				}
			}
		}
		x += n;
	}
}

static void draw_sprites(int y0, int y1)
{
	const uint16_t *list = s_snap->spr;
	int src = 0x2000 - 4, fin = 0;   // (the first half's words)
	if (s_snap->vid2buf == 0x0001) {  // (double buffered: the second half)
		src += 0x2000;
		fin += 0x2000;
	}
	const int global_x = (int)s_snap->vid0 - 0x184, global_y = (int)s_snap->vid1 - 0x1f1;
	const uint32_t sprmask = s_spr_size - 1;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (; src >= fin; src -= 4) {
		const uint16_t *s = list + src;
		if (s[3] == s[0])   // ('hack' don't draw sprites while it's testing the RAM)
			continue;
		const uint32_t pen = (s[0] & 0x3f00u) >> 8;
		const uint8_t pri = (uint8_t)(0x8 | ((s[0] & 0xc000) >> 14));
		int x = s[2] & 0x3ff, y = s[3] & 0x3ff;
		if (x & 0x200) x -= 0x400;
		if (y & 0x200) y -= 0x400;
		const int flipy = (s[0] >> 6) & 1, flipx = (s[0] >> 7) & 1;
		const int height = ((s[3] & 0xf000) >> 12) * 16, width = ((s[2] & 0xf000) >> 12) * 16;
		if (!height || !width)
			continue;
		const int top = y - global_y;
		if (top + height <= y0 || top >= y1)
			continue;
		const uint32_t base = (uint32_t)s[1] * 256;
		for (int r = 0; r < height; r++) {   // (data row r: on the screen row flipy ? height-1-r : r)
			const int dy = top + (flipy ? height - 1 - r : r);
			if (dy < y0 || dy >= y1)
				continue;
			uint16_t *d = bm + dy * pitch;
			uint8_t *pp = s_pri + dy * VIS_W;
			uint32_t off = base + (uint32_t)r * (uint32_t)width;
			for (int c = 0; c < width; c++, off++) {
				const int dx = x + (flipx ? width - 1 - c : c) - global_x;
				if (dx < 0 || dx >= VIS_W || (pp[dx] & 0x10))
					continue;
				uint8_t pix = s_spr[(off / 2) & sprmask];
				if (off & 1)
					pix >>= 4;
				pix &= 15;
				if (pix) {
					if (pp[dx] < pri)
						d[dx] = (uint16_t)(pix + (pen << 4));
					pp[dx] |= 0x10;
				}
			}
		}
	}
}

#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = y0; y < y1; y++) {
		uint16_t *d = bm + y * pitch;
		uint8_t *pp = s_pri + y * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = 0x3f0;
		memset(pp, 0, VIS_W);
		for (int i = 0; i <= 3; i++) {
			draw_line(0, i, y, d, pp);
			draw_line(1, i, y, d, pp);
		}
	}
	draw_sprites(y0, y1);
}

static void mc_render(void)
{
	for (int i = 0; i < 0x1000; i++) {   // xGRB_555
		const uint16_t c = s_snap->pal[i];
		const int g = (c >> 10) & 31, r = (c >> 5) & 31, bb = c & 31;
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

static int mc_render_help(int helper)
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

// the vblank: the screen drawn (before the copies), the sprite list and the video registers buffered, IRQ 1
static void vblank(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->vregs, b.vregs, sizeof(b.vregs));
	s_snap->vid0 = b.vid[0];
	s_snap->vid1 = b.vid[1];
	s_snap->vid2buf = b.vid_buf[2];
	memcpy(s_snap->spr, b.spr_buf, sizeof(b.spr_buf));
	memcpy(s_snap->pal, b.pal, sizeof(s_snap->pal));
	rbx_video_frame_done();
	memcpy(b.spr_buf, b.spr, sizeof(b.spr_buf));
	memcpy(b.vid_buf, b.vid, sizeof(b.vid));
	m68k_bus_hold_irq(1);
}

static void mc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H)
			vblank();
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		const int zc = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
	// the watchdog (3 s, "a guess"): a soft reset, the RAM kept (the games write a mark in RAM and wait for it at start)
	if (++b.watchdog >= 180) {
		b.watchdog = 0;
		s_ym_irq = 0;
		b.zbank = 1;
		z_map();
		z_start();
		rbx_ym_reset(0);
		m68k_bus_irq_reset();
		m68k_pulse_reset();
	}
}

static void mc_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	b.zbank = 1;   // (machine_start: the bank's entry 1)
	s_ym_irq = 0;
	z_map();
	z_start();
	rbx_ym_reset(0);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void mc_exit(void)
{
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);   // (last: the render thread and the saves are done with it)
	s_bp = NULL;
}

static int mc_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct mcat_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_nost = !strcmp(g->machine, "nost");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("soundcpu", &s_zrom_size);
	s_spr = rbx_region("sprdata", &s_spr_size);
	s_bg[0] = rbx_region("bg0", &s_bg_size[0]);
	s_bg[1] = rbx_region("bg1", &s_bg_size[1]);
	s_adpcma = rbx_region("ymsnd:adpcma", &s_adpcma_size);
	if (!s_rom || !s_zrom || !s_spr || !s_bg[0] || !s_bg[1] || !s_adpcma || (s_spr_size & (s_spr_size - 1))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_nbg[0] = s_bg_size[0] / 32;
	s_nbg[1] = s_bg_size[1] / 32;
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&b, 0, sizeof(b));
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	m68k_bus_map(0, 0x0fffff, s_rom, s_rom_size < 0x100000 ? s_rom_size : 0x100000, 1, 0);
	m68k_bus_map(0x100000, 0x10ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x400000, 0x401fff, b.vram[0], sizeof(b.vram[0]), 1, 1);
	m68k_bus_map(0x500000, 0x501fff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	m68k_bus_map(0x600000, 0x602fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x700000, 0x70ffff, b.spr, sizeof(b.spr), 1, 1);
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_snap = calloc(1, sizeof(*s_snap));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2610;
	yc.clock = YM_CLOCK;
	yc.adpcma = s_adpcma;
	yc.adpcma_size = s_adpcma_size;
	yc.adpcmb = s_adpcma;   // (no delta-T region: the ADPCM-A one)
	yc.adpcmb_size = s_adpcma_size;
	yc.gain[0] = s_nost ? 154 : 256;   // routes: SSG 1.0 (nost 0.6), FM 0.5 / 0.5
	yc.gain[1] = yc.gain[2] = 128;
	yc.irq = ym_irq;
	if (!s_snap || rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		mc_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x1000)) {
		rbx_fail("%s: out of memory", g->set);
		mc_exit();
		return -1;
	}
	mc_reset();
	return 0;
}

static int mc_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "mcat", &b, (uint32_t)offsetof(__typeof__(b), state_end));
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
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int mc_save(void *ctx) { return mc_state(ctx, 0); }
static int mc_load(void *ctx) { return mc_state(ctx, 1); }
static int mc_supported(const char *machine) { return !strcmp(machine, "mcatadv") || !strcmp(machine, "nost"); }

const rbx_driver rbx_drv_mcatadv = { "Face LINDA", mc_init, mc_exit, mc_reset, mc_frame, mc_save, mc_load,
                                     mc_supported, mc_render, mc_render_help };
