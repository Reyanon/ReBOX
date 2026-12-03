/*  Kaneko's Fast Freddie / Jump Coaster hardware (Fly-Boy, Fast Freddie, Red Robin, Jump Coaster, Boggy '84, Imago).
    Ported from MAME 0.289 src/mame/galaxian/fastfred.cpp, fastfred.h, fastfred_v.cpp (BSD-3-Clause, copyright-holders:
    Zsolt Vasvari) and galaxold_v.cpp's star field (Imago; BSD-3-Clause, copyright-holders: Nicola Salmoria).
    A Z80 at 3.072 MHz (NMI at vblank, masked by the LS259 latch), a sound Z80 at 3.072 MHz with two AY-3-8910s (its NMI
    4 times a frame, masked; Jump Coaster / Boggy '84: no sound CPU, one AY on the main CPU). Video: a 32 x 32 tilemap of
    8x8 3 bpp characters with a scroll and a colour a column, character / colour banks, eight 16x16 3 bpp sprites, a
    background colour register; a 3 x 4-bit PROM palette. Imago: a web layer (1 bpp), the galaxold stars, a front layer
    and the sprites copied by DMA from the ROM. The protection reads are MAME's (PC checks).
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the watchdog, the coin counters.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CLOCK 3072000
#define AY_CLOCK 1536000
#define FPS_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224
#define NPENS 322

enum { M_FASTFRED, M_JUMPCOAS, M_IMAGO };
enum { P_FASTFRED, P_FLYBOY, P_JUMPCOAS, P_BOGGY84, P_NONE };
static int s_map, s_prot, s_hwtype;
static uint8_t *s_rom, *s_srom, *s_gfx2;
static uint32_t s_rom_size, s_srom_size, s_gfx2_size;
static rbx_gfx s_chr, s_spr, s_fg, s_web;
static uint32_t s_pens[NPENS];
static int s_port_buttons, s_port_joys, s_port_dsw, s_port_dsw2;
static ay8910_t s_ay[2];
static z80 s_main, s_sub;
static int32_t s_mix[2048];
static int s_mix_n;
#define NSTARS 256
static struct { uint16_t x; uint8_t y, color; } s_star[NSTARS];
static int s_nstars;

static struct fastfred_state {
	uint8_t ram[0x800], vram[0x400], attr[0x40], spr[0x20], ram2[0x3a0], sram[0x400];
	uint8_t fgvram[0x400], ram3[0x400], dmaram[0x800], isprites[0x1800];
	uint8_t bgcolor, latch, soundlatch, snd_nmi_mask, isprite_bank;
	uint16_t isprite_addr;
	int main_irq, snd_irq;
	uint32_t star_scroll;
	uint64_t frac_m, frac_s, ay_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x400], attr[0x40], spr[0x20], fgvram[0x400], isprites[0x1800], bgcolor, latch;
	uint32_t star_scroll;
} *s_snap;

#define L_NMI(l) (((l) >> 1) & 1)
#define L_FLIPX(l) (((l) >> 6) & 1)
#define L_FLIPY(l) (((l) >> 7) & 1)

// ---- the main CPU ----
static uint8_t prot_read(uint16_t a)
{
	const uint16_t pc = s_main.pc;
	switch (s_prot) {
	case P_FASTFRED:
		switch (pc) {
		case 0x03c0: return 0x9d; case 0x03e6: return 0x9f; case 0x0407: return 0x00; case 0x0446: return 0x94;
		case 0x049f: return 0x01; case 0x04b1: return 0x00; case 0x0dd2: return 0x00; case 0x0de4: return 0x20;
		case 0x122b: return 0x10; case 0x123d: return 0x00; case 0x1a83: return 0x10; case 0x1a93: return 0x00;
		case 0x1b26: return 0x00; case 0x1b37: return 0x80; case 0x2491: return 0x10; case 0x24a2: return 0x00;
		case 0x46ce: return 0x20; case 0x46df: return 0x00; case 0x7b18: return 0x01; case 0x7b29: return 0x00;
		case 0x7b47: return 0x00; case 0x7b58: return 0x20;
		}
		return 0x00;
	case P_FLYBOY:
		if (a >= 0xc085 && a <= 0xc099)   // (flyboy_custom1_io_r)
			switch (pc) {
			case 0x049d: return 0xad;
			case 0x04b9: case 0x0563: return 0x03;
			case 0x069b: return 0x69;
			case 0x076b: return 0xbb;
			case 0x0852: return 0xd9;
			case 0x09d5: case 0x0a83: return 0xa4;
			default: return 0x00;
			}
		switch (pc) {   // (flyboy_custom2_io_r)
		case 0x0395: return 0xf7;
		case 0x03f5: case 0x043d: case 0x0471: case 0x1031: return 0x01;
		case 0x1068: return 0x04;
		case 0x1093: return 0x20;
		case 0x10bd: return 0x80;
		default: return 0x00;
		}
	case P_JUMPCOAS: return a - 0xc800 == 0x100 ? 0x63 : 0x00;
	case P_BOGGY84: return a - 0xc800 == 0x100 ? 0x6a : 0x00;
	}
	return 0;
}

static int prot_range(uint16_t a)
{
	if (s_prot == P_NONE)
		return 0;
	if (s_prot == P_FLYBOY)
		return (a >= 0xc085 && a <= 0xc099) || (a >= 0xc8fb && a <= 0xc900);
	return a >= 0xc800 && a < 0xd000;
}

static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (prot_range(a))
		return prot_read(a);
	if (a >= 0xc000 && a < 0xc800) return b.ram[a - 0xc000];
	switch (s_map) {
	case M_FASTFRED:
		if (a < 0xc000) return a < s_rom_size ? s_rom[a] : 0;
		if (a >= 0xd000 && a < 0xd800) return b.vram[a & 0x3ff];
		if (a >= 0xd800 && a < 0xd840) return b.attr[a - 0xd800];
		if (a >= 0xd840 && a < 0xd860) return b.spr[a - 0xd840];
		if (a >= 0xd860 && a < 0xdc00) return b.ram2[a - 0xd860];
		if (a == 0xe000) return (uint8_t)rbx_port_read(s_port_buttons);
		if (a == 0xe800) return (uint8_t)rbx_port_read(s_port_joys);
		if ((a & 0xf800) == 0xf000) return a == 0xf000 ? (uint8_t)rbx_port_read(s_port_dsw) : 0;
		return 0;
	case M_JUMPCOAS:
		if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0;
		if (a >= 0xd000 && a < 0xd040) return b.attr[a - 0xd000];
		if (a >= 0xd040 && a < 0xd060) return b.spr[a - 0xd040];
		if (a >= 0xd060 && a < 0xd400) return b.ram2[a - 0xd060];
		if (a >= 0xd800 && a < 0xe000) return b.vram[a & 0x3ff];
		switch (a) {
		case 0xe800: return (uint8_t)rbx_port_read(s_port_dsw);
		case 0xe801: return (uint8_t)rbx_port_read(s_port_dsw2);
		case 0xe802: return (uint8_t)rbx_port_read(s_port_buttons);
		case 0xe803: return (uint8_t)rbx_port_read(s_port_joys);
		}
		return 0;
	default:   // M_IMAGO
		if (a < 0x1000 || (a >= 0x2000 && a < 0x7000)) return a < s_rom_size ? s_rom[a] : 0;
		if (a >= 0x1000 && a < 0x2000) {   // (imago_sprites_offset_r: the DMA's source address)
			b.isprite_addr = (uint16_t)(a - 0x1000);
			return 0xff;
		}
		if (a >= 0xb000 && a < 0xb400) return b.ram3[a - 0xb000];
		if (a >= 0xb800 && a < 0xc000) return b.dmaram[a - 0xb800];
		if (a >= 0xc800 && a < 0xcc00) return b.fgvram[a - 0xc800];
		if (a >= 0xd000 && a < 0xd400) return b.vram[a - 0xd000];
		if (a >= 0xd800 && a < 0xd840) return b.attr[a - 0xd800];
		if (a >= 0xd840 && a < 0xd860) return b.spr[a - 0xd840];
		if (a >= 0xd860 && a < 0xd900) return b.ram2[a - 0xd860];
		if (a == 0xe000) return (uint8_t)rbx_port_read(s_port_buttons);
		if (a == 0xe800) return (uint8_t)rbx_port_read(s_port_joys);
		if (a == 0xf000) return (uint8_t)rbx_port_read(s_port_dsw);
		return 0;
	}
}

static void latch_w(int bit, uint8_t v)
{
	b.latch = (uint8_t)((b.latch & ~(1 << bit)) | ((v & 1) << bit));
	if (s_map == M_IMAGO && bit == 4)   // (imago_dma_irq_w)
		b.main_irq = v & 1;
}

static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (prot_range(a) && s_prot != P_FLYBOY)   // (nop_write)
		return;
	if (a >= 0xc000 && a < 0xc800) { b.ram[a - 0xc000] = v; return; }
	switch (s_map) {
	case M_FASTFRED:
		if (a >= 0xd000 && a < 0xd800) b.vram[a & 0x3ff] = v;
		else if (a >= 0xd800 && a < 0xd840) b.attr[a - 0xd800] = v;
		else if (a >= 0xd840 && a < 0xd860) b.spr[a - 0xd840] = v;
		else if (a >= 0xd860 && a < 0xdc00) b.ram2[a - 0xd860] = v;
		else if (a == 0xe000) b.bgcolor = v;
		else if ((a & 0xf800) == 0xf000) latch_w(a & 7, v);
		else if ((a & 0xf800) == 0xf800) b.soundlatch = v;
		break;
	case M_JUMPCOAS:
		if (a >= 0xd000 && a < 0xd040) b.attr[a - 0xd000] = v;
		else if (a >= 0xd040 && a < 0xd060) b.spr[a - 0xd040] = v;
		else if (a >= 0xd060 && a < 0xd400) b.ram2[a - 0xd060] = v;
		else if (a >= 0xd800 && a < 0xe000) b.vram[a & 0x3ff] = v;
		else if (a == 0xe000) b.bgcolor = v;
		else if ((a & 0xf800) == 0xf000) latch_w(a & 7, v);
		else if (a == 0xf800 || a == 0xf801) ay8910_write(&s_ay[0], a & 1, v);
		break;
	default:   // M_IMAGO
		if (a >= 0xb000 && a < 0xb400) b.ram3[a - 0xb000] = v;
		else if (a >= 0xb800 && a < 0xc000) {   // (imago_sprites_dma_w: three planes from the ROM)
			const uint32_t o = a - 0xb800;
			b.dmaram[o] = v;
			for (int k = 0; k < 3; k++) {
				const uint32_t src = b.isprite_addr + 0x2000u * (uint32_t)k + b.isprite_bank * 0x1000u;
				b.isprites[o + 0x800u * (uint32_t)k] = src < s_gfx2_size ? s_gfx2[src] : 0;
			}
		}
		else if (a >= 0xc800 && a < 0xcc00) b.fgvram[a - 0xc800] = v;
		else if (a >= 0xd000 && a < 0xd400) b.vram[a - 0xd000] = v;
		else if (a >= 0xd800 && a < 0xd840) b.attr[a - 0xd800] = v;
		else if (a >= 0xd840 && a < 0xd860) b.spr[a - 0xd840] = v;
		else if (a >= 0xd860 && a < 0xd900) b.ram2[a - 0xd860] = v;
		else if ((a & 0xfc00) == 0xf000) latch_w(a & 7, v);
		else if (a == 0xf401) b.isprite_bank = (uint8_t)((v & 2) >> 1);
		else if (a == 0xf800) b.soundlatch = v;
		break;
	}
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_srom_size ? s_srom[a] : 0;
	if (a < 0x2400) return b.sram[a - 0x2000];
	if (a == 0x3000) return b.soundlatch;
	return 0;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x2400) b.sram[a - 0x2000] = v;
	else if (a == 0x3000) b.snd_nmi_mask = v & 1;
	else if (a == 0x5000 || a == 0x5001) ay8910_write(&s_ay[0], a & 1, v);
	else if (a == 0x6000 || a == 0x6001) ay8910_write(&s_ay[1], a & 1, v);
}

// ---- video ----
static inline uint8_t gpix(const rbx_gfx *g, uint32_t code, int x, int y)
{
	return g->pix[rbx_wrap(code, g->count) * 64 + (uint32_t)(y * 8 + x)];
}

static void ff_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint8_t l = s_snap->latch;
	const int fx = L_FLIPX(l), fy = L_FLIPY(l);
	const int imago = s_map == M_IMAGO;
	const uint16_t charbank = imago ? (uint16_t)(((l >> 5) & 1) * 0x100) : (uint16_t)(((l >> 4) & 1) << 8 | ((l >> 5) & 1) << 9);
	const uint8_t colorbank = imago ? (uint8_t)((l >> 2 & 1) << 3 | (l >> 3 & 1) << 4)
	                                : (uint8_t)((l >> 2 & 1) << 3 | (l >> 3 & 1) << 4);
	for (int y = 0; y < VIS_H; y++) {
		const int sy = VIS_Y0 + y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fx ? 255 - x : x;
			uint16_t pen;
			if (imago) {   // the web (1 bpp, opaque, colours 0x140 / 0x141)
				const int wy = fy ? 255 - sy : sy;
				const uint32_t t = (uint32_t)((wy >> 3) * 32 + (lx >> 3)) & 0x1ff;
				pen = (uint16_t)(0x140 + gpix(&s_web, t, lx & 7, wy & 7));
			} else
				pen = s_snap->bgcolor;
			d[x] = pen;
		}
	}
	if (imago) {   // galaxold_draw_stars (the star field scrolling a frame a step; not flipped)
		const uint32_t scroll = s_snap->star_scroll;
		for (int i = 0; i < s_nstars; i++) {
			const int sx = s_star[i].x;
			const int x = (int)(((uint32_t)sx + scroll) & 0x1ff) >> 1;
			const int yy = (int)((s_star[i].y + ((scroll + (uint32_t)sx) >> 9)) & 0xff);
			if (!((yy & 1) ^ ((x >> 3) & 1)))
				continue;
			if (yy >= VIS_Y0 && yy < VIS_Y0 + VIS_H)
				bm[(yy - VIS_Y0) * pitch + x] = (uint16_t)(256 + s_star[i].color);
		}
	}
	for (int y = 0; y < VIS_H; y++) {   // the tilemap: a scroll and a colour a column
		const int sy = VIS_Y0 + y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fx ? 255 - x : x;
			const int col = lx >> 3, s = s_snap->attr[col * 2];
			const int ty = fy ? (255 - sy + s) & 255 : (sy + s) & 255;
			const uint32_t code = charbank | s_snap->vram[(ty >> 3) * 32 + col];
			const uint8_t p = gpix(&s_chr, code, lx & 7, ty & 7);
			if (p)
				d[x] = (uint16_t)((colorbank | (s_snap->attr[col * 2 + 1] & 7)) * 8 + p);
		}
	}
	static uint8_t ipix[64 * 256];
	if (imago) {   // (imago_spritelayout from the DMA RAM: planes 0x1000, 0x800, 0)
		static const uint32_t po[3] = { 0x800 * 8 * 2, 0x800 * 8, 0 };
		for (int t = 0; t < 64; t++)
			for (int yy = 0; yy < 16; yy++)
				for (int xx = 0; xx < 16; xx++) {
					const uint32_t o = (uint32_t)t * 256 + (uint32_t)((xx & 7) + (xx >> 3) * 64 + (yy & 7) * 8 + (yy >> 3) * 128);
					uint8_t v = 0;
					for (int k = 0; k < 3; k++) {
						const uint32_t bit = po[k] + o;
						v = (uint8_t)(v << 1 | ((s_snap->isprites[bit >> 3] >> (7 - (bit & 7))) & 1));
					}
					ipix[t * 256 + yy * 16 + xx] = v;
				}
	}
	const uint8_t *sp_pix = imago ? ipix : s_spr.pix;
	const uint32_t sp_count = imago ? 64 : s_spr.count;
	const int cx0 = fx ? 0 : 16, cx1 = fx ? 240 : 256;
	for (int offs = 0x1c; offs >= 0; offs -= 4) {
		const uint8_t *r = s_snap->spr + offs;
		int sx = r[3], sy = 240 - r[0];
		uint32_t code;
		int flipx, flipy;
		if (s_hwtype == 3) { code = r[1] & 0x3f; flipx = flipy = 0; }
		else if (s_hwtype == 2) { code = r[1] & 0x7f; flipx = 0; flipy = (r[1] & 0x80) != 0; }
		else if (s_hwtype == 1) { code = r[1] & 0x7f; flipx = 0; flipy = !(r[1] & 0x80); }
		else { code = (r[1] & 0x3f) | 0x40; flipx = !(r[1] & 0x40); flipy = (r[1] & 0x80) != 0; }
		sy &= 0xff;
		if (fx) { sx = 240 - sx; flipx = !flipx; }
		if (fy) { sy = 240 - sy; flipy = !flipy; }
		sx &= 0xff;
		sy &= 0xff;
		const uint8_t *t = sp_pix + rbx_wrap(code, sp_count) * 256;
		const uint16_t cb = (uint16_t)((colorbank | (r[2] & 7)) * 8);
		for (int yy = 0; yy < 16; yy++) {
			const int y = sy + yy - VIS_Y0;
			if (y < 0 || y >= VIS_H)
				continue;
			const uint8_t *row = t + (flipy ? 15 - yy : yy) * 16;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx;
				const uint8_t p = row[flipx ? 15 - xx : xx];
				if (p && x >= cx0 && x < cx1)
					bm[y * pitch + x] = (uint16_t)(cb + p);
			}
		}
	}
	if (imago)   // the front layer (colour 2)
		for (int y = 0; y < VIS_H; y++) {
			const int sy = VIS_Y0 + y;
			const int ty = fy ? 255 - sy : sy;
			uint16_t *d = bm + y * pitch;
			for (int x = 0; x < 256; x++) {
				const int lx = fx ? 255 - x : x;
				const uint8_t p = gpix(&s_fg, s_snap->fgvram[(ty >> 3) * 32 + (lx >> 3)], lx & 7, ty & 7);
				if (p)
					d[x] = (uint16_t)(2 * 8 + p);
			}
		}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->attr, b.attr, sizeof(b.attr));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->fgvram, b.fgvram, sizeof(b.fgvram));
	memcpy(s_snap->isprites, b.isprites, sizeof(b.isprites));
	s_snap->bgcolor = b.bgcolor;
	s_snap->latch = b.latch;
	s_snap->star_scroll = b.star_scroll;
	rbx_video_frame_done();
}

// ---- frame ----
static void ff_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	const int snd = s_map != M_JUMPCOAS;
	for (int line = 0; line < LINES; line++) {
		if (line == 240) {
			vblank_capture();
			b.star_scroll++;
			if (L_NMI(b.latch))
				z80_gen_nmi(&s_main);
		}
		if (snd && (line & 63) == 0 && b.snd_nmi_mask)   // (sound_timer_irq: 4 a frame)
			z80_gen_nmi(&s_sub);
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&b.frac_m, CLOCK, FPS_MHZ, LINES), &b.main_irq, 0);
		if (snd)
			z80_run(&s_sub, s_sub.cyc + (unsigned long)rbx_line_cycles(&b.frac_s, CLOCK, FPS_MHZ, LINES), &b.snd_irq, 0);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FPS_MHZ, LINES);
		const int n = ay8910_render(&s_ay[0], ac, s_mix + s_mix_n, 2048 - s_mix_n);
		if (snd)
			ay8910_render(&s_ay[1], ac, s_mix + s_mix_n, 2048 - s_mix_n);
		s_mix_n += n;
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_setup(z80 *m, z80 *s)
{
	m->read_byte = main_r;
	m->write_byte = main_w;
	m->port_in = no_in;
	m->port_out = no_out;
	m->userdata = NULL;
	s->read_byte = snd_r;
	s->write_byte = snd_w;
	s->port_in = no_in;
	s->port_out = no_out;
	s->userdata = NULL;
}

static void ff_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_main);
	z80_init(&s_sub);
	cpu_setup(&s_main, &s_sub);
	ay8910_reset(&s_ay[0]);
	ay8910_reset(&s_ay[1]);
	s_mix_n = 0;
}

static int ff_supported(const char *machine)
{
	return !strncmp(machine, "fastfred", 8) || !strncmp(machine, "jumpcoas", 8) || !strncmp(machine, "imago", 5);
}

static void ff_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr);
	rbx_gfx_free(&s_spr);
	rbx_gfx_free(&s_fg);
	rbx_gfx_free(&s_web);
	free(s_snap);
	s_snap = NULL;
}

// compute_resistor_weights(0, 255, -1.0, 4, { 1000, 470, 220, 100 }, w, 470, 0): normalised to 255
static void weights(double *w)
{
	static const int res[4] = { 1000, 470, 220, 100 };
	double sum = 0;
	for (int k = 0; k < 4; k++) {
		double r0 = 1.0 / 470, r1 = 0;
		for (int j = 0; j < 4; j++) {
			if (j == k) r1 += 1.0 / res[j];
			else r0 += 1.0 / res[j];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		w[k] = r0 / (r1 + r0);
		sum += w[k];
	}
	for (int k = 0; k < 4; k++)
		w[k] *= 255.0 / sum;
}

static int ff_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_map = !strncmp(m, "jumpcoas", 8) ? M_JUMPCOAS : !strncmp(m, "imago", 5) ? M_IMAGO : M_FASTFRED;
	const char *in = strchr(m, ':');
	in = in ? in + 1 : "";
	s_prot = !strcmp(in, "fastfred") ? P_FASTFRED : !strcmp(in, "flyboy") ? P_FLYBOY :
	         !strcmp(in, "jumpcoas") || !strcmp(in, "boggy84b") ? P_JUMPCOAS : !strcmp(in, "boggy84") ? P_BOGGY84 : P_NONE;
	s_hwtype = s_map == M_IMAGO ? 3 : (!strcmp(in, "boggy84") || !strcmp(in, "boggy84b")) ? 2 :
	           s_map == M_JUMPCOAS ? 0 : 1;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = s_map != M_JUMPCOAS ? rbx_region("audiocpu", &s_srom_size) : NULL;
	uint32_t g1s = 0, ps = 0, g2s = 0, g3s = 0, g4s = 0;
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *prom = rbx_region("proms", &ps);
	s_gfx2 = s_map != M_JUMPCOAS ? rbx_region("gfx2", &g2s) : NULL;
	s_gfx2_size = g2s;
	const uint8_t *g3 = s_map == M_IMAGO ? rbx_region("gfx3", &g3s) : NULL;
	const uint8_t *g4 = s_map == M_IMAGO ? rbx_region("gfx4", &g4s) : NULL;
	if (!s_rom || !g1 || !prom || ps < 0x300 || (s_map != M_JUMPCOAS && (!s_srom || !s_gfx2)) ||
	    (s_map == M_IMAGO && (!g3 || !g4))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	{   // the palette
		double w[4];
		weights(w);
		memset(s_pens, 0, sizeof(s_pens));
		for (int i = 0; i < 256; i++) {
			int c[3];
			for (int k = 0; k < 3; k++) {
				const uint8_t v = prom[i | k * 0x100];
				double s = 0;
				for (int j = 0; j < 4; j++)
					s += w[j] * ((v >> j) & 1);
				c[k] = (int)(s + 0.5);
			}
			s_pens[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
		}
		static const uint8_t map[4] = { 0x00, 0x88, 0xcc, 0xff };   // (galaxold_init_stars)
		for (int i = 0; i < 64; i++)
			s_pens[256 + i] = (uint32_t)map[i & 3] << 16 | (uint32_t)map[(i >> 2) & 3] << 8 | map[(i >> 4) & 3];
		s_pens[0x140] = 0x500000;   // (the web)
		s_pens[0x141] = 0x000000;
	}
	{   // gfx_8x8x3_planar, spritelayout (RGN_FRAC(1,3) planes), gfx_8x8x1
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sx[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 };
		static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
		const uint32_t f1 = g1s / 3 * 8;
		const uint32_t pc[3] = { 2 * f1, f1, 0 };
		const rbx_gfx_layout lc = { 8, 8, 3, pc, x8, y8, 64 };
		int rc = rbx_gfx_decode(&s_chr, &lc, g1, g1s / 3);
		if (s_map != M_IMAGO) {
			const uint8_t *sg = s_map == M_JUMPCOAS ? g1 : s_gfx2;
			const uint32_t ss = s_map == M_JUMPCOAS ? g1s : g2s;
			const uint32_t f2 = ss / 3 * 8;
			const uint32_t pspr[3] = { 2 * f2, f2, 0 };
			const rbx_gfx_layout ls = { 16, 16, 3, pspr, sx, sy, 256 };
			rc |= rbx_gfx_decode(&s_spr, &ls, sg, ss / 3);
		} else {
			const uint32_t f3 = g3s / 3 * 8;
			const uint32_t p3[3] = { 2 * f3, f3, 0 };
			static const uint32_t p1[1] = { 0 };
			const rbx_gfx_layout l3 = { 8, 8, 3, p3, x8, y8, 64 }, l4 = { 8, 8, 1, p1, x8, y8, 64 };
			rc |= rbx_gfx_decode(&s_fg, &l3, g3, g3s / 3) || rbx_gfx_decode(&s_web, &l4, g4, g4s);
		}
		if (rc) {
			rbx_fail("%s: out of memory", g->set);
			ff_exit();
			return -1;
		}
	}
	if (s_map == M_IMAGO) {   // (galaxold_init_stars)
		uint32_t gen = 0;
		s_nstars = 0;
		for (int y = 0; y < 256; y++)
			for (int x = 0; x < 512; x++) {
				const uint32_t bit0 = ((~gen >> 16) & 1) ^ ((gen >> 4) & 1);
				gen = (gen << 1) | bit0;
				if (((~gen >> 16) & 1) && (gen & 0xff) == 0xff) {
					const int color = (int)((~(gen >> 8)) & 0x3f);
					if (color && s_nstars < NSTARS) {
						s_star[s_nstars].x = (uint16_t)x;
						s_star[s_nstars].y = (uint8_t)y;
						s_star[s_nstars].color = (uint8_t)color;
						s_nstars++;
					}
				}
			}
	}
	s_port_buttons = rbx_port_find("BUTTONS");
	s_port_joys = rbx_port_find("JOYS");
	s_port_dsw = rbx_port_find(s_map == M_JUMPCOAS ? "DSW1" : "DSW");
	s_port_dsw2 = rbx_port_find("DSW2");
	for (int i = 0; i < 2; i++)   // (0.25 each; Jump Coaster's one at 1.0)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, s_map == M_JUMPCOAS ? 256 : 64, 4, 0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(256, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		ff_exit();
		return -1;
	}
	ff_reset();
	return 0;
}

static int ff_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "fastfred", &b, (uint32_t)offsetof(struct fastfred_state, state_end));
	rc |= rbx_state_io(ctx, "ay0", &s_ay[0], ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay1", &s_ay[1], ay8910_state_size());
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		cpu_setup(&m, &s);
		s_main = m;
		s_sub = s;
	}
	return rc ? -1 : 0;
}

static int ff_save(void *ctx) { return ff_state(ctx, 0); }
static int ff_load(void *ctx) { return ff_state(ctx, 1); }

const rbx_driver rbx_drv_fastfred = { "Namco Galaxian", ff_init, ff_exit, ff_reset, ff_frame, ff_save, ff_load,
                                      ff_supported, ff_render, NULL };
