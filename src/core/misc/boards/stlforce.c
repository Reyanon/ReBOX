/*  Electronic Devices hardware: Steel Force, Mortal Race, Twin Brats. Ported from MAME 0.289
    src/mame/edevices/stlforce.cpp and edevices.cpp (the edevices_sforce_device video)
    (BSD-3-Clause, copyright-holders: David Haywood, Pierpaolo Prazzoli).
    A 68000 at 15 MHz (Twin Brats 14.7456 MHz, IRQ 4 held at vblank), an OKI M6295 at 32 MHz / 32 (Mortal Race
    32.22 MHz / 32, Twin Brats 30 MHz / 32 with 0x20000 banks over the upper half), a 93C46 EEPROM. Video: three
    1024x256 tilemaps of 16x16 tiles (back opaque, low and high middle pen 0 clear, each with optional row scroll)
    and a 512x256 text layer of 8x8, all 4bpp, under 16x16 sprites (columns of up to 16) with four priority levels
    against the layers (priority bitmap as MAME: back 1, middles 2 / 4, text 0x10). The sprite list is a copy made
    by every other write of the command register. 2048 colours xBGR 555. 58 Hz, 256 lines, vblank 2500 us.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"
#include "../../machine/eeprom93c46.h"
#include "../../video/gfxlayout.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define VIS_H 240
#define VBL_END 21        // (vblank_time 2500 us = 37 lines from line 240)
#define FRAME_MHZ 58000

enum { M_STLFORCE, M_MORTALR, M_TWINBRAT };
static int s_m;
static int s_vx0, s_vis_w, s_sprx;
static uint32_t s_cpu_hz;
static uint8_t *s_rom, *s_oki_rom;
static uint32_t s_rom_size, s_oki_size;
static rbx_gfx s_gspr, s_gtx, s_gmh, s_gml, s_gbg;
static okim6295_t s_oki;
static eeprom93c46_t s_eeprom;
static char s_nv_path[256];
static int s_port_in, s_port_sys;
static uint8_t *s_pri;

static struct sf_state {
	uint16_t ram[0x10000];    // 100000-11ffff (video RAMs, palette, sprites and work RAM)
	uint16_t ram2[0x8000];    // 120000-12ffff (mortalr)
	uint16_t spr_buf[0x400];
	uint8_t which, okibank;
	int line;
	uint64_t cpu_frac, snd_frac;
} *t;

// offsets in t->ram (words)
#define O_BG 0x0000
#define O_MLOW 0x0400
#define O_MHIGH 0x0800
#define O_TX 0x0c00
#define O_BGS 0x1800
#define O_MLS 0x1a00
#define O_MHS 0x1c00
#define O_ATTR 0x1e00
#define O_PAL 0x2000
#define O_SPR 0x4000

static struct { uint16_t vram[0x2000], pal[0x800], spr[0x400]; } *s_snap;

// ---- bus ----
static uint8_t oki_rd(void *u, uint32_t a)
{
	(void)u;
	if (a >= 0x20000)
		a = (uint32_t)t->okibank * 0x20000 + (a & 0x1ffff);
	return a < s_oki_size ? s_oki_rom[a] : 0;
}

static uint16_t main_read16(uint32_t a)
{
	a &= 0xfffffe;
	switch (a) {
	case 0x400000: return (uint16_t)rbx_port_read(s_port_in);
	case 0x400002: {
		const int vbl = t->line >= VIS_H || t->line < VBL_END;
		rbx_port_custom(s_port_sys, 0x50, (vbl ? 0x10 : 0) | (eeprom_do(&s_eeprom) ? 0x40 : 0));
		return (uint16_t)rbx_port_read(s_port_sys);
	}
	case 0x410000: return 0xff00 | oki_read(&s_oki);
	default: return 0xffff;
	}
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void sprites_commands_w(uint16_t data)
{
	if (t->which) {
		switch (data & 0xf) {
		case 0:
			memset(t->spr_buf, 0, sizeof(t->spr_buf));
			t->which = 0;
			break;
		case 0xd:
			break;
		default:
			memcpy(t->spr_buf, t->ram + O_SPR, sizeof(t->spr_buf));
			break;
		}
	}
	t->which ^= 1;
}

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	switch (a) {
	case 0x400010:
		if (mask & 0xff)   // (eeprom_w: DI bit 0, CS bit 1, CLK bit 2)
			eeprom_write_lines(&s_eeprom, (v >> 1) & 1, (v >> 2) & 1, v & 1);
		break;
	case 0x400012:
		if (s_m == M_TWINBRAT && (mask & 0xff00))
			t->okibank = (v >> 8) & 3;
		break;
	case 0x40001e: sprites_commands_w(v); break;
	case 0x410000:
		if (mask & 0xff) oki_write(&s_oki, (uint8_t)v);
		break;
	default: break;
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static void draw_layer16(uint16_t *bm, int pitch, const rbx_gfx *g, const uint16_t *vram, const uint16_t *rs,
                         int rowscroll, int xadd, int sy, int cbase, int opaque, uint8_t pcode)
{
	// (a tile's row at a time: the tile looked up once and its code wrapped without a divide, ADR-462)
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + sy) & 255;
		const int sx = (rowscroll ? rs[ty] : rs[0]) + xadd;
		uint16_t *d = bm + y * pitch;
		uint8_t *p = s_pri + y * pitch;
		const uint16_t *col = vram + (ty >> 4);
		const int py = (ty & 15) * 16;
		int x = 0, tx = (s_vx0 + sx) & 1023;
		while (x < s_vis_w) {
			const uint16_t v = col[(tx >> 4) * 16];
			const uint32_t code = rbx_wrap(v & 0x1fffu, g->count);
			const int px0 = tx & 15;
			int n = 16 - px0;
			if (n > s_vis_w - x)
				n = s_vis_w - x;
			const uint8_t *src = g->pix + (size_t)code * 256 + py + px0;
			const uint16_t cb = (uint16_t)(cbase + (v >> 13) * 16);
			if (opaque) {
				for (int k = 0; k < n; k++) {
					d[x + k] = (uint16_t)(cb + src[k]);
					p[x + k] |= pcode;
				}
			} else if (!g->used || g->used[code]) {
				for (int k = 0; k < n; k++)
					if (src[k]) {
						d[x + k] = (uint16_t)(cb + src[k]);
						p[x + k] |= pcode;
					}
			}
			x += n;
			tx = (tx + n) & 1023;
		}
	}
}

static void sf_render(void)
{
	for (int i = 0; i < 0x800; i++) {   // xBGR_555
		const unsigned c = s_snap->pal[i], r = c & 31, g = (c >> 5) & 31, b = (c >> 10) & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint16_t *v = s_snap->vram, *attr = v + (O_ATTR - O_BG);
	for (int y = 0; y < VIS_H; y++) {
		memset(bm + y * pitch, 0, (size_t)s_vis_w * 2);
		memset(s_pri + y * pitch, 0, (size_t)s_vis_w);
	}
	if (attr[5] & 1)
		draw_layer16(bm, pitch, &s_gbg, v + O_BG, v + O_BGS, attr[6] & 1, 18, attr[1] + 1, 0, 1, 0x01);
	if (attr[5] & 2)
		draw_layer16(bm, pitch, &s_gml, v + O_MLOW, v + O_MLS, attr[6] & 4, 17, attr[2] + 1, 128, 0, 0x02);
	if (attr[5] & 4)
		draw_layer16(bm, pitch, &s_gmh, v + O_MHIGH, v + O_MHS, attr[6] & 0x10, 16, attr[3] + 1, 256, 0, 0x04);
	if (attr[5] & 8) {   // text: 64x32 of 8x8
		const int sx = attr[0] + 15, sy = attr[4] + 1;
		const uint16_t *tv = v + O_TX;
		for (int y = 0; y < VIS_H; y++) {
			const int ty = (y + sy) & 255;
			uint16_t *d = bm + y * pitch;
			uint8_t *p = s_pri + y * pitch;
			const uint16_t *row = tv + (ty >> 3) * 64;
			const int py = (ty & 7) * 8;
			int x = 0, tx = (s_vx0 + sx) & 511;
			while (x < s_vis_w) {
				const uint16_t c = row[tx >> 3];
				const uint32_t code = rbx_wrap(c & 0x1fffu, s_gtx.count);
				const int px0 = tx & 7;
				int n = 8 - px0;
				if (n > s_vis_w - x)
					n = s_vis_w - x;
				if (!s_gtx.used || s_gtx.used[code]) {
					const uint8_t *src = s_gtx.pix + (size_t)code * 64 + py + px0;
					const uint16_t cb = (uint16_t)(384 + (c >> 13) * 16);
					for (int k = 0; k < n; k++)
						if (src[k]) {
							d[x + k] = (uint16_t)(cb + src[k]);
							p[x + k] |= 0x10;
						}
				}
				x += n;
				tx = (tx + n) & 511;
			}
		}
	}
	if (attr[5] & 0x10) {   // sprites, from the end of the list
		static const int pris[4] = { 0x02, 0x04, 0x0c, 0x0e };
		for (int i = 0x400 - 4; i >= 0; i -= 4) {
			const uint16_t *s = s_snap->spr + i;
			if (!(s[0] & 0x800))
				continue;
			const int y = 0x1ff - (s[0] & 0x1ff), x = (s[3] & 0x3ff) - s_sprx - s_vx0;
			const int color = s[1] & 15, flipx = (s[1] >> 9) & 1, dy = s[0] >> 12;
			const uint32_t pmask = ~((1u << (pris[(s[1] >> 4) & 3] + 1)) - 1);
			for (int k = 0; k <= dy; k++) {
				const uint32_t code = (uint32_t)(s[2] + k) & 0xffff;
				const int yy = y + k * 16;
				rbx_gfx_prio_transpen(&s_gspr, code, (uint16_t)(1024 + color * 16), flipx, 0, x, yy, bm, s_pri, pitch,
				                      s_vis_w, VIS_H, pmask);
				rbx_gfx_prio_transpen(&s_gspr, code, (uint16_t)(1024 + color * 16), flipx, 0, x - 1024, yy, bm, s_pri,
				                      pitch, s_vis_w, VIS_H, pmask);
				rbx_gfx_prio_transpen(&s_gspr, code, (uint16_t)(1024 + color * 16), flipx, 0, x, yy - 512, bm, s_pri,
				                      pitch, s_vis_w, VIS_H, pmask);
				rbx_gfx_prio_transpen(&s_gspr, code, (uint16_t)(1024 + color * 16), flipx, 0, x - 1024, yy - 512, bm,
				                      s_pri, pitch, s_vis_w, VIS_H, pmask);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->ram, sizeof(s_snap->vram));
	memcpy(s_snap->pal, t->ram + O_PAL, sizeof(s_snap->pal));
	memcpy(s_snap->spr, t->spr_buf, sizeof(s_snap->spr));
	rbx_video_frame_done();
}

static void sound_line(void)
{
	t->snd_frac += (uint64_t)s_oki.rate * 1000;
	const uint64_t den = (uint64_t)FRAME_MHZ * LINES;
	while (t->snd_frac >= den) {
		t->snd_frac -= den;
		rbx_audio_put(oki_sample(&s_oki));
	}
}

// ---- init / frame ----
static void sf_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, sizeof(*t));
	oki_reset(&s_oki);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void sf_exit(void)
{
	rbx_video_wait_idle();
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gtx);
	rbx_gfx_free(&s_gmh);
	rbx_gfx_free(&s_gml);
	rbx_gfx_free(&s_gbg);
	free(s_pri);
	s_pri = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int find_machine(const char *m)
{
	if (!strcmp(m, "stlforce")) return M_STLFORCE;
	if (!strcmp(m, "mortalr")) return M_MORTALR;
	if (!strcmp(m, "twinbrat")) return M_TWINBRAT;
	return -1;
}
static int sf_supported(const char *m) { return find_machine(m) >= 0; }

static int decode16(rbx_gfx *g, const char *region)
{
	// (gfx_8x8x4_col_2x2_group_packed_lsb: 16x16 of four 8x8, left column first)
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	static uint32_t xo[16], yo[16];
	static const uint32_t x8[8] = { 4, 0, 12, 8, 20, 16, 28, 24 };
	for (int i = 0; i < 8; i++) {
		xo[i] = x8[i];
		xo[i + 8] = x8[i] + 512;
		yo[i] = (uint32_t)i * 32;
		yo[i + 8] = (uint32_t)i * 32 + 256;
	}
	const rbx_gfx_layout l = { 16, 16, 4, planes, xo, yo, 1024 };
	uint32_t size = 0;
	const uint8_t *r = rbx_region(region, &size);
	return !r || rbx_gfx_decode(g, &l, r, size);
}

static int sf_init(const rbx_game *g)
{
	s_m = find_machine(g->machine);
	s_cpu_hz = s_m == M_TWINBRAT ? 14745600 : 15000000;
	s_vx0 = s_m == M_TWINBRAT ? 24 : 8;
	s_vis_w = s_m == M_TWINBRAT ? 328 : 366;
	s_sprx = s_m == M_TWINBRAT ? -2 : 7;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	uint32_t ss = 0, ts = 0;
	const uint8_t *spr = rbx_region("sprites", &ss), *tx = rbx_region("txtile", &ts);
	if (s_m < 0 || !s_rom || s_rom_size < 0x100000 || !s_oki_rom || !spr || !tx) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_pri = calloc(1, 512 * VIS_H);
	// sprites: 16x16, four planes in the region's quarters, columns 0-7 at byte 16 + row, 8-15 at byte row (LSB first)
	const uint32_t q = ss / 4 * 8;
	const uint32_t sp_planes[4] = { 3 * q, 2 * q, q, 0 };
	uint32_t sxo[16], syo[16];
	for (int i = 0; i < 8; i++) {
		sxo[i] = 16 * 8 + 7 - (uint32_t)i;
		sxo[i + 8] = 7 - (uint32_t)i;
	}
	for (int i = 0; i < 16; i++)
		syo[i] = (uint32_t)i * 8;
	const rbx_gfx_layout ls = { 16, 16, 4, sp_planes, sxo, syo, 256 };
	static const uint32_t tplanes[4] = { 0, 1, 2, 3 }, txo[8] = { 4, 0, 12, 8, 20, 16, 28, 24 },
	                      tyo[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
	const rbx_gfx_layout lt = { 8, 8, 4, tplanes, txo, tyo, 256 };
	const uint32_t spr_size = ss;
	if (!t || !s_snap || !s_pri || rbx_gfx_decode(&s_gspr, &ls, spr, spr_size / 4) ||
	    rbx_gfx_decode(&s_gtx, &lt, tx, ts) || decode16(&s_gbg, "bgtile") || decode16(&s_gml, "midlowtile") ||
	    decode16(&s_gmh, "midhightile")) {
		rbx_fail("%s: out of memory", g->set);
		sf_exit();
		return -1;
	}
	const uint32_t oki_clk = s_m == M_TWINBRAT ? 30000000 / 32 : s_m == M_MORTALR ? 32220000 / 32 : 32000000 / 32;
	oki_init(&s_oki, oki_clk, 1, s_oki_rom, s_oki_size, 256);
	if (s_m == M_TWINBRAT) {
		s_oki.read = oki_rd;
		s_oki.user = NULL;
	}
	if (rbx_audio_setup(s_oki.rate) || rbx_video_setup(s_vis_w, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		sf_exit();
		return -1;
	}
	s_port_in = rbx_port_find("INPUT");
	s_port_sys = rbx_port_find("SYSTEM");
	// the EEPROM: its region's contents first, then the saved file
	s_nv_path[0] = 0;
	eeprom_init(&s_eeprom);
	{
		uint32_t es = 0;
		const uint8_t *e = rbx_region_opt("eeprom", &es);
		for (uint32_t i = 0; e && i < 64 && 2 * i + 1 < es; i++)
			s_eeprom.data[i] = (uint16_t)(e[2 * i] << 8 | e[2 * i + 1]);
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			eeprom_load(&s_eeprom, s_nv_path);
		}
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, 0x100000, 1, 0);
	m68k_bus_map(0x100000, 0x11ffff, t->ram, sizeof(t->ram), 1, 1);
	if (s_m == M_MORTALR)
		m68k_bus_map(0x120000, 0x12ffff, t->ram2, sizeof(t->ram2), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	sf_reset();
	return 0;
}

static void sf_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		t->line = line;
		if (line == VIS_H) {   // irq4_line_hold at vblank
			vblank_capture();
			m68k_bus_hold_irq(4);
		}
		m68k_execute(rbx_line_cycles(&t->cpu_frac, s_cpu_hz, FRAME_MHZ, LINES));
		sound_line();
	}
}

static int sf_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "sf", t, sizeof(*t));
	rc |= rbx_state_io(ctx, "oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	rc |= rbx_state_io(ctx, "eeprom", &s_eeprom, sizeof(s_eeprom));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int sf_save(void *ctx) { return sf_state(ctx, 0); }
static int sf_load(void *ctx) { return sf_state(ctx, 1); }

const rbx_driver rbx_drv_stlforce = { "Electronic Devices", sf_init, sf_exit, sf_reset, sf_frame, sf_save, sf_load,
                                      sf_supported, sf_render, NULL };
