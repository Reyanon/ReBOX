/*  Toaplan Slap Fight hardware (Performan, Tiger Heli, Alcon / Slap Fight, Guardian / Get Star and bootlegs), ported
    from MAME src/mame/toaplan/slapfght.cpp, slapfght_m.cpp, slapfght_v.cpp, slapfght.h (BSD-3-Clause,
    copyright-holders: K.Wilkins, Stephane Humbert). Memory maps, machine configurations, the bootleg protection
    kludges and the video follow MAME. MCU: MC68705P5 through machine/taito68705 (taito68705_mcu / _tiger).
    Sound: 2 x AY-3-8910 (sound/ay8910). The Get Star MCU simulation sets (getstarb2) are not emulated.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/taito68705.h"
#include "../../sound/ay8910.h"

#include <stdlib.h>
#include <string.h>

enum { SF_PERFRMAN, SF_TIGERH, SF_TIGERHB1, SF_TIGERHB2, SF_SLAPFIGH, SF_SLAPFIGHA, SF_SLAPFIGHB1, SF_SLAPFIGHB2,
       SF_GETSTARB1 };

typedef struct {
	const char *name;
	int kind;
} machine_t;

static const machine_t s_machines[] = {
	{ "perfrman", SF_PERFRMAN },
	{ "tigerh", SF_TIGERH },
	{ "tigerhb1", SF_TIGERHB1 },
	{ "tigerhb2", SF_TIGERHB2 },
	{ "tigerhb4", SF_TIGERHB2 },   // (MAME: the MCU of tigerhb4 is not hooked up: tigerhb2's map)
	{ "slapfigh", SF_SLAPFIGH },
	{ "slapfigha", SF_SLAPFIGHA },
	{ "slapfighb1", SF_SLAPFIGHB1 },
	{ "slapfighb2", SF_SLAPFIGHB2 },
	{ "getstarb1", SF_GETSTARB1 },
};

// MAME set_raw(36 MHz / 6, 388, 0, 296, 270, 0, 240) (Performan: 16 MHz / 3, 344, 0, 256, 270, 0, 240)
#define LINES 270
#define VIS_H 240
#define SLICES 4

static const machine_t *s_m;
static int s_perf, s_bank_board, s_has_mcu;
static int s_htotal, s_vis_w, s_main_line, s_snd_line, s_mcu_q4, s_ay_line;   // (per line; the MCU in quarters)
static uint32_t s_nmi_period;   // (sound CPU cycles between its periodic NMIs)
static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static uint8_t s_ram[0x800], s_share[0x800], s_vram[0x800], s_cram[0x800], s_spr[0x800], s_sprbuf[0x800];
static uint8_t s_fixv[0x800], s_fixc[0x800], s_sram[0x3000];
static z80 s_z, s_zs;
static int s_irq, s_sirq;
static int s_irq_en, s_snd_nmi_en, s_snd_reset, s_flip, s_palbank, s_bank;
static int s_scrollx_lo, s_scrollx_hi, s_scrolly, s_tigerhb_cmd;
static uint32_t s_nmi_cyc;   // (sound CPU cycles since its last periodic NMI)
static int s_mcu_frac;
static taito68705_t s_mcu;
static ay8910_t s_ay[2];
static int s_line;   // (the line being run: vblank_r)
// video
static uint8_t *s_chars, *s_tiles, *s_sprites;
static int s_nchars, s_ntiles, s_nsprites;
static uint32_t s_pal_rgb[256];
// ports
static int s_port_in0, s_port_in1, s_port_dsw1, s_port_dsw2;
// sound
static int32_t s_mix[4096];
static int s_mix_n;

static uint8_t port8(int p) { return (uint8_t)rbx_port_read(p); }
static uint8_t ay0_a(void *u) { (void)u; return port8(s_port_in0); }
static uint8_t ay0_b(void *u) { (void)u; return port8(s_port_in1); }
static uint8_t ay1_a(void *u) { (void)u; return port8(s_port_dsw1); }
static uint8_t ay1_b(void *u) { (void)u; return port8(s_port_dsw2); }

static int vblank(void) { return s_line >= VIS_H; }

// ---- main CPU ----
static void irq_enable_w(int state)
{
	s_irq_en = state;
	if (!state)
		s_irq = 0;
}
static void zs_reset(void);
static void sound_reset_w(int state)
{
	// (MAME: RESET held while 0; the CPU starts over when released)
	if (!state) {
		s_snd_reset = 1;
		s_snd_nmi_en = 0;
	} else if (s_snd_reset) {
		s_snd_reset = 0;
		zs_reset();
	}
}
static void latch_w(int bit, int v)   // (the LS259 main latch)
{
	switch (bit) {
	case 0: sound_reset_w(v); break;
	case 1:
		if (s_m->kind != SF_SLAPFIGH && s_m->kind != SF_SLAPFIGHB1 && s_m->kind != SF_SLAPFIGHB2 &&
		    s_m->kind != SF_GETSTARB1)
			s_flip = !v;   // (flipscreen_w: flip_screen_set(state ? 0 : 1))
		break;
	case 3: irq_enable_w(v); break;
	case 4: if (s_bank_board) s_bank = v; break;
	case 6: if (s_perf) s_palbank = v; break;
	}
}
static uint8_t status_r(void)
{
	switch (s_m->kind) {
	case SF_TIGERH:
	case SF_SLAPFIGH:
	case SF_SLAPFIGHA:   // (tigerh_mcu_status_r)
		return (uint8_t)((vblank() ? 1 : 0) | (taito68705_host_semaphore_r(&s_mcu) ? 0 : 2) |
		                 (taito68705_mcu_semaphore_r(&s_mcu) ? 0 : 4));
	case SF_GETSTARB1: {   // (getstarb1_prot_r: by the pc after the IN)
		const uint16_t pc = s_z.pc;
		if (pc == 0x6d1e) return 0;
		if (pc == 0x6d24) return 6;
		if (pc == 0x6d2c) return 2;
		if (pc == 0x6d34) return 4;
		if (pc == 0x6ad6 || pc == 0x6ae4) return 2;
		return 0;
	}
	default:
		return vblank() ? 1 : 0;
	}
}
static uint8_t main_in(z80 *z, uint8_t p) { (void)z; (void)p; return status_r(); }
static void main_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)v; if (p < 0x10) latch_w(p >> 1, p & 1); }

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (s_perf) {
		if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0xff;
		if (a < 0x8800) return s_ram[a & 0x7ff];
		if (a < 0x9000) return s_share[a & 0x7ff];
		if (a < 0x9800) return s_vram[a & 0x7ff];
		if (a < 0xa000) return s_cram[a & 0x7ff];
		if (a < 0xa800) return s_spr[a & 0x7ff];
		return 0;
	}
	if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0xff;
	if (a < 0xc000) {
		const uint32_t o = s_bank_board ? 0x10000u + 0x4000u * (uint32_t)s_bank + (a - 0x8000u) : a;
		return o < s_rom_size ? s_rom[o] : 0xff;
	}
	if (a < 0xc800) return s_ram[a & 0x7ff];
	if (a < 0xd000) return s_share[a & 0x7ff];
	if (a < 0xd800) return s_vram[a & 0x7ff];
	if (a < 0xe000) return s_cram[a & 0x7ff];
	if (a < 0xe800) return s_spr[a & 0x7ff];
	if (a < 0xf000) {
		if (s_m->kind == SF_SLAPFIGHB2 && a >= 0xec00)
			return a < s_rom_size ? s_rom[a] : 0xff;
		if (a == 0xe803) {
			if (s_has_mcu)
				return taito68705_data_r(&s_mcu);
			if (s_m->kind == SF_TIGERHB1)
				return s_tigerhb_cmd == 0x73 ? 0x83 : 0;
		}
		return 0;
	}
	if (a < 0xf800) return s_fixv[a & 0x7ff];
	return s_fixc[a & 0x7ff];
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_perf) {
		if (a < 0x8000) return;
		if (a < 0x8800) s_ram[a & 0x7ff] = v;
		else if (a < 0x9000) s_share[a & 0x7ff] = v;
		else if (a < 0x9800) s_vram[a & 0x7ff] = v;
		else if (a < 0xa000) s_cram[a & 0x7ff] = v;
		else if (a < 0xa800) s_spr[a & 0x7ff] = v;
		return;
	}
	if (a < 0xc000) return;
	if (a < 0xc800) { s_ram[a & 0x7ff] = v; return; }
	if (a < 0xd000) { s_share[a & 0x7ff] = v; return; }
	if (a < 0xd800) { s_vram[a & 0x7ff] = v; return; }
	if (a < 0xe000) { s_cram[a & 0x7ff] = v; return; }
	if (a < 0xe800) { s_spr[a & 0x7ff] = v; return; }
	if (a < 0xf000) {
		if (s_m->kind == SF_SLAPFIGHB2) {   // (slapfighb2_map: the scroll registers moved)
			if (a == 0xe800) s_scrollx_hi = v;
			else if (a == 0xe802) s_scrolly = v;
			else if (a == 0xe803) s_scrollx_lo = v;
			return;
		}
		switch (a) {
		case 0xe800: s_scrollx_lo = v; return;
		case 0xe801: s_scrollx_hi = v; return;
		case 0xe802: s_scrolly = v; return;
		case 0xe803:
			if (s_has_mcu)
				taito68705_data_w(&s_mcu, v);
			else if (s_m->kind == SF_TIGERHB1)
				s_tigerhb_cmd = v == 0x73 ? 0x73 : 0;
			return;
		}
		return;
	}
	if (a < 0xf800) { s_fixv[a & 0x7ff] = v; return; }
	s_fixc[a & 0x7ff] = v;
}

// ---- MCU (slapfigh: PB7 the flip, PB3 / PB4 strobes the scroll) ----
static void mcu_aux_out(void *u, int n, int state)
{
	(void)u;
	if (n == 5 && s_m->kind == SF_SLAPFIGH)
		s_flip = !state;
}
static void mcu_aux_strobe(void *u, int n, uint8_t data)
{
	(void)u;
	if (n == 1) s_scrollx_lo = data;
	else if (n == 2) s_scrollx_hi = data;
}

// ---- sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_srom_size ? s_srom[a] : 0xff;
	if (a == 0xa081) return ay8910_data_r(&s_ay[0]);
	if (a == 0xa091) return ay8910_data_r(&s_ay[1]);
	if (s_perf) {
		if (a >= 0x8800 && a < 0x9000) return s_share[a & 0x7ff];
		return 0;
	}
	if (a >= 0xc800 && a < 0xd000) return s_share[a & 0x7ff];
	if (a >= 0xd000) return s_sram[a - 0xd000];
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	switch (a) {
	case 0xa080: ay8910_write(&s_ay[0], 0, v); return;
	case 0xa082: ay8910_write(&s_ay[0], 1, v); return;
	case 0xa090: ay8910_write(&s_ay[1], 0, v); return;
	case 0xa092: ay8910_write(&s_ay[1], 1, v); return;
	case 0xa0e0: s_snd_nmi_en = 1; return;
	case 0xa0f0: s_snd_nmi_en = 0; return;
	}
	if (s_perf) {
		if (a >= 0x8800 && a < 0x9000) s_share[a & 0x7ff] = v;
		return;
	}
	if (a >= 0xc800 && a < 0xd000) s_share[a & 0x7ff] = v;
	else if (a >= 0xd000) s_sram[a - 0xd000] = v;
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }
static void zs_reset(void)
{
	const unsigned long cyc = s_zs.cyc;
	z80_init(&s_zs);
	s_zs.cyc = cyc;
	s_zs.read_byte = snd_read;
	s_zs.write_byte = snd_write;
	s_zs.port_in = no_in;
	s_zs.port_out = no_out;
	s_sirq = 0;
}

// ---- video ----
// the state the frame is drawn from (copied at the vblank: the render may run on its own thread)
static struct {
	uint8_t vram[0x800], cram[0x800], fixv[0x800], fixc[0x800], sprbuf[0x800];
	int flip, palbank, sxl, sxh, sy;
} s_vs;
static void snap_video(void)
{
	memcpy(s_vs.vram, s_vram, sizeof(s_vs.vram));
	memcpy(s_vs.cram, s_cram, sizeof(s_vs.cram));
	memcpy(s_vs.fixv, s_fixv, sizeof(s_vs.fixv));
	memcpy(s_vs.fixc, s_fixc, sizeof(s_vs.fixc));
	memcpy(s_vs.sprbuf, s_sprbuf, sizeof(s_vs.sprbuf));
	s_vs.flip = s_flip;
	s_vs.palbank = s_palbank;
	s_vs.sxl = s_scrollx_lo;
	s_vs.sxh = s_scrollx_hi;
	s_vs.sy = s_scrolly;
}
// a tilemap of 64 x 32 tiles of 8 x 8 (MAME tilemap_t, its scroll and flip formulas: effective scroll = scroll - dy,
// flipped: screen size - tilemap size - scroll - dy_flipped, on the mirrored tilemap)
static void tm_draw(int fix, int sx_reg, int sy_reg, int dy, int dy_flip, int trans, int y0, int y1)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int flip = s_vs.flip;
	const int effx = flip ? s_htotal - 512 - sx_reg : sx_reg;
	const int effy = flip ? LINES - 256 - sy_reg - dy_flip : sy_reg - dy;
	for (int y = y0; y < y1; y++) {
		int py = (y + effy) & 255;
		const int ly = flip ? 255 - py : py;
		const int row = ly >> 3, yi = ly & 7;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < s_vis_w; x++) {
			const int px = (x + effx) & 511;
			const int lx = flip ? 511 - px : px;
			const int ti = row * 64 + (lx >> 3);
			int code, color, pens, bpp_base;
			const uint8_t *src;
			if (s_perf) {
				code = s_vs.vram[ti] | ((s_vs.cram[ti] & 0x03) << 8);
				color = (s_vs.cram[ti] >> 3) & 0x0f;
				src = s_chars + (size_t)(code % s_nchars) * 64;
				pens = 8;
			} else if (fix) {
				code = s_vs.fixv[ti] | ((s_vs.fixc[ti] & 0x03) << 8);
				color = (s_vs.fixc[ti] & 0xfc) >> 2;
				src = s_chars + (size_t)(code % s_nchars) * 64;
				pens = 4;
			} else {
				code = s_vs.vram[ti] | ((s_vs.cram[ti] & 0x0f) << 8);
				color = (s_vs.cram[ti] & 0xf0) >> 4;
				src = s_tiles + (size_t)(code % s_ntiles) * 64;
				pens = 16;
			}
			bpp_base = color * pens;
			const int xi = lx & 7;
			const uint8_t p = src[(flip ? 7 - yi : yi) * 8 + (flip ? 7 - xi : xi)];
			if (trans && !p)
				continue;
			d[x] = (uint16_t)(bpp_base + p);
		}
	}
}
static void spr_draw(int code, int color, int pens, int base, int fl, int sx, int sy, int y0, int y1)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint8_t *src = s_sprites + (size_t)(code % s_nsprites) * 256;
	for (int y = 0; y < 16; y++) {
		const int dy = sy + y;
		if (dy < y0 || dy >= y1)
			continue;
		const uint8_t *r = src + (fl ? 15 - y : y) * 16;
		uint16_t *d = bm + dy * pitch;
		for (int x = 0; x < 16; x++) {
			const int dx = sx + x;
			const uint8_t p = r[fl ? 15 - x : x];
			if (p && dx >= 0 && dx < s_vis_w)
				d[dx] = (uint16_t)(base + color * pens + p);
		}
	}
}
static void perf_sprites(int layer, int y0, int y1)
{
	for (int offs = 0; offs < 0x800; offs += 4) {
		const uint8_t *s = s_vs.sprbuf + offs;
		if ((s[2] >> 6 & 3) != layer)
			continue;
		int sy = s[3] - 17, sx = s[1] - 13;
		const int color = (s[2] >> 1 & 3) | (s[2] << 2 & 4) | (s_vs.palbank << 3);
		if (s_vs.flip) {
			sy = (206 - sy) & 0xff;
			sx = 284 - sx;
		}
		spr_draw(s[0], color, 8, 128, s_vs.flip, sx, sy, y0, y1);
	}
}
#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band);
static void bands_run(void)
{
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
static int sf_render_help(int helper)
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
// one band of lines (the frame split among the render thread and its helpers, render_help)
static void run_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	if (s_perf) {
		tm_draw(0, 0, 0, -16, 0, 0, y0, y1);
		perf_sprites(0, y0, y1);
		perf_sprites(1, y0, y1);
		tm_draw(0, 0, 0, -16, 0, 1, y0, y1);
		perf_sprites(2, y0, y1);
		perf_sprites(3, y0, y1);
		return;
	}
	tm_draw(0, s_vs.sxh << 8 | s_vs.sxl, s_vs.sy, -17, -1, 0, y0, y1);
	for (int offs = 0; offs < 0x800; offs += 4) {
		const uint8_t *s = s_vs.sprbuf + offs;
		const int code = s[0] | ((s[2] & 0xc0) << 2);
		int sy = s[3] - 17, sx = (s[1] | (s[2] << 8 & 0x100)) - 13;
		const int color = s[2] >> 1 & 0xf;
		if (s_vs.flip) {
			sy = (206 - sy) & 0xff;
			sx = 284 - sx;
		}
		if (sy > 256 - 8)
			sy -= 256;
		if (sy >= y1 || sy + 16 <= y0)
			continue;
		spr_draw(code, color, 16, 0, s_vs.flip, sx, sy, y0, y1);
	}
	tm_draw(1, 0, 0, -16, 0, 1, y0, y1);
}
static void sf_render(void)
{
	memcpy(rbx_video.palette, s_pal_rgb, sizeof(s_pal_rgb));
	bands_run();
}

// ---- graphics decode (MAME gfx_layout: the first plane listed is the high bit) ----
static uint8_t *decode8(const uint8_t *g, uint32_t size, int planes, int *count)
{
	const uint32_t frac = size / (uint32_t)planes;
	const int n = (int)(frac / 8);
	uint8_t *out = (uint8_t *)malloc((size_t)n * 64);
	if (!out)
		return NULL;
	for (int t = 0; t < n; t++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				int v = 0;
				for (int p = 0; p < planes; p++)
					v = v << 1 | ((g[frac * (uint32_t)p + (uint32_t)t * 8 + (uint32_t)y] >> (7 - x)) & 1);
				out[t * 64 + y * 8 + x] = (uint8_t)v;
			}
	*count = n;
	return out;
}
static uint8_t *decode16(const uint8_t *g, uint32_t size, int planes, int *count)
{
	const uint32_t frac = size / (uint32_t)planes;
	const int n = (int)(frac / 32);
	uint8_t *out = (uint8_t *)malloc((size_t)n * 256);
	if (!out)
		return NULL;
	for (int t = 0; t < n; t++)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				int v = 0;
				for (int p = 0; p < planes; p++) {
					const uint8_t b = g[frac * (uint32_t)p + (uint32_t)t * 32 + (uint32_t)y * 2 + (uint32_t)(x >> 3)];
					v = v << 1 | ((b >> (7 - (x & 7))) & 1);
				}
				out[t * 256 + y * 16 + x] = (uint8_t)v;
			}
	*count = n;
	return out;
}

// ---- init / frame ----
static const machine_t *find_machine(const char *name)
{
	for (size_t i = 0; i < sizeof(s_machines) / sizeof(s_machines[0]); i++)
		if (!strcmp(s_machines[i].name, name))
			return &s_machines[i];
	return NULL;
}
static void sf_reset(void)
{
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_share, 0, sizeof(s_share));
	memset(s_vram, 0, sizeof(s_vram));
	memset(s_cram, 0, sizeof(s_cram));
	memset(s_spr, 0, sizeof(s_spr));
	memset(s_sprbuf, 0, sizeof(s_sprbuf));
	memset(s_fixv, 0, sizeof(s_fixv));
	memset(s_fixc, 0, sizeof(s_fixc));
	memset(s_sram, 0, sizeof(s_sram));
	z80_init(&s_z);
	s_z.read_byte = main_read;
	s_z.write_byte = main_write;
	s_z.port_in = main_in;
	s_z.port_out = main_out;
	s_z.int_data = 0xff;
	memset(&s_zs, 0, sizeof(s_zs));
	zs_reset();
	s_zs.int_data = 0xff;
	s_irq = 0;
	s_irq_en = 0;
	s_snd_reset = 1;   // (machine_reset: the sound CPU held in reset until the latch releases it)
	s_snd_nmi_en = 0;
	// (the LS259 outputs at 0: flipscreen_w(0) on the boards with it on the latch)
	s_flip = (s_m->kind == SF_SLAPFIGH || s_m->kind == SF_SLAPFIGHB1 || s_m->kind == SF_SLAPFIGHB2 ||
	          s_m->kind == SF_GETSTARB1) ? 0 : 1;
	s_palbank = s_bank = 0;
	s_scrollx_lo = s_scrollx_hi = s_scrolly = 0;
	s_tigerhb_cmd = 0;
	s_nmi_cyc = 0;
	s_mcu_frac = 0;
	s_line = 0;
	if (s_has_mcu)
		taito68705_reset(&s_mcu);
	ay8910_reset(&s_ay[0]);
	ay8910_reset(&s_ay[1]);
	s_mix_n = 0;
}
static void sf_exit(void)
{
	free(s_chars);
	free(s_tiles);
	free(s_sprites);
	s_chars = s_tiles = s_sprites = NULL;
}
static int sf_init(const rbx_game *g)
{
	s_m = find_machine(g->machine);
	if (!s_m) {
		rbx_fail("%s: machine %s is not emulated", g->set, g->machine);
		return -1;
	}
	s_perf = s_m->kind == SF_PERFRMAN;
	s_bank_board = s_m->kind >= SF_SLAPFIGH;
	s_has_mcu = s_m->kind == SF_TIGERH || s_m->kind == SF_SLAPFIGH || s_m->kind == SF_SLAPFIGHA;
	uint32_t g1 = 0, g2 = 0, g3 = 0, psize = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	uint8_t *gfx1 = rbx_region("gfx1", &g1), *gfx2 = rbx_region("gfx2", &g2), *gfx3 = s_perf ? NULL : rbx_region("gfx3", &g3);
	uint8_t *prom = rbx_region("proms", &psize);
	if (!s_rom || !s_srom || !gfx1 || !gfx2 || (!s_perf && !gfx3) || !prom || psize < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!strcmp(g->set, "getstarb1") && s_rom_size > 0x6d56)
		s_rom[0x6d56] = 0xc3;   // (MAME init_getstarb1: jp instead of jp z)
	if (s_has_mcu) {
		uint32_t msize;
		uint8_t *mrom = rbx_region("bmcu:mcu", &msize);
		memset(&s_mcu, 0, sizeof(s_mcu));
		if (s_m->kind != SF_TIGERH) {
			s_mcu.aux_out_cb = mcu_aux_out;
			s_mcu.aux_strobe_cb = mcu_aux_strobe;
		}
		if (!mrom || msize < 0x800 ||
		    taito68705_init(&s_mcu, s_m->kind == SF_TIGERH ? TAITO68705_TIGER : TAITO68705_STD, mrom, 0x800)) {
			rbx_fail("%s: MCU ROM missing", g->set);
			return -1;
		}
	}
	if (s_perf) {
		s_chars = decode8(gfx1, g1, 3, &s_nchars);
		s_sprites = decode16(gfx2, g2, 3, &s_nsprites);
	} else {
		s_chars = decode8(gfx1, g1, 2, &s_nchars);
		s_tiles = decode8(gfx2, g2, 4, &s_ntiles);
		s_sprites = decode16(gfx3, g3, 4, &s_nsprites);
	}
	if (!s_chars || !s_sprites || (!s_perf && !s_tiles) || !s_nchars || !s_nsprites || (!s_perf && !s_ntiles)) {
		sf_exit();
		rbx_fail("%s: out of memory (graphics)", g->set);
		return -1;
	}
	for (int i = 0; i < 256; i++) {   // (RGB_444_PROMS: resistor weights 0x0e, 0x1f, 0x43, 0x8f)
		int c[3];
		for (int k = 0; k < 3; k++) {
			const int v = prom[i + 0x100 * k] & 15;
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		s_pal_rgb[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
	}
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	// clocks a line: main CPU, sound CPU, MCU (quarters of its internal cycles), AY
	uint32_t ay_clock;
	if (s_perf) {   // (pixel clock 16 MHz / 3, 344 a line; main 4 MHz, sound and AY 2 MHz, NMI 240 Hz)
		s_htotal = 344; s_vis_w = 256;
		s_main_line = 258; s_snd_line = 129; ay_clock = 2000000;
		s_nmi_period = 2000000 / 240;
	} else {   // (pixel clock 6 MHz, 388 a line; main 6 MHz, sound 3 MHz, MCU 3 MHz / 4, AY 1.5 MHz)
		s_htotal = 388; s_vis_w = 296;
		s_main_line = 388; s_snd_line = 194; ay_clock = 1500000;
		s_nmi_period = 3000000 / (s_m->kind <= SF_TIGERHB2 ? 360 : 180);
	}
	s_mcu_q4 = 194;   // (3 MHz / 4 = 48.5 a line, in quarters)
	(void)s_ay_line;
	for (int i = 0; i < 2; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, ay_clock, AY8910_LEGACY_OUTPUT, 64, 4, 0);   // (0.25 each)
	s_ay[0].port_a_read = ay0_a;
	s_ay[0].port_b_read = ay0_b;
	s_ay[1].port_a_read = ay1_a;
	s_ay[1].port_b_read = ay1_b;
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(s_vis_w, VIS_H, 256)) {
		sf_exit();
		return -1;
	}
	sf_reset();
	return 0;
}
static void sf_frame(void)
{
	const uint32_t ay_line = s_perf ? 2000000u / 344u * 258u / 4000000u : 0;   // (unused: clocks a slice below)
	(void)ay_line;
	// the frame from line 0 (the vblank's end: the sprites buffered, MAME vblank_copy_falling)
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == 0)
			memcpy(s_sprbuf, s_spr, sizeof(s_sprbuf));
		if (line == VIS_H) {   // (vblank: the frame drawn, the IRQ asserted when enabled)
			rbx_video_wait_idle();
			snap_video();
			rbx_video_frame_done();
			if (s_irq_en)
				s_irq = 1;
		}
		for (int s = 0; s < SLICES; s++) {
			z80_run(&s_z, s_z.cyc + (unsigned long)(s_main_line / SLICES), &s_irq, 1);
			const unsigned long sc = (unsigned long)(s_snd_line / SLICES);
			if (!s_snd_reset) {
				s_nmi_cyc += (uint32_t)sc;
				if (s_nmi_cyc >= s_nmi_period) {
					s_nmi_cyc -= s_nmi_period;
					if (s_snd_nmi_en)
						z80_gen_nmi(&s_zs);
				}
				z80_run(&s_zs, s_zs.cyc + sc, &s_sirq, 1);
			} else
				s_zs.cyc += sc;
			if (s_has_mcu) {
				s_mcu_frac += s_mcu_q4 / SLICES;
				const int n = s_mcu_frac / 4;
				s_mcu_frac -= n * 4;
				taito68705_execute(&s_mcu, n);
			}
			// AY clocks for this slice: a line's main cycles x AY clock / main clock
			const uint32_t ac = s_perf ? (uint32_t)(s_main_line / SLICES) / 2 : (uint32_t)(s_main_line / SLICES) / 4;
			const int room = (int)(sizeof(s_mix) / sizeof(s_mix[0])) - s_mix_n;
			ay8910_render(&s_ay[0], ac, s_mix + s_mix_n, room);
			s_mix_n += ay8910_render(&s_ay[1], ac, s_mix + s_mix_n, room);
		}
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}
static int sf_state(void *ctx, int load)
{
	z80 z = s_z, zs = s_zs;
	int rc = 0;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "z80s", &zs, sizeof(zs));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "share", s_share, sizeof(s_share));
	rc |= rbx_state_io(ctx, "vram", s_vram, sizeof(s_vram));
	rc |= rbx_state_io(ctx, "cram", s_cram, sizeof(s_cram));
	rc |= rbx_state_io(ctx, "spr", s_spr, sizeof(s_spr));
	rc |= rbx_state_io(ctx, "sprbuf", s_sprbuf, sizeof(s_sprbuf));
	rc |= rbx_state_io(ctx, "fixv", s_fixv, sizeof(s_fixv));
	rc |= rbx_state_io(ctx, "fixc", s_fixc, sizeof(s_fixc));
	rc |= rbx_state_io(ctx, "sram", s_sram, sizeof(s_sram));
	rc |= rbx_state_io(ctx, "ay0", &s_ay[0], ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay1", &s_ay[1], ay8910_state_size());
	if (s_has_mcu) {
		rc |= rbx_state_io(ctx, "mcu", &s_mcu.st, sizeof(s_mcu.st));
		rc |= rbx_state_io(ctx, "mcu6805", &s_mcu.mcu.st, sizeof(s_mcu.mcu.st));
	}
	int32_t misc[16] = { s_irq, s_sirq, s_irq_en, s_snd_nmi_en, s_snd_reset, s_flip, s_palbank, s_bank,
		s_scrollx_lo, s_scrollx_hi, s_scrolly, s_tigerhb_cmd, (int32_t)s_nmi_cyc, s_mcu_frac, 0, 0 };
	rc |= rbx_state_io(ctx, "misc", misc, sizeof(misc));
	if (rc)
		return -1;
	if (load) {
		z.read_byte = main_read;
		z.write_byte = main_write;
		z.port_in = main_in;
		z.port_out = main_out;
		z.userdata = NULL;
		s_z = z;
		zs.read_byte = snd_read;
		zs.write_byte = snd_write;
		zs.port_in = no_in;
		zs.port_out = no_out;
		zs.userdata = NULL;
		s_zs = zs;
		s_irq = misc[0]; s_sirq = misc[1]; s_irq_en = misc[2]; s_snd_nmi_en = misc[3]; s_snd_reset = misc[4];
		s_flip = misc[5]; s_palbank = misc[6]; s_bank = misc[7]; s_scrollx_lo = misc[8]; s_scrollx_hi = misc[9];
		s_scrolly = misc[10]; s_tigerhb_cmd = misc[11]; s_nmi_cyc = (uint32_t)misc[12]; s_mcu_frac = misc[13];
	}
	return 0;
}
static int sf_save(void *ctx) { return sf_state(ctx, 0); }
static int sf_load(void *ctx) { return sf_state(ctx, 1); }
static int sf_supported(const char *machine) { return find_machine(machine) != NULL; }
const rbx_driver rbx_drv_slapfght = { "Slap Fight", sf_init, sf_exit, sf_reset, sf_frame, sf_save, sf_load, sf_supported, sf_render, sf_render_help };
