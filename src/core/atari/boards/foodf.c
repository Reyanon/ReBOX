/*  Atari / General Computer Food Fight. Ported from MAME src/mame/atari/foodf.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles) and the X2212 NVRAM (src/devices/machine/x2212.cpp).
    A 68000 at 6.048 MHz; a 32 x 32 tilemap of 8x8x2 tiles (by columns), 16x16x2 sprites behind or over the tiles'
    opaque pixels; 256 colours from RAM; three POKEYs (the first's pots the DIP switches), the analog sticks through
    an ADC0809, an X2212 NVRAM (its start values from the set). IRQ 1 every 64 lines, 2 at the vblank (3 for both).
    256 x 224 of 384 x 259.
    Not done: flip screen (cocktail).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/pokey.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_H 224
#define LINES 259
#define CPU_CLOCK 6048000
#define POKEY_CLOCK 604800
#define FRAME_MHZ 60808            // 6.048 MHz / (384 x 259)

static uint8_t *s_rom, *s_tiles_rgn, *s_spr_rgn, *s_nvdef;
static uint32_t s_rom_size, s_tiles_size, s_spr_size, s_nvdef_size;
static uint8_t *s_tiles, *s_sprites;   // a byte a pixel
static uint32_t s_ntiles, s_nsprites;
static int s_port_sys, s_port_dsw, s_stick[4];
static double s_wr[3], s_wb[2];

static struct ff_state {
	uint16_t ram1[0x800], ram2[0x800];   // 0x014000 / 0x018000
	uint16_t spr[0x80];                  // 0x01c000
	uint16_t pf[0x400];                  // 0x800000
	uint16_t pal[0x100];
	uint8_t nv_ram[256], nv_e2[256];
	uint8_t adc_ch, nv_store, flip, scan_int, video_int;
	uint64_t cpu_frac, snd_frac;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static pokey_t s_pokey[3];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int16_t *s_tmp;
static char s_nv_path[512];
static struct {
	uint16_t pf[0x400], spr[0x80], pal[0x100];
	uint8_t flip;
} *s_snap;
static uint8_t s_pri[VIS_W * VIS_H];

static void update_irq(void)
{
	m68k_bus_set_line(1, b.scan_int);
	m68k_bus_set_line(2, b.video_int);
	m68k_bus_set_line(3, b.scan_int && b.video_int);
}

// ---- the 68000's devices ----
static uint16_t portv(int p) { return p >= 0 ? (uint16_t)rbx_port_read(p) : 0xffff; }
static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	const uint32_t hi = a & 0xfc0000;
	if (a < 0x400000 && (a & 0x1c000) == 0x1c000) return b.spr[(a >> 1) & 0x7f];
	if (hi == 0x800000) return b.pf[(a >> 1) & 0x3ff];
	if (hi == 0x900000) return (uint16_t)(0xfff0 | b.nv_ram[(a >> 1) & 0xff]);   // (x2212: 4 bits, the rest open)
	if (hi == 0x940000) {   // (bits 14-16 select; the mirrors 0x023ffe)
		switch ((a >> 14) & 7) {
		case 0: return (uint16_t)(0xff00 | (portv(s_stick[b.adc_ch & 3]) & 0xff));   // adc data_r
		case 2: return portv(s_port_sys);
		}
		return 0xffff;
	}
	if ((a & 0xfc0000) == 0xa40000 || (a & 0xfc0000) == 0xa80000 || (a & 0xfc0000) == 0xac0000) {
		const int n = (a & 0xfc0000) == 0xa80000 ? 0 : (a & 0xfc0000) == 0xa40000 ? 1 : 2;
		return (uint16_t)(0xff00 | pokey_read(&s_pokey[n], (a >> 1) & 0x0f));
	}
	return 0xffff;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a & ~1u);
	return (uint8_t)((a & 1) ? w : w >> 8);
}
static void digital_w(uint8_t data)
{
	b.flip = data & 1;
	const uint8_t st = (data >> 1) & 1;   // (the X2212's store on the line's rise)
	if (st && !b.nv_store)
		memcpy(b.nv_e2, b.nv_ram, sizeof(b.nv_e2));
	b.nv_store = st;
	if (!(data & 4)) b.scan_int = 0;
	if (!(data & 8)) b.video_int = 0;
	update_irq();
}
static void main_w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	const uint32_t hi = a & 0xfc0000;
#define COMBINE(x) ((x) = (uint16_t)(((x) & ~mask) | (v & mask)))
	if (a < 0x400000 && (a & 0x1c000) == 0x1c000) { COMBINE(b.spr[(a >> 1) & 0x7f]); return; }
	if (hi == 0x800000) { COMBINE(b.pf[(a >> 1) & 0x3ff]); return; }
#undef COMBINE
	if (hi == 0x900000) { if (mask & 0xff) b.nv_ram[(a >> 1) & 0xff] = (uint8_t)(v & 0x0f); return; }
	if (hi == 0x940000) {
		switch ((a >> 14) & 7) {
		case 1: if (mask & 0xff) b.adc_ch = (uint8_t)((a >> 1) & 3); break;   // address_offset_start_w
		case 2: if (mask & 0xff) digital_w((uint8_t)v); break;
		case 4: {   // paletteram_w
			uint16_t *p = &b.pal[(a >> 1) & 0xff];
			*p = (uint16_t)((*p & ~mask) | (v & mask));
			break;
		}
		case 5: memcpy(b.nv_ram, b.nv_e2, sizeof(b.nv_ram)); break;   // nvram_recall_w
		}
		return;
	}
	if (hi == 0xa40000 || hi == 0xa80000 || hi == 0xac0000) {
		if (mask & 0xff)
			pokey_write(&s_pokey[hi == 0xa80000 ? 0 : hi == 0xa40000 ? 1 : 2], (a >> 1) & 0x0f, (uint8_t)v);
	}
}
static void main_w16(uint32_t a, uint16_t v) { main_w16m(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	main_w16m(a & ~1u, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
}

// ---- drawing ----
static int combine3(const double *w, int b0, int b1, int b2) { return (int)(w[0] * b0 + w[1] * b1 + w[2] * b2 + 0.5); }
static void ff_render(void)
{
	for (int i = 0; i < 256; i++) {
		const uint16_t c = s_snap->pal[i];
		const int r = combine3(s_wr, c & 1, (c >> 1) & 1, (c >> 2) & 1);
		const int g = combine3(s_wr, (c >> 3) & 1, (c >> 4) & 1, (c >> 5) & 1);
		const int bb = (int)(s_wb[0] * ((c >> 6) & 1) + s_wb[1] * ((c >> 7) & 1) + 0.5);
		rbx_video.palette[i] = (uint32_t)(r << 16 | g << 8 | bb);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {   // the playfield (scrollx -8), priority 1 on its non-zero pens
		uint16_t *d = bm + y * pitch;
		uint8_t *pp = s_pri + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int mx = (x - 8) & 255;
			const uint16_t data = s_snap->pf[(mx >> 3) * 32 + (y >> 3)];
			const uint32_t code = rbx_wrap((uint32_t)((data & 0xff) | ((data >> 7) & 0x100)), s_ntiles);
			int px = mx & 7, py = y & 7;
			if (flip) { px = 7 - px; py = 7 - py; }
			const uint8_t pen = s_tiles[code * 64 + (uint32_t)py * 8 + (uint32_t)px];
			d[x] = (uint16_t)((((data >> 8) & 0x3f) << 2) | pen);
			pp[x] = pen ? 1 : 0;
		}
	}
	for (int offs = 0x80 - 2; offs >= 0x20; offs -= 2) {
		const uint16_t d1 = s_snap->spr[offs], d2 = s_snap->spr[offs + 1];
		const uint32_t code = rbx_wrap(d1 & 0xffu, s_nsprites);
		const int color = (d1 >> 8) & 0x1f, xpos = (d2 >> 8) & 0xff, ypos = (0xff - d2 - 16) & 0xff;
		const int hflip = (d1 >> 15) & 1, vflip = (d1 >> 14) & 1, pri = (d1 >> 13) & 1;
		const uint32_t pmask = (uint32_t)(pri * 2) | 1u << 31;
		for (int pass = 0; pass < 2; pass++) {
			const int sx = pass ? xpos - 256 : xpos;
			for (int yy = 0; yy < 16; yy++) {
				const int dy = ypos + yy;
				if (dy < 0 || dy >= VIS_H)
					continue;
				const uint8_t *row = s_sprites + code * 256 + (uint32_t)(vflip ? 15 - yy : yy) * 16;
				for (int xx = 0; xx < 16; xx++) {
					const int dx = sx + xx;
					if (dx < 0 || dx >= VIS_W)
						continue;
					const uint8_t pen = row[hflip ? 15 - xx : xx];
					if (!pen)
						continue;
					uint8_t *p = &s_pri[dy * VIS_W + dx];
					if (!((pmask >> (*p & 0x1f)) & 1))
						bm[dy * pitch + dx] = (uint16_t)(color * 4 + pen);
					*p = 0x1f;
				}
			}
		}
	}
}

// ---- the frame ----
static void ff_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int i = 0; i < 8; i++)   // pot_r: the DIP switches' bits as the pots (bit 7)
		pokey_set_pot(&s_pokey[0], i, (uint8_t)(((portv(s_port_dsw) >> i) << 7) & 0xff));
	for (int line = 0; line < LINES; line++) {
		if (line == 0 || line == 64 || line == 128 || line == 192) {   // scanline_update_timer
			b.scan_int = 1;
			update_irq();
		}
		if (line == VIS_H) {   // the vblank: the screen to the render, IRQ 2
			rbx_video_wait_idle();
			memcpy(s_snap->pf, b.pf, sizeof(b.pf));
			memcpy(s_snap->spr, b.spr, sizeof(b.spr));
			memcpy(s_snap->pal, b.pal, sizeof(b.pal));
			s_snap->flip = b.flip;
			rbx_video_frame_done();
			b.video_int = 1;
			update_irq();
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.snd_frac, POKEY_CLOCK, FRAME_MHZ, LINES);
		int n = 0;
		for (int i = 0; i < 3; i++) {
			const int k = pokey_advance(&s_pokey[i], clocks, s_tmp, s_mix_cap - s_mix_n);
			for (int j = 0; j < k; j++)
				s_mix[s_mix_n + j] += s_tmp[j] * 85 / 256;   // (0.33 each)
			n = k;
		}
		s_mix_n += n;
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void ff_reset(void)
{
	uint8_t e2[256];
	memcpy(e2, b.nv_e2, sizeof(e2));
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memcpy(b.nv_e2, e2, sizeof(e2));
	memcpy(b.nv_ram, e2, sizeof(e2));
	for (int i = 0; i < 3; i++)
		pokey_reset(&s_pokey[i]);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void ff_exit(void)
{
	if (s_nv_path[0] && s_bp) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(b.nv_e2, 1, sizeof(b.nv_e2), f);
			fclose(f);
		}
	}
	s_nv_path[0] = 0;
	free(s_tiles);
	s_tiles = NULL;
	free(s_sprites);
	s_sprites = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_tmp);
	s_tmp = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int bit_at(const uint8_t *g, uint32_t o) { return (g[o >> 3] >> (7 - (o & 7))) & 1; }

static int ff_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct ff_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_tiles_rgn = rbx_region("tiles", &s_tiles_size);
	s_spr_rgn = rbx_region("sprites", &s_spr_size);
	s_nvdef = rbx_region("nvram", &s_nvdef_size);
	if (!s_rom || !s_tiles_rgn || !s_spr_rgn) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// charlayout: 8x8x2, planes { 0, 4 }, x { 64-67, 0-3 }, rows of 8 bits, 16 bytes a tile
	s_ntiles = s_tiles_size / 16;
	s_tiles = (uint8_t *)malloc(s_ntiles * 64 + 1);
	// spritelayout: 16x16x2, planes { half, 0 }, x { 128-135, 0-7 }, rows of 8 bits, 32 bytes a sprite
	const uint32_t half = s_spr_size / 2;
	s_nsprites = half / 32;
	s_sprites = (uint8_t *)malloc(s_nsprites * 256 + 1);
	if (!s_tiles || !s_sprites) {
		rbx_fail("%s: out of memory", g->set);
		ff_exit();
		return -1;
	}
	for (uint32_t t = 0; t < s_ntiles; t++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint32_t o = t * 128 + (uint32_t)(x < 4 ? 64 + x : x - 4) + (uint32_t)y * 8;
				s_tiles[t * 64 + (uint32_t)y * 8 + (uint32_t)x] = (uint8_t)(bit_at(s_tiles_rgn, o) << 1 | bit_at(s_tiles_rgn, o + 4));
			}
	for (uint32_t t = 0; t < s_nsprites; t++)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				const uint32_t o = t * 256 + (uint32_t)(x < 8 ? 128 + x : x - 8) + (uint32_t)y * 8;
				s_sprites[t * 256 + (uint32_t)y * 16 + (uint32_t)x] =
				    (uint8_t)(bit_at(s_spr_rgn, half * 8 + o) << 1 | bit_at(s_spr_rgn, o));
			}
	{   // compute_resistor_weights(1000, 470, 220; blue 470, 220), no pull-down: the full-on level 255
		const double rr[3] = { 1000, 470, 220 };
		double sum = 0;
		for (int i = 0; i < 3; i++) sum += 1.0 / rr[i];
		for (int i = 0; i < 3; i++) s_wr[i] = (1.0 / rr[i]) / sum * 255.0;
		const double sb = 1.0 / 470 + 1.0 / 220;
		s_wb[0] = (1.0 / 470) / sb * 255.0;
		s_wb[1] = (1.0 / 220) / sb * 255.0;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&b, 0, sizeof(b));
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	for (uint32_t m = 0; m < 0x400000; m += 0x20000) {   // (the mirrors: 0x3e0000 for the ROM, 0x3e3000 for the RAMs)
		m68k_bus_map(m, m + 0xffff, s_rom, s_rom_size < 0x10000 ? s_rom_size : 0x10000, 1, 0);
		for (uint32_t k = 0; k < 0x4000; k += 0x1000) {
			m68k_bus_map(m + 0x14000 + k, m + 0x14fff + k, b.ram1, 0x1000, 1, 1);
			m68k_bus_map(m + 0x18000 + k, m + 0x18fff + k, b.ram2, 0x1000, 1, 1);
		}
	}   // (the sprite RAM's and the playfield's small mirrors: in the handlers)
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw = rbx_port_find("DSW");
	static const char *const sn[4] = { "STICK1_Y", "STICK0_Y", "STICK1_X", "STICK0_X" };
	for (int i = 0; i < 4; i++)
		s_stick[i] = rbx_port_find(sn[i]);
	for (int i = 0; i < 3; i++)
		pokey_init(&s_pokey[i], POKEY_CLOCK);
	const uint32_t rate = pokey_rate(&s_pokey[0]);
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int16_t *)calloc((size_t)s_mix_cap, sizeof(int16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_tmp || !s_snap || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		ff_exit();
		return -1;
	}
	// the X2212: the set's default contents, then the saved file
	memset(b.nv_e2, 0, sizeof(b.nv_e2));
	if (s_nvdef)
		for (uint32_t i = 0; i < 256 && i < s_nvdef_size; i++)
			b.nv_e2[i] = s_nvdef[i] & 0x0f;
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t tmp[256];
				if (fread(tmp, 1, sizeof(tmp), f) == sizeof(tmp))
					memcpy(b.nv_e2, tmp, sizeof(tmp));
				fclose(f);
			}
		}
	}
	ff_reset();
	return 0;
}

static int ff_state(void *ctx, int load)
{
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
	rc |= rbx_state_io(ctx, "foodf", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	for (int i = 0; i < 3; i++) {
		char tag[8] = "pokey1";
		tag[5] = (char)('1' + i);
		rc |= pokey_state(&s_pokey[i], ctx, load, tag);
	}
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int ff_save(void *ctx) { return ff_state(ctx, 0); }
static int ff_load(void *ctx) { return ff_state(ctx, 1); }
static int ff_supported(const char *machine) { return !strcmp(machine, "foodf"); }

const rbx_driver rbx_drv_foodf = { "Atari Food Fight", ff_init, ff_exit, ff_reset, ff_frame, ff_save, ff_load,
                                   ff_supported, ff_render, NULL };
