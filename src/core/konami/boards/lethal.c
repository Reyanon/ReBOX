/*  Konami Lethal Enforcers. Ported from MAME src/mame/konami/lethal.cpp (BSD-3-Clause, copyright-holders: R. Belmont,
    Nicola Salmoria) and the devices it uses (k054156_k054157_k056832.cpp, k053244_k053245.cpp: David Haywood;
    k054000.cpp; k054321.cpp: Olivier Galibert; eepromser.cpp: Aaron Giles). An HD6309E at 3 MHz with a banked ROM and
    its 4000-7fff window switched between the chips' registers and the palette (CBNK), the K056832 tilemaps (8 bpp
    "LE" layout, the external linescroll RAM), the K053244/K053245 sprites at 6 bpp (MAME's alternate layout for the
    two K053244s), drawn by konamigx_v.c's pre-GX mode (MAME's bitmap_ind16 with the priority bitmap; the shadow pens
    with only red at 0.6), the K054000 collision chip, an ER5911 EEPROM, two light guns; the sound: a Z80 at 6 MHz, a
    K054539 (its timer the Z80's NMI), the K054321 latches.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/hd6309/hd6309.h"
#include "../../cpu/z80/z80.h"
#include "../../cheat_cpu.h"
#include "../../machine/eepromser.h"
#include "../../sound/k054539.h"
#include "../video/k056832.h"
#include "../video/k055673.h"
#include "konamigx.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 3000000u     // (24 MHz / 8)
#define Z80_CLOCK 6000000u     // (24 MHz / 4)
#define SND_RATE 48000         // (the K054539 at 18.432 MHz: clock / 384)
#define PIX_CLOCK 6000000u     // (set_raw(24 MHz / 4, 384, 24, 312, 262, 16, 240))
#define HTOTAL 384
#define LINES 262
#define VIS_X0 24
#define VIS_W 288
#define VIS_Y0 16
#define VIS_H 224

static uint8_t *s_rom, *s_zrom, *s_sprrom;
static uint32_t s_rom_size, s_zrom_size, s_sprrom_size;
static hd6309_t s_cpu;
static z80 s_z;
static const uint8_t *s_zmap[256];
static k054539_t s_k539;
static eepser_t s_eeprom;
static int s_port_in, s_port_dsw, s_light[4];
static int32_t s_gain_l, s_gain_r;
static int s_flip_x;   // (lethalenj: ORIENTATION_FLIP_X; the others ORIENTATION_FLIP_Y)

static struct {
	uint8_t pal8[0x4000];      // (the palette RAM: xBGR_555, the high byte first)
	uint8_t ram[0x2000];       // 2000-3fff
	uint16_t k245_ram[0x400], k245_buffer[0x400];
	uint8_t k244_regs[16];
	uint8_t k54000[0x20];
	uint8_t zram[0x800];
	uint8_t latch[3], k54321_active, k54321_volume;
	uint8_t nmi_prev, z80_irq;
	uint8_t bank, control2;
	uint16_t layer_colorbase[4], sprite_colorbase, back_colorbase;
	int64_t cpu_end;
	uint64_t cyc_frac, z_frac, z_end, snd_frac;
	uint32_t frame;
	uint8_t state_end;
} l;

// ---- the drawing's snapshot and state (screen_update) ----
static struct {
	uint16_t k245_buffer[0x400];
	uint8_t k244_regs[16];
	uint16_t layer_colorbase[4], sprite_colorbase, back_colorbase;
} s_vs;

// ---- the K054321 ----
static void k54321_volume(void)
{
	const double vol = pow(2.0, ((double)l.k54321_volume - 40.0) / 10.0);
	s_gain_l = (l.k54321_active & 2) ? (int32_t)(vol * 4096.0 + 0.5) : 0;
	s_gain_r = (l.k54321_active & 1) ? (int32_t)(vol * 4096.0 + 0.5) : 0;
}
static void k54321_main_w(int r, uint8_t v)
{
	switch (r) {
	case 0x0: l.k54321_active = v; k54321_volume(); break;
	case 0x2: l.k54321_volume = 0; k54321_volume(); break;
	case 0x3:
		if (v && l.k54321_volume < 64) {
			l.k54321_volume++;
			k54321_volume();
		}
		break;
	case 0x6: l.latch[0] = v; break;
	case 0x7: l.latch[1] = v; break;
	}
}
static uint8_t k54321_main_r(int r) { return r == 0xa ? l.latch[2] : 0; }   // (busy_r 0; the rest unmapped)

// ---- the video callbacks (lethal_state) ----
static void tile_cb(int layer, int *code, int *color, int *flip, int *category)
{
	(void)code;
	(void)flip;
	(void)category;
	*color = s_vs.layer_colorbase[layer] + ((*color & 0x3c) << 2);
}

static void sprite_cb(int *code, int *color, int *primask)
{
	switch (*color & 0x30) {
	case 0x00: *primask = 0x00; break;
	case 0x10: *primask = 0xf0; break;
	case 0x20: *primask = 0xfc; break;
	default: *primask = 0xfe; break;
	}
	*color = (*color & 0x0f) + s_vs.sprite_colorbase;
	*code &= 0x3fff;
}

static void capture(void)
{
	for (int i = 0; i < 0x2000; i++)   // (the palette: xBGR_555 of two bytes, the high one first)
		((uint16_t *)gx.palram)[i] = (uint16_t)(l.pal8[2 * i] << 8 | l.pal8[2 * i + 1]);
	memcpy(s_vs.k245_buffer, l.k245_buffer, sizeof(s_vs.k245_buffer));
	memcpy(s_vs.k244_regs, l.k244_regs, sizeof(s_vs.k244_regs));
	memcpy(s_vs.layer_colorbase, l.layer_colorbase, sizeof(s_vs.layer_colorbase));
	s_vs.sprite_colorbase = l.sprite_colorbase;
	s_vs.back_colorbase = l.back_colorbase;
}

static void draw(void)   // (screen_update)
{
	k056832_t *k = (k056832_t *)gx_pre_k056832();
	static const int offs[4] = { -4, -2, 0, 2 };
	const int fx = (k056832_word_r(k, 0) & 0x10) ? -167 : 0;   // (the layer offsets when flipped horizontally)
	for (int i = 0; i < 4; i++)
		k056832_set_layer_offs(k, i, offs[i] + fx, 0);
	const int sdy = (k056832_word_r(k, 0) & 0x20) ? 1 : -1;   // (the K053244's offsets)
	gx_pre_fill_pen(s_vs.back_colorbase);
	gx_pre_tilemap(3, 1);
	gx_pre_tilemap(2, 2);
	gx_pre_tilemap(1, 4);
	gx_pre_sprites_053245(s_vs.k245_buffer, s_vs.k244_regs, 0, sdy, -1);
	gx_pre_tilemap(0, 0);   // (the "A" layer over everything)
	// (the game's ORIENTATION_FLIP_Y, lethalenj's ORIENTATION_FLIP_X: the frame mirrored here, rot 0 in the table)
	uint16_t *f = gx_pre_frame16();
	if (s_flip_x)
		for (int y = 0; y < VIS_H; y++) {
			uint16_t *r = f + y * VIS_W;
			for (int x = 0; x < VIS_W / 2; x++) {
				const uint16_t t = r[x];
				r[x] = r[VIS_W - 1 - x];
				r[VIS_W - 1 - x] = t;
			}
		}
	else
		for (int y = 0; y < VIS_H / 2; y++) {
			uint16_t *a = f + y * VIS_W, *b = f + (VIS_H - 1 - y) * VIS_W;
			for (int x = 0; x < VIS_W; x++) {
				const uint16_t t = a[x];
				a[x] = b[x];
				b[x] = t;
			}
		}
}

// ---- the K053244 ----
static uint8_t k053244_r(int offset)
{
	offset &= 0xf;
	if (offset == 6)
		memcpy(l.k245_buffer, l.k245_ram, sizeof(l.k245_buffer));   // (update_buffer)
	else if (offset == 7)
		for (int i = 0; i < 0x400; i += 8)   // (clear_buffer)
			l.k245_buffer[i] = 0;
	else if (offset >= 0x0c) {
		const uint32_t addr = (uint32_t)(l.k244_regs[11] & 7) << 18 | (uint32_t)l.k244_regs[8] << 10 |
		                      (uint32_t)l.k244_regs[9] << 2 | (uint32_t)((offset & 3) ^ 1);
		return s_sprrom[addr & (s_sprrom_size - 1)];
	}
	return 0;
}
static void k053244_w(int offset, uint8_t v)
{
	offset &= 0xf;
	l.k244_regs[offset] = v;
	if (offset == 6)
		memcpy(l.k245_buffer, l.k245_ram, sizeof(l.k245_buffer));
	else if (offset == 7)
		for (int i = 0; i < 0x400; i += 8)
			l.k245_buffer[i] = 0;
}

// ---- the K054000 (k054000_device: the collision of two boxes) ----
static int k54000_delta(const uint8_t *b)
{
	int res = b[0] << 16 | b[1] << 8 | b[2];
	return (b[3] & 0x80) ? res - (0x100 - b[3]) : res + b[3];
}
static uint8_t k54000_axis(uint32_t ac, uint32_t bc, uint32_t aa, uint32_t ba)
{
	uint8_t res = 0;
	const int32_t sub = (int32_t)(ac - bc);
	if (sub > 511 || sub <= -1024)
		res |= 1;
	if (((uint32_t)abs(sub) & 0x1ff) > ((aa + ba) & 0x1ff))
		res |= 1;
	return res;
}
static uint8_t k54000_r(int r)
{
	if (r != 0x18)
		return 0;
	const uint8_t *k = l.k54000;
	const uint32_t acx = (uint32_t)k54000_delta(k + 1), acy = (uint32_t)k54000_delta(k + 9);
	const uint32_t bcx = (uint32_t)(k[0x15] << 16 | k[0x16] << 8 | k[0x17]), bcy = (uint32_t)(k[0x11] << 16 | k[0x12] << 8 | k[0x13]);
	return (uint8_t)(k54000_axis(acx, bcx, k[6], k[0x0e]) | k54000_axis(acy, bcy, k[7], k[0x0f]));
}
static void k54000_w(int r, uint8_t v)
{
	r &= 0x1f;
	if ((r >= 0x01 && r <= 0x04) || r == 0x06 || r == 0x07 || (r >= 0x09 && r <= 0x0c) || r == 0x0e || r == 0x0f ||
	    (r >= 0x11 && r <= 0x13) || (r >= 0x15 && r <= 0x17))
		l.k54000[r] = v;
}

// ---- the light guns (guns_r, gunsaux_r) ----
// (the ports' 8 bits: rbx_port_read gives the undefined bits set)
static int gun_x(int p) { return (int)(rbx_port_read(s_light[2 * p]) & 0xff) * 287 / 0xff + 16; }
static int gun_y(int p) { return (int)(rbx_port_read(s_light[2 * p + 1]) & 0xff) * 223 / 0xff + 10; }
static uint8_t guns_r(int offset)
{
	const int p = offset >> 1;
	if (!(offset & 1))
		return (uint8_t)(gun_x(p) >> 1);
	const int y = gun_y(p);
	return (y <= 0x0b || y >= 0xe8) ? 0 : (uint8_t)(232 - y);
}

// ---- the main CPU's bus ----
static void set_bank(void)   // (bank1: 0000-1fff, 0x20 entries of 0x2000)
{
	const uint32_t base = (uint32_t)(l.bank & 0x1f) * 0x2000;
	for (int p = 0; p < 0x20; p++)
		s_cpu.rpage[p] = base + (uint32_t)p * 256 + 256 <= s_rom_size ? s_rom + base + p * 256 : NULL;
}

static uint8_t bank4000_r(uint32_t o)   // (bank4000_map: o = CBNK << 14 | offset)
{
	if (o >= 0x4000)   // (CBNK = 1: the palette)
		return l.pal8[o - 0x4000];
	if (o >= 0x0840 && o < 0x0850)
		return k053244_r((int)(o - 0x0840));
	if (o >= 0x0880 && o < 0x08a0)
		return k54000_r((int)(o - 0x0880));
	if (o >= 0x08c0 && o < 0x08d0)
		return k54321_main_r((int)(o - 0x08c0));
	if (o >= 0x1000 && o < 0x1800) {   // (k053245_r)
		const uint16_t w = l.k245_ram[(o - 0x1000) >> 1];
		return (uint8_t)((o & 1) ? w : w >> 8);
	}
	if (o >= 0x2000 && o < 0x4000) {   // (ram_code_lo / hi, ram_attr_lo / hi)
		const k056832_t *k = &gx.k56832;
		const int off = (int)(o & 0x7ff), hi = (o >> 11) & 1;
		const int i = k->selected_page_x4096 + off * 2 + (o < 0x3000 ? 1 : 0);
		if (i >= 0x1000 * (K056832_PAGE_COUNT + 1))
			return 0;
		return (uint8_t)(hi ? k->videoram[i] >> 8 : k->videoram[i]);
	}
	return 0;
}
static void bank4000_w(uint32_t o, uint8_t v)
{
	if (o >= 0x4000) {
		l.pal8[o - 0x4000] = v;
		return;
	}
	if (o >= 0x0840 && o < 0x0850)
		k053244_w((int)(o - 0x0840), v);
	else if (o >= 0x0880 && o < 0x08a0)
		k54000_w((int)(o - 0x0880), v);
	else if (o >= 0x08c0 && o < 0x08d0)
		k54321_main_w((int)(o - 0x08c0), v);
	else if (o >= 0x1000 && o < 0x1800) {   // (k053245_w)
		uint16_t *p = &l.k245_ram[(o - 0x1000) >> 1];
		*p = (o & 1) ? (uint16_t)((*p & 0xff00) | v) : (uint16_t)((*p & 0x00ff) | v << 8);
	} else if (o >= 0x2000 && o < 0x4000) {
		k056832_t *k = &gx.k56832;
		const int off = (int)(o & 0x7ff), hi = (o >> 11) & 1;
		const int i = k->selected_page_x4096 + off * 2 + (o < 0x3000 ? 1 : 0);
		if (i < 0x1000 * (K056832_PAGE_COUNT + 1))
			k->videoram[i] = (uint16_t)(hi ? (k->videoram[i] & 0x00ff) | v << 8 : (k->videoram[i] & 0xff00) | v);
	}
}

static uint8_t main_rd(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x2000) {
		const uint32_t o = (uint32_t)(l.bank & 0x1f) * 0x2000 + a;
		return o < s_rom_size ? s_rom[o] : 0;
	}
	if (a < 0x4000)
		return l.ram[a - 0x2000];
	if (a >= 0x8000)
		return s_rom[0x38000 + (a - 0x8000)];
	if (a < 0x4400) {   // (the registers over the window's first 0x400 bytes)
		if (a == 0x4090) {   // (sound_irq_r)
			l.z80_irq = 1;
			return 0;
		}
		if (a >= 0x40d4 && a <= 0x40d7)
			return guns_r(a - 0x40d4);
		if (a == 0x40d8) {
			rbx_port_custom(s_port_dsw, 0x03,
			                (uint32_t)(eepser_do_read(&s_eeprom) | eepser_ready_read(&s_eeprom, s_cpu.cycles) << 1));
			return (uint8_t)rbx_port_read(s_port_dsw);
		}
		if (a == 0x40d9)
			return (uint8_t)rbx_port_read(s_port_in);
		if (a == 0x40db)   // (gunsaux_r: the guns' x bit 0)
			return (uint8_t)(((gun_x(0) & 1) ? 0x80 : 0) | ((gun_x(1) & 1) ? 0x40 : 0));
		return 0;
	}
	return bank4000_r((uint32_t)((l.control2 >> 4) & 1) << 14 | (uint32_t)(a - 0x4000));
}

static void main_wr(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x2000 && a < 0x4000) {
		l.ram[a - 0x2000] = v;
		return;
	}
	if (a < 0x4000 || a >= 0x8000)
		return;
	if (a < 0x4400) {
		if (a < 0x4040)   // (k056832 write: the registers' bytes)
			k056832_word_w(&gx.k56832, (a - 0x4000) >> 1, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
		else if (a < 0x4050)
			k056832_b_word_w(&gx.k56832, (a - 0x4040) >> 1, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
		else if (a == 0x4090)   // (sound_irq_w)
			l.z80_irq = 1;
		else if (a == 0x40c4) {   // (control2_w: the EEPROM lines, CBNK)
			eepser_di_write(&s_eeprom, v & 1);
			eepser_cs_write(&s_eeprom, v >> 1 & 1, s_cpu.cycles);
			eepser_clk_write(&s_eeprom, v >> 2 & 1, s_cpu.cycles);
			l.control2 = v;
		} else if (a == 0x40c8) {   // (palette_control_w: PCU1)
			l.layer_colorbase[0] = (uint16_t)((v & 7) * 1024 / 16);
			l.layer_colorbase[1] = (uint16_t)(((v >> 4) & 7) * 1024 / 16);
		} else if (a == 0x40cc) {   // (PCU2)
			l.layer_colorbase[2] = (uint16_t)((v & 7) * 1024 / 16);
			l.layer_colorbase[3] = (uint16_t)(((v >> 4) & 7) * 1024 / 16);
		} else if (a == 0x40d0) {   // (PCU3)
			l.sprite_colorbase = (uint16_t)((v & 7) * 1024 / 64);
			l.back_colorbase = (uint16_t)(((v >> 4) & 7) * 1024 + 1023);
		} else if (a == 0x40dc) {   // (bankswitch_w)
			l.bank = v;
			set_bank();
		}
		return;
	}
	bank4000_w((uint32_t)((l.control2 >> 4) & 1) << 14 | (uint32_t)(a - 0x4000), v);
}

// ---- the sound board (sound_map) ----
static uint8_t z_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xf000)
		return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0xf800)
		return l.zram[a - 0xf000];
	if (a < 0xfa30)
		return k054539_read(&s_k539, a - 0xf800);
	if (a == 0xfc02)
		return l.latch[0];
	if (a == 0xfc03)
		return l.latch[1];
	return 0;
}
static void z_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf000 && a < 0xf800)
		l.zram[a - 0xf000] = v;
	else if (a >= 0xf800 && a < 0xfa30)
		k054539_write(&s_k539, a - 0xf800, v);
	else if (a == 0xfc00)
		l.latch[2] = v;
}
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

static void k054539_timer(void *user, int state)   // (timer_handler: the Z80's NMI line)
{
	(void)user;
	if (state && !l.nmi_prev)
		z80_gen_nmi(&s_z);
	l.nmi_prev = (uint8_t)state;
}

static void sound_run(int n)
{
	for (int i = 0; i < n; i++) {
		l.z_frac += Z80_CLOCK;
		const unsigned long cyc = (unsigned long)(l.z_frac / SND_RATE);
		l.z_frac -= (uint64_t)cyc * SND_RATE;
		int line = l.z80_irq;
		l.z_end += cyc;
		z80_run(&s_z, (unsigned long)l.z_end, &line, 1);
		l.z80_irq = (uint8_t)line;
		int32_t sl = 0, sr = 0;
		k054539_render(&s_k539, &sl, &sr, 1);
		// (the chip's outputs to the speaker inverted, at the K054321's gains)
		rbx_audio_put_stereo((int32_t)((int64_t)sr * s_gain_l >> 12), (int32_t)((int64_t)sl * s_gain_r >> 12));
	}
}

// ---- init / frame ----
static void le_exit(void);
static void le_reset(void);

static int le_init(const rbx_game *g)
{
	uint32_t pcm_size, tile_size;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("soundcpu", &s_zrom_size);
	const uint8_t *pcm = rbx_region("k054539", &pcm_size);
	const uint8_t *tiles = rbx_region("k056832", &tile_size);
	s_sprrom = rbx_region("k053244", &s_sprrom_size);
	if (!s_rom || s_rom_size < 0x40000 || !s_zrom || !pcm || !tiles || !s_sprrom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	memset(&gx, 0, sizeof(gx));
	memset(&l, 0, sizeof(l));
	s_flip_x = !strcmp(g->set, "lethalenj");
	gx.pal_entries = 0x2000;
	gx.pal555 = 1;
	gx.tilecb = GX_TILECB_PRE;
	gx.mixmode = GX_MIXMODE_PRE;
	gx.pre_tilecb = tile_cb;
	gx.pre_sprcb = sprite_cb;
	gx.pre_capture = capture;
	gx.pre_draw = draw;
	gx.pre_screen_w = HTOTAL;
	gx.pre_shadow_red = 1;       // (palette_w: the shadow pens with only red at 0.6)
	gx.pre_k245_prishadow = 1;   // (set_priority_shadows(true))
	gx.pre_tile_mirror = 1;      // (K056832_DRAW_FLAG_MIRROR)
	k056832_init(&gx.k56832, tiles, tile_size, K056832_BPP_8LE, 1, 0);
	gx.k56832.ext_linescroll = 1;
	k055673_init(&gx.k55673, s_sprrom, s_sprrom_size, K055673_LAYOUT_053245_6, 0, 0);
	gx_video_set_area(VIS_X0, VIS_W);
	gx_video_set_y0(VIS_Y0);
	gx_video_set_height(VIS_H);
	k054539_init(&s_k539, pcm, pcm_size);
	s_k539.timer_cb = k054539_timer;
	eepser_init(&s_eeprom, EEPSER_ER5911, 128, 8, CPU_CLOCK);
	{
		uint32_t esz;
		const uint8_t *e = rbx_region("eeprom", &esz);
		if (e)
			eepser_default(&s_eeprom, e, esz);
	}
	eepser_nv_load(&s_eeprom, g->set);   // (the contents kept between runs)
	s_port_in = rbx_port_find("INPUTS");
	s_port_dsw = rbx_port_find("DSW");
	s_light[0] = rbx_port_find("LIGHT0_X");
	s_light[1] = rbx_port_find("LIGHT0_Y");
	s_light[2] = rbx_port_find("LIGHT1_X");
	s_light[3] = rbx_port_find("LIGHT1_Y");
	rbx_gun_plain(1);   // shots land where the player aims, not where MAME's crosshair sign puts them (issue #39)
	if (rbx_audio_setup_stereo(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 0x10000) || gx_video_init()) {
		rbx_fail("%s: out of memory", g->set);
		le_exit();
		return -1;
	}
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)PIX_CLOCK * 1000 / ((uint64_t)HTOTAL * LINES));   // (59.64 Hz)
	for (int i = 0; i < 0x10000; i++) {   // (the bitmap: RGB 565)
		const int r = (i >> 11) & 31, gg = (i >> 5) & 63, b = i & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (gg << 2 | gg >> 4) << 8 | (b << 3 | b >> 2));
	}
	le_reset();
	return 0;
}

static void le_exit(void)
{
	eepser_nv_save(&s_eeprom);
	gx_video_exit();
	rbx_gun_plain(0);
}

static void cpu_setup(void)
{
	s_cpu.read = main_rd;
	s_cpu.write = main_wr;
	s_cpu.ctx = NULL;
	memset(s_cpu.rpage, 0, sizeof(s_cpu.rpage));
	memset(s_cpu.wpage, 0, sizeof(s_cpu.wpage));
	set_bank();
	for (int p = 0x20; p < 0x40; p++)
		s_cpu.rpage[p] = s_cpu.wpage[p] = l.ram + (p - 0x20) * 256;
	for (int p = 0x80; p < 0x100; p++)
		s_cpu.rpage[p] = s_rom + 0x38000 + (p - 0x80) * 256;
}

static void z_setup(void)
{
	s_z.read_byte = z_rd;
	s_z.write_byte = z_wr;
	s_z.port_in = z_in;
	s_z.port_out = z_out;
	s_z.int_data = 0xff;
	for (int p = 0; p < 256; p++)
		s_zmap[p] = p < 0xf0 && (uint32_t)p * 256 + 256 <= s_zrom_size ? s_zrom + p * 256 : NULL;
	for (int p = 0; p < 8; p++)
		s_zmap[0xf0 + p] = l.zram + p * 256;
	s_z.read_map = s_zmap;
}

static void le_reset(void)
{
	memset(l.pal8, 0, sizeof(l.pal8));
	memset(l.ram, 0, sizeof(l.ram));
	memset(l.k245_ram, 0, sizeof(l.k245_ram));
	memset(l.k245_buffer, 0, sizeof(l.k245_buffer));
	memset(l.k244_regs, 0, sizeof(l.k244_regs));
	memset(l.k54000, 0, sizeof(l.k54000));
	l.k54000[0x06] = l.k54000[0x07] = l.k54000[0x0e] = l.k54000[0x0f] = 1;   // (k054000 device_reset: the semiaxes 1)
	memset(l.zram, 0, sizeof(l.zram));
	memset(l.latch, 0, sizeof(l.latch));
	memset(l.layer_colorbase, 0, sizeof(l.layer_colorbase));
	l.sprite_colorbase = l.back_colorbase = 0;
	l.control2 = 0;
	l.bank = 0;
	l.nmi_prev = l.z80_irq = 0;
	l.cpu_end = 0;
	l.cyc_frac = l.z_frac = l.z_end = l.snd_frac = 0;
	l.frame = 0;
	l.k54321_active = l.k54321_volume = 0;
	k54321_volume();
	k054539_reset(&s_k539);
	z80_init(&s_z);
	z_setup();
	hd6309_init(&s_cpu);
	rbx_cheat_prefer_cpu(&s_cpu);   // cheats target the HD6309, not the sound Z80, which is set up first
	cpu_setup();
	hd6309_reset(&s_cpu);
}

static void le_frame(void)
{
	for (int line = 0; line < LINES; line++) {
		const int vpos = (VIS_Y0 + VIS_H + line) % LINES;   // (the frame from the vblank start)
		if (vpos == VIS_Y0 + VIS_H) {   // (vblank: the update; the IRQ, masked by the K056832's IRQ enable 0)
			gx_video_capture();
			if (gx.k56832.regs[0x06 / 2] & 1)
				hd6309_hold_irq(&s_cpu);
		}
		l.cyc_frac += (uint64_t)CPU_CLOCK * HTOTAL;
		const int64_t cyc = (int64_t)(l.cyc_frac / PIX_CLOCK);
		l.cyc_frac -= (uint64_t)cyc * PIX_CLOCK;
		hd6309_run_until(&s_cpu, l.cpu_end += cyc);
		l.snd_frac += (uint64_t)SND_RATE * HTOTAL;
		const int ns = (int)(l.snd_frac / PIX_CLOCK);
		l.snd_frac -= (uint64_t)ns * PIX_CLOCK;
		sound_run(ns);
	}
	l.frame++;
	gx.frame = l.frame;
}

static int le_state(void *ctx, int load)
{
	int rc = 0;
	rc |= rbx_state_io(ctx, "le_cpu", &s_cpu, HD6309_STATE_SIZE);
	rc |= rbx_state_io(ctx, "gx", &gx, (uint32_t)offsetof(gx_t, state_end));
	rc |= k056832_state(&gx.k56832, ctx, load);
	rc |= rbx_state_io(ctx, "le", &l, (uint32_t)offsetof(__typeof__(l), state_end));
	rc |= eepser_state(&s_eeprom, ctx, load, "le_eeprom");
	rc |= k054539_state(&s_k539, ctx, load, "le_k539_");
	z80 z = s_z;
	rc |= rbx_state_io(ctx, "le_z80", &z, sizeof(z));
	if (!rc && load) {
		s_z = z;
		z_setup();
		s_z.userdata = NULL;
		s_z.op_rom = NULL;
		cpu_setup();
		k54321_volume();
	}
	return rc ? -1 : 0;
}

static int le_save(void *ctx) { return le_state(ctx, 0); }
static int le_load(void *ctx) { return le_state(ctx, 1); }
static int le_supported(const char *machine) { return !strcmp(machine, "lethalen"); }

const rbx_driver rbx_drv_lethal = { "Konami Lethal Enforcers", le_init, le_exit, le_reset, le_frame, le_save, le_load,
                                    le_supported, gx_render, NULL };
