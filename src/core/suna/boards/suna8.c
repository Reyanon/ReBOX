/*  SunA 8 bit games. Ported from MAME src/mame/suna/suna8.cpp, suna8_v.cpp, suna8_a.cpp, suna8.h
    (BSD-3-Clause, copyright-holders: Luca Elia).
    Hard Head (encrypted Z80 / bootlegs), Rough Ranger / Super Ranger, Spark Man, Star Fighter, Hard Head 2, Brick Zone:
    a Z80 at 6 MHz (each game's own opcode / data encryption, ROM banking and protection as MAME), sprites only (pages
    of 32 x 32 tile codes in sprite RAM, rectangular regions of them sent to the screen), 4 bpp 8x8 tiles, RGBx_444
    palette RAM. Sound: a Z80 with a YM3812 + AY-3-8910 (two YM2203 for Rough Ranger) and 4 bit samples from ROM
    started through the AY's (YM2203's) ports; Hard Head 2 / Brick Zone: a Z80 with a YM3812 + AY-3-8910 and a PCM Z80
    driving four 4 bit DACs.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 264
#define VIS_Y0 16
#define VIS_H 224
#define VIS_W 256
#define VBLANK_LINE 240
#define FRAME_MHZ 59186          // 6 MHz / (384 x 264)
#define CPU_CLOCK 6000000
#define AY_CLOCK 1500000
#define SAMPLE_LEN 0x1000        // suna8_a.cpp: 4 bit samples, 0x1000 a sample, 8 kHz
#define SAMPLE_HZ 8000
#define MAX_DAC_EV 256

enum { M_HARDHEAD, M_RRANGER, M_BRICKZN11, M_BRICKZN, M_HARDHEA2, M_STARFIGH, M_SPARKMAN };
enum { I_NONE, I_HARDHEAD, I_HARDHEDB, I_BRICKZN, I_BRICKZNV5, I_BRICKZNV4, I_BRICKZN11, I_HARDHEA2, I_STARFIGH, I_SPARKMAN };
enum { GB_SPARKMAN, GB_BRICKZN, GB_STARFIGH };
enum { P_P1, P_P2, P_DSW1, P_DSW2, P_BUTTONS, P_CHEATS, P_NPORTS };

// ---- configuration ----
static int s_m, s_init, s_has_text, s_has_pcm, s_has_samples, s_gbtype, s_ngfx, s_spinner, s_banked_spr;
static uint8_t *s_rom, *s_zrom, *s_pcm;
static uint32_t s_rom_size, s_zrom_size, s_pcm_size;
static uint8_t *s_dec;            // the decrypted opcodes (m_decrypt), the region's size
static uint8_t *s_op[2];          // the opcode spaces (64 KB): [0] decrypted low half, [1] (brickzn) the data's
static int16_t *s_smp;            // the samples as 16 bit
static int s_nsmp;
static rbx_gfx s_gfx[2];
static int s_port[P_NPORTS];
static uint8_t s_cover[P_NPORTS];
static uint32_t s_snd_clock, s_ym_clock, s_rate, s_snd_irq_period;
static z80 s_main, s_snd, s_pcmz;
static const uint8_t *s_mmap[256], *s_zmap[256], *s_pmap[256];
static ay8910_t s_ay;

// ---- state ----
static struct {
	uint8_t ram[0x2000];          // c800-dfff (hardhead: c000-d7ff)
	uint8_t protram[0x4000];      // hardhea2: c800-dfff in two banks of 0x2000
	uint8_t spr[0x8000];          // sprite RAM (banked: 0x2000 a bank; hardhead / rranger: the first 0x2000)
	uint8_t pal[0x400];           // palette RAM (brickzn: two banks of 0x200)
	uint16_t pen[512];            // the pens as RGB444 (r << 8 | g << 4 | b)
	uint8_t zram[0x800];
	uint8_t ip;                   // hardhead da00
	uint8_t bank_entry;           // m_mainbank's entry (brickzn 0..31)
	uint8_t rombank, rombank_latch, spritebank, palettebank, paletteram_enab, prot2, prot2_prev, protection_val;
	uint8_t nmi_enable, spritebank_latch, write_disable, prot_opcode_toggle, remap_sound, gfxbank, rambank, flip;
	uint8_t wram_off;             // brickzn prot2: the work RAM's writes unmapped
	uint8_t soundlatch, soundlatch2;
	uint8_t sample, play;
	int32_t smp_pos;              // the playing sample's position (-1 = none)
	uint32_t smp_frac, smp_end;
	uint8_t dac[4];
	uint8_t cheat_bit2;           // brickzn_cheats_r's static
	uint8_t dial[2];
	int main_irq, snd_irq, ym_irq;
	uint32_t frame;
	uint64_t cpu_frac, snd_frac, ym_frac, ay_frac;
	uint32_t snd_irq_cnt;
	int32_t wd_left;              // rranger's watchdog: the lines left (0 = off; MAME: on from the first reset_r, 3 s)
	uint8_t state_end;
} *t;

static struct {
	uint8_t spr[0x8000];
	uint16_t pen[512];
	uint8_t flip, palettebank, gfxbank;
} *s_snap;

static struct { uint16_t cyc; uint8_t n, v; } s_dev[MAX_DAC_EV];
static int s_ndev;
static unsigned long s_pcm_line0;

static int scanline;

// ---- inputs ----
static uint8_t port8(int i)
{
	if (s_port[i] < 0)
		return 0;   // (MAME: an unmapped read is 0)
	return (uint8_t)(rbx_port_read(s_port[i]) & s_cover[i]);
}
static int vblank(void) { return scanline >= VBLANK_LINE || scanline < VIS_Y0; }

// ---- banking ----
static void map_bank(void)
{
	const uint32_t base = 0x10000u + (uint32_t)t->bank_entry * 0x4000u;
	for (int p = 0; p < 0x40; p++)
		s_mmap[0x80 + p] = base + 0x4000 <= s_rom_size ? s_rom + base + (uint32_t)p * 256 : NULL;
	if (s_m == M_BRICKZN) {   // (the opcodes' bank: entries 16-31 = 0-15)
		const uint32_t ob = 0x10000u + (uint32_t)(t->bank_entry & 0x0f) * 0x4000u;
		for (int i = 0; i < 2; i++)
			memcpy(s_op[i] + 0x8000, s_dec + ob, 0x4000);
	}
}

static void set_bank(int entry)
{
	if (t->bank_entry == entry)
		return;
	t->bank_entry = (uint8_t)entry;
	map_bank();
}

static void map_ram(void)
{
	for (int p = 0; p < 0x20; p++) {
		const int bank = s_banked_spr ? t->spritebank : 0;
		s_mmap[0xe0 + p] = t->spr + bank * 0x2000 + p * 256;
	}
	if (s_m == M_HARDHEAD) {
		for (int p = 0; p < 0x18; p++)
			s_mmap[0xc0 + p] = t->ram + p * 256;
		s_mmap[0xd8] = t->pal;
		s_mmap[0xd9] = t->pal + 256;
	} else {
		for (int p = 0; p < 0x18; p++)
			s_mmap[0xc8 + p] = s_m == M_HARDHEA2 ? t->protram + t->rambank * 0x2000 + p * 256 : t->ram + p * 256;
		const int pb = (s_m == M_BRICKZN || s_m == M_BRICKZN11) ? t->palettebank * 0x200 : 0;
		s_mmap[0xc6] = t->pal + pb;
		s_mmap[0xc7] = t->pal + pb + 256;
	}
}

static void set_opcodes(void)
{
	s_main.op_rom = s_op[0] ? s_op[s_m == M_BRICKZN ? t->prot_opcode_toggle : 0] : NULL;
}

// ---- palette ----
static void pal_w(int off, uint8_t v)   // palette_device::write8, RGBx_444 big-endian
{
	t->pal[off] = v;
	t->pen[off >> 1] = (uint16_t)((t->pal[off & ~1] << 8 | t->pal[off | 1]) >> 4);
}

static void brickzn_pal_w(int off, uint8_t v)   // brickzn_banked_paletteram_w
{
	if (!t->paletteram_enab)
		return;
	off += t->palettebank * 0x200;
	t->pal[off] = v;
	uint16_t rgb = (uint16_t)(t->pal[off & ~1] << 8 | t->pal[off | 1]);
	int r, g, b;
	if (t->prot2_prev == 0x3c && t->prot2 == 0x80) {
		rgb ^= 0x4444;
		r = (rgb >> 12) & 0x0f;
		g = (rgb >> 8) & 0x0f;
		b = (rgb >> 4) & 0x0f;
	} else if (t->prot2_prev == 0xa8 && t->prot2 == 0x00) {
#define B(n) ((rgb >> (n)) & 1)
		r = B(0xc) | B(0xb) << 1 | B(0xe) << 2 | B(0xf) << 3;
		g = B(0x8) | B(0x9) << 1 | B(0xa) << 2 | B(0xd) << 3;
		b = B(0x4) | B(0x3) << 1 | B(0x6) << 2 | B(0x7) << 3;
#undef B
	} else {
		r = (rgb >> 12) & 0x0f;
		g = (rgb >> 8) & 0x0f;
		b = (rgb >> 4) & 0x0f;
	}
	t->pen[off >> 1] = (uint16_t)(r << 8 | g << 4 | b);
}

// ---- samples (suna8_a.cpp) ----
static void play_sample(int index)
{
	if (index < s_nsmp) {   // (start_raw: from the start, at 8 kHz)
		t->smp_pos = index * SAMPLE_LEN;
		t->smp_end = (uint32_t)(index + 1) * SAMPLE_LEN;
		t->smp_frac = 0;
	}
}
static void samples_number_w(uint8_t v) { t->sample = v; }
static void play_samples_w(uint8_t v)
{
	if (t->play == 0xe9 && v == 0xf9)
		play_sample(t->sample & 0x0f);
	else if (t->play == 0xb9 && v == 0xf9)   // (the second sample ROM)
		play_sample(((t->sample >> 4) & 0x0f) + 0x10);
	t->play = v;
}
static void rranger_play_samples_w(uint8_t v)
{
	if (t->play == 0x60 && v == 0x70)
		play_sample(t->sample & 0x0f);
	t->play = v;
}
static void ay_port_a(void *u, uint8_t v) { (void)u; play_samples_w(v); }
static void ay_port_b(void *u, uint8_t v) { (void)u; samples_number_w(v); }

// ---- the main CPU: Hard Head ----
static uint8_t hardhead_protection_r(int offset)
{
	const uint8_t pv = t->protection_val;
	if (pv & 0x80)
		return (uint8_t)(((~offset & 0x20) ? 0x20 : 0) | ((pv & 0x04) ? 0x80 : 0) | ((pv & 0x01) ? 0x04 : 0));
	return (uint8_t)(((~offset & 0x20) ? 0x20 : 0) | (((offset ^ pv) & 0x01) ? 0x84 : 0));
}

static uint8_t hh_read(uint16_t a)
{
	if (a == 0xda00)
		return t->ip < 4 ? port8(t->ip) : 0xff;
	if (a == 0xda80)
		return t->soundlatch2;
	if (a >= 0xdd80 && a < 0xde00)
		return hardhead_protection_r(a - 0xdd80);
	return 0;
}
static void hh_write(uint16_t a, uint8_t v)
{
	if (a < 0xd800) t->ram[a - 0xc000] = v;
	else if (a < 0xda00) pal_w(a - 0xd800, v);
	else if (a == 0xda00) t->ip = v;
	else if (a == 0xda80) set_bank(v & 0x0f);
	else if (a == 0xdb00) t->soundlatch = v;
	else if (a == 0xdb80) t->flip = (v >> 2) & 1;
	else if (a >= 0xdd80 && a < 0xde00) t->protection_val = (v & 0x80) ? v : (uint8_t)((a - 0xdd80) & 1);
	else if (a >= 0xe000) t->spr[a - 0xe000] = v;
}

// ---- Rough Ranger ----
static uint8_t rr_read(uint16_t a)
{
	switch (a) {
	case 0xc000: t->wd_left = 3 * 15625; return 0;   // (watchdog reset_r)
	case 0xc002: return port8(P_P1);
	case 0xc003: return port8(P_P2);
	case 0xc004: return 0x02;   // rranger_soundstatus_r
	case 0xc280: return port8(P_DSW1);
	case 0xc2c0: return port8(P_DSW2);
	}
	return 0;
}
static void rr_write(uint16_t a, uint8_t v)
{
	if (a >= 0xe000) t->spr[a - 0xe000] = v;
	else if (a >= 0xc800) t->ram[a - 0xc800] = v;
	else if (a >= 0xc600) pal_w(a - 0xc600, v);
	else if (a == 0xc000) t->soundlatch = v;
	else if (a == 0xc002) {   // rranger_bankswitch_w
		int bank = v & 0x07;
		if ((~v & 0x10) && bank >= 4)
			bank += 4;
		set_bank(bank);
		t->flip = (v >> 5) & 1;
	} else if (a == 0xc200)   // sranger_prot_w
		t->ram[0xcd99 - 0xc800] = 0xff;
}

// ---- Brick Zone ----
static uint8_t bz_read(uint16_t a)
{
	switch (a) {
	case 0xc100: return port8(P_P1);
	case 0xc101: return port8(P_P2);
	case 0xc102: return port8(P_DSW1);
	case 0xc103: return port8(P_DSW2);
	case 0xc108: return t->dial[0];
	case 0xc10c: return t->dial[1];
	case 0xc140:   // brickzn_cheats_r
		t->cheat_bit2 ^= 1;
		return (uint8_t)((port8(P_CHEATS) & ~4) | t->cheat_bit2 << 2);
	}
	return 0;
}
static void brickzn_sprbank_w(uint8_t v)
{
	t->protection_val = v;
	t->flip = v & 1;
	t->spritebank = (v >> 1) & 1;
	map_ram();
}
static void brickzn_rombank_w(uint8_t v)
{
	set_bank((v & 0x0f) + (t->bank_entry & 0x10));
	t->rombank = v;
}
static void brickzn_palbank_w(uint8_t v)
{
	t->palettebank = v & 1;
	map_ram();
}
static void brickzn_multi_w(uint8_t v)
{
	const int protselect = t->protection_val & 0xfc;
	if (protselect == 0x88 || protselect == 0x8c)
		brickzn_palbank_w(v);
	else if (protselect == 0x90) {
		uint8_t remap = v;
		if (t->remap_sound)   // bitswap<8>(data, 7,6,3,4,5,2,1,0)
			remap = (uint8_t)((v & 0xc7) | ((v >> 3) & 1) << 5 | ((v >> 4) & 1) << 4 | ((v >> 5) & 1) << 3);
		t->soundlatch = remap;
	}
	// (protselect 0x04: the leds; 0x80: rom banking disable?)
	if ((t->protection_val & 0x1f) == 0x1c) {   // the opcode decryption toggle
		t->prot_opcode_toggle ^= 1;
		set_opcodes();
	}
}
static void brickzn_prot2_w(uint8_t v)
{
	t->wram_off = (t->prot2 ^ v) == 0x24;
	t->remap_sound = (t->prot2 ^ v) == 0xf8;
	set_bank((t->bank_entry & 0x0f) + (t->prot2 == (v | 0xdc) ? 0x10 : 0));
	t->prot2_prev = t->prot2;
	t->prot2 = v;
}
static void bz_write(uint16_t a, uint8_t v)
{
	if (a >= 0xe000) { t->spr[t->spritebank * 0x2000 + (a - 0xe000)] = v; return; }
	if (a >= 0xc800) { if (!t->wram_off) t->ram[a - 0xc800] = v; return; }
	if (a >= 0xc600) { brickzn_pal_w(a - 0xc600, v); return; }
	if (s_m == M_BRICKZN11) {
		switch (a) {
		case 0xc000: t->soundlatch = v; break;
		case 0xc040: brickzn_sprbank_w(v); break;
		case 0xc060: brickzn_rombank_w(v); break;
		case 0xc0a0: brickzn_palbank_w(v); break;
		}
	} else {
		switch (a) {
		case 0xc040: brickzn_rombank_w(v); break;
		case 0xc060: brickzn_sprbank_w(v); break;
		case 0xc0a0: brickzn_multi_w(v); break;
		case 0xc0c0: brickzn_prot2_w(v); break;
		}
	}
}

// ---- Hard Head 2 ----
static uint8_t hh2_read(uint16_t a)
{
	switch (a) {
	case 0xc000: return port8(P_P1);
	case 0xc001: return port8(P_P2);
	case 0xc002: return port8(P_DSW1);
	case 0xc003: return port8(P_DSW2);
	case 0xc080: return (uint8_t)((port8(P_BUTTONS) & ~0x40) | (vblank() ? 0x40 : 0));
	}
	return 0;
}
static void hh2_rambank(int b) { t->rambank = (uint8_t)b; map_ram(); }
static void hh2_write(uint16_t a, uint8_t v)
{
	if (a >= 0xe000) { t->spr[t->spritebank * 0x2000 + (a - 0xe000)] = v; return; }
	if (a >= 0xc800) { t->protram[t->rambank * 0x2000 + (a - 0xc800)] = v; return; }
	if (a >= 0xc600) { pal_w(a - 0xc600, v); return; }
	switch (a) {
	case 0xc200: t->spritebank = (v >> 1) & 1; map_ram(); break;
	case 0xc280: case 0xc28c: set_bank(v & 0x0f); t->rombank = v; break;
	case 0xc300: t->flip = v & 1; break;
	case 0xc380: t->nmi_enable = v & 1; break;
	case 0xc500: t->soundlatch = v; break;
	case 0xc50f: t->spritebank = 1; map_ram(); break;
	case 0xc508: t->spritebank = 0; map_ram(); break;
	case 0xc507: case 0xc556: case 0xc560: hh2_rambank(1); break;
	case 0xc522: case 0xc528: case 0xc533: hh2_rambank(0); break;
	}
}

// ---- Star Fighter ----
static uint8_t sf_read(uint16_t a)
{
	switch (a) {
	case 0xc000: return port8(P_P1);
	case 0xc001: return port8(P_P2);
	case 0xc002: return port8(P_DSW1);
	case 0xc003: return port8(P_DSW2);
	case 0xc080: return (uint8_t)((port8(P_CHEATS) & ~0x40) | (vblank() ? 0x40 : 0));
	}
	return 0;
}
static void sf_write(uint16_t a, uint8_t v)
{
	if (a >= 0xe000) { t->spr[t->spritebank * 0x2000 + (a - 0xe000)] = v; return; }
	if (a >= 0xc800) { t->ram[a - 0xc800] = v; return; }
	if (a >= 0xc600) { pal_w(a - 0xc600, v); return; }
	if (a == 0xc200) { t->spritebank = t->spritebank_latch; map_ram(); }
	else if (a >= 0xc280 && a < 0xc300) t->rombank_latch = v;
	else if (a == 0xc300) t->flip = v & 1;
	else if (a >= 0xc380 && a < 0xc400) {
		t->spritebank_latch = (v >> 2) & 1;
		t->nmi_enable = (v >> 5) & 1;
	} else if (a >= 0xc400 && a < 0xc480) {   // starfigh_leds_w: + the ROM bank from the latch
		t->gfxbank = (v & 0x08) ? 4 : 0;
		set_bank(t->rombank_latch & 0x0f);
		t->rombank = t->rombank_latch;
	} else if (a == 0xc500) {
		if (!(t->rombank_latch & 0x20))
			t->soundlatch = v;
	}
}

// ---- Spark Man ----
static uint8_t sm_read(uint16_t a)
{
	switch (a) {
	case 0xc000: return port8(P_P1);
	case 0xc001: return port8(P_P2);
	case 0xc002: return port8(P_DSW1);
	case 0xc003: return port8(P_DSW2);
	case 0xc080: case 0xc081: return port8(P_BUTTONS);
	case 0xc0a3: return (t->frame & 1) ? 0x80 : 0;   // sparkman_c0a3_r
	}
	return 0;
}
static void sm_write(uint16_t a, uint8_t v)
{
	if (a >= 0xe000) { t->spr[t->spritebank * 0x2000 + (a - 0xe000)] = v; return; }
	if (a >= 0xc800) { if (!t->write_disable) t->ram[a - 0xc800] = v; return; }
	if (a >= 0xc600) { pal_w(a - 0xc600, v); return; }
	if (a >= 0xc200 && a < 0xc280) {   // sparkman_spritebank_w
		t->spritebank = (uint8_t)(((v >> 1) & 1) | ((v << 1) & 2));
		if ((t->spritebank_latch >> 1) & 1)
			t->spritebank ^= 3;
		map_ram();
	} else if (a >= 0xc280 && a < 0xc300) t->rombank_latch = v;
	else if (a >= 0xc300 && a < 0xc380) {
		t->flip = v & 1;
		t->spritebank_latch = (v >> 4) & 3;
	} else if (a >= 0xc380 && a < 0xc400) {
		t->write_disable = v & 1;
		t->nmi_enable = (v >> 5) & 1;
	} else if (a >= 0xc400 && a < 0xc480) {
		set_bank(t->rombank_latch & 0x0f);
		t->rombank = t->rombank_latch;
	} else if (a >= 0xc500 && a < 0xc580) {
		if (!(t->rombank_latch & 0x20))
			t->soundlatch = v;
	}
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000)
		return 0;   // (an unmapped bank page)
	switch (s_m) {
	case M_HARDHEAD: return hh_read(a);
	case M_RRANGER: return rr_read(a);
	case M_BRICKZN: case M_BRICKZN11: return bz_read(a);
	case M_HARDHEA2: return hh2_read(a);
	case M_STARFIGH: return sf_read(a);
	default: return sm_read(a);
	}
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000)
		return;
	switch (s_m) {
	case M_HARDHEAD: hh_write(a, v); break;
	case M_RRANGER: rr_write(a, v); break;
	case M_BRICKZN: case M_BRICKZN11: bz_write(a, v); break;
	case M_HARDHEA2: hh2_write(a, v); break;
	case M_STARFIGH: sf_write(a, v); break;
	default: sm_write(a, v); break;
	}
}
static uint8_t main_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0; }
static void main_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)port;
	(void)v;
	if (s_m == M_BRICKZN) {   // brickzn_io_map (16 bit port addresses)
		if (z->mem_ptr == 0x0000) t->paletteram_enab = 0;
		else if (z->mem_ptr == 0x00a1) t->paletteram_enab = 1;
	}
}

// ---- the sound CPU ----
static int snd_brickzn(void) { return s_m == M_BRICKZN || s_m == M_BRICKZN11 || s_m == M_HARDHEA2; }

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (snd_brickzn()) {
		if (a < 0xc000) return a < s_zrom_size ? s_zrom[a] : 0;
		if (a >= 0xe000 && a < 0xe800) return t->zram[a - 0xe000];
		if (a == 0xf800) return t->soundlatch;
		return 0;
	}
	if (a < 0x8000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a >= 0xc000 && a < 0xc800) return t->zram[a - 0xc000];
	if (a == 0xd800) return t->soundlatch;
	if (s_m != M_RRANGER) {
		if (a == 0xa000 || a == 0xa001) return rbx_ym_read(0, a & 1);
		if (a == 0xc800) return rbx_ym_read(0, 0);   // (status)
	}
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (snd_brickzn()) {
		if (a == 0xc000 || a == 0xc001) rbx_ym_write(0, a & 1, v);
		else if (a == 0xc002 || a == 0xc003) ay8910_write(&s_ay, a & 1, v);
		else if (a >= 0xe000 && a < 0xe800) t->zram[a - 0xe000] = v;
		else if (a == 0xf000) t->soundlatch2 = v;
		return;
	}
	if (a >= 0xc000 && a < 0xc800) t->zram[a - 0xc000] = v;
	else if (a == 0xd000) t->soundlatch2 = v;
	else if (s_m == M_RRANGER) {
		if (a == 0xa000 || a == 0xa001) rbx_ym_write(0, a & 1, v);
		else if (a == 0xa002 || a == 0xa003) rbx_ym_write(1, a & 1, v);
	} else {
		if (a == 0xa000 || a == 0xa001) rbx_ym_write(0, a & 1, v);
		else if (a == 0xa002 || a == 0xa003) ay8910_write(&s_ay, a & 1, v);
	}
}
static uint8_t snd_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0; }
static void snd_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- the PCM CPU (no RAM) ----
static uint8_t pcm_read(void *u, uint16_t a) { (void)u; return a < s_pcm_size ? s_pcm[a] : 0; }
static void pcm_write(void *u, uint16_t a, uint8_t v) { (void)u; (void)a; (void)v; }
static uint8_t pcm_in(z80 *z, uint8_t port) { (void)z; return port == 0 ? t->soundlatch2 : 0; }
static void pcm_out(z80 *z, uint8_t port, uint8_t v)
{
	if (port < 4 && s_ndev < MAX_DAC_EV) {
		s_dev[s_ndev].cyc = (uint16_t)(z->cyc - s_pcm_line0);
		s_dev[s_ndev].n = port;
		s_dev[s_ndev].v = v;
		s_ndev++;
	}
}

static void ym_irq(int state) { t->ym_irq = state; }

// ---- video (suna8_v.cpp) ----
static uint16_t *s_bm;            // 256 x 256, rows 16 .. 239 shown
static uint8_t s_rowmask[256];    // the text sprites' priority (whole rows)

static void tile8(const rbx_gfx *g, uint32_t code, int color, int fx, int fy, int sx, int sy, int masked)
{
	if (sx <= -8 || sx >= VIS_W || sy <= VIS_Y0 - 8 || sy >= VIS_Y0 + VIS_H)
		return;
	const uint8_t *src = g->pix + (size_t)rbx_wrap(code, g->count) * 64;
	const uint16_t base = (uint16_t)((color % 32) * 16);
	for (int y = 0; y < 8; y++) {
		const int py = sy + y;
		if (py < VIS_Y0 || py >= VIS_Y0 + VIS_H || (masked && s_rowmask[py]))
			continue;
		const uint8_t *row = src + (fy ? 7 - y : y) * 8;
		uint16_t *d = s_bm + py * 256;
		for (int x = 0; x < 8; x++) {
			const int px = sx + x;
			if (px < 0 || px >= VIS_W)
				continue;
			const uint8_t p = row[fx ? 7 - x : x];
			if (p != 0xf)
				d[px] = (uint16_t)(base + p);
		}
	}
}

#define MAX_X (384 - 8)
#define MAX_Y (264 - 8)

static void draw_text_sprites(const uint8_t *spriteram, int start, int end, int ypos, int write_mask)
{
	const int flip = s_snap->flip;
	int last = 0;
	for (int i = start; i < end && !last; i += 4) {
		const int y = spriteram[i + 0], code = spriteram[i + 1];
		int x = spriteram[i + 2], bank = spriteram[i + 3];
		if (~code & 0x80)
			continue;
		last = !(bank & 0x80);
		const int srcx = (code & 0xf) * 2, srcy = ((y & 0xf8) - (ypos & 0xf8) - 0x10) / 8;
		const int srcpg = (code >> 4) & 3;
		x = x - ((bank & 0x40) ? 0x100 : 0);
		bank = (bank & 0x3f) * 0x400;
		for (int ty = 0; ty < 2; ty++)
			for (int tx = 0; tx < 2; tx++) {
				const int addr = srcpg * 0x400 + ((srcx + tx) & 0x1f) * 0x20 + ((srcy + ty) & 0x1f);
				const int tile = spriteram[addr * 2 + 0], attr = spriteram[addr * 2 + 1];
				int fx = attr & 0x40, fy = attr & 0x80;
				int sx = x + tx * 8, sy = (0xf0 - ypos + ty * 8) & 0xff;
				if (flip) {
					sx = MAX_X - sx; fx = !fx;
					sy = MAX_Y - sy; fy = !fy;
				}
				tile8(&s_gfx[0], (uint32_t)(tile + (attr & 3) * 0x100 + bank), (attr >> 2) & 0xf, fx != 0, fy != 0, sx, sy, 0);
			}
	}
	if (write_mask) {
		int sy = (0xf0 - ypos) & 0xff;
		if (flip)
			sy = MAX_Y - sy - 8;
		for (int r = sy; r < sy + 0x10; r++)
			if (r >= 0 && r < 256)
				s_rowmask[r] = 1;
	}
}

static void draw_sprites(int which)
{
	const uint8_t *spriteram = s_snap->spr + which * 0x4000;
	const rbx_gfx *gx = &s_gfx[which];
	const int flip = s_snap->flip;
	int mx = 0;
	for (int i = 0x1d00; i < 0x2000; i += 4) {
		int srcpg, srcx, srcy, dimx, dimy;
		int gfxbank, colorbank = 0, flipx, flipy, multisprite;
		int y = spriteram[i + 0];
		const int code = spriteram[i + 1];
		int x = spriteram[i + 2];
		const int bank = spriteram[i + 3];
		int read_mask = 0;
		if (s_has_text) {
			read_mask = 1;
			if ((bank & 0xc0) == 0xc0) {
				const int text_list = (i - 0x1d00) & 0x20;
				const int text_start = text_list ? 0x19c0 : 0x1980;
				draw_text_sprites(spriteram, text_start, text_start + 0x80, y, text_list == 0);
				continue;
			}
			flipx = flipy = 0;
			gfxbank = bank & 0x3f;
			if (code & 0x80) {
				dimx = 2; dimy = 32;
				srcx = (code & 0xf) * 2; srcy = 0;
				srcpg = (code >> 4) & 3;
			} else {
				dimx = 2; dimy = 2;
				srcx = (code & 0xf) * 2; srcy = ((code >> 5) & 3) * 8 + 6;
				srcpg = (code >> 4) & 1;
			}
			multisprite = (code & 0x80) && (code & 0x40);
		} else {
			switch (code & 0xc0) {
			case 0xc0:
				dimx = 4; dimy = 32;
				srcx = (code & 0xe) * 2; srcy = 0;
				flipx = code & 1; flipy = 0;
				gfxbank = bank & 0x1f;
				srcpg = (code >> 4) & 3;
				break;
			case 0x80:
				dimx = 2; dimy = 32;
				srcx = (code & 0xf) * 2; srcy = 0;
				flipx = flipy = 0;
				gfxbank = bank & 0x1f;
				srcpg = (code >> 4) & 3;
				break;
			case 0x40:
				dimx = 4; dimy = 4;
				srcx = (code & 0xe) * 2;
				flipx = code & 1;
				flipy = bank & 0x10;
				srcy = (((bank & 0x80) >> 4) + (bank & 0x04) + ((~bank >> 4) & 2)) * 2;
				srcpg = ((code >> 4) & 3) + 4;
				gfxbank = bank & 3;
				if (s_gbtype == GB_BRICKZN)
					gfxbank += 4;
				else if (s_gbtype == GB_STARFIGH && gfxbank == 3)
					gfxbank += s_snap->gfxbank;
				colorbank = (bank & 8) >> 3;
				break;
			default:
				dimx = 2; dimy = 2;
				srcx = (code & 0xf) * 2;
				flipx = flipy = 0;
				srcy = (((bank & 0x80) >> 4) + (bank & 0x04) + ((~bank >> 4) & 3)) * 2;
				srcpg = (code >> 4) & 3;
				gfxbank = bank & 3;
				if (s_gbtype == GB_STARFIGH && gfxbank == 3)
					gfxbank += s_snap->gfxbank;
				break;
			}
			multisprite = (code & 0x80) && (bank & 0x80);
		}
		x = x - ((bank & 0x40) ? 0x100 : 0);
		y = (0x100 - y - dimy * 8) & 0xff;
		if (multisprite) {
			mx += dimx * 8;
			x = mx;
		} else
			mx = x;
		gfxbank *= 0x400;
		for (int ty = 0; ty < dimy; ty++)
			for (int tx = 0; tx < dimx; tx++) {
				const int addr = srcpg * 0x400 + ((srcx + (flipx ? dimx - tx - 1 : tx)) & 0x1f) * 0x20 +
				                 ((srcy + (flipy ? dimy - ty - 1 : ty)) & 0x1f);
				const int tile = spriteram[addr * 2 + 0], attr = spriteram[addr * 2 + 1];
				int tfx = (attr & 0x40) != 0, tfy = (attr & 0x80) != 0;
				int sx = x + tx * 8, sy = (y + ty * 8) & 0xff;
				if (flipx) tfx = !tfx;
				if (flipy) tfy = !tfy;
				if (flip) {
					sx = MAX_X - sx; tfx = !tfx;
					sy = MAX_Y - sy; tfy = !tfy;
				}
				const uint32_t c = (uint32_t)(tile + (attr & 3) * 0x100 + gfxbank);
				const int color = (((attr >> 2) & 0xf) ^ colorbank) + 0x10 * s_snap->palettebank;
				tile8(gx, c, color, tfx, tfy, sx, sy, read_mask);
			}
	}
}

static void suna_render(void)
{
	static uint16_t bm[256 * 256];
	s_bm = bm;
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < 512; i++) {
		const uint32_t p = s_snap->pen[i], r = (p >> 8) & 15, g = (p >> 4) & 15, b = p & 15;
		pal[i] = (r * 17) << 16 | (g * 17) << 8 | (b * 17);
	}
	for (int Y = VIS_Y0; Y < VIS_Y0 + VIS_H; Y++)
		for (int X = 0; X < VIS_W; X++)
			bm[Y * 256 + X] = 0xff;
	memset(s_rowmask, 0, sizeof(s_rowmask));
	draw_sprites(0);
	if (s_ngfx > 1)
		draw_sprites(1);
	for (int Y = 0; Y < VIS_H; Y++)
		memcpy(rbx_video.bitmap + Y * rbx_video.pitch, bm + (Y + VIS_Y0) * 256, VIS_W * sizeof(uint16_t));
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->pen, t->pen, sizeof(t->pen));
	s_snap->flip = t->flip;
	s_snap->palettebank = t->palettebank;
	s_snap->gfxbank = t->gfxbank;
	rbx_video_frame_done();
}

// ---- init ----
static uint8_t bitswap8(uint8_t v, int b7, int b6, int b5, int b4, int b3, int b2, int b1, int b0)
{
	return (uint8_t)(((v >> b7) & 1) << 7 | ((v >> b6) & 1) << 6 | ((v >> b5) & 1) << 5 | ((v >> b4) & 1) << 4 |
	                 ((v >> b3) & 1) << 3 | ((v >> b2) & 1) << 2 | ((v >> b1) & 1) << 1 | ((v >> b0) & 1));
}

static void init_hardhead(void)
{
	static const uint8_t swaptable[8] = { 1, 1, 0, 1, 1, 1, 1, 0 };
	for (int i = 0; i < 0x8000; i++) {
		const int table = ((i & 0x0c00) >> 10) | ((i & 0x4000) >> 12);
		if (swaptable[table])
			s_rom[i] = bitswap8(s_rom[i], 7, 6, 5, 3, 4, 2, 1, 0) ^ 0x58;
	}
}

static void brickzn_decrypt(void)
{
	static const uint8_t opcode_swaptable[8] = { 1, 1, 1, 0, 0, 1, 1, 0 };
	static const uint8_t data_swaptable[16] = { 1, 1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1 };
	for (int i = 0; i < 0x50000; i++) {
		const int opcode_swap = opcode_swaptable[((i & 0x00c) >> 2) | ((i & 0x040) >> 4)];
		const int data_swap = (i >= 0x8000) ? 0 : data_swaptable[(i & 0x003) | ((i & 0x008) >> 1) | ((i & 0x400) >> 7)];
		uint8_t x = s_rom[i];
		if (data_swap) {
			x = bitswap8(x, 7, 6, 5, 4, 3, 2, 0, 1);
			s_rom[i] = bitswap8(x, 7, 2, 3, 4, 5, 6, 1, 0) ^ 0x10;
		}
		if (opcode_swap)
			x ^= 0x80;
		if (opcode_swap || data_swap)
			x = bitswap8(x, 7, 2, 3, 4, 5, 6, 1, 0) ^ 0x10;
		s_dec[i] = x;
		if (i >= 0x10000)   // (the alternate data decryption, in the higher banks)
			s_rom[i + 0x40000] = s_rom[i] ^ 0x44;
	}
}

// the address lines' scrambling of hardhea2 / starfigh / sparkman (bits 6-7 or 7-8 swapped in the marked 4 KB blocks)
static void unscramble(const uint8_t *table, int hi_bit, int lo_bit)
{
	memcpy(s_dec, s_rom, s_rom_size);
	for (int i = 0; i < 0x50000; i++) {
		int addr = i;
		if (table[(i & 0xff000) >> 12]) {
			const int bh = (addr >> hi_bit) & 1, bl = (addr >> lo_bit) & 1;
			addr = (addr & ~((1 << hi_bit) | (1 << lo_bit))) | bl << hi_bit | bh << lo_bit;
		}
		s_rom[i] = s_dec[addr];
	}
}

static void init_hardhea2(void)
{
	static const uint8_t swaptable_a[0x50] = {
		1,1,1,1,0,0,1,1, 0,0,0,0,0,0,0,0,
		1,1,0,0,0,0,0,0,0,0,0,0,1,1,0,0,
		0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
		0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
		1,1,0,0,0,0,0,0,1,1,0,0,1,1,0,0 };
	unscramble(swaptable_a, 7, 6);
	static const uint8_t swaptable[32] = { 1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,1, 1,1,0,1,1,1,1,1,1,1,1,1,0,1,0,0 };
	static const uint8_t xortable[32] = {
		0x04,0x04,0x00,0x04,0x00,0x04,0x00,0x00,0x04,0x45,0x00,0x04,0x00,0x04,0x00,0x00,
		0x04,0x45,0x00,0x04,0x00,0x04,0x00,0x00,0x04,0x04,0x00,0x04,0x00,0x04,0x00,0x00 };
	for (int i = 0; i < 0x8000; i++) {
		const int table = (i & 1) | ((i & 0x400) >> 9) | ((i & 0x7000) >> 10);
		uint8_t x = bitswap8(s_rom[i], 7, 6, 5, 3, 4, 2, 1, 0) ^ 0x41 ^ xortable[table];
		if (swaptable[table])
			x = bitswap8(x, 5, 6, 7, 4, 3, 2, 1, 0);
		s_dec[i] = x;
	}
	static const uint8_t dswap[8] = { 1, 1, 0, 1, 0, 1, 1, 0 };
	for (int i = 0; i < 0x8000; i++)
		if (dswap[(i & 0x7000) >> 12])
			s_rom[i] = bitswap8(s_rom[i], 5, 6, 7, 4, 3, 2, 1, 0) ^ 0x41;
}

static void init_starfigh(void)
{
	static const uint8_t swaptable_a[0x50] = {
		1,1,1,1, 1,1,0,0, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 1,1,0,0, 0,0,0,0 };
	unscramble(swaptable_a, 7, 6);
	static const uint8_t swaptable[32] = { 0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0, 0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0 };
	static const uint8_t xortable[32] = {
		0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x01,0x41,0x01,0x00,0x00,0x00,0x00,
		0x01,0x01,0x41,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 };
	for (int i = 0; i < 0x8000; i++) {
		const int table = (i & 0x7c00) >> 10;
		uint8_t x = bitswap8(s_rom[i], 5, 6, 7, 3, 4, 2, 1, 0) ^ 0x45 ^ xortable[table];
		if (swaptable[table])
			x = bitswap8(x, 5, 6, 7, 4, 3, 2, 1, 0) ^ 0x04;
		s_dec[i] = x;
	}
	static const uint8_t dswap[8] = { 1, 1, 0, 1, 0, 1, 1, 0 };
	for (int i = 0; i < 0x8000; i++)
		if (dswap[(i & 0x7000) >> 12])
			s_rom[i] = bitswap8(s_rom[i], 5, 6, 7, 4, 3, 2, 1, 0) ^ 0x45;
	// MAME's patches
	s_dec[0x07c0] = 0xc9;   // c080 bit 7 protection check
	s_dec[0x2696] = 0xc9;   // work ram writes disable, corrupt next routine
	s_dec[0x4e9a] = 0x00;   // work ram writes disable, flip background sprite
}

static void init_sparkman(void)
{
	static const uint8_t swaptable_a[0x50] = {
		1,1,1,1, 0,0,1,1, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
		0,0,0,0, 0,0,0,0, 1,1,0,0, 0,0,0,0 };
	unscramble(swaptable_a, 8, 7);
	static const uint8_t swaptable[32] = { 0,0,0,0,0,0,0,0,0,0,0,0,1,1,0,1, 0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0 };
	static const uint8_t xortable[32] = {
		0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
		0,0,0,0,0,0,0,0,0,0,0x40,0,0,0,0,0 };
	for (int i = 0; i < 0x8000; i++) {
		const int table = (i & 0x7c00) >> 10;
		uint8_t x = bitswap8(s_rom[i], 5, 6, 7, 3, 4, 2, 1, 0) ^ 0x44 ^ xortable[table];
		if (swaptable[table])
			x = bitswap8(x, 5, 6, 7, 4, 3, 2, 1, 0) ^ 0x04;
		s_dec[i] = x;
	}
	static const uint8_t dswap[8] = { 1, 1, 1, 0, 1, 1, 0, 1 };
	for (int i = 0; i < 0x8000; i++)
		if (dswap[(i & 0x7000) >> 12])
			s_rom[i] = bitswap8(s_rom[i], 5, 6, 7, 4, 3, 2, 1, 0) ^ 0x44;
	// MAME's patches: c083 bit 7 protection
	s_dec[0x0ee0] = s_dec[0x0ee1] = s_dec[0x0ee2] = 0x00;
	s_dec[0x1ac3] = s_dec[0x1ac4] = s_dec[0x1ac5] = 0x00;
}

static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t),
                    uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t), const uint8_t **map, const uint8_t *op)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = in;
	z->port_out = out;
	z->read_map = map;
	z->op_rom = op;
	z->int_data = 0xff;
}

static void remap_all(void)
{
	map_bank();
	map_ram();
	set_opcodes();
}

static void suna_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->smp_pos = -1;
	if (s_m == M_BRICKZN || s_m == M_BRICKZN11) {   // MACHINE_RESET brickzn
		t->protection_val = t->prot2 = t->prot2_prev = 0xff;
		t->paletteram_enab = 1;
	}
	z_setup(&s_main, main_read, main_write, main_in, main_out, s_mmap, NULL);
	z_setup(&s_snd, snd_read, snd_write, snd_in, snd_out, s_zmap, NULL);
	if (s_has_pcm)
		z_setup(&s_pcmz, pcm_read, pcm_write, pcm_in, pcm_out, s_pmap, NULL);
	t->bank_entry = 0xff;   // (forces the mapping)
	set_bank(0);
	map_ram();
	set_opcodes();
	rbx_ym_reset(0);
	if (s_m == M_RRANGER)
		rbx_ym_reset(1);
	else
		ay8910_reset(&s_ay);
}

static void suna_exit(void);

static void soft_reset(void)   // (the watchdog: the devices reset, the RAM kept)
{
	__typeof__(*t) *k = malloc(sizeof(*t));
	if (!k)
		return;
	memcpy(k, t, sizeof(*t));
	suna_reset();
	memcpy(t->ram, k->ram, sizeof(t->ram));
	memcpy(t->protram, k->protram, sizeof(t->protram));
	memcpy(t->spr, k->spr, sizeof(t->spr));
	memcpy(t->pal, k->pal, sizeof(t->pal));
	memcpy(t->pen, k->pen, sizeof(t->pen));
	memcpy(t->zram, k->zram, sizeof(t->zram));
	t->frame = k->frame;
	t->cpu_frac = k->cpu_frac;
	t->snd_frac = k->snd_frac;
	t->ym_frac = k->ym_frac;
	t->ay_frac = k->ay_frac;
	free(k);
}

static void ym_port_a(uint8_t v) { rranger_play_samples_w(v); }
static void ym_port_b(uint8_t v) { samples_number_w(v); }

static int suna_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	s_m = !strcmp(mach, "rranger") ? M_RRANGER : !strcmp(mach, "brickzn11") ? M_BRICKZN11 : !strcmp(mach, "brickzn") ? M_BRICKZN :
	      !strcmp(mach, "hardhea2") ? M_HARDHEA2 : !strcmp(mach, "starfigh") ? M_STARFIGH : !strcmp(mach, "sparkman") ? M_SPARKMAN :
	      M_HARDHEAD;
	s_init = !strcmp(init, "hardhead") ? I_HARDHEAD : !strcmp(init, "hardhedb") ? I_HARDHEDB : !strcmp(init, "brickzn") ? I_BRICKZN :
	         !strcmp(init, "brickznv5") ? I_BRICKZNV5 : !strcmp(init, "brickznv4") ? I_BRICKZNV4 :
	         !strcmp(init, "brickzn11") ? I_BRICKZN11 : !strcmp(init, "hardhea2") ? I_HARDHEA2 :
	         !strcmp(init, "starfigh") ? I_STARFIGH : !strcmp(init, "sparkman") ? I_SPARKMAN : I_NONE;
	s_has_text = s_m == M_HARDHEAD || s_m == M_RRANGER;
	s_has_pcm = s_m == M_BRICKZN || s_m == M_BRICKZN11 || s_m == M_HARDHEA2;
	s_has_samples = !s_has_pcm;
	s_banked_spr = !s_has_text;
	s_gbtype = (s_m == M_BRICKZN || s_m == M_BRICKZN11 || s_m == M_HARDHEA2) ? GB_BRICKZN : s_m == M_STARFIGH ? GB_STARFIGH : GB_SPARKMAN;
	s_ngfx = s_m == M_SPARKMAN ? 2 : 1;
	s_spinner = s_init == I_BRICKZNV4 || s_init == I_BRICKZN11;
	s_snd_clock = (s_m == M_HARDHEAD || s_m == M_RRANGER) ? 3000000 : 6000000;
	s_ym_clock = s_m == M_RRANGER ? 1500000 : 3000000;
	s_snd_irq_period = s_snd_clock / 240;   // (the periodic irq0 at 4 x 60 Hz)

	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_pcm = s_has_pcm ? rbx_region("pcm", &s_pcm_size) : NULL;
	uint32_t g1s = 0, g2s = 0, ss = 0;
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *g2 = s_ngfx > 1 ? rbx_region("gfx2", &g2s) : NULL;
	const uint8_t *smp = s_has_samples ? rbx_region("samples", &ss) : NULL;
	if (!s_rom || !s_zrom || !g1 || (s_has_pcm && !s_pcm) || (s_ngfx > 1 && !g2) || (s_has_samples && !smp) ||
	    s_rom_size < 0x48000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// the decryption
	free(s_dec);
	s_dec = NULL;
	free(s_op[0]);
	free(s_op[1]);
	s_op[0] = s_op[1] = NULL;
	const int need_dec = s_init == I_BRICKZN || s_init == I_BRICKZNV5 || s_init == I_BRICKZNV4 || s_init == I_HARDHEA2 ||
	                     s_init == I_STARFIGH || s_init == I_SPARKMAN;
	if (need_dec || s_init == I_HARDHEDB) {
		s_op[0] = (uint8_t *)calloc(1, 0x10000);
		if (s_m == M_BRICKZN)
			s_op[1] = (uint8_t *)calloc(1, 0x10000);
		if (need_dec)
			s_dec = (uint8_t *)calloc(1, s_rom_size);
		if (!s_op[0] || (s_m == M_BRICKZN && !s_op[1]) || (need_dec && !s_dec)) {
			rbx_fail("%s: out of memory", g->set);
			suna_exit();
			return -1;
		}
	}
	if ((need_dec && s_init != I_BRICKZN && s_init != I_BRICKZNV5 && s_init != I_BRICKZNV4 && s_rom_size < 0x50000) ||
	    (s_m == M_BRICKZN && s_rom_size < 0x90000) || (s_init == I_HARDHEDB && s_rom_size < 0x50000)) {
		rbx_fail("%s: ROM regions missing", g->set);
		suna_exit();
		return -1;
	}
	switch (s_init) {
	case I_HARDHEAD: init_hardhead(); break;
	case I_HARDHEDB: memcpy(s_op[0], s_rom + 0x48000, 0x8000); break;
	case I_BRICKZN: case I_BRICKZNV5: case I_BRICKZNV4: {
		brickzn_decrypt();
		// MAME's patches (the ROM banking / the jp $c800 / the NMI)
		static const uint16_t p[3][6] = {
			{ 0x11cc, 0x335b, 0x1442, 0x24c6, 0x25a4, 0 },
			{ 0x11bb, 0x3349, 0x1431, 0x24b5, 0x2593, 0 },
			{ 0x1190, 0x3337, 0x1406, 0x2487, 0x256c, 0 } };
		const uint16_t *q = p[s_init == I_BRICKZN ? 0 : s_init == I_BRICKZNV5 ? 1 : 2];
		s_dec[q[0]] = s_dec[q[0] + 1] = s_dec[q[0] + 2] = 0x00;   // LD ($C040),A -> NOP
		s_dec[q[1]] = 0xc9;   // RET Z -> RET
		s_dec[q[2]] = 0xc9;   // HALT -> RET
		s_dec[q[3]] = 0x00;   // HALT -> NOP
		s_dec[q[4]] = 0x00;
		memcpy(s_op[0], s_dec, 0x8000);   // (opcodes low: entry 0 the decrypted, entry 1 the data)
		memcpy(s_op[1], s_rom, 0x8000);
		break;
	}
	case I_HARDHEA2: init_hardhea2(); break;
	case I_STARFIGH: init_starfigh(); break;
	case I_SPARKMAN: init_sparkman(); break;
	default: break;
	}
	if (s_op[0] && s_m != M_BRICKZN && s_dec)
		memcpy(s_op[0], s_dec, 0x8000);
	// the samples (suna8_a.cpp sound_start)
	free(s_smp);
	s_smp = NULL;
	s_nsmp = 0;
	if (s_has_samples) {
		const int len = (int)ss * 2;
		s_smp = (int16_t *)malloc((size_t)len * sizeof(int16_t));
		if (!s_smp) {
			rbx_fail("%s: out of memory", g->set);
			suna_exit();
			return -1;
		}
		for (int i = 0; i < len; i++)
			s_smp[i] = (int16_t)((int8_t)((((smp[i / 2] << ((i & 1) ? 0 : 4)) & 0xf0) ^ 0x80)) * 0x100);
		s_nsmp = len / SAMPLE_LEN;
	}
	// graphics: 8x8x4, two bitplanes in each half
	{
		static const uint32_t xo[8] = { 3, 2, 1, 0, 11, 10, 9, 8 };
		static const uint32_t yo[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
		uint32_t pl[4];
		const uint8_t *gr[2] = { g1, g2 };
		const uint32_t gs[2] = { g1s, g2s };
		for (int k = 0; k < s_ngfx; k++) {
			const uint32_t half = gs[k] / 2 * 8;
			pl[0] = half; pl[1] = half + 4; pl[2] = 0; pl[3] = 4;
			const rbx_gfx_layout l = { 8, 8, 4, pl, xo, yo, 128 };
			if (rbx_gfx_decode(&s_gfx[k], &l, gr[k], gs[k] / 2)) {
				rbx_fail("%s: graphics", g->set);
				suna_exit();
				return -1;
			}
		}
	}
	// sound chips
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	int rc = 0;
	if (s_m == M_RRANGER) {
		yc.type = RBX_YM2203;
		yc.clock = s_ym_clock;
		yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 230;   // (0.9)
		yc.port_a_write = ym_port_a;
		yc.port_b_write = ym_port_b;
		rc = rbx_ym_init(0, &yc);
		yc.port_a_write = NULL;
		yc.port_b_write = NULL;
		rc = rc || rbx_ym_init(1, &yc);
	} else {
		yc.type = RBX_YM3812;
		yc.clock = s_ym_clock;
		yc.gain[0] = 256;
		if (s_has_pcm)
			yc.irq = ym_irq;
		rc = rbx_ym_init(0, &yc);
		const int ayg = s_m == M_STARFIGH ? 128 : s_has_pcm ? 84 : 77;   // (0.5 / 0.33 / 0.3)
		ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, ayg, 4, 0);
		if (s_has_samples) {
			s_ay.port_a_write = ay_port_a;
			s_ay.port_b_write = ay_port_b;
		}
	}
	s_rate = rbx_ym_rate(0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (rc || !s_snap || rbx_audio_setup(s_rate) || rbx_video_setup(VIS_W, VIS_H, 512)) {
		rbx_fail("%s: out of memory", g->set);
		suna_exit();
		return -1;
	}
	// memory maps
	memset(s_mmap, 0, sizeof(s_mmap));
	for (int p = 0; p < 0x80; p++)
		s_mmap[p] = s_rom + p * 256;
	memset(s_zmap, 0, sizeof(s_zmap));
	const uint32_t zend = snd_brickzn() ? 0xc000 : 0x8000;
	for (uint32_t p = 0; p * 256 < zend && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	memset(s_pmap, 0, sizeof(s_pmap));
	for (uint32_t p = 0; s_pcm && p < 256 && p * 256 + 256 <= s_pcm_size; p++)
		s_pmap[p] = s_pcm + p * 256;
	{
		static const char *const n[P_NPORTS] = { "P1", "P2", "DSW1", "DSW2", "BUTTONS", "CHEATS" };
		for (int i = 0; i < P_NPORTS; i++) {
			s_port[i] = rbx_port_find(n[i]);
			s_cover[i] = 0;
			for (int k = 0; g->ports[k].tag; k++)
				if (!strcmp(g->ports[k].tag, n[i]))
					for (int f = g->ports[k].first; f < g->ports[k].first + g->ports[k].count; f++)
						s_cover[i] |= (uint8_t)g->fields[f].mask;
		}
	}
	suna_reset();
	return 0;
}

static void suna_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gfx[0]);
	rbx_gfx_free(&s_gfx[1]);
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_dec);
	s_dec = NULL;
	free(s_op[0]);
	free(s_op[1]);
	s_op[0] = s_op[1] = NULL;
	free(s_smp);
	s_smp = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

// ---- the frame ----
static void sound_line(void)
{
	// the sound CPU
	const int cs = rbx_line_cycles(&t->snd_frac, s_snd_clock, FRAME_MHZ, LINES);
	if (s_has_pcm) {
		z80_run(&s_snd, s_snd.cyc + (unsigned long)cs, &t->ym_irq, 0);
	} else {
		const unsigned long end = s_snd.cyc + (unsigned long)cs;
		while ((long)(s_snd.cyc - end) < 0) {
			const uint32_t left = s_snd_irq_period - t->snd_irq_cnt;
			const unsigned long stop = (long)(end - s_snd.cyc) > (long)left ? s_snd.cyc + left : end;
			const unsigned long c0 = s_snd.cyc;
			z80_run(&s_snd, stop, &t->snd_irq, 1);
			t->snd_irq_cnt += (uint32_t)(s_snd.cyc - c0);
			if (t->snd_irq_cnt >= s_snd_irq_period) {
				t->snd_irq_cnt -= s_snd_irq_period;
				t->snd_irq = 1;   // (irq0_line_hold)
			}
		}
	}
	// the PCM CPU
	int pc = 0;
	s_ndev = 0;
	if (s_has_pcm) {
		pc = cs;   // (6 MHz as the sound CPU)
		s_pcm_line0 = s_pcmz.cyc;
		int none = 0;
		z80_run(&s_pcmz, s_pcmz.cyc + (unsigned long)pc, &none, 0);
	}
	// the chips
	const uint32_t yclk = (uint32_t)rbx_line_cycles(&t->ym_frac, s_ym_clock, FRAME_MHZ, LINES);
	int32_t ym[64], ay[64];
	memset(ym, 0, sizeof(ym));
	const int n = rbx_ym_advance(0, yclk, ym, 64);
	if (s_m == M_RRANGER)
		rbx_ym_advance(1, yclk, ym, 64);
	int m = 0;
	if (s_m != M_RRANGER) {
		const uint32_t aclk = (uint32_t)rbx_line_cycles(&t->ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		memset(ay, 0, sizeof(ay));
		m = ay8910_render(&s_ay, aclk, ay, 64);
	}
	const uint32_t step = (uint32_t)(((uint64_t)SAMPLE_HZ << 16) / s_rate);
	int ev = 0;
	for (int k = 0; k < n; k++) {
		int32_t v = ym[k];
		if (m)
			v += ay[k * m / n];
		if (s_has_samples && t->smp_pos >= 0) {
			v += s_smp[t->smp_pos] / 2;   // (0.5)
			t->smp_frac += step;
			t->smp_pos += (int32_t)(t->smp_frac >> 16);
			t->smp_frac &= 0xffff;
			if ((uint32_t)t->smp_pos >= t->smp_end)
				t->smp_pos = -1;
		}
		if (s_has_pcm) {
			while (ev < s_ndev && (int64_t)s_dev[ev].cyc * 2 * n <= (int64_t)(2 * k + 1) * pc) {
				t->dac[s_dev[ev].n] = s_dev[ev].v;
				ev++;
			}
			// DAC_4BIT_R2R x 4 at 0.17 (unsigned: v / 16 of the -1 .. +1 range)
			const int sum = (t->dac[0] & 15) + (t->dac[1] & 15) + (t->dac[2] & 15) + (t->dac[3] & 15);
			v += (sum - 32) * 32767 * 17 / (100 * 8);
		}
		rbx_audio_put(v);
	}
	for (; ev < s_ndev; ev++)
		t->dac[s_dev[ev].n] = s_dev[ev].v;
}

static void suna_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int scan_irq = s_m == M_HARDHEA2 || s_m == M_STARFIGH || s_m == M_SPARKMAN;
	if (s_m == M_BRICKZN || s_m == M_BRICKZN11)
		for (int p = 0; p < 2; p++)   // (PORT_REVERSE)
			t->dial[p] = (uint8_t)(t->dial[p] - rbx_dial(p + 1, 5, s_spinner));
	for (int line = 0; line < LINES; line++) {
		scanline = line;
		if (line == VBLANK_LINE) {
			vblank_capture();
			t->main_irq = 1;   // (irq0_line_hold)
			t->frame++;
		} else if (line == 112 && scan_irq && t->nmi_enable)
			z80_gen_nmi(&s_main);
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES), &t->main_irq, 1);
		sound_line();
		if (t->wd_left > 0 && --t->wd_left == 0)
			soft_reset();
	}
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t),
                   const uint8_t **map)
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = in;
		c.port_out = out;
		c.userdata = NULL;
		c.read_map = map;
		c.op_rom = NULL;
		*z = c;
	}
	return rc;
}

static int suna_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "suna", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "suna_main", &s_main, load, main_read, main_write, main_in, main_out, s_mmap);
	rc |= z_state(ctx, "suna_snd", &s_snd, load, snd_read, snd_write, snd_in, snd_out, s_zmap);
	if (s_has_pcm)
		rc |= z_state(ctx, "suna_pcm", &s_pcmz, load, pcm_read, pcm_write, pcm_in, pcm_out, s_pmap);
	rc |= rbx_ym_state(0, ctx, load);
	if (s_m == M_RRANGER)
		rc |= rbx_ym_state(1, ctx, load);
	else
		rc |= rbx_state_io(ctx, "suna_ay", &s_ay, ay8910_state_size());
	if (!rc && load)
		remap_all();
	return rc ? -1 : 0;
}

static int suna_save(void *ctx) { return suna_state(ctx, 0); }
static int suna_load(void *ctx) { return suna_state(ctx, 1); }
static int suna_supported(const char *machine)
{
	static const char *const ok[] = { "hardhead", "rranger", "brickzn11", "brickzn", "hardhea2", "starfigh", "sparkman" };
	// (not hardhea2b: MAME's not working)
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_suna8 = { "SunA 8 Bit", suna_init, suna_exit, suna_reset, suna_frame, suna_save, suna_load,
                                   suna_supported, suna_render, NULL };
