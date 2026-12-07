/*  Sega Zaxxon hardware (Zaxxon and its bootleg Jackson, Super Zaxxon, Future Spy, Razzmatazz, Ixion, Congo Bongo /
    Tip Top). Ported from MAME 0.289 src/mame/sega/zaxxon.cpp, zaxxon_v.cpp, zaxxon_a.cpp (BSD-3-Clause,
    copyright-holders: Nicola Salmoria, Stephane Humbert), with the Universal Sound Board of Razzmatazz / Ixion
    (machine/segausb.c).
    A Z80 at 3.04 MHz (Super Zaxxon / Ixion: 315-5013, Future Spy: 315-5061, Razzmatazz: 315-5098, the Japanese Zaxxon
    and Jackson: their own decryption), its IRQ at vblank held until the game clears it; a 256 x 4096 background
    pixmap from the tilemap ROMs, scrolled and skewed into the isometric view as MAME draws it, 32 x 32 sprites (Congo
    Bongo: written by its sprite DMA chip), a 32 x 32 character layer. 384 x 264 at 6.08 MHz, visible 256 x 224.
    Sound as MAME: Zaxxon / Super Zaxxon / Future Spy and Congo Bongo's drums play MAME's sample sets (samples/zaxxon.zip,
    samples/congo.zip; silent without them), Congo Bongo's Z80 with two SN76489A, Razzmatazz / Ixion's USB.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../machine/segacrpt.h"
#include "../../sound/sn76496.h"
#include "../../sound/samples.h"
#include "../machine/segausb.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3041250          // 48.66 MHz / 16
#define SND_HZ 4000000          // (Congo Bongo's sound Z80)
#define LINE_CYC 192            // 384 pixels at 6.0825 MHz = 192 CPU cycles
#define VTOTAL 264
#define VBEND 16
#define VBSTART 240
#define VIS_H (VBSTART - VBEND)
#define FRAME_MHZ 60000         // 6.0825 MHz / (384 x 264)
#define SAMP_RATE 50000
#define NCH 12
#define SND_IRQ_PERIOD 16384    // (SOUND_CLOCK / 16 / 16 / 16 / 4 in sound CPU cycles)
#define MIX_CAP 2048
// the main CPU starts this many cycles after the vblank (MAME 0.260's RAM traces of Zaxxon and Congo Bongo: their idle
// loop counters match with it, a cycle more or less does not)
#define START_DELAY 10

enum { M_ZAXXON, M_SZAXXON, M_SZAXXONE, M_FUTSPYE, M_RAZMATAZE, M_IXION, M_CONGO, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "zaxxon", "szaxxon", "szaxxone", "futspye", "razmataze", "ixion", "congo" };
enum { P_SW00, P_SW01, P_DSW02, P_DSW03, P_SW100, P_SW04, P_SW08, P_SW0C, P_COIN, P_SERVICE, P_NPORTS };

// ---- configuration ----
static int s_m, s_usb, s_congo;
static uint8_t *s_rom, *s_srom, *s_prom;
static uint32_t s_rom_size, s_srom_size, s_prom_size;
static uint8_t *s_op;                 // decrypted opcodes (64 KB, the encrypted sets), else NULL
static uint8_t *s_txg, *s_bgpix, *s_sprg;   // characters / background pixmap (pen) / sprites, a byte a pixel
static uint32_t s_ntx, s_nspr;
static const uint8_t *s_color_codes;
static const uint8_t *s_map[256], *s_smap[256];
static int s_port[P_NPORTS];
static z80 s_z, s_sz;
static i8255_t s_ppi;
static sn76496_t s_sn[2];
static usb_t *s_usbd;
static uint32_t s_pal[513];
static int s_npal;
static int16_t *s_samp[NCH];
static uint32_t s_samp_len[NCH];
static int32_t *s_mix;
static int s_mix_n;

// ---- state ----
static struct zx_state {
	uint8_t ram[0x1000];
	uint8_t videoram[0x400], colorram[0x400], spriteram[0x100];
	uint8_t sram[0x800];              // (Congo Bongo's sound RAM)
	uint8_t latch[2];                 // the two LS259 outputs
	uint8_t int_enabled, coin_status[3], sound_state[3];
	uint8_t bg_enable, bg_color, fg_color, flip, congo_fg_bank, congo_color_bank, congo_custom[4];
	uint16_t bg_position;
	uint8_t soundlatch, coin_last, service_last;
	uint8_t dial_pos[2];
	uint16_t razmataz_counter;
	int irq, snd_irq;
	uint32_t snd_next;                // the sound IRQ's next time (sound CPU cycles)
	int8_t ch_idx[NCH];
	uint8_t ch_loop[NCH];
	uint32_t ch_pos[NCH];
	float ch_vol[NCH];
	uint64_t frac_snd, frac_samp, frac_usb;
	int64_t usb_tick;                 // the line's start in USB ticks
	unsigned long line_cyc;           // the main CPU's cycle count at the line's start (its target, not where it ran to)
	int usb_line_ticks;
	int dial_delta[2];
	uint8_t state_end;
} *t;

static struct {
	uint8_t videoram[0x400], colorram[0x400], spriteram[0x100];
	uint8_t bg_enable, bg_color, fg_color, flip, congo_fg_bank, congo_color_bank;
	uint16_t bg_position;
} *s_snap;

static uint8_t port8(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0; }

// ---- the LS259s ----
static void latch0_changed(int bit, int v)
{
	if (bit <= 2) {   // (coin_enable_w)
		for (int n = 0; n < 3; n++)
			if (!((t->latch[0] >> n) & 1))
				t->coin_status[n] = 0;
		return;
	}
	if (s_congo) {
		if (bit == 5) t->bg_enable = (uint8_t)v;
		else if (bit == 6) t->flip = (uint8_t)!v;
		else if (bit == 7) { t->int_enabled = (uint8_t)v; if (!v) t->irq = 0; }
	} else if (bit == 6 && s_m != M_IXION)
		t->flip = (uint8_t)!v;
}
static void latch1_changed(int bit, int v)
{
	if (bit == 1) { t->fg_color = (uint8_t)(v * 0x80); return; }
	if (s_congo) {
		if (bit == 3) t->bg_color = (uint8_t)(v * 0x80);
		else if (bit == 6) t->congo_fg_bank = (uint8_t)v;
		else if (bit == 7) t->congo_color_bank = (uint8_t)v;
	} else {
		if (bit == 0) { t->int_enabled = (uint8_t)v; if (!v) t->irq = 0; }
		else if (bit == 6) t->bg_color = (uint8_t)(v * 0x80);
		else if (bit == 7) t->bg_enable = (uint8_t)v;
	}
}
static void latch_w(int which, int bit, int d)
{
	const uint8_t old = t->latch[which];
	t->latch[which] = (uint8_t)((old & ~(1 << bit)) | ((d & 1) << bit));
	if (old != t->latch[which]) {
		if (which) latch1_changed(bit, d & 1);
		else latch0_changed(bit, d & 1);
	}
}
static void latch_clear(void)   // (device_reset: clear_outputs(0) from the arbitrary 0xff)
{
	for (int w = 0; w < 2; w++) {
		t->latch[w] = 0xff;
		for (int b = 0; b < 8; b++)
			latch_w(w, b, 0);
	}
}

// ---- samples (zaxxon_a.cpp) ----
static void samp_start(int ch, int idx, int loop)
{
	if (!s_samp[idx]) return;
	t->ch_idx[ch] = (int8_t)idx;
	t->ch_pos[ch] = 0;
	t->ch_loop[ch] = (uint8_t)loop;
}
static void samp_stop(int ch) { t->ch_idx[ch] = -1; }
static int samp_playing(int ch) { return t->ch_idx[ch] >= 0; }

static void zaxxon_sound_a_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[0];
	t->sound_state[0] = data;
	t->ch_vol[10] = t->ch_vol[11] = 0.5f + 0.157f * (float)(data & 0x03);
	if ((diff & 0x04) && !(data & 0x04)) samp_start(10, 10, 1);
	if ((diff & 0x04) && (data & 0x04)) samp_stop(10);
	if ((diff & 0x08) && !(data & 0x08)) samp_start(11, 11, 1);
	if ((diff & 0x08) && (data & 0x08)) samp_stop(11);
	if ((diff & 0x10) && !(data & 0x10)) samp_start(0, 0, 1);
	if ((diff & 0x10) && (data & 0x10)) samp_stop(0);
	if ((diff & 0x20) && !(data & 0x20)) samp_start(1, 1, 0);
	if ((diff & 0x40) && !(data & 0x40)) samp_start(2, 2, 1);
	if ((diff & 0x40) && (data & 0x40)) samp_stop(2);
	if ((diff & 0x80) && !(data & 0x80)) samp_start(3, 3, 1);
	if ((diff & 0x80) && (data & 0x80)) samp_stop(3);
}
static void zaxxon_sound_b_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[1];
	t->sound_state[1] = data;
	if ((diff & 0x10) && !(data & 0x10)) samp_start(4, 4, 0);
	if ((diff & 0x20) && !(data & 0x20) && !samp_playing(5)) samp_start(5, 5, 0);
	if ((diff & 0x80) && !(data & 0x80)) samp_start(6, 6, 0);
}
static void zaxxon_sound_c_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[2];
	t->sound_state[2] = data;
	if ((diff & 0x01) && !(data & 0x01)) samp_start(7, 7, 0);
	if ((diff & 0x04) && !(data & 0x04)) samp_start(8, 8, 0);
	if ((diff & 0x08) && !(data & 0x08) && !samp_playing(9)) samp_start(9, 9, 0);
}
static void congo_sound_b_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[1];
	t->sound_state[1] = data;
	if ((diff & 0x02) && !(data & 0x02) && !samp_playing(0)) samp_start(0, 0, 0);
}
static void congo_sound_c_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[2];
	t->sound_state[2] = data;
	for (int b = 0; b < 4; b++) {   // (bass drum, conga low / high, rim: channels 1-4)
		const uint8_t m = (uint8_t)(1 << b);
		if ((diff & m) && !(data & m)) samp_start(b + 1, b + 1, 0);
		if ((diff & m) && (data & m)) samp_stop(b + 1);
	}
}
static uint8_t congo_ppi_pa(void *u) { (void)u; return t->soundlatch; }

static int32_t samp_mix(void)
{
	float s = 0;
	for (int c = 0; c < NCH; c++) {
		const int idx = t->ch_idx[c];
		if (idx < 0) continue;
		s += (float)s_samp[idx][t->ch_pos[c]] * t->ch_vol[c];
		if (++t->ch_pos[c] >= s_samp_len[idx]) {
			if (t->ch_loop[c]) t->ch_pos[c] = 0;
			else t->ch_idx[c] = -1;
		}
	}
	return (int32_t)(s * 0.25f);
}

// ---- the USB (Razzmatazz, Ixion) ----
static void usb_put(int32_t v)
{
	if (s_mix_n < MIX_CAP)
		s_mix[s_mix_n++] = v;
}
static int64_t main_tick(void)   // (the main CPU's time in USB ticks)
{
	const unsigned long d = s_z.cyc - t->line_cyc;
	return t->usb_tick + (int64_t)d * t->usb_line_ticks / LINE_CYC;
}

// ---- the main CPU ----
static uint8_t razmataz_dial(int n)
{
	const uint8_t delta = (uint8_t)t->dial_delta[n];
	if (delta < 0x80) {
		t->dial_pos[n] = (uint8_t)(t->dial_pos[n] - delta);
		return (uint8_t)(t->dial_pos[n] << 1 | 1);
	}
	t->dial_pos[n] = (uint8_t)(t->dial_pos[n] + delta);
	return (uint8_t)(t->dial_pos[n] << 1);
}
static uint8_t sw100(void)
{
	if (s_port[P_SW100] < 0)
		return 0;
	rbx_port_custom(s_port[P_SW100], 0xe0, (uint32_t)(t->coin_status[0] << 5 | t->coin_status[1] << 6 | t->coin_status[2] << 7));
	return (uint8_t)rbx_port_read(s_port[P_SW100]);
}
static uint8_t sw00(void)
{
	if (s_m == M_RAZMATAZE || s_m == M_IXION)
		return razmataz_dial(0);
	return port8(P_SW00);
}

static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (s_congo) {
		if ((a & 0xe000) != 0xc000) return 0;
		if ((a & 0x38) == 0) return port8(P_SW00 + (a & 3)) ;
		if ((a & 0x38) == 0x08) return sw100();
		return 0;
	}
	if ((a & 0xe000) == 0xc000) {
		if (s_m == M_RAZMATAZE) {
			if (a == 0xc80a) {
				const uint8_t r = (uint8_t)(t->razmataz_counter >> 8);
				t->razmataz_counter++;
				return r;
			}
			if ((a & 0x0700) == 0) {
				switch (a & 0x0c) {
				case 0x04: return port8(P_SW04);
				case 0x08: return razmataz_dial(1);
				case 0x0c: return port8(P_SW0C);
				}
			}
		}
		if ((a & 0x0700) == 0) {
			switch (a & 3) {
			case 0: return sw00();
			case 1: return port8(P_SW01);
			case 2: return port8(P_DSW02);
			default: return port8(P_DSW03);
			}
		}
		if ((a & 0x0700) == 0x0100) return sw100();
		return 0;
	}
	if ((a & 0xe000) == 0xe000) {
		if (s_usb) {
			if ((a & 0xff) == 0x3c) {
				s_z.cyc += 200;   // (status_r: adjust_icount(-200))
				return usb_status_r(s_usbd, main_tick());
			}
		} else if ((a & 0xfc) == 0x3c)
			return i8255_read(&s_ppi, a & 3);
	}
	return 0;
}

static uint8_t mem_rd(uint16_t a)
{
	const uint8_t *p = s_map[a >> 8];
	return p ? p[a & 0xff] : z_read(NULL, a);
}

static void congo_sprite_custom_w(int offset, uint8_t data)
{
	t->congo_custom[offset] = data;
	if (offset == 3 && data == 0x01) {
		uint16_t saddr = (uint16_t)(t->congo_custom[0] | t->congo_custom[1] << 8);
		int count = t->congo_custom[2];
		s_z.cyc += (unsigned long)(count * 5);
		while (count-- >= 0) {
			const uint8_t daddr = (uint8_t)(mem_rd(saddr) * 4);
			for (int k = 0; k < 4; k++)
				t->spriteram[(uint8_t)(daddr + k)] = mem_rd((uint16_t)(saddr + 1 + k));
			saddr = (uint16_t)(saddr + 0x20);
		}
	}
}

static void bg_position_w(int offset, uint8_t data)
{
	if (offset == 0)
		t->bg_position = (uint16_t)((t->bg_position & 0x700) | data);
	else
		t->bg_position = (uint16_t)((t->bg_position & 0x0ff) | ((data << 8) & 0x700));
}

static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_congo) {
		if (a >= 0x8000 && a < 0x9000) t->ram[a & 0xfff] = v;
		else if ((a & 0xe000) == 0xa000) {
			if (a & 0x400) t->colorram[a & 0x3ff] = v;
			else t->videoram[a & 0x3ff] = v;
		} else if ((a & 0xe000) == 0xc000) {
			switch (a & 0x38) {
			case 0x18: latch_w(0, a & 7, v & 1); break;
			case 0x20: latch_w(1, a & 7, v & 1); break;
			case 0x28: if (!(a & 6)) bg_position_w(a & 1, v); break;
			case 0x30: if (!(a & 4)) congo_sprite_custom_w(a & 3, v); break;
			case 0x38: t->soundlatch = v; break;
			}
		}
		return;
	}
	if (a >= 0x6000 && a < 0x7000) t->ram[a & 0xfff] = v;
	else if ((a & 0xe000) == 0x8000) t->videoram[a & 0x3ff] = v;
	else if ((a & 0xe000) == 0xa000) t->spriteram[a & 0xff] = v;
	else if ((a & 0xe700) == 0xc000) latch_w(0, a & 7, v & 1);
	else if ((a & 0xe000) == 0xe000) {
		if ((a & 0xfc) == 0x3c) {
			if (s_usb) {
				if ((a & 0xff) == 0x3c)
					usb_data_w(s_usbd, main_tick(), v);
			} else
				i8255_write(&s_ppi, a & 3, v);
		} else if ((a & 0xf4) == 0xf0) {   // (zaxxon_control_w; offset bit 3 from the select)
			const int a3 = (a >> 3) & 1;
			latch_w(1, (a3 ? 4 : 0) | (a & 3), v & 1);
			if (a3 && !(a & 2))
				bg_position_w(a & 1, v);
		}
	}
}

// ---- Congo Bongo's sound CPU ----
static uint8_t s_read(void *u, uint16_t a)
{
	(void)u;
	if ((a & 0xe000) == 0x8000)
		return i8255_read(&s_ppi, a & 3);
	return 0;
}
static void s_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	switch (a & 0xe000) {
	case 0x4000: t->sram[a & 0x7ff] = v; break;
	case 0x6000: sn76496_write(&s_sn[0], v); break;
	case 0x8000: i8255_write(&s_ppi, a & 3, v); break;
	case 0xa000: sn76496_write(&s_sn[1], v); break;
	}
}

// ---- video ----
static inline int find_minimum_y(uint8_t value, int flip)
{
	const int flipmask = flip ? 0xff : 0x00, flipconst = flip ? 0xef : 0xf1;
	int y;
	for (y = 0; y < 256; y += 16) {
		const int sum = (value + flipconst + 1) + (y ^ flipmask);
		if ((sum & 0xe0) == 0xe0)
			break;
	}
	for (;;) {
		const int sum = (value + flipconst + 1) + ((y - 1) ^ flipmask);
		if ((sum & 0xe0) != 0xe0)
			break;
		y--;
	}
	return (y + 1) & 0xff;
}
static inline int find_minimum_x(uint8_t value, int flip)
{
	const int flipmask = flip ? 0xff : 0x00;
	int x = (value + 0xef + 1) ^ flipmask;
	if (flipmask)
		x -= 31;
	return x & 0xff;
}

static void draw_sprite(uint16_t *bm, int pitch, uint32_t code, int color, int flipx, int flipy, int sx, int sy)
{
	const uint8_t *g = s_sprg + (code % s_nspr) * 1024;
	const int base = color * 8;
	for (int yy = 0; yy < 32; yy++) {
		const int y = sy + yy;
		if (y < VBEND || y >= VBSTART)
			continue;
		const uint8_t *src = g + (flipy ? 31 - yy : yy) * 32;
		uint16_t *d = bm + (y - VBEND) * pitch;
		for (int xx = 0; xx < 32; xx++) {
			const int x = sx + xx;
			if ((unsigned)x >= 256)
				continue;
			const uint8_t p = src[flipx ? 31 - xx : xx];
			if (p)
				d[x] = (uint16_t)(base + p);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch, int flipxmask, int flipymask)
{
	const uint8_t *sr = s_snap->spriteram;
	const int flip = s_snap->flip, flipmask = flip ? 0xff : 0x00;
	for (int offs = 0x7c; offs >= 0; offs -= 4) {
		const int sy = find_minimum_y(sr[offs], flip);
		const int flipy = (sr[offs + (flipymask >> 8)] ^ flipmask) & flipymask & 0xff;
		const int flipx = (sr[offs + (flipxmask >> 8)] ^ flipmask) & flipxmask & 0xff;
		const uint32_t code = sr[offs + 1];
		const int color = (sr[offs + 2] & 0x1f) + (s_snap->congo_color_bank << 5);
		const int sx = find_minimum_x(sr[offs + 3], flip);
		draw_sprite(bm, pitch, code, color, flipx, flipy, sx, sy);
		draw_sprite(bm, pitch, code, color, flipx, flipy, sx, sy - 0x100);
		draw_sprite(bm, pitch, code, color, flipx, flipy, sx - 0x100, sy);
		draw_sprite(bm, pitch, code, color, flipx, flipy, sx - 0x100, sy - 0x100);
	}
}

static void draw_background(uint16_t *bm, int pitch, int skew)
{
	if (!s_snap->bg_enable) {
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < 256; x++)
				bm[y * pitch + x] = (uint16_t)s_npal;   // (black_pen)
		return;
	}
	const int flip = s_snap->flip;
	const int colorbase = s_snap->bg_color + (s_snap->congo_color_bank << 8);
	const int flipmask = flip ? 0xff : 0x00;
	const int flipoffs = flip ? 0x38 + 7 : 0x40 - 1;
	for (int y = VBEND; y < VBSTART; y++) {
		uint16_t *d = bm + (y - VBEND) * pitch;
		const int vf = y ^ flipmask;
		const int srcy = vf + ((s_snap->bg_position << 1) ^ 0xfff) + 1;
		const uint8_t *src = s_bgpix + (srcy & 4095) * 256;
		int add = 0;
		if (skew)
			add = ((vf >> 1) ^ 0xff) + 1 + flipoffs;
		for (int x = 0; x < 256; x++)
			d[x] = (uint16_t)(src[((x ^ flipmask) + add) & 0xff] + colorbase);
	}
}

static void draw_fg(uint16_t *bm, int pitch)
{
	const int flip = s_snap->flip;
	const int offset = s_snap->fg_color + (s_snap->congo_color_bank << 8);
	for (int y = VBEND; y < VBSTART; y++) {
		uint16_t *d = bm + (y - VBEND) * pitch;
		const int ty = flip ? 255 - y : y;
		for (int c8 = 0; c8 < 32; c8++) {   // (a tile's 8 pixels at once: x = c8 * 8 + i, tx = flip ? 255 - x : x)
			const int tcol = flip ? 31 - c8 : c8;
			const int idx = (ty >> 3) * 32 + tcol;
			uint32_t code = s_snap->videoram[idx];
			int color;
			if (s_congo) {
				code += (uint32_t)s_snap->congo_fg_bank << 8;
				color = s_snap->colorram[idx] & 0x1f;
			} else if (s_m == M_RAZMATAZE)
				color = s_color_codes[code] & 0x0f;
			else
				color = s_color_codes[tcol + 32 * ((ty >> 3) / 4)] & 0x0f;
			const uint8_t *row = s_txg + (code % s_ntx) * 64 + (ty & 7) * 8;
			const uint16_t base = (uint16_t)(offset + color * 8);
			uint16_t *o = d + c8 * 8;
			for (int i = 0; i < 8; i++) {
				const uint8_t p = row[flip ? 7 - i : i];
				if (p)
					o[i] = (uint16_t)(base + p);
			}
		}
	}
}

static void zx_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(uint32_t) * (size_t)(s_npal + 1));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	switch (s_m) {
	case M_RAZMATAZE:
		draw_background(bm, pitch, 0);
		draw_sprites(bm, pitch, 0x140, 0x180);
		draw_fg(bm, pitch);
		break;
	case M_IXION:
		draw_background(bm, pitch, 0);
		draw_fg(bm, pitch);
		draw_sprites(bm, pitch, 0x140, 0x180);
		break;
	case M_FUTSPYE:
		draw_background(bm, pitch, 1);
		draw_sprites(bm, pitch, 0x180, 0x180);
		draw_fg(bm, pitch);
		break;
	case M_CONGO:
		draw_background(bm, pitch, 1);
		draw_sprites(bm, pitch, 0x280, 0x180);
		draw_fg(bm, pitch);
		break;
	default:
		draw_background(bm, pitch, 1);
		draw_sprites(bm, pitch, 0x140, 0x180);
		draw_fg(bm, pitch);
		break;
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->videoram, t->videoram, sizeof(t->videoram));
	memcpy(s_snap->colorram, t->colorram, sizeof(t->colorram));
	memcpy(s_snap->spriteram, t->spriteram, sizeof(t->spriteram));
	s_snap->bg_enable = t->bg_enable;
	s_snap->bg_color = t->bg_color;
	s_snap->fg_color = t->fg_color;
	s_snap->flip = t->flip;
	s_snap->congo_fg_bank = t->congo_fg_bank;
	s_snap->congo_color_bank = t->congo_color_bank;
	s_snap->bg_position = t->bg_position;
	rbx_video_frame_done();
}

// ---- frame ----
static void inputs(void)
{
	// coins (zaxxon_coin_inserted: a rising edge latched when its enable is on)
	const uint8_t c = port8(P_COIN), rise = (uint8_t)(c & ~t->coin_last);
	t->coin_last = c;
	for (int n = 0; n < 3; n++)
		if (((rise >> n) & 1) && ((t->latch[0] >> n) & 1))
			t->coin_status[n] = 1;
	// the service switch: an NMI
	const uint8_t sv = port8(P_SERVICE) & 1;
	if (sv && !t->service_last)
		z80_gen_nmi(&s_z);
	t->service_last = sv;
	if (s_m == M_RAZMATAZE || s_m == M_IXION)
		for (int p = 0; p < (s_m == M_RAZMATAZE ? 2 : 1); p++)
			t->dial_delta[p] = rbx_dial(p + 1, 15, 1);
}

static void zx_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	inputs();
	// (a frame from vblank to vblank: MAME's machine starts at the vblank's start, its first vblank a whole frame on)
	for (int line = 0; line < VTOTAL; line++) {
		if (s_usb)
			t->usb_line_ticks = rbx_line_cycles(&t->frac_usb, USB_TICK_HZ, FRAME_MHZ, VTOTAL);
		z80_run(&s_z, t->line_cyc + LINE_CYC, &t->irq, 0);
		t->line_cyc += LINE_CYC;
		if (s_congo) {
			const unsigned long end = s_sz.cyc + (unsigned long)rbx_line_cycles(&t->frac_snd, SND_HZ, FRAME_MHZ, VTOTAL);
			while ((long)(s_sz.cyc - end) < 0) {
				unsigned long to = end;
				if ((int32_t)(t->snd_next - (uint32_t)s_sz.cyc) <= 0) {
					t->snd_irq = 1;
					t->snd_next += SND_IRQ_PERIOD;
				}
				const unsigned long nx = s_sz.cyc + (unsigned long)(int32_t)(t->snd_next - (uint32_t)s_sz.cyc);
				if ((long)(nx - to) < 0)
					to = nx;
				z80_run(&s_sz, to, &t->snd_irq, 1);
			}
		}
		if (s_usb) {
			t->usb_tick += t->usb_line_ticks;
			usb_run_to(s_usbd, t->usb_tick);
		} else {
			const int n = rbx_line_cycles(&t->frac_samp, SAMP_RATE, FRAME_MHZ, VTOTAL);
			if (s_congo) {
				int32_t a[16], b[16];
				memset(a, 0, sizeof(a));
				memset(b, 0, sizeof(b));
				const uint32_t clk = (uint32_t)n * (SND_HZ / SAMP_RATE);
				sn76496_render(&s_sn[0], clk, a, 16);
				sn76496_render(&s_sn[1], clk / 4, b, 16);
				for (int i = 0; i < n && s_mix_n < MIX_CAP; i++)
					s_mix[s_mix_n++] = a[i] + b[i] + samp_mix();
			} else
				for (int i = 0; i < n && s_mix_n < MIX_CAP; i++)
					s_mix[s_mix_n++] = samp_mix();
		}
	}
	vblank_capture();
	if (t->int_enabled)
		t->irq = 1;
	if (s_usb)
		usb_flush(s_usbd);   // (the frame's sound all out of the worker)
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

// ---- init / reset ----
static void cpu_setup(void)
{
	z80_init(&s_z);
	s_z.read_byte = z_read;
	s_z.write_byte = z_write;
	s_z.read_map = s_map;
	s_z.op_rom = s_op;
	s_z.int_data = 0xff;
	if (s_congo) {
		z80_init(&s_sz);
		s_sz.read_byte = s_read;
		s_sz.write_byte = s_write;
		s_sz.read_map = s_smap;
		s_sz.int_data = 0xff;
	}
}

static void map_setup(void)
{
	memset(s_map, 0, sizeof(s_map));
	const int rom_pages = s_congo ? 0x80 : 0x60;
	for (int p = 0; p < rom_pages && (uint32_t)p * 256 < s_rom_size; p++)
		s_map[p] = s_rom + p * 256;
	memset(s_smap, 0, sizeof(s_smap));
	if (s_congo) {
		for (int p = 0; p < 0x20; p++) {
			s_smap[p] = s_srom + p * 256;
			s_smap[0x40 + p] = t->sram + (p & 7) * 256;
		}
		for (int p = 0; p < 0x10; p++)
			s_map[0x80 + p] = t->ram + p * 256;
		for (int p = 0xa0; p < 0xc0; p++)
			s_map[p] = ((p & 4) ? t->colorram : t->videoram) + (p & 3) * 256;
	} else {
		for (int p = 0; p < 0x10; p++)
			s_map[0x60 + p] = t->ram + p * 256;
		for (int p = 0x80; p < 0xa0; p++)
			s_map[p] = t->videoram + (p & 3) * 256;
		for (int p = 0xa0; p < 0xc0; p++)
			s_map[p] = t->spriteram;
	}
}

static uint8_t s_ppi_in_zero(void *u) { (void)u; return 0; }

static void ppi_setup(void)
{
	memset(&s_ppi, 0, sizeof(s_ppi));
	s_ppi.tri_pa = s_ppi.tri_pb = s_ppi.tri_pc = 0;
	if (s_congo) {
		s_ppi.in_pa = congo_ppi_pa;
		s_ppi.in_pb = s_ppi_in_zero;
		s_ppi.in_pc = s_ppi_in_zero;
		s_ppi.out_pb = congo_sound_b_w;
		s_ppi.out_pc = congo_sound_c_w;
	} else {
		s_ppi.in_pa = s_ppi.in_pb = s_ppi.in_pc = s_ppi_in_zero;
		s_ppi.out_pa = zaxxon_sound_a_w;
		s_ppi.out_pb = zaxxon_sound_b_w;
		s_ppi.out_pc = zaxxon_sound_c_w;
	}
}

static void zx_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct zx_state, state_end));
	for (int i = 0; i < NCH; i++) {
		t->ch_idx[i] = -1;
		t->ch_vol[i] = 1.0f;
	}
	t->flip = 0;
	latch_clear();
	cpu_setup();
	s_z.cyc = START_DELAY;
	if (!s_usb) {
		ppi_setup();
		i8255_reset(&s_ppi);
	}
	if (s_congo) {
		sn76496_reset(&s_sn[0]);
		sn76496_reset(&s_sn[1]);
		t->snd_next = SND_IRQ_PERIOD;
	}
	if (s_usb)
		usb_reset(s_usbd);
	s_mix_n = 0;
}

static void zx_exit(void)
{
	rbx_video_wait_idle();
	if (s_usbd)
		usb_set_thread(s_usbd, 0);
	for (int i = 0; i < NCH; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_op); s_op = NULL;
	free(s_txg); s_txg = NULL;
	free(s_bgpix); s_bgpix = NULL;
	free(s_sprg); s_sprg = NULL;
	free(s_mix); s_mix = NULL;
	free(s_snap); s_snap = NULL;
	free(s_usbd); s_usbd = NULL;
	free(t); t = NULL;
}

// MAME compute_resistor_weights(0, 255, -1.0, ...): each resistor's output alone, all the networks scaled so that the
// one with the greatest output gives 255
static double raw_weights(const int *res, int n, int pulldown, double *w)
{
	double sum = 0;
	for (int k = 0; k < n; k++) {
		double r0 = 1.0 / pulldown, r1 = 1.0 / 1e12;
		for (int j = 0; j < n; j++) {
			if (j == k)
				r1 += 1.0 / res[j];
			else
				r0 += 1.0 / res[j];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		w[k] = 255.0 * r0 / (r1 + r0);
		sum += w[k];
	}
	return sum;
}

static void zaxxonj_decode(uint8_t *rom, uint8_t *op)   // (init_zaxxonj)
{
	static const uint8_t data_xortable[2][8] = {
		{ 0x0a, 0x0a, 0x22, 0x22, 0xaa, 0xaa, 0x82, 0x82 },
		{ 0xa0, 0xaa, 0x28, 0x22, 0xa0, 0xaa, 0x28, 0x22 },
	};
	static const uint8_t opcode_xortable[8][8] = {
		{ 0x8a, 0x8a, 0x02, 0x02, 0x8a, 0x8a, 0x02, 0x02 },
		{ 0x80, 0x80, 0x08, 0x08, 0xa8, 0xa8, 0x20, 0x20 },
		{ 0x8a, 0x8a, 0x02, 0x02, 0x8a, 0x8a, 0x02, 0x02 },
		{ 0x02, 0x08, 0x2a, 0x20, 0x20, 0x2a, 0x08, 0x02 },
		{ 0x88, 0x0a, 0x88, 0x0a, 0xaa, 0x28, 0xaa, 0x28 },
		{ 0x80, 0x80, 0x08, 0x08, 0xa8, 0xa8, 0x20, 0x20 },
		{ 0x88, 0x0a, 0x88, 0x0a, 0xaa, 0x28, 0xaa, 0x28 },
		{ 0x02, 0x08, 0x2a, 0x20, 0x20, 0x2a, 0x08, 0x02 },
	};
	for (int a = 0; a < 0x6000; a++) {
		const uint8_t src = rom[a];
		const int i = a & 1;
		const uint8_t s = (src & 0x80) ? (uint8_t)~src : src;
		const int j = ((s >> 5) & 1) << 2 | ((s >> 3) & 1) << 1 | ((s >> 1) & 1);
		rom[a] = src ^ data_xortable[i][j];
		const int ii = ((a >> 8) & 1) << 2 | ((a >> 4) & 1) << 1 | (a & 1);
		op[a] = src ^ opcode_xortable[ii][j];
	}
}

static int zx_init(const rbx_game *g)
{
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(mach, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	s_congo = s_m == M_CONGO;
	s_usb = s_m == M_RAZMATAZE || s_m == M_IXION;
	uint32_t txs, bgs, sps, tms;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *tx = rbx_region("gfx_tx", &txs), *bg = rbx_region("gfx_bg", &bgs);
	const uint8_t *spr = rbx_region("gfx_spr", &sps), *tm = rbx_region("tilemap_dat", &tms);
	s_prom = rbx_region("proms", &s_prom_size);
	if (!s_rom || s_rom_size < 0x6000 || !tx || !bg || !spr || !tm || !s_prom || s_prom_size < 0x200 || tms < 2) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	const uint8_t *urom = NULL;
	if (s_usb) {
		uint32_t us;
		urom = rbx_region("usbcpu", &us);
		if (!urom || us < 0x1000) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
	}
	if (s_congo) {
		s_srom = rbx_region("audiocpu", &s_srom_size);
		if (!s_srom || s_srom_size < 0x2000) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_mix = calloc(MIX_CAP, sizeof(int32_t));
	s_ntx = txs / 16;
	s_nspr = sps / 3 / 128;
	s_txg = malloc((size_t)s_ntx * 64);
	s_sprg = malloc((size_t)s_nspr * 1024);
	s_bgpix = malloc(256 * 4096);
	if (!t || !s_snap || !s_mix || !s_txg || !s_sprg || !s_bgpix || !s_ntx || !s_nspr) {
		rbx_fail("%s: out of memory", g->set);
		zx_exit();
		return -1;
	}
	// decryption
	if (s_m == M_SZAXXON || s_m == M_SZAXXONE || s_m == M_FUTSPYE || s_m == M_RAZMATAZE || s_m == M_IXION) {
		s_op = calloc(1, 0x10000);
		if (!s_op) {
			rbx_fail("%s: out of memory", g->set);
			zx_exit();
			return -1;
		}
		if (s_m == M_SZAXXON) {
			if (!strcmp(init, "zaxxonj"))
				zaxxonj_decode(s_rom, s_op);
			else
				memcpy(s_op, s_rom, 0x6000);
		} else {
			const char *part = s_m == M_FUTSPYE ? "315-5061" : s_m == M_RAZMATAZE ? "315-5098" : "315-5013";
			if (segacrpt_decode_size(part, s_rom, s_op, 0x6000)) {
				rbx_fail("%s: unknown encryption", g->set);
				zx_exit();
				return -1;
			}
		}
	}
	// graphics (gfx_8x8x2_planar, gfx_8x8x3_planar, zaxxon_spritelayout)
	for (uint32_t c = 0; c < s_ntx; c++)
		for (int y = 0; y < 8; y++) {
			const uint8_t p0 = tx[c * 8 + (uint32_t)y], p1 = tx[txs / 2 + c * 8 + (uint32_t)y];
			for (int x = 0; x < 8; x++)
				s_txg[c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)(((p1 >> (7 - x)) & 1) << 1 | ((p0 >> (7 - x)) & 1));
		}
	const uint32_t bt = bgs / 3;
	const uint32_t nbg = bt / 8 < 1024 ? bt / 8 : 1024;
	uint8_t *bgt = calloc(1024, 64);
	if (!bgt || !nbg) {
		free(bgt);
		rbx_fail("%s: out of memory", g->set);
		zx_exit();
		return -1;
	}
	for (uint32_t c = 0; c < nbg; c++)
		for (int y = 0; y < 8; y++) {
			const uint32_t o = c * 8 + (uint32_t)y;
			const uint8_t p0 = bg[o], p1 = bg[bt + o], p2 = bg[2 * bt + o];
			for (int x = 0; x < 8; x++)
				bgt[c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)(((p2 >> (7 - x)) & 1) << 2 | ((p1 >> (7 - x)) & 1) << 1 | ((p0 >> (7 - x)) & 1));
		}
	const uint32_t st = sps / 3;
	for (uint32_t c = 0; c < s_nspr; c++)
		for (int y = 0; y < 32; y++)
			for (int x = 0; x < 32; x++) {
				const uint32_t o = c * 128 + (uint32_t)((y >> 3) * 32 + (y & 7) + (x >> 3) * 8);
				const int b = 7 - (x & 7);
				s_sprg[c * 1024 + (uint32_t)(y * 32 + x)] = (uint8_t)(((spr[2 * st + o] >> b) & 1) << 2 | ((spr[st + o] >> b) & 1) << 1 | ((spr[o] >> b) & 1));
			}
	// the background pixmap (get_bg_tile_info over a 32 x 512 tilemap)
	const uint32_t size = tms / 2;
	for (uint32_t ti = 0; ti < 32 * 512; ti++) {
		const uint32_t e = ti & (size - 1);
		const uint32_t code = (tm[e] + 256u * (tm[e + size] & 3)) % nbg;
		const int color = tm[e + size] >> 4;
		const uint32_t col = ti & 31, row = ti >> 5;
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++)
				s_bgpix[(row * 8 + (uint32_t)y) * 256 + col * 8 + (uint32_t)x] = (uint8_t)(color * 8 + bgt[code * 64 + (uint32_t)(y * 8 + x)]);
	}
	free(bgt);
	// the palette (zaxxon_palette)
	s_npal = s_congo ? 512 : 256;
	{
		static const int res_rg[3] = { 1000, 470, 220 }, res_b[2] = { 470, 220 };
		double wr[3], wb[2];
		const double srg = raw_weights(res_rg, 3, 470, wr), sb = raw_weights(res_b, 2, 470, wb);
		const double scale = 255.0 / (srg > sb ? srg : sb);
		for (int i = 0; i < s_npal; i++) {
			const uint8_t c = (uint32_t)i < s_prom_size ? s_prom[i] : 0;
			const int r = (int)(scale * (wr[0] * (c & 1) + wr[1] * ((c >> 1) & 1) + wr[2] * ((c >> 2) & 1)) + 0.5);
			const int gg = (int)(scale * (wr[0] * ((c >> 3) & 1) + wr[1] * ((c >> 4) & 1) + wr[2] * ((c >> 5) & 1)) + 0.5);
			const int b = (int)(scale * (wb[0] * ((c >> 6) & 1) + wb[1] * ((c >> 7) & 1)) + 0.5);
			s_pal[i] = (uint32_t)(r << 16 | gg << 8 | b);
		}
		s_pal[s_npal] = 0;   // (black_pen)
		s_color_codes = s_prom + 256;
	}
	// sound
	uint32_t rate = SAMP_RATE;
	const char *sset = NULL;
	static const char *const zaxxon_names[] = { "03", "02", "01", "00", "11", "10", "08", "23", "21", "20", "05", "04", NULL };
	static const char *const congo_names[] = { "gorilla", "bass", "congal", "congah", "rim", NULL };
	const char *const *names = NULL;
	if (s_usb) {
		s_usbd = calloc(1, sizeof(*s_usbd));
		if (!s_usbd) {
			rbx_fail("%s: out of memory", g->set);
			zx_exit();
			return -1;
		}
		usb_init(s_usbd, urom, usb_put);
		usb_set_thread(s_usbd, 1);   // (its sound on the rbx_aux worker)
		rate = USB_RATE;
	} else if (s_congo) {
		sset = "congo";
		names = congo_names;
		sn76496_init(&s_sn[0], SND_HZ, SN76489A_CONFIG, 256, SND_HZ / 2 / SAMP_RATE, 0);
		sn76496_init(&s_sn[1], SND_HZ / 4, SN76489A_CONFIG, 256, SND_HZ / 4 / 2 / SAMP_RATE, 0);
	} else {
		sset = "zaxxon";
		names = zaxxon_names;
	}
	if (names) {
		rbx_zip *z = rbx_samples_open(sset);
		for (int i = 0; names[i] && i < NCH; i++)
			s_samp[i] = z ? rbx_sample_load(z, names[i], rate, &s_samp_len[i]) : NULL;
		if (z)
			rbx_zip_close(z);
	}
	static const char *const pn[P_NPORTS] = { "SW00", "SW01", "DSW02", "DSW03", "SW100", "SW04", "SW08", "SW0C", "COIN", "SERVICESW" };
	for (int i = 0; i < P_NPORTS; i++)
		s_port[i] = rbx_port_find(pn[i]);
	if (rbx_audio_setup(rate) || rbx_video_setup(256, VIS_H, s_npal + 1)) {
		rbx_fail("%s: out of memory", g->set);
		zx_exit();
		return -1;
	}
	map_setup();
	zx_reset();
	return 0;
}

static int zx_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "zx", t, (uint32_t)offsetof(struct zx_state, state_end));
	z80 z = s_z, sz = s_sz;
	rc |= rbx_state_io(ctx, "zx_z80", &z, sizeof(z));
	if (s_congo)
		rc |= rbx_state_io(ctx, "zx_snd", &sz, sizeof(sz));
	if (!s_usb)
		rc |= rbx_state_io(ctx, "zx_ppi", (uint8_t *)&s_ppi + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	if (s_congo) {
		rc |= rbx_state_io(ctx, "zx_sn0", &s_sn[0], sn76496_state_size());
		rc |= rbx_state_io(ctx, "zx_sn1", &s_sn[1], sn76496_state_size());
	}
	if (s_usb) {
		rc |= rbx_state_io(ctx, "zx_usb", (uint8_t *)s_usbd + USB_STATE_OFFSET, (uint32_t)USB_STATE_SIZE);
		rc |= rbx_state_io(ctx, "zx_usbcpu", (uint8_t *)&s_usbd->cpu + MCS48_STATE_OFFSET, (uint32_t)MCS48_STATE_SIZE);
	}
	if (!rc && load) {
		z.read_byte = z_read; z.write_byte = z_write; z.port_in = NULL; z.port_out = NULL; z.userdata = NULL;
		z.read_map = s_map; z.op_rom = s_op;
		s_z = z;
		if (s_congo) {
			sz.read_byte = s_read; sz.write_byte = s_write; sz.port_in = NULL; sz.port_out = NULL; sz.userdata = NULL;
			sz.read_map = s_smap; sz.op_rom = NULL;
			s_sz = sz;
		}
		if (s_usb)
			usb_restore(s_usbd);
	}
	return rc ? -1 : 0;
}
static int zx_save(void *ctx) { return zx_state(ctx, 0); }
static int zx_load(void *ctx) { return zx_state(ctx, 1); }

static int zx_supported(const char *machine)
{
	const size_t n = strcspn(machine, ":");
	for (int i = 0; i < M_COUNT; i++)
		if (strlen(s_mnames[i]) == n && !strncmp(machine, s_mnames[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_zaxxon = { "Sega Zaxxon", zx_init, zx_exit, zx_reset, zx_frame, zx_save, zx_load, zx_supported,
                                    zx_render, NULL };
