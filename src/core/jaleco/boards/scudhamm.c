/*  Jaleco Scud Hammer hardware: Scud Hammer, Arm Champs II, Captain Flag, Vs. Super Captain Flag. Ported from MAME 0.289
    src/mame/jaleco/scudhamm.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    A 68000 at 12 MHz, two Mega System 1 tilemaps (../video/ms1_tmap.c), the zoom sprite generator
    (../video/jaleco_zoomspr.c), two OKIs (banked samples), an ADC0804 for the hammer's accelerometer / the arm's
    potentiometer. Scud Hammer and Arm Champs II: 59.19 Hz raw screen drawn after the vblank, the interrupts on every
    other frame (MAME scudhamm_scanline); Captain Flag: a 30 Hz screen, emulated as two 60 Hz frames of 128 lines (the
    picture caught at the vblank of the second).
    Mechanical parts as MAME: the hammer / arm motors read back their command, Captain Flag's flag motors step a
    position at once (MAME's busy line is always 0), the prize hopper (ticket dispenser, 2 s).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/okim6295.h"
#include "../video/ms1_tmap.h"
#include "../video/jaleco_zoomspr.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { K_SCUDHAMM, K_ARMCHMP2, K_CAPTFLAG, K_VSCAPTFL };

#define CPU_CLOCK 12000000
#define LINES 256
#define VIS_Y0 16
#define VIS_Y1 239
#define VIS_H (VIS_Y1 - VIS_Y0 + 1)
#define NPAL 0x4000                // palette entries (the shadows after them)
#define RAW_MHZ 59186              // 6 MHz / (396 x 256)
#define CF_MHZ 30000               // Captain Flag: set_refresh_hz(30)
#define ADC_CYCLES 1388            // ADC0804 conversion: 74 clocks of 640 kHz, in CPU cycles

static int s_kind;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static ms1_tmap_t s_tm[2];
static jzspr_t s_spr;
static uint8_t *s_oki_rom[2];
static uint32_t s_oki_size[2];
static okim6295_t s_oki[2];
static int s_port_in0, s_port_in1, s_port_in2, s_port_dsw, s_port_sw01, s_port_btn2;
static char s_nv_path[256];

static struct scudhamm_state {   // (on the heap, ADR-040)
	uint16_t ram[0x10000 / 2];
	uint16_t scrollram[2][0x8000 / 2];
	uint16_t pal[0x8000 / 2];
	uint16_t nvram[0x20 / 2];
	uint16_t scrollx[2], scrolly[2], scroll_flag[2];
	uint16_t motor_command;            // scudhamm / armchmp2
	uint16_t cf_motor_command[2];
	uint8_t cf_motor_pos[2];           // (RIGHT 0, LEFT 1)
	uint8_t okibank[2];
	int32_t prev;                      // scudhamm_analog_r's last dial value
	int32_t armold;
	int32_t dial;                      // the hammer's dial (IN1, 15 bits) / the arm's (ARM, 0..255)
	uint8_t adc_result, adc_busy;
	uint64_t adc_done;                 // (CPU cycles: the conversion's end)
	uint64_t cycles;                   // CPU cycles run since reset (at the start of the current slice)
	uint8_t hop_power, hop_status;     // the hopper (ticket dispenser)
	uint64_t hop_next;                 // (its next toggle, CPU cycles; 0 = none)
	uint32_t fnum, runs;               // MAME's frame number, frames run
	int32_t line;                      // (Captain Flag: the next line of its 256-line frame)
	uint64_t cpu_frac, snd_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t scrollram[2][0x4000 / 2];
	uint16_t pal[0x8000 / 2];
	uint16_t spr[0x1000 / 2];
	uint16_t scrollx[2], scrolly[2], scroll_flag[2];
} *s_snap;
static uint16_t *s_pal_prev;
static int s_pal_full;

static inline uint16_t combine(uint16_t old, uint16_t d, uint16_t mask) { return (uint16_t)((old & ~mask) | (d & mask)); }
static uint16_t port16(int p) { return p >= 0 ? (uint16_t)rbx_port_read(p) : 0xffff; }
static uint64_t now_cycles(void) { return b.cycles + (uint64_t)m68k_cycles_run(); }

// ---- the OKIs' sample ROMs (banked) ----
static uint8_t oki_rd(void *user, uint32_t a)
{
	const int c = (int)(intptr_t)user;
	uint32_t o;
	if (s_kind >= K_CAPTFLAG)   // captflag oki_map: 0x00000-0x1ffff fixed, 0x20000-0x3ffff the bank (0x20000 each)
		o = a < 0x20000 ? a : (uint32_t)b.okibank[c] * 0x20000 + (a & 0x1ffff);
	else   // set_rom_bank: 0x40000 each
		o = (uint32_t)b.okibank[c] * 0x40000 + (a & 0x3ffff);
	return o < s_oki_size[c] ? s_oki_rom[c][o] : 0;
}

// ---- ADC0804 (read: the last result; write: a conversion, its value taken when it ends) ----
static uint8_t scud_analog(void)   // scudhamm_analog_r
{
	const int i = b.dial & 0x7fff;
	if ((i ^ b.prev) & 0x4000) {
		if (i < b.prev)
			b.prev -= 0x8000;
		else
			b.prev += 0x8000;
	}
	const int j = i - b.prev;
	b.prev = i;
	return (uint8_t)(j < 0 ? 0 : j > 0xff ? 0xff : j);
}
static uint8_t arm_analog(void)   // armchamp2_state::analog_r
{
	const int arm = b.dial & 0xff;
	const int armdelta = arm - b.armold;
	b.armold = arm;
	return (uint8_t)~(b.motor_command + armdelta);
}
static void adc_finish(void)
{
	if (b.adc_busy && now_cycles() >= b.adc_done) {
		b.adc_result = s_kind == K_ARMCHMP2 ? arm_analog() : scud_analog();
		b.adc_busy = 0;
	}
}
static uint8_t adc_read(void)
{
	adc_finish();
	return b.adc_result;
}
static void adc_write(void)
{
	adc_finish();
	if (!b.adc_busy) {
		b.adc_busy = 1;
		b.adc_done = now_cycles() + ADC_CYCLES;
	}
}

// ---- Captain Flag: the hopper and the flag motors ----
#define HOP_PERIOD (CPU_CLOCK * 2ull)   // 2000 ms
static void hopper_update(void)
{
	while (b.hop_next && now_cycles() >= b.hop_next) {   // update_output_state (with power: toggles)
		b.hop_status ^= 1;
		b.hop_next += HOP_PERIOD;
	}
}
static void hopper_motor(int state)
{
	hopper_update();
	if (state && !b.hop_power) {
		b.hop_next = now_cycles() + HOP_PERIOD;
		b.hop_power = 1;
		b.hop_status = 0;
	} else if (!state && b.hop_power) {
		b.hop_next = 0;
		b.hop_power = 0;
	}
}
static void motor_move(int side, uint16_t data)
{
	if (!(data & 0x10))
		return;
	const int down = (data >> 5) & 1;
	int inc;
	switch (data >> 8) {
	case 0xf5: inc = +2; break;
	case 0xf8: inc = +1; break;
	case 0xfe: inc = -1; break;
	case 0x01: inc = -2; break;
	default: inc = (data >> 8) + 5 >= 0x100 ? -1 : +1; break;
	}
	if (data & 1)
		inc = 1;
	if (down)
		inc = -inc;
	int p = b.cf_motor_pos[side] + inc;
	b.cf_motor_pos[side] = (uint8_t)(p > 3 ? 3 : p < 0 ? 0 : p);
}
static uint32_t motor_pos_bits(void)   // motor_pos_r<LEFT> (bits 0-1), <RIGHT> (bits 2-3); the busy lines 0
{
	static const uint8_t pos[4] = { 1, 0, 2, 3 };
	return (uint32_t)((~pos[b.cf_motor_pos[1]] & 3) | ((~pos[b.cf_motor_pos[0]] & 3) << 2));
}

// ---- bus ----
static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (s_kind == K_SCUDHAMM) {
		switch (a) {
		case 0x100008: return port16(s_port_in0);
		case 0x100014: return oki_read(&s_oki[0]);
		case 0x100018: return oki_read(&s_oki[1]);
		case 0x100040: return adc_read();
		case 0x100044: return 0x00 << 8;   // scudhamm_motor_pos_r
		case 0x100050: return b.motor_command;
		case 0x10005c: return port16(s_port_in2);
		}
	} else if (s_kind == K_ARMCHMP2) {
		switch (a) {
		case 0x100000: return port16(s_port_in2);
		case 0x100004: return port16(s_port_dsw);
		case 0x100008: return port16(s_port_in0);
		case 0x10000c: return adc_read();
		case 0x100010: return 0x11;   // motor_status_r
		case 0x100014: case 0x100016: return oki_read(&s_oki[0]);
		case 0x100018: case 0x10001a: return oki_read(&s_oki[1]);
		}
	} else {
		switch (a) {
		case 0x100000: return port16(s_port_in2);   // SW1_2
		case 0x100008:   // BUTTONS: bit 14 the hopper's line
			hopper_update();
			rbx_port_custom(s_port_in0, 0x4000, b.hop_status ? 0x4000 : 0);
			return port16(s_port_in0);
		case 0x100014: return oki_read(&s_oki[0]);
		case 0x100018: return oki_read(&s_oki[1]);
		case 0x100040:   // SW01 (captflag: the motors' positions in its low bits)
			if (s_kind == K_CAPTFLAG)
				rbx_port_custom(s_port_sw01, 0x00cf, motor_pos_bits());
			return port16(s_port_sw01);
		case 0x100044:
			if (s_kind == K_VSCAPTFL) {   // BUTTONS2 (init_vscaptfl)
				rbx_port_custom(s_port_btn2, 0x00cf, motor_pos_bits());
				return port16(s_port_btn2);
			}
			break;
		}
		if (a >= 0x100060 && a < 0x100080)
			return b.nvram[(a - 0x100060) >> 1];
	}
	return 0;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t v = main_r16(a);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void scroll_w(int t, int off, uint16_t d, uint16_t mask)
{
	uint16_t *r = off == 0 ? &b.scrollx[t] : off == 1 ? &b.scrolly[t] : off == 2 ? &b.scroll_flag[t] : NULL;
	if (r)
		*r = combine(*r, d, mask);
}

static void main_w16m(uint32_t a, uint16_t d, uint16_t mask)
{
	a &= 0xfffffe;
	if (a >= 0x082000 && a < 0x082006) { scroll_w(0, (int)((a - 0x082000) >> 1), d, mask); return; }
	if (a >= 0x082100 && a < 0x082106) { scroll_w(1, (int)((a - 0x082100) >> 1), d, mask); return; }
	if (s_kind == K_SCUDHAMM) {
		switch (a) {
		case 0x100000:   // scudhamm_oki_bank_w
			if (mask & 0xff) {
				b.okibank[0] = (uint8_t)(d & 3);
				b.okibank[1] = (uint8_t)((d >> 4) & 3);
			}
			break;
		case 0x100014: if (mask & 0xff) oki_write(&s_oki[0], (uint8_t)d); break;
		case 0x100018: if (mask & 0xff) oki_write(&s_oki[1], (uint8_t)d); break;
		case 0x100040: if (mask & 0xff) adc_write(); break;
		case 0x100050: b.motor_command = combine(b.motor_command, d, mask); break;
		}
	} else if (s_kind == K_ARMCHMP2) {
		switch (a) {
		case 0x100000:
			if (mask & 0xff) {
				b.okibank[0] = (uint8_t)(d & 3);
				b.okibank[1] = (uint8_t)((d >> 4) & 3);
			}
			break;
		case 0x10000c: if (mask & 0xff) adc_write(); break;
		case 0x100010: b.motor_command = combine(b.motor_command, d, mask); break;
		case 0x100014: case 0x100016: if (mask & 0xff) oki_write(&s_oki[0], (uint8_t)d); break;
		case 0x100018: case 0x10001a: if (mask & 0xff) oki_write(&s_oki[1], (uint8_t)d); break;
		}
	} else {
		switch (a) {
		case 0x100000:   // oki_bank_w
			if (mask & 0xff) {
				b.okibank[0] = (uint8_t)((d + 1) & 7);
				b.okibank[1] = (uint8_t)(((d >> 4) + 1) & 7);
			}
			break;
		case 0x100008:   // leds_w: bit 12 the prize motor
			if (mask & 0xff00)
				hopper_motor((d >> 12) & 1);
			break;
		case 0x100014: if (mask & 0xff) oki_write(&s_oki[0], (uint8_t)d); break;
		case 0x100018: if (mask & 0xff) oki_write(&s_oki[1], (uint8_t)d); break;
		default: {
			const uint32_t ml = s_kind == K_VSCAPTFL ? 0x10004c : 0x100044;
			const uint32_t mr = s_kind == K_VSCAPTFL ? 0x100050 : 0x100048;
			if (a == ml) {
				b.cf_motor_command[1] = combine(b.cf_motor_command[1], d, mask);
				motor_move(1, b.cf_motor_command[1]);
			} else if (a == mr) {
				b.cf_motor_command[0] = combine(b.cf_motor_command[0], d, mask);
				motor_move(0, b.cf_motor_command[0]);
			} else if (a >= 0x100060 && a < 0x100080) {
				uint16_t *p = &b.nvram[(a - 0x100060) >> 1];
				*p = combine(*p, d, mask);
			}
			break;
		}
		}
	}
}
static void main_w16(uint32_t a, uint16_t d) { main_w16m(a, d, 0xffff); }
static void main_w8(uint32_t a, uint8_t d)
{
	const int sh = a & 1 ? 0 : 8;
	main_w16m(a, (uint16_t)(d << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static inline int pal5(int v) { return (v << 3) | (v >> 2); }
static void palette_update(void)
{
	const uint16_t *pal = s_snap->pal;
	uint32_t *out = rbx_video.palette;
	for (uint32_t i = 0; i < NPAL; i++) {
		const uint16_t v = pal[i];
		if (!s_pal_full && s_pal_prev[i] == v)
			continue;
		s_pal_prev[i] = v;
		// RRRRGGGGBBBBRGBx
		const int r = pal5(((v >> 11) & 0x1e) | ((v >> 3) & 1));
		const int g = pal5(((v >> 7) & 0x1e) | ((v >> 2) & 1));
		const int bl = pal5(((v >> 3) & 0x1e) | ((v >> 1) & 1));
		out[i] = (uint32_t)(r << 16 | g << 8 | bl);
		// the shadow half (MAME PALETTE_DEFAULT_SHADOW_FACTOR 0.6, truncated)
		const int sr = (int)((float)r * 0.6f), sg = (int)((float)g * 0.6f), sb = (int)((float)bl * 0.6f);
		out[i + NPAL] = (uint32_t)(sr << 16 | sg << 8 | sb);
	}
	s_pal_full = 0;
}

static inline uint16_t *row_of(int y) { return rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch; }

static void tmap_draw(int t)
{
	for (int y = VIS_Y0; y <= VIS_Y1; y++)
		ms1_tmap_draw(&s_tm[t], s_snap->scrollram[t], s_snap->scrollx[t], s_snap->scrolly[t], s_snap->scroll_flag[t], 0, y,
		              row_of(y));
}

static void sh_render(void)   // screen_update
{
	palette_update();
	for (int y = VIS_Y0; y <= VIS_Y1; y++)
		memset(row_of(y), 0, 256 * sizeof(uint16_t));
	tmap_draw(0);
	jzspr_dest d;
	d.bmp = rbx_video.bitmap;
	d.pitch = rbx_video.pitch;
	d.clip_y0 = VIS_Y0;
	d.clip_y1 = VIS_Y1;
	jzspr_draw(&s_spr, &d, 0, 15, s_snap->spr, 0x1000 / 2);
	tmap_draw(1);
}

static void capture(void)
{
	rbx_video_wait_idle();
	for (int t = 0; t < 2; t++)
		memcpy(s_snap->scrollram[t], b.scrollram[t], sizeof(s_snap->scrollram[t]));
	memcpy(s_snap->pal, b.pal, sizeof(s_snap->pal));
	memcpy(s_snap->spr, &b.ram[0x8000 / 2], sizeof(s_snap->spr));
	memcpy(s_snap->scrollx, b.scrollx, sizeof(b.scrollx));
	memcpy(s_snap->scrolly, b.scrolly, sizeof(b.scrolly));
	memcpy(s_snap->scroll_flag, b.scroll_flag, sizeof(b.scroll_flag));
	rbx_video_frame_done();
}

// ---- frame ----
static void run_line(uint32_t fps_mhz)
{
	const int cyc = rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, fps_mhz, LINES);
	m68k_execute(cyc);
	b.cycles += (uint64_t)cyc;
	// sound: both OKIs at their rate (0.5 each)
	b.snd_frac += (uint64_t)s_oki[0].rate * 1000;
	const uint64_t den = (uint64_t)fps_mhz * LINES;
	while (b.snd_frac >= den) {
		b.snd_frac -= den;
		rbx_audio_put(oki_sample(&s_oki[0]) + oki_sample(&s_oki[1]));
	}
}

static void read_controls(void)
{
	if (s_kind == K_SCUDHAMM)   // IN1: the hammer (IPT_DIAL_V, 15 bits)
		b.dial = (b.dial + rbx_dial(1, 64, 1)) & 0x7fff;
	else if (s_kind == K_ARMCHMP2) {   // ARM: IPT_DIAL, 0..255; the sensors in IN0
		int v = b.dial + rbx_dial(1, 10, 1);
		b.dial = v < 0 ? 0 : v > 0xff ? 0xff : v;
		const int x = b.dial;
		rbx_port_custom(s_port_in0, 0x0007,
		                (uint32_t)((x < 0x40 ? 1 : 0) | (x > 0xc0 ? 2 : 0) | ((x > 0x60 && x < 0xa0) ? 4 : 0)));
	}
}

static void sh_frame(void)
{
	read_controls();
	if (s_kind >= K_CAPTFLAG) {   // 30 Hz: half its frame (128 lines) a 60 Hz frame
		rbx_audio.frame_mhz = CF_MHZ * 2;
		int shown = 0;
		for (int n = 0; n < LINES / 2; n++) {
			const int line = b.line;
			if (line == 240) {   // vblank: the screen drawn; the interrupt (captflag_scanline)
				capture();
				shown = 1;
				m68k_bus_hold_irq(2);
			}
			if (line == 50)
				m68k_bus_hold_irq(3);
			run_line(CF_MHZ);
			b.line = (line + 1) & (LINES - 1);
		}
		if (!shown) {   // (the picture as it was)
			rbx_video_wait_idle();
			rbx_video_frame_done();
		}
		b.runs++;
		return;
	}
	rbx_audio.frame_mhz = RAW_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 16) {   // the vblank's end: the screen drawn, the frame counted (none before the first vblank)
			capture();
			if (b.runs)
				b.fnum++;
		}
		if (!(b.fnum & 1)) {   // scudhamm_scanline / armchamp2_scanline
			if (line == 240)
				m68k_bus_hold_irq(4);
			if (line == 16)
				m68k_bus_hold_irq(2);
		}
		run_line(RAW_MHZ);
	}
	b.runs++;
}

static void sh_reset(void)
{
	rbx_video_wait_idle();
	uint16_t nv[0x20 / 2];
	memcpy(nv, b.nvram, sizeof(nv));
	memset(&b, 0, sizeof(b));
	memcpy(b.nvram, nv, sizeof(nv));   // (the NVRAM kept)
	for (int t = 0; t < 2; t++)   // (ms1_tmap device_reset: the share's words)
		for (int i = 0; i < (s_kind == K_SCUDHAMM ? 0x4000 : 0x8000) / 2; i++)
			b.scrollram[t][i] = 0xffff;
	if (s_kind >= K_CAPTFLAG)
		b.okibank[0] = b.okibank[1] = 1;   // (machine_start)
	for (int c = 0; c < 2; c++)
		oki_reset(&s_oki[c]);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	s_pal_full = 1;
}

static int kind_of(const char *machine)
{
	if (!strcmp(machine, "scudhamm")) return K_SCUDHAMM;
	if (!strcmp(machine, "armchmp2")) return K_ARMCHMP2;
	if (!strcmp(machine, "captflag")) return K_CAPTFLAG;
	if (!strcmp(machine, "captflag:vscaptfl")) return K_VSCAPTFL;
	return -1;
}
static int sh_supported(const char *machine) { return kind_of(machine) >= 0; }

static void sh_exit(void)
{
	rbx_video_wait_idle();
	if (s_nv_path[0] && s_bp) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			uint8_t buf[0x20];
			for (int i = 0; i < 0x10; i++) {   // (big-endian words, as MAME's nvram file)
				buf[i * 2] = (uint8_t)(b.nvram[i] >> 8);
				buf[i * 2 + 1] = (uint8_t)b.nvram[i];
			}
			fwrite(buf, 1, sizeof(buf), f);
			fclose(f);
		}
	}
	s_nv_path[0] = 0;
	free(s_snap);
	s_snap = NULL;
	free(s_pal_prev);
	s_pal_prev = NULL;
	free(s_bp);
	s_bp = NULL;
}

// cischeat_untangle_sprites' order: MAME's gfx_8x8x4_col_2x2_group_packed_msb as 16x16 packed tiles (the left column's
// two 8x8 tiles, then the right's)
static void untangle(uint8_t *src, uint32_t size)
{
	uint8_t sprite[16 * 8];
	for (uint32_t o = 0; o + 128 <= size; o += 128) {
		for (int i = 0; i < 16; i++) {
			memcpy(&sprite[i * 8 + 0], &src[o + i * 4 + 0], 4);
			memcpy(&sprite[i * 8 + 4], &src[o + i * 4 + 16 * 4], 4);
		}
		memcpy(src + o, sprite, 128);
	}
}

static int sh_init(const rbx_game *g)
{
	s_kind = kind_of(g->machine);
	if (s_kind < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct scudhamm_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint32_t sz[2], ssz;
	uint8_t *sg0 = rbx_region("scroll0", &sz[0]), *sg1 = rbx_region("scroll1", &sz[1]);
	uint8_t *spr = rbx_region("sprites", &ssz);
	s_oki_rom[0] = rbx_region("oki1", &s_oki_size[0]);
	s_oki_rom[1] = rbx_region("oki2", &s_oki_size[1]);
	if (!s_rom || !sg0 || !sg1 || !spr || !s_oki_rom[0] || !s_oki_rom[1]) {
		rbx_fail("%s: ROM regions missing", g->set);
		sh_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	untangle(spr, ssz);
	s_tm[0].gfx = sg0;
	s_tm[0].n = sz[0] / 32;
	s_tm[0].colorbase = 0x1e00 / 2;
	s_tm[1].gfx = sg1;
	s_tm[1].n = sz[1] / 32;
	s_tm[1].colorbase = 0x4e00 / 2;
	for (int t = 0; t < 2; t++) {
		s_tm[t].color_bits = 4;
		s_tm[t].f8 = 1;
	}
	s_spr.gfx = spr;
	s_spr.n = ssz / 128;
	s_spr.colorbase = 0x3000 / 2;
	s_spr.colors = 128;
	s_spr.shadow_add = NPAL;
	s_spr.bigrun = 0;
	s_port_in0 = rbx_port_find(s_kind >= K_CAPTFLAG ? "BUTTONS" : "IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_in2 = rbx_port_find(s_kind >= K_CAPTFLAG ? "SW1_2" : "IN2");
	s_port_dsw = rbx_port_find("DSW");
	s_port_sw01 = rbx_port_find("SW01");
	s_port_btn2 = rbx_port_find("BUTTONS2");
	(void)s_port_in1;
	// sound: two OKIs 4 MHz / 2, pin 7 high, 0.5 each
	memset(s_oki, 0, sizeof(s_oki));
	for (int c = 0; c < 2; c++) {
		oki_init(&s_oki[c], 2000000, 1, s_oki_rom[c], s_oki_size[c], 128);
		s_oki[c].read = oki_rd;
		s_oki[c].user = (void *)(intptr_t)c;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	s_pal_prev = (uint16_t *)calloc(NPAL, sizeof(uint16_t));
	if (!s_snap || !s_pal_prev || rbx_audio_setup(s_oki[0].rate) || rbx_video_setup(256, VIS_H, NPAL * 2)) {
		rbx_fail("%s: out of memory", g->set);
		sh_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
	const uint32_t sram = s_kind == K_SCUDHAMM ? 0x4000 : 0x8000;
	m68k_bus_map(0x0a0000, 0x0a0000 + sram - 1, b.scrollram[0], sram, 1, 1);
	m68k_bus_map(0x0b0000, 0x0b0000 + sram - 1, b.scrollram[1], sram, 1, 1);
	m68k_bus_map(0x0b8000, 0x0bffff, b.pal, 0x8000, 1, 1);
	m68k_bus_map(0x0f0000, 0x0fffff, b.ram, 0x10000, 1, 1);
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	memset(b.nvram, 0, sizeof(b.nvram));   // (nvram DEFAULT_ALL_0)
	s_nv_path[0] = 0;
	if (s_kind >= K_CAPTFLAG) {
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t buf[0x20];
				if (fread(buf, 1, sizeof(buf), f) == sizeof(buf))
					for (int i = 0; i < 0x10; i++)
						b.nvram[i] = (uint16_t)(buf[i * 2] << 8 | buf[i * 2 + 1]);
				fclose(f);
			}
		}
	}
	sh_reset();
	return 0;
}

static int sh_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "scudhamm", &b, (uint32_t)offsetof(struct scudhamm_state, state_end));
	for (int c = 0; c < 2; c++)
		rc |= rbx_state_io(ctx, c ? "oki1" : "oki0", &s_oki[c], (uint32_t)offsetof(okim6295_t, rom));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_pal_full = 1;
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int sh_save(void *ctx) { return sh_state(ctx, 0); }
static int sh_load(void *ctx) { return sh_state(ctx, 1); }

const rbx_driver rbx_drv_scudhamm = { "Jaleco Scud Hammer", sh_init, sh_exit, sh_reset, sh_frame, sh_save, sh_load,
                                      sh_supported, sh_render, NULL };
