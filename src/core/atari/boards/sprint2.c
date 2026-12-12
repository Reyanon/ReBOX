/*  Atari Sprint 1 / Sprint 2 / Dominos. Ported from MAME 0.289 src/mame/atari/sprint2.cpp (BSD-3-Clause,
    copyright-holders: Mike Balfour) and sprint2_a.cpp (BSD-3-Clause, copyright-holders: Hans Andersson, Derrick Renaud).
    A 6502 at 756 kHz, a 32 x 32 map of 16 x 8 1 bpp tiles, four 16 x 8 cars, the cars' collisions with the track and
    each other found at vblank (MAME's helper bitmap), steering wheels and gear shifters read at vblank, NMI each frame
    (none in service mode). Screen 512 x 224 of 768 x 262 at 12.096 MHz.
    Sound: MAME's discrete networks node for node (atdisc.h): the motors (DAC -> 555 CC VCO -> 7492 counters -> DAC),
    the crash noise (LFSR through a DAC), the screeches (Schmitt oscillators keyed by the noise), resistor mixers;
    Sprint 2 in stereo, Dominos its tone VCO and topple square wave.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../machine/atdisc.h"

#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 512
#define VIS_H 224
#define LINES 262
#define CLK_LINE 48                // 12.096 MHz / 16 per 768-pixel line
#define FRAME_MHZ 60115            // 12.096 MHz / (768 x 262)
#define SND_RATE 48000

enum { G_SPRINT1 = 1, G_SPRINT2 = 2, G_DOMINOS = 3 };

static uint8_t *s_rom;
static uint32_t s_rom_size;
static int s_game, s_dominos4, s_stereo;
static uint8_t s_tiles[64][8][16];   // (pixel bits, doubled horizontally)
static uint8_t s_cars[32][8][16];
static int s_p_dsw, s_p_ina, s_p_inb, s_p_coin, s_p_gear[2], s_p_dial[2], s_p_selftest;

static struct sp_state {
	uint8_t vram[0x400];
	uint8_t steering[2], gear[2], dial[2], collision[2];
	uint8_t latch;          // the F9334 (H8): q0 attract, q1 / q2 the skid sounds, q3 .. q6 lamps
	uint8_t motor1, motor2, crash;   // the discrete data written at vblank
	int line;
	double snd_frac;
	// the discrete sound
	atd_lfsr lfsr;
	atd_dac_r1 mv_dac[2], mo_dac[2], crash_dac;
	atd_555cc vco[2];
	atd_counter c7492[2], cqa[2];
	atd_schmitt skid[2];
	atd_mixer mix[2];
	atd_sqfix topple;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static m6502_t s_cpu;
static struct {
	uint8_t vram[0x400];
} *s_snap;

// ---- the discrete sound (sprint2_discrete / sprint1_discrete / dominos_discrete) ----
static const atd_lfsr_desc s_lfsr_desc = { 16, 0, 0, 14, ATD_XNOR, ATD_OR, ATD_REPLACE, 1, 0, 15 };
static const atd_dac_r1_desc s_motor_v_dac = { 4, { 2.2e6, 1e6, 470e3, 220e3 }, 4.4, 68e3, 0, 10e-6 };
static const atd_dac_r1_desc s_motor_out_dac = { 4, { 10e3, 10e3, 0, 10e3 }, 3.4, 0, 0, 0.1e-6 };
static const atd_dac_r1_desc s_crash_dac = { 4, { 8.2e3, 3.9e3, 2.2e3, 1e3 }, 0, 0, 0, 0.1e-6 };
static const atd_schmitt_desc s_screech = { 1e3, 100, 10e-6, 1.7, 0.9, 3.4 };
static const atd_mixer_desc s_sp_mixer = { ATD_MIX_RESISTOR, { 13.3333e3, 10.5456e3, 33e3 }, { 0 }, 0, 5e3, 0, 0.1e-6, 0,
                                           30000 };
static const atd_dac_r1_desc s_dom_vco_dac = { 4, { 2.2e6, 1e6, 470e3, 220e3 }, 4.4, 68e3, 470e3, 0.1e-6 };
static atd_mixer_desc s_dom_mixer = { ATD_MIX_RESISTOR, { 33e3, 0 }, { 0 }, 0, 5e3, 0.1e-6, 0.1e-6, 0, 40000 };
static double s_r_motor[2], s_r23;

static void snd_reset(void)
{
	const double dt = 1.0 / SND_RATE;
	b.motor1 = b.motor2 = 0;   // (INPUTX_DATA initial 0: 15 - 0)
	b.lfsr.d = &s_lfsr_desc;
	atd_lfsr_reset(&b.lfsr, 15750.0 / 4, 1.0, 0.5);
	if (s_game == G_DOMINOS) {
		s_dom_mixer.r[1] = 10e3 + 1.0 / (1.0 / 8.2e3 + 1.0 / 3.9e3 + 1.0 / 2.2e3 + 1.0 / 1e3);
		s_r23 = atd_adjust(60e3, 10e3, 0, 50);
		atd_dac_r1_reset(&b.mv_dac[0], &s_dom_vco_dac, 3.4, dt);
		atd_555cc_reset(&b.vco[0], 5, 0.7, 0.01e-6, 0, 0, 0, dt);
		atd_counter_reset(&b.c7492[0], 1, 0, 0, 0, 0);
		atd_dac_r1_reset(&b.crash_dac, &s_crash_dac, 3.4, dt);
		atd_sqfix_reset(&b.topple, 15750.0 / 8, 50.0, 0);
		atd_mixer_reset(&b.mix[0], &s_dom_mixer, 2, dt);
		return;
	}
	s_r_motor[0] = atd_adjust(260e3, 10e3, 1, 30);
	s_r_motor[1] = atd_adjust(260e3, 10e3, 1, 40);
	for (int i = 0; i < 2; i++) {
		atd_dac_r1_reset(&b.mv_dac[i], &s_motor_v_dac, 3.4, dt);
		atd_555cc_reset(&b.vco[i], 5, 0.7, 0.01e-6, 3.3e6, 0, 0, dt);
		atd_counter_reset(&b.c7492[i], 1, 0, 0, 0, 0);
		atd_counter_reset(&b.cqa[i], 0, 0, 0, 1, 0);
		atd_dac_r1_reset(&b.mo_dac[i], &s_motor_out_dac, 3.4, dt);
		atd_schmitt_reset(&b.skid[i], &s_screech, dt);
		atd_mixer_reset(&b.mix[i], &s_sp_mixer, 3, dt);
	}
	atd_dac_r1_reset(&b.crash_dac, &s_crash_dac, 3.4, dt);
}
static double motor(int i, int data, int attract)
{
	const double dt = 1.0 / SND_RATE;
	const double v = atd_dac_r1_step(&b.mv_dac[i], 15 - data);
	const double sq = atd_555cc_step(&b.vco[i], dt, 1, v, s_r_motor[i]);
	const double c = atd_counter_step(&b.c7492[i], 1, attract, sq);
	const int qb = (int)c & 1, qd = (int)c & 4;
	const double qa = atd_counter_step(&b.cqa[i], 1, attract, (qb != 0) != (qd != 0));
	return atd_dac_r1_step(&b.mo_dac[i], (int)c * 2 + qa);
}
static void snd_sample(void)
{
	const double dt = 1.0 / SND_RATE;
	const int attract = b.latch & 1;
	if (s_game == G_DOMINOS) {
		const double v = atd_dac_r1_step(&b.mv_dac[0], 15 - b.motor1);
		const double sq = atd_555cc_step(&b.vco[0], dt, 1, v, s_r23);
		const double c = atd_counter_step(&b.c7492[0], 1, attract, sq);
		const double tone = atd_dac_r1_step(&b.crash_dac, ((int)c & 1) ? b.crash : 0);
		const double in[2] = { atd_sqfix_step(&b.topple, dt, (b.latch >> 1) & 1, 15750.0 / 8, 3.4, 50.0, 1.7), tone };
		rbx_audio_put((int32_t)atd_mixer_step(&b.mix[0], &s_dom_mixer, 1, in));
		return;
	}
	const double m1 = motor(0, b.motor1, attract);
	const double m2 = s_game == G_SPRINT2 ? motor(1, b.motor2, attract) : 0;
	const double noise = atd_lfsr_step(&b.lfsr, dt, 1, 1.0, 0, 0.5, 15750.0 / 4);
	const double crash = atd_dac_r1_step(&b.crash_dac, noise != 0 ? b.crash : 0);
	const double sk1 = atd_schmitt_step(&b.skid[0], &s_screech, (b.latch >> 1) & 1, noise, 3.4);
	const double in1[3] = { m1, crash, sk1 };
	const double l = atd_mixer_step(&b.mix[0], &s_sp_mixer, 1, in1);
	if (s_game == G_SPRINT2) {
		const double sk2 = atd_schmitt_step(&b.skid[1], &s_screech, (b.latch >> 2) & 1, noise, 3.4);
		const double in2[3] = { m2, crash, sk2 };
		rbx_audio_put_stereo((int32_t)l, (int32_t)atd_mixer_step(&b.mix[1], &s_sp_mixer, 1, in2));
	} else
		rbx_audio_put((int32_t)l);
}

// ---- the screen and the collisions ----
static int spr_code(const uint8_t *v, int n) { return v[0x398 + 2 * n + 1] >> 3; }
static int spr_x(const uint8_t *v, int n) { return 2 * (248 - v[0x390 + n]); }
static int spr_y(const uint8_t *v, int n) { return 248 - v[0x398 + 2 * n]; }
static int tile_pen(const uint8_t *v, int x, int y)   // (the tilemap's pen at a screen pixel, 0 .. 3)
{
	const uint8_t code = v[(y >> 3) * 32 + (x >> 4)];
	return ((code >> 7) << 1) | s_tiles[code & 0x3f][y & 7][x & 15];
}
static int car_bit(const uint8_t *v, int n, int x, int y)   // (car n's pixel at a screen pixel; sprites do not wrap)
{
	const int dx = x - spr_x(v, n), dy = y - spr_y(v, n);
	if (dx < 0 || dx >= 16 || dy < 0 || dy >= 8)
		return 0;
	return s_cars[spr_code(v, n) & 31][dy][dx];
}
static void collisions(void)   // (screen_vblank: D7 = the car on the white playfield, D6 = on the black one or a car)
{
	static const uint8_t ind[4] = { 1, 0, 1, 3 };   // the tile pens' indirect colours
	const uint8_t *v = b.vram;
	for (int i = 0; i < 2; i++) {
		const int x0 = spr_x(v, i), y0 = spr_y(v, i);
		uint8_t data = 0;
		for (int y = y0; y < y0 + 8; y++) {
			if (y < 0 || y >= VIS_H)
				continue;
			for (int x = x0; x < x0 + 16; x++) {
				if (x < 0 || x >= VIS_W || !car_bit(v, i, x, y))
					continue;
				const int a = ind[tile_pen(v, x, y)];
				if (a == 0) data |= 0x40;
				if (a == 3) data |= 0x80;
				for (int j = 0; j < 4; j++)
					if (j != i && car_bit(v, j, x, y))
						data |= 0x40;
			}
		}
		b.collision[i] |= data;
	}
}
static void sp_render(void)
{
	static const uint32_t col[4] = { 0x000000, 0x5b5b5b, 0xa4a4a4, 0xffffff };
	static const uint8_t ind[12] = { 1, 0, 1, 3, 1, 3, 1, 0, 1, 2, 1, 2 };
	for (int i = 0; i < 12; i++)
		rbx_video.palette[i] = col[ind[i]];
	const uint8_t *v = s_snap->vram;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *row = v + (y >> 3) * 32;
		for (int tx = 0; tx < 32; tx++) {
			const uint8_t code = row[tx];
			const uint8_t *px = s_tiles[code & 0x3f][y & 7];
			const int base = (code >> 7) << 1;
			for (int x = 0; x < 16; x++)
				d[tx * 16 + x] = (uint16_t)(base | px[x]);
		}
	}
	for (int n = 0; n < 4; n++) {
		const int x0 = spr_x(v, n), y0 = spr_y(v, n), code = spr_code(v, n) & 31;
		for (int dy = 0; dy < 8; dy++) {
			const int y = y0 + dy;
			if (y < 0 || y >= VIS_H)
				continue;
			uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
			for (int dx = 0; dx < 16; dx++) {
				const int x = x0 + dx;
				if (x >= 0 && x < VIS_W && s_cars[code][dy][dx])
					d[x] = (uint16_t)(4 + 2 * n + 1);
			}
		}
	}
}

// ---- the 6502 ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static int service_mode(void)
{
	const uint8_t v = portv(s_p_inb);
	if (s_game == G_SPRINT1) return (v & 0x10) == 0;
	if (s_game == G_SPRINT2) return (v & 0x04) == 0;
	return (v & 0x40) == 0;
}
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x3fff;
	if (a < 0x0400)
		return b.vram[0x380 + (a & 0x7f)];
	if (a < 0x0800)
		return b.vram[a - 0x400];
	if (a >= 0x2000)
		return s_rom[a];
	if (a >= 0x1800)
		return 0;
	if (a >= 0x1400)
		return b.collision[1];
	if (a >= 0x1000)
		return b.collision[0];
	if (a >= 0x0c00) {   // sync_r
		uint8_t val = 0;
		if (b.latch & 1) val |= 0x10;
		if (b.line == 261) val |= 0x20;
		if (b.line >= 224) val |= 0x40;
		if (b.line >= 131) val |= 0x80;
		return val;
	}
	if (a == 0x0880 && s_dominos4)
		return portv(s_p_selftest);
	if (a >= 0x08c0)
		return b.steering[1];
	if (a >= 0x0880)
		return b.steering[0];
	if (a >= 0x0840)
		return portv(s_p_coin);
	if (a >= 0x0830 && a < 0x0838)
		return (uint8_t)((portv(s_p_dsw) << (2 * ((a & 3) ^ 3))) & 0xc0);
	if (a >= 0x0818 && a < 0x0820) {   // input_a_r
		uint8_t val = portv(s_p_ina);
		if (s_game == G_SPRINT2) {
			if (b.gear[0] == 1) val &= (uint8_t)~0x01;
			if (b.gear[1] == 1) val &= (uint8_t)~0x02;
			if (b.gear[0] == 2) val &= (uint8_t)~0x04;
			if (b.gear[1] == 2) val &= (uint8_t)~0x08;
			if (b.gear[0] == 3) val &= (uint8_t)~0x10;
			if (b.gear[1] == 3) val &= (uint8_t)~0x20;
		}
		return (uint8_t)((val << ((a & 7) ^ 7)) & 0x80);
	}
	if (a >= 0x0828 && a < 0x0830) {   // input_b_r
		uint8_t val = portv(s_p_inb);
		if (s_game == G_SPRINT1) {
			if (b.gear[0] == 1) val &= (uint8_t)~0x01;
			if (b.gear[0] == 2) val &= (uint8_t)~0x02;
			if (b.gear[0] == 3) val &= (uint8_t)~0x04;
		}
		return (uint8_t)((val << ((a & 7) ^ 7)) & 0x80);
	}
	return 0;
}
static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	a &= 0x3fff;
	if (a < 0x0400) {
		b.vram[0x380 + (a & 0x7f)] = v;
		return;
	}
	if (a < 0x0800) {
		b.vram[a - 0x400] = v;
		return;
	}
	switch (a & 0xff80) {
	case 0x0c00: {   // output_latch_w: bit (offset >> 4) = offset & 1
		const int bit = (a >> 4) & 7;
		b.latch = (uint8_t)((b.latch & ~(1 << bit)) | ((a & 1) << bit));
		break;
	}
	case 0x0d00: b.collision[0] = 0; break;
	case 0x0d80: b.collision[1] = 0; break;
	case 0x0e00: b.steering[0] |= 0x80; break;
	case 0x0e80: b.steering[1] |= 0x80; break;
	}
}

// ---- the frame ----
static void vblank_irq(void)
{
	if (s_game == G_SPRINT1 || s_game == G_SPRINT2) {
		const int n = s_game == G_SPRINT2 ? 2 : 1;
		for (int i = 0; i < n; i++) {
			const signed char delta = (signed char)(portv(s_p_dial[i]) - b.dial[i]);
			if (delta < 0) b.steering[i] = 0x00;
			if (delta > 0) b.steering[i] = 0x40;
			b.dial[i] = (uint8_t)(b.dial[i] + delta);
			switch (portv(s_p_gear[i]) & 15) {
			case 1: b.gear[i] = 1; break;
			case 2: b.gear[i] = 2; break;
			case 4: b.gear[i] = 3; break;
			case 8: b.gear[i] = 4; break;
			}
		}
	}
	b.motor1 = b.vram[0x394] & 15;
	b.motor2 = b.vram[0x395] & 15;
	b.crash = b.vram[0x396] & 15;
	if (!service_mode()) {
		m6502_set_nmi(&s_cpu, 1);
		m6502_set_nmi(&s_cpu, 0);
	}
}
static void sp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int64_t target = s_cpu.cycles;
	const double spl = (double)SND_RATE * 768 / 12096000.0;
	for (int line = 0; line < LINES; line++) {
		b.line = line;
		if (line == VIS_H) {   // vblank: the collisions, the frame drawn, the interrupt
			collisions();
			rbx_video_wait_idle();
			memcpy(s_snap->vram, b.vram, sizeof(s_snap->vram));
			rbx_video_frame_done();
			vblank_irq();
		}
		target += CLK_LINE;
		m6502_run_until(&s_cpu, target);
		b.snd_frac += spl;
		while (b.snd_frac >= 1.0) {
			b.snd_frac -= 1.0;
			snd_sample();
		}
	}
}

static void sp_reset(void)
{
	memset(&b, 0, offsetof(struct sp_state, state_end));
	snd_reset();
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	m6502_reset(&s_cpu);
}

static void sp_exit(void)
{
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static void merge_nibbles(const char *name, uint8_t *dst, uint32_t size)
{
	char lo_n[32], hi_n[32];
	uint32_t ls = 0, hs = 0;
	snprintf(lo_n, sizeof(lo_n), "%s:nib_low", name);
	snprintf(hi_n, sizeof(hi_n), "%s:nib_high", name);
	const uint8_t *lo = rbx_region_opt(lo_n, &ls), *hi = rbx_region_opt(hi_n, &hs);
	if (!lo || !hi)
		return;
	for (uint32_t i = 0; i < size && i < ls && i < hs; i++)
		if (lo[i] | hi[i])
			dst[i] = (uint8_t)((hi[i] << 4) | (lo[i] & 0x0f));
}

static int sp_init(const rbx_game *g)
{
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	s_game = !strcmp(init, "sprint1") ? G_SPRINT1 : !strncmp(init, "sprint2", 7) ? G_SPRINT2 : G_DOMINOS;
	s_dominos4 = !strcmp(init, "dominos4");
	s_stereo = s_game == G_SPRINT2;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint32_t ts = 0, ss = 0;
	uint8_t *tiles = rbx_region("tiles", &ts), *cars = rbx_region("sprites", &ss);
	if (!s_rom || s_rom_size < 0x4000 || !tiles || ts < 0x200 || !cars || ss < 0x200) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	merge_nibbles("maincpu", s_rom, s_rom_size);
	merge_nibbles("tiles", tiles, ts);
	merge_nibbles("sprites", cars, ss);
	if (!strcmp(init, "sprint2bl")) {   // init_sprint2bl: address bits 6 .. 9 reversed
		uint8_t *buf = malloc(s_rom_size);
		if (!buf) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		memcpy(buf, s_rom, s_rom_size);
		for (uint32_t i = 0; i < s_rom_size; i++) {
			const uint32_t j = (i & ~0x3c0u) | (((i >> 6) & 1) << 9) | (((i >> 7) & 1) << 8) | (((i >> 8) & 1) << 7) |
			                   (((i >> 9) & 1) << 6);
			s_rom[i] = buf[j];
		}
		free(buf);
	}
	for (int t = 0; t < 64; t++)   // tile_layout: 16 x 8, each bit twice, a byte a row
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 16; x++)
				s_tiles[t][y][x] = (uint8_t)((tiles[t * 8 + y] >> (7 - (x >> 1))) & 1);
	for (int c = 0; c < 32; c++)   // car_layout: 16 x 8, two bytes a row, each byte's bit 0 first
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 16; x++)
				s_cars[c][y][x] = (uint8_t)((cars[c * 16 + y * 2 + (x >> 3)] >> (x & 7)) & 1);
	s_p_dsw = rbx_port_find("DSW");
	s_p_ina = rbx_port_find("INA");
	s_p_inb = rbx_port_find("INB");
	s_p_coin = rbx_port_find("COIN");
	s_p_gear[0] = rbx_port_find("GEAR_P1");
	s_p_gear[1] = rbx_port_find("GEAR_P2");
	s_p_dial[0] = rbx_port_find("DIAL_P1");
	s_p_dial[1] = rbx_port_find("DIAL_P2");
	s_p_selftest = rbx_port_find("SELFTTEST");
	s_bp = (struct sp_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_bp || !s_snap || (s_stereo ? rbx_audio_setup_stereo(SND_RATE) : rbx_audio_setup(SND_RATE)) ||
	    rbx_video_setup(VIS_W, VIS_H, 12)) {
		rbx_fail("%s: out of memory", g->set);
		sp_exit();
		return -1;
	}
	sp_reset();
	return 0;
}

static int sp_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sprint2", &b, (uint32_t)offsetof(struct sp_state, state_end));
	if (!rc && load) {
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
		b.lfsr.d = &s_lfsr_desc;
	}
	return rc ? -1 : 0;
}

static int sp_save(void *ctx) { return sp_state(ctx, 0); }
static int sp_load(void *ctx) { return sp_state(ctx, 1); }
static int sp_supported(const char *machine)
{
	return !strncmp(machine, "sprint1:", 8) || !strncmp(machine, "sprint2:", 8) || !strncmp(machine, "dominos:", 8) ||
	       !strncmp(machine, "dominos4:", 9);
}

const rbx_driver rbx_drv_sprint2 = { "Atari Sprint 2", sp_init, sp_exit, sp_reset, sp_frame, sp_save, sp_load,
                                     sp_supported, sp_render, NULL };
