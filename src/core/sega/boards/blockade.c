/*  Gremlin Blockade hardware: Blockade, CoMotion, Blasto, Hustle, Minesweeper.
    Ported from MAME src/mame/sega/blockade.cpp (BSD-3-Clause, copyright-holders: Frank Palazzolo, Dirk Best).
    An 8080A at 2.079 MHz halted (its READY line) when it writes the video RAM outside the vblank, until the vblank
    starts; a coin pulses its reset and is latched for the game; a 32 x 28 tilemap of 8 x 8 1bpp characters.
    Sound: the note divider (a 93681.5 Hz clock into a preloaded 8-bit counter and a /2 stage) through its CR filter,
    and MAME's sample set for the boom (samples/blockade.zip, silent without, as MAME).
    256 x 224 of 330 x 262 at 5.1975 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/i8080/i8080.h"
#include "../../sound/samples.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_H 224
#define LINES 262
#define LINE_CYCLES 132            // (330 pixel clocks at 20.79 MHz / 4; the CPU at 20.79 MHz / 10)
#define FRAME_MHZ 60118            // 5.1975 MHz / (330 x 262)
#define SND_RATE 48000
#define PIXCLOCK 5197500

static uint8_t *s_rom, *s_gfx;
static uint32_t s_rom_size, s_gfx_size;
static int s_port_coin, s_port[3];
static int16_t *s_boom;
static uint32_t s_boom_len;
static double s_cr_k;

static struct bl_state {
	uint8_t vram[0x400], ram[0x100];
	uint8_t coin_latch, coin_inserted, coin_prev, halted, vblank;
	uint8_t note_data;
	int32_t count1, count2;
	double note_left, cr_v;
	uint32_t boom_pos;
	uint8_t boom_on;
	uint64_t smp_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static i8080_t s_cpu;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint8_t s_snap[0x400];

// ---- sound ----
static void snd_run(int n)
{
	for (int i = 0; i < n; i++) {
		// DISCRETE_NOTE(1, 93681.5, data, 255, 1, DISC_CLK_IS_FREQ | DISC_OUT_IS_ENERGY)
		const double cycles = b.note_left + 93681.5 / SND_RATE;
		const int inc = (int)cycles;
		b.note_left = cycles - inc;
		const int last = b.count2;
		if (b.note_data != 255)
			for (int c = 0; c < inc; c++)
				if (++b.count1 > 255) {
					b.count1 = b.note_data;
					b.count2 ^= 1;
				}
		double v = b.count2;
		if (b.count2 != last) {   // (DISC_OUT_IS_ENERGY: the change's x_time, the time left over the sample time)
			const double xt = inc && b.note_left != 0 ? b.note_left / (93681.5 / SND_RATE) : 1.0;
			v = last + (b.count2 - last) * xt;
		}
		// DISCRETE_CRFILTER(35k, 0.01u): the output before the cap moves; DISCRETE_OUTPUT(7500)
		const double cr = v - b.cr_v;
		b.cr_v += cr * s_cr_k;
		double out = cr * 7500.0 / 32768.0;
		if (b.boom_on) {
			if (s_boom && b.boom_pos < s_boom_len)
				out += s_boom[b.boom_pos++] * 0.25 / 32768.0;
			else
				b.boom_on = 0;
		}
		if (s_mix_n < s_mix_cap)
			s_mix[s_mix_n++] = (int32_t)(out * 32767.0);
	}
}

// ---- the CPU ----
static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) {
		a &= 0x1fff;
		return a < 0x800 && a < s_rom_size ? s_rom[a] : 0;
	}
	if (a & 0x1000)
		return b.ram[a & 0xff];
	return b.vram[a & 0x3ff];
}
static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000)
		return;
	if (a & 0x1000) {
		b.ram[a & 0xff] = v;
		return;
	}
	b.vram[a & 0x3ff] = v;
	if (!b.vblank) {   // (halted until the vblank starts)
		b.halted = 1;
		s_cpu.s.icount = 0;
	}
}
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }
static uint8_t io_in(void *u, uint8_t p)
{
	(void)u;
	switch (p) {
	case 1: return portv(s_port[0]);
	case 2: return portv(s_port[1]);
	case 4: return portv(s_port[2]);
	}
	return 0;
}
static void io_out(void *u, uint8_t p, uint8_t v)
{
	(void)u;
	switch (p) {
	case 1:   // coin_latch_w
		if (v & 0x80) {
			b.coin_latch = b.coin_inserted;
			b.coin_inserted = 0;
			rbx_port_custom(s_port[0], 0x80, b.coin_latch ? 0x80 : 0);
		}
		break;
	case 2: b.note_data = v; break;   // sound_freq_w
	case 4: b.boom_on = 1; b.boom_pos = 0; break;   // env_on_w
	}
}

// ---- drawing ----
static void bl_render(void)
{
	rbx_video.palette[0] = 0;
	rbx_video.palette[1] = 0xffffff;
	const uint32_t n = s_gfx_size / 8;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint32_t code = rbx_wrap(s_snap[(y >> 3) * 32 + (x >> 3)], n);
			d[x] = (s_gfx[code * 8 + (y & 7)] >> (7 - (x & 7))) & 1;
		}
	}
}

// ---- the frame ----
static void bl_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint8_t coin = (uint8_t)(portv(s_port_coin) & 1);   // (coin_inserted: a coin pulses the CPU's reset)
	if (coin != b.coin_prev) {
		b.coin_prev = coin;
		b.coin_inserted = coin;
		if (coin)
			i8080_reset(&s_cpu);
	}
	// (from the vblank's start, as MAME's screen starts there)
	for (int i = 0; i < LINES; i++) {
		const int line = (VIS_H + i) % LINES;
		if (line == VIS_H) {
			b.vblank = 1;
			b.halted = 0;   // (vblank_tick: READY again)
		} else if (line == 0)
			b.vblank = 0;
		if (!b.halted)
			i8080_run(&s_cpu, LINE_CYCLES);
		b.smp_frac += (uint64_t)SND_RATE * 330;
		const int n = (int)(b.smp_frac / PIXCLOCK);
		b.smp_frac -= (uint64_t)n * PIXCLOCK;
		snd_run(n);
	}
	rbx_video_wait_idle();
	memcpy(s_snap, b.vram, sizeof(s_snap));
	rbx_video_frame_done();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void bl_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memset(&s_cpu, 0, sizeof(s_cpu.s));
	s_cpu.read = rd;
	s_cpu.write = wr;
	s_cpu.in = io_in;
	s_cpu.out = io_out;
	i8080_init(&s_cpu, 0);
	for (int p = 0; p < 256; p++)
		s_cpu.rpage[p] = NULL;
	for (int m = 0; m < 4; m++)
		for (int p = 0; p < 8; p++)
			if ((uint32_t)p * 256 + 256 <= s_rom_size)
				s_cpu.rpage[m * 0x20 + p] = s_rom + p * 256;
	i8080_reset(&s_cpu);
	rbx_port_custom(s_port[0], 0x80, 0);
	b.coin_prev = (uint8_t)(portv(s_port_coin) & 1);
	b.vblank = 1;
	s_mix_n = 0;
}

static void bl_exit(void)
{
	free(s_boom);
	s_boom = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int bl_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct bl_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx1", &s_gfx_size);
	if (!s_rom || !s_gfx || s_gfx_size < 8) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// (ROM_LOAD_NIB_HIGH / _LOW: the loader keeps the halves in their own regions)
	static const char *const nib[2] = { "maincpu", "gfx1" };
	for (int r = 0; r < 2; r++) {
		char lo_n[32], hi_n[32];
		uint32_t ls = 0, hs = 0;
		snprintf(lo_n, sizeof(lo_n), "%s:nib_low", nib[r]);
		snprintf(hi_n, sizeof(hi_n), "%s:nib_high", nib[r]);
		const uint8_t *lo = rbx_region_opt(lo_n, &ls), *hi = rbx_region_opt(hi_n, &hs);
		uint8_t *dst = r ? s_gfx : s_rom;
		const uint32_t size = r ? s_gfx_size : s_rom_size;
		if (lo && hi && ls >= size && hs >= size)
			for (uint32_t i = 0; i < size; i++)
				dst[i] = (uint8_t)((lo[i] & 0x0f) | (hi[i] << 4));
	}
	s_port_coin = rbx_port_find("coin");
	s_port[0] = rbx_port_find("IN0");
	s_port[1] = rbx_port_find("IN1");
	s_port[2] = rbx_port_find("IN2");
	s_cr_k = 1.0 - exp(-1.0 / SND_RATE / (35e3 * 0.01e-6));
	s_mix_cap = SND_RATE / 50 + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 2)) {
		rbx_fail("%s: out of memory", g->set);
		bl_exit();
		return -1;
	}
	rbx_zip *z = rbx_samples_open("blockade");   // (every set's samples: "*blockade")
	if (z) {
		s_boom = rbx_sample_load(z, "boom", SND_RATE, &s_boom_len);
		rbx_zip_close(z);
	}
	bl_reset();
	return 0;
}

static int bl_state(void *ctx, int load)
{
	i8080_state c = s_cpu.s;
	int rc = 0;
	rc |= rbx_state_io(ctx, "i8080", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "blockade", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	if (!rc && load) {
		s_cpu.s = c;
		rbx_port_custom(s_port[0], 0x80, b.coin_latch ? 0x80 : 0);
	}
	return rc ? -1 : 0;
}

static int bl_save(void *ctx) { return bl_state(ctx, 0); }
static int bl_load(void *ctx) { return bl_state(ctx, 1); }
static int bl_supported(const char *machine) { return !strcmp(machine, "blockade"); }

const rbx_driver rbx_drv_blockade = { "Gremlin Blockade", bl_init, bl_exit, bl_reset, bl_frame, bl_save, bl_load,
                                      bl_supported, bl_render, NULL };
