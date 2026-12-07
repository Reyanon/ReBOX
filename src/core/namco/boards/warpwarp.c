/*  Namco Warp & Warp / Bomb Bee / Cutie Q and the black-and-white Gee Bee boards (Gee Bee, SOS, Navarone, Kaitei
    Takara Sagashi). Ported from MAME src/mame/namco/warpwarp.cpp, warpwarp_v.cpp, warpwarp_a.cpp (BSD-3-Clause,
    copyright-holders: Chris Hardy, Nicola Salmoria, Juergen Buchmueller), geebee.cpp (GPL-2.0+, copyright-holders:
    Juergen Buchmueller) and MAME's compute_resistor_weights (src/emu/video/resnet.cpp, BSD-3-Clause, Couriersud).
    An 8080 at 2.048 MHz; a 34 x 28 tilemap of 8x8x1 tiles with a colour byte each (256 colours on black), the ball
    (a 4x4 square of its own grey); the custom sound (a noise / tone generator and a music counter with their decaying
    volumes, 192 kHz); IRQ at the vblank while the ball is on. 272 x 224 of 384 x 264 at 6.144 MHz.
    The Gee Bee boards: the 1 KB tilemap with the background / white select latch, a 1-bit palette (Kaitei's colour or
    black-and-white by its config switch), the paddle (or the 2-way stick as fixed values), and the custom sound's
    tone / noise generator alone at 8 kHz (geebee.cpp). Not done: flip screen's tilemap flip.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/i8080/i8080.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 272
#define VIS_H 224
#define LINES 264
#define CPU_CLOCK 2048000
#define FRAME_MHZ 60606            // 6.144 MHz / (384 x 264)
#define SND_RATE 192000            // (16H: 18.432 MHz / 3 / 2 / 16)
#define CLOCK_1V 24000             // (18.432 MHz / 3 / 2 / 384)

static int s_warpwarp;             // the warpwarp map (else bombbee's); its joystick mapping
enum { GB_NONE, GB_GEEBEE, GB_NAVARONE, GB_SOS, GB_KAITEI };
static int s_gb, s_gb_joy, s_ball_pen, s_ball_sx, s_ball_sy;   // (the Gee Bee boards; init_*'s values)
static int s_port_sw[3], s_port_in1, s_port_in2, s_port_config;
static void gb_palette(void);
static uint8_t *s_rom, *s_gfx;
static uint32_t s_rom_size, s_gfx_size;
static int s_port_in0, s_port_dsw1, s_port_vol1, s_port_vol2;
static uint32_t s_pal[0x201];
static int16_t s_decay[0x8000];

static struct ww_state {
	uint8_t ram[0x400], vram[0x800];
	uint8_t latch[8], ball_h, ball_v;
	// the sound device
	uint8_t sound_latch, music1, music2;
	int32_t sound_volume, music_volume, sound_signal, music_signal;
	uint16_t noise;
	int32_t vcarry, vcount, mcarry, mcount;
	double sound_tick, music_tick, sound_period, music_period;   // (the decay timers, in samples)
	uint32_t snd_frac;
	uint64_t cpu_frac;
	int64_t cpu_done, snd_done;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static i8080_t s_cpu;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static struct {
	uint8_t vram[0x800];
	uint8_t ball_on, ball_h, ball_v, flip, bgw;
} *s_snap;

// ---- the sound (warpwarp_sound_device), run to the CPU's time ----
static void snd_step(void)
{
	if (b.sound_period > 0 && b.sound_volume > 0 && (b.sound_tick -= 1.0) <= 0) {
		b.sound_tick += b.sound_period;
		b.sound_volume--;
	}
	if (b.music_period > 0 && b.music_volume > 0 && (b.music_tick -= 1.0) <= 0) {
		b.music_tick += b.music_period;
		b.music_volume--;
	}
	b.mcarry -= SND_RATE / (4 * (64 - b.music1));
	while (b.mcarry < 0) {
		b.mcarry += SND_RATE;
		b.mcount++;
		b.music_signal = (b.mcount & ~b.music2 & 15) ? s_decay[b.music_volume] : 0;
		if ((b.music2 & 32) && (b.noise & 0x8000))
			b.music_signal = s_decay[b.music_volume];
	}
	b.vcarry -= CLOCK_1V;
	while (b.vcarry < 0) {
		b.vcarry += SND_RATE;
		b.vcount++;
		if ((b.vcount & 3) == 2)
			b.noise = (uint16_t)(((b.noise & 1) == ((b.noise >> 10) & 1)) ? (b.noise << 1) | 1 : b.noise << 1);
		const int16_t d = s_decay[b.sound_volume];
		switch (b.sound_latch & 7) {
		case 0: b.sound_signal = (b.vcount & 0x04) ? d : 0; break;
		case 1: b.sound_signal = (b.vcount & 0x08) ? d : 0; break;
		case 2: b.sound_signal = (b.vcount & 0x10) ? d : 0; break;
		case 3: b.sound_signal = (b.vcount & 0x20) ? d : 0; break;
		case 4: b.sound_signal = !(b.vcount & 0x01) && !(b.vcount & 0x10) ? d : 0; break;
		case 5: b.sound_signal = !(b.vcount & 0x02) && !(b.vcount & 0x20) ? d : 0; break;
		case 6: b.sound_signal = !(b.vcount & 0x04) && !(b.vcount & 0x40) ? d : 0; break;
		default: b.sound_signal = (b.noise & 0x8000) ? d : 0; break;
		}
	}
	if (s_mix_n < s_mix_cap)
		s_mix[s_mix_n++] = (b.sound_signal + b.music_signal) / 2;   // (put_int(.., 32768 * 2))
}
// ---- the Gee Bee sound (geebee_sound_device): the tone / noise part at 1V = 8 kHz ----
#define GB_RATE 8000
static void gb_snd_step(void)
{
	if (s_mix_n < s_mix_cap)
		s_mix[s_mix_n++] = b.sound_signal;   // (put_int(.., 32768))
	b.sound_tick -= 1.0;   // (the decay timer's ticks within the sample)
	while (b.sound_volume > 0 && b.sound_tick <= 0) {
		b.sound_tick += b.sound_period;
		b.sound_volume--;
	}
	b.vcount++;
	if ((b.vcount & 3) == 2)
		b.noise = (uint16_t)(((b.noise & 1) == ((b.noise >> 10) & 1)) ? (b.noise << 1) | 1 : b.noise << 1);
	const int16_t d = s_decay[b.sound_volume];
	switch (b.sound_latch & 7) {
	case 0: b.sound_signal = (b.vcount & 0x04) ? d : 0; break;
	case 1: b.sound_signal = (b.vcount & 0x08) ? d : 0; break;
	case 2: b.sound_signal = (b.vcount & 0x10) ? d : 0; break;
	case 3: b.sound_signal = (b.vcount & 0x20) ? d : 0; break;
	case 4: b.sound_signal = !(b.vcount & 0x01) && !(b.vcount & 0x10) ? d : 0; break;
	case 5: b.sound_signal = !(b.vcount & 0x02) && !(b.vcount & 0x20) ? d : 0; break;
	case 6: b.sound_signal = !(b.vcount & 0x04) && !(b.vcount & 0x40) ? d : 0; break;
	default: b.sound_signal = (b.noise & 0x8000) ? d : 0; break;
	}
}
static void snd_sync(void)
{
	if (s_gb) {   // (8000 / 2048000 = 1 / 256)
		const int64_t want = b.cpu_done / 256;
		while (b.snd_done < want) {
			gb_snd_step();
			b.snd_done++;
		}
		return;
	}
	// (to the CPU's clocks run so far: the line's start for a write within a line) samples due: the CPU clocks done * 192000 / 2048000 (= 3 / 32)
	const int64_t want = (b.cpu_done * 3) / 32;
	while (b.snd_done < want) {
		snd_step();
		b.snd_done++;
	}
}
// the decay timers' periods (attotime::from_hz(32768) * n / 100000) in samples
static double period(int n) { return (double)SND_RATE / 32768.0 * n / 100000.0; }
static void gb_sound_w(uint8_t data)
{
	snd_sync();
	b.sound_latch = data;
	b.sound_volume = 0x7fff;
	b.noise = 0;
	// (the decay timer: attotime::from_hz(32768) * n / 100000, in 8 kHz samples)
	b.sound_period = (double)GB_RATE / 32768.0 * ((data & 8) ? 14058 : 29060) / 100000.0;
	b.sound_tick = b.sound_period;
}
static void sound_w(uint8_t data)
{
	snd_sync();
	b.sound_latch = data & 0x0f;
	b.sound_volume = 0x7fff;
	b.noise = 0;
	b.sound_period = period((b.sound_latch & 8) ? 95850 : 191700);
	b.sound_tick = b.sound_period;
}
static void music1_w(uint8_t data)
{
	snd_sync();
	b.music1 = data & 0x3f;
}
static void music2_w(uint8_t data)
{
	snd_sync();
	b.music2 = data & 0x3f;
	b.music_volume = 0x7fff;
	b.music_period = period((b.music2 & 0x10) ? 95850 : 300330);
	b.music_tick = b.music_period;
}

// ---- the 8080 ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t vol_r(void)
{
	const uint8_t res = portv((b.latch[7] & 1) ? s_port_vol2 : s_port_vol1);
	if (s_warpwarp) {   // (handle_joystick: the 4-way stick as fixed VOLIN values)
		if (res & 1) return 0x0f;
		if (res & 2) return 0x3f;
		if (res & 4) return 0x6f;
		if (res & 8) return 0x9f;
		return 0xff;
	}
	return res;
}
static uint16_t io_base(void) { return s_warpwarp ? 0xc000 : 0x6000; }
static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	const uint16_t io = io_base();
	if (a >= io && a < io + 0x40) {
		switch ((a - io) & 0x30) {
		case 0x00: return (uint8_t)((portv(s_port_in0) >> (a & 7)) & 1);
		case 0x10: return vol_r();
		case 0x20: return (uint8_t)((portv(s_port_dsw1) >> (a & 7)) & 1);
		}
		return 0xff;
	}
	return 0xff;
}
static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_warpwarp ? (a >= 0x8000 && a < 0x8400) : (a >= 0x2000 && a < 0x2400)) {
		b.ram[a & 0x3ff] = v;
		return;
	}
	if (a >= 0x4000 && a < 0x4800) {
		b.vram[a - 0x4000] = v;
		return;
	}
	const uint16_t io = io_base();
	if (a >= io && a < io + 0x40) {
		switch ((a - io) & 0x30) {
		case 0x00:   // out0_w
			switch (a & 3) {
			case 0: b.ball_h = v; break;
			case 1: b.ball_v = v; break;
			case 2: sound_w(v); break;
			}
			break;
		case 0x10: music1_w(v); break;
		case 0x20: music2_w(v); break;
		case 0x30:   // the LS259 (d0)
			b.latch[a & 7] = v & 1;
			if ((a & 7) == 6 && !(v & 1))   // ball_on_w(0): the IRQ line cleared
				i8080_set_input(&s_cpu, I8080_INTR_LINE, 0);
			break;
		}
	}
}
// the Gee Bee boards' map
static uint8_t gb_in_r(int offset)
{
	offset &= 3;
	if (offset < 3)
		return portv(s_port_sw[offset]);
	int res = (b.latch[7] & 1) ? portv(s_port_in2) : portv(s_port_in1);   // (cocktail: player 2's)
	if (s_gb_joy) {   // (handle_joystick: the 2-way stick as two fixed VOLIN values)
		// (the fake ports' PORT_BIT(.., 0x00, ..) reach the table as active-low: pressed reads 0)
		res ^= 3;
		if (res & 2) return 0x9f;
		if (res & 1) return 0x0f;
		return 0x60;
	}
	return (uint8_t)res;
}
static void gb_out6_w(int offset, uint8_t v)
{
	switch (offset & 3) {
	case 0: b.ball_h = v; break;
	case 1: b.ball_v = v; break;
	case 3: gb_sound_w(v); break;
	}
}
static void gb_latch_w(int bit, uint8_t v)
{
	b.latch[bit & 7] = v & 1;
	if ((bit & 7) == 6 && !(v & 1))   // ball_on_w(0): the IRQ line cleared
		i8080_set_input(&s_cpu, I8080_INTR_LINE, 0);
}
static uint8_t gb_rd(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x5000 && a < 0x5400)
		return gb_in_r(a);
	return 0xff;
}
static void gb_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x2800)
		b.vram[a & 0x3ff] = v;
	else if (a >= 0x4000 && a < 0x4100)
		b.ram[a & 0xff] = v;
	else if (a >= 0x6000 && a < 0x7000)
		gb_out6_w(a, v);
	else if (a >= 0x7000 && a < 0x8000)
		gb_latch_w(a, v);
}
static uint8_t gb_io_in(void *u, uint8_t p)
{
	(void)u;
	return (p >= 0x50 && p < 0x54) ? gb_in_r(p) : 0xff;
}
static void gb_io_out(void *u, uint8_t p, uint8_t v)
{
	(void)u;
	if (p >= 0x60 && p < 0x70)
		gb_out6_w(p, v);
	else if (p >= 0x70 && p < 0x80)
		gb_latch_w(p, v);
}
static uint8_t irq_ack(void *u, int line) { (void)u; (void)line; return 0xff; }   // (RST 7)

// ---- drawing ----
static int tile_index(int col, int row)   // tilemap_scan: 32 x 32 to 34 x 28
{
	row += 2;
	col--;
	if (col & 0x20)
		return row + ((col & 1) << 5);
	return col + (row << 5);
}
static void gb_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint32_t n = s_gfx_size / 8;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const uint8_t code = s_snap->vram[tile_index(x >> 3, y >> 3) & 0x3ff];
			int color = s_snap->bgw & 1;
			if (s_gb == GB_GEEBEE || s_gb == GB_KAITEI)
				color |= (code & 0x80) >> 6;
			const uint8_t row = n ? s_gfx[rbx_wrap(code, n) * 8 + (uint32_t)(y & 7)] : 0;
			d[x] = (uint16_t)(color * 2 + ((row >> (7 - (x & 7))) & 1));
		}
	}
	if (s_snap->ball_on) {   // draw_ball
		const int x = 264 - s_snap->ball_h, y = 240 - s_snap->ball_v;
		for (int i = s_ball_sy; i > 0; i--)
			for (int j = s_ball_sx; j > 0; j--) {
				const int px = x - j, py = y - i;
				if (px >= 0 && px < VIS_W && py >= 0 && py < VIS_H)
					bm[py * pitch + px] = (uint16_t)s_ball_pen;
			}
	}
}
static void ww_render(void)
{
	if (s_gb) {
		gb_render();
		return;
	}
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int idx = tile_index(x >> 3, y >> 3) & 0x3ff;
			const uint8_t code = s_snap->vram[idx], color = s_snap->vram[idx + 0x400];
			const uint8_t row = (uint32_t)code * 8 + (uint32_t)(y & 7) < s_gfx_size ? s_gfx[(uint32_t)code * 8 + (uint32_t)(y & 7)] : 0;
			d[x] = (uint16_t)(color * 2 + ((row >> (7 - (x & 7))) & 1));
		}
	}
	if (s_snap->ball_on) {   // draw_ball: a 4 x 4 square left of / above (264 - h, 240 - v)
		const int x = 264 - s_snap->ball_h, y = 240 - s_snap->ball_v;
		for (int i = 4; i > 0; i--)
			for (int j = 4; j > 0; j--) {
				const int px = x - j, py = y - i;
				if (px >= 0 && px < VIS_W && py >= 0 && py < VIS_H)
					bm[py * pitch + px] = 0x200;
			}
	}
}

// ---- the frame ----
static void ww_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {   // the vblank: the screen to the render; IRQ while the ball is on
			rbx_video_wait_idle();
			memcpy(s_snap->vram, b.vram, sizeof(b.vram));
			s_snap->ball_on = b.latch[6];
			s_snap->ball_h = b.ball_h;
			s_snap->ball_v = b.ball_v;
			s_snap->flip = b.latch[7];
			s_snap->bgw = b.latch[5];
			rbx_video_frame_done();
			if (b.latch[6])
				i8080_set_input(&s_cpu, I8080_INTR_LINE, 1);
		}
		const int c = rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		b.cpu_done += i8080_run(&s_cpu, c);
		snd_sync();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
	b.frame++;
}

static void ww_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memset(&s_cpu, 0, sizeof(s_cpu.s));
	s_cpu.read = s_gb ? gb_rd : rd;
	s_cpu.write = s_gb ? gb_wr : wr;
	s_cpu.in = s_gb ? gb_io_in : NULL;
	s_cpu.out = s_gb ? gb_io_out : NULL;
	s_cpu.irq_ack = irq_ack;
	i8080_init(&s_cpu, 0);
	if (s_gb) {
		for (int p = 0; p < 256; p++)
			s_cpu.rpage[p] = NULL;
		for (int p = 0; p < 0x20 && (uint32_t)p * 256 + 256 <= s_rom_size; p++)
			s_cpu.rpage[p] = s_rom + p * 256;
		for (int p = 0; p < 8; p++) {
			s_cpu.rpage[0x20 + p] = b.vram + (p & 3) * 256;
			if ((uint32_t)p * 256 + 256 <= s_gfx_size)
				s_cpu.rpage[0x30 + p] = s_gfx + p * 256;   // (the character ROM at 0x3000)
		}
		s_cpu.rpage[0x40] = b.ram;
		if (s_gb == GB_KAITEI)   // (MACHINE_RESET kaitei: the colour or black-and-white palette by the config switch)
			gb_palette();
		i8080_reset(&s_cpu);
		s_mix_n = 0;
		return;
	}
	const int rom_end = s_warpwarp ? 0x40 : 0x20;
	for (int p = 0; p < 256; p++)
		s_cpu.rpage[p] = NULL;
	for (int p = 0; p < rom_end && (uint32_t)p * 256 + 256 <= s_rom_size; p++)
		s_cpu.rpage[p] = s_rom + p * 256;
	for (int p = 0; p < 4; p++)
		s_cpu.rpage[(s_warpwarp ? 0x80 : 0x20) + p] = b.ram + p * 256;
	for (int p = 0; p < 8; p++) {
		s_cpu.rpage[0x40 + p] = b.vram + p * 256;
		if ((uint32_t)p * 256 + 256 <= s_gfx_size)
			s_cpu.rpage[0x48 + p] = s_gfx + p * 256;   // (the character ROM readable at 0x4800)
	}
	i8080_reset(&s_cpu);
	s_mix_n = 0;
}

static void ww_exit(void)
{
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

// MAME compute_resistor_weights(0, 255, -1.0, ...) for the three networks (150 ohm pull-downs): each resistor's
// output alone, all scaled so that the network with the greatest total gives 255
static double net_weights(const double *r, int n, double pd, double *w)
{
	double sum = 0;
	for (int k = 0; k < n; k++) {
		double r0 = 1.0 / pd, r1 = 1.0 / 1e12;
		for (int j = 0; j < n; j++) {
			if (j == k) r1 += 1.0 / r[j];
			else r0 += 1.0 / r[j];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		w[k] = r0 / (r1 + r0);
		sum += w[k];
	}
	return sum;
}
static void make_palette(void)
{
	static const double rg[3] = { 1600, 820, 390 }, bl[2] = { 820, 390 }, ball[1] = { 220 };
	double wrg[3], wb[2], wball[1];
	const double s1 = net_weights(rg, 3, 150, wrg), s2 = net_weights(bl, 2, 150, wb), s3 = net_weights(ball, 1, 150, wball);
	double mx = s1 > s2 ? s1 : s2;
	if (s3 > mx) mx = s3;
	const double scale = 255.0 / mx;
	for (int i = 0; i < 3; i++) wrg[i] *= scale;
	for (int i = 0; i < 2; i++) wb[i] *= scale;
	wball[0] *= scale;
	for (int i = 0; i < 0x100; i++) {
		const int r = (int)(wrg[0] * (i & 1) + wrg[1] * ((i >> 1) & 1) + wrg[2] * ((i >> 2) & 1) + 0.5);
		const int g = (int)(wrg[0] * ((i >> 3) & 1) + wrg[1] * ((i >> 4) & 1) + wrg[2] * ((i >> 5) & 1) + 0.5);
		const int bb = (int)(wb[0] * ((i >> 6) & 1) + wb[1] * ((i >> 7) & 1) + 0.5);
		s_pal[i << 1] = 0;
		s_pal[(i << 1) | 1] = (uint32_t)(r << 16 | g << 8 | bb);
	}
	const int gr = (int)wball[0];   // (rgb_t(weight_ball[0], ...): the double truncated)
	s_pal[0x200] = (uint32_t)(gr << 16 | gr << 8 | gr);
}

static void gb_palette(void)
{
	static const uint32_t pens[3] = { 0x000000, 0xffffff, 0x7f7f7f };
	memset(s_pal, 0, sizeof(s_pal));
	switch (s_gb) {
	case GB_GEEBEE: {
		static const int k[8] = { 0, 1, 1, 0, 0, 2, 2, 0 };
		for (int i = 0; i < 8; i++)
			s_pal[i] = pens[k[i]];
		break;
	}
	case GB_NAVARONE:
		s_pal[1] = s_pal[2] = 0xffffff;
		break;
	case GB_SOS:
		s_pal[0] = s_pal[3] = 0xffffff;
		break;
	case GB_KAITEI:
		if (portv(s_port_config) & 1) {   // colour
			static const uint32_t c[9] = { 0, 0x00ffff, 0x00ffff, 0, 0, 0x00ff00, 0x00ff00, 0, 0xff0000 };
			memcpy(s_pal, c, sizeof(c));
		} else {
			static const int k[9] = { 0, 1, 1, 0, 0, 1, 1, 0, 1 };
			for (int i = 0; i < 9; i++)
				s_pal[i] = pens[k[i]];
		}
		break;
	}
}
static int ww_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct ww_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_warpwarp = !strcmp(g->machine, "warpwarp");
	s_gb = !strcmp(g->machine, "geebee") || !strcmp(g->machine, "geebeeb") ? GB_GEEBEE :
	       !strcmp(g->machine, "navarone") ? GB_NAVARONE : !strcmp(g->machine, "sos") ? GB_SOS :
	       !strcmp(g->machine, "kaitei") ? GB_KAITEI : GB_NONE;
	// (init_geebee / navarone / sos / kaitei / kaitein)
	s_gb_joy = s_gb == GB_NAVARONE || s_gb == GB_SOS || !strcmp(g->set, "kaitein");
	s_ball_pen = s_gb == GB_KAITEI ? 8 : s_gb == GB_SOS ? 0 : 1;
	s_ball_sx = s_gb == GB_KAITEI ? 1 : 4;
	s_ball_sy = s_gb == GB_KAITEI ? 16 : s_gb == GB_SOS ? 2 : 4;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx1", &s_gfx_size);
	if (!s_rom || !s_gfx) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 0x8000; i++)   // the decay table
		s_decay[0x7fff - i] = (int16_t)(0x7fff / exp(1.0 * i / 4096));
	s_port_sw[0] = rbx_port_find("SW0");
	s_port_sw[1] = rbx_port_find("SW1");
	s_port_sw[2] = rbx_port_find("DSW2");
	s_port_in1 = rbx_port_find("IN1");
	s_port_in2 = rbx_port_find("IN2");
	s_port_config = rbx_port_find("CONFIG");
	if (s_gb)
		gb_palette();
	else
		make_palette();
	s_port_in0 = rbx_port_find("IN0");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_vol1 = rbx_port_find("VOLIN1");
	s_port_vol2 = rbx_port_find("VOLIN2");
	s_mix_cap = SND_RATE / 50 + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_snap || rbx_audio_setup(s_gb ? GB_RATE : SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 0x201)) {
		rbx_fail("%s: out of memory", g->set);
		ww_exit();
		return -1;
	}
	ww_reset();
	return 0;
}

static int ww_state(void *ctx, int load)
{
	i8080_state c = s_cpu.s;
	int rc = 0;
	rc |= rbx_state_io(ctx, "i8080", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "warpwarp", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	if (!rc && load)
		s_cpu.s = c;
	return rc ? -1 : 0;
}

static int ww_save(void *ctx) { return ww_state(ctx, 0); }
static int ww_load(void *ctx) { return ww_state(ctx, 1); }
static int ww_supported(const char *machine)
{
	return !strcmp(machine, "warpwarp") || !strcmp(machine, "bombbee") || !strcmp(machine, "geebee") ||
	       !strcmp(machine, "geebeeb") || !strcmp(machine, "navarone") || !strcmp(machine, "sos") ||
	       !strcmp(machine, "kaitei");
}

const rbx_driver rbx_drv_warpwarp = { "Namco Warp & Warp", ww_init, ww_exit, ww_reset, ww_frame, ww_save, ww_load,
                                      ww_supported, ww_render, NULL };
