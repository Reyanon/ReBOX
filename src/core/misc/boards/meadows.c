/*  Meadows Games S2650 hardware: Dead Eye, Gypsy Juggler, 3-D Bowling, Inferno. Ported from MAME 0.289
    src/mame/meadows/meadows.cpp (BSD-3-Clause, copyright-holders: Juergen Buchmueller).
    A Signetics 2650 at 5 MHz / 8 (Inferno 5 MHz / 24) with a 32 x 30 character screen and four 16x16 1bpp sprites
    (sprite RAM writes update the screen up to the beam first, as MAME's update_partial), the vblank toggling the sense
    line; a second 2650 for the sound (its sense line toggled at 5 MHz / 131072): an 8-bit DAC and two counters played
    as MAME does, a 2-sample loop of +-120*256 through its samples device (linear interpolation: a triangle wave). The
    hsync / vsync chain reads give the beam position from the CPU's clock as MAME's screen does.
    3-D Bowling's sound CPU ROMs are not dumped (no sound, as MAME); Inferno has no sound emulated (as MAME).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/s2650/s2650.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define SND_RATE 48000
#define AUD_CLOCK 625000            // 5 MHz / 8
#define AUD_INT_CYCLES 16384        // the sound CPU's sense toggle: 5 MHz / 131072 at 625 kHz
#define FRAC_BITS 24

enum { M_MEADOWS, M_BOWL3D, M_MINFERNO };

typedef struct {
	uint32_t pos, frac, step;
	float vol;
} snd_chan;

static struct {
	uint8_t ram[0x100];         // 0x0e00 (main)
	uint8_t aram[0x100];        // 0x0e00 (sound)
	uint8_t vram[0x400];
	uint8_t spr[0x10];
	uint8_t r0c00, r0c01, r0c02, r0c03, l0c01, l0c02, l0c03;
	uint8_t main_sense, audio_sense, dac, dac_on;   // (dac_on: the DAC's output gain, 1 until 0c03 bit 2 changes)
	uint8_t pad[1];
	uint32_t freq[2];
	snd_chan ch[2];
	int64_t frames;             // vblanks since reset
	int64_t main_base, aud_base;   // the CPUs' clocks at reset
	int64_t aud_int;            // the sound CPU clock of the next sense toggle
	uint64_t snd_pos;           // samples put since reset
	int drawn;                  // the next screen line to draw (partial updates)
} S;

static s2650_t s_main, s_aud;
static int s_m, s_has_audio;
static uint32_t s_clock;        // the main CPU clock (MAME keeps it a whole number of Hz)
static int s_lines, s_vis_top, s_vis_bot, s_vbstart;
static uint8_t s_rom[0x1c00], s_arom[0x0c00];
static uint8_t s_chr[128 * 64];       // 8x8 characters, one byte a pixel
static uint8_t s_sprg[4][32 * 256];   // the four sprite PROMs, 16x16
static uint8_t *s_fb;                 // 256 x 256 pens
static int s_p_in0, s_p_in1, s_p_in2, s_p_dsw, s_p_dsw2, s_p_fake;
static const int16_t s_wave[2] = { -120 * 256, 120 * 256 };

// ---- beam position (screen_device::vpos / hpos from the executing CPU's local time) ----
static void beam(int *vpos, int *hpos)
{
	// the time since the last vblank start, in attoseconds: (main clock - the frame's start) / clock
	const double frame_as = 1e18 / 60.0;
	const double rel = ((double)(s_main.cycles - S.main_base) * 60.0 - (double)S.frames * s_clock) / 60.0
	                   * (double)(int64_t)(1e18 / s_clock);
	const double scantime = (double)(int64_t)(frame_as / s_lines), pixeltime = (double)(int64_t)(frame_as / (s_lines * 256));
	double delta = rel + pixeltime / 2;
	if (delta < 0)
		delta = 0;
	int v = (int)(delta / scantime);
	int h = (int)((delta - v * scantime) / pixeltime);
	if (h > 255)
		h = 255;
	*vpos = (s_vbstart + v) % s_lines;
	*hpos = h;
}

// ---- video ----
static void draw_lines(int y0, int y1)   // lines y0..y1 inclusive, clipped to the visible area
{
	if (y0 < s_vis_top)
		y0 = s_vis_top;
	if (y1 > s_vis_bot)
		y1 = s_vis_bot;
	for (int y = y0; y <= y1; y++) {
		uint8_t *d = s_fb + y * 256;
		const int row = y >> 3, cy = y & 7;
		for (int col = 0; col < 32; col++) {
			const int t = row * 32 + col;
			const uint8_t code = (uint8_t)((t < (int)sizeof(S.vram) ? S.vram[t] : 0) & 0x7f);
			memcpy(d + col * 8, s_chr + code * 64 + cy * 8, 8);
		}
		if (s_m == M_MINFERNO)
			continue;
		for (int i = 0; i < 4; i++) {
			const int x = S.spr[i] - 18, sy = S.spr[i + 4] - 14;
			const int code = S.spr[i + 8] & 0x0f, flip = S.spr[i + 8] >> 5;   // (MAME: bit 5 up flips x)
			if (y < sy || y >= sy + 16)
				continue;
			const uint8_t *g = s_sprg[i] + code * 256 + (y - sy) * 16;
			for (int px = 0; px < 16; px++) {
				const int dx = x + px;
				if (dx < 0 || dx > 255)
					continue;
				if (g[flip ? 15 - px : px])
					d[dx] = 1;
			}
		}
	}
	if (y1 + 1 > S.drawn)
		S.drawn = y1 + 1;
}

static void partial_update(void)
{
	int v, h;
	beam(&v, &h);
	if (v >= S.drawn) {
		draw_lines(S.drawn, v);
		S.drawn = v + 1;
	}
}

static void frame_out(void)
{
	draw_lines(S.drawn, s_vis_bot);
	S.drawn = 0;
	rbx_video_wait_idle();
	uint16_t *bm = rbx_video.bitmap;
	for (int y = s_vis_top; y <= s_vis_bot; y++) {
		uint16_t *d = bm + (y - s_vis_top) * rbx_video.pitch;
		const uint8_t *s = s_fb + y * 256;
		for (int x = 0; x < 256; x++)
			d[x] = s[x];
	}
	rbx_video.palette[0] = 0;
	rbx_video.palette[1] = 0xffffff;
	rbx_video_frame_done();
}

// ---- sound ----
static void snd_to(int64_t acycles)   // the sound up to the sound CPU's clock
{
	const uint64_t target = (uint64_t)(acycles - S.aud_base) * SND_RATE / AUD_CLOCK;
	const float dac = S.dac_on ? (S.dac * (2.0f / 255.0f) - 1.0f) * 0.5f : 0.0f;   // (MAME's multi-bit DACs: -1 .. 1)
	while (S.snd_pos < target) {
		float v = dac;
		for (int c = 0; c < 2; c++) {   // samples_device: linear interpolation over the 2-sample loop
			snd_chan *ch = &S.ch[c];
			const float s1 = s_wave[ch->pos], s2 = s_wave[(ch->pos + 1) & 1];
			const float fm = ch->frac * (1.0f / (1 << FRAC_BITS));
			v += (s1 + (s2 - s1) * fm) * (1.0f / 32768.0f) * ch->vol;
			ch->frac += ch->step;
			ch->pos += ch->frac >> FRAC_BITS;
			ch->frac &= (1u << FRAC_BITS) - 1;
			ch->pos &= 1;
		}
		int o = (int)(v * 32767.0f);
		rbx_audio_put(o);
		S.snd_pos++;
	}
}

static void set_freq(int c, uint32_t f) { S.ch[c].step = (uint32_t)(((uint64_t)f << FRAC_BITS) / SND_RATE); }

static void sh_init(void)
{
	for (int i = 0; i < 2; i++) {
		S.freq[i] = SND_RATE;
		S.ch[i].vol = 0;
		S.ch[i].pos = S.ch[i].frac = 0;
		set_freq(i, SND_RATE);
	}
}

static void sh_update(void)
{
	if (S.l0c01 != S.r0c01 || S.l0c03 != S.r0c03) {
		// amplitude: the upper 4 bits of 0c01 and bit 4 from the (main) S2650's flag output
		int amp = (S.r0c03 & 0x08) == 0 ? 0 : (S.r0c01 & 0xf0) >> 1;
		if (s2650_get_flag(&s_main))
			amp += 0x80;
		const int preset = (S.r0c01 & 15) ^ 15;
		if (preset)
			S.freq[0] = (5000000 / 256) / (preset + 1);
		else
			amp = 0;
		set_freq(0, S.freq[0] * 2);
		S.ch[0].vol = amp / 255.0f;
	}
	if (S.l0c02 != S.r0c02 || S.l0c03 != S.r0c03) {
		int amp = (S.r0c03 & 0x02) ? 0xa0 : 0;
		const int preset = S.r0c02 ^ 0xff;
		if (preset) {
			S.freq[1] = (5000000 / 32) / (preset + 1) / 2;
			if ((S.r0c03 & 0x01) == 0)
				S.freq[1] >>= 1;
		} else
			amp = 0;
		set_freq(1, S.freq[1] * 4);
		S.ch[1].vol = amp / 255.0f;
	}
	if ((S.l0c03 ^ S.r0c03) & 0x04)
		S.dac_on = (S.r0c03 & 0x04) != 0;
	S.l0c01 = S.r0c01;
	S.l0c02 = S.r0c02;
	S.l0c03 = S.r0c03;
}

// ---- main CPU ----
static uint8_t port8(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }

static uint8_t main_r(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (s_m == M_MINFERNO) {
		if (a < 0x0c00)
			return s_rom[a];
		if (a >= 0x1c00 && a < 0x1f00)
			return S.vram[a - 0x1c00];
		switch (a) {
		case 0x1f00: return port8(s_p_in0);
		case 0x1f01: return port8(s_p_in1);
		case 0x1f02: return port8(s_p_in2);
		case 0x1f03: return port8(s_p_dsw);
		case 0x1f04: case 0x1f05: {
			int v, h;
			beam(&v, &h);
			return a == 0x1f04 ? (uint8_t)(((v >> 1) & 0x08) | ((v >> 3) & 0x04) | ((v >> 5) & 0x02) | (v >> 7))
			                   : (uint8_t)(v & 0x0f);
		}
		}
		return 0;
	}
	if (a < 0x0c00 || (a >= 0x1000 && a < 0x1c00))
		return s_rom[a];
	if (a >= 0x1c00 && a < 0x2000)
		return S.vram[a - 0x1c00];
	if (a >= 0x0e00 && a < 0x0f00)
		return S.ram[a - 0x0e00];
	switch (a) {
	case 0x0c00: return port8(s_p_in0);
	case 0x0c01: return port8(s_p_in1);
	case 0x0c02: {   // the hsync chain: hpos bit-reversed
		int v, h;
		beam(&v, &h);
		uint8_t r = 0;
		for (int b = 0; b < 8; b++)
			r |= (uint8_t)(((h >> b) & 1) << (7 - b));
		return r;
	}
	case 0x0c03: return port8(s_p_dsw);
	}
	return 0;
}

static void main_w(void *ctx, uint16_t a, uint8_t d)
{
	(void)ctx;
	a &= 0x7fff;
	if (s_m == M_MINFERNO) {
		if (a >= 0x1c00 && a < 0x1f00)
			S.vram[a - 0x1c00] = d;
		else if (a == 0x1f00)
			S.r0c00 = d;
		return;
	}
	if (a >= 0x1c00 && a < 0x2000)
		S.vram[a - 0x1c00] = d;
	else if (a >= 0x0e00 && a < 0x0f00)
		S.ram[a - 0x0e00] = d;
	else if (a >= 0x0d00 && a < 0x0d10) {
		partial_update();
		S.spr[a - 0x0d00] = d;
	} else if (a == 0x0c00)
		S.r0c00 = d;
}

static uint8_t main_data_r(void *ctx, int port)
{
	(void)ctx;
	return (s_m == M_MINFERNO && port == 1) ? port8(s_p_dsw2) : 0;
}
static void main_data_w(void *ctx, int port, uint8_t v) { (void)ctx; (void)port; (void)v; }
static int main_sense(void *ctx) { (void)ctx; return s_m == M_MINFERNO ? (S.main_sense & 0x40) != 0 : S.main_sense & 1; }
static uint8_t main_intack(void *ctx) { (void)ctx; return 0x82; }

// ---- sound CPU ----
static uint8_t aud_r(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (a < 0x0c00)
		return s_arom[a];
	if (a >= 0x0e00 && a < 0x0f00)
		return S.aram[a - 0x0e00];
	if (a == 0x0c00)
		return S.r0c00;
	return 0;
}

static void aud_w(void *ctx, uint16_t a, uint8_t d)
{
	(void)ctx;
	a &= 0x7fff;
	if (a >= 0x0e00 && a < 0x0f00) {
		S.aram[a - 0x0e00] = d;
		return;
	}
	if (a < 0x0c00 || a >= 0x0c04)
		return;
	switch (a & 3) {
	case 0:   // the DAC
		snd_to(s_aud.cycles);
		S.dac = (uint8_t)(d ^ 0xff);
		break;
	case 1:
		if (d != S.r0c01) { snd_to(s_aud.cycles); S.r0c01 = d; sh_update(); }
		break;
	case 2:
		if (d != S.r0c02) { snd_to(s_aud.cycles); S.r0c02 = d; sh_update(); }
		break;
	case 3:
		if (d != S.r0c03) { snd_to(s_aud.cycles); S.r0c03 = d; sh_update(); }
		break;
	}
}

static uint8_t aud_data_r(void *ctx, int port) { (void)ctx; (void)port; return 0; }
static void aud_data_w(void *ctx, int port, uint8_t v) { (void)ctx; (void)port; (void)v; }
static int aud_sense(void *ctx) { (void)ctx; return S.audio_sense & 1; }

static void aud_run(int64_t target)
{
	while (S.aud_int <= target) {   // the periodic interrupt: the sense line toggled
		s2650_run(&s_aud, S.aud_int);
		S.audio_sense ^= 1;
		S.aud_int += AUD_INT_CYCLES;
	}
	s2650_run(&s_aud, target);
}

// ---- machine ----
static void cpu_setup(void)
{
	s2650_init(&s_main);
	for (int p = 0; p < 128; p++)
		s_main.rpage[p] = (p < 0x0c || (s_m != M_MINFERNO && p >= 0x10 && p < 0x1c)) ? s_rom + p * 0x100 : NULL;
	s_main.read = main_r;
	s_main.write = main_w;
	s_main.data_r = main_data_r;
	s_main.data_w = main_data_w;
	s_main.sense = main_sense;
	s_main.intack = main_intack;
	s2650_init(&s_aud);
	for (int p = 0; p < 128; p++)
		s_aud.rpage[p] = p < 0x0c ? s_arom + p * 0x100 : NULL;
	s_aud.read = aud_r;
	s_aud.write = aud_w;
	s_aud.data_r = aud_data_r;
	s_aud.data_w = aud_data_w;
	s_aud.sense = aud_sense;
}

static void md_reset(void)
{
	memset(&S, 0, sizeof(S));
	s2650_reset(&s_main);
	s2650_reset(&s_aud);
	S.main_base = s_main.cycles;
	S.aud_base = s_aud.cycles;
	S.aud_int = S.aud_base + AUD_INT_CYCLES;
	S.dac_on = 1;
	sh_init();
	memset(s_fb, 0, 256 * 256);
}

static void decode_sprites(int i, const uint8_t *src)   // spritelayout: 16x16 1bpp, 2 bytes a row, MSB first
{
	for (int c = 0; c < 32; c++)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++)
				s_sprg[i][c * 256 + y * 16 + x] = (uint8_t)((src[c * 32 + y * 2 + (x >> 3)] >> (7 - (x & 7))) & 1);
}

static int md_init(const rbx_game *g)
{
	s_m = !strncmp(g->machine, "minferno", 8) ? M_MINFERNO : !strncmp(g->machine, "bowl3d", 6) ? M_BOWL3D : M_MEADOWS;
	const int gypsyjug = strstr(g->machine, ":gypsyjug") != NULL;
	uint32_t cs = 0;
	const uint8_t *chars = rbx_region("chars", &cs);
	if (!chars || cs < 0x400) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	memset(s_rom, 0, sizeof(s_rom));
	memset(s_arom, 0, sizeof(s_arom));
	uint8_t chr[0x400];
	memcpy(chr, chars, sizeof(chr));
	if (s_m == M_MINFERNO) {
		uint32_t ls = 0, hs = 0;
		const uint8_t *lo = rbx_region("maincpu:nib_low", &ls), *hi = rbx_region("maincpu:nib_high", &hs);
		if (!lo || !hi) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		for (uint32_t i = 0; i < 0x0c00 && i < ls && i < hs; i++)   // ROM_LOAD_NIB_LOW / HIGH, ROMREGION_INVERT
			s_rom[i] = (uint8_t)~((hi[i] & 0x0f) << 4 | (lo[i] & 0x0f));
		for (int i = 0; i < 0x200; i++)   // init_minferno: an inverted copy of the characters
			chr[i] = (uint8_t)~chr[i + 0x200];
		s_has_audio = 0;
		s_clock = 208333;   // 5 MHz / 24
		s_lines = 256, s_vis_top = 8, s_vis_bot = 191;
	} else {
		uint32_t ms = 0, as = 0;
		const uint8_t *m = rbx_region("maincpu", &ms), *au = rbx_region_opt("audiocpu", &as);
		if (!m || ms < 0x1c00) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		memcpy(s_rom, m, 0x1c00);
		if (au && as >= 0x0c00)
			memcpy(s_arom, au, 0x0c00);
		s_has_audio = s_m != M_BOWL3D;   // (3-D Bowling's sound ROMs are not dumped)
		s_clock = 625000;
		s_lines = 240, s_vis_top = 16, s_vis_bot = 239;
		static const char *const names[4] = { "sprites1", "sprites2", "sprites3", "sprites4" };
		uint8_t spr[4][0x400];
		for (int i = 0; i < 4; i++) {
			uint32_t n = 0;
			const uint8_t *r = rbx_region_opt(names[i], &n);
			memset(spr[i], 0xff, 0x400);
			if (r)
				memcpy(spr[i], r, n < 0x400 ? n : 0x400);
		}
		if (gypsyjug) {   // init_gypsyjug: sprites 2 a copy of 1, the missing 3 and 4 a ball
			static const uint8_t ball[32] = {
				0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
				0, 0, 0, 0, 0, 0, 0, 0, 0x01, 0x80, 0x03, 0xc0, 0x03, 0xc0, 0x01, 0x80 };
			memcpy(spr[1], spr[0], 0x400);
			for (int i = 0; i < 0x400; i += 32) {
				memcpy(spr[2] + i, ball, 32);
				memcpy(spr[3] + i, ball, 32);
			}
		}
		for (int i = 0; i < 4; i++)
			decode_sprites(i, spr[i]);
	}
	s_vbstart = (s_vis_bot + 1) % s_lines;
	for (int c = 0; c < 128; c++)   // charlayout: 8x8 1bpp, MSB first
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++)
				s_chr[c * 64 + y * 8 + x] = (uint8_t)((chr[c * 8 + y] >> (7 - x)) & 1);
	if (s_m == M_MINFERNO) {
		s_p_in0 = rbx_port_find("JOY1");
		s_p_in1 = rbx_port_find("JOY2");
		s_p_in2 = rbx_port_find("BUTTONS");
		s_p_dsw = rbx_port_find("DSW1");
		s_p_dsw2 = rbx_port_find("DSW2");
	} else {
		s_p_in0 = rbx_port_find(s_m == M_BOWL3D ? "INPUTS1" : "INPUTS");
		s_p_in1 = rbx_port_find(s_m == M_BOWL3D ? "INPUTS2" : "STICK");
		s_p_in2 = -1;
		s_p_dsw = rbx_port_find("DSW");
		s_p_dsw2 = -1;
	}
	s_p_fake = rbx_port_find("FAKE");
	s_fb = (uint8_t *)calloc(256 * 256, 1);
	if (!s_fb)
		return -1;
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(256, s_vis_bot - s_vis_top + 1, 2))
		return -1;
	cpu_setup();
	md_reset();
	return 0;
}

static void md_exit(void)
{
	free(s_fb);
	s_fb = NULL;
}

static void md_frame(void)
{
	if (s_p_fake >= 0)   // the coin: the main CPU's IRQ line while held
		s2650_set_irq(&s_main, (rbx_port_read(s_p_fake) & 1) ? 1 : 0);
	// the frame from one vblank start to the next (MAME's screen starts at the vblank), line by line
	const int64_t n = S.frames;
	for (int k = 0; k < s_lines; k++) {
		const int64_t L = n * s_lines + k + 1;
		s2650_run(&s_main, S.main_base + (int64_t)((uint64_t)L * s_clock / (60 * (uint64_t)s_lines)));
		if (s_has_audio)
			aud_run(S.aud_base + (int64_t)((uint64_t)L * AUD_CLOCK / (60 * (uint64_t)s_lines)));
	}
	// the vblank: the screen out, the sense line toggled
	frame_out();
	S.frames++;
	S.main_sense++;
	if (s_has_audio)
		snd_to(s_aud.cycles);
	else {   // (silent: the samples still put out)
		const uint64_t target = (uint64_t)S.frames * SND_RATE / 60;
		while (S.snd_pos < target) {
			rbx_audio_put(0);
			S.snd_pos++;
		}
	}
}

static int md_state(void *ctx)
{
	if (rbx_state_io(ctx, "mdS", &S, sizeof(S)) || rbx_state_io(ctx, "mdcpu", &s_main, S2650_STATE_SIZE) ||
	    rbx_state_io(ctx, "mdaud", &s_aud, S2650_STATE_SIZE))
		return -1;
	return 0;
}
static int md_save(void *ctx) { return md_state(ctx); }
static int md_load(void *ctx) { return md_state(ctx); }
static int md_supported(const char *machine)
{
	return !strncmp(machine, "meadows", 7) || !strncmp(machine, "bowl3d", 6) || !strncmp(machine, "minferno", 8);
}

const rbx_driver rbx_drv_meadows = { "Meadows S2650", md_init, md_exit, md_reset, md_frame, md_save, md_load,
                                     md_supported, NULL, NULL };
