/*  Meadows Lazer Command / Meadows Lanes / Bigfoot Bonkers. Ported from MAME 0.289 src/mame/meadows/lazercmd.cpp
    (GPL-2.0+, copyright-holders: Juergen Buchmueller).
    A Signetics 2650 at 8 MHz / 12, its program ROMs nibble-wide and inverted; a 32 x 23 screen of 8x10 characters
    (the 8x8 font expanded with the maze lines of video RAM bits 6 and 7, init_lazercmd), the video inversion DIP /
    attract bit, the 2x2 or 4x2 marker; the scanline timer's counter read back as the vertical scan counter and (Lazer
    Command) the sense line toggled every 64 x 128 counts; 1-bit DACs (0.99 each) for the sound.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/s2650/s2650.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 666666       // 8 MHz / 12, as MAME keeps it: a whole number of Hz
#define HORZ_RES 32
#define VERT_RES 24
#define HORZ_CHR 8
#define VERT_CHR 10
#define VERT_FNT 8
#define SND_RATE 48000

enum { M_LAZERCMD, M_MEDLANES, M_BBONK };

static struct {
	uint8_t ram[0x20];
	uint8_t vram[0x2e0];
	uint8_t marker_x, marker_y, attract, sense;
	uint8_t dac;
	uint8_t timer_on;        // (MAME's scanline timer first fires at line 0, after the vblank the machine starts in)
	uint8_t pad[2];
	int timer_count;
	int64_t frame_cycles;     // the CPU clock at reset
	uint64_t snd_pos;         // samples put since reset
	uint64_t lines;           // scanlines run since reset
} S;

static s2650_t s_cpu;
static int s_m;
static uint8_t s_rom[0x1800];
static uint8_t s_gfx[256 * VERT_CHR * 8];   // 256 chars of 8 x 10, one byte a pixel
static int s_lines, s_vis_h;
static int s_port_in[4], s_port_dsw;

// ---- sound: the 1-bit DACs, put out up to the CPU's clock ----
static void snd_to(int64_t cycles)
{
	const uint64_t target = (uint64_t)cycles * SND_RATE / CPU_CLOCK;
	int n = 0;
	for (int b = 0; b < 4; b++)
		n += (S.dac >> b) & 1;
	int32_t v = (int32_t)(n * 0.99 * 32767.0);
	while (S.snd_pos < target) {
		rbx_audio_put(v);
		S.snd_pos++;
	}
}

static void dac_w(uint8_t mask, uint8_t data)   // the bits 7-4 of the write: DACs 0-3 (as set in the mask)
{
	uint8_t d = (uint8_t)((S.dac & ~mask) | (((data >> 4) & 0x0f) & mask));
	// MAME m_dac[0] = bit 7 ... m_dac[3] = bit 4: the count of set bits is all that is heard
	if (d != S.dac) {
		snd_to(s_cpu.cycles);
		S.dac = d;
	}
}

// ---- memory ----
static uint8_t hardware_r(int offset)
{
	switch (offset) {
	case 0: return s_port_in[0] >= 0 ? (uint8_t)rbx_port_read(s_port_in[0]) : 0;   // player 1 joysticks
	case 1: return s_port_in[1] >= 0 ? (uint8_t)rbx_port_read(s_port_in[1]) : 0;   // player 2 joysticks
	case 2: return s_port_in[3] >= 0 ? (uint8_t)rbx_port_read(s_port_in[3]) : 0;   // player 1 + 2 buttons
	case 3: return s_port_in[2] >= 0 ? (uint8_t)rbx_port_read(s_port_in[2]) : 0;   // coin slot + start buttons
	case 4: {   // vertical scan counter
		const int t = S.timer_count;
		return (uint8_t)(((t & 0x10) >> 1) | ((t & 0x20) >> 3) | ((t & 0x40) >> 5) | ((t & 0x80) >> 7));
	}
	case 5: return (uint8_t)(S.timer_count & 0x0f);
	case 6: return S.marker_x;
	case 7: return S.marker_y;
	}
	return 0;
}

static uint8_t mem_r(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (a < 0x0c00 || (s_m == M_MEDLANES && a >= 0x1000 && a < 0x1800))
		return s_rom[a];
	if (a >= 0x1c00 && a < 0x1c20)
		return S.ram[a - 0x1c00];
	if (a >= 0x1c20 && a < 0x1f00)
		return S.vram[a - 0x1c20];
	if (a >= 0x1f00 && a < 0x1f08)
		return hardware_r(a - 0x1f00);
	return 0;
}

static void mem_w(void *ctx, uint16_t a, uint8_t d)
{
	(void)ctx;
	a &= 0x7fff;
	if (a >= 0x1c00 && a < 0x1c20)
		S.ram[a - 0x1c00] = d;
	else if (a >= 0x1c20 && a < 0x1f00)
		S.vram[a - 0x1c20] = d;
	else if (a >= 0x1f00 && a < 0x1f04) {
		switch (a - 0x1f00) {
		case 0:   // audio: lazercmd all four DACs, medlanes / bbonk DACs 2 and 3 (bits 5, 4)
			dac_w(s_m == M_LAZERCMD ? 0x0f : 0x03, d);
			break;
		case 1: if (s_m != M_BBONK) S.marker_y = d; break;
		case 2: if (s_m != M_BBONK) S.marker_x = d; break;
		case 3: S.attract = d; break;   // D4 clears coin detected, D0 toggles on attract mode (bbonk D5: video invert?)
		}
	}
}

static uint8_t data_r(void *ctx, int port)
{
	(void)ctx;
	if (port == 1)   // REDD: the DIP switches' low four bits
		return s_port_dsw >= 0 ? (uint8_t)(rbx_port_read(s_port_dsw) & 0x0f) : 0;
	return 0;
}
static void data_w(void *ctx, int port, uint8_t v) { (void)ctx; (void)port; (void)v; }
static int sense_r(void *ctx) { (void)ctx; return S.sense; }

// ---- video ----
static void render(void)
{
	const uint8_t dsw = s_port_dsw >= 0 ? (uint8_t)rbx_port_read(s_port_dsw) : 0;
	const int inv = ((dsw ^ S.attract) & 0x20) != 0;
	rbx_video_wait_idle();
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < s_vis_h; y++)   // (rows past the 23 character rows: MAME's bitmap there is never drawn: black)
		memset(bm + y * pitch, 0, 256 * 2);
	for (int i = 0; i < (VERT_RES - 1) * HORZ_RES; i++) {   // (the first row of characters is invisible)
		const int sx = (i % HORZ_RES) * HORZ_CHR, sy = (i / HORZ_RES) * VERT_CHR;
		const uint8_t *g = s_gfx + S.vram[i] * (VERT_CHR * 8);
		for (int y = 0; y < VERT_CHR; y++) {
			if (sy + y >= s_vis_h)
				break;
			uint16_t *d = bm + (sy + y) * pitch + sx;
			for (int x = 0; x < 8; x++)
				d[x] = (uint16_t)((inv ? 2 : 0) + g[y * 8 + x]);
		}
	}
	// the marker: normal video lags it by 1 pixel, the first line a scratch pad
	const int mx = S.marker_x - 1;
	const int my = ((S.marker_y & 0x07) << 1) + ((S.marker_y & 0xf8) >> 3) * VERT_CHR - VERT_CHR;
	const int size = (dsw & 0x40) ? 4 : 2;
	for (int yb = 0; yb < 2; yb++) {
		if (my + yb < 0 || my + yb >= VERT_RES * VERT_CHR)
			break;
		for (int xb = 0; xb < size; xb++) {
			if (mx + xb < 0 || mx + xb >= HORZ_RES * HORZ_CHR || my + yb >= s_vis_h)
				continue;
			bm[(my + yb) * pitch + mx + xb] = 4;
		}
	}
	rbx_video.palette[0] = 0xb0b0b0;   // white
	rbx_video.palette[1] = 0;          // black
	rbx_video.palette[2] = 0;          // black
	rbx_video.palette[3] = 0xb0b0b0;   // white
	rbx_video.palette[4] = 0xffffff;   // bright white
	rbx_video_frame_done();
}

// ---- machine ----
static int lc_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "medlanes") ? M_MEDLANES : !strcmp(g->machine, "bbonk") ? M_BBONK : M_LAZERCMD;
	uint32_t ls = 0, hs = 0, cs = 0;
	const uint8_t *lo = rbx_region("maincpu:nib_low", &ls), *hi = rbx_region("maincpu:nib_high", &hs);
	const uint8_t *chars = rbx_region("chars", &cs);
	if (!lo || !hi || !chars || cs < 0xc00) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	memset(s_rom, 0xff, sizeof(s_rom));
	for (uint32_t i = 0; i < ls && i < hs && i < sizeof(s_rom); i++)   // ROM_LOAD_NIB_HIGH / LOW, ROMREGION_INVERT
		s_rom[i] = (uint8_t)~((hi[i] & 0x0f) << 4 | (lo[i] & 0x0f));
	// init_lazercmd: the 8x8 font (at 4*64*10) expanded to 8x10 with the maze lines (bit 7: right, bit 6: below)
	uint8_t gfx[0xc00];
	memcpy(gfx, chars, sizeof(gfx));
	for (int i = 0; i < 0x40; i++) {
		uint8_t *d = &gfx[i * VERT_CHR];
		const uint8_t *s = &gfx[4 * 64 * 10 + i * VERT_FNT];
		for (int y = 0; y < VERT_CHR; y++) {
			d[0] = y < VERT_FNT ? *s++ : 0xff;
			d[1 * 64 * 10] = y == VERT_CHR - 1 ? 0 : d[0];
			d[2 * 64 * 10] = d[0] & 0xfe;
			d[3 * 64 * 10] = y == VERT_CHR - 1 ? 0 : d[0] & 0xfe;
			d++;
		}
	}
	for (int c = 0; c < 256; c++)   // charlayout: 1bpp, x offsets 0-7 (MSB first), 10 bytes a char
		for (int y = 0; y < VERT_CHR; y++)
			for (int x = 0; x < 8; x++)
				s_gfx[c * VERT_CHR * 8 + y * 8 + x] = (uint8_t)((gfx[c * VERT_CHR + y] >> (7 - x)) & 1);
	s_lines = s_m == M_LAZERCMD ? VERT_RES * VERT_CHR + 16 : VERT_RES * VERT_CHR;
	s_vis_h = s_m == M_MEDLANES ? VERT_RES * VERT_CHR : (VERT_RES - 1) * VERT_CHR;
	static const char *const in[4] = { "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 4; i++)
		s_port_in[i] = rbx_port_find(in[i]);
	s_port_dsw = rbx_port_find("DSW");
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(256, s_vis_h, 5))
		return -1;
	s2650_init(&s_cpu);
	for (int p = 0; p < 128; p++)
		s_cpu.rpage[p] = (p < 0x0c || (s_m == M_MEDLANES && p >= 0x10 && p < 0x18)) ? s_rom + p * 0x100 : NULL;
	s_cpu.read = mem_r;
	s_cpu.write = mem_w;
	s_cpu.data_r = data_r;
	s_cpu.data_w = data_w;
	s_cpu.sense = sense_r;
	memset(&S, 0, sizeof(S));
	s2650_reset(&s_cpu);
	S.frame_cycles = s_cpu.cycles;
	return 0;
}

static void lc_exit(void) {}

static void lc_reset(void)
{
	memset(&S, 0, sizeof(S));
	s2650_reset(&s_cpu);
	S.frame_cycles = s_cpu.cycles;
	S.snd_pos = (uint64_t)s_cpu.cycles * SND_RATE / CPU_CLOCK;
}

static void lc_frame(void)
{
	// 60 Hz: 666666 / 60 = 11111.1 clocks a frame, the scanline timer at each of the screen's lines. MAME's screen
	// (set_refresh_hz, not raw) starts at the vblank: the frame runs from the line after the visible area round to it
	// (each line's end at the clock MAME's scheduler stops at: the whole clocks up to it counted from reset)
	for (int k = 0; k < s_lines; k++) {
		const int line = (s_vis_h + k) % s_lines;
		if (line == 0)
			S.timer_on = 1;
		if (S.timer_on && !(line & 1)) {   // lazercmd_timer / bbonk_timer: even lines
			if (++S.timer_count >= 64 * 128) {
				S.timer_count = 0;
				if (s_m != M_BBONK) {
					S.sense ^= 1;
				}
			}
		}
		S.lines++;
		s2650_run(&s_cpu, S.frame_cycles + (int64_t)(S.lines * CPU_CLOCK / (60 * (uint64_t)s_lines)));
	}
	render();
	snd_to(s_cpu.cycles);
}

static int lc_state(void *ctx, int load)
{
	(void)load;
	if (rbx_state_io(ctx, "lcS", &S, sizeof(S)) || rbx_state_io(ctx, "lccpu", &s_cpu, S2650_STATE_SIZE))
		return -1;
	return 0;
}
static int lc_save(void *ctx) { return lc_state(ctx, 0); }
static int lc_load(void *ctx) { return lc_state(ctx, 1); }
static int lc_supported(const char *machine)
{
	return !strcmp(machine, "lazercmd") || !strcmp(machine, "medlanes") || !strcmp(machine, "bbonk");
}

const rbx_driver rbx_drv_lazercmd = { "Meadows Lazer Command", lc_init, lc_exit, lc_reset, lc_frame, lc_save, lc_load,
                                      lc_supported, NULL, NULL };
