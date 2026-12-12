/*  Atari Avalanche / Cascade / Catch. Ported from MAME 0.289 src/mame/atari/avalnche.cpp, avalnche_a.cpp
    (BSD-3-Clause, copyright-holders: Mike Balfour).
    A 6502 at 756 kHz, 8 KB of RAM that is the 1 bpp bitmap (256 x 240 shown), NMI every 32 lines (16V), an F9334
    output latch (video invert, lamps, the sound enables), a paddle. Sound: MAME's discrete network (avalnche_a.cpp):
    three fixed square waves and a 16-bit LFSR noise whose level the CPU writes, through an RC filter.
    Catch has no sound in MAME either.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../machine/atdisc.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_Y0 16
#define VIS_H 240
#define LINES 262
#define CLK_LINE 48                // 12.096 MHz / 16 per 384-pixel line
#define FRAME_MHZ 60115            // 6.048 MHz / (384 x 262)
#define SND_RATE 48000

static uint8_t *s_rom;
static uint32_t s_rom_size;
static int s_catch;
static int s_port_in0, s_port_in1, s_port_pad;

static struct av_state {
	uint8_t ram[0x2000];
	uint8_t latch;          // the F9334's outputs
	uint8_t snd_lvl;        // the noise level data
	uint8_t vblank;
	double snd_frac;
	atd_sqfix sq0, sq1, sq2;
	atd_lfsr lfsr;
	atd_rcf rcf;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static m6502_t s_cpu;
static struct {
	uint8_t ram[0x2000];
	uint8_t invert;
} *s_snap;

static const atd_lfsr_desc s_lfsr_desc = { 16, 0, 0, 14, ATD_XNOR, ATD_OR, ATD_REPLACE, 1, 0, 15 };

// ---- the discrete sound (avalnche_discrete) ----
static void snd_reset(void)
{
	const double dt = 1.0 / SND_RATE;
	atd_sqfix_reset(&b.sq0, 15750.0 / 4, 50.0, 0);
	atd_sqfix_reset(&b.sq1, 15750.0 / 64, 50.0, 0);
	atd_sqfix_reset(&b.sq2, 15750.0 / 16, 50.0, 0);
	b.lfsr.d = &s_lfsr_desc;
	atd_lfsr_reset(&b.lfsr, 15750.0, 0, 0);
	atd_rcf_reset(&b.rcf, 556.7, 1e-7, dt);
}
static int16_t snd_sample(void)
{
	const double dt = 1.0 / SND_RATE;
	const int attract_en = !((b.latch >> 1) & 1);   // (DISCRETE_INPUT_NOT of Q1)
	const double lvl = b.snd_lvl * (500.0 / 63);
	const double aud0 = atd_sqfix_step(&b.sq0, dt, (b.latch >> 4) & 1, 15750.0 / 4, 725.6, 50.0, 0);
	const double aud1 = atd_sqfix_step(&b.sq1, dt, (b.latch >> 5) & 1, 15750.0 / 64, 750.2, 50.0, 0);
	const double aud2 = atd_sqfix_step(&b.sq2, dt, (b.latch >> 6) & 1, 15750.0 / 16, 750.2, 50.0, 0);
	const double noise = atd_lfsr_step(&b.lfsr, dt, attract_en, lvl, 0, 0, 15750.0);
	const double f = atd_rcf_step(&b.rcf, aud0 + noise);
	double v = attract_en ? aud1 + aud2 + f : 0;
	v *= 65534.0 / (725.6 + 750.2 + 750.2 + 1000.0);
	if (v > 32767) v = 32767;
	if (v < -32768) v = -32768;
	return (int16_t)v;
}

// ---- the 6502 ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (a < 0x2000)
		return b.ram[a];
	if (a < 0x3000) {
		switch (a & 3) {
		case 0: return portv(s_port_in0);
		case 1:
			if (s_port_in1 >= 0)
				rbx_port_custom(s_port_in1, 0x80, b.vblank ? 0x80 : 0);
			return portv(s_port_in1);
		case 2: return portv(s_port_pad);
		}
		return 0xff;
	}
	if (a >= (s_catch ? 0x7000 : 0x6000))
		return s_rom[a];
	return 0xff;
}
static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	a &= 0x7fff;
	if (a < 0x2000) {
		b.ram[a] = v;
		return;
	}
	if ((a & 0xf000) == 0x4000) {   // the F9334: bit (a & 7) = d0
		const int bit = a & 7;
		b.latch = (uint8_t)((b.latch & ~(1 << bit)) | ((v & 1) << bit));
		return;
	}
	if ((a & 0xf000) == 0x5000 && !s_catch)
		b.snd_lvl = v & 0x3f;
}

// ---- the screen ----
static void av_render(void)
{
	rbx_video.palette[0] = 0x000000;
	rbx_video.palette[1] = 0xffffff;
	const int inv = s_snap->invert;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *s = s_snap->ram + (y + VIS_Y0) * 32;
		for (int bx = 0; bx < 32; bx++) {
			uint8_t data = s[bx];
			for (int i = 0; i < 8; i++, data <<= 1)
				*d++ = (uint16_t)((((data >> 7) & 1) ^ inv) ? 0 : 1);
		}
	}
}

// ---- the frame ----
static void av_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int64_t target = s_cpu.cycles;
	const double spl = (double)SND_RATE * 384 / 6048000.0;
	for (int line = 0; line < LINES; line++) {
		b.vblank = (uint8_t)(line < VIS_Y0 || line >= 256);
		if (line && (line & 31) == 0) {   // the 16V NMI (lines 32 .. 256)
			m6502_set_nmi(&s_cpu, 1);
			m6502_set_nmi(&s_cpu, 0);
		}
		if (line == 256) {
			rbx_video_wait_idle();
			memcpy(s_snap->ram, b.ram, sizeof(s_snap->ram));
			s_snap->invert = (b.latch >> 2) & 1;
			rbx_video_frame_done();
		}
		target += CLK_LINE;
		m6502_run_until(&s_cpu, target);
		b.snd_frac += spl;
		while (b.snd_frac >= 1.0) {
			b.snd_frac -= 1.0;
			rbx_audio_put(s_catch ? 0 : snd_sample());
		}
	}
}

static void av_reset(void)
{
	memset(&b, 0, offsetof(struct av_state, state_end));
	snd_reset();
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	m6502_reset(&s_cpu);
}

static void av_exit(void)
{
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int av_init(const rbx_game *g)
{
	s_catch = !strcmp(g->machine, "acatch");
	s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom || s_rom_size < 0x8000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	uint32_t ls = 0, hs = 0;   // ROM_LOAD_NIB_HIGH / LOW: the nibbles merged
	const uint8_t *lo = rbx_region_opt("maincpu:nib_low", &ls), *hi = rbx_region_opt("maincpu:nib_high", &hs);
	if (lo && hi)
		for (uint32_t i = 0; i < s_rom_size && i < ls && i < hs; i++)
			if (lo[i] | hi[i])
				s_rom[i] = (uint8_t)((hi[i] << 4) | (lo[i] & 0x0f));
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_pad = rbx_port_find("PADDLE");
	s_bp = (struct av_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_bp || !s_snap || rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 2)) {
		rbx_fail("%s: out of memory", g->set);
		av_exit();
		return -1;
	}
	av_reset();
	return 0;
}

static int av_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "avalnche", &b, (uint32_t)offsetof(struct av_state, state_end));
	if (!rc && load) {
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
		b.lfsr.d = &s_lfsr_desc;
	}
	return rc ? -1 : 0;
}

static int av_save(void *ctx) { return av_state(ctx, 0); }
static int av_load(void *ctx) { return av_state(ctx, 1); }
static int av_supported(const char *machine) { return !strcmp(machine, "avalnche") || !strcmp(machine, "acatch"); }

const rbx_driver rbx_drv_avalnche = { "Atari Avalanche", av_init, av_exit, av_reset, av_frame, av_save, av_load,
                                      av_supported, av_render, NULL };
