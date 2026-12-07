/*  Atari Asteroids, Asteroids Deluxe, Lunar Lander and the Asteroids bootlegs. Ported from MAME 0.289
    src/mame/atari/asteroid.cpp, asteroid_m.cpp (BSD-3-Clause, copyright-holders: Brad Oliver, Bernd Wiebelt, Allard
    van der Bas), asteroid_a.cpp and the Lunar Lander discrete sound in asteroid.cpp (BSD-3-Clause, copyright-holders:
    K.Wilkins); the ER2055 EAROM after src/devices/machine/er2055.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    A 6502 at 1.512 MHz, an NMI at 246 Hz (none while the self-test switch is on), the DVG (atari/video/avgdvg) drawing
    from the vector RAM / ROM at 0x4000; the screen refreshes at 61.5 Hz (Lunar Lander 41 Hz). The inputs are read a
    bit at a time (bit 7 of 0x2000-0x2007 / 0x2400-0x2407), the DIP switches two at a time through a 74LS153.
    Asteroids Deluxe adds a POKEY (the sounds but thrust and explosions) and the EAROM; the RAM pages 2 and 3 swap
    for the second player (RAMSEL).
    Sound: the discrete circuits (asteroid_a.cpp's nodes: thump 555 VCO, saucer, fire sweeps, thrust and explosion
    noise, life tone; Lunar Lander's tones and thrust noise) at 48 kHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../machine/pokeyq.h"
#include "../machine/er2055.h"
#include "../video/avgdvg.h"
#include "asteroid_snd.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MASTER_CLOCK 12096000
#define NMI_CYCLES 6144             // (CLOCK_3KHZ / 12 at MASTER_CLOCK / 8)
#define OUT_RATE 48000

enum { M_ASTEROID, M_ASTEROIDB, M_ASTEROCK, M_ASTDELUX, M_LLANDER, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "asteroid", "asteroid:asteroidb", "asterock:asterock", "astdelux",
	"llander" };

static int s_m;
static const uint8_t *s_rom;          // maincpu (0x8000)
static int s_frame_cycles;            // CPU cycles a frame
static int s_port_in0, s_port_in1, s_port_dsw1, s_port_dsw2, s_port_hs, s_port_thrust;
static m6502_t s_cpu;
static avgdvg_t s_vg;
static rbx_vpoint *s_vsnap;
static int s_vsnap_n;
static rbx_vector_frame s_vframe;
static pokeyq_t s_pk;
static int16_t *s_pmix;
static int s_pmix_cap;
static int16_t *s_dmix;
static char s_nv_path[512];
static FILE *s_ramlog;             // (RBX_VEC_RAMLOG=file: each frame's RAM hash, for MAME comparisons)

static struct ast_state {
	uint8_t ram[0x400];
	uint8_t vram[0x800];
	er2055_t er;
	int64_t next_nmi;                 // CPU cycles
	int64_t dsnd_done;                // (discrete: CPU cycles done)
	uint8_t ramsel;
	uint32_t frame;
	ast_snd_t snd;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static inline int64_t now_cyc(void) { return s_cpu.cycles - 1; }   // (MAME's time of the access in progress)
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }
// MAME pokey read ALLPOT: with SKCTL in reset the latched value, else the callback's (latched)
static uint8_t dsw2_allpot(void *ctx)
{
	pokey_t *p = ctx;
	if ((p->SKCTL & 3) == 0)
		return p->ALLPOT;
	return p->ALLPOT = portv(s_port_dsw2);
}

// ---- sound ----
static void dsnd_sync(void)
{
	const int64_t now = s_cpu.cycles;
	if (now > b.dsnd_done) {
		ast_snd_run(&b.snd, (uint32_t)(now - b.dsnd_done));
		b.dsnd_done = now;
	}
}

// ---- memory ----
static uint8_t *ram_ptr(uint16_t a)   // (0x0000-0x03ff with RAMSEL swapping pages 2 and 3)
{
	if (b.ramsel && a >= 0x200)
		a ^= 0x100;
	return &b.ram[a];
}
static uint8_t vg_read(void *ctx, uint32_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (a >= 0x4000 && a < 0x4800)
		return b.vram[a - 0x4000];
	return s_rom[a];
}
static uint8_t in0_bits_at(int64_t t)
{
	const int done = avgdvg_done(&s_vg, t * 8);
	const int clk = (t & 0x100) ? 1 : 0;
	if (s_m == M_LLANDER) {
		rbx_port_custom(s_port_in0, 0x01, done ? 0x01 : 0);
		rbx_port_custom(s_port_in0, 0x40, clk ? 0x40 : 0);
	} else if (s_m == M_ASTEROIDB) {
		rbx_port_custom(s_port_in0, 0x80, done ? 0x80 : 0);
	} else if (s_m == M_ASTEROCK) {   // (done active low at bit 0, the clock at bit 2)
		rbx_port_custom(s_port_in0, 0x01, done ? 0x01 : 0);
		rbx_port_custom(s_port_in0, 0x04, clk ? 0x04 : 0);
	} else {
		rbx_port_custom(s_port_in0, 0x02, clk ? 0x02 : 0);
		rbx_port_custom(s_port_in0, 0x04, done ? 0x04 : 0);
	}
	return portv(s_port_in0);
}
static uint8_t in0_bits(void) { return in0_bits_at(now_cyc()); }
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (s_m == M_LLANDER) {
		if (a < 0x2000)
			return b.ram[a & 0xff];
	} else if (a < 0x400)
		return *ram_ptr(a);
	if (a >= 0x4000 && a < 0x4800)
		return b.vram[a - 0x4000];
	if (a >= 0x4800)
		return s_rom[a];
	switch (a & 0xfc00) {
	case 0x2000: {
		if (s_m == M_LLANDER)
			return a == 0x2000 ? in0_bits() : 0;
		if (a >= 0x2008)
			return 0;
		if (s_m == M_ASTEROIDB) {
			if (a == 0x2000)
				return in0_bits();
			if (a == 0x2003)
				return portv(s_port_hs);
		}
		const int set = (in0_bits() >> (a & 7)) & 1;
		if (s_m == M_ASTEROCK)
			return set ? 0x7f : 0x80;
		return set ? 0x80 : 0x7f;
	}
	case 0x2400:
		if (a >= 0x2408)
			return 0;
		return ((portv(s_port_in1) >> (a & 7)) & 1) ? 0x80 : 0x7f;
	case 0x2800: {
		if (a >= 0x2804)
			return 0;
		const uint8_t v = portv(s_port_dsw1);
		const int s = a & 3;
		return (uint8_t)(0xfc | (((v >> (7 - 2 * s)) & 1) << 1) | ((v >> (6 - 2 * s)) & 1));
	}
	case 0x2c00:
		if (s_m == M_LLANDER)
			return a == 0x2c00 ? portv(s_port_thrust) : 0;
		if (s_m == M_ASTDELUX) {
			if (a < 0x2c10) {
				return pokeyq_read(&s_pk, now_cyc(), a & 0x0f);
			}
			if (a >= 0x2c40 && a < 0x2c80)
				return b.er.data;
		}
		return 0;
	}
	return 0;
}
static void audiolatch_w(int bit, int v)
{
	dsnd_sync();
	if (s_m == M_ASTDELUX) {
		if (bit == 3)
			ast_snd_write(&b.snd, AST_THRUST_EN, v);
		else if (bit == 4)
			b.ramsel = (uint8_t)v;
		return;
	}
	static const int nodes[6] = { AST_SAUCER_EN, AST_SAUCER_FIRE_EN, AST_SAUCER_SEL, AST_THRUST_EN, AST_SHIP_FIRE_EN,
	                              AST_LIFE_EN };
	if (bit < 6)
		ast_snd_write(&b.snd, nodes[bit], v);
}
static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	a &= 0x7fff;
	if (s_m == M_LLANDER) {
		if (a < 0x2000) {
			b.ram[a & 0xff] = v;
			return;
		}
	} else if (a < 0x400) {
		*ram_ptr(a) = v;
		return;
	}
	if (a >= 0x4000 && a < 0x4800) {
		avgdvg_run(&s_vg, now_cyc() * 8);
		b.vram[a - 0x4000] = v;
		return;
	}
	switch (a & 0xfe00) {
	case 0x2c00:
		if (s_m == M_ASTDELUX && a < 0x2c10) {
			pokeyq_write(&s_pk, now_cyc(), a & 0x0f, v);
		}
		return;
	case 0x3000:
		if (a == 0x3000)
			avgdvg_go(&s_vg, now_cyc() * 8);
		return;
	case 0x3200:
		if (s_m == M_ASTDELUX) {
			if (a < 0x3240)
				er2055_write(&b.er, a, v);
		} else if (a == 0x3200 && s_m != M_LLANDER)
			b.ramsel = (uint8_t)((v >> 2) & 1);
		return;
	case 0x3600:
		if (a == 0x3600 && s_m != M_LLANDER) {
			dsnd_sync();
			ast_snd_explode_w(&b.snd, v);
		}
		return;
	case 0x3a00:
		if (a == 0x3a00) {
			if (s_m == M_ASTDELUX)
				er2055_control_w(&b.er, v);
			else if (s_m != M_LLANDER) {
				dsnd_sync();
				ast_snd_write(&b.snd, AST_THUMP_EN, (v >> 4) & 1);
				ast_snd_write(&b.snd, AST_THUMP_DATA, v & 0x0f);
			}
		}
		return;
	case 0x3c00:
		if (s_m == M_LLANDER) {
			if (a == 0x3c00) {
				dsnd_sync();
				ast_snd_llander_w(&b.snd, v);
			}
		} else if (a < 0x3c08)
			audiolatch_w(a & 7, v >> 7);
		return;
	case 0x3e00:
		if (a == 0x3e00) {
			dsnd_sync();
			ast_snd_write(&b.snd, AST_NOISE_RESET, 0);
		}
		return;
	}
}

// ---- the frame ----
static void nmi_check(void)
{
	const uint8_t in0 = in0_bits_at(b.next_nmi);   // (MAME reads the port then: asteroidb's bit 7 is the done line)
	int fire;
	if (s_m == M_LLANDER)
		fire = (in0 & 0x02) != 0;
	else if (s_m == M_ASTEROCK)
		fire = (in0 & 0x80) != 0;
	else
		fire = !(in0 & 0x80);
	if (fire) {
		m6502_set_nmi(&s_cpu, 1);
		m6502_set_nmi(&s_cpu, 0);
	}
}

static void ast_frame(void)
{
	rbx_audio.frame_mhz = s_m == M_LLANDER ? 41016 : 61523;
	const int64_t end = (int64_t)(b.frame + 1) * s_frame_cycles;
	while (b.next_nmi <= end) {
		m6502_run_until(&s_cpu, b.next_nmi);
		nmi_check();
		b.next_nmi += NMI_CYCLES;
	}
	m6502_run_until(&s_cpu, end);
	avgdvg_run(&s_vg, end * 8);
	// the screen update: the vector list as it is now
	rbx_video_wait_idle();
	memcpy(s_vsnap, s_vg.list, (size_t)s_vg.count * sizeof(rbx_vpoint));
	s_vsnap_n = s_vg.count;
	rbx_video_frame_done();
	// sound
	dsnd_sync();
	const int n = ast_snd_take(&b.snd, s_dmix, OUT_RATE);
	if (s_m == M_ASTDELUX) {
		// the POKEY's samples resampled to the discrete's 48 kHz (nearest)
		const int pn = pokeyq_frame(&s_pk, end, s_pmix, s_pmix_cap);
		for (int i = 0; i < n; i++)
			rbx_audio_put((pn ? s_pmix[(int64_t)i * pn / n] : 0) + s_dmix[i]);
	} else
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_dmix[i]);
	b.frame++;
	if (s_ramlog) {
		uint32_t h = 0;
		for (int a = 0; a < 0x400; a++)
			h = h * 31 + (s_m == M_LLANDER ? (a < 0x100 ? b.ram[a] : b.ram[a & 0xff]) : *ram_ptr((uint16_t)a));
		for (int a = 0; a < 0x800; a++)
			h = h * 31 + b.vram[a];
		fprintf(s_ramlog, "%u %08x\n", b.frame, h);
		if (b.frame <= 4 || b.frame % 100 == 0) {   // (some frames in full)
			for (int a = 0; a < 0x400; a++)
				fprintf(s_ramlog, "%02x", s_m == M_LLANDER ? b.ram[a & 0xff] : *ram_ptr((uint16_t)a));
			fprintf(s_ramlog, "\n");
		}
	}
}

static void ast_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void ast_reset(void)
{
	rbx_video_wait_idle();
	uint8_t keep[64];
	memcpy(keep, b.er.rom, sizeof(keep));
	memset(&b, 0, offsetof(struct ast_state, state_end));
	memcpy(b.er.rom, keep, sizeof(keep));
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	for (int p = 0x48; p < 0x80; p++)
		s_cpu.rpage[p] = s_rom + (p << 8);
	m6502_reset(&s_cpu);
	avgdvg_reset(&s_vg);
	b.next_nmi = NMI_CYCLES;
	if (s_m == M_ASTDELUX) {
		pokeyq_reset(&s_pk);
		er2055_control_w(&b.er, 0);
	}
	ast_snd_reset(&b.snd, s_m == M_LLANDER ? AST_SND_LLANDER : s_m == M_ASTDELUX ? AST_SND_ASTDELUX : AST_SND_ASTEROID,
	              MASTER_CLOCK / 8, OUT_RATE);
	s_vsnap_n = 0;
}

static void ast_exit(void)
{
	rbx_video_wait_idle();
	if (s_bp)
		er2055_save(&b.er, s_nv_path);
	s_nv_path[0] = 0;
	if (s_ramlog) {
		fclose(s_ramlog);
		s_ramlog = NULL;
	}
	avgdvg_exit(&s_vg);
	free(s_vsnap); s_vsnap = NULL;
	pokeyq_exit(&s_pk);
	free(s_pmix); s_pmix = NULL;
	free(s_dmix); s_dmix = NULL;
	free(s_bp); s_bp = NULL;
	s_vsnap_n = 0;
}

static int ast_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	uint32_t rsize = 0, psize = 0;
	s_rom = rbx_region("maincpu", &rsize);
	const uint8_t *prom = rbx_region("dvg:prom", &psize);
	if (!s_rom || rsize < 0x8000 || !prom || psize < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(*s_bp));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	s_dmix = calloc(OUT_RATE / 30, sizeof(int16_t));
	if (!s_bp || !s_vsnap || !s_dmix)
		goto oom;
	const int ll = s_m == M_LLANDER;
	// the visible area: 522-1566 x 394-1182 (Lunar Lander 270-1070)
	const int vminx = 522, vmaxx = 1566, vminy = ll ? 270 : 394, vmaxy = ll ? 1070 : 1182;
	if (avgdvg_init(&s_vg, VG_DVG, prom, vg_read, NULL, 0x4000, vminx, vmaxx, vminy, vmaxy))
		goto oom;
	s_frame_cycles = ll ? NMI_CYCLES * 6 : NMI_CYCLES * 4;
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_hs = rbx_port_find("HS");
	s_port_thrust = rbx_port_find("THRUST");
	s_vframe.vis_x0 = vminx;
	s_vframe.vis_y0 = vminy;
	s_vframe.bw = (vmaxx - vminx) * 2 / 3;
	s_vframe.bh = (vmaxy - vminy) * 2 / 3;
	s_vframe.vis_w = vmaxx - vminx + 1;   // (MAME scales by the visible area's width, max - min + 1)
	s_vframe.vis_h = vmaxy - vminy + 1;
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	if (s_m == M_ASTDELUX) {
		s_pmix_cap = (int)((MASTER_CLOCK / 8) / 28 / 30) + 256;
		s_pmix = calloc((size_t)s_pmix_cap, sizeof(int16_t));
		if (pokeyq_init(&s_pk, MASTER_CLOCK / 8) || !s_pmix)
			goto oom;
		s_pk.chip.allpot_r = dsw2_allpot;
		s_pk.chip.allpot_ctx = &s_pk.chip;
	}
	if (rbx_audio_setup(OUT_RATE))
		goto oom;
	// the EAROM: the "earom" region (zero) unless saved
	s_nv_path[0] = 0;
	if (s_m == M_ASTDELUX)
		er2055_load(&b.er, s_nv_path, sizeof(s_nv_path), g->set, 0);
	if (getenv("RBX_VEC_RAMLOG"))
		s_ramlog = fopen(getenv("RBX_VEC_RAMLOG"), "w");
	ast_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	ast_exit();
	return -1;
}

static int ast_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ast", &b, (uint32_t)offsetof(struct ast_state, state_end));
	rc |= avgdvg_state(&s_vg, ctx, load);
	if (s_m == M_ASTDELUX)
		rc |= pokeyq_state(&s_pk, ctx, load, "pokey");
	if (!rc && load)
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
	return rc ? -1 : 0;
}

static int ast_save(void *ctx) { return ast_state(ctx, 0); }
static int ast_load(void *ctx) { return ast_state(ctx, 1); }
static int ast_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_asteroid = { "Atari Asteroids", ast_init, ast_exit, ast_reset, ast_frame, ast_save, ast_load,
                                      ast_supported, ast_render, NULL };
