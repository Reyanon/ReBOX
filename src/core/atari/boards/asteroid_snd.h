/*  Asteroids / Asteroids Deluxe / Lunar Lander discrete sound, after MAME 0.289 src/mame/atari/asteroid_a.cpp and the
    llander_discrete network of asteroid.cpp (BSD-3-Clause, copyright-holders: K.Wilkins) with the node models of
    src/devices/sound/disc_wav.hxx, disc_flt.hxx, disc_mth.hxx, disc_dev.hxx, disc_inp.hxx (BSD-3-Clause,
    copyright-holders: K.Wilkins, Derrick Renaud): DSS_LFSR_NOISE, DST_RCFILTER, DSS_SQUAREWFIX, DSS_SQUAREWAVE,
    DSS_TRIANGLEWAVE, DST_RAMP, DST_RCDISC, DSD_555_CC (the Asteroids "to cap" case), DST_DAC_R1, DST_FILTER1/2,
    DST_SAMPHOLD. The network steps at MAME's 48 kHz; the writes take effect at the sample they fall in.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ASTEROID_SND_H
#define RBX_ASTEROID_SND_H

#include <stdint.h>

enum { AST_SND_ASTEROID, AST_SND_ASTDELUX, AST_SND_LLANDER };
enum { AST_SAUCER_EN, AST_SAUCER_FIRE_EN, AST_SAUCER_SEL, AST_THRUST_EN, AST_SHIP_FIRE_EN, AST_LIFE_EN, AST_NOISE_RESET,
       AST_THUMP_EN, AST_THUMP_DATA, AST_NIN };

typedef struct { double y1, y2, x1, x2; } ast_flt;

typedef struct {
	int type;
	uint32_t cpu_hz, rate;
	uint64_t frac;                 // (CPU cycles x rate not yet a sample)
	int nout;                      // samples made since the last take
	int16_t out[2048];
	uint8_t in[AST_NIN];
	uint8_t noise_reset;           // (the pulse input: 0 for one sample after a write)
	uint8_t explode_data, explode_pitch;
	uint8_t ll_thrust, ll_t3, ll_t6, ll_expl;
	// LFSR
	uint32_t lfsr;
	double lfsr_left, noise;
	// thump (DAC, 555, RC)
	double dac_v, c555, thump_rc;
	uint8_t ff555;
	// saucer
	double sph1, sph2, saucer_rc;
	// ship / saucer fire
	double sf_ramp, sf_t, sf_ph, sf_rc;
	double uf_ramp, uf_t, uf_ph, uf_rc;
	uint8_t sf_last, uf_last, sf_state, uf_state;
	// thrust
	double th_rc;
	ast_flt th_bp, th_lp;
	// explosion
	double ex_left, ex_on, ex_off, ex_sh, ex_last_clk, ex_rc;
	uint8_t ex_ff;
	// life / tones
	double life_left, t3_left, t6_left;
	uint8_t life_ff, t3_ff, t6_ff;
	double ll_rc;
	ast_flt ll_bp, ll_lp;
} ast_snd_t;

void ast_snd_reset(ast_snd_t *s, int type, uint32_t cpu_hz, uint32_t rate);
void ast_snd_run(ast_snd_t *s, uint32_t cycles);      // CPU cycles
void ast_snd_write(ast_snd_t *s, int node, int value);
void ast_snd_explode_w(ast_snd_t *s, uint8_t data);
void ast_snd_llander_w(ast_snd_t *s, uint8_t data);
int ast_snd_take(ast_snd_t *s, int16_t *dst, int max);   // the samples made, emptied

#endif
