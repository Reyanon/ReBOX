/*  Battlezone / Red Baron sound (bzone_snd.h). The Battlezone network of bzone_a.cpp node by node: the LFSR noise
    (DSS_LFSR_NOISE, 6 kHz), its divide-by-two counters, the shell and explosion RC gates (DST_RC_CIRCUIT_1) into
    Battlezone's custom op-amp filter, the engine (DISCRETE_SWITCH -> DST_RCDISC3 -> 555 astable with CV -> the F4 / F5
    counters -> the resistor mixer with C29), the final resistor mixer (R25 / R28 / R26 + R20 / 4 / R27 into R29, the
    C20 output coupling) gated by the sound enable. Red Baron's custom device as redbaron.cpp writes it, at this rate.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "bzone_snd.h"

#include <math.h>
#include <string.h>

#define NOISE_CLOCK (12000.0 / 2)
#define CD4066_R_ON 270.0
#define RC4066 40.0                  // (DST_RC_CIRCUIT_1's CD4066 on resistance)
#define TTL_OUT 3.4

static double rc_exp(double rc, double dt) { return 1.0 - exp(-dt / rc); }
static double par(double a, double b) { return a * b / (a + b); }

#define R10 100e3
#define R11 (75e3 - (75e3 - 10e3) * 0.40)   // (the R11 adjuster at 40)
#define C11 0.015e-6
#define RT_FINAL (1 / (1 / 100e3 + 1 / 100e3 + 1 / (33e3 + 33e3 / 4) + 1 / 330e3 + 1 / 22e3))

static int rb_vol_crash(int i);

void bz_snd_reset(bz_snd_t *s, int redbaron, double rate)
{
	memset(s, 0, sizeof(*s));
	s->redbaron = redbaron;
	s->rate = rate;
	const double dt = 1.0 / rate;
	// DST_RC_CIRCUIT_1: [0] discharge through R, [1] charge, [2] charge with the gate on
	const double rs = 22e3 + 1e3;
	s->k_sh[0] = rc_exp((RC4066 + rs) * 4.7e-6, dt);
	s->k_sh[1] = rc_exp(RC4066 * 4.7e-6, dt);
	s->k_sh[2] = rc_exp(par(RC4066, RC4066 + rs) * 4.7e-6, dt);
	s->k_ex[0] = rc_exp((RC4066 + rs) * 10e-6, dt);
	s->k_ex[1] = rc_exp(RC4066 * 10e-6, dt);
	s->k_ex[2] = rc_exp(par(RC4066, RC4066 + rs) * 10e-6, dt);
	s->k_flt = rc_exp(330e3 * 0.0047e-6, dt);
	s->k_cv_up = rc_exp(100e3 * 10e-6, dt);
	s->k_cv_dn = rc_exp(par(100e3, 22e3) * 10e-6, dt);
	s->k_555_up = rc_exp((R10 + R11) * C11, dt);
	s->k_555_dn = rc_exp(R11 * C11, dt);
	s->k_eng = rc_exp((33e3 / 4) * 0.47e-6, dt);
	s->k_hp = rc_exp(RT_FINAL * 0.1e-6, dt);
	for (int i = 0; i < 16; i++)
		s->vol_crash[i] = rb_vol_crash(i);
}

void bz_snd_write(bz_snd_t *s, uint8_t data)
{
	s->latch = data;
}

// ---- Battlezone ----
static void lfsr_clock(bz_snd_t *s)
{
	// bit 16 holds the last feedback (XOR of bits 3 and 14); it goes in inverted at bit 0
	const uint32_t fb = ((s->lfsr >> 16) & 1) ^ 1;
	s->lfsr = ((s->lfsr << 1) & 0xffff) | fb;
	s->lfsr |= (((s->lfsr >> 3) ^ (s->lfsr >> 14)) & 1) << 16;
	const uint8_t out = (uint8_t)((s->lfsr >> 15) & 1);
	if (out && !s->noise)
		s->n31 ^= 1;   // (IC J5: divided by two)
	s->noise = out;
	const uint8_t n33 = (uint8_t)(((s->lfsr >> 11) & 0xf) != 0xf);   // (NAND4 of bits 11-14)
	if (n33 && !s->n33)
		s->n34 ^= 1;
	s->n33 = n33;
}

// DST_RC_CIRCUIT_1: in0 the enable, in1 the gating noise bit
static double rc_circuit_1(double *cap, int in0, int in1, const double *k)
{
	const double vdrop = (RC4066 + 23e3) / (RC4066 + RC4066 + 23e3);
	if (!in0) {
		if (!in1)
			return 0;
		*cap -= *cap * k[0];
		return *cap * vdrop;
	}
	if (!in1) {
		*cap += (5.0 - *cap) * k[1];
		return 0;
	}
	*cap += (5.0 * vdrop - *cap) * k[2];
	return *cap * vdrop;
}

// Battlezone's custom filter (bzone_a.cpp)
static double custom_filter(double *out, int in0, double in1, double r1, double r2, double r3, double r4, double r5,
                            double vp, double k)
{
	const double g = in0 ? r5 / (par(CD4066_R_ON, r1) + r2) + 1 : r5 / (r1 + r2) + 1;
	double v = in1 * (r4 / (r3 + r4)) * g;
	const double vmax = vp - 1.5;   // (OP_AMP_VP_RAIL_OFFSET)
	if (v > vmax) v = vmax;
	if (v < 0) v = 0;
	*out += (v - *out) * k;
	return *out;
}

static double bz_step(bz_snd_t *s, double pokey_v, double dt)
{
	const uint8_t l = s->latch;
	// noise
	s->lfsr_left += dt * NOISE_CLOCK;
	while (s->lfsr_left >= 1.0) {
		s->lfsr_left -= 1.0;
		lfsr_clock(s);
	}
	// shell, explosion
	const double n40 = rc_circuit_1(&s->shell_cap, (l >> 2) & 1, s->n31, s->k_sh);
	const double shell = custom_filter(&s->shell_out, (l >> 1) & 1, n40, 33e3, 10e3, 22e3, 1e3, 330e3, 22, s->k_flt);
	const double n50 = rc_circuit_1(&s->expl_cap, l & 1, s->n34, s->k_ex);
	const double expl = custom_filter(&s->expl_out, (l >> 1) & 1, n50, 33e3, 10e3, 22e3, 1e3, 330e3, 22, s->k_flt);
	// engine: the rev switch's voltage through R8 / R9 / C13 as the 555's control voltage
	const double vin = (l & 0x10) ? 5.0 * par(CD4066_R_ON + 1e3, 4.7e3) / (1e3 + par(CD4066_R_ON + 1e3, 4.7e3))
	                              : 5.0 * 4.7e3 / (1e3 + 4.7e3);
	const double diff = vin - s->eng_cv;
	if (diff > 0)
		s->eng_cv += diff * s->k_cv_up;
	else if (diff < -0.5)
		s->eng_cv += (diff + 0.5) * s->k_cv_dn;
	// the 555 (R10 100k, R11 the R11 adjuster at 40: 49k, C11 0.015u) between CV / 2 and CV
	const double cv = s->eng_cv > 0.5 ? s->eng_cv : 0.5;
	uint8_t edge = 0;
	if (s->eng_555_out) {
		s->eng_555_v += (5.0 - s->eng_555_v) * s->k_555_up;
		if (s->eng_555_v >= cv) {
			s->eng_555_out = 0;
		}
	} else {
		s->eng_555_v -= s->eng_555_v * s->k_555_dn;
		if (s->eng_555_v <= cv / 2) {
			s->eng_555_out = 1;
			edge = 1;
		}
	}
	if (!(l & 0x80)) {   // (motor off: the counters held reset)
		s->f4 = s->f5 = 0;
	} else if (edge) {
		s->f4 = (uint8_t)(s->f4 >= 15 ? 4 : s->f4 + 1);
		s->f5 = (uint8_t)(s->f5 >= 15 ? 6 : s->f5 + 1);
	}
	const double bits = (s->f4 > 7) + (s->f4 == 15) + (s->f5 > 7) + (s->f5 == 15);
	s->eng_out += (bits * TTL_OUT / 4 - s->eng_out) * s->k_eng;
	// the final mix: a resistor network into R29, the speaker coupled through C20
	if (!(l & 0x20))
		return 0;
	const double g1 = 1 / 100e3, g2 = 1 / 100e3, g3 = 1 / (33e3 + 33e3 / 4), g4 = 1 / 330e3, gf = 1 / 22e3;
	const double v = (shell * g1 + expl * g2 + s->eng_out * g3 + pokey_v * g4) / (g1 + g2 + g3 + g4 + gf);
	s->hp_out += (v - s->hp_in) - s->hp_out * s->k_hp;
	s->hp_in = v;
	return s->hp_out;
}

// ---- Red Baron (redbaron.cpp at this rate) ----
static int rb_vol_lookup(int i)   // (0x7fff / exp(i / 4096) for 0x7fff - i)
{
	return (int)(0x7fff / exp((double)(0x7fff - i) / 4096));
}

static int rb_vol_crash(int i)
{
	double r0 = 1.0 / (5600 + 680), r1 = 1 / 6e12;
	if (i & 1) r1 += 1.0 / 8200; else r0 += 1.0 / 8200;
	if (i & 2) r1 += 1.0 / 3900; else r0 += 1.0 / 3900;
	if (i & 4) r1 += 1.0 / 2200; else r0 += 1.0 / 2200;
	if (i & 8) r1 += 1.0 / 1000; else r0 += 1.0 / 1000;
	r0 = 1.0 / r0;
	r1 = 1.0 / r1;
	return (int)(32767 * r0 / (r0 + r1));
}

static int rb_step(bz_snd_t *s)
{
	const int rate = (int)s->rate;
	int sum = 0;
	s->poly_counter -= 12000;
	while (s->poly_counter <= 0) {
		s->poly_counter += rate;
		if (((s->poly_shift >> 0) & 1) == ((s->poly_shift >> 14) & 1))
			s->poly_shift = (s->poly_shift << 1) | 1;
		else
			s->poly_shift <<= 1;
	}
	s->filter_counter -= 330;
	while (s->filter_counter <= 0) {
		s->filter_counter += rate;
		s->crash_amp = (s->poly_shift & 1) ? s->latch >> 4 : 0;
	}
	sum += s->vol_crash[s->crash_amp] * 35 / 100;
	if ((s->latch & 0x04) == 0)
		s->shot_amp = 32767;
	else if ((s->poly_shift & 0x8000) == 0) {
		if (s->shot_amp > 0) {
			const int discharge = (int)(32767 / 0.03264);
			s->shot_amp_counter -= discharge;
			while (s->shot_amp_counter <= 0) {
				s->shot_amp_counter += rate;
				if (--s->shot_amp == 0)
					break;
			}
			sum += rb_vol_lookup(s->shot_amp) * 35 / 100;
		}
	}
	if ((s->latch & 0x02) == 0)
		s->squeal_amp = 0;
	else {
		if (s->squeal_amp < 32767) {
			const int charge = (int)(32767 / 1.01728);
			s->squeal_amp_counter -= charge;
			while (s->squeal_amp_counter <= 0) {
				s->squeal_amp_counter += rate;
				if (++s->squeal_amp == 32767)
					break;
			}
		}
		if (s->squeal_out) {
			s->squeal_off_counter -= 2268 - 1134 * s->squeal_amp / 32767;
			while (s->squeal_off_counter <= 0) {
				s->squeal_off_counter += rate;
				s->squeal_out = 0;
			}
		} else {
			s->squeal_on_counter -= 1134;
			while (s->squeal_on_counter <= 0) {
				s->squeal_on_counter += rate;
				s->squeal_out = 1;
			}
		}
	}
	if (s->squeal_out)
		sum += 32767 * 40 / 100;
	return sum;
}

void bz_snd_run(bz_snd_t *s, const int16_t *pk, int16_t *dst, int n)
{
	const double dt = 1.0 / s->rate;
	for (int i = 0; i < n; i++) {
		int o;
		if (s->redbaron)
			o = pk[i] + rb_step(s) / 2;   // (the POKEY at 1.0, the custom sound at 0.5)
		else
			o = (int)(bz_step(s, pk[i] * (5.0 / 32768), dt) * 48000);
		dst[i] = (int16_t)(o > 32767 ? 32767 : o < -32768 ? -32768 : o);
	}
}
