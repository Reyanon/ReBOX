/*  The Galaxian / Moon Cresta discrete sound, after MAME 0.289 src/mame/galaxian/galaxian_a.cpp (BSD-3-Clause,
    copyright-holders: Couriersud) and the discrete nodes it uses: DISCRETE_DAC_R1, DISCRETE_555_CC,
    DISCRETE_555_ASTABLE_CV, DISCRETE_MIXER, DISCRETE_NOTE, DISCRETE_LFSR_NOISE, DISCRETE_SQUAREWFIX,
    DISCRETE_LOGIC_DFLIPFLOP, DISCRETE_RCDISC5, DISCRETE_OP_AMP_FILTER (band pass 1M), DISCRETE_RCFILTER
    (src/devices/sound/disc_wav.hxx, disc_dev.hxx, disc_flt.hxx, disc_mth.hxx; BSD-3-Clause, copyright-holders:
    K.Wilkins, Derrick Renaud, Couriersud).
    The node graph is MAME's, stepped once a sample in single precision; the exponents of the fixed RC networks are
    computed once (the 555s' overshoot times at a threshold crossing still take a log, as MAME's: a few thousand a
    second at most). The LFSR's exact taps are kept (17 bits, F0 = bit 4 xor !bit 16), clocked at 122.88 kHz and latched
    at the 2V edges (7920 Hz).
    Hoei Space Battle (sbhoei_discrete): three noise channels latched at 2V, 128H and 4V + 8V (DISCRETE_SQUAREWFIX,
    DISCRETE_LOGIC_DFLIPFLOP stepped as MAME's), the fire circuit and the pitch counter, the resistor mixer with its
    two switched inputs and input capacitors.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "galaxian_a.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TTL_OUT 4.0f
// resistors and capacitors of the schematics (galaxian_a.cpp)
#define R15 100e3
#define R16 220e3
#define R17 470e3
#define R18 1000e3
#define R19 330e3
#define R20 15e3
#define R21 100e3
#define R22 100e3
#define R23 470e3
#define R24 10e3
#define R25 100e3
#define R26 330e3
#define R27 10e3
#define R28 100e3
#define R29 220e3
#define R30 10e3
#define R31 47e3
#define R32 47e3
#define R33 10e3
#define R34 5.1e3
#define MCRST_R34 15e3
#define R35 150e3
#define R36 22e3
#define R37 470e3
#define R38 33e3
#define R39 22e3
#define R40 (2.2e3 * 0.6)
#define R41 100e3
#define R43 2.2e3
#define R44 10e3
#define R45 22e3
#define R46 10e3
#define R47 2.2e3
#define R48 2.2e3
#define R49 10e3
#define R50 22e3
#define R51 33e3
#define R52 15e3
#define R91 10e3
#define C15 1e-6
#define C17 0.01e-6
#define C18 0.01e-6
#define C19 0.01e-6
#define C20 0.1e-6
#define C21 2.2e-6
#define C22 0.01e-6
#define C23 0.01e-6
#define C25 1e-6
#define C26 0.01e-6
#define C27 0.01e-6
#define C28 47e-6
#define C46 0.1e-6

static float rc_exp(double rc, double dt) { return (float)(1.0 - exp(-dt / rc)); }

void galsnd_init(galsnd_t *g, int type, double rate, float gain)
{
	memset(g, 0, sizeof(*g));
	g->type = type;
	const double dt = 1.0 / rate;
	g->dt = (float)dt;
	g->inv_dt = (float)rate;
	g->out_gain = gain;
	// DISCRETE_NOTE: SOUND_CLOCK (18.432 MHz / 12, bongo / 8 more) clocks a sample
	const double clk = 18432000.0 / 12.0 / (type == GALSND_BONGO ? 8.0 : 1.0);
	g->note_clocks = (int)(clk / rate * 65536.0 + 0.5);
	g->lfsr_step = (uint32_t)(18432000.0 / 3.0 * 2.0 / 100.0 / rate * 65536.0 + 0.5);   // (RNG_RATE / 100)
	g->sq_step = (uint32_t)(60.0 * 264.0 / 2.0 / rate * 65536.0 + 0.5);                 // (the 2V signal)
	// DISCRETE_DAC_R1 galaxian_bck_dac: 1M, 470k, 220k, 100k from 4 V, 15k from 4.4 V, 330k to ground
	static const double ladder[4] = { R18, R17, R16, R15 };
	double gt = 1.0 / R20 + 1.0 / R19;
	for (int b = 0; b < 4; b++)
		gt += 1.0 / ladder[b];
	for (int i = 0; i < 16; i++) {
		double cur = 4.4 / R20;
		for (int b = 0; b < 4; b++)
			if ((i >> b) & 1)
				cur += TTL_OUT / ladder[b];
		g->dac_v[i] = (float)(cur / gt);
	}
	// the three background 555s
	static const double r1[3] = { R22, R25, R28 }, r2[3] = { R23, R26, R29 }, c[3] = { C17, C18, C19 };
	for (int i = 0; i < 3; i++) {
		g->bck_t_chg[i] = (float)((r1[i] + r2[i]) * c[i]);
		g->bck_t_dis[i] = (float)(r2[i] * c[i]);
		g->bck_e_chg[i] = rc_exp(g->bck_t_chg[i], dt);
		g->bck_e_dis[i] = rc_exp(g->bck_t_dis[i], dt);
	}
	g->fire_t_chg = (float)((R44 + R45) * C27);
	g->fire_t_dis = (float)(R45 * C27);
	g->fire_e_chg = rc_exp(g->fire_t_chg, dt);
	g->fire_e_dis = rc_exp(g->fire_t_dis, dt);
	g->e_bck_cf = rc_exp(1.0 / (3.0 / R24) * C20, dt);   // (galaxian_bck_mixer_desc: cF on the three 10k in parallel)
	g->e_hit = rc_exp((R35 + R36) * C21, dt);
	g->e_fire_rc = rc_exp(R47 * C28, dt);
	g->e_fire = rc_exp(R41 * C25, dt);
	// the mixer's capacitor on the fire input: with rF (galaxian: R91) its resistor in parallel with rF
	g->e_mix_c = type == GALSND_GALAXIAN ? rc_exp(1.0 / (1.0 / R43 + 1.0 / R91) * C26, dt) : rc_exp(R43 * C26, dt);
	g->e_amp = rc_exp(100e3 * C46, dt);   // (cAmp: 100k as the final stage's impedance)
	// DISCRETE_OP_AMP_FILTER band pass 1M (galaxian_bandpass_desc)
	const double rtot = 1.0 / (1.0 / R35 + 1.0 / R36);
	const double fc = 1.0 / (2.0 * M_PI * sqrt(rtot * R37 * C22 * C23));
	const double d = (C22 + C23) / sqrt(R37 / rtot * C22 * C23);
	const double bgain = -R37 / rtot * C23 / (C22 + C23);
	const double two_t = 2.0 * rate, two_t2 = two_t * two_t;
	const double wc = rate * 2.0 * tan(M_PI * fc / rate);
	const double den = two_t2 + d * wc * two_t + wc * wc;
	g->bp_a1 = (float)(2.0 * (-two_t2 + wc * wc) / den);
	g->bp_a2 = (float)((two_t2 - d * wc * two_t + wc * wc) / den);
	g->bp_b0 = (float)(d * wc * two_t / den * bgain);
	g->bp_b2 = -g->bp_b0;
	g->bp_rtot = (float)rtot;
	galsnd_reset(g);
}

void galsnd_reset(galsnd_t *g)
{
	memset(&g->s, 0, sizeof(g->s));
	for (int i = 0; i < 3; i++)
		g->s.bck[i].ff = 1;
	g->s.fire555.ff = 1;
	g->s.lfo_vcap = 0;
	g->s.note_c1 = 0;   // (dss_note reset: the data, 0 until a pitch is written)
	g->s.pitch = 0;
	// the circuit settled first (half a second: the capacitors charged to their idle levels, no thump at the start)
	int32_t sink[256];
	memset(sink, 0, sizeof(sink));
	for (int k = 0; k < (int)(0.5f / g->dt) / 256; k++)
		galsnd_render(g, sink, 256);
}

void galsnd_sound_w(galsnd_t *g, int offset, uint8_t data)
{
	data &= 1;
	switch (offset & 7) {
	case 0: case 1: case 2: g->s.fs[offset & 3] = data; break;   // FS1-FS3 (the 555s at 8R, 8S, 8T)
	case 3: g->s.hit = data; break;
	case 5: g->s.fire = data; break;
	case 6: case 7: g->s.vol[offset & 1] = data; break;
	default: break;
	}
}

void galsnd_lfo_w(galsnd_t *g, int offset, uint8_t data)
{
	g->s.lfo_val = (uint8_t)((g->s.lfo_val & ~(1 << offset)) | ((data & 1) << offset));
}

void galsnd_pitch_w(galsnd_t *g, uint8_t data) { g->s.pitch = data; }

// DISCRETE_555_ASTABLE_CV (DISC_555_OUT_ENERGY when vhigh_energy, else the square wave), v_charge 5 V, enabled
static float astable(galsnd_555_t *s, float cv, float t_chg, float t_dis, float e_chg, float e_dis, float vhigh, int energy,
                     float dtime, float inv_dt)
{
	if (cv < 0.25f)
		return s->out;   // (MAME ignores the step: the output stays)
	const float thr = cv, trg = cv * 0.5f, vchg = 5.0f;
	float v = s->vcap;
	uint8_t ff = s->ff;
	const uint8_t ff0 = ff;
	int toggles = 0;
	if (v >= thr) {
		ff = 0;
		toggles++;
	} else if (v <= trg) {
		ff = 1;
		toggles++;
	}
	float dt = dtime, x_time = 0;
	int upd = 0;
	do {
		float vn;
		if (ff) {
			const float e = upd ? 1.0f - expf(-dt / t_chg) : e_chg;
			vn = v + (vchg - v) * e;
			dt = 0;
			if (vn >= thr) {
				dt = t_chg * logf(1.0f / (1.0f - (vn - thr) / (vchg - v)));
				x_time = dt;
				vn = thr;
				ff = 0;
				toggles++;
				upd = 1;
			}
		} else {
			const float e = upd ? 1.0f - expf(-dt / t_dis) : e_dis;
			vn = v - v * e;
			dt = 0;
			if (vn <= trg) {
				if (vn < trg)
					dt = t_dis * logf(1.0f / (1.0f - (trg - vn) / v));
				x_time = dt;
				vn = trg;
				ff = 1;
				toggles++;
				upd = 1;
			}
		}
		v = vn;
		if (!(dt > 0))   // (also ends a NaN)
			break;
	} while (1);
	s->vcap = v;
	s->ff = ff;
	float out;
	if (energy) {
		x_time *= inv_dt;
		if (x_time == 0)
			x_time = 1.0f;
		out = vhigh * (ff ? x_time : 1.0f - x_time);
	} else
		out = toggles >= 2 ? (ff0 ? 0 : vhigh) : ff * vhigh;
	s->out = out;
	return out;
}

void galsnd_render(galsnd_t *g, int32_t *out, int n)
{
	galsnd_state_t *s = &g->s;
	const float dt = g->dt;
	for (int k = 0; k < n; k++) {
		// ---- NOISE: the LFSR, latched at the 2V edges
		s->lfsr_acc += g->lfsr_step;
		while (s->lfsr_acc >= 0x10000) {
			s->lfsr_acc -= 0x10000;
			s->lfsr = ((s->lfsr << 1) | s->lfsr_fb) & 0x1ffff;
			s->lfsr_fb = (uint8_t)(((s->lfsr >> 4) ^ ~(s->lfsr >> 16)) & 1);
		}
		s->sq_acc += g->sq_step;
		if (s->sq_acc >= 0x10000) {   // (a low to high edge of the square wave a period)
			s->sq_acc -= 0x10000;
			s->noise = s->lfsr_fb;
		}
		const float noise = (float)s->noise;
		// ---- BACKGROUND: the DAC, the 555 CC's ramp, the three 555s
		{
			const float vin = g->dac_v[s->lfo_val & 15];
			const float vlim = vin + 0.7f;
			float i = (5.0f - vlim) * (float)(1.0 / R21);
			if (i < 0)
				i = 0;
			float v = s->lfo_vcap;
			if (i > 0) {
				float rem = dt;
				for (int guard = 0; guard < 8 && rem > 0; guard++) {
					float vn = v + i * rem * (float)(1.0 / C15);
					if (vn > vlim)
						vn = vlim;
					rem = 0;
					if (vn >= 5.0f * 2.0f / 3.0f) {   // (threshold reached: discharged at once to the trigger)
						rem = (float)C15 * (vn - 5.0f * 2.0f / 3.0f) / i;
						vn = 5.0f / 3.0f;
					}
					v = vn;
				}
			} else
				v -= v * (1.0f - expf(-dt / 1.0f));   // (no current: the bleed; not reached with this DAC)
			s->lfo_vcap = v;
		}
		float cv = s->lfo_vcap * (float)(R33 / (1.0 / (1.0 / R31 + 1.0 / R32 + 1.0 / R33))) - (float)(5.0 * R33 / R31);
		if (cv < 0) cv = 0;
		if (cv > 5) cv = 5;
		float bsum = 0;
		for (int j = 0; j < 3; j++) {
			if (!s->fs[j]) {   // (reset)
				s->bck[j].ff = 1;
				s->bck[j].vcap = 0;
				s->bck[j].out = 0;
				continue;
			}
			bsum += astable(&s->bck[j], cv, g->bck_t_chg[j], g->bck_t_dis[j], g->bck_e_chg[j], g->bck_e_dis[j], 4.5f, 1,
			                dt, g->inv_dt);
		}
		s->bck_cf += (bsum * (1.0f / 3.0f) - s->bck_cf) * g->e_bck_cf;   // (NODE_120: the average, through cF)
		const float v120 = s->bck_cf;
		// ---- PITCH: the counters (DISCRETE_NOTE, max 255 and 15)
		if (s->pitch != 255) {
			s->note_frac += (uint32_t)g->note_clocks;
			int clocks = (int)(s->note_frac >> 16);
			s->note_frac &= 0xffff;
			while (clocks > 0) {
				const int left = 256 - s->note_c1;
				if (clocks >= left) {
					clocks -= left;
					s->note_c1 = s->pitch;
					s->note_c2 = (s->note_c2 + 1) & 15;
				} else {
					s->note_c1 += clocks;
					clocks = 0;
				}
			}
		} else
			s->note_frac = (s->note_frac + (uint32_t)g->note_clocks) & 0xffff;
		const float b0 = (s->note_c2 & 1) ? TTL_OUT : 0, b2 = (s->note_c2 & 4) ? TTL_OUT : 0,
		            b3 = (s->note_c2 & 8) ? TTL_OUT : 0;
		// ---- HIT: RCDISC5 gated by the noise, the band pass
		float v155;
		{
			float u = (s->hit ? TTL_OUT : 0) - 0.7f;
			if (u < 0) u = 0;
			float diff = u - s->hit_vcap;
			if (s->noise) {
				if (diff < 0)
					diff *= g->e_hit;
				s->hit_vcap += diff;
				v155 = s->hit_vcap;
			} else {
				if (diff > 0)
					s->hit_vcap = u;
				v155 = 0;
			}
		}
		float v157;
		{
			const float vref = 2.0f;   // (5 V x R39 / (R38 + R39))
			const float v = ((v155 - vref) * (float)(1.0 / R35) + (0 - vref) * (float)(1.0 / R36)) * g->bp_rtot;
			float vo = -g->bp_a1 * s->bp_y1 - g->bp_a2 * s->bp_y2 + g->bp_b0 * v + g->bp_b2 * s->bp_x2 + vref;
			s->bp_x2 = s->bp_x1;
			s->bp_x1 = v;
			s->bp_y2 = s->bp_y1;
			if (vo > 5.0f - 1.5f) vo = 5.0f - 1.5f;
			if (vo < 0) vo = 0;
			s->bp_y1 = vo - vref;
			v157 = vo;
		}
		// ---- FIRE
		float v182;
		{
			const float v171 = s->fire ? TTL_OUT : 0, v172 = s->fire ? 0 : TTL_OUT;
			s->fire_rc += (v172 - s->fire_rc) * g->e_fire_rc;
			const float v178 = (float)(1.0 / (1.0 / R46 + 1.0 / R48)) *
			                   (noise * TTL_OUT * (float)(1.0 / R46) + s->fire_rc * (float)(1.0 / R48));
			const float v181 = astable(&s->fire555, v178, g->fire_t_chg, g->fire_t_dis, g->fire_e_chg, g->fire_e_dis,
			                           1.0f, 0, dt, g->inv_dt);
			float u = v171 - 0.7f;
			if (u < 0) u = 0;
			float diff = u - s->fire_vcap;
			if (v181 != 0) {
				if (diff < 0)
					diff *= g->e_fire;
				s->fire_vcap += diff;
				v182 = s->fire_vcap;
			} else {
				if (diff > 0)
					s->fire_vcap = u;
				v182 = 0;
			}
		}
		// ---- the mix
		float v;
		const int vs = s->vol[0] | s->vol[1] << 1;
		if (g->type == GALSND_GALAXIAN) {
			// galaxian_mixerpre_desc (VOL1 / VOL2 switch R49 / R52 in), then galaxian_mixer_desc (rF R91)
			static const float inv_g0[4] = {
				(float)(1.0 / (1.0 / R51 + 1.0 / R50 + 1.0 / R34)),
				(float)(1.0 / (1.0 / R51 + 1.0 / R50 + 1.0 / R34 + 1.0 / R49)),
				(float)(1.0 / (1.0 / R51 + 1.0 / R50 + 1.0 / R34 + 1.0 / R52)),
				(float)(1.0 / (1.0 / R51 + 1.0 / R50 + 1.0 / R34 + 1.0 / R49 + 1.0 / R52)) };
			float i = b0 * (float)(1.0 / R51) + b2 * (float)(1.0 / R50) + v120 * (float)(1.0 / R34);
			if (vs & 1) i += b2 * (float)(1.0 / R49);
			if (vs & 2) i += b3 * (float)(1.0 / R52);
			const float v279 = i * inv_g0[vs];
			s->mix_c += (v182 - s->mix_c) * g->e_mix_c;
			const float vf = v182 - s->mix_c;
			const float i2 = v279 * (float)(1.0 / R34) + v157 * (float)(1.0 / R40) + vf * (float)(1.0 / R43);
			v = i2 * (float)(1.0 / (1.0 / R34 + 1.0 / R40 + 1.0 / R43 + 1.0 / R91));
		} else {
			// mooncrst_mixer_desc: the seven inputs in one resistor network
#define MC_G (1.0 / R51 + 1.0 / R50 + 1.0 / MCRST_R34 + 1.0 / R40 + 1.0 / R43)
			static const float inv_g0[4] = { (float)(1.0 / MC_G), (float)(1.0 / (MC_G + 1.0 / R49)),
			                                 (float)(1.0 / (MC_G + 1.0 / R52)), (float)(1.0 / (MC_G + 1.0 / R49 + 1.0 / R52)) };
#undef MC_G
			float i = b0 * (float)(1.0 / R51) + b2 * (float)(1.0 / R50) + v120 * (float)(1.0 / MCRST_R34) +
			          v157 * (float)(1.0 / R40);
			if (vs & 1) i += b2 * (float)(1.0 / R49);
			if (vs & 2) i += b3 * (float)(1.0 / R52);
			s->mix_c += (v182 - s->mix_c) * g->e_mix_c;
			i += (v182 - s->mix_c) * (float)(1.0 / R43);
			v = i * inv_g0[vs];
		}
		s->amp_c += (v - s->amp_c) * g->e_amp;   // (cAmp: the high pass)
		v -= s->amp_c;
		out[k] += (int32_t)(v * g->out_gain);
	}
}

// ---- Hoei Space Battle (sbhoei_discrete)
#define SB_VOL_MIX_R1 120e3
#define SB_VOL_MIX_R2 39e3
#define SB_VOL_MIX_R3 82e3
#define SB_VOL_MIX_R4 62e3
#define SB_R76 33e3
#define SB_R77 22e3
#define SB_R66 470e3
#define SB_R62 150e3
#define SB_R36 22e3
#define SB_C30 0.01e-6
#define SB_C29 0.01e-6
#define SB_C22 2.2e-6
#define SB_R67 470e3
#define SB_R68 100e3
#define SB_R61 22e3
#define SB_C26 1.0e-6
#define SB_C32 0.01e-6
#define SB_C33 0.01e-6
#define SB_R69 470e3
#define SB_R64 100e3
#define SB_R58 22e3
#define SB_C19 1.0e-6
#define SB_C35 0.01e-6
#define SB_C34 0.01e-6
#define SB_C40 0.1e-6
#define SB_C41 0.1e-6
#define SB_C43 0.1e-6
#define SB_C44 0.1e-6
#define SB_R80 4.7e3
#define SB_R82 2.2e3
#define SB_R83 2.2e3
#define SB_R85 2.2e3
#define SB_VREF (5.0 * SB_R76 / (SB_R77 + SB_R76))

// DISCRETE_OP_AMP_FILTER band pass 1M: the bilinear coefficients (as galsnd_init's)
static void sb_bp_setup(galsnd_sb_t *g, int k, double r1, double r2, double rf, double c1, double c2, double rate)
{
	const double rtot = 1.0 / (1.0 / r1 + 1.0 / r2);
	const double fc = 1.0 / (2.0 * M_PI * sqrt(rtot * rf * c1 * c2));
	const double d = (c1 + c2) / sqrt(rf / rtot * c1 * c2);
	const double bgain = -rf / rtot * c2 / (c1 + c2);
	const double two_t = 2.0 * rate, two_t2 = two_t * two_t;
	const double wc = rate * 2.0 * tan(M_PI * fc / rate);
	const double den = two_t2 + d * wc * two_t + wc * wc;
	g->bp_a1[k] = (float)(2.0 * (-two_t2 + wc * wc) / den);
	g->bp_a2[k] = (float)((two_t2 - d * wc * two_t + wc * wc) / den);
	g->bp_b0[k] = (float)(d * wc * two_t / den * bgain);
	g->bp_rtot[k] = (float)rtot;
	g->bp_r1[k] = (float)(1.0 / r1);
	g->bp_r2[k] = (float)(1.0 / r2);
}

void galsnd_sb_init(galsnd_sb_t *g, double rate, float gain)
{
	memset(g, 0, sizeof(*g));
	const double dt = 1.0 / rate;
	g->dt = (float)dt;
	g->inv_dt = (float)rate;
	g->sdt = dt;
	g->out_gain = gain;
	g->note_clocks = (int)(18432000.0 / 12.0 / rate * 65536.0 + 0.5);
	g->lfsr_step = (uint32_t)(18432000.0 / 3.0 * 2.0 / 100.0 / rate * 65536.0 + 0.5);
	// the latch clocks: 2V, 128H, 4V + 8V (DISCRETE_SQUAREWFIX, 50 % duty)
	static const double fq[3] = { 60.0 * 264.0 / 2.0, 60.0 * 264.0 * 384.0 / 128.0, 60.0 * 264.0 / 8.0 };
	for (int i = 0; i < 3; i++)
		g->sq_half[i] = 0.5 / fq[i];
	// the three noise channels in the order NODE_155 (NOISE_3), NODE_202 (NOISE_2), NODE_207 (NOISE_1)
	g->e_rc[0] = rc_exp((SB_R62 + SB_R36) * SB_C22, dt);
	g->e_rc[1] = rc_exp((SB_R64 + SB_R58) * SB_C19, dt);
	g->e_rc[2] = rc_exp((SB_R68 + SB_R61) * SB_C26, dt);
	sb_bp_setup(g, 0, SB_R62, SB_R36, SB_R66, SB_C30, SB_C29, rate);   // (desc1 -> NODE_157)
	sb_bp_setup(g, 1, SB_R64, SB_R58, SB_R69, SB_C35, SB_C34, rate);   // (desc3 -> NODE_204)
	sb_bp_setup(g, 2, SB_R68, SB_R61, SB_R67, SB_C32, SB_C33, rate);   // (desc2 -> NODE_203)
	g->fire_t_chg = (float)((R44 + R45) * C27);
	g->fire_t_dis = (float)(R45 * C27);
	g->fire_e_chg = rc_exp(g->fire_t_chg, dt);
	g->fire_e_dis = rc_exp(g->fire_t_dis, dt);
	g->e_fire_rc = rc_exp(R47 * C28, dt);
	g->e_fire = rc_exp(R41 * C25, dt);
	// the mixer's input capacitors: (r || rF) x c
	static const double mr[4] = { SB_R82, SB_R83, SB_R85, SB_R80 }, mc[4] = { SB_C41, SB_C43, SB_C44, SB_C40 };
	for (int i = 0; i < 4; i++)
		g->e_mix[i] = rc_exp(1.0 / (1.0 / mr[i] + 1.0 / R91) * mc[i], dt);
	g->e_amp = rc_exp(100e3 * C46, dt);
	galsnd_sb_reset(g);
}

void galsnd_sb_reset(galsnd_sb_t *g)
{
	memset(&g->s, 0, sizeof(g->s));
	g->s.fire555.ff = 1;
	for (int i = 0; i < 3; i++) {   // (dss_squarewfix reset: phase 0, the flip-flop toggled once)
		g->s.sq_ff[i] = 0;
		g->s.sq_left[i] = g->sq_half[i];
	}
	int32_t sink[256];
	memset(sink, 0, sizeof(sink));
	for (int k = 0; k < (int)(0.5f / g->dt) / 256; k++)
		galsnd_sb_render(g, sink, 256);
}

void galsnd_sb_w(galsnd_sb_t *g, int which, uint8_t data)
{
	switch (which) {
	case 0: case 1: case 2: g->s.noise_en[which] = data & 1; break;
	case 3: g->s.fire = data & 1; break;
	case 4: case 5: g->s.vol[which - 4] = data & 1; break;
	case 6: g->s.pitch = data; break;
	default: break;
	}
}

void galsnd_sb_render(galsnd_sb_t *g, int32_t *out, int n)
{
	galsnd_sb_state_t *s = &g->s;
	const float dt = g->dt;
	static const float g0 = (float)(1.0 / SB_VOL_MIX_R1 + 1.0 / SB_VOL_MIX_R3 + 1.0 / SB_R82 + 1.0 / SB_R83 +
	                                1.0 / SB_R85 + 1.0 / SB_R80 + 1.0 / R91);
	static const float inv_r[4] = { (float)(1.0 / SB_R82), (float)(1.0 / SB_R83), (float)(1.0 / SB_R85),
	                                (float)(1.0 / SB_R80) };
	// (the channels in the order NOISE_3 / 2V, NOISE_2 / 4V+8V, NOISE_1 / 128H)
	static const uint8_t en_of[3] = { 2, 1, 0 }, clk_of[3] = { 0, 2, 1 };
	for (int k = 0; k < n; k++) {
		// ---- NOISE: the LFSR, latched by three D flip-flops (NODE_152: 2V, NODE_201: 128H, NODE_205: 4V + 8V)
		s->lfsr_acc += g->lfsr_step;
		while (s->lfsr_acc >= 0x10000) {
			s->lfsr_acc -= 0x10000;
			s->lfsr = ((s->lfsr << 1) | s->lfsr_fb) & 0x1ffff;
			s->lfsr_fb = (uint8_t)(((s->lfsr >> 4) ^ ~(s->lfsr >> 16)) & 1);
		}
		for (int i = 0; i < 3; i++) {
			s->sq_left[i] -= g->sdt;
			while (s->sq_left[i] <= 0) {
				s->sq_ff[i] ^= 1;
				s->sq_left[i] += g->sq_half[i];
			}
			if (!s->dff_clk[i] && s->sq_ff[i])   // (low to high)
				s->dff_q[i] = s->lfsr_fb;
			s->dff_clk[i] = s->sq_ff[i];
		}
		const float noise152 = (float)s->dff_q[0];
		// ---- PITCH
		if (s->pitch != 255) {
			s->note_frac += (uint32_t)g->note_clocks;
			int clocks = (int)(s->note_frac >> 16);
			s->note_frac &= 0xffff;
			while (clocks > 0) {
				const int left = 256 - s->note_c1;
				if (clocks >= left) {
					clocks -= left;
					s->note_c1 = s->pitch;
					s->note_c2 = (s->note_c2 + 1) & 15;
				} else {
					s->note_c1 += clocks;
					clocks = 0;
				}
			}
		} else
			s->note_frac = (s->note_frac + (uint32_t)g->note_clocks) & 0xffff;
		const float b0 = (s->note_c2 & 1) ? TTL_OUT : 0, b2 = (s->note_c2 & 4) ? TTL_OUT : 0,
		            b3 = (s->note_c2 & 8) ? TTL_OUT : 0;
		// ---- the noise channels: RCDISC5 gated by a latched noise, the band pass
		float vbp[3];
		for (int c = 0; c < 3; c++) {
			float u = (s->noise_en[en_of[c]] ? TTL_OUT : 0) - 0.7f;
			if (u < 0) u = 0;
			float diff = u - s->rc_vcap[c];
			float vin;
			if (s->dff_q[clk_of[c]]) {
				if (diff < 0)
					diff *= g->e_rc[c];
				s->rc_vcap[c] += diff;
				vin = s->rc_vcap[c];
			} else {
				if (diff > 0)
					s->rc_vcap[c] = u;
				vin = 0;
			}
			const float vref = (float)SB_VREF;
			float *bp = s->bp[c];
			const float v = ((vin - vref) * g->bp_r1[c] + (0 - vref) * g->bp_r2[c]) * g->bp_rtot[c];
			float vo = -g->bp_a1[c] * bp[2] - g->bp_a2[c] * bp[3] + g->bp_b0[c] * v - g->bp_b0[c] * bp[1] + vref;
			bp[1] = bp[0];
			bp[0] = v;
			bp[3] = bp[2];
			if (vo > 5.0f - 1.5f) vo = 5.0f - 1.5f;
			if (vo < 0) vo = 0;
			bp[2] = vo - vref;
			vbp[c] = vo;
		}
		// ---- FIRE (as galaxian's, the noise from NODE_152)
		float v182;
		{
			const float v171 = s->fire ? TTL_OUT : 0, v172 = s->fire ? 0 : TTL_OUT;
			s->fire_rc += (v172 - s->fire_rc) * g->e_fire_rc;
			const float v178 = (float)(1.0 / (1.0 / R46 + 1.0 / R48)) *
			                   (noise152 * TTL_OUT * (float)(1.0 / R46) + s->fire_rc * (float)(1.0 / R48));
			const float v181 = astable(&s->fire555, v178, g->fire_t_chg, g->fire_t_dis, g->fire_e_chg, g->fire_e_dis,
			                           1.0f, 0, dt, g->inv_dt);
			float u = v171 - 0.7f;
			if (u < 0) u = 0;
			float diff = u - s->fire_vcap;
			if (v181 != 0) {
				if (diff < 0)
					diff *= g->e_fire;
				s->fire_vcap += diff;
				v182 = s->fire_vcap;
			} else {
				if (diff > 0)
					s->fire_vcap = u;
				v182 = 0;
			}
		}
		// ---- sbhoei_mixer_desc: 133_00, 133_02 (VOL1), 133_02, 133_03 (VOL2), 157, 203, 204, 182; rF R91
		float gt = g0;
		float i = b0 * (float)(1.0 / SB_VOL_MIX_R1) + b2 * (float)(1.0 / SB_VOL_MIX_R3);
		if (s->vol[0]) {
			i += b2 * (float)(1.0 / SB_VOL_MIX_R2);
			gt += (float)(1.0 / SB_VOL_MIX_R2);
		}
		if (s->vol[1]) {
			i += b3 * (float)(1.0 / SB_VOL_MIX_R4);
			gt += (float)(1.0 / SB_VOL_MIX_R4);
		}
		const float vm[4] = { vbp[0], vbp[2], vbp[1], v182 };   // (157, 203, 204, 182)
		for (int c = 0; c < 4; c++) {
			s->mix_c[c] += (vm[c] - s->mix_c[c]) * g->e_mix[c];
			i += (vm[c] - s->mix_c[c]) * inv_r[c];
		}
		float v = i / gt;
		s->amp_c += (v - s->amp_c) * g->e_amp;
		v -= s->amp_c;
		out[k] += (int32_t)(v * g->out_gain);
	}
}
