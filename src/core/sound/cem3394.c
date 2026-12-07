/*  Curtis Electromusic CEM3394 synthesizer voice, ported to C from MAME 0.289 src/devices/sound/cem3394.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles, m1macrophage), sound/va_vco.cpp (copyright-holders: m1macrophage),
    sound/va_vcf.cpp (copyright-holders: m1macrophage, Olivier Galibert), sound/va_vca.cpp (m1macrophage) and
    sound/flt_rc.cpp (copyright-holders: Derrick Renaud, Couriersud), all BSD-3-Clause. See cem3394.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "cem3394.h"

#include <math.h>
#include <string.h>

// use 0.25 as the base volume for pulses; sawtooth 27% larger; triangle 27% larger than sawtooth; external = pulse
#define PULSE_VOLUME 0.25
#define SAWTOOTH_VOLUME (PULSE_VOLUME * 1.27f)
#define TRIANGLE_VOLUME (SAWTOOTH_VOLUME * 1.27f)
#define EXTERNAL_VOLUME PULSE_VOLUME

static inline float fpmod1(float x) { return x - floorf(x); }

// ---- the VCF (va_lpf4) ----
static void vcf_recalc_res(cem3394_t *c)
{
	c->alpha0 = 1.0f / (1.0f + c->res * c->G4);
	c->gain_comp_scale = 1.0f + 0.2f * c->res;   // (configure_bass_gain_comp(0.2))
}

static void vcf_recalc_filter(cem3394_t *c)
{
	const float sample_rate = c->rate * 2;
	const float T = 1.0f / sample_rate;
	const float pi = 3.14159265358979323846f;
	const float w = 2 * pi * c->fc;
	float mx = 0.75f * sample_rate / 2.0f;
	if (mx > 16000.0f)
		mx = 16000.0f;
	const float w_max = 2 * pi * mx;
	float g;
	if (w <= w_max)
		g = tanf(w * T / 2);
	else
		g = tanf(w_max * T / 2) / w_max * w;
	const float gp1 = 1 + g;
	const float G = g / gp1;
	const float G2 = G * G;
	c->G4 = G2 * G2;
	vcf_recalc_res(c);
	for (int i = 0; i < 4; i++)
		c->st_alpha[i] = G;
	c->st_beta[0] = G2 * G / gp1;
	c->st_beta[1] = G2 / gp1;
	c->st_beta[2] = G / gp1;
	c->st_beta[3] = 1.0f / gp1;
}

static inline float vcf_sample(cem3394_t *c, float s)
{
	float sigma = 0;
	for (int i = 0; i < 4; i++)
		sigma += c->st_beta[i] * c->st_state[i];
	float x = s;
	// a tiny amount of noise, so the filter can self-oscillate without input
	c->rnd = c->rnd * 1664525u + 1013904223u;
	const float noise = 2 * ((float)c->rnd / 4294967295.0f - 0.5f);
	x += 0.000001f * noise;
	x *= c->gain_comp_scale;
	float u = (x - c->res * sigma) * c->alpha0;
	u = tanhf(u);
	for (int i = 0; i < 4; i++) {
		const float vn = (u - c->st_state[i]) * c->st_alpha[i];
		u = vn + c->st_state[i];
		c->st_state[i] = vn + u;
	}
	return u;
}

// ---- the VCO (va_vco, no sync) ----
static void vco_set_freq(cem3394_t *c, float f)
{
	if (f == c->vco_freq_ctrl)
		return;
	c->vco_freq_ctrl = f;
	c->vco_freq = f;
	c->vco_step = f / c->rate;
}

static void vco_set_pw(cem3394_t *c, float pw)
{
	if (pw == c->vco_pw_ctrl)
		return;
	c->vco_pw_ctrl = pw;
	c->vco_pw = pw;
}

static inline float poly_blep(float step, float phase)
{
	float val = 0;
	if (phase < step) {
		const float t = phase / step;
		val = t - 0.5f * t * t - 0.5f;
	} else if (phase > 1.0f - step) {
		const float t = (phase - 1.0f) / step;
		val = t + 0.5f * t * t + 0.5f;
	}
	return val;
}

static inline float poly_blamp(float step, float phase)
{
	float y = 0.0f;
	if (0.0f <= phase && phase < 2.0f * step) {
		const float x = phase / step;
		const float u = 2.0f - x;
		const float u2 = u * u;
		y -= u * u2 * u2;
		if (phase < step) {
			const float v = 1.0f - x;
			const float v2 = v * v;
			y += 4.0f * v * v2 * v2;
		}
	}
	return y * step / 15.0f;
}

static inline float pulse_wave(const cem3394_t *c, float phase)
{
	float wave = (phase < c->vco_pw) ? 1.0f : -1.0f;
	wave -= c->vco_pw + c->vco_pw - 1.0f;   // (DC compensated)
	return wave;
}

// one sample of the three waveforms
static inline void vco_sample(cem3394_t *c, float *ramp_o, float *pulse_o, float *tri_o)
{
	const float step = c->vco_step;
	const float old_phase = c->phase;
	const float pw = c->vco_pw;
	// the reset (shared by the ramp and the triangle)
	const int reset = old_phase > 1.0f - step;
	{   // ramp: one discontinuity (jump -2)
		float cur = 0, next = 0;
		if (reset) {
			cur += -2.0f * poly_blep(step, old_phase);
			next += -2.0f * poly_blep(step, fpmod1(old_phase + step));
		}
		const float ramp = 2.0f * old_phase - 1.0f + c->ramp_corr + cur;
		c->ramp_corr = next;
		*ramp_o = ramp;
	}
	{   // triangle-derived pulse: reset (+2) and flip (-2)
		const float rp = fpmod1(old_phase + 0.5f * pw);
		const float fp = fpmod1(old_phase + 1.0f - 0.5f * pw);
		float cur = 0, next = 0;
		if (rp > 1.0f - step) {
			cur += 2.0f * poly_blep(step, rp);
			next += 2.0f * poly_blep(step, fpmod1(rp + step));
		}
		if (fp > 1.0f - step) {
			cur += -2.0f * poly_blep(step, fp);
			next += -2.0f * poly_blep(step, fpmod1(fp + step));
		}
		float pulse = pulse_wave(c, rp);
		pulse += c->pulse_corr + cur;
		c->pulse_corr = next;
		*pulse_o = pulse;
	}
	{   // triangle: bottom corner at the reset, top corner half way
		const float tp = fpmod1(old_phase + 0.5f);
		float cur = 0, next = 0;
		if (reset) {
			cur += -1.0f * poly_blamp(step, 1.0f - old_phase);
			next += -1.0f * poly_blamp(step, fpmod1(old_phase + step));
		}
		if (tp > 1.0f - step) {
			cur += 1.0f * poly_blamp(step, 1.0f - tp);
			next += 1.0f * poly_blamp(step, fpmod1(tp + step));
		}
		const float triangle = 1.0f - 2.0f * fabsf(2.0f * old_phase - 1.0f) + c->tri_corr + cur;
		c->tri_corr = next;
		*tri_o = triangle;
	}
	c->phase = fpmod1(c->phase + step);
}

// ---- the chip ----
static double compute_db(double voltage)
{
	if (voltage >= 4.0)
		return 0.0;
	else if (voltage <= 0.0)
		return 90.0;
	else if (voltage >= 2.5)
		return (4.0 - voltage) * (1.0 / 1.5) * 20.0;
	else {
		double temp = 20.0 * pow(2.0, 2.5 - voltage);
		return temp > 90.0 ? 90.0 : temp;
	}
}

static float compute_db_volume(double voltage) { return powf(0.891251f, (float)compute_db(voltage)); }

static void update_osc_mix(cem3394_t *c)
{
	c->g_tri = c->tri ? (float)(TRIANGLE_VOLUME * c->mixer_internal) : 0;
	c->g_ramp = c->saw ? (float)(SAWTOOTH_VOLUME * c->mixer_internal) : 0;
}

void cem3394_init(cem3394_t *c, float rate, double r_vco, double c_vco, double c_vcf, double c_ac)
{
	memset(c, 0, sizeof(*c));
	c->rate = rate;
	c->vco_zero_freq = 1.3 / (5.0 * r_vco * c_vco);
	c->filter_zero_freq = 4.3E-5 / c_vcf;
	c->ac_k = (float)(1.0 - exp(-1 / (11E3 * c_ac) / rate));
	c->vco_freq_cv = c->mod_amount_cv = c->wave_select_cv = c->pulse_width_cv = NAN;
	c->mixer_balance_cv = c->filt_res_cv = c->filt_freq_cv = c->final_gain_cv = NAN;
	c->vco_frequency = 500.0;
	c->filter_frequency = 1300;
	c->vco_freq_ctrl = NAN;
	c->vco_freq = 10.0f;
	c->vco_pw_ctrl = NAN;
	c->vco_pw = 0.5f;
	c->vca_gain = 1.0f;
	c->out_gain = 1.0f;
	c->rnd = 0x12345678u;
	c->alpha0 = 1;
	c->G4 = 1;
	c->gain_comp_scale = 1;
	vcf_recalc_filter(c);   // (device_start: fc 0)
}

void cem3394_reset(cem3394_t *c)
{
	if (c->initialized)
		return;
	cem3394_set_vco_freq_cv(c, 0.0);
	cem3394_set_mod_amount_cv(c, 0.0);
	cem3394_set_wave_select_cv(c, 0.0);
	cem3394_set_pulse_width_cv(c, 0.0);
	cem3394_set_mixer_balance_cv(c, 0.0);
	cem3394_set_filt_res_cv(c, 0.0);
	cem3394_set_filt_freq_cv(c, 0.0);
	cem3394_set_final_gain_cv(c, 0.0);
	c->initialized = 1;
}

void cem3394_set_vco_freq_cv(cem3394_t *c, double cv)
{
	if (cv == c->vco_freq_cv)
		return;
	c->vco_freq_cv = cv;
	c->vco_frequency = c->vco_zero_freq * pow(2.0, -cv * (1.0 / 0.75));
	vco_set_freq(c, (float)c->vco_frequency);
}

void cem3394_set_mod_amount_cv(cem3394_t *c, double cv)
{
	if (cv == c->mod_amount_cv)
		return;
	c->mod_amount_cv = cv;
	if (cv < 0.01)
		c->filter_modulation = 0;
	else if (cv > 3.5)
		c->filter_modulation = 1.98;
	else
		c->filter_modulation = 1.98 * (cv - 0.01) / (3.5 - 0.01);
	c->g_fm = (float)(0.5 * c->filter_modulation);
}

void cem3394_set_wave_select_cv(cem3394_t *c, double cv)
{
	if (cv == c->wave_select_cv)
		return;
	c->wave_select_cv = cv;
	c->tri = (cv >= -0.5 && cv < 1.9);
	c->saw = (cv >= 0.35);
	update_osc_mix(c);
}

void cem3394_set_pulse_width_cv(cem3394_t *c, double cv)
{
	if (cv == c->pulse_width_cv)
		return;
	c->pulse_width_cv = cv;
	double pw = 0.5 * cv;
	c->pulse_width = pw < 0.0 ? 0.0 : pw > 1.0 ? 1.0 : pw;
	vco_set_pw(c, (float)c->pulse_width);
}

void cem3394_set_mixer_balance_cv(cem3394_t *c, double cv)
{
	if (cv == c->mixer_balance_cv)
		return;
	c->mixer_balance_cv = cv;
	if (cv >= 0.0) {
		c->mixer_internal = compute_db_volume(3.55 - cv);
		c->mixer_external = compute_db_volume(3.55 + 0.45 * (cv * 0.25));
	} else {
		c->mixer_internal = compute_db_volume(3.55 - 0.45 * (cv * 0.25));
		c->mixer_external = compute_db_volume(3.55 + cv);
	}
	c->g_pulse = (float)(PULSE_VOLUME * c->mixer_internal);
	update_osc_mix(c);
	c->g_ext = (float)(EXTERNAL_VOLUME * c->mixer_external);
}

void cem3394_set_filt_res_cv(cem3394_t *c, double cv)
{
	if (cv == c->filt_res_cv)
		return;
	c->filt_res_cv = cv;
	c->filter_resonance = cv < 0.0 ? 0.0 : 4.0 * cv / 2.5;
	const float res = (float)c->filter_resonance;
	if (res != c->res) {
		c->res = res;
		vcf_recalc_res(c);
	}
}

void cem3394_set_filt_freq_cv(cem3394_t *c, double cv)
{
	if (cv == c->filt_freq_cv)
		return;
	c->filt_freq_cv = cv;
	c->filter_frequency = c->filter_zero_freq * pow(2.0, -cv * (1.0 / 0.375));
}

void cem3394_set_final_gain_cv(cem3394_t *c, double cv)
{
	if (cv == c->final_gain_cv)
		return;
	c->final_gain_cv = cv;
	c->volume = compute_db_volume(cv);
	c->vca_gain = (float)c->volume;
}

void cem3394_render(cem3394_t *c, int n, const float *ext, float *out, float gain)
{
	const float ff = (float)c->filter_frequency;
	for (int i = 0; i < n; i++) {
		float ramp, pulse, tri;
		vco_sample(c, &ramp, &pulse, &tri);
		const float in = c->g_ramp * ramp + c->g_pulse * pulse + c->g_tri * tri;
		const float fm = c->g_fm * tri;
		// two filter samples: the first between the last input and this one, the second this one
		float y = 0;
		for (int h = 0; h < 2; h++) {
			const float a = h ? in : 0.5f * (c->prev_in + in);
			const float m = h ? fm : 0.5f * (c->prev_fm + fm);
			const float fc = ff + ff * m;
			if (fc != c->fc) {
				c->fc = fc;
				vcf_recalc_filter(c);
			}
			const float e = ext ? ext[i * 2 + h] * c->g_ext : 0.0f;
			y += vcf_sample(c, a + e);
		}
		c->prev_in = in;
		c->prev_fm = fm;
		y *= 0.5f;
		// the AC coupling (high-pass) and the VCA
		const float o = y - c->ac_mem;
		c->ac_mem += (y - c->ac_mem) * c->ac_k;
		out[i] += o * c->vca_gain * c->out_gain * gain;
	}
}
