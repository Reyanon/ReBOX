/*  Texas Instruments SN76477 (sn76477.h), ported to C from MAME src/devices/sound/sn76477.cpp
    (BSD-3-Clause, copyright-holders: Zsolt Vasvari; thanks-to: Derrick Renaud).
    All formulas were derived by MAME's authors from measurements of a real device.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "sn76477.h"

#include <math.h>
#include <string.h>

#define ONE_SHOT_CAP_VOLTAGE_MIN    (0)
#define ONE_SHOT_CAP_VOLTAGE_MAX    (2.5)
#define ONE_SHOT_CAP_VOLTAGE_RANGE  (ONE_SHOT_CAP_VOLTAGE_MAX - ONE_SHOT_CAP_VOLTAGE_MIN)
#define SLF_CAP_VOLTAGE_MIN         (0.33)
#define SLF_CAP_VOLTAGE_MAX         (2.37)
#define SLF_CAP_VOLTAGE_RANGE       (SLF_CAP_VOLTAGE_MAX - SLF_CAP_VOLTAGE_MIN)
#define VCO_TO_SLF_VOLTAGE_DIFF     (0.35)
#define VCO_CAP_VOLTAGE_MIN         (SLF_CAP_VOLTAGE_MIN)
#define VCO_CAP_VOLTAGE_MAX         (SLF_CAP_VOLTAGE_MAX + VCO_TO_SLF_VOLTAGE_DIFF)
#define VCO_CAP_VOLTAGE_RANGE       (VCO_CAP_VOLTAGE_MAX - VCO_CAP_VOLTAGE_MIN)
#define VCO_DUTY_CYCLE_50           (5.0)
#define VCO_MIN_DUTY_CYCLE          (18)
#define NOISE_MIN_CLOCK_RES         (10e3)
#define NOISE_MAX_CLOCK_RES         (3.3e6)
#define NOISE_CAP_VOLTAGE_MIN       (0)
#define NOISE_CAP_VOLTAGE_MAX       (5.0)
#define NOISE_CAP_VOLTAGE_RANGE     (NOISE_CAP_VOLTAGE_MAX - NOISE_CAP_VOLTAGE_MIN)
#define NOISE_CAP_HIGH_THRESHOLD    (3.35)
#define NOISE_CAP_LOW_THRESHOLD     (0.74)
#define AD_CAP_VOLTAGE_MIN          (0)
#define AD_CAP_VOLTAGE_MAX          (4.44)
#define AD_CAP_VOLTAGE_RANGE        (AD_CAP_VOLTAGE_MAX - AD_CAP_VOLTAGE_MIN)
#define OUT_CENTER_LEVEL_VOLTAGE    (2.57)
#define OUT_HIGH_CLIP_THRESHOLD     (3.51)
#define OUT_LOW_CLIP_THRESHOLD      (0.715)

// gain factors for OUT voltage in 0.1V increments (measured)
static const double out_pos_gain[] = {
	0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.01,
	0.03, 0.11, 0.15, 0.19, 0.21, 0.23, 0.26, 0.29, 0.31, 0.33,
	0.36, 0.38, 0.41, 0.43, 0.46, 0.49, 0.52, 0.54, 0.57, 0.60,
	0.62, 0.65, 0.68, 0.70, 0.73, 0.76, 0.80, 0.82, 0.84, 0.87,
	0.90, 0.93, 0.96, 0.98, 1.00
};
static const double out_neg_gain[] = {
	 0.00,  0.00,  0.00,  0.00,  0.00,  0.00,  0.00,  0.00,  0.00, -0.01,
	-0.02, -0.09, -0.13, -0.15, -0.17, -0.19, -0.22, -0.24, -0.26, -0.28,
	-0.30, -0.32, -0.34, -0.37, -0.39, -0.41, -0.44, -0.46, -0.48, -0.51,
	-0.53, -0.56, -0.58, -0.60, -0.62, -0.65, -0.67, -0.69, -0.72, -0.74,
	-0.76, -0.78, -0.81, -0.84, -0.85
};

static inline double dmax(double a, double b) { return a > b ? a : b; }
static inline double dmin(double a, double b) { return a < b ? a : b; }

void sn76477_init(sn76477_t *s, uint32_t sample_rate)
{
	memset(s, 0, sizeof(*s));
	s->one_shot_res = s->slf_res = s->vco_res = s->noise_clock_res = s->noise_filter_res = SN76477_RES_INF;
	s->attack_res = s->decay_res = s->amplitude_res = s->feedback_res = SN76477_RES_INF;
	s->sample_rate = sample_rate;
}

void sn76477_start(sn76477_t *s, int mixer_a, int mixer_b, int mixer_c, int env1, int env2, int vco_mode, int enable)
{
	memset((uint8_t *)s + SN76477_STATE_OFFSET, 0, SN76477_STATE_SIZE);
	s->enable = (uint32_t)enable;
	s->vco_mode = (uint32_t)vco_mode;
	s->rng = 0;   // intialize_noise
	sn76477_mixer_w(s, mixer_a, mixer_b, mixer_c);
	sn76477_envelope_w(s, env1, env2);
	s->one_shot_cap_voltage = ONE_SHOT_CAP_VOLTAGE_MIN;
	s->slf_cap_voltage = SLF_CAP_VOLTAGE_MIN;
	s->vco_cap_voltage = VCO_CAP_VOLTAGE_MIN;
	s->noise_filter_cap_voltage = NOISE_CAP_VOLTAGE_MIN;
	s->attack_decay_cap_voltage = AD_CAP_VOLTAGE_MIN;
}

void sn76477_enable_w(sn76477_t *s, int state)
{
	if ((uint32_t)state != s->enable) {
		s->enable = (uint32_t)state;
		if (!s->enable) {   // falling edge: the attack phase starts, the one-shot runs regardless of envelope mode
			s->attack_decay_cap_voltage = AD_CAP_VOLTAGE_MIN;
			s->one_shot_running_ff = 1;
		}
	}
}

void sn76477_mixer_w(sn76477_t *s, int a, int b, int c)
{
	s->mixer_mode = (uint32_t)((a & 1) | (b & 1) << 1 | (c & 1) << 2);
}

void sn76477_envelope_w(sn76477_t *s, int env1, int env2)
{
	s->envelope_mode = (uint32_t)((env1 & 1) | (env2 & 1) << 1);
}

void sn76477_vco_w(sn76477_t *s, int state) { s->vco_mode = (uint32_t)state; }

// ---- the hardware's rates (V/sec) ----
static double one_shot_cap_charging_rate(const sn76477_t *s)
{
	if (s->one_shot_res > 0 && s->one_shot_cap > 0)
		return ONE_SHOT_CAP_VOLTAGE_RANGE / (0.8024 * s->one_shot_res * s->one_shot_cap + 0.002079);
	if (s->one_shot_cap > 0)
		return +1e-30;
	if (s->one_shot_res > 0)
		return +1e+30;
	return 0;
}
static double one_shot_cap_discharging_rate(const sn76477_t *s)
{
	if (s->one_shot_res > 0 && s->one_shot_cap > 0)
		return ONE_SHOT_CAP_VOLTAGE_RANGE / (854.7 * s->one_shot_cap + 0.00001795);
	if (s->one_shot_res > 0)
		return +1e+30;
	return 0;
}
static double slf_cap_charging_rate(const sn76477_t *s)
{
	if (s->slf_res > 0 && s->slf_cap > 0)
		return SLF_CAP_VOLTAGE_RANGE / (0.5885 * s->slf_res * s->slf_cap + 0.001300);
	return 0;
}
static double slf_cap_discharging_rate(const sn76477_t *s)
{
	if (s->slf_res > 0 && s->slf_cap > 0)
		return SLF_CAP_VOLTAGE_RANGE / (0.5413 * s->slf_res * s->slf_cap + 0.001343);
	return 0;
}
static double vco_cap_charging_discharging_rate(const sn76477_t *s)
{
	if (s->vco_res > 0 && s->vco_cap > 0)
		return 0.64 * 2 * VCO_CAP_VOLTAGE_RANGE / (s->vco_res * s->vco_cap);
	return 0;
}
static double vco_duty_cycle(const sn76477_t *s)
{
	double ret = 0.5;
	if (s->vco_voltage > 0 && s->pitch_voltage != VCO_DUTY_CYCLE_50) {
		ret = dmax(0.5 * (s->pitch_voltage / s->vco_voltage), VCO_MIN_DUTY_CYCLE / 100.0);
		ret = dmin(ret, 1);
	}
	return ret;
}
static uint32_t noise_gen_freq(const sn76477_t *s)
{
	if (s->noise_clock_res >= NOISE_MIN_CLOCK_RES && s->noise_clock_res <= NOISE_MAX_CLOCK_RES)
		return (uint32_t)(339100000 * pow(s->noise_clock_res, -0.8849));
	return 0;
}
static double noise_filter_cap_charging_rate(const sn76477_t *s)
{
	if (s->noise_filter_res > 0 && s->noise_filter_cap > 0)
		return NOISE_CAP_VOLTAGE_RANGE / (0.1571 * s->noise_filter_res * s->noise_filter_cap + 0.00001430);
	if (s->noise_filter_cap > 0)
		return +1e-30;
	if (s->noise_filter_res > 0)
		return +1e+30;
	return 0;
}
static double noise_filter_cap_discharging_rate(const sn76477_t *s)
{
	if (s->noise_filter_res > 0 && s->noise_filter_cap > 0)
		return NOISE_CAP_VOLTAGE_RANGE / (0.1331 * s->noise_filter_res * s->noise_filter_cap + 0.00001734);
	if (s->noise_filter_cap > 0)
		return +1e-30;
	if (s->noise_filter_res > 0)
		return +1e+30;
	return 0;
}
static double attack_decay_cap_charging_rate(const sn76477_t *s)
{
	if (s->attack_res > 0 && s->attack_decay_cap > 0)
		return AD_CAP_VOLTAGE_RANGE / (s->attack_res * s->attack_decay_cap);
	if (s->attack_decay_cap > 0)
		return +1e-30;
	if (s->attack_res > 0)
		return +1e+30;
	return 0;
}
static double attack_decay_cap_discharging_rate(const sn76477_t *s)
{
	if (s->decay_res > 0 && s->attack_decay_cap > 0)
		return AD_CAP_VOLTAGE_RANGE / (s->decay_res * s->attack_decay_cap);
	if (s->attack_decay_cap > 0)
		return +1e-30;
	if (s->attack_res > 0)   // (MAME tests the attack resistor here)
		return +1e+30;
	return 0;
}
static double center_to_peak_voltage_out(const sn76477_t *s)
{
	if (s->amplitude_res > 0)
		return 3.818 * (s->feedback_res / s->amplitude_res) + 0.03;
	return 0;
}

static inline uint32_t next_real_noise_bit(sn76477_t *s)
{
	uint32_t out = ((s->rng >> 28) & 1) ^ (s->rng & 1);
	if ((s->rng & 0x1000001f) == 0)   // bits 0-4 and 28 all zero: the output forced to 1
		out = 1;
	s->rng = (s->rng >> 1) | (out << 30);
	return out;
}

void sn76477_render(sn76477_t *s, float *out_buf, int n)
{
	const double rate = s->sample_rate;
	const double one_shot_cap_charging_step = one_shot_cap_charging_rate(s) / rate;
	const double one_shot_cap_discharging_step = one_shot_cap_discharging_rate(s) / rate;
	const double slf_cap_charging_step = slf_cap_charging_rate(s) / rate;
	const double slf_cap_discharging_step = slf_cap_discharging_rate(s) / rate;
	const double vco_duty_cycle_multiplier = (1 - vco_duty_cycle(s)) * 2;
	const double vco_cap_charging_step = vco_cap_charging_discharging_rate(s) / vco_duty_cycle_multiplier / rate;
	const double vco_cap_discharging_step = vco_cap_charging_discharging_rate(s) * vco_duty_cycle_multiplier / rate;
	const double noise_filter_cap_charging_step = noise_filter_cap_charging_rate(s) / rate;
	const double noise_filter_cap_discharging_step = noise_filter_cap_discharging_rate(s) / rate;
	const uint32_t noise_freq = noise_gen_freq(s);
	const double attack_decay_cap_charging_step = attack_decay_cap_charging_rate(s) / rate;
	const double attack_decay_cap_discharging_step = attack_decay_cap_discharging_rate(s) / rate;
	const double c2p = center_to_peak_voltage_out(s);

	for (int i = 0; i < n; i++) {
		double vco_cap_voltage_max, voltage_out;
		int attack_decay_cap_charging;

		// the one-shot cap
		if (s->one_shot_running_ff)
			s->one_shot_cap_voltage = dmin(s->one_shot_cap_voltage + one_shot_cap_charging_step, ONE_SHOT_CAP_VOLTAGE_MAX);
		else
			s->one_shot_cap_voltage = dmax(s->one_shot_cap_voltage - one_shot_cap_discharging_step, ONE_SHOT_CAP_VOLTAGE_MIN);
		if (s->one_shot_cap_voltage >= ONE_SHOT_CAP_VOLTAGE_MAX)
			s->one_shot_running_ff = 0;

		// the SLF (super low frequency oscillator)
		if (!s->slf_out_ff)
			s->slf_cap_voltage = dmin(s->slf_cap_voltage + slf_cap_charging_step, SLF_CAP_VOLTAGE_MAX);
		else
			s->slf_cap_voltage = dmax(s->slf_cap_voltage - slf_cap_discharging_step, SLF_CAP_VOLTAGE_MIN);
		if (s->slf_cap_voltage >= SLF_CAP_VOLTAGE_MAX)
			s->slf_out_ff = 1;
		else if (s->slf_cap_voltage <= SLF_CAP_VOLTAGE_MIN)
			s->slf_out_ff = 0;

		// the VCO (voltage controlled oscillator): by the SLF or by the external voltage
		vco_cap_voltage_max = (s->vco_mode ? s->slf_cap_voltage : s->vco_voltage) + VCO_TO_SLF_VOLTAGE_DIFF;
		if (!s->vco_out_ff)
			s->vco_cap_voltage = dmin(s->vco_cap_voltage + vco_cap_charging_step, vco_cap_voltage_max);
		else
			s->vco_cap_voltage = dmax(s->vco_cap_voltage - vco_cap_discharging_step, VCO_CAP_VOLTAGE_MIN);
		if (s->vco_cap_voltage >= vco_cap_voltage_max) {
			if (!s->vco_out_ff)
				s->vco_alt_pos_edge_ff = !s->vco_alt_pos_edge_ff;
			s->vco_out_ff = 1;
		} else if (s->vco_cap_voltage <= VCO_CAP_VOLTAGE_MIN)
			s->vco_out_ff = 0;

		// the noise generator
		while (s->noise_gen_count <= noise_freq) {
			s->noise_gen_count += s->sample_rate;
			s->real_noise_bit_ff = next_real_noise_bit(s);
		}
		s->noise_gen_count -= noise_freq;

		// the noise filter
		if (s->real_noise_bit_ff)
			s->noise_filter_cap_voltage = dmin(s->noise_filter_cap_voltage + noise_filter_cap_charging_step, NOISE_CAP_VOLTAGE_MAX);
		else
			s->noise_filter_cap_voltage = dmax(s->noise_filter_cap_voltage - noise_filter_cap_discharging_step, NOISE_CAP_VOLTAGE_MIN);
		if (s->noise_filter_cap_voltage >= NOISE_CAP_HIGH_THRESHOLD)
			s->filtered_noise_bit_ff = 0;
		else if (s->noise_filter_cap_voltage <= NOISE_CAP_LOW_THRESHOLD)
			s->filtered_noise_bit_ff = 1;

		// the attack / decay phase from the envelope mode
		switch (s->envelope_mode) {
		case 0: attack_decay_cap_charging = (int)s->vco_out_ff; break;              // VCO
		case 1: attack_decay_cap_charging = (int)s->one_shot_running_ff; break;     // one-shot
		case 2: default: attack_decay_cap_charging = 1; break;                       // mixer only
		case 3: attack_decay_cap_charging = s->vco_out_ff && s->vco_alt_pos_edge_ff; break;
		}
		if (attack_decay_cap_charging) {
			if (attack_decay_cap_charging_step > 0)
				s->attack_decay_cap_voltage = dmin(s->attack_decay_cap_voltage + attack_decay_cap_charging_step, AD_CAP_VOLTAGE_MAX);
			else
				s->attack_decay_cap_voltage = AD_CAP_VOLTAGE_MAX;
		} else {
			if (attack_decay_cap_discharging_step > 0)
				s->attack_decay_cap_voltage = dmax(s->attack_decay_cap_voltage - attack_decay_cap_discharging_step, AD_CAP_VOLTAGE_MIN);
			else
				s->attack_decay_cap_voltage = AD_CAP_VOLTAGE_MIN;
		}

		// the output, if enabled and not saturated by the VCO
		if (!s->enable && s->vco_cap_voltage <= VCO_CAP_VOLTAGE_MAX) {
			uint32_t out;
			switch (s->mixer_mode) {
			case 0: out = s->vco_out_ff; break;
			case 1: out = s->slf_out_ff; break;
			case 2: out = s->filtered_noise_bit_ff; break;
			case 3: out = s->vco_out_ff & s->filtered_noise_bit_ff; break;
			case 4: out = s->slf_out_ff & s->filtered_noise_bit_ff; break;
			case 5: out = s->vco_out_ff & s->slf_out_ff & s->filtered_noise_bit_ff; break;
			case 6: out = s->vco_out_ff & s->slf_out_ff; break;
			default: out = 0; break;   // inhibit
			}
			const int gi = (int)(s->attack_decay_cap_voltage * 10);
			if (out) {
				voltage_out = OUT_CENTER_LEVEL_VOLTAGE + c2p * out_pos_gain[gi];
				voltage_out = dmin(voltage_out, OUT_HIGH_CLIP_THRESHOLD);
			} else {
				voltage_out = OUT_CENTER_LEVEL_VOLTAGE + c2p * out_neg_gain[gi];
				voltage_out = dmax(voltage_out, OUT_LOW_CLIP_THRESHOLD);
			}
		} else
			voltage_out = OUT_CENTER_LEVEL_VOLTAGE;

		out_buf[i] = (float)(((voltage_out - OUT_LOW_CLIP_THRESHOLD) / (OUT_CENTER_LEVEL_VOLTAGE - OUT_LOW_CLIP_THRESHOLD)) - 1);
	}
}
