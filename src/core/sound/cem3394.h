/*  Curtis Electromusic CEM3394 synthesizer voice, ported to C from MAME 0.289 src/devices/sound/cem3394.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles, m1macrophage) with the virtual analog parts it is built from:
    sound/va_vco.cpp (PolyBLEP / PolyBLAMP oscillator), sound/va_vcf.cpp (4-pole ladder low-pass, copyright-holders:
    m1macrophage, Olivier Galibert), sound/va_vca.cpp and sound/flt_rc.cpp (the AC-coupling high-pass; copyright-
    holders: Derrick Renaud, Couriersud), all BSD-3-Clause.
    The voice renders at the output rate (the VCO's rate, MAME's 48 kHz); the filter runs at twice that (MAME's 96 kHz
    VCF stream), its input held / interpolated across the two half samples, its output averaged back. The external input
    (the noise source of the Bally/Sente 6VB board) comes in at the filter's rate.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_CEM3394_H
#define RBX_CEM3394_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	// configuration
	float rate;                 // output rate (Hz); the filter runs at twice this
	double vco_zero_freq, filter_zero_freq;
	float ac_k;                 // the AC-coupling high-pass's k at the output rate
	// raw control voltages (NaN until first set)
	double vco_freq_cv, mod_amount_cv, wave_select_cv, pulse_width_cv, mixer_balance_cv, filt_res_cv, filt_freq_cv,
	       final_gain_cv;
	// parameters derived from the control voltages
	int tri, saw;
	double vco_frequency, pulse_width, volume, mixer_internal, mixer_external, filter_frequency, filter_modulation,
	       filter_resonance;
	// route gains (MAME's set_route_gain)
	float g_ramp, g_pulse, g_tri, g_fm, g_ext;
	// the VCO (va_vco: pulse from the triangle, DC compensated)
	float vco_freq_ctrl, vco_freq, vco_step, vco_pw_ctrl, vco_pw, phase, ramp_corr, pulse_corr, tri_corr;
	// the VCF (va_lpf4: drive 1, bass gain compensation 0.2)
	float fc, res, alpha0, G4, gain_comp_scale;
	float st_alpha[4], st_beta[4], st_state[4];
	float prev_in, prev_fm;
	// the AC coupling and the VCA
	float ac_mem;
	float vca_gain;             // (= volume)
	float out_gain;             // (the device's output gain: the 6VB board's audio enable)
	uint32_t rnd;               // (the filter's tiny noise: MAME's machine().rand())
	int initialized;
} cem3394_t;

// r_vco, c_vco, c_vcf, c_ac: the external parts (datasheet defaults 270k, 2n, 33n, 4.7u)
void cem3394_init(cem3394_t *c, float rate, double r_vco, double c_vco, double c_vcf, double c_ac);
void cem3394_reset(cem3394_t *c);   // (MAME's device_reset: the control voltages set to 0 once)

void cem3394_set_vco_freq_cv(cem3394_t *c, double cv);
void cem3394_set_mod_amount_cv(cem3394_t *c, double cv);
void cem3394_set_wave_select_cv(cem3394_t *c, double cv);
void cem3394_set_pulse_width_cv(cem3394_t *c, double cv);
void cem3394_set_mixer_balance_cv(cem3394_t *c, double cv);
void cem3394_set_filt_res_cv(cem3394_t *c, double cv);
void cem3394_set_filt_freq_cv(cem3394_t *c, double cv);
void cem3394_set_final_gain_cv(cem3394_t *c, double cv);

static inline double cem3394_vco_freq(const cem3394_t *c) { return c->vco_frequency; }
static inline double cem3394_filt_res(const cem3394_t *c) { return c->filter_resonance; }
static inline double cem3394_filt_freq(const cem3394_t *c) { return c->filter_frequency; }
static inline double cem3394_final_gain(const cem3394_t *c) { return c->volume; }

// render n output samples, added to out[] (scaled by gain); ext: 2n external input samples at the filter's rate
// (NULL: none)
void cem3394_render(cem3394_t *c, int n, const float *ext, float *out, float gain);

#ifdef __cplusplus
}
#endif

#endif
