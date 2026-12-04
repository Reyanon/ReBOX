/*  Texas Instruments SN76477 Complex Sound Generator, ported to C from MAME src/devices/sound/sn76477.cpp
    (BSD-3-Clause, copyright-holders: Zsolt Vasvari; thanks-to: Derrick Renaud).
    The measured-formula model as MAME: one-shot, SLF, VCO, the noise generator and its filter, the attack / decay cap
    and the output stage, one sample at a time at the chip's sample rate (MAME: the machine's, 48 kHz).
    The pins are fixed by the board's configuration (the set_* calls of a MAME machine config: the fields below before
    sn76477_start); the logic inputs change at run time through the *_w calls. The external cap voltages and the
    external noise clock are not ported (no board here uses them).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SN76477_H
#define RBX_SN76477_H

#include <stddef.h>
#include <stdint.h>

#define SN76477_RES_INF (-1.0)   // (MAME RES_INF: an unconnected resistor pin)

typedef struct {
	// configuration (MAME set_noise_params, set_decay_res, ...: resistors in ohms, caps in farads, voltages)
	double one_shot_res, one_shot_cap;
	double slf_res, slf_cap;
	double vco_voltage, vco_res, vco_cap, pitch_voltage;
	double noise_clock_res, noise_filter_res, noise_filter_cap;
	double attack_res, decay_res, attack_decay_cap;
	double amplitude_res, feedback_res;
	uint32_t sample_rate;
	// state (saved: from here up to the end)
	uint32_t enable, envelope_mode, vco_mode, mixer_mode;
	uint32_t one_shot_running_ff, slf_out_ff, vco_out_ff, vco_alt_pos_edge_ff;
	uint32_t real_noise_bit_ff, filtered_noise_bit_ff, noise_gen_count, rng;
	double one_shot_cap_voltage, slf_cap_voltage, vco_cap_voltage, noise_filter_cap_voltage, attack_decay_cap_voltage;
} sn76477_t;

#define SN76477_STATE_OFFSET offsetof(sn76477_t, enable)
#define SN76477_STATE_SIZE (sizeof(sn76477_t) - SN76477_STATE_OFFSET)

// the constructor's values (every resistor unconnected, every cap and voltage 0)
void sn76477_init(sn76477_t *s, uint32_t sample_rate);
// MAME device_start with the configuration's logic pins (set_mixer_params, set_envelope_params, set_vco_mode, set_enable)
void sn76477_start(sn76477_t *s, int mixer_a, int mixer_b, int mixer_c, int env1, int env2, int vco_mode, int enable);
// the /ENABLE pin (a falling edge starts the attack and the one-shot); render up to now before calling
void sn76477_enable_w(sn76477_t *s, int state);
void sn76477_mixer_w(sn76477_t *s, int a, int b, int c);
void sn76477_envelope_w(sn76477_t *s, int env1, int env2);
void sn76477_vco_w(sn76477_t *s, int state);
// n samples into out (MAME's stream values: -1 .. 1, 0 = the output's centre level)
void sn76477_render(sn76477_t *s, float *out, int n);

#endif
