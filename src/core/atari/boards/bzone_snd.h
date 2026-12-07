/*  Battlezone discrete sound (MAME 0.289 src/mame/atari/bzone_a.cpp, BSD-3-Clause, copyright-holders: Couriersud,
    with the node models of src/devices/sound/disc_*.hxx, BSD-3-Clause, copyright-holders: K.Wilkins, Derrick Renaud)
    and the Red Baron custom sound (src/mame/atari/redbaron.cpp, BSD-3-Clause, copyright-holders: Brad Oliver,
    Nicola Salmoria). Both step once per POKEY sample (the POKEY clock / 28) and add the POKEY's sample in.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_BZONE_SND_H
#define RBX_BZONE_SND_H

#include <stdint.h>

typedef struct {
	int redbaron;
	double rate;
	uint8_t latch;
	// ---- Battlezone ----
	uint32_t lfsr;
	double lfsr_left;
	uint8_t noise, n31, n33, n34;
	double shell_cap, expl_cap, shell_out, expl_out;
	double eng_cv, eng_555_v;
	uint8_t eng_555_out, f4, f5;
	double eng_out, hp_in, hp_out;
	// (the coefficients for this rate)
	double k_sh[3], k_ex[3], k_flt, k_cv_up, k_cv_dn, k_555_up, k_555_dn, k_eng, k_hp;
	// ---- Red Baron ----
	int poly_counter, poly_shift, filter_counter, crash_amp;
	int vol_crash[16];
	int shot_amp, shot_amp_counter, squeal_amp, squeal_amp_counter, squeal_off_counter, squeal_on_counter, squeal_out;
} bz_snd_t;

void bz_snd_reset(bz_snd_t *s, int redbaron, double rate);
void bz_snd_write(bz_snd_t *s, uint8_t data);
// n samples into dst, each with the POKEY's sample pk[i] mixed in
void bz_snd_run(bz_snd_t *s, const int16_t *pk, int16_t *dst, int n);

#endif
