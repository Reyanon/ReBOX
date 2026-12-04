/*  Votrax SC-01 speech synthesizer simulation, ported to C from MAME src/devices/sound/votrax.cpp, votrax.h
    (BSD-3-Clause, copyright-holders: Olivier Galibert). The chip runs on its own master clock ticks (the driver
    converts its CPU's time to ticks); a sample is made every 18 ticks (MAME's stream at clock / 18).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_VOTRAX_H
#define RBX_VOTRAX_H
#include <stdint.h>

typedef struct {
	uint32_t mainclock;
	double sclock, cclock;
	// inputs, outputs
	uint8_t inflection, phone, ar_state, pad0_;
	// unpacked ROM values
	uint8_t rom_duration, rom_vd, rom_cld, rom_fa, rom_fc, rom_va, rom_f1, rom_f2, rom_f2q, rom_f3, rom_closure, rom_pause;
	// interpolated, committed values
	uint8_t cur_fa, cur_fc, cur_va, cur_f1, cur_f2, cur_f2q, cur_f3;
	uint8_t filt_fa, filt_fc, filt_va, filt_f1, filt_f2, filt_f2q, filt_f3;
	// counters
	uint16_t phonetick;
	uint8_t ticks, pitch, closure, update_counter, cur_closure, cur_noise;
	uint16_t noise;
	uint32_t sample_count;
	// histories, filters
	double voice_1[4], voice_2[4], voice_3[4];
	double noise_1[3], noise_2[3], noise_3[2], noise_4[2];
	double vn_1[4], vn_2[4], vn_3[4], vn_4[4], vn_5[2], vn_6[2];
	double f1_a[4], f1_b[4], f2v_a[4], f2v_b[4], f2n_a[2], f2n_b[2], f3_a[4], f3_b[4], f4_a[4], f4_b[4];
	double fx_a[1], fx_b[2], fn_a[3], fn_b[3];
	// the timer (master ticks; -1 = none) and the sample clock
	int64_t timer;
	uint8_t timer_param, pad1_[3];
	uint32_t tick_phase;   // ticks into the current sample period (0..17)
	double out;            // the last sample (MAME's scale: about +-1)
	double acc;            // samples made since votrax_take
	uint32_t acc_n;
} votrax_t;

// rom: the 512-byte phone ROM (sc01.bin, 64-bit little-endian words), kept by the caller
void votrax_init(votrax_t *v, const uint8_t *rom, uint32_t clock);
void votrax_reset(votrax_t *v);
void votrax_write(votrax_t *v, uint8_t data);
void votrax_inflection_w(votrax_t *v, uint8_t data);
void votrax_set_clock(votrax_t *v, uint32_t clock);
static inline int votrax_request(const votrax_t *v) { return v->ar_state; }
// runs n master clock ticks
void votrax_run(votrax_t *v, uint32_t n);
// the mean of the samples made since the last call (the last sample when none)
static inline double votrax_take(votrax_t *v)
{
	const double s = v->acc_n ? v->acc / v->acc_n : v->out;
	v->acc = 0;
	v->acc_n = 0;
	return s;
}

#endif
