/*  Votrax SC-01 speech synthesizer simulation, ported to C from MAME src/devices/sound/votrax.cpp
    (BSD-3-Clause, copyright-holders: Olivier Galibert). See votrax.cpp for the derivation of the switched-capacitor
    filters (bilinear transform with pre-warping) and the die notes.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "votrax.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

enum { T_COMMIT_PHONE, T_END_OF_PHONE };

// the glottal wave: middle value at 0, top at 1 (see votrax.cpp)
static const double s_glottal_wave[9] = { 0, -4 / 7.0, 7 / 7.0, 6 / 7.0, 5 / 7.0, 4 / 7.0, 3 / 7.0, 2 / 7.0, 1 / 7.0 };

static const uint8_t *s_rom;   // (set by votrax_init for each game)

static inline uint64_t rom_word(int i)
{
	uint64_t v = 0;
	for (int b = 7; b >= 0; b--)
		v = (v << 8) | s_rom[i * 8 + b];
	return v;
}
static inline uint8_t bit(uint64_t v, int n) { return (uint8_t)((v >> n) & 1); }
static inline uint8_t bs4(uint64_t v, int a, int b, int c, int d)
{
	return (uint8_t)(bit(v, a) << 3 | bit(v, b) << 2 | bit(v, c) << 1 | bit(v, d));
}

static double bits_to_caps(uint32_t value, const double *caps, int n)
{
	double total = 0;
	for (int i = 0; i < n; i++) {
		if (value & 1)
			total += caps[i];
		value >>= 1;
	}
	return total;
}

#define SHIFT_HIST(val, h) do { for (int i_ = (int)(sizeof(h) / sizeof(h[0])) - 1; i_ > 0; i_--) h[i_] = h[i_ - 1]; \
	h[0] = (val); } while (0)

// a filter: 'a' applied to x (inputs), 'b' to y (outputs)
static inline double apply_filter(const double *x, const double *y, const double *a, int na, const double *b, int nb)
{
	double total = 0;
	for (int i = 0; i < na; i++)
		total += x[i] * a[i];
	for (int i = 1; i < nb; i++)
		total -= y[i - 1] * b[i];
	return total / b[0];
}

static void build_standard_filter(const votrax_t *v, double *a, double *b, double c1t, double c1b, double c2t,
                                  double c2b, double c3, double c4)
{
	const double k0 = c1t / (v->cclock * c1b);
	const double k1 = c4 * c2t / (v->cclock * c1b * c3);
	const double k2 = c4 * c2b / (v->cclock * v->cclock * c1b * c3);
	const double fpeak = sqrt(fabs(k0 * k1 - k2)) / (2 * M_PI * k2);
	const double zc = 2 * M_PI * fpeak / tan(M_PI * fpeak / v->sclock);
	const double m0 = zc * k0, m1 = zc * k1, m2 = zc * zc * k2;
	a[0] = 1 + m0;
	a[1] = 3 + m0;
	a[2] = 3 - m0;
	a[3] = 1 - m0;
	b[0] = 1 + m1 + m2;
	b[1] = 3 + m1 - m2;
	b[2] = 3 - m1 - m2;
	b[3] = 1 - m1 + m2;
}

static void build_lowpass_filter(const votrax_t *v, double *a, double *b, double c1t, double c1b)
{
	// (the caps put the cutoff at about 150 Hz; recordings want it at about 4 kHz)
	const double k = c1b / (v->cclock * c1t) * (150.0 / 4000.0);
	const double fpeak = 1 / (2 * M_PI * k);
	const double zc = 2 * M_PI * fpeak / tan(M_PI * fpeak / v->sclock);
	const double m = zc * k;
	a[0] = 1;
	b[0] = 1 + m;
	b[1] = 1 - m;
}

static void build_noise_shaper_filter(const votrax_t *v, double *a, double *b, double c1, double c2t, double c2b,
                                      double c3, double c4)
{
	const double k0 = c2t * c3 * c2b / c4;
	const double k1 = c2t * (v->cclock * c2b);
	const double k2 = c1 * c2t * c3 / (v->cclock * c4);
	const double fpeak = sqrt(1 / k2) / (2 * M_PI);
	const double zc = 2 * M_PI * fpeak / tan(M_PI * fpeak / v->sclock);
	const double m0 = zc * k0, m1 = zc * k1, m2 = zc * zc * k2;
	a[0] = m0;
	a[1] = 0;
	a[2] = -m0;
	b[0] = 1 + m1 + m2;
	b[1] = 2 - 2 * m2;
	b[2] = 1 - m1 + m2;
}

static void build_injection_filter(const votrax_t *v, double *a, double *b, double c1b, double c2t, double c2b,
                                   double c3, double c4)
{
	(void)c4;
	const double k0 = v->cclock * c2t;
	const double k1 = v->cclock * (c1b * c3 / c2t - c2t);
	const double k2 = c2b;
	const double zc = 2 * v->sclock;   // (no pre-warping)
	const double m = zc * k2;
	a[0] = k0 + m;
	a[1] = k0 - m;
	b[0] = k1 + m;
	b[1] = k1 - m;
}

static void filters_commit(votrax_t *v, int force)
{
	static const double f1c[4] = { 2546, 4973, 9861, 19724 };
	static const double f2qc[4] = { 1390, 2965, 5875, 11297 };
	static const double f2c[5] = { 833, 1663, 3164, 6327, 12654 };
	static const double f3c[4] = { 2226, 4485, 9056, 18111 };
	v->filt_fa = v->cur_fa >> 4;
	v->filt_fc = v->cur_fc >> 4;
	v->filt_va = v->cur_va >> 4;
	if (force || v->filt_f1 != v->cur_f1 >> 4) {
		v->filt_f1 = v->cur_f1 >> 4;
		build_standard_filter(v, v->f1_a, v->f1_b, 11247, 11797, 949, 52067, 2280 + bits_to_caps(v->filt_f1, f1c, 4),
		                      166272);
	}
	if (force || v->filt_f2 != v->cur_f2 >> 3 || v->filt_f2q != v->cur_f2q >> 4) {
		v->filt_f2 = v->cur_f2 >> 3;
		v->filt_f2q = v->cur_f2q >> 4;
		build_standard_filter(v, v->f2v_a, v->f2v_b, 24840, 29154, 829 + bits_to_caps(v->filt_f2q, f2qc, 4), 38180,
		                      2352 + bits_to_caps(v->filt_f2, f2c, 5), 34270);
		build_injection_filter(v, v->f2n_a, v->f2n_b, 29154, 829 + bits_to_caps(v->filt_f2q, f2qc, 4), 38180,
		                       2352 + bits_to_caps(v->filt_f2, f2c, 5), 34270);
	}
	if (force || v->filt_f3 != v->cur_f3 >> 4) {
		v->filt_f3 = v->cur_f3 >> 4;
		build_standard_filter(v, v->f3_a, v->f3_b, 0, 17594, 868, 18828, 8480 + bits_to_caps(v->filt_f3, f3c, 4), 50019);
	}
	if (force) {
		build_standard_filter(v, v->f4_a, v->f4_b, 0, 28810, 1165, 21457, 8558, 7289);
		build_lowpass_filter(v, v->fx_a, v->fx_b, 1122, 23131);
		build_noise_shaper_filter(v, v->fn_a, v->fn_b, 15500, 14854, 8450, 9523, 14083);
	}
}

static void phone_commit(votrax_t *v)
{
	// only these two counters are reset on a phone change, the rest is free-running
	v->phonetick = 0;
	v->ticks = 0;
	for (int i = 0; i < 64; i++) {
		const uint64_t val = rom_word(i);
		if (v->phone != ((val >> 56) & 0x3f))
			continue;
		v->rom_f1 = bs4(val, 0, 7, 14, 21);
		v->rom_va = bs4(val, 1, 8, 15, 22);
		v->rom_f2 = bs4(val, 2, 9, 16, 23);
		v->rom_fc = bs4(val, 3, 10, 17, 24);
		v->rom_f2q = bs4(val, 4, 11, 18, 25);
		v->rom_f3 = bs4(val, 5, 12, 19, 26);
		v->rom_fa = bs4(val, 6, 13, 20, 27);
		// (inverted bit orders: a prototype miswiring compensated in the ROM)
		v->rom_cld = bs4(val, 34, 32, 30, 28);
		v->rom_vd = bs4(val, 35, 33, 31, 29);
		v->rom_closure = bit(val, 36);
		const uint64_t nv = ~val;
		v->rom_duration = (uint8_t)(bit(nv, 37) << 6 | bit(nv, 38) << 5 | bit(nv, 39) << 4 | bit(nv, 40) << 3 |
		                            bit(nv, 41) << 2 | bit(nv, 42) << 1 | bit(nv, 43));
		v->rom_pause = (v->phone == 0x03) || (v->phone == 0x3e);   // (hard-wired on the die)
		if (v->rom_cld == 0)
			v->cur_closure = v->rom_closure;
		return;
	}
}

static inline void interpolate(uint8_t *reg, uint8_t target)
{
	*reg = (uint8_t)(*reg - (*reg >> 3) + (target << 1));
}

static void chip_update(votrax_t *v)
{
	// the phone tick counter, stopped when the ticks reach 16
	if (v->ticks != 0x10) {
		v->phonetick++;
		if (v->phonetick == ((v->rom_duration << 2) | 1)) {
			v->phonetick = 0;
			v->ticks++;
			if (v->ticks == v->rom_cld)
				v->cur_closure = v->rom_closure;
		}
	}
	// the 625 Hz and 208 Hz update timings
	v->update_counter++;
	if (v->update_counter == 0x30)
		v->update_counter = 0;
	const int tick_625 = !(v->update_counter & 0xf);
	const int tick_208 = v->update_counter == 0x28;
	// (die bug: fc updated here instead of va; formants frozen on a pause unless both volumes are zero)
	if (tick_208 && (!v->rom_pause || !(v->filt_fa || v->filt_va))) {
		interpolate(&v->cur_fc, v->rom_fc);
		interpolate(&v->cur_f1, v->rom_f1);
		interpolate(&v->cur_f2, v->rom_f2);
		interpolate(&v->cur_f2q, v->rom_f2q);
		interpolate(&v->cur_f3, v->rom_f3);
	}
	if (tick_625) {
		if (v->ticks >= v->rom_vd)
			interpolate(&v->cur_fa, v->rom_fa);
		if (v->ticks >= v->rom_cld)
			interpolate(&v->cur_va, v->rom_va);
	}
	// the closure counter
	if (!v->cur_closure && (v->filt_fa || v->filt_va))
		v->closure = 0;
	else if (v->closure != 7 << 2)
		v->closure++;
	// the pitch counter
	v->pitch = (uint8_t)((v->pitch + 1) & 0xff);
	if (v->pitch == ((0xe0 ^ (v->inflection << 5) ^ (v->filt_f1 << 1)) + 2))
		v->pitch = 0;
	if ((v->pitch & 0xf9) == 0x08)
		filters_commit(v, 0);
	// the noise shift register: 15 bits, an nxor of the last two bits
	const int inp = v->cur_noise && (v->noise != 0x7fff);
	v->noise = (uint16_t)(((v->noise << 1) & 0x7ffe) | inp);
	v->cur_noise = !(((v->noise >> 14) ^ (v->noise >> 13)) & 1);
}

static double analog_calc(votrax_t *v)
{
	// voice: the pitch wave, the initial amplifier, f1, f2 (voice half)
	double vv = v->pitch >= (9 << 3) ? 0 : s_glottal_wave[v->pitch >> 3];
	vv = vv * v->filt_va / 15.0;
	SHIFT_HIST(vv, v->voice_1);
	vv = apply_filter(v->voice_1, v->voice_2, v->f1_a, 4, v->f1_b, 4);
	SHIFT_HIST(vv, v->voice_2);
	vv = apply_filter(v->voice_2, v->voice_3, v->f2v_a, 4, v->f2v_b, 4);
	SHIFT_HIST(vv, v->voice_3);
	// noise: the noise pitch, the shaper, the f2 noise input and its half of f2
	double n = 1e4 * ((v->pitch & 0x40 ? v->cur_noise : 0) ? 1 : -1);
	n = n * v->filt_fa / 15.0;
	SHIFT_HIST(n, v->noise_1);
	n = apply_filter(v->noise_1, v->noise_2, v->fn_a, 3, v->fn_b, 3);
	SHIFT_HIST(n, v->noise_2);
	double n2 = n * v->filt_fc / 15.0;
	SHIFT_HIST(n2, v->noise_3);
	n2 = apply_filter(v->noise_3, v->noise_4, v->f2n_a, 2, v->f2n_b, 2);
	SHIFT_HIST(n2, v->noise_4);
	// mixed: f3, the second noise insertion, f4, the closure, the final filter
	double vn = vv + n2;
	SHIFT_HIST(vn, v->vn_1);
	vn = apply_filter(v->vn_1, v->vn_2, v->f3_a, 4, v->f3_b, 4);
	SHIFT_HIST(vn, v->vn_2);
	vn += n * (5 + (15 ^ v->filt_fc)) / 20.0;
	SHIFT_HIST(vn, v->vn_3);
	vn = apply_filter(v->vn_3, v->vn_4, v->f4_a, 4, v->f4_b, 4);
	SHIFT_HIST(vn, v->vn_4);
	vn = vn * (7 ^ (v->closure >> 2)) / 7.0;
	SHIFT_HIST(vn, v->vn_5);
	vn = apply_filter(v->vn_5, v->vn_6, v->fx_a, 1, v->fx_b, 2);
	SHIFT_HIST(vn, v->vn_6);
	// (ReBOX: the f2 noise injection filter is unstable for a low f2 with a high f2q (the "M" phone after a noise
	// phone): the histories grow without bound, to NaN in MAME, whose output then drops out with clicks. Here they are
	// cleared once the level is far out of range: silence until the next phone, without the clipped roar)
	if (!(fabs(vn) < 1e3)) {
		memset(v->voice_1, 0, (char *)(v->vn_6 + 2) - (char *)v->voice_1);
		return 0;
	}
	return vn * 0.35;
}

static void set_clocks(votrax_t *v, uint32_t clock)
{
	v->mainclock = clock;
	v->sclock = clock / 18.0;
	v->cclock = clock / 36.0;
}

void votrax_init(votrax_t *v, const uint8_t *rom, uint32_t clock)
{
	s_rom = rom;
	memset(v, 0, sizeof(*v));
	set_clocks(v, clock);
	v->ar_state = 1;
	v->timer = -1;
}

void votrax_reset(votrax_t *v)
{
	// (no reset in the chip, its initial state random: something sane)
	v->phone = 0x3f;
	v->inflection = 0;
	v->ar_state = 1;
	v->sample_count = 0;
	phone_commit(v);
	v->cur_fa = v->cur_fc = v->cur_va = 0;
	v->cur_f1 = v->cur_f2 = v->cur_f2q = v->cur_f3 = 0;
	filters_commit(v, 1);
	v->pitch = 0;
	v->closure = 0;
	v->update_counter = 0;
	v->cur_closure = 1;
	v->noise = 0;
	v->cur_noise = 0;
	memset(v->voice_1, 0, sizeof(v->voice_1));
	memset(v->voice_2, 0, sizeof(v->voice_2));
	memset(v->voice_3, 0, sizeof(v->voice_3));
	memset(v->noise_1, 0, sizeof(v->noise_1));
	memset(v->noise_2, 0, sizeof(v->noise_2));
	memset(v->noise_3, 0, sizeof(v->noise_3));
	memset(v->noise_4, 0, sizeof(v->noise_4));
	memset(v->vn_1, 0, sizeof(v->vn_1));
	memset(v->vn_2, 0, sizeof(v->vn_2));
	memset(v->vn_3, 0, sizeof(v->vn_3));
	memset(v->vn_4, 0, sizeof(v->vn_4));
	memset(v->vn_5, 0, sizeof(v->vn_5));
	memset(v->vn_6, 0, sizeof(v->vn_6));
}

void votrax_write(votrax_t *v, uint8_t data)
{
	v->phone = data & 0x3f;
	v->ar_state = 0;
	// a commit / ar reset 72 ticks later, unless one is already on the way (it overrides an end-of-phone timeout)
	if (v->timer < 0 || v->timer_param != T_COMMIT_PHONE) {
		v->timer = 72;
		v->timer_param = T_COMMIT_PHONE;
	}
}

void votrax_inflection_w(votrax_t *v, uint8_t data)
{
	v->inflection = data & 3;
}

void votrax_set_clock(votrax_t *v, uint32_t clock)
{
	if (clock == v->mainclock)
		return;
	set_clocks(v, clock);   // (the timer keeps its ticks; the stream's rate follows the clock)
	filters_commit(v, 1);
}

static void phone_tick(votrax_t *v)
{
	if (v->timer_param == T_COMMIT_PHONE) {
		phone_commit(v);
		v->timer = 16 * (v->rom_duration * 4 + 1) * 4 * 9 + 2;
		v->timer_param = T_END_OF_PHONE;
	} else {
		v->ar_state = 1;
		v->timer = -1;
	}
}

void votrax_run(votrax_t *v, uint32_t n)
{
	while (n) {
		uint32_t step = 18 - v->tick_phase;
		if (v->timer >= 0 && (uint64_t)v->timer < step)
			step = (uint32_t)v->timer;
		if (step > n)
			step = n;
		n -= step;
		v->tick_phase += step;
		if (v->timer >= 0) {
			v->timer -= step;
			if (v->timer == 0)
				phone_tick(v);
		}
		if (v->tick_phase == 18) {
			v->tick_phase = 0;
			if (++v->sample_count & 1)
				chip_update(v);
			v->out = analog_calc(v);
			v->acc += v->out;
			v->acc_n++;
		}
	}
}
