/*  Phoenix and Pleiads sound. Ported from MAME 0.289:
      src/mame/phoenix/phoenix_a.cpp (BSD-3-Clause, copyright-holders: Juergen Buchmueller, Derrick Renaud): the
        custom noise circuit and the discrete network phoenix_discrete;
      src/mame/phoenix/pleiads.cpp (GPL-2.0+, copyright-holders: Juergen Buchmueller): the Pleiads custom sound;
      the discrete nodes it uses from src/devices/sound/disc_wav.hxx, disc_flt.hxx, disc_dev.hxx, disc_mth.hxx,
        disc_inp.hxx (BSD-3-Clause, copyright-holders: K.Wilkins, Derrick Renaud): DSS_NOTE, DST_RCDISC4,
        DST_RCFILTER, DSD_555_ASTBL, DST_SWITCH, DST_GAIN, DST_TRANSFORM, DST_COMP_ADDER, DST_MIXER.
    The custom streams run at MAME's machine sample rate (48 kHz), the discrete network at its 120 kHz (averaged down
    to 48 kHz), the TMS36XX at clock x 64 (linearly interpolated). Route gains as MAME: Phoenix tms 0.5, custom 0.4,
    discrete 0.6; Pleiads tms 0.75, custom 0.40.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "phoenix_a.h"
#include "../../rbx.h"
#include "../../sound/tms36xx.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define VMIN 0
#define VMAX 32767
#define DISC_RATE 120000
#define TTL1 3.4            // (DEFAULT_TTL_V_LOGIC_1)

static int s_pleiads;
static uint32_t s_poly18[1u << (18 - 5)];
static tms36xx_t s_tms;

typedef struct { int counter, level; } c_state;
typedef struct { int counter, output, max_freq; } pl_t_state;
typedef struct { int counter, level; double charge_time, discharge_time; } pl_c_state;

typedef struct {   // DSD_555_ASTBL
	double cap_voltage, last_r1, last_r2, last_c;
	double t_rc_bleed, t_rc_charge, t_rc_discharge, exp_bleed, exp_charge, exp_discharge;
	double out;
	int flip_flop;
} d555;

typedef struct { int count1, count2; double out; } dnote;

static struct snd_state {
	// Phoenix custom
	c_state c24, c25;
	int n_counter, n_polyoffs, n_polybit, n_lowpass_counter, n_lowpass_polybit;
	uint8_t latch_a;
	// Phoenix discrete: inputs and node state
	double in_e1_data, in_e1_freq, in_e1_filt, in_e2_data, in_e2_freq;
	double rcdisc4_vc1, rc25, rc37, mix90_cap[4], mix90_amp;
	d555 n21, n33, n34, n39;
	dnote n22, n40;
	// Pleiads custom
	int pl_latch_a, pl_latch_b, pl_latch_c, pl_polybit;
	pl_t_state tone1, tone2, tone3, tone4;
	pl_c_state pa5, pa6, pb4, pc4, pc5;
	int pn_counter, pn_polyoffs, pn_freq;
	int pa5_resistor, pc5_resistor, polybit_resistor, opamp_resistor;
	// resampling
	uint64_t tms_pos;              // (16.16 position in TMS samples)
	int16_t tms_prev, tms_cur;
	uint32_t disc_frac;
	int state_end;
} s;

static double s_dt;   // (the discrete sample time)

// ======================================================================== Phoenix custom (phoenix_a.cpp)
#define C24 6.8e-6
#define R49 1000
#define R51 330
#define R52 20000
#define C25 6.8e-6
#define R50 1000
#define R53 330
#define R54 47000

static int update_c24(int samplerate)
{
	if (s.latch_a & 0x40) {
		if (s.c24.level > VMIN) {
			s.c24.counter -= (int)((s.c24.level - VMIN) / (R52 * C24));
			if (s.c24.counter <= 0) {
				const int n = -s.c24.counter / samplerate + 1;
				s.c24.counter += n * samplerate;
				if ((s.c24.level -= n) < VMIN)
					s.c24.level = VMIN;
			}
		}
	} else if (s.c24.level < VMAX) {
		s.c24.counter -= (int)((VMAX - s.c24.level) / ((R51 + R49) * C24));
		if (s.c24.counter <= 0) {
			const int n = -s.c24.counter / samplerate + 1;
			s.c24.counter += n * samplerate;
			if ((s.c24.level += n) > VMAX)
				s.c24.level = VMAX;
		}
	}
	return VMAX - s.c24.level;
}

static int update_c25(int samplerate)
{
	if (s.latch_a & 0x80) {
		if (s.c25.level < VMAX) {
			s.c25.counter -= (int)((VMAX - s.c25.level) / ((R50 + R53) * C25));
			if (s.c25.counter <= 0) {
				const int n = -s.c25.counter / samplerate + 1;
				s.c25.counter += n * samplerate;
				if ((s.c25.level += n) > VMAX)
					s.c25.level = VMAX;
			}
		}
	} else if (s.c25.level > VMIN) {
		s.c25.counter -= (int)((s.c25.level - VMIN) / (R54 * C25));
		if (s.c25.counter <= 0) {
			const int n = -s.c25.counter / samplerate + 1;
			s.c25.counter += n * samplerate;
			if ((s.c25.level -= n) < VMIN)
				s.c25.level = VMIN;
		}
	}
	return s.c25.level;
}

static int phx_noise(int samplerate)
{
	const int vc24 = update_c24(samplerate), vc25 = update_c25(samplerate);
	int sum = 0, level;
	if (vc24 < vc25)
		level = vc24 + (vc25 - vc24) / 2;
	else
		level = vc25 + (vc24 - vc25) / 2;
	const int frequency = 588 + 6325 * level / 32768;
	s.n_counter -= frequency;
	if (s.n_counter <= 0) {
		const int n = (-s.n_counter / samplerate) + 1;
		s.n_counter += n * samplerate;
		s.n_polyoffs = (s.n_polyoffs + n) & 0x3ffff;
		s.n_polybit = (s_poly18[s.n_polyoffs >> 5] >> (s.n_polyoffs & 31)) & 1;
	}
	if (!s.n_polybit)
		sum += vc24;
	s.n_lowpass_counter -= 400;   // (a 400 Hz crude low pass filter: a guess)
	if (s.n_lowpass_counter <= 0) {
		s.n_lowpass_counter += samplerate;
		s.n_lowpass_polybit = s.n_polybit;
	}
	if (!s.n_lowpass_polybit)
		sum += vc25;
	return sum;
}

// ======================================================================== discrete nodes
#define RC_CHARGE_EXP(rc) (1.0 - exp(-s_dt / (rc)))
#define RC_CHARGE_EXP_DT(rc, dt) (1.0 - exp(-(dt) / (rc)))
#define RES_2_PARALLEL(r1, r2) (((r1) * (r2)) / ((r1) + (r2)))
#define DEFAULT_555_BLEED_R 10e6

// DSD_555_ASTBL (v_pos 5, v_charge 5, no fast charge diode); out_type: 0 = DISC_555_OUT_COUNT_F_X, 1 = ENERGY
typedef struct { int out_type, rc_nodes, use_ctrlv; double v_out_high; } d555_cfg;

static void d555_consts(d555 *n, double r1, double r2, double c)
{
	n->t_rc_bleed = DEFAULT_555_BLEED_R * c;
	n->t_rc_charge = (r1 + r2) * c;
	n->t_rc_discharge = r2 * c;
	n->exp_bleed = RC_CHARGE_EXP(n->t_rc_bleed);
	n->exp_charge = RC_CHARGE_EXP(n->t_rc_charge);
	n->exp_discharge = RC_CHARGE_EXP(n->t_rc_discharge);
}

static void d555_step(d555 *n, const d555_cfg *cfg, double r1, double r2, double c, double ctrlv)
{
	int count_f = 0, count_r = 0, flip_flop = n->flip_flop, update_exponent = 0;
	double dt, x_time = 0, v_cap = n->cap_voltage, v_cap_next = 0, exponent = 0, v_out = 0;
	double threshold = 5.0 * 2.0 / 3.0, trigger = 5.0 / 3.0;
	const double v_charge = 5.0;
	if (cfg->use_ctrlv) {
		if (ctrlv < .25)   // (the circuit would oscillate way out of range: ignored)
			return;
		threshold = ctrlv;
		trigger = ctrlv / 2.0;
		if (v_cap >= threshold) {
			flip_flop = 0;
			count_f++;
		} else if (v_cap <= trigger) {
			flip_flop = 1;
			count_r++;
		}
	}
	dt = s_dt;
	if (c == 0) {
		flip_flop = 1;
		v_cap_next = v_charge;
		v_cap = v_charge;
		n->cap_voltage = 0;
	} else {
		if (cfg->rc_nodes && (r1 != n->last_r1 || c != n->last_c || r2 != n->last_r2)) {
			d555_consts(n, r1, r2, c);
			n->last_r1 = r1;
			n->last_r2 = r2;
			n->last_c = c;
		}
		do {
			if (flip_flop) {
				if (r1 == 0) {
					exponent = update_exponent ? RC_CHARGE_EXP_DT(n->t_rc_bleed, dt) : n->exp_bleed;
					v_cap_next = v_cap - (v_cap * exponent);
					dt = 0;
				} else {
					exponent = update_exponent ? RC_CHARGE_EXP_DT(n->t_rc_charge, dt) : n->exp_charge;
					v_cap_next = v_cap + ((v_charge - v_cap) * exponent);
					dt = 0;
					if (v_cap_next >= threshold) {
						dt = n->t_rc_charge * log(1.0 / (1.0 - ((v_cap_next - threshold) / (v_charge - v_cap))));
						x_time = dt;
						v_cap_next = threshold;
						flip_flop = 0;
						count_f++;
						update_exponent = 1;
					}
				}
			} else {
				if (r2 != 0) {
					exponent = update_exponent ? RC_CHARGE_EXP_DT(n->t_rc_discharge, dt) : n->exp_discharge;
					v_cap_next = v_cap - (v_cap * exponent);
					dt = 0;
				} else
					v_cap_next = trigger;
				if (v_cap_next <= trigger) {
					if (v_cap_next < trigger)
						dt = n->t_rc_discharge * log(1.0 / (1.0 - ((trigger - v_cap_next) / v_cap)));
					x_time = dt;
					v_cap_next = trigger;
					flip_flop = 1;
					count_r++;
					update_exponent = 1;
				}
			}
			v_cap = v_cap_next;
		} while (dt);
		n->cap_voltage = v_cap;
	}
	x_time = x_time / s_dt;
	if (cfg->out_type == 0)   // DISC_555_OUT_COUNT_F_X
		v_out = count_f ? count_f + x_time : count_f;
	else {   // DISC_555_OUT_ENERGY
		if (x_time == 0) x_time = 1.0;
		v_out = cfg->v_out_high * (flip_flop ? x_time : (1.0 - x_time));
	}
	n->out = v_out;
	n->flip_flop = flip_flop;
}

static void d555_reset(d555 *n, const d555_cfg *cfg, double r1, double r2, double c, double ctrlv)
{
	memset(n, 0, sizeof(*n));
	if (!cfg->rc_nodes)
		d555_consts(n, r1, r2, c);
	n->flip_flop = 1;
	n->cap_voltage = 0;
	d555_step(n, cfg, r1, r2, c, ctrlv);
}

// DSS_NOTE, DISC_CLK_BY_COUNT | DISC_OUT_IS_ENERGY, max1 15, max2 1
static void note_step(dnote *n, double clk, double data)
{
	const int clock = (int)clk;
	double x_time = clk - clock;
	const int last_count2 = n->count2;
	if (data != 15)
		for (int k = 0; k < clock; k++)
			if (++n->count1 > 15) {
				n->count1 = (int)data;
				if (++n->count2 > 1) n->count2 = 0;
			}
	double v_out = n->count2;
	if (n->count2 != last_count2) {
		if (x_time == 0) x_time = 1.0;
		v_out = last_count2;
		if (n->count2 > last_count2)
			v_out += (n->count2 - last_count2) * x_time;
		else
			v_out -= (last_count2 - n->count2) * x_time;
	}
	n->out = v_out;
}

// ---- phoenix_discrete's constants
static const d555_cfg k_effect1 = { 0, 0, 1, 3.8 };   // (DISC_555_OUT_COUNT_F_X, the CV a node)
static const d555_cfg k_effect2_c = { 1, 1, 0, 4.0 }; // (DISC_555_OUT_ENERGY, 4 V loaded, C a node)
static const d555_cfg k_effect2 = { 1, 0, 0, 4.0 };
static double s_rcd4_v[2], s_rcd4_exp[2], s_exp25, s_exp37, s_exp90[4], s_exp90_amp, s_rtot90;
static double s_comp30[4];
#define R37_RES (1.0 / (1.0 / 5100 + (1.0 / (5100 + 1.0 / (1.0 / 10000 + 1.0 / 5000 + 1.0 / 10000)))))

static void disc_consts(void)
{
	s_dt = 1.0 / DISC_RATE;
	// DST_RCDISC4 type 1: R22 470, R23 100k, R24 33k, C7 6.8u, 12 V
	const double r1 = 470, r2 = 100000, r3 = 33000, c1 = 6.8e-6, v = 12 - .5;
	double r = RES_2_PARALLEL(r1, r3), rT = r2 + r;
	s_rcd4_v[1] = v / rT * r + .5;
	s_rcd4_exp[1] = RC_CHARGE_EXP(RES_2_PARALLEL(r2, r) * c1);
	rT = r2 + r3;
	s_rcd4_v[0] = v / rT * r3 + .5;
	s_rcd4_exp[0] = RC_CHARGE_EXP(RES_2_PARALLEL(r2, r3) * c1);
	s_exp25 = RC_CHARGE_EXP(1.0 / (1.0 / 10000 + 1.0 / 100000) * 0.047e-6);
	s_exp37 = RC_CHARGE_EXP(R37_RES * 100e-6);
	for (int i = 0; i < 4; i++)   // (DST_COMP_ADDER: C18 0.01u, C16 0.47u, C17 1u)
		s_comp30[i] = 0.01e-6 + ((i & 1) ? 0.47e-6 : 0) + ((i & 2) ? 1e-6 : 0);
	// phoenix_mixer: R19+R21, R38+R47, R67, R68; C6, C31, C29, C30; rF VR1 10k; cAmp C32 10u
	static const double r90[4] = { 57000, 30000, 20000, 20000 }, c90[4] = { 10e-6, 10e-6, 0.1e-6, 10e-6 };
	s_rtot90 = 1.0 / 10000;
	for (int i = 0; i < 4; i++) {
		s_rtot90 += 1.0 / r90[i];
		s_exp90[i] = RC_CHARGE_EXP(1.0 / ((1.0 / r90[i]) + (1.0 / 10000)) * c90[i]);
	}
	s_exp90_amp = RC_CHARGE_EXP(100000 * 10e-6);
}

static void disc_reset(void)
{
	s.in_e1_data = s.in_e1_freq = s.in_e1_filt = s.in_e2_data = s.in_e2_freq = 0;
	s.rcdisc4_vc1 = 0;
	s.rc25 = s.rc37 = 0;
	memset(s.mix90_cap, 0, sizeof(s.mix90_cap));
	s.mix90_amp = 0;
	memset(&s.n22, 0, sizeof(s.n22));
	memset(&s.n40, 0, sizeof(s.n40));
	// (the nodes in order; the 555s step once at reset with their inputs' reset outputs: all 0)
	d555_reset(&s.n21, &k_effect1, 47000, 47000, 0.001e-6, 0);
	d555_reset(&s.n33, &k_effect2_c, 47000, 100000, 0, -1);
	d555_reset(&s.n34, &k_effect2, 510000, 510000, 1e-6, -1);
	d555_reset(&s.n39, &k_effect1, 20000, 20000, 0.001e-6, 0);
}

static double disc_step(void)
{
	// effect 1: shield, bird explode, level 3 & 4 siren, level 5 spaceship
	const int inp1 = s.in_e1_freq != 0;
	s.rcdisc4_vc1 += (s_rcd4_v[inp1] - s.rcdisc4_vc1) * s_rcd4_exp[inp1];
	double n20 = s.rcdisc4_vc1;
	if (n20 > 12 - 1.5) n20 = 12 - 1.5;
	if (n20 < 0) n20 = 0;
	d555_step(&s.n21, &k_effect1, 47000, 47000, 0.001e-6, n20);
	note_step(&s.n22, s.n21.out, s.in_e1_data);
	const double n23 = s.in_e1_filt ? TTL1 * 100000 / (10000 + 100000) : TTL1;
	const double n24 = s.n22.out * n23;
	s.rc25 += (n24 - s.rc25) * s_exp25;
	const double n10 = s.in_e1_filt ? s.rc25 : n24;
	// effect 2: bird flying, bird / phoenix / spaceship hit, phoenix wing hit
	const int f2 = (int)s.in_e2_freq;
	const double n30 = s_comp30[f2 & 3];
	const double n31 = (double)(f2 & 2) / 2;
	const double n32 = n31 ? TTL1 / 2 : TTL1;
	d555_step(&s.n33, &k_effect2_c, 47000, 100000, n30, -1);
	d555_step(&s.n34, &k_effect2, 510000, 510000, 1e-6, -1);
	const double n33 = s.n33.out, n34 = s.n34.out;
	// mixer1: R42 10k, R45+R46 10.2k, the 555's internal 5k; rF 10k
	const double rt1 = 1.0 / 10000 + 1.0 / 10200 + 1.0 / 5000 + 1.0 / 10000;
	const double n35 = (n33 / 10000 + n34 / 10200 + 5.0 / 5000) / rt1;
	const double n36 = (n34 / 5100 + n35 / 5100) / (2.0 / 5100);   // (mixer2: R45, R46)
	s.rc37 += (n36 - s.rc37) * s_exp37;
	const double rt3 = 1.0 / 10000 + 1.0 / 5100 + 1.0 / 5000 + 1.0 / 10000;   // (mixer3: R42, R46, internal 5k; rF 10k)
	const double n38 = (n33 / 10000 + s.rc37 / 5100 + 5.0 / 5000) / rt3;
	d555_step(&s.n39, &k_effect1, 20000, 20000, 0.001e-6, n38);
	note_step(&s.n40, s.n39.out, s.in_e2_data);
	const double n11 = s.n40.out * n32;
	// the final mixer (two inputs left out: effects 3 and 4 are 0)
	static const double r90[4] = { 57000, 30000, 20000, 20000 };
	const double in[4] = { n10, n11, 0, 0 };
	double i = 0;
	for (int k = 0; k < 4; k++) {
		s.mix90_cap[k] += (in[k] - s.mix90_cap[k]) * s_exp90[k];
		i += (in[k] - s.mix90_cap[k]) / r90[k];
	}
	double v = i * (1.0 / s_rtot90);
	s.mix90_amp += (v - s.mix90_amp) * s_exp90_amp;
	v -= s.mix90_amp;
	return v * 40000;
}

// ======================================================================== Pleiads custom (pleiads.cpp)
#define PC4_MIN (int)(VMAX * 7 / 50)
#define TONE1_CLOCK 8000

static int pl_tone1(int samplerate)
{
	if ((s.pl_latch_a & 15) != 15) {
		s.tone1.counter -= TONE1_CLOCK;
		while (s.tone1.counter <= 0) {
			s.tone1.counter += samplerate;
			if (++s.tone1.max_freq == 16) {
				s.tone1.max_freq = s.pl_latch_a & 15;
				s.tone1.output ^= 1;
			}
		}
	}
	return s.tone1.output ? VMAX : -VMAX;
}

static int pl_charge(pl_c_state *c, int charge, int vmin, int samplerate, int keep_n_on_discharge)
{   // (the RC charge / discharge counters; MAME's PC5 / PA5 discharge adds one sample period whatever n)
	if (charge) {
		if (c->level < VMAX) {
			c->counter -= (int)((VMAX - c->level) / c->charge_time);
			if (c->counter <= 0) {
				const int n = (-c->counter / samplerate) + 1;
				c->counter += n * samplerate;
				if ((c->level += n) > VMAX)
					c->level = VMAX;
			}
		}
	} else if (c->level > vmin) {
		c->counter -= (int)((c->level - vmin) / c->discharge_time);
		if (c->counter <= 0) {
			const int n = (-c->counter / samplerate) + 1;
			c->counter += keep_n_on_discharge ? n * samplerate : samplerate;
			if ((c->level -= n) < vmin)
				c->level = vmin;
		}
	}
	return c->level;
}

static int pl_tone23(int samplerate)
{
	const int level = VMAX - pl_charge(&s.pb4, s.pl_latch_b & 0x10, VMIN, samplerate, 1);
	int sum = 0;
	if ((s.pl_latch_b & 0x20) == 0)   // (bit 5 low: tones 2 and 3 off)
		return sum;
	if (level < VMAX) {
		s.tone2.counter -= s.tone2.max_freq * level / 32768;
		if (s.tone2.counter <= 0) {
			const int n = (-s.tone2.counter / samplerate) + 1;
			s.tone2.counter += n * samplerate;
			s.tone2.output = (s.tone2.output + n) & 1;
		}
		s.tone3.counter -= s.tone3.max_freq * 1 / 3 + s.tone3.max_freq * 2 / 3 * level / 33768;
		if (s.tone3.counter <= 0) {
			const int n = (-s.tone2.counter / samplerate) + 1;   // (MAME: tone 2's counter)
			s.tone3.counter += samplerate;
			s.tone3.output = (s.tone3.output + n) & 1;
		}
	}
	sum += s.tone2.output ? VMAX : -VMAX;
	sum += s.tone3.output ? VMAX : -VMAX;
	return sum / 2;
}

static int pl_tone4(int samplerate)
{
	int level = pl_charge(&s.pc4, s.pl_latch_c & 0x10, PC4_MIN, samplerate, 1);
	const int vpc5 = pl_charge(&s.pc5, s.pl_latch_c & 0x20, VMIN, samplerate, 0);
	const int vpa5 = pl_charge(&s.pa5, s.pl_latch_a & 0x20, VMIN, samplerate, 0);
	if (s.pl_polybit)
		level = level + (VMAX - level) * s.opamp_resistor / (s.opamp_resistor + s.polybit_resistor);
	else
		level = level * s.polybit_resistor / (s.opamp_resistor + s.polybit_resistor);
	s.tone4.counter -= s.tone4.max_freq * level / 32768;
	if (s.tone4.counter <= 0) {
		const int n = (-s.tone4.counter / samplerate) + 1;
		s.tone4.counter += n * samplerate;
		s.tone4.output = (s.tone4.output + n) & 1;
	}
	const int sum = vpc5 * s.pa5_resistor / (s.pa5_resistor + s.pc5_resistor) +
	                vpa5 * s.pc5_resistor / (s.pa5_resistor + s.pc5_resistor);
	return s.tone4.output ? sum : -sum;
}

static int pl_update_c_pa6(int samplerate)
{
	pl_c_state *c = &s.pa6;
	if (s.pl_latch_a & 0x40) {
		if (c->level < VMAX) {
			c->counter -= (int)((VMAX - c->level) / c->charge_time);
			if (c->counter <= 0) {
				const int n = (-c->counter / samplerate) + 1;
				c->counter += n * samplerate;
				if ((c->level += n) > VMAX)
					c->level = VMAX;
			}
		}
	} else if (s.pl_polybit && c->level > VMIN) {   // (only the poly bit's discharge: 10uF through 10k)
		c->counter -= (int)((c->level - VMIN) / 0.1);
		if (c->counter <= 0) {
			const int n = (-c->counter / samplerate) + 1;
			c->counter += n * samplerate;
			if ((c->level -= n) < VMIN)
				c->level = VMIN;
		}
	}
	return c->level;
}

static int pl_noise(int samplerate)
{
	const int c_pa6_level = pl_update_c_pa6(samplerate);
	int sum = 0;
	if (s.pl_latch_a & 0x10)
		s.pn_counter -= s.pn_freq * 2 / 3;
	else
		s.pn_counter -= s.pn_freq * 1 / 3;
	if (s.pn_counter <= 0) {
		const int n = (-s.pn_counter / samplerate) + 1;
		s.pn_counter += n * samplerate;
		s.pn_polyoffs = (s.pn_polyoffs + n) & 0x3ffff;
		s.pl_polybit = (s_poly18[s.pn_polyoffs >> 5] >> (s.pn_polyoffs & 31)) & 1;
	}
	if (s.pl_polybit) {
		sum += c_pa6_level;
		if (s.pl_latch_a & 0x80)
			sum += VMAX;
	} else {
		sum -= c_pa6_level;
		if (s.pl_latch_a & 0x80)
			sum -= VMAX;
	}
	return sum / 2;
}

// ======================================================================== interface
static inline int clamp16(int v) { return v < -32768 ? -32768 : v > 32767 ? 32767 : v; }

void phx_snd_control_a_w(uint8_t data)
{
	if (s_pleiads) {
		s.pl_latch_a = data;
		return;
	}
	s.in_e2_data = data & 0x0f;
	s.in_e2_freq = (data & 0x30) >> 4;
	s.latch_a = data;
}

void phx_snd_control_b_w(uint8_t data)
{
	if (s_pleiads) {
		if (data == s.pl_latch_b)
			return;
		int pitch = (data >> 6) & 3;
		if (pitch == 3)
			pitch = 2;   // (2 and 3 are the same)
		tms36xx_note_w(&s_tms, pitch, data & 15);
		s.pl_latch_b = data;
		return;
	}
	s.in_e1_data = data & 0x0f;
	s.in_e1_filt = (data & 0x20) ? 1 : 0;
	s.in_e1_freq = (data & 0x10) ? 1 : 0;
	tms36xx_mm6221aa_tune_w(&s_tms, data >> 6);   // (the tune the MM6221AA plays)
}

void phx_snd_control_c_w(uint8_t data) { s.pl_latch_c = data; }

void phx_snd_render(int32_t *out, int n)
{
	const uint32_t tms_rate = tms36xx_rate(&s_tms);
	const uint64_t step = ((uint64_t)tms_rate << 16) / PHX_SND_RATE;
	for (int k = 0; k < n; k++) {
		int custom;
		double disc = 0;
		if (s_pleiads) {   // (left to right: tone 4 takes the poly bit before the noise steps it)
			const int t1 = pl_tone1(PHX_SND_RATE) / 2, t23 = pl_tone23(PHX_SND_RATE) / 2;
			const int t4 = pl_tone4(PHX_SND_RATE);
			custom = clamp16(t1 + t23 + t4 + pl_noise(PHX_SND_RATE));
		} else {
			custom = clamp16(phx_noise(PHX_SND_RATE) / 2);
			// (the 120 kHz network: 2 or 3 steps a 48 kHz sample, averaged)
			s.disc_frac += DISC_RATE;
			int m = 0;
			while (s.disc_frac >= PHX_SND_RATE) {
				s.disc_frac -= PHX_SND_RATE;
				disc += disc_step();
				m++;
			}
			if (m)
				disc /= m;
		}
		// the TMS36XX at its own rate, interpolated
		s.tms_pos += step;
		while (s.tms_pos >= 0x10000) {
			s.tms_pos -= 0x10000;
			s.tms_prev = s.tms_cur;
			tms36xx_render(&s_tms, &s.tms_cur, 1);
		}
		const int frac = (int)s.tms_pos;
		const int tms = s.tms_prev + (int)(((int64_t)(s.tms_cur - s.tms_prev) * frac) >> 16);
		double v;
		if (s_pleiads == PHX_SND_PLEIADS)
			v = tms * 0.75 + custom * 0.40;
		else if (s_pleiads == PHX_SND_NAUGHTYB)
			v = tms * 0.60 + custom * 0.40;
		else if (s_pleiads == PHX_SND_POPFLAME)
			v = tms * 0.60 + custom * 1.0;
		else
			v = tms * 0.5 + custom * 0.4 + disc * 0.6;
		out[k] = (int32_t)v;
	}
}

void phx_snd_reset(void)
{
	memset(&s, 0, offsetof(struct snd_state, state_end));
	if (s_pleiads) {   // (the values are unknown: Naughty Boy's / Pop Flamer's)
		s.pa5.charge_time = 3.3;
		s.pa5.discharge_time = 2.2;
		s.pa6.charge_time = 0.000726;
		s.pa6.discharge_time = 0.022;
		s.pb4.charge_time = 0.1;
		s.pb4.discharge_time = 0.1;
		s.pc4.charge_time = 0.066;
		s.pc4.discharge_time = 0.022;
		s.pc5.charge_time = 0.0033;
		s.pc5.discharge_time = 0.1;
		s.pa5_resistor = 33;
		s.pc5_resistor = 47;
		s.tone2.max_freq = 351;
		s.tone3.max_freq = 582;
		s.tone4.max_freq = 1315;
		s.polybit_resistor = 47;
		s.opamp_resistor = 20;
		s.pn_freq = 1412;
		if (s_pleiads == PHX_SND_NAUGHTYB) {   // naughtyb_sound_device::device_start
			s.pc4.charge_time = 0.05 * 10;
			s.pc4.discharge_time = 0.02 * 10;
			s.pa5_resistor = 100;
			s.pc5_resistor = 78;
			s.tone3.max_freq = 322;
			s.pn_freq = 713;
		} else if (s_pleiads == PHX_SND_POPFLAME) {   // popflame_sound_device::device_start
			s.pb4.charge_time = 0.02;
			s.pb4.discharge_time = 0.02;
			s.pc4.charge_time = 0.000242;
			s.pc4.discharge_time = 0.00022;
			s.pc5.charge_time = 0.22;
			s.tone2.max_freq = 1309;
			s.tone3.max_freq = 1108;
			s.polybit_resistor = 20;
			s.pn_freq = 713;
		}
		s.pc4.level = PC4_MIN;
		if (s_pleiads == PHX_SND_PLEIADS) {
			static const double dec[6] = { 0.33, 0.33, 0, 0.33, 0, 0.33 };
			tms36xx_init(&s_tms, 247, dec, 0);
		} else {   // naughtyb_base: the TMS3615 at 350 Hz
			static const double dec[6] = { 0.15, 0.20, 0, 0, 0, 0 };
			tms36xx_init(&s_tms, 350, dec, 0);
		}
	} else {
		disc_reset();
		static const double dec[6] = { 0.50, 0, 0, 1.05, 0, 0 };
		tms36xx_init(&s_tms, 372, dec, 0.21);
	}
}

void phx_snd_init(int pleiads)
{
	s_pleiads = pleiads;
	uint32_t shiftreg = 0;
	for (int i = 0; i < (1 << (18 - 5)); i++) {   // (the 4006 shift registers' 18-bit polynomial)
		uint32_t bits = 0;
		for (int j = 0; j < 32; j++) {
			bits = (bits >> 1) | (shiftreg << 31);
			if (((shiftreg >> 16) & 1) == ((shiftreg >> 17) & 1))
				shiftreg = (shiftreg << 1) | 1;
			else
				shiftreg <<= 1;
		}
		s_poly18[i] = bits;
	}
	disc_consts();
	phx_snd_reset();
}

int phx_snd_state(void *ctx, int load)
{
	(void)load;
	int rc = rbx_state_io(ctx, "phxsnd", &s, (uint32_t)offsetof(struct snd_state, state_end));
	rc |= rbx_state_io(ctx, "tms36xx", &s_tms, TMS36XX_STATE_SIZE);
	return rc;
}
