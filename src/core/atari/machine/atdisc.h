/*  A few nodes of MAME's discrete sound system, for the Atari discrete-sound boards (Avalanche, Sprint 2, Football,
    Fire Truck). Ported from MAME 0.289 src/devices/sound/disc_wav.hxx, disc_flt.hxx, disc_mth.hxx, disc_dev.hxx
    (BSD-3-Clause, copyright-holders: K.Wilkins, Derrick Renaud). Each node keeps its own state; a board steps them
    once a sample in its network's order, as MAME's discrete task does.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ATDISC_H
#define RBX_ATDISC_H

#include <math.h>
#include <stdint.h>

#define ATD_RC_EXP(rc, dt) (1.0 - exp(-(dt) / (rc)))

// ---- DSS_LFSR_NOISE (clocked as a frequency, DISC_CLK_IS_FREQ) ----
enum { ATD_XOR, ATD_OR, ATD_AND, ATD_XNOR, ATD_NOR, ATD_NAND, ATD_IN0, ATD_IN1, ATD_NOT_IN0, ATD_NOT_IN1, ATD_REPLACE,
       ATD_XOR_INV_IN0, ATD_XOR_INV_IN1 };
#define ATD_LFSR_OUT_INVERT 0x01
#define ATD_LFSR_RESET_H    0x02
#define ATD_LFSR_OUT_F0     0x04
typedef struct {
	int bitlength, reset_value, bitsel0, bitsel1, f0, f1, f2, f2_mask, flags, output_bit;
} atd_lfsr_desc;
typedef struct {
	const atd_lfsr_desc *d;
	double t_clock, t_left, out;
	uint32_t reg;
	int fbresult;
} atd_lfsr;

static inline int atd_lfsr_fn(int fn, int in0, int in1, int mask)
{
	in0 &= mask;
	in1 &= mask;
	switch (fn) {
	case ATD_XOR: return in0 ^ in1;
	case ATD_OR: return in0 | in1;
	case ATD_AND: return in0 & in1;
	case ATD_XNOR: return (in0 ^ in1) ^ mask;
	case ATD_NOR: return (in0 | in1) ^ mask;
	case ATD_NAND: return (in0 & in1) ^ mask;
	case ATD_IN0: return in0;
	case ATD_IN1: return in1;
	case ATD_NOT_IN0: return in0 ^ mask;
	case ATD_NOT_IN1: return in1 ^ mask;
	case ATD_REPLACE: return (in0 & ~in1) | in1;
	case ATD_XOR_INV_IN0: return (in0 ^ mask) ^ in1;
	case ATD_XOR_INV_IN1: return (in1 ^ mask) ^ in0;
	}
	return 0;
}
static inline void atd_lfsr_reset(atd_lfsr *n, double clock, double amp, double bias)
{
	const atd_lfsr_desc *d = n->d;
	n->t_clock = 1.0 / clock;
	n->t_left = 0;
	n->reg = (uint32_t)d->reset_value;
	const int fb0 = (n->reg >> d->bitsel0) & 1, fb1 = (n->reg >> d->bitsel1) & 1;
	const int fb = atd_lfsr_fn(d->f0, fb0, fb1, 1);
	n->reg = (uint32_t)atd_lfsr_fn(ATD_REPLACE, (int)n->reg, fb << d->bitlength, (2 << d->bitlength) - 1);
	int v = (n->reg >> d->output_bit) & 1;
	if (d->flags & ATD_LFSR_OUT_INVERT)
		v ^= 1;
	n->out = (v ? amp / 2 : -amp / 2) + bias;
}
// one sample of dt seconds; reset: the node's reset input; feed: the infeed bit
static inline double atd_lfsr_step(atd_lfsr *n, double dt, double reset, double amp, int feed, double bias, double clock)
{
	const atd_lfsr_desc *d = n->d;
	const double cycles = (n->t_left + dt) / n->t_clock;
	const int inc = (int)cycles;
	n->t_left = (cycles - inc) * n->t_clock;
	if (((reset == 0) ? 0 : 1) == ((d->flags & ATD_LFSR_RESET_H) ? 1 : 0)) {
		atd_lfsr_reset(n, clock, amp, bias);
		return n->out;
	}
	if (inc > 0) {
		int fb = 0;
		for (int c = 0; c < inc; c++) {
			fb = (n->reg >> d->bitlength) & 1;
			fb = atd_lfsr_fn(d->f1, fb, feed ? 1 : 0, 1);
			fb = fb * d->f2_mask;
			n->reg <<= 1;
			n->reg = (uint32_t)atd_lfsr_fn(d->f2, fb, (int)n->reg, (1 << d->bitlength) - 1);
			const int fb0 = (n->reg >> d->bitsel0) & 1, fb1 = (n->reg >> d->bitsel1) & 1;
			fb = atd_lfsr_fn(d->f0, fb0, fb1, 1);
			n->reg = (uint32_t)atd_lfsr_fn(ATD_REPLACE, (int)n->reg, fb << d->bitlength, (2 << d->bitlength) - 1);
		}
		n->fbresult = fb;
		int v = (d->flags & ATD_LFSR_OUT_F0) ? (fb & 1) : (int)((n->reg >> d->output_bit) & 1);
		if (d->flags & ATD_LFSR_OUT_INVERT)
			v ^= 1;
		n->out = (v ? amp / 2 : -amp / 2) + bias;
	}
	return n->out;
}

// ---- DSS_SQUAREWFIX ----
typedef struct { double t_left, t_on, t_off; int ff; } atd_sqfix;
static inline void atd_sqfix_reset(atd_sqfix *n, double freq, double duty, double phase)
{
	n->ff = 1;
	n->t_off = 1.0 / freq;
	n->t_left = phase / 360.0;
	n->t_left = n->t_left - (int)n->t_left;
	n->t_left = (n->t_left < 0) ? 1.0 + n->t_left : n->t_left;
	n->t_left *= n->t_off;
	n->t_on = n->t_off * (duty / 100.0);
	n->t_off -= n->t_on;
	n->t_left = -n->t_left;
	while (n->t_left <= 0) {
		n->ff ^= 1;
		n->t_left += n->ff ? n->t_on : n->t_off;
	}
}
static inline double atd_sqfix_step(atd_sqfix *n, double dt, int en, double freq, double amp, double duty, double bias)
{
	n->t_left -= dt;
	while (n->t_left <= 0) {
		n->ff ^= 1;
		n->t_left += n->ff ? n->t_on : n->t_off;
	}
	if (!en)
		return 0;
	n->t_off = 1.0 / freq;
	n->t_on = n->t_off * (duty / 100.0);
	n->t_off -= n->t_on;
	return (n->ff ? amp / 2.0 : -(amp / 2.0)) + bias;
}

// ---- DST_RCFILTER (fixed R, C, no reference: the fast form) ----
typedef struct { double v, exponent; } atd_rcf;
static inline void atd_rcf_reset(atd_rcf *n, double r, double c, double dt)
{
	n->exponent = ATD_RC_EXP(r * c, dt);
	n->v = 0;
}
static inline double atd_rcf_step(atd_rcf *n, double in)
{
	n->v += (in - n->v) * n->exponent;
	return n->v;
}

// ---- DISCRETE_ADJUSTMENT: a pot at its port's position (0 .. 100), DISC_LOGADJ / DISC_LINADJ ----
static inline double atd_adjust(double min, double max, int log_adj, int pos)
{
	const double p = pos / 100.0;
	if (!log_adj)
		return p * (max - min) + min;
	if (min <= 0) min = 1;
	if (max <= 0) max = 1;
	return pow(10, p * (log10(max) - log10(min)) + log10(min));
}

// ---- DST_DAC_R1: an R1 ladder DAC with cap smoothing ----
typedef struct {
	int len;
	double r[8];
	double v_bias, r_bias, r_gnd, c_filter;
} atd_dac_r1_desc;
typedef struct { double v_step[256], last_v, v_out, exponent; int has_c; } atd_dac_r1;
static inline void atd_dac_r1_reset(atd_dac_r1 *n, const atd_dac_r1_desc *d, double v_on, double dt)
{
	double r_total = 0;
	const double i_bias = d->r_bias > 0 ? d->v_bias / d->r_bias : 0;
	for (int bit = 0; bit < d->len; bit++)
		if (d->r[bit] > 0)
			r_total += 1.0 / d->r[bit];
	if (d->r_bias > 0) r_total += 1.0 / d->r_bias;
	if (d->r_gnd > 0) r_total += 1.0 / d->r_gnd;
	r_total = 1.0 / r_total;
	n->last_v = 0;
	n->v_out = 0;
	n->has_c = d->c_filter > 0;
	n->exponent = n->has_c ? ATD_RC_EXP(r_total * d->c_filter, dt) : 0;
	for (int i = 0; i < (1 << d->len); i++) {
		double i_total = i_bias;
		for (int bit = 0; bit < d->len; bit++)
			if (d->r[bit] > 0 && ((i >> bit) & 1))
				i_total += v_on / d->r[bit];
		n->v_step[i] = i_total * r_total;
	}
}
static inline double atd_dac_r1_step(atd_dac_r1 *n, double data_in)
{
	const int data = (int)data_in;
	double v = n->v_step[data & 255];
	const double x_time = data_in - data, last_v = n->last_v;
	n->last_v = v;
	if (x_time > 0)
		v = x_time * (v - last_v) + last_v;
	if (n->has_c) {
		const double diff = v - n->v_out;
		if (fabs(diff) < 0.000001)
			n->v_out = v;
		else
			n->v_out += diff * n->exponent;
	} else
		n->v_out = v;
	return n->v_out;
}

// ---- DSD_555_CC: a 555 charged by a constant current source (resistors fixed; DC | SQW output) ----
typedef struct {
	double c, r_bias, r_gnd, r_dis, cap, threshold, trigger, v_out_high, v_cc_source, v_pos, junction;
	double exp_bleed, t_rc_dis01, exp_dis01, t_rc_dis_no_i, exp_dis_no_i, t_rc_charge, exp_charge, t_rc_dis, exp_dis;
	double r_charge, r_discharge;
	int type, ff;
} atd_555cc;
#define ATD_RES_2_PARALLEL(r1, r2) (((r1) * (r2)) / ((r1) + (r2)))
static inline void atd_555cc_reset(atd_555cc *n, double v_pos, double v_cc_junction, double c, double r_bias,
                                   double r_gnd, double r_dis, double dt)
{
	n->c = c; n->r_bias = r_bias; n->r_gnd = r_gnd; n->r_dis = r_dis;
	n->ff = 1;
	n->cap = 0;
	n->v_pos = v_pos;
	n->junction = v_cc_junction;
	n->v_out_high = v_pos - 1.2;
	n->v_cc_source = v_pos;
	n->threshold = v_pos * 2.0 / 3.0;
	n->trigger = v_pos / 3.0;
	n->type = (r_dis > 0) | ((r_gnd > 0) << 1) | ((r_bias > 0) << 2);
	double r_temp, r_discharge = 0, r_charge = 0;
	switch (n->type) {
	case 1: r_discharge = r_dis; break;
	case 0: break;
	case 3: r_discharge = ATD_RES_2_PARALLEL(r_dis, r_gnd); r_charge = r_gnd; break;
	case 2: r_charge = r_gnd; break;
	case 4: r_charge = r_bias; break;
	case 5: r_charge = r_bias + r_dis; r_discharge = r_dis; break;
	case 6: r_charge = ATD_RES_2_PARALLEL(r_bias, r_gnd); break;
	case 7:
		r_temp = r_bias + r_dis;
		r_charge = ATD_RES_2_PARALLEL(r_temp, r_gnd);
		r_discharge = ATD_RES_2_PARALLEL(r_gnd, r_dis);
		break;
	}
	n->r_charge = r_charge;
	n->r_discharge = r_discharge;
	n->exp_bleed = ATD_RC_EXP(10e6 * c, dt);   // (DEFAULT_555_BLEED_R)
	n->t_rc_dis01 = r_dis * c;
	n->exp_dis01 = ATD_RC_EXP(n->t_rc_dis01, dt);
	n->t_rc_dis_no_i = r_gnd * c;
	n->exp_dis_no_i = ATD_RC_EXP(n->t_rc_dis_no_i, dt);
	n->t_rc_charge = r_charge * c;
	n->exp_charge = ATD_RC_EXP(n->t_rc_charge, dt);
	n->t_rc_dis = r_discharge * c;
	n->exp_dis = ATD_RC_EXP(n->t_rc_dis, dt);
}
// the square wave output; en = the reset input (0 = held in reset)
static inline double atd_555cc_step(atd_555cc *n, double sample_dt, int en, double vin, double r)
{
	if (!en) {
		n->ff = 1;
		n->cap = 0;
		return 0;
	}
	int count_f = 0, count_r = 0, ff = n->ff, upd = 0;
	double dt = sample_dt, v_cap = n->cap, v_cap_next = 0, v = 0, exponent, t_rc;
	const double limit = vin + n->junction;
	double i = (n->v_cc_source - limit) / r;
	if (i < 0) i = 0;
	double vi = 0, v_bias = 0;
	switch (n->type) {
	case 2: case 3: vi = i * n->r_gnd; break;
	case 4: vi = i * n->r_bias; v_bias = n->v_pos; break;
	case 5: vi = i * n->r_bias; v_bias = n->v_pos; break;
	case 6: vi = i * n->r_charge; v_bias = n->v_pos * n->r_gnd / (n->r_gnd + n->r_bias); break;
	case 7: {
		const double rt = n->r_gnd / (n->r_bias + n->r_dis + n->r_gnd);
		vi = i * n->r_bias * rt;
		v_bias = n->v_pos * rt;
		break;
	}
	}
	do {
		if (n->type <= 1) {
			if (ff) {
				if (i == 0) {
					v_cap_next = v_cap - v_cap * (upd ? ATD_RC_EXP(10e6 * n->c, dt) : n->exp_bleed);
					dt = 0;
				} else {
					v_cap_next = v_cap + (i * dt / n->c);
					if (v_cap_next > limit) v_cap_next = limit;
					dt = 0;
					if (v_cap_next >= n->threshold) {
						dt = n->c * (v_cap_next - n->threshold) / i;
						v_cap_next = n->threshold;
						ff = 0;
						count_f++;
						upd = 1;
					}
				}
			} else if (n->r_dis != 0) {
				t_rc = n->t_rc_dis01;
				exponent = upd ? ATD_RC_EXP(t_rc, dt) : n->exp_dis01;
				v_cap_next = v_cap - (v_cap * exponent);
				dt = 0;
				if (v_cap_next <= n->trigger) {
					dt = t_rc * log(1.0 / (1.0 - ((n->trigger - v_cap_next) / v_cap)));
					v_cap_next = n->trigger;
					ff = 1;
					count_r++;
					upd = 1;
				}
			} else {
				v_cap_next = n->trigger;
				ff = 1;
				count_r++;
			}
		} else {
			if (ff) {
				if (i == 0 && n->r_bias == 0) {
					exponent = upd ? ATD_RC_EXP(n->t_rc_dis_no_i, dt) : n->exp_dis_no_i;
					v_cap_next = v_cap - (v_cap * exponent);
					dt = 0;
				} else {
					v = v_bias;
					if (v_cap < limit) v += vi;
					else if (n->type <= 3) v = limit;
					t_rc = n->t_rc_charge;
					exponent = upd ? ATD_RC_EXP(t_rc, dt) : n->exp_charge;
					v_cap_next = v_cap + ((v - v_cap) * exponent);
					dt = 0;
					if (v_cap_next >= n->threshold) {
						dt = t_rc * log(1.0 / (1.0 - ((v_cap_next - n->threshold) / (v - v_cap))));
						v_cap_next = n->threshold;
						ff = 0;
						count_f++;
						upd = 1;
					}
				}
			} else if (n->r_discharge) {
				t_rc = n->t_rc_dis;
				exponent = upd ? ATD_RC_EXP(t_rc, dt) : n->exp_dis;
				v_cap_next = v_cap - (v_cap * exponent);
				dt = 0;
				if (v_cap_next <= n->trigger) {
					dt = t_rc * log(1.0 / (1.0 - ((n->trigger - v_cap_next) / v_cap)));
					v_cap_next = n->trigger;
					ff = 1;
					count_r++;
					upd = 1;
				}
			} else {
				v_cap_next = n->trigger;
				ff = 1;
				count_r++;
			}
		}
		v_cap = v_cap_next;
	} while (dt);
	n->cap = v_cap;
	const double out = (count_f + count_r >= 2) ? (n->ff ? 0 : n->v_out_high) : ff * n->v_out_high;
	n->ff = ff;
	return out;
}

// ---- DSS_COUNTER / DISCRETE_COUNTER_7492, clocked on an edge of its clock input, counting up ----
typedef struct { uint32_t last_count, max, min, diff; int last_clock, edge, is_7492, init; double out; } atd_counter;
static inline void atd_counter_reset(atd_counter *n, int is_7492, int edge, uint32_t min, uint32_t max, int init)
{
	n->is_7492 = is_7492;
	n->edge = edge;   // 0: the falling edge, 1: the rising edge
	n->max = is_7492 ? 5 : max;
	n->min = is_7492 ? 0 : min;
	n->diff = n->max - n->min + 1;
	n->last_count = 0;
	n->last_clock = 0;
	n->init = init;
	n->out = init;
}
static inline double atd_counter_step(atd_counter *n, int en, double reset, double clock_in)
{
	static const int c7492[6] = { 0x00, 0x01, 0x02, 0x04, 0x05, 0x06 };
	int clock = (int)clock_in, inc = 0;
	uint32_t count = n->last_count;
	if (reset != 0) {
		n->last_count = (uint32_t)n->init;
		return n->out = n->init;
	}
	if (en) {
		clock = clock != 0;
		if (n->last_clock != clock) {
			n->last_clock = clock;
			if (n->edge == clock)
				inc = 1;
		}
		count += (uint32_t)inc;
		while (count > n->max)
			count -= n->diff;
		n->last_count = count;
		n->out = n->is_7492 ? c7492[count] : count;
	}
	return n->out;
}

// ---- DSS_SCHMITT_OSC: a 7414 Schmitt feedback oscillator (input as logic, enable ANDed) ----
typedef struct { double r_in, r_fb, c, trsh_rise, trsh_fall, v_gate; } atd_schmitt_desc;
typedef struct { double ratio_in, ratio_fb, rc, exponent, v_cap; int state; } atd_schmitt;
static inline void atd_schmitt_reset(atd_schmitt *n, const atd_schmitt_desc *d, double dt)
{
	n->ratio_in = d->r_fb / (d->r_in + d->r_fb);
	n->ratio_fb = d->r_in / (d->r_in + d->r_fb) * d->v_gate;
	n->rc = (1.0 / ((1.0 / d->r_in) + (1.0 / d->r_fb))) * d->c;
	n->exponent = ATD_RC_EXP(n->rc, dt);
	n->v_cap = 0;
	n->state = 1;
}
static inline double atd_schmitt_step(atd_schmitt *n, const atd_schmitt_desc *d, int en, double vin, double amp)
{
	double v_cap = n->v_cap, new_v, t, exponent = n->exponent;
	do {
		t = 0;
		double supply = vin != 0 ? n->ratio_in * d->v_gate : 0;
		supply += n->state ? n->ratio_fb : 0;
		new_v = v_cap + ((supply - v_cap) * exponent);
		if (n->state) {
			if (new_v > d->trsh_rise) {
				t = n->rc * log(1.0 / (1.0 - ((new_v - d->trsh_rise) / (d->v_gate - v_cap))));
				exponent = 1.0 - exp(-t / n->rc);
				v_cap = new_v = d->trsh_rise;
				n->state = 0;
			}
		} else if (new_v < d->trsh_fall) {
			t = n->rc * log(1.0 / (1.0 - ((d->trsh_fall - new_v) / v_cap)));
			exponent = 1.0 - exp(-t / n->rc);
			v_cap = new_v = d->trsh_fall;
			n->state = 1;
		}
	} while (t);
	n->v_cap = new_v;
	return (en && n->state) ? amp : 0;
}

// ---- DST_MIXER: a resistor or op-amp mixer, fixed resistors (no resistor nodes) ----
enum { ATD_MIX_RESISTOR, ATD_MIX_OP_AMP, ATD_MIX_OP_AMP_RI };
typedef struct { int type; double r[8], c[8], r_i, r_f, c_f, c_amp, v_ref, gain; } atd_mixer_desc;
typedef struct {
	int size, type;
	double r_total, v_cap[8], exp_rc[8], v_cap_f, exp_cf, v_cap_amp, exp_camp, gain;
} atd_mixer;
static inline void atd_mixer_reset(atd_mixer *n, const atd_mixer_desc *d, int size, double dt)
{
	n->size = size;
	n->type = (d->type == ATD_MIX_OP_AMP && d->r_i != 0) ? ATD_MIX_OP_AMP_RI : d->type;
	n->r_total = 0;
	for (int bit = 0; bit < size; bit++) {
		if (d->r[bit] != 0)
			n->r_total += 1.0 / d->r[bit];
		n->v_cap[bit] = 0;
		n->exp_rc[bit] = 0;
		if (d->c[bit] != 0) {
			double rt = d->r[bit];
			if (n->type == ATD_MIX_RESISTOR && d->r_f != 0)
				rt = 1.0 / ((1.0 / d->r[bit]) + (1.0 / d->r_f));
			else if (n->type == ATD_MIX_OP_AMP_RI)
				rt = d->r[bit] + d->r_i;
			n->exp_rc[bit] = ATD_RC_EXP(rt * d->c[bit], dt);
		}
	}
	if (d->r_f != 0 && n->type == ATD_MIX_RESISTOR)
		n->r_total += 1.0 / d->r_f;
	if (n->type == ATD_MIX_OP_AMP_RI)
		n->r_total += 1.0 / d->r_i;
	n->v_cap_f = 0;
	n->exp_cf = d->c_f != 0 ? ATD_RC_EXP(((d->type == ATD_MIX_OP_AMP) ? d->r_f : (1.0 / n->r_total)) * d->c_f, dt) : 0;
	n->v_cap_amp = 0;
	n->exp_camp = d->c_amp != 0 ? ATD_RC_EXP(100e3 * d->c_amp, dt) : 0;
	n->gain = n->type == ATD_MIX_OP_AMP_RI ? d->r_f / d->r_i : 0;
}
static inline double atd_mixer_step(atd_mixer *n, const atd_mixer_desc *d, int en, const double *in)
{
	if (!en)
		return 0;
	double i = 0, v;
	for (int bit = 0; bit < n->size; bit++) {
		double vt = in[bit];
		if (d->c[bit] != 0) {
			n->v_cap[bit] += (vt - d->v_ref - n->v_cap[bit]) * n->exp_rc[bit];
			vt -= n->v_cap[bit];
		}
		i += ((n->type == ATD_MIX_OP_AMP) ? d->v_ref - vt : vt) / d->r[bit];
	}
	if (n->type == ATD_MIX_OP_AMP_RI)
		i += d->v_ref / d->r_i;
	v = i * ((n->type == ATD_MIX_OP_AMP) ? d->r_f : 1.0 / n->r_total);
	if (n->type == ATD_MIX_OP_AMP_RI)
		v = d->v_ref + (n->gain * (d->v_ref - v));
	if (d->c_f != 0) {
		n->v_cap_f += (v - d->v_ref - n->v_cap_f) * n->exp_cf;
		v = n->v_cap_f;
	}
	if (d->c_amp != 0) {
		n->v_cap_amp += (v - n->v_cap_amp) * n->exp_camp;
		v -= n->v_cap_amp;
	}
	return v * d->gain;
}

// ---- DSD_555_ASTBL: fixed R1, R2, C, no control voltage; output SQW or CAP, DC ----
enum { ATD_555A_SQW, ATD_555A_CAP };
typedef struct {
	int out_type;
	double v_out_high, v_charge, threshold, trigger, t_rc_charge, t_rc_discharge, exp_charge, exp_discharge;
	double r1, r2, cap_v;
	int ff;
} atd_555astbl;
static inline void atd_555astbl_reset(atd_555astbl *n, int out_type, double v_pos, double r1, double r2, double c, double dt)
{
	n->out_type = out_type;
	n->v_out_high = v_pos - 1.2;
	n->v_charge = v_pos;
	n->threshold = v_pos * 2.0 / 3.0;
	n->trigger = v_pos / 3.0;
	n->r1 = r1;
	n->r2 = r2;
	n->t_rc_charge = (r1 + r2) * c;
	n->t_rc_discharge = r2 * c;
	n->exp_charge = ATD_RC_EXP(n->t_rc_charge, dt);
	n->exp_discharge = ATD_RC_EXP(n->t_rc_discharge, dt);
	n->ff = 1;
	n->cap_v = 0;
}
static inline double atd_555astbl_step(atd_555astbl *n, double sample_dt, int en)
{
	int count_f = 0, count_r = 0, ff = n->ff, upd = 0;
	double dt = sample_dt, v_cap = n->cap_v, v_next = 0, ex;
	if (!en) {
		n->ff = 1;
		n->cap_v = 0;
		return 0;
	}
	do {
		if (ff) {
			ex = upd ? ATD_RC_EXP(n->t_rc_charge, dt) : n->exp_charge;
			v_next = v_cap + ((n->v_charge - v_cap) * ex);
			dt = 0;
			if (v_next >= n->threshold) {
				dt = n->t_rc_charge * log(1.0 / (1.0 - ((v_next - n->threshold) / (n->v_charge - v_cap))));
				v_next = n->threshold;
				ff = 0;
				count_f++;
				upd = 1;
			}
		} else {
			ex = upd ? ATD_RC_EXP(n->t_rc_discharge, dt) : n->exp_discharge;
			v_next = v_cap - (v_cap * ex);
			dt = 0;
			if (v_next <= n->trigger) {
				if (v_next < n->trigger)
					dt = n->t_rc_discharge * log(1.0 / (1.0 - ((n->trigger - v_next) / v_cap)));
				v_next = n->trigger;
				ff = 1;
				count_r++;
				upd = 1;
			}
		}
		v_cap = v_next;
	} while (dt);
	n->cap_v = v_cap;
	double v_out;
	if (n->out_type == ATD_555A_CAP)
		v_out = v_cap;
	else if (count_f + count_r >= 2)
		v_out = n->ff ? 0 : n->v_out_high;
	else
		v_out = ff * n->v_out_high;
	n->ff = ff;
	return v_out;
}

// ---- DST_OP_AMP_FILT, DISC_OP_AMP_FILTER_IS_BAND_PASS_1M (not Norton), input 2 unused ----
typedef struct { double r1, r2, r3, r4, r_f, c1, c2, c3, v_ref, v_p, v_n; } atd_opfilt_desc;
typedef struct { double r_total, v_ref, v_p, v_n, a1, a2, b0, b1, b2, x1, x2, y1, y2; } atd_opfilt;
static inline void atd_opfilt_bp1m_reset(atd_opfilt *n, const atd_opfilt_desc *d, double sample_rate)
{
	double rt = 1.0 / d->r1;
	if (d->r2 != 0) rt += 1.0 / d->r2;
	if (d->r3 != 0) rt += 1.0 / d->r3;
	n->r_total = 1.0 / rt;
	n->v_ref = d->v_ref;
	n->v_p = d->v_p - 1.5;
	n->v_n = d->v_n;
	double fc = 1.0 / (2 * 3.14159265358979323846 * sqrt(n->r_total * d->r_f * d->c1 * d->c2));
	double dd = (d->c1 + d->c2) / sqrt(d->r_f / n->r_total * d->c1 * d->c2);
	double gain = -d->r_f / n->r_total * d->c2 / (d->c1 + d->c2);
	double two_t = 2 * sample_rate, two_t2 = two_t * two_t;
	double wc = sample_rate * 2.0 * tan(3.14159265358979323846 * fc / sample_rate), wc2 = wc * wc;
	double den = two_t2 + dd * wc * two_t + wc2;
	n->a1 = 2.0 * (-two_t2 + wc2) / den;
	n->a2 = (two_t2 - dd * wc * two_t + wc2) / den;
	n->b0 = dd * wc * two_t / den * gain;
	n->b1 = 0;
	n->b2 = -(dd * wc * two_t / den) * gain;
	n->x1 = n->x2 = n->y1 = n->y2 = 0;
}
static inline double atd_opfilt_bp1m_step(atd_opfilt *n, const atd_opfilt_desc *d, int en, double in)
{
	if (!en)
		return 0;
	double v = ((in - n->v_ref) / d->r1) * n->r_total;
	double v_out = -n->a1 * n->y1 - n->a2 * n->y2 + n->b0 * v + n->b1 * n->x1 + n->b2 * n->x2 + n->v_ref;
	n->x2 = n->x1;
	n->x1 = v;
	n->y2 = n->y1;
	if (v_out > n->v_p) v_out = n->v_p;
	if (v_out < n->v_n) v_out = n->v_n;
	n->y1 = v_out - n->v_ref;
	return v_out;
}

#endif
