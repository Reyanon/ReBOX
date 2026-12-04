/*  The Donkey Kong / Radar Scope / Donkey Kong Jr. discrete sound (see dkong_snd.h). The nodes follow MAME's code
    step for step (their quirks included: the x_time gates' case index, the transistor model of DST_RCINTEGRATE), the
    netlists their order in dkong_a.cpp (a node reading one listed after it sees its previous sample).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "dkong_snd.h"

#include <math.h>
#include <string.h>

#define DT (1.0 / DKS_RATE)
#define PI 3.14159265358979323846
#define RES_K(r) ((r) * 1e3)
#define RES_M(r) ((r) * 1e6)
#define CAP_U(c) ((c) * 1e-6)
#define CAP_N(c) ((c) * 1e-9)
#define PAR(a, b) ((a) * (b) / ((a) + (b)))
#define VDIV(r1, r2) ((r2) / ((r1) + (r2)))
#define CHG(rc) (1.0 - exp(-DT / (rc)))
#define DIS(rc) (exp(-DT / (rc)))

// ---------------------------------------------------------------- nodes ----

// DSS_LFSR_NOISE (DISC_CLK_IS_FREQ; feedback XOR, NOT_IN0, REPLACE into bit 0, output F0)
typedef struct { int bitlen, bs0, bs1, invert; double t_clock; } lfsr_k;
typedef struct { double t_left, out; } lfsr_s;
static int lfsr_fb(const lfsr_k *k, uint32_t *reg)
{
	int fb = (int)((*reg >> k->bitlen) & 1);
	fb ^= 1;                                          // (NOT_IN0 with the feed bit 0)
	*reg = ((*reg << 1) & ((1u << k->bitlen) - 1)) | (uint32_t)fb;   // (REPLACE: fb into bit 0, mask 0x000001)
	const int f0 = (int)(((*reg >> k->bs0) & 1) ^ ((*reg >> k->bs1) & 1));
	*reg = (*reg & ~(1u << k->bitlen)) | ((uint32_t)f0 << k->bitlen);
	return f0;
}
static void lfsr_reset(const lfsr_k *k, lfsr_s *s, uint32_t *reg)
{
	*reg = 0;
	const int f0 = (int)(((*reg >> k->bs0) & 1) ^ ((*reg >> k->bs1) & 1));
	*reg = (*reg & ~(1u << k->bitlen)) | ((uint32_t)f0 << k->bitlen);
	int v = (int)(*reg & 1);
	if (k->invert)
		v = !v;
	s->out = (v ? 0.5 : -0.5) + 0.5;
	s->t_left = 0;
}
static double lfsr_step(const lfsr_k *k, lfsr_s *s, uint32_t *reg)
{
	const double cycles = (s->t_left + DT) / k->t_clock;
	const int inc = (int)cycles;
	s->t_left = (cycles - inc) * k->t_clock;
	if (inc > 0) {
		int f0 = 0;
		for (int i = 0; i < inc; i++)
			f0 = lfsr_fb(k, reg);
		int v = f0 & 1;
		if (k->invert)
			v = !v;
		s->out = (v ? 0.5 : -0.5) + 0.5;
	}
	return s->out;
}

// DSS_COUNTER (clock on the rising edge; or by count with x_time output)
typedef struct { int32_t last_count, last_clock; double out; } cnt_s;
static double cnt_redge(cnt_s *s, int reset, double clk, int max)
{
	if (reset) {
		s->last_count = 0;
		return s->out = 0;
	}
	const int c = (int)clk != 0;
	int inc = 0;
	if (s->last_clock != c) {
		s->last_clock = c;
		if (c)
			inc = 1;
	}
	int count = s->last_count + inc;
	while (count > max)
		count -= max + 1;
	s->last_count = count;
	return s->out = count;
}
static double cnt_bycount_x(cnt_s *s, double clk, int max)
{
	const int inc = (int)clk;
	const double x_time = clk - inc;
	const int last = s->last_count;
	int count = last + inc;
	while (count > max)
		count -= max + 1;
	s->last_count = count;
	double v = count;
	if (count != last)
		v += x_time;
	return s->out = v;
}

// DST_RCDISC_MOD
typedef struct { double exp_low[2], gain[2], exp_high[4], vd_gain[4]; } rcdm_k;
static void rcdm_init(rcdm_k *k, double r1, double r2, double r3, double r4, double c)
{
	double rc[2], rc2[2];
	rc[0] = r1 + r2;
	if (rc[0] < 1) rc[0] = 1;
	k->exp_low[0] = DIS(c * rc[0]);
	k->gain[0] = VDIV(rc[0], r4);
	rc[1] = r2;
	if (rc[1] < 1) rc[1] = 1;
	k->exp_low[1] = DIS(c * rc[1]);
	k->gain[1] = VDIV(rc[1], r4);
	rc2[0] = r4;
	rc2[1] = PAR(r3, r4);
	k->exp_high[0] = DIS(c * (rc[0] + rc2[0]));
	k->vd_gain[0] = VDIV(rc[0], rc2[0]);
	k->exp_high[1] = DIS(c * (rc[1] + rc2[0]));
	k->vd_gain[1] = VDIV(rc[1], rc2[0]);
	k->exp_high[2] = DIS(c * (rc[0] + rc2[1]));
	k->vd_gain[2] = VDIV(rc[0], rc2[1]);
	k->exp_high[3] = DIS(c * (rc[1] + rc2[1]));
	k->vd_gain[3] = VDIV(rc[1], rc2[1]);
}
static double rcdm_step(const rcdm_k *k, double *vcap, double in1, double in2, double vp)
{
	const int m1 = in1 > 0.5, m2 = in2 > 0.6, ms = (m2 << 1) + m1;
	const double u = m1 ? 0 : vp;
	double v_cap = *vcap, diff = u - v_cap, out;
	const double vd = diff * k->vd_gain[ms];
	if (vd < -0.6) {
		diff = u + 0.6 - v_cap;
		diff -= diff * k->exp_low[m1];
		v_cap += diff;
		out = m2 ? 0 : -0.6;
	} else {
		diff -= diff * k->exp_high[ms];
		v_cap += diff;
		out = m2 ? 0 : (u - v_cap) * k->gain[m1];
	}
	*vcap = v_cap;
	return out;
}

// DST_RCDISC2
typedef struct { double e0, e1; } rcd2_k;
static double rcd2_step(const rcd2_k *k, double *v, double sw, double in0, double in1)
{
	double diff = (sw == 0 ? in0 : in1) - *v;
	diff = diff - diff * (sw == 0 ? k->e0 : k->e1);
	return *v += diff;
}

// DST_RCINTEGRATE (Ebers-Moll)
#define IES 7e-15
#define ALPHAT 0.99
#define KT 0.026
#define EM_IC(x) (ALPHAT * IES * exp((x) / KT - 1.0))
typedef struct { double r1, r2, r3, gain_r1_r2, f, exp0, exp1, c_exp0, c_exp1, em07; int type; } rci_k;
static void rci_init(rci_k *k, double r1, double r2, double r3, double c, int type)
{
	k->r1 = r1; k->r2 = r2; k->r3 = r3; k->type = type;
	k->gain_r1_r2 = VDIV(r1, r2);
	const double r = r1 / r2 * r3 + r1 + r3;
	k->f = VDIV(r3, r2);
	const double e0 = -1.0 * r * k->f * c, e1 = -1.0 * (r1 + r2) * c;
	k->exp0 = exp(DT / e0);
	k->exp1 = exp(DT / e1);
	k->c_exp0 = c / e0 * k->exp0;
	k->c_exp1 = c / e1 * k->exp1;
	k->em07 = EM_IC(0.7);
}
static double rci_step(const rci_k *k, double *vcap, double *vce, double u, double vp)
{
	double diff, iq, iqc, ic, rg, ve;
	if (u - 0.7 < *vcap * k->gain_r1_r2) {
		diff = 0.0 - *vcap;
		ic = k->c_exp1 * diff;
		diff -= diff * k->exp1;
		*vcap += diff;
		iq = 0;
		ve = *vcap * k->gain_r1_r2;
		rg = ve / ic;
	} else {
		diff = (vp - *vce) * k->f - *vcap;
		ic = 0.0 - k->c_exp0 * diff;
		diff -= diff * k->exp0;
		*vcap += diff;
		iq = ic + (ic * k->r1 + *vcap) / k->r2;
		rg = (vp - *vce) / iq;
		ve = (rg - k->r3) / rg * (vp - *vce);
	}
	if (u > 0.7 + ve) {
		ve = u - 0.7;
		iqc = k->em07;
	} else
		iqc = EM_IC(u - ve);
	double v = vp - rg * iqc;
	*vce = v < vp - 0.1 ? v : vp - 0.1;   // (std::min: a NaN (rg = 0 / 0 when discharged) gives vp - 0.1)
	if (*vce < 0.1)
		*vce = 0.1;
	*vce = 0.1 * *vce + 0.9 * (vp - ve - iq * k->r3);
	if (k->type == 2) {
		const double o = vp - iq * k->r3;
		return o > 0.0 ? o : 0.0;
	}
	return k->type == 1 ? ve : *vcap;
}

// DSS_INVERTER_OSC (CD40xx at 5 V: one transfer table for every oscillator)
#define INV_TAB 500
static double s_inv_tab[INV_TAB];
typedef struct { double w, wc, rp, r1; int type; } inv_k;
typedef struct { double vcap, vg2old, out; } inv_s;
static void inv_init(inv_k *k, double rc, double rp, double c, int type)
{
	k->w = exp(-DT / (rc * c));
	k->wc = exp(-DT / ((rc * rp) / (rp + rc) * c));
	k->rp = rp;
	k->r1 = rc;
	k->type = type;
}
static double inv_tf(double x)
{
	if (x < 0.0)
		return 5.0;
	if (x <= 5.0)
		return s_inv_tab[(int)((double)(INV_TAB - 1) * x / 5.0)];
	return s_inv_tab[INV_TAB - 1];
}
static double inv_step(const inv_k *k, inv_s *s)
{
	double vi = s->vcap + s->vg2old, vg1, vg2, vg3, diff;
	if (k->type == 1) {   // (IS_TYPE2)
		vg1 = 0;
		vg3 = inv_tf(vi);
		vg2 = inv_tf(vg3);
	} else {              // (IS_TYPE1, IS_TYPE3)
		vg1 = inv_tf(vi);
		vg2 = inv_tf(vg1);
		vg3 = inv_tf(vg2);
	}
	int clamped = 0;
	if (vi < -0.1) {
		vi = -0.1;
		clamped = 1;
	} else if (vi > 5.0 + 0.1) {
		vi = 5.1;
		clamped = 1;
	}
	if (clamped) {
		const double ratio = k->rp / (k->rp + k->r1);
		diff = vg3 * ratio - (s->vcap + vg2) + vi * (1.0 - ratio);
		diff = diff - diff * k->wc;
	} else {
		diff = vg3 - (s->vcap + vg2);
		diff = diff - diff * k->w;
	}
	s->vcap += diff;
	s->vg2old = vg2;
	return s->out = k->type == 2 ? vg1 : vg3;
}

// the dkong custom mixer (the 555's control voltage)
typedef struct { double i_in1[2], r_total[2], ex[2], v, r3; } cmix_k;
static void cmix_init(cmix_k *k, double r1, double r2, double r3, double r4, double c, double v)
{
	const double cvr = PAR(RES_K(5), RES_K(10));
	k->i_in1[0] = v / (r1 + r2);
	k->i_in1[1] = 0;
	const double rin0 = PAR(r1 + r2, r3), rin1 = PAR(r2, r3);
	k->r_total[0] = PAR(rin0 + r4, cvr);
	k->r_total[1] = PAR(rin1 + r4, cvr);
	k->ex[0] = CHG(k->r_total[0] * c);
	k->ex[1] = CHG(k->r_total[1] * c);
	k->v = v;
	k->r3 = r3;
}
static double cmix_step(const cmix_k *k, double *out, double in1, double in2)
{
	const int i = (int)in1;
	double it = k->v / RES_K(5) + k->i_in1[i] + in2 / k->r3;
	*out += (it * k->r_total[i] - *out) * k->ex[i];
	return *out;
}

// DSD_555_ASTBL with a control voltage node, energy output (v_pos 5 V, high 4.5 V)
typedef struct { double t_charge, t_discharge, exp_charge, exp_discharge; } t555_k;
typedef struct { double vcap, out; int32_t ff; } t555_s;
static void t555_init(t555_k *k, double r1, double r2, double c)
{
	k->t_charge = (r1 + r2) * c;
	k->t_discharge = r2 * c;
	k->exp_charge = CHG(k->t_charge);
	k->exp_discharge = CHG(k->t_discharge);
}
static double t555_step(const t555_k *k, t555_s *s, int reset, double ctrlv)
{
	if (reset) {
		s->out = 0;
		s->ff = 1;
		s->vcap = 0;
		return 0;
	}
	if (ctrlv < .25)
		return s->out;
	const double threshold = ctrlv, trigger = ctrlv / 2.0, v_charge = 5.0;
	double v_cap = s->vcap, v_next = 0, dt = DT, x_time = 0, exponent;
	int ff = s->ff, upd = 0;
	if (v_cap >= threshold)
		ff = 0;
	else if (v_cap <= trigger)
		ff = 1;
	do {
		if (ff) {
			exponent = upd ? 1.0 - exp(-dt / k->t_charge) : k->exp_charge;
			v_next = v_cap + ((v_charge - v_cap) * exponent);
			dt = 0;
			if (v_next >= threshold) {
				dt = k->t_charge * log(1.0 / (1.0 - ((v_next - threshold) / (v_charge - v_cap))));
				x_time = dt;
				v_next = threshold;
				ff = 0;
				upd = 1;
			}
		} else {
			exponent = upd ? 1.0 - exp(-dt / k->t_discharge) : k->exp_discharge;
			v_next = v_cap - (v_cap * exponent);
			dt = 0;
			if (v_next <= trigger) {
				if (v_next < trigger)
					dt = k->t_discharge * log(1.0 / (1.0 - ((trigger - v_next) / v_cap)));
				x_time = dt;
				v_next = trigger;
				ff = 1;
				upd = 1;
			}
		}
		v_cap = v_next;
	} while (dt);
	s->vcap = v_cap;
	x_time = x_time / DT;
	if (x_time == 0)
		x_time = 1.0;
	s->out = 4.5 * (ff ? x_time : (1.0 - x_time));
	s->ff = ff;
	return s->out;
}

// DST_SALLEN_KEY (low pass) / calculate_filter2_coefficients
typedef struct { double a1, a2, b0, b1, b2; } sk_k;
typedef struct { double x1, x2, y1, y2; } sk_s;
static void sk_init(sk_k *k, double r1, double r2, double c1, double c2)
{
	const double fc = 1.0 / (2.0 * PI * sqrt(c1 * c2 * r1 * r2));
	const double q = sqrt(c1 * c2 * r1 * r2) / (c2 * (r1 + r2));
	const double d = 1.0 / q;
	const double two_over_t = 2.0 * DKS_RATE, tot2 = two_over_t * two_over_t;
	const double wc = DKS_RATE * 2.0 * tan(PI * fc / DKS_RATE), wc2 = wc * wc;
	const double den = tot2 + d * wc * two_over_t + wc2;
	k->a1 = 2.0 * (-tot2 + wc2) / den;
	k->a2 = (tot2 - d * wc * two_over_t + wc2) / den;
	k->b0 = k->b2 = wc2 / den;
	k->b1 = 2.0 * k->b0;
}
static double sk_step(const sk_k *k, sk_s *s, double in)
{
	const double v = -k->a1 * s->y1 - k->a2 * s->y2 + k->b0 * in + k->b1 * s->x1 + k->b2 * s->x2;
	s->x2 = s->x1;
	s->x1 = in;
	s->y2 = s->y1;
	s->y1 = v;
	return v;
}

// DST_MIXER (resistor type, no r nodes, no input caps)
typedef struct { double r[5], r_total, exp_cf, exp_camp; int n, has_cf, has_camp; } mix_k;
typedef struct { double vcf, vcamp; } mix_s;
static void mix_init(mix_k *k, int n, const double *r, double rf, double cf, double camp)
{
	k->n = n;
	k->r_total = 0;
	for (int i = 0; i < n; i++) {
		k->r[i] = r[i];
		if (r[i] != 0)
			k->r_total += 1.0 / r[i];
	}
	if (rf != 0)
		k->r_total += 1.0 / rf;
	k->has_cf = cf != 0;
	k->exp_cf = cf != 0 ? CHG((1.0 / k->r_total) * cf) : 0;
	k->has_camp = camp != 0;
	k->exp_camp = camp != 0 ? CHG(RES_K(100) * camp) : 0;
}
static double mix_step(const mix_k *k, mix_s *s, const double *in)
{
	double i = 0;
	for (int b = 0; b < k->n; b++)
		i += in[b] / k->r[b];
	double v = i * (1.0 / k->r_total);
	if (k->has_cf) {
		s->vcf += (v - s->vcf) * k->exp_cf;
		v = s->vcf;
	}
	if (k->has_camp) {
		s->vcamp += (v - s->vcamp) * k->exp_camp;
		v -= s->vcamp;
	}
	return v;
}

// DST_CRFILTER (optionally with a reference voltage), DST_RCFILTER
static double cr_step(double ex, double *vcap, double in, double vref)
{
	const double v = in - *vcap;
	*vcap += (v - vref) * ex;
	return v;
}
static double rc_step(double ex, double *v, double in)
{
	*v += (in - *v) * ex;
	return *v;
}

// DST_RCDISC
typedef struct { double t, out; int32_t state; } rcd_s;
static double rcd_step(double exponent0, rcd_s *s, double enable, double in)
{
	if (s->state == 0) {
		if (enable) {
			s->state = 1;
			s->t = 0;
		}
		s->out = 0;
	} else if (enable) {
		s->out = in * exp(s->t / exponent0);
		s->t += DT;
	} else
		s->state = 0;   // (the output kept for this sample)
	return s->out;
}

// DST_DIODE_MIX of two inputs
static double diode2(double a, double b)
{
	double m = 0, v = a - 0.4;
	if (v > m) m = v;
	v = b - 0.8;
	if (v > m) m = v;
	return m;
}

// DST_ONESHOT (retriggerable, rising edge)
typedef struct { double countdown, out; int32_t state, last; } os_s;
static double os_step(os_s *s, double trig_in, double amp, double width, int active_low)
{
	const int trig = trig_in != 0;
	int do_count = s->state;
	if (trig != s->last) {
		s->last = trig;
		if (trig) {
			if (!s->state) {
				s->state = 1;
				s->out = active_low ? 0 : amp;
				s->countdown = width;
			} else {
				s->countdown = width;
				do_count = 0;
			}
		}
	}
	if (do_count) {
		s->countdown -= DT;
		if (s->countdown <= 0.0) {
			s->out = active_low ? amp : 0;
			s->countdown = 0;
			s->state = 0;
		}
	}
	return s->out;
}

// DSD_LS624
enum { LS_ENERGY, LS_LOGIC_X, LS_COUNT_F_X };
typedef struct { double vfs, vrs, exp, c; int has_cap, type; } ls_k;
typedef struct { double t_used, vcap, out; int32_t ff; } ls_s;
static void ls_init(ls_k *k, double c, double r_freq, double c_freq, double r_rng, int type)
{
	const double in_r = RES_K(90);
	k->vfs = in_r / (r_freq + in_r);
	k->vrs = in_r / (r_rng + in_r);
	k->has_cap = c_freq > 0;
	k->exp = c_freq > 0 ? CHG(PAR(r_freq, in_r) * c_freq) : 0;
	k->c = c;
	k->type = type;
}
static double ls_step(const ls_k *k, ls_s *s, double vmod, double vrng)
{
	double x_time = 0, t_used = s->t_used, v_freq = vmod * k->vfs, v_rng = vrng * k->vrs, dt;
	int count_f = 0;
	if (k->has_cap) {
		s->vcap += (v_freq - s->vcap) * k->exp;
		v_freq = s->vcap;
	}
	const double v2 = v_freq * v_freq, v3 = v2 * v_freq, v4 = v3 * v_freq;
	double freq = 1.9904769024796283E+03;
	freq += 1.2070059213983407E+03 * v_freq;
	freq += 1.3266985579561108E+03 * v2;
	freq += -1.5500979825922698E+02 * v3;
	freq += 2.8184536266938172E+00 * v4;
	freq += -2.3503421582744556E+02 * v_rng;
	freq += -3.3836786704527788E+02 * v_rng * v_freq;
	freq += -1.3569136703258670E+02 * v_rng * v2;
	freq += 2.9914575453819188E+00 * v_rng * v3;
	freq += 1.6855569086173170E+00 * v_rng * v4;
	freq *= CAP_U(0.1) / k->c;
	const double t1 = 0.5 / freq;
	t_used += DT;
	do {
		dt = 0;
		if (t_used > t1) {
			t_used -= t1;
			s->ff ^= 1;
			if (!s->ff)
				count_f++;
			while (t_used > DT)
				t_used -= DT;
			x_time = t_used;
			dt = t_used;
		}
	} while (dt);
	s->t_used = t_used;
	x_time = x_time / DT;
	switch (k->type) {
	case LS_LOGIC_X: s->out = s->ff + x_time; break;
	case LS_COUNT_F_X: s->out = count_f ? count_f + x_time : count_f; break;
	default:
		if (x_time == 0) x_time = 1.0;
		s->out = 4.5 * (s->ff ? x_time : (1.0 - x_time));
		break;
	}
	return s->out;
}

// DST_BITS_DECODE of one bit, x_time output
typedef struct { double out; int32_t last_val, last_x; } bd_s;
static double bd_step(bd_s *s, double in, int bit)
{
	const int nv = (int)in;
	if (nv != s->last_val || s->last_x) {
		const double x_time = in - nv;
		const int nb = (nv >> bit) & 1, lb = (s->last_val >> bit) & 1;
		const int changed = nb != lb;
		if (changed || s->last_x) {
			s->out = nb + (changed ? x_time : 0);
			s->last_x = x_time > 0 && changed;
		}
		s->last_val = nv;
	}
	return s->out;
}

// DST_XTIME_BUFFER / AND / XOR (energy output when low / high are given)
static double xt_out(int out, double x_time, double lo, double hi)
{
	if (lo == 0 && hi == 0)
		return out + x_time;
	if (x_time > 0) {
		double diff = hi - lo;
		diff = out ? diff * x_time : diff * (1.0 - x_time);
		return lo + diff;
	}
	return out ? hi : lo;
}
static double xt_buf(double in, double lo, double hi, int invert)
{
	const int i0 = (int)in;
	return xt_out(invert ? i0 ^ 1 : i0, in - i0, lo, hi);
}
static int xt_idx(double a, double b, double *x0, double *x1)
{
	const int i0 = (int)a, i1 = (int)b;
	*x0 = a - i0;
	*x1 = b - i1;
	const int h0 = *x0 > 0, h1 = *x1 > 0;
	return (i0 << 3) | (i1 << 2) | (h0 < 1) | h1;   // (MAME's index, as written)
}
static double xt_and(double a, double b, double lo, double hi, int invert)
{
	double x0, x1, x = 0;
	int out = 0;
	switch (xt_idx(a, b, &x0, &x1)) {
	case 12: out = 1; break;
	case 6: x = x0; break;
	case 9: x = x1; break;
	case 3: x = x0 >= x1 ? x0 : x1; break;
	case 13: out = 1; x = x1; break;
	case 14: out = 1; x = x0; break;
	case 15: out = 1; x = x0 < x1 ? x0 : x1; break;
	}
	if (invert)
		out ^= 1;
	return xt_out(out, x, lo, hi);
}
static double xt_xor(double a, double b)
{
	double x0, x1, x = 0;
	int out = 1;
	switch (xt_idx(a, b, &x0, &x1)) {
	case 12: case 0: out = 0; break;
	case 10: case 6: x = x0; break;
	case 5: case 9: x = x1; break;
	case 2: case 14: out = 0; x = x0; break;
	case 1: case 13: out = 0; x = x1; break;
	case 3: case 15: out = 0; break;
	}
	return xt_out(out, x, 0, 0);
}

// ------------------------------------------------------------- netlists ----

// the dkong / radarscp noise (three LS164), the dkongjr one (two)
static const lfsr_k s_lfsr_dk = { 24, 10, 23, 0, 1.0 / 4000.0 };     // (CLOCK_2VF = 4 kHz)
static const lfsr_k s_lfsr_jr = { 16, 2, 15, 1, 1.0 / 710.0 };

typedef struct {
	lfsr_s lfsr;
	cnt_s cnt;
	double rcdm[4], rcd2[3], rci_cap[4], rci_ce[4], cmix[2], cr[6], rcf[3], n12, n13, n14;
	inv_s inv[3];
	t555_s t555[2];
	sk_s sk;
	mix_s mix[3];
	rcd_s rcd;
	// dkongjr
	cnt_s cnt_jr;
	bd_s bd[4];
	os_s os[3];
	ls_s ls[4];
	double n104, n118;
} dks_nodes;

// configuration (by netlist; one board at a time)
static rcdm_k k_rcdm[4];
static rcd2_k k_rcd2[3];
static rci_k k_rci[4];
static inv_k k_inv[3];
static cmix_k k_cmix[2];
static t555_k k_555[2];
static sk_k k_sk;
static mix_k k_mix[3];
static double k_cr[6], k_rcf[3], k_rcd_exp0, k_out_gain;
static ls_k k_ls[4];
static double k_os_w[3];

static inline dks_nodes *nodes(dksnd_t *s) { return (dks_nodes *)(void *)s->st; }

void dksnd_init(dksnd_t *s, int type, double vr2)
{
	_Static_assert(sizeof(dks_nodes) <= sizeof(((dksnd_t *)0)->st), "dksnd_t.st too small");
	memset(s, 0, sizeof(*s));
	s->type = type;
	s->vr2 = vr2;
	{   // (the CD4049 transfer function, DEFAULT_CD40XX_VALUES(5))
		const double vb = 5, vol = 0.1, voh = 4.9, vfall = 1.5, vrise = 3.5;
		const double tf_b = (log(0.0 - log(vol / vb)) - log(0.0 - log(voh / vb))) / log(vrise / vfall);
		double tf_a = log(0.0 - log(vol / vb)) - tf_b * log(vrise / vb);
		tf_a = exp(tf_a);
		for (int i = 0; i < INV_TAB; i++) {
			const double x = (double)i / (double)(INV_TAB - 1) * vb / vb;
			s_inv_tab[i] = x > 0 ? vb * exp(-tf_a * pow(x, tf_b)) : vb;
		}
	}
	sk_init(&k_sk, RES_K(5.6), RES_K(5.6), CAP_N(22), CAP_N(10));
	if (type == DKS_DKONG) {
		rcdm_init(&k_rcdm[0], RES_K(10), 0, 0, RES_K(10), CAP_U(1));                  // NODE_15 (R10, R9, C21)
		k_rcd2[0].e0 = DIS((RES_K(100) + RES_K(10)) * CAP_U(3.3));                     // NODE_17 (R8 + R7, R7, C20)
		k_rcd2[0].e1 = DIS(RES_K(10) * CAP_U(3.3));
		rci_init(&k_rci[0], 750, PAR(RES_K(2) + RES_K(5.1), RES_K(4.7)), 0, CAP_U(1), 0);   // NODE_22
		inv_init(&k_inv[0], RES_K(18), RES_M(3.3), CAP_U(3.3), 0);                     // NODE_25 (jump, TYPE1)
		cmix_init(&k_cmix[0], RES_K(10), RES_K(10), RES_K(10), RES_K(1.2), CAP_U(10), 5);   // NODE_28
		t555_init(&k_555[0], RES_K(47), RES_K(27), CAP_N(47));                         // NODE_29
		rcdm_init(&k_rcdm[1], RES_K(10), 0, 0, RES_K(10), CAP_U(1));                  // NODE_33 (R32, R31, C18)
		k_rcd2[1].e0 = DIS((RES_K(100) + RES_K(10)) * CAP_U(4.7));                     // NODE_35 (R30 + R29, R29, C17)
		k_rcd2[1].e1 = DIS(RES_K(10) * CAP_U(4.7));
		rci_init(&k_rci[1], 150, PAR(RES_K(4.7), RES_K(2) + RES_K(5.1)), 0, CAP_U(1), 0);   // NODE_39
		inv_init(&k_inv[1], RES_K(4.3), RES_K(43), CAP_U(10), 1);                      // NODE_51 (walk, TYPE2)
		cmix_init(&k_cmix[1], RES_K(1), RES_K(10), RES_K(12), RES_K(1.2), CAP_U(3.3), 5);   // NODE_54
		t555_init(&k_555[1], RES_K(47), RES_K(27), CAP_N(33));                         // NODE_55
		rcdm_init(&k_rcdm[2], RES_K(1), RES_K(4.7), RES_K(1), RES_K(10), CAP_U(3.3));  // NODE_60 (R36, R18, R35, R17, C25)
		k_cr[0] = CHG((RES_K(5.6) + RES_K(5.6)) * CAP_U(4.7));                         // NODE_61
		k_rcd_exp0 = -1.0 * RES_K(10) * CAP_U(10);                                     // NODE_70 (R20, C32)
		static const double rm[4] = { RES_K(47), RES_K(47), RES_K(47), RES_K(47) };
		mix_init(&k_mix[0], 4, rm, RES_K(10), CAP_N(100), CAP_U(1));                   // NODE_288
		rci_init(&k_rci[2], 0, 150, 1000, CAP_U(33), 2);                               // NODE_294
		k_cr[1] = CHG(RES_K(50) * CAP_U(33));                                          // NODE_295
		k_cr[2] = CHG(RES_K(1) * CAP_U(4.7));                                          // NODE_296
		k_out_gain = 32767.0 / 5.0 * 3.41 * 0.9;
	} else if (type == DKS_RADARSCP) {
		rcdm_init(&k_rcdm[0], RES_K(10), 0, 0, RES_K(10) * 2, CAP_U(1));              // NODE_16
		k_rcd2[0].e0 = DIS((RES_K(100) + RES_K(10)) * CAP_U(22));                      // NODE_18
		k_rcd2[0].e1 = DIS(RES_K(10) * CAP_U(22));
		rci_init(&k_rci[0], 750, PAR(RES_K(2) + RES_K(5.1), RES_K(4.7)), 0, CAP_U(1), 0);   // NODE_22
		rcdm_init(&k_rcdm[1], RES_K(10), 0, 0, RES_K(10), CAP_U(1));                  // NODE_26
		k_rcd2[1].e0 = DIS((RES_K(100) + RES_K(10)) * CAP_U(10));                      // NODE_28
		k_rcd2[1].e1 = DIS(RES_K(10) * CAP_U(10));
		rci_init(&k_rci[1], 150, PAR(RES_K(2) + RES_K(5.1), RES_K(4.7)), 0, CAP_U(1), 0);   // NODE_31
		inv_init(&k_inv[0], RES_K(4.3), RES_K(43), CAP_U(3.3), 1);                     // NODE_41 (TYPE2)
		static const double r0[3] = { RES_K(12) + RES_K(1.2), RES_K(5), 0 };
		double r0b[3] = { r0[0], r0[1], PAR(2 * RES_K(5), RES_K(10)) };
		mix_init(&k_mix[1], 3, r0b, 0, CAP_U(3.3), 0);                                  // NODE_42
		t555_init(&k_555[0], RES_K(47), RES_K(27), CAP_N(10));                         // NODE_43
		rcdm_init(&k_rcdm[2], RES_K(1), RES_K(4.7), RES_K(1), RES_K(1), CAP_U(47));    // NODE_44 (R39, R18, R37, R38, C22)
		k_cr[0] = CHG((RES_K(5.6) + RES_K(5.6)) * CAP_U(4.7));                         // NODE_45
		inv_init(&k_inv[1], RES_K(2), RES_K(20), CAP_U(1), 1);                         // NODE_51 (TYPE2)
		inv_init(&k_inv[2], RES_K(18), RES_M(3.3), CAP_U(22), 2);                      // NODE_52 (TYPE3)
		double r7[3] = { 130 + RES_K(1.2), RES_K(5), PAR(2 * RES_K(5), RES_K(10)) };
		mix_init(&k_mix[2], 3, r7, 0, CAP_U(3.3), 0);                                   // NODE_53
		t555_init(&k_555[1], RES_K(47), RES_K(27), CAP_N(33));                         // NODE_54
		rci_init(&k_rci[3], RES_K(1), RES_K(1), 0, CAP_U(22), 0);                      // NODE_55
		k_cr[3] = CHG((RES_K(5.1) + RES_K(3.9)) * CAP_U(1));                           // NODE_57
		k_rcd_exp0 = -1.0 * RES_K(10) * CAP_U(10);                                     // NODE_170 (R40, C40)
		static const double rm[5] = { RES_K(10), RES_K(10), RES_K(10), RES_K(10), RES_K(10) };
		mix_init(&k_mix[0], 5, rm, RES_K(10), 0, CAP_U(1));                            // NODE_288
		rci_init(&k_rci[2], 0, 150, 1000, CAP_U(33), 2);                               // NODE_294
		k_cr[1] = CHG(1000 * CAP_U(33));                                               // NODE_295
		k_out_gain = 32767.0 / 5.0 * 3.0 * 0.7;
		(void)r0;
	} else {
		k_os_w[0] = 0.25 * RES_K(47) * CAP_U(4.7) * (1.0 + 700. / RES_K(47));          // NODE_110 (R8, C14)
		ls_init(&k_ls[0], CAP_N(22), RES_K(10), CAP_U(3.3), RES_K(1), LS_LOGIC_X);    // NODE_113
		ls_init(&k_ls[1], CAP_N(4.7), RES_K(20), CAP_U(3.3), RES_K(1), LS_COUNT_F_X); // NODE_118
		k_os_w[1] = 0.25 * RES_K(47) * CAP_U(22) * (1.0 + 700. / RES_K(47));           // NODE_10 (R9, C15)
		static const double r13[2] = { RES_K(47), RES_K(10) };
		mix_init(&k_mix[1], 2, r13, 0, CAP_U(47), 0);                                   // NODE_13
		ls_init(&k_ls[2], CAP_N(220), PAR(RES_K(47), RES_K(10)), 0, RES_K(1), LS_ENERGY);   // NODE_14
		rcdm_init(&k_rcdm[0], 120, RES_K(10), RES_K(0.001), RES_K(100), CAP_U(10));    // NODE_16
		k_cr[0] = CHG(RES_K(47) * CAP_U(0.47));                                        // NODE_17
		k_rcf[0] = CHG(100 * CAP_N(56));                                               // DS_OUT_SOUND1
		k_os_w[2] = 0.25 * RES_K(47) * CAP_U(22) * (1.0 + 700. / RES_K(47));           // NODE_25 (R17, C27)
		rcdm_init(&k_rcdm[1], 120, RES_K(4.7), RES_K(0.001), RES_K(100), CAP_U(10));   // NODE_26
		k_cr[1] = CHG(RES_K(20) * CAP_U(0.47));                                        // NODE_27
		k_rcf[1] = CHG(120 * CAP_U(1));                                                // DS_OUT_SOUND2
		ls_init(&k_ls[3], CAP_U(0.12), RES_K(30), CAP_U(47), RES_K(1), LS_LOGIC_X);   // NODE_91
		k_rcd_exp0 = -1.0 * RES_K(10) * CAP_U(10);                                     // NODE_170 (R20, C32)
		static const double rm[5] = { RES_K(150), RES_K(100), RES_K(20), RES_K(47), RES_K(47) };
		mix_init(&k_mix[0], 5, rm, 0, CAP_U(0.01), CAP_U(1));                          // NODE_288
		k_cr[2] = CHG(1000 * CAP_U(4.7));                                              // NODE_295
		k_out_gain = 32767.0 / 1.18 * 0.5;
	}
	dksnd_reset(s);
}

void dksnd_reset(dksnd_t *s)
{
	memset(s, 0, DKSND_STATE_SIZE);
	for (int i = 0; i < DKS_NIN; i++)
		s->in[i] = 1;          // (DISCRETE_INPUT_NOT: the latch's 0 inverted)
	s->in[DKS_S9] = 0;         // (dkongjr's DISCRETE_INPUT_LOGIC)
	dks_nodes *n = nodes(s);
	lfsr_reset(s->type == DKS_DKONGJR ? &s_lfsr_jr : &s_lfsr_dk, &n->lfsr, &s->lfsr);
	for (int i = 0; i < 2; i++)
		n->t555[i].ff = 1;
	if (s->type == DKS_DKONGJR)
		n->os[2].out = 4;      // (the LS123_INV oneshot: active low, high at rest)
}

void dksnd_input(dksnd_t *s, int input, int bit)
{
	if (input == DKS_S9)
		s->in[input] = s->type == DKS_DKONGJR ? (bit ? 1 : 0) : 0;
	else
		s->in[input] = bit ? 0 : 1;
}

static double dac_in(dksnd_t *s, dks_nodes *n)   // NODE_70 / NODE_170, NODE_71 / NODE_171
{
	const double r = rcd_step(k_rcd_exp0, &n->rcd, s->in[DKS_DISCH], 1);
	return s->dac * (5.0 / 256.0) * ((!s->in[DKS_DISCH]) + r);
}

static int32_t clip(double v)
{
	if (v > 32767) return 32767;
	if (v < -32768) return -32768;
	return (int32_t)v;
}

static int32_t step_dkong(dksnd_t *s, dks_nodes *n)
{
	const double s0 = s->in[DKS_S0], s1 = s->in[DKS_S1], s2 = s->in[DKS_S2];
	double o[4];
	// stomp
	const double n11 = lfsr_step(&s_lfsr_dk, &n->lfsr, &s->lfsr);
	const double n12 = cnt_redge(&n->cnt, 0, n11, 7);
	const double n13 = (n12 > 3) * 5.0;
	const double n15 = rcdm_step(&k_rcdm[0], &n->rcdm[0], s2, 0, 5.0);
	const double n17 = rcd2_step(&k_rcd2[0], &n->rcd2[0], n15 > 0.6, 5.0, 0.0);
	const double n22 = rci_step(&k_rci[0], &n->rci_cap[0], &n->rci_ce[0], diode2(n17, n13), 5.0);
	o[0] = n22 * (RES_K(5.1) / (RES_K(5.1) + RES_K(2)));
	// jump
	const double n25 = inv_step(&k_inv[0], &n->inv[0]);
	const double n28 = cmix_step(&k_cmix[0], &n->cmix[0], s1, n25);
	const double n29 = t555_step(&k_555[0], &n->t555[0], 0, n28);
	const double n33 = rcdm_step(&k_rcdm[1], &n->rcdm[1], s1, 0, 5.0);
	const double n35 = rcd2_step(&k_rcd2[1], &n->rcd2[1], n33 > 0.6, 5.0, 0.0);
	const double n39 = rci_step(&k_rci[1], &n->rci_cap[1], &n->rci_ce[1], diode2(n35, n29), 5.0);
	o[1] = n39 * (RES_K(5.1) / (RES_K(2) + RES_K(5.1)));
	// walk
	const double n51 = inv_step(&k_inv[1], &n->inv[1]);
	const double n54 = cmix_step(&k_cmix[1], &n->cmix[1], s0, n51);
	const double n55 = t555_step(&k_555[1], &n->t555[1], 0, n54);
	const double n60 = rcdm_step(&k_rcdm[2], &n->rcdm[2], s0, n55, 5.0);
	const double n61 = cr_step(k_cr[0], &n->cr[0], n60, 0);
	o[3] = n61 * (RES_K(5.6) / (RES_K(5.6) + RES_K(5.6)));
	// DAC
	o[2] = sk_step(&k_sk, &n->sk, dac_in(s, n)) * s->vr2;
	// amplifier: MIXER4(SOUND0, SOUND1, DAC, SOUND2)
	const double n288 = mix_step(&k_mix[0], &n->mix[0], o);
	const double n289 = n288 + 5.0 * 43.0 / (100.0 + 43.0);
	const double n294 = rci_step(&k_rci[2], &n->rci_cap[2], &n->rci_ce[2], n289, 5.0);
	const double n295 = cr_step(k_cr[1], &n->cr[1], n294, 0);
	const double n296 = cr_step(k_cr[2], &n->cr[2], n295, 0);
	return clip(n296 * k_out_gain);
}

static int32_t step_radarscp(dksnd_t *s, dks_nodes *n)
{
	const double s0i = s->in[DKS_S0], s1i = s->in[DKS_S1], s2i = s->in[DKS_S2], s6i = s->in[DKS_S6], s7i = s->in[DKS_S7];
	const double s6 = s6i ? 0.0 : 1.0, s7 = s7i ? 0.0 : 1.0;
	double o[5];
	const double n11 = lfsr_step(&s_lfsr_dk, &n->lfsr, &s->lfsr);
	const double n12 = cnt_redge(&n->cnt, s6i != 0, n11, 15);
	const double n13 = (((int)n12 & 4) == 4) * 5.0;
	const double n14 = (((int)n12 & 2) == 2) * 5.0;
	// SOUND2
	const double n16 = rcdm_step(&k_rcdm[0], &n->rcdm[0], s2i, 0, 5.0);
	const double n18 = rcd2_step(&k_rcd2[0], &n->rcd2[0], n16 > 0.6, 5.0, 0.0);
	const double n22 = rci_step(&k_rci[0], &n->rci_cap[0], &n->rci_ce[0], diode2(n18, n13), 5.0);
	o[2] = n22 * (RES_K(5.1) / (RES_K(5.1) + RES_K(2)));
	// SOUND1
	const double n26 = rcdm_step(&k_rcdm[1], &n->rcdm[1], s1i, 0, 5.0);
	const double n28 = rcd2_step(&k_rcd2[1], &n->rcd2[1], n26 > 0.6, 5.0, 0.0);
	const double n31 = rci_step(&k_rci[1], &n->rci_cap[1], &n->rci_ce[1], diode2(n28, n14), 5.0);
	o[1] = n31 * (RES_K(5.1) / (RES_K(5.1) + RES_K(2)));
	// SOUND0
	const double n41 = inv_step(&k_inv[0], &n->inv[0]);
	const double in42[3] = { n41, 5.0, 0.0 };
	const double n42 = mix_step(&k_mix[1], &n->mix[1], in42);
	const double n43 = t555_step(&k_555[0], &n->t555[0], s6 == 0, n42);
	const double n44 = rcdm_step(&k_rcdm[2], &n->rcdm[2], s0i, n43, 5.0);
	const double n45 = cr_step(k_cr[0], &n->cr[0], n44, 0);
	o[0] = n45 * (RES_K(5.6) / (RES_K(5.6) + RES_K(5.6)));
	// SOUND7
	const double n51 = inv_step(&k_inv[1], &n->inv[1]);
	const double n52 = inv_step(&k_inv[2], &n->inv[2]);
	const double in53[3] = { n51, 5.0, 0.0 };
	const double n53 = mix_step(&k_mix[2], &n->mix[2], in53);
	const double n54 = t555_step(&k_555[1], &n->t555[1], s7 == 0, n53);
	const double n55 = rci_step(&k_rci[3], &n->rci_cap[3], &n->rci_ce[3], n52, 5.0);
	const double n56 = n55 * s7 * (n54 < 2.5);
	const double n57 = cr_step(k_cr[3], &n->cr[3], n56, 0);
	o[3] = n57 * (RES_K(3.9) / (RES_K(5.1) + RES_K(3.9)));
	// DAC
	o[4] = sk_step(&k_sk, &n->sk, dac_in(s, n)) * s->vr2;
	// amplifier: MIXER5(SOUND0, SOUND1, SOUND2, SOUND7, DAC)
	const double n288 = mix_step(&k_mix[0], &n->mix[0], o);
	const double n289 = n288 + 5.0 * 43.0 / (100.0 + 43.0);
	const double n294 = rci_step(&k_rci[2], &n->rci_cap[2], &n->rci_ce[2], n289, 5.0);
	const double n295 = cr_step(k_cr[1], &n->cr[1], n294, 0);
	return clip(n295 * k_out_gain);
}

static int32_t step_dkongjr(dksnd_t *s, dks_nodes *n)
{
	const double s0i = s->in[DKS_S0], s1i = s->in[DKS_S1], s2i = s->in[DKS_S2], s7i = s->in[DKS_S7], s9 = s->in[DKS_S9];
	double o[5];
	// SOUND0 - walking (NODE_118 from the previous sample)
	const double n100 = cnt_bycount_x(&n->cnt_jr, n->n118, 0x3fff);
	const double n101 = bd_step(&n->bd[0], n100, 6), n102 = bd_step(&n->bd[1], n100, 3);
	const double n103 = bd_step(&n->bd[2], n100, 12), n104 = bd_step(&n->bd[3], n100, 11);
	const double n106 = s7i ? n102 : n101, n107 = s7i ? n104 : n103;
	const double n110 = os_step(&n->os[0], s0i, 4, k_os_w[0], 0);
	const double n111 = n110 ? 0.151 : 4.14;
	const double n113 = ls_step(&k_ls[0], &n->ls[0], n111, 5.0);
	const double n105 = s7i ? n113 : 0;
	const double n115 = xt_xor(n105, n106);
	const double n116 = xt_buf(n107, 0.135, 4.15, 1);
	n->n118 = ls_step(&k_ls[1], &n->ls[1], n116, 5.0);
	const double n119 = n110 ? 1 : 0;
	o[1] = xt_and(n119, n115, 0.2, 4.9, 1);
	// SOUND1 - jump
	const double n10 = os_step(&n->os[1], s1i, 4, k_os_w[1], 0);
	const double in13[2] = { n10 ? 4.14 : 0.151, xt_buf(n104, 0.151, 4.14, 1) };
	const double n13 = mix_step(&k_mix[1], &n->mix[1], in13);
	const double n14 = ls_step(&k_ls[2], &n->ls[2], n13, 5.0);
	const double n15 = n10 ? 0.0 : 1.0;
	const double n16 = rcdm_step(&k_rcdm[0], &n->rcdm[0], n15, n14, 5.0);
	const double n17 = cr_step(k_cr[0], &n->cr[0], n16, 2.5);
	o[3] = rc_step(k_rcf[0], &n->rcf[0], n17);
	// SOUND2 - climbing
	const double n21 = lfsr_step(&s_lfsr_jr, &n->lfsr, &s->lfsr);
	const double n25 = os_step(&n->os[2], s2i, 4, k_os_w[2], 1);
	const double n26 = rcdm_step(&k_rcdm[1], &n->rcdm[1], n25, n21, 5.0);
	const double n27 = cr_step(k_cr[1], &n->cr[1], n26, 2.5);
	o[2] = rc_step(k_rcf[1], &n->rcf[1], n27);
	// SOUND9 - falling
	const double n90 = xt_buf(s9, 0.134, 4.16, 1);
	const double n91 = ls_step(&k_ls[3], &n->ls[3], n90, 5.0);
	o[0] = xt_and(s9, n91, 0.2, 4.9, 1);
	// DAC
	o[4] = sk_step(&k_sk, &n->sk, dac_in(s, n));
	// amplifier: MIXER5(SOUND9, SOUND0, SOUND2, SOUND1, DAC)
	const double n288 = mix_step(&k_mix[0], &n->mix[0], o);
	const double n295 = cr_step(k_cr[2], &n->cr[2], n288, 0);
	return clip(n295 * k_out_gain);
}

int32_t dksnd_step(dksnd_t *s)
{
	dks_nodes *n = nodes(s);
	switch (s->type) {
	case DKS_DKONG: return step_dkong(s, n);
	case DKS_RADARSCP: return step_radarscp(s, n);
	default: return step_dkongjr(s, n);
	}
}
