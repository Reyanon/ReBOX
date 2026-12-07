/*  Asteroids / Asteroids Deluxe / Lunar Lander discrete sound (asteroid_snd.h), after MAME 0.289
    src/mame/atari/asteroid_a.cpp, asteroid.cpp (BSD-3-Clause, copyright-holders: K.Wilkins) and the discrete node
    models of src/devices/sound/disc_*.hxx (BSD-3-Clause, copyright-holders: K.Wilkins, Derrick Renaud).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "asteroid_snd.h"

#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846

// ---- filters (calculate_filter1/2_coefficients, pre-warped bilinear) ----
typedef struct { double a1, a2, b0, b1, b2; } coef;
static coef s_bp, s_lp160, s_lp560;
static double s_rate, s_dt;

static coef filter1_lp(double fc)
{
	coef c = { 0 };
	const double wc = s_rate * 2.0 * tan(PI * fc / s_rate), two_t = 2.0 * s_rate, den = wc + two_t;
	c.a1 = (wc - two_t) / den;
	c.b0 = c.b1 = wc / den;
	return c;
}
static coef filter2_bp(double fc, double d)
{
	coef c = { 0 };
	const double two_t = 2 * s_rate, two_t2 = two_t * two_t;
	const double wc = s_rate * 2.0 * tan(PI * fc / s_rate), wc2 = wc * wc;
	const double den = two_t2 + d * wc * two_t + wc2;
	c.a1 = 2.0 * (-two_t2 + wc2) / den;
	c.a2 = (two_t2 - d * wc * two_t + wc2) / den;
	c.b0 = d * wc * two_t / den;
	c.b1 = 0.0;
	c.b2 = -c.b0;
	return c;
}
static double run_f1(ast_flt *f, const coef *c, double in)
{
	const double v = -c->a1 * f->y1 + c->b0 * in + c->b1 * f->x1;
	f->x1 = in;
	f->y1 = v;
	return v;
}
static double run_f2(ast_flt *f, const coef *c, double in)
{
	const double v = -c->a1 * f->y1 - c->a2 * f->y2 + c->b0 * in + c->b1 * f->x1 + c->b2 * f->x2;
	f->x2 = f->x1;
	f->x1 = in;
	f->y2 = f->y1;
	f->y1 = v;
	return v;
}
static inline double rc_exp(double rc) { return 1.0 - exp(-s_dt / rc); }

// ---- the LFSR (asteroid_lfsr / llander_lfsr: 16 bits, XNOR of bits 6 and 14 into bit 16) ----
static void lfsr_reset(ast_snd_t *s)
{
	s->lfsr = 0x10000;   // (reset value 0, the feedback XNOR(0, 0) = 1 into bit 16)
	s->lfsr_left = 0;
}
static double lfsr_out(const ast_snd_t *s)
{
	const int bit = s->type == AST_SND_LLANDER ? 14 : 16;
	return ((s->lfsr >> bit) & 1) ? 0.5 : -0.5;
}
static void lfsr_step(ast_snd_t *s)
{
	const double tclk = 1.0 / 12000.0;
	const double cycles = (s->lfsr_left + s_dt) / tclk;
	const int inc = (int)cycles;
	s->lfsr_left = (cycles - inc) * tclk;
	if (!s->noise_reset) {   // (the reset pulse: the register to its reset value)
		lfsr_reset(s);
		s->noise = lfsr_out(s);
		return;
	}
	for (int k = 0; k < inc; k++) {
		const uint32_t fb = (s->lfsr >> 16) & 1;
		s->lfsr = ((s->lfsr << 1) & 0xffff) | fb;
		const uint32_t f = (((s->lfsr >> 6) ^ (s->lfsr >> 14)) & 1) ^ 1;
		s->lfsr |= f << 16;
	}
	if (inc > 0)
		s->noise = lfsr_out(s);
}

// ---- the thump: DAC_R1 into a 555 current-controlled VCO ("to cap"), AC square ----
static double s_dac[16], s_dac_exp, s_555_exp_dis, s_thump_rc_exp;
static void dac_setup(void)
{
	static const double r[4] = { 220e3, 100e3, 47e3, 22e3 };
	const double v_on = 3.5, vbias = 4.3, rbias = 6.8e3, rgnd = 47e3, cfilt = 0.01e-6;
	double rt = 0;
	for (int i = 0; i < 4; i++)
		rt += 1.0 / r[i];
	rt += 1.0 / rbias + 1.0 / rgnd;
	rt = 1.0 / rt;
	s_dac_exp = rc_exp(rt * cfilt);
	for (int i = 0; i < 16; i++) {
		double it = vbias / rbias;
		for (int bit = 0; bit < 4; bit++)
			if ((i >> bit) & 1)
				it += v_on / r[bit];
		s_dac[i] = it * rt;
	}
}
static double thump_step(ast_snd_t *s)
{
	// DST_DAC_R1 with its filter cap
	const double v = s_dac[s->in[AST_THUMP_DATA] & 15];
	const double d = v - s->dac_v;
	s->dac_v = fabs(d) < 0.000001 ? v : s->dac_v + d * s_dac_exp;
	// DSD_555_CC (reset = THUMP_EN), R 22k, C 0.22u, rDis 18k, Vcc 5, junction 0.8
	const double C = 0.22e-6, R = 22e3, RDIS = 18e3, VPOS = 5.0, VHIGH = VPOS - 1.2;
	const double threshold = VPOS * 2.0 / 3.0, trigger = VPOS / 3.0;
	double out;
	if (s->in[AST_THUMP_EN]) {
		s->ff555 = 1;
		s->c555 = 0;
		out = 0;
	} else {
		const double vlimit = s->dac_v + 0.8;
		double i = (VPOS - vlimit) / R;
		if (i < 0)
			i = 0;
		const double vi = i * RDIS;
		double dt = s_dt, vcap = s->c555;
		uint8_t ff = s->ff555;
		int count = 0;
		do {
			double vn;
			if (ff) {
				if (i == 0) {
					vn = vcap - vcap * (1.0 - exp(-dt / (10e6 * C)));
					dt = 0;
				} else {
					vn = vcap + i * dt / C;
					if (vn > vlimit)
						vn = vlimit;
					dt = 0;
					if (vn >= threshold) {
						dt = C * (vn - threshold) / i;
						vn = threshold;
						ff = 0;
						count++;
					}
				}
			} else {
				const double t_rc = RDIS * C;
				const double e = dt == s_dt ? s_555_exp_dis : 1.0 - exp(-dt / t_rc);
				const double vv = vcap < vlimit ? vi : vlimit;
				vn = vcap + (vv - vcap) * e;
				dt = 0;
				if (vn <= trigger) {
					dt = t_rc * log(1.0 / (1.0 - ((trigger - vn) / vcap)));
					vn = trigger;
					ff = 1;
					count++;
				}
			}
			vcap = vn;
		} while (dt > 0 && count < 64);
		s->c555 = vcap;
		out = (count >= 2 ? (s->ff555 ? 0 : VHIGH) : ff * VHIGH) - VHIGH / 2.0;
		s->ff555 = ff;
	}
	// RCFILTER 3.3k 0.1u, gain 30
	s->thump_rc += (out - s->thump_rc) * s_thump_rc_exp;
	return s->thump_rc * 30.0;
}

// ---- DSS_SQUAREWFIX ----
static double sqfix(double *left, uint8_t *ff, double freq, double duty, double amp, double bias, int en)
{
	const double toff_all = 1.0 / freq, ton = toff_all * duty / 100.0, toff = toff_all - ton;
	*left -= s_dt;
	while (*left <= 0) {
		*ff = !*ff;
		*left += *ff ? ton : toff;
	}
	if (!en)
		return 0;
	return (*ff ? amp / 2.0 : -amp / 2.0) + bias;
}
static void sqfix_reset(double *left, uint8_t *ff, double freq, double duty)
{
	const double t = 1.0 / freq, ton = t * duty / 100.0, toff = t - ton;
	*ff = 1;
	*left = 0;
	while (*left <= 0) {
		*ff = !*ff;
		*left += *ff ? ton : toff;
	}
	*left -= s_dt;   // (the reset steps once)
	while (*left <= 0) {
		*ff = !*ff;
		*left += *ff ? ton : toff;
	}
}

// ---- DSS_TRIANGLEWAVE: the output from the phase, then the phase advanced ----
static double tri(double *ph, double freq, double amp, double bias, int en)
{
	double v = 0;
	if (en)
		v = (*ph < PI ? amp * (*ph / (PI / 2.0) - 1.0) / 2.0 : amp * (3.0 - *ph / (PI / 2.0)) / 2.0) + bias;
	*ph = fmod(*ph + 2.0 * PI * freq / s_rate, 2.0 * PI);
	return v;
}

// ---- fire: DST_RAMP (freq decay), DST_RCDISC (amplitude decay), DSS_SQUAREWAVE ----
static double fire(double *ramp, double *t, double *ph, uint8_t *state, int en, double f0, double f1, double amp0,
                   double rc)
{
	// RAMP (start f0 > end f1: counts down while enabled; clamp 0 when off)
	if (en) {
		if (!*state)
			*ramp = f0;
		*ramp -= (f0 - f1) / 0.28 / s_rate;
		if (*ramp > f0) *ramp = f0;
		if (*ramp < f1) *ramp = f1;
	} else
		*ramp = 0;
	// RCDISC (state machine: waits for the enable, then amp0 * exp(-t / rc))
	double a;
	if (!*state) {
		a = 0;
		if (en) {
			*state = 1;
			*t = 0;
		}
	} else if (en) {
		a = amp0 * exp(-*t / rc);
		*t += s_dt;
	} else {
		a = 0;
		*state = 0;
	}
	// the ramp's state flag doubles as RCDISC's here: both start on the enable's rise
	const double amp = a + 7.0, freq = *ramp;
	const double duty = freq != 0 ? 4500.0 / freq + 67.0 : 67.0;
	const double trigger = ((100.0 - duty) / 100.0) * (2.0 * PI);
	double v = 0;
	if (en)
		v = *ph > trigger ? amp / 2.0 : -amp / 2.0;
	*ph = fmod(*ph + 2.0 * PI * freq / s_rate, 2.0 * PI);
	return v;
}

static void one_sample(ast_snd_t *s)
{
	lfsr_step(s);
	double out;
	if (s->type == AST_SND_LLANDER) {
		s->ll_rc += (s->noise - s->ll_rc) * rc_exp(2247 * 1e-6);
		const double t3 = sqfix(&s->t3_left, &s->t3_ff, 3000, 50, 9.2, 0, s->ll_t3);
		const double t6 = sqfix(&s->t6_left, &s->t6_ff, 6000, 50, 9.2, 0, s->ll_t6);
		const double n30 = s->ll_rc * (s->ll_thrust * (600.0 / 7 * 7.6));
		const double n31 = run_f2(&s->ll_bp, &s_bp, n30);
		const double n33 = s->ll_expl ? n30 * (1000.0 / 600.0) : 0;
		const double th = run_f1(&s->ll_lp, &s_lp560, n31 + n33);
		out = (t3 + t6 + th) * (65534.0 / (9.2 + 9.2 + 600 + 1000));
	} else {
		double sum = 0;
		// thrust
		s->th_rc += (s->noise * (s->type == AST_SND_ASTDELUX ? 1000.0 : 600.0) * 7.6 - s->th_rc) * rc_exp(2200 * 1e-6);
		const double n72 = s->th_rc * (s->in[AST_THRUST_EN] ? 1 : 0);
		sum += run_f1(&s->th_lp, &s_lp160, run_f2(&s->th_bp, &s_bp, n72));
		// explosion: the pitch clock samples the noise on its rising edge
		const double clk = sqfix(&s->ex_left, &s->ex_ff, 12000.0 / s->explode_pitch, 100.0 / s->explode_pitch, 1.0, 0.5, 1);
		if (clk > s->ex_last_clk)
			s->ex_sh = s->noise;
		s->ex_last_clk = clk;
		s->ex_rc += (s->ex_sh * (s->explode_data * (1000.0 / 15.0)) - s->ex_rc) * rc_exp(3042 * 1e-6);
		sum += s->ex_rc;
		if (s->type == AST_SND_ASTEROID) {
			sum += thump_step(s);
			// saucer
			const int sel = s->in[AST_SAUCER_SEL] ? 1 : 0;
			const double n41 = tri(&s->sph1, 8.25 - 2.5 * sel, 920.0, 920.0 / 2, 1);
			const double n43 = tri(&s->sph2, sel * -250.0 + n41 + 750.0, 76.1, 0, s->in[AST_SAUCER_EN]);
			s->saucer_rc += (n43 - s->saucer_rc) * rc_exp(1 * 1e-5);
			sum += s->saucer_rc;
			// ship fire / saucer fire
			const double sf = fire(&s->sf_ramp, &s->sf_t, &s->sf_ph, &s->sf_state, s->in[AST_SHIP_FIRE_EN], 820.0,
			                       110.0, 53.0 - 7.0, 2700.0 * 3 * 1e-5);
			s->sf_rc += (sf - s->sf_rc) * rc_exp(1 * 1e-5);
			sum += s->sf_rc;
			const double uf = fire(&s->uf_ramp, &s->uf_t, &s->uf_ph, &s->uf_state, s->in[AST_SAUCER_FIRE_EN], 830.0,
			                       630.0, 49.5 - 7.0, 10000.0 * 3 * 1e-5);
			s->uf_rc += (uf - s->uf_rc) * rc_exp(2 * 1e-5);
			sum += s->uf_rc;
			// life
			sum += sqfix(&s->life_left, &s->life_ff, 3000, 50, 100.0, 0, s->in[AST_LIFE_EN]);
			out = sum * (65534.0 / (131.6 + 76.1 + 49.5 + 53.0 + 1000.0 + 600.0)) * 1.4;
		} else
			out = sum * (65534.0 / (1000 + 600));
	}
	s->noise_reset = 1;
	// (MAME's stream sample: the output / 32768 scaled back to 16 bits, clipped)
	int v = (int)out;
	if (v > 32767) v = 32767;
	if (v < -32768) v = -32768;
	if (s->nout < (int)(sizeof(s->out) / sizeof(s->out[0])))
		s->out[s->nout++] = (int16_t)v;
}

void ast_snd_reset(ast_snd_t *s, int type, uint32_t cpu_hz, uint32_t rate)
{
	memset(s, 0, sizeof(*s));
	s->type = type;
	s->cpu_hz = cpu_hz;
	s->rate = rate;
	s_rate = rate;
	s_dt = 1.0 / rate;
	s_bp = filter2_bp(89.5, 1.0 / 7.6);
	s_lp160 = filter1_lp(160);
	s_lp560 = filter1_lp(560);
	s_555_exp_dis = 1.0 - exp(-s_dt / (18e3 * 0.22e-6));
	s_thump_rc_exp = rc_exp(3.3e3 * 0.1e-6);
	dac_setup();
	s->noise_reset = 1;
	s->explode_pitch = 12;
	lfsr_reset(s);
	s->noise = lfsr_out(s);
	s->ff555 = 1;
	sqfix_reset(&s->ex_left, &s->ex_ff, 12000.0 / 12, 100.0 / 12);
	sqfix_reset(&s->life_left, &s->life_ff, 3000, 50);
	sqfix_reset(&s->t3_left, &s->t3_ff, 3000, 50);
	sqfix_reset(&s->t6_left, &s->t6_ff, 6000, 50);
	s->ex_last_clk = -1;
}

void ast_snd_run(ast_snd_t *s, uint32_t cycles)
{
	s->frac += (uint64_t)cycles * s->rate;
	while (s->frac >= s->cpu_hz) {
		s->frac -= s->cpu_hz;
		one_sample(s);
	}
}

void ast_snd_write(ast_snd_t *s, int node, int value)
{
	if (node == AST_NOISE_RESET)
		s->noise_reset = value ? 1 : 0;
	else
		s->in[node] = (uint8_t)value;
}

void ast_snd_explode_w(ast_snd_t *s, uint8_t data)
{
	static const uint8_t pitch[4] = { 12, 6, 3, 5 };
	s->explode_data = (uint8_t)((data & 0x3c) >> 2);
	s->explode_pitch = pitch[data >> 6];
}

void ast_snd_llander_w(ast_snd_t *s, uint8_t data)
{
	s->ll_thrust = data & 0x07;
	s->ll_t3 = (data & 0x10) != 0;
	s->ll_t6 = (data & 0x20) != 0;
	s->ll_expl = (data & 0x08) != 0;
}

int ast_snd_take(ast_snd_t *s, int16_t *dst, int max)
{
	const int n = s->nout < max ? s->nout : max;
	memcpy(dst, s->out, (size_t)n * sizeof(int16_t));
	s->nout = 0;
	return n;
}
