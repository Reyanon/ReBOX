/*  Sega Universal Sound Board (G-80), ROM version. Ported from MAME 0.289 src/mame/sega/segausb.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles), the non-netlist sound path. See segausb.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "segausb.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "../../rbx.h"

#define USB_PCS_DIV 2        // (USB_2MHZ_CLOCK / USB_PCS_CLOCK)
#define USB_GOS_HALF 32      // (USB_2MHZ_CLOCK / USB_GOS_CLOCK / 2)
#define USB_NOISE_DIV 20     // (USB_2MHZ_CLOCK / MM5837_CLOCK)

static float s_exp_chan, s_exp_gate1[2], s_exp_gate2[2], s_exp_noise4, s_exp_final;

static float rc_exp(double r, double c) { return (float)(1.0 - exp(-1.0 / (r * c * USB_TICK_HZ))); }

// ---- the 8253 channels (timer8253::channel::clock) ----
static inline void chan_clock(usb_chan *ch)
{
	const uint8_t old_lastgate = ch->lastgate;
	ch->lastgate = ch->gate;
	if (ch->holding)
		return;
	switch (ch->clockmode) {
	case 1:
		if (!old_lastgate && ch->gate) {
			ch->output = 0;
			ch->remain = ch->count;
		} else if (--ch->remain == 0)
			ch->output = 1;
		break;
	case 3:
		ch->remain = (uint16_t)((ch->remain - 1) & ~1);
		if (ch->remain == 0) {
			ch->output ^= 1;
			ch->remain = ch->count;
		}
		break;
	}
}

// ---- the sound (sound_stream_update) ----
// MAME's tick: the noise source, then each group's channels clocked (8253 channels 0 and 1 at USB_PCS_DIV, channel 2's
// gate toggled every USB_GOS_HALF ticks and clocked every tick) and its filters stepped, then the final filter.
// Here the counters (clock_tick, or counters_bulk over a span) and the filters (sound_to) go apart: the filters only
// see the channels' outputs after the tick's clocks, and the counters nothing of the filters.

// the counters' part of one tick
static void clock_tick(usb_t *u)
{
	for (int g = 0; g < 3; g++) {
		usb_group *gr = &u->grp[g];
		for (int c = 0; c < 2; c++) {
			usb_chan *ch = &gr->chan[c];
			if (ch->subcount-- == 0) {
				ch->subcount += USB_PCS_DIV;
				ch->gate = 1;
				chan_clock(ch);
			}
		}
		usb_chan *c2 = &gr->chan[2];
		if (c2->subcount-- == 0) {
			c2->subcount += USB_GOS_HALF;
			c2->gate = !c2->gate;
		}
		chan_clock(c2);
	}
}

// the filters' vectors (4 floats: NEON on the Vita, GCC's vector extension elsewhere) and their scalar chains
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
typedef float32x4_t usb_v4;
typedef uint32x4_t usb_m4;
#define V_LD(p) vld1q_f32(p)
#define V_LDM(p) vld1q_u32(p)
#define V_ST(p, v) vst1q_f32(p, v)
#define V_DUP(x) vdupq_n_f32(x)
#define V_ADD(a, b) vaddq_f32(a, b)
#define V_SUB(a, b) vsubq_f32(a, b)
#define V_MUL(a, b) vmulq_f32(a, b)
#define V_MULN(a, x) vmulq_n_f32(a, x)
#define V_NEG(a) vnegq_f32(a)
#define V_SEL(m, a, b) vbslq_f32(m, a, b)
#define V_LDDUP(p) vld1q_dup_f32(p)
#define V_GET(v, i) vgetq_lane_f32(v, i)
#define V_MUL_L0(a, v) vmulq_lane_f32(a, vget_low_f32(v), 0)
#define V_MUL_L1(a, v) vmulq_lane_f32(a, vget_low_f32(v), 1)
// (the scalar chains in lane 0 of a NEON pair: no moves through the core registers, slow on the Cortex-A9)
typedef float32x2_t usb_s;
#define S_DUP(x) vdup_n_f32(x)
#define S_ADD(a, b) vadd_f32(a, b)
#define S_SUB(a, b) vsub_f32(a, b)
#define S_MULN(a, x) vmul_n_f32(a, x)
#define S_GET(a) vget_lane_f32(a, 0)
#define S_ST(p, a) vst1_lane_f32(p, a, 0)
#define S_SUM3(v) vadd_f32(vpadd_f32(vget_low_f32(v), vget_low_f32(v)), vget_high_f32(v))
#define S_SUM3Z(v) S_SUM3(v)
#else
typedef float usb_v4 __attribute__((vector_size(16)));
typedef uint32_t usb_m4 __attribute__((vector_size(16)));
static inline usb_v4 v_ld(const float *p) { usb_v4 v; memcpy(&v, p, sizeof(v)); return v; }
static inline usb_m4 v_ldm(const uint32_t *p) { usb_m4 v; memcpy(&v, p, sizeof(v)); return v; }
static inline usb_v4 v_sel(usb_m4 m, usb_v4 a, usb_v4 b) { return (usb_v4)(((usb_m4)a & m) | ((usb_m4)b & ~m)); }
#define V_LD(p) v_ld(p)
#define V_LDM(p) v_ldm(p)
#define V_ST(p, v) memcpy(p, &(v), sizeof(usb_v4))
#define V_DUP(x) ((usb_v4){ (x), (x), (x), (x) })
#define V_ADD(a, b) ((a) + (b))
#define V_SUB(a, b) ((a) - (b))
#define V_MUL(a, b) ((a) * (b))
#define V_MULN(a, x) ((a) * (x))
#define V_NEG(a) (-(a))
#define V_SEL(m, a, b) v_sel(m, a, b)
#define V_LDDUP(p) V_DUP(*(p))
#define V_GET(v, i) ((v)[i])
#define V_MUL_L0(a, v) ((a) * (v)[0])
#define V_MUL_L1(a, v) ((a) * (v)[1])
typedef float usb_s;
#define S_DUP(x) (x)
#define S_ADD(a, b) ((a) + (b))
#define S_SUB(a, b) ((a) - (b))
#define S_MULN(a, x) ((a) * (x))
#define S_GET(a) (a)
#define S_ST(p, a) (*(p) = (a))
#define S_SUM3(v) ((v)[0] + (v)[1] + (v)[2])
#define S_SUM3Z(v) (0.0f + (v)[0] + (v)[1] + (v)[2])
#endif

// ---- the counters over a span ----
// The ticks between the channels' output changes: the 8253s only count down (and channel 2's gate toggles where it
// can't trigger), their outputs (and so the filters' inputs and rates) stay as they are, and the counters move on in
// one step afterwards. The filters still go tick by tick.
#define USB_BIG (1 << 30)

// clocks this channel can take without its output changing (holding, its mode's countdown)
static int chan_safe_clocks(const usb_chan *ch)
{
	if (ch->holding)
		return USB_BIG;
	switch (ch->clockmode) {
	case 1:
		if (ch->output)
			return USB_BIG;
		return ch->remain ? ch->remain - 1 : 65535;
	case 3:
		return ch->remain == 0 ? 32767 : ((ch->remain + 1) >> 1) - 1;
	}
	return USB_BIG;
}

// n clocks of chan_clock, none changing the output or triggering (the gate as it is now)
static void chan_bulk(usb_chan *ch, int n)
{
	if (n <= 0)
		return;
	ch->lastgate = ch->gate;
	if (ch->holding)
		return;
	if (ch->clockmode == 1)
		ch->remain = (uint16_t)(ch->remain - n);
	else if (ch->clockmode == 3)
		ch->remain = (uint16_t)(((ch->remain - 1) & ~1) - 2 * (n - 1));
}

// the events of a divider ("if (s-- == 0) s += period") in m ticks; s moved on
static int div_events(int32_t *s, int m, int period)
{
	const int e = m > *s ? (m - *s - 1) / period + 1 : 0;
	*s = *s - m + e * period;
	return e;
}

// the ticks from now (up to n) that can go the fast way (0: the next one can't)
static int span_ticks(const usb_t *u, int n)
{
	for (int g = 0; g < 3; g++) {
		const usb_group *gr = &u->grp[g];
		for (int c = 0; c < 2; c++) {
			const usb_chan *ch = &gr->chan[c];
			// (a one-shot's first clock after the reset: its gate's rising edge)
			const int k = !ch->lastgate && !ch->holding && ch->clockmode == 1 ? 0 : chan_safe_clocks(ch);
			const int64_t t = (int64_t)ch->subcount + (int64_t)USB_PCS_DIV * k;
			if (t < n)
				n = (int)t;
		}
		// channel 2: clocked every tick; a one-shot (mode 1) triggers on its gate's rising edge, up to the next one
		const usb_chan *c2 = &gr->chan[2];
		if (c2->lastgate != c2->gate)
			return 0;
		if (!c2->holding && c2->clockmode == 1) {
			const int t = c2->gate ? c2->subcount + USB_GOS_HALF : c2->subcount;
			if (t < n)
				n = t;
		}
		const int k = chan_safe_clocks(c2);
		if (k < n)
			n = k;
	}
	return n;
}

// the counters n ticks on (span_ticks)
static void counters_bulk(usb_t *u, int n)
{
	for (int g = 0; g < 3; g++) {
		usb_group *gr = &u->grp[g];
		for (int c = 0; c < 2; c++) {
			usb_chan *ch = &gr->chan[c];
			const int e = div_events(&ch->subcount, n, USB_PCS_DIV);
			if (e)
				ch->gate = 1;
			chan_bulk(ch, e);
		}
		usb_chan *c2 = &gr->chan[2];
		c2->gate ^= (uint8_t)(div_events(&c2->subcount, n, USB_GOS_HALF) & 1);
		chan_bulk(c2, n);
	}
}

// The same channel by channel (the fast way; c2: channel 2, gated): one tick MAME's way (clock_tick's part)
static inline void chan_tick(usb_chan *ch, int c2)
{
	if (!c2) {
		if (ch->subcount-- == 0) {
			ch->subcount += USB_PCS_DIV;
			ch->gate = 1;
			chan_clock(ch);
		}
		return;
	}
	if (ch->subcount-- == 0) {
		ch->subcount += USB_GOS_HALF;
		ch->gate = !ch->gate;
	}
	chan_clock(ch);
}

// the ticks from now that can go the fast way (span_ticks' part, unbounded)
static inline int64_t chan_span(const usb_chan *ch, int c2)
{
	if (!c2) {
		const int k = !ch->lastgate && !ch->holding && ch->clockmode == 1 ? 0 : chan_safe_clocks(ch);
		return (int64_t)ch->subcount + (int64_t)USB_PCS_DIV * k;
	}
	if (ch->lastgate != ch->gate)
		return 0;
	int64_t n = chan_safe_clocks(ch);
	if (!ch->holding && ch->clockmode == 1) {
		const int t = ch->gate ? ch->subcount + USB_GOS_HALF : ch->subcount;
		if (t < n)
			n = t;
	}
	return n;
}

// n ticks the fast way (counters_bulk's part)
static inline void chan_adv(usb_chan *ch, int c2, int64_t n)
{
	if (n <= 0)
		return;
	if (!c2) {
		const int e = div_events(&ch->subcount, (int)n, USB_PCS_DIV);
		if (e)
			ch->gate = 1;
		chan_bulk(ch, e);
		return;
	}
	ch->gate ^= (uint8_t)(div_events(&ch->subcount, (int)n, USB_GOS_HALF) & 1);
	chan_bulk(ch, (int)n);
}

// ---- the filters ----
// The three groups side by side in the lanes of a vector (lane 3 unused, all zero): every lane takes the same float
// operations in the same order as MAME's scalar code (on the PC's SSE the results are the same bit for bit; the
// Vita's NEON flushes denormals to zero). The noise source and its filters first for a chunk of ticks (they see nothing
// of the groups), then the groups and the final filter.
#define USB_CHUNK 64

enum { L_O0, L_O1, L_ENV0, L_ENV1, L_ENV2, L_E1, L_E2, L_CAP0, L_CAP1, L_G1, L_G2, L_NC, L_N };

// the channels' outputs as the filters see them: o0, o1 (channels 0, 1) and channel 2's gate filter rates
static void out_load(const usb_t *u, float ld[L_N][4])
{
	for (int g = 0; g < 3; g++) {
		const usb_group *gr = &u->grp[g];
		ld[L_O0][g] = (float)gr->chan[0].output;
		ld[L_O1][g] = (float)gr->chan[1].output;
		ld[L_E1][g] = s_exp_gate1[gr->chan[2].output];
		ld[L_E2][g] = s_exp_gate2[gr->chan[2].output];
	}
}

// up to tick, MAME's float steps tick by tick (RBX_USB_EXACT=1)
static void sound_to_exact(usb_t *u, int64_t tick)
{
	float ld[L_N][4];
	uint32_t cfg[4] = { ~0u, ~0u, ~0u, ~0u };   // (config 0)
	memset(ld, 0, sizeof(ld));
	out_load(u, ld);
	for (int g = 0; g < 3; g++) {
		const usb_group *gr = &u->grp[g];
		ld[L_ENV0][g] = gr->env[0];
		ld[L_ENV1][g] = gr->env[1];
		ld[L_ENV2][g] = gr->env[2];
		ld[L_CAP0][g] = gr->chan_cap[0];
		ld[L_CAP1][g] = gr->chan_cap[1];
		ld[L_G1][g] = gr->gate1_cap;
		ld[L_G2][g] = gr->gate2_cap;
		ld[L_NC][g] = u->noise_cap[g];
		cfg[g] = gr->config == 0 ? ~0u : 0;
	}
	static const float s_na[4] = { 0.99765f, 0.96300f, 0.57000f, 0 }, s_nb[4] = { 0.0990460f, 0.2965164f, 1.0526913f, 0 };
	usb_v4 o0 = V_LD(ld[L_O0]), o1 = V_LD(ld[L_O1]), e1 = V_LD(ld[L_E1]), e2 = V_LD(ld[L_E2]);
	const usb_v4 env0 = V_LD(ld[L_ENV0]), env1 = V_LD(ld[L_ENV1]), env2 = V_LD(ld[L_ENV2]);
	const usb_v4 na = V_LD(s_na), nb = V_LD(s_nb);
	const usb_m4 cfg0 = V_LDM(cfg);
	usb_v4 cap0 = V_LD(ld[L_CAP0]), cap1 = V_LD(ld[L_CAP1]), g1 = V_LD(ld[L_G1]), g2 = V_LD(ld[L_G2]);
	usb_v4 nc = V_LD(ld[L_NC]);
	const float ec = s_exp_chan, en4 = s_exp_noise4, ef = s_exp_final;
	uint32_t nshift = u->noise_shift;
	uint8_t nstate = u->noise_state;
	int32_t nsub = u->noise_subcount;
	float ns = (float)nstate;
	usb_s nsk = S_DUP(ns * 0.1848f);
	usb_s ncr = S_DUP(u->noise_cr), fcap = S_DUP(u->final_cap), acc = S_DUP(u->acc);
	int acc_n = u->acc_n;
	float nvb[USB_CHUNK];
	while (u->snd_tick < tick) {
		const int64_t left = tick - u->snd_tick;
		int n = span_ticks(u, left > USB_CHUNK ? USB_CHUNK : (int)left);
		const int exact = n == 0;
		if (exact) {   // (a tick whose clocks may change an output: MAME's steps, then the filters with the new outputs)
			clock_tick(u);
			n = 1;
			out_load(u, ld);
			o0 = V_LD(ld[L_O0]);
			o1 = V_LD(ld[L_O1]);
			e1 = V_LD(ld[L_E1]);
			e2 = V_LD(ld[L_E2]);
		}
		for (int i = 0; i < n; i++) {
			if (nsub-- == 0) {
				nshift = (nshift << 1) | (((nshift >> 13) ^ (nshift >> 16)) & 1);
				nstate = (uint8_t)((nshift >> 16) & 1);
				nsub += USB_NOISE_DIV;
				ns = (float)nstate;
				nsk = S_DUP(ns * 0.1848f);
			}
			// (noise_cap[k] = a * noise_cap[k] + ns * b; noiseval = cap 0 + cap 1 + cap 2 + ns * 0.1848, step_cr)
			nc = V_ADD(V_MUL(na, nc), V_MULN(nb, ns));
			const usb_s r = S_SUB(S_ADD(S_SUM3(nc), nsk), ncr);
			ncr = S_ADD(ncr, S_MULN(r, en4));
			S_ST(&nvb[i], S_MULN(r, 0.075f));
		}
		for (int i = 0; i < n; i++) {
			// the groups: chan0 + chan1 (r * env * (1 / 100) each), then config 0 or 1
			const usb_v4 r0 = V_SUB(o0, cap0);
			cap0 = V_ADD(cap0, V_MULN(r0, ec));
			const usb_v4 r1 = V_SUB(o1, cap1);
			cap1 = V_ADD(cap1, V_MULN(r1, ec));
			const usb_v4 chs = V_ADD(V_MULN(V_MUL(r0, env0), 1.0f / 100.0f), V_MULN(V_MUL(r1, env1), 1.0f / 100.0f));
			const usb_v4 nv = V_LDDUP(&nvb[i]);
			// (config 1: mix = chan0 + chan1 - noiseval * env2 * (1 / 33), gate1 in = -mix; config 0: in = noiseval)
			const usb_v4 m1 = V_SUB(chs, V_MULN(V_MUL(nv, env2), 1.0f / 33.0f));
			g1 = V_ADD(g1, V_MUL(V_SUB(V_SEL(cfg0, nv, V_NEG(m1)), g1), e1));
			g2 = V_ADD(g2, V_MUL(V_SUB(g1, g2), e2));
			// (config 0: chan0 + chan1 + gate2 * -1.56 * env2 * (1 / 33); config 1: gate2 * 1.56)
			const usb_v4 mix =
				V_SEL(cfg0, V_ADD(chs, V_MULN(V_MUL(V_MULN(g2, -1.56f), env2), 1.0f / 33.0f)), V_MULN(g2, 1.56f));
			// (sample = 0 + mix 0 + mix 1 + mix 2; the final filter)
			const usb_s rf = S_SUB(S_SUM3Z(mix), fcap);
			fcap = S_ADD(fcap, S_MULN(rf, ef));
			acc = S_ADD(acc, S_MULN(rf, 0.1f));
			if (++acc_n == USB_DECIM) {
				const int32_t v = (int32_t)(S_GET(acc) * (32768.0f / USB_DECIM));
				acc = S_DUP(0.0f);
				acc_n = 0;
				if (u->put)
					u->put(v);
			}
		}
		u->snd_tick += n;
		if (!exact)
			counters_bulk(u, n);
	}
	V_ST(ld[L_CAP0], cap0);
	V_ST(ld[L_CAP1], cap1);
	V_ST(ld[L_G1], g1);
	V_ST(ld[L_G2], g2);
	V_ST(ld[L_NC], nc);
	for (int g = 0; g < 3; g++) {
		usb_group *gr = &u->grp[g];
		gr->chan_cap[0] = ld[L_CAP0][g];
		gr->chan_cap[1] = ld[L_CAP1][g];
		gr->gate1_cap = ld[L_G1][g];
		gr->gate2_cap = ld[L_G2][g];
		u->noise_cap[g] = ld[L_NC][g];
	}
	u->noise_shift = nshift;
	u->noise_state = nstate;
	u->noise_subcount = nsub;
	u->noise_cr = S_GET(ncr);
	u->final_cap = S_GET(fcap);
	u->acc = S_GET(acc);
	u->acc_n = acc_n;
}

// ---- the fast way (the default): the filters in closed form between their inputs' changes ----
// Every filter is linear and of the first order. Between two changes of their inputs (a noise clock every
// USB_NOISE_DIV ticks, an 8253 output change, an output sample's end) a segment of ticks goes in one step:
//  - the noise filters (a constant noise level in): nc_k(n) = F_k + (nc_k - F_k) * na_k^n, and the high-pass after
//    them a sum of the same exponentials and its own, so the noise output a sum of four exponentials q_m * mu_m^t;
//  - the channel filters (a constant 8253 output in): r(t) = r(0) * (1 - exp_chan)^t, their sum chs(t) = C * that;
//  - each group's two gate filters: linear in their start values and in their input (noise output and chs, the
//    configuration's mix of them), so tables (built at init in double) of their response (gate 1, gate 2 and the sum
//    of gate 2 over the segment) to each start value and to each exponential input, by the segment's length;
//  - the final filter (a DC block, ~0.5 s) is held over an output sample's ticks and moved on at its end.
// The same sound as the tick by tick way up to the float rounding and that hold (PERF.md "12-06 Sega USB 2").
#define USB_SEG_MAX USB_NOISE_DIV   // (a segment never spans a noise clock)
enum { T_G1, T_G2, T_CHS, T_N0, T_COLS = T_N0 + 4 };
static float s_tg[2][USB_SEG_MAX + 1][T_COLS][4];   // [channel 2's output][ticks][input]: gate 1, gate 2, sum of gate 2
static float s_npow[USB_SEG_MAX + 1][4];             // the noise output's exponentials (na_0..2, 1 - exp_noise4)^n
static float s_cpow[USB_SEG_MAX + 1], s_csum[USB_SEG_MAX + 1];   // (1 - exp_chan)^n, its sum over n ticks
static float s_nfk[3], s_ne[3], s_nq[3], s_nk;      // (per unit noise level: F_k, E_k / D_k, q_k / D_k; sum of F + 0.1848)
static int s_exact;

static void fast_init(void)
{
	static const float na[3] = { 0.99765f, 0.96300f, 0.57000f }, nb[3] = { 0.0990460f, 0.2965164f, 1.0526913f };
	const double l4 = 1.0 - (double)s_exp_noise4, lc = 1.0 - (double)s_exp_chan;
	double mu[4], nk = 0.1848f;
	// the noise: nc_k(j) = F_k + D_k * na_k^(j + 1) after tick j; the high-pass's state ncr(j) = K + sum E_k na_k^j + G l4^j
	// (K = sum F + 0.1848 ns, E_k = exp_noise4 na_k D_k / (na_k - l4)); its output 0.075 * (sum nc + 0.1848 ns - ncr)
	for (int k = 0; k < 3; k++) {
		const double e = (double)s_exp_noise4 * na[k] / (na[k] - l4), f = nb[k] / (1.0 - na[k]);
		s_nfk[k] = (float)f;
		s_ne[k] = (float)e;
		s_nq[k] = (float)(0.075 * (na[k] - e));
		nk += f;
		mu[k] = na[k];
	}
	s_nk = (float)nk;
	mu[3] = l4;
	for (int n = 0; n <= USB_SEG_MAX; n++) {
		double s = 0;
		for (int m = 0; m < 4; m++)
			s_npow[n][m] = (float)pow(mu[m], n);
		for (int t = 0; t < n; t++)
			s += pow(lc, t);
		s_cpow[n] = (float)pow(lc, n);
		s_csum[n] = (float)s;
	}
	for (int c = 0; c < 2; c++) {
		const double e1 = s_exp_gate1[c], e2 = s_exp_gate2[c];
		for (int col = 0; col < T_COLS; col++) {
			const double rate = col == T_CHS ? lc : col >= T_N0 ? mu[col - T_N0] : 0;
			double g1 = col == T_G1, g2 = col == T_G2, sum = 0, in = col >= T_CHS ? 1.0 : 0.0;
			for (int n = 0;; n++) {
				s_tg[c][n][col][0] = (float)g1;
				s_tg[c][n][col][1] = (float)g2;
				s_tg[c][n][col][2] = (float)sum;
				s_tg[c][n][col][3] = 0;
				if (n == USB_SEG_MAX)
					break;
				g1 += (in - g1) * e1;
				g2 += (g1 - g2) * e2;
				sum += g2;
				in *= rate;
			}
		}
	}
}

static void sound_to_fast(usb_t *u, int64_t tick)
{
	float nc[3], cap0[3], cap1[3], gst[3][4];
	usb_v4 gy[3];
	for (int g = 0; g < 3; g++) {
		nc[g] = u->noise_cap[g];
		cap0[g] = u->grp[g].chan_cap[0];
		cap1[g] = u->grp[g].chan_cap[1];
		gst[g][0] = u->grp[g].gate1_cap;
		gst[g][1] = u->grp[g].gate2_cap;
		gst[g][2] = gst[g][3] = 0.0f;
		gy[g] = V_LD(gst[g]);
	}
	float ncr = u->noise_cr, fcap = u->final_cap, acc = u->acc;
	const float ef10 = s_exp_final * 10.0f;
	uint32_t nshift = u->noise_shift;
	uint8_t nstate = u->noise_state;
	int32_t nsub = u->noise_subcount;
	int acc_n = u->acc_n;
	// the 8253 channels each on their own: moved on (chan_adv) up to a tick that may change its output (ev), that tick
	// MAME's way (chan_tick), the next such tick found (chan_span)
	int64_t now = u->snd_tick, base[9], ev[9], evmin = INT64_MAX;
	for (int i = 0; i < 9; i++) {
		base[i] = now;
		ev[i] = now + chan_span(&u->grp[i / 3].chan[i % 3], i % 3 == 2);
		if (ev[i] < evmin)
			evmin = ev[i];
	}
	while (now < tick) {
		if (nsub <= 0) {   // (the noise clock at this tick; nsub counts the ticks to the next)
			nshift = (nshift << 1) | (((nshift >> 13) ^ (nshift >> 16)) & 1);
			nstate = (uint8_t)((nshift >> 16) & 1);
			nsub += USB_NOISE_DIV;
		}
		if (evmin == now) {   // (this tick's clocks may change an output)
			evmin = INT64_MAX;
			for (int i = 0; i < 9; i++) {
				if (ev[i] == now) {
					usb_chan *ch = &u->grp[i / 3].chan[i % 3];
					chan_adv(ch, i % 3 == 2, now - base[i]);
					chan_tick(ch, i % 3 == 2);
					base[i] = now + 1;
					ev[i] = now + 1 + chan_span(ch, i % 3 == 2);
				}
				if (ev[i] < evmin)
					evmin = ev[i];
			}
		}
		int n = nsub < USB_DECIM - acc_n ? nsub : USB_DECIM - acc_n;
		if (tick - now < n)
			n = (int)(tick - now);
		if (evmin - now < n)
			n = (int)(evmin - now);
		// the noise: its output's exponentials from here (q), its filters n ticks on
		float q[4];
		{
			const float *p = s_npow[n];
			const float k0 = nstate ? s_nk : 0.0f;
			float d[3], e[3];
			for (int k = 0; k < 3; k++) {
				const float f = nstate ? s_nfk[k] : 0.0f;
				d[k] = nc[k] - f;
				e[k] = s_ne[k] * d[k];
				q[k] = s_nq[k] * d[k];
				nc[k] = f + d[k] * p[k];
			}
			const float gg = ncr - k0 - (e[0] + e[1] + e[2]);
			q[3] = -0.075f * gg;
			ncr = k0 + e[0] * p[0] + e[1] * p[1] + e[2] * p[2] + gg * p[3];
		}
		// the noise output's part in the gate filters, for either rate
		usb_v4 nv[2];
		for (int c = 0; c < 2; c++) {
			const float(*t)[4] = s_tg[c][n];
			nv[c] = V_ADD(V_ADD(V_MULN(V_LD(t[T_N0]), q[0]), V_MULN(V_LD(t[T_N0 + 1]), q[1])),
				V_ADD(V_MULN(V_LD(t[T_N0 + 2]), q[2]), V_MULN(V_LD(t[T_N0 + 3]), q[3])));
		}
		float smix = 0;
		usb_v4 sv = V_DUP(0.0f);   // (lane 2: the groups' gate 2 parts of the mix)
		for (int g = 0; g < 3; g++) {
			const usb_group *gr = &u->grp[g];
			const float o0 = (float)gr->chan[0].output, o1 = (float)gr->chan[1].output;
			const int c = gr->chan[2].output != 0;
			const float r0 = o0 - cap0[g], r1 = o1 - cap1[g];
			const float cc = r0 * gr->env[0] * (1.0f / 100.0f) + r1 * gr->env[1] * (1.0f / 100.0f);
			cap0[g] = o0 - r0 * s_cpow[n];
			cap1[g] = o1 - r1 * s_cpow[n];
			// (config 0: gate 1 in = noise, mix = chs - 1.56 * env2 / 33 * gate 2; config 1: gate 1 in =
			// env2 / 33 * noise - chs, mix = 1.56 * gate 2)
			const float(*t)[4] = s_tg[c][n];
			const float e2 = gr->env[2] * (1.0f / 33.0f);
			// (the gates' state stays in a vector: lane 0 gate 1, lane 1 gate 2)
			usb_v4 y = V_ADD(V_MUL_L0(V_LD(t[T_G1]), gy[g]), V_MUL_L1(V_LD(t[T_G2]), gy[g]));
			if (gr->config == 0) {
				y = V_ADD(y, nv[c]);
				smix += cc * s_csum[n];
				sv = V_ADD(sv, V_MULN(y, -1.56f * e2));
			} else {
				y = V_ADD(y, V_ADD(V_MULN(nv[c], e2), V_MULN(V_LD(t[T_CHS]), -cc)));
				sv = V_ADD(sv, V_MULN(y, 1.56f));
			}
			gy[g] = y;
		}
		smix += V_GET(sv, 2);
		// the final filter: held over the sample
		acc += 0.1f * (smix - (float)n * fcap);
		acc_n += n;
		if (acc_n == USB_DECIM) {
			const int32_t v = (int32_t)(acc * (32768.0f / USB_DECIM));
			fcap += acc * ef10;
			acc = 0.0f;
			acc_n = 0;
			if (u->put)
				u->put(v);
		}
		nsub -= n;
		now += n;
	}
	u->snd_tick = now;
	for (int i = 0; i < 9; i++)
		chan_adv(&u->grp[i / 3].chan[i % 3], i % 3 == 2, now - base[i]);
	for (int g = 0; g < 3; g++) {
		u->noise_cap[g] = nc[g];
		u->grp[g].chan_cap[0] = cap0[g];
		u->grp[g].chan_cap[1] = cap1[g];
		V_ST(gst[g], gy[g]);
		u->grp[g].gate1_cap = gst[g][0];
		u->grp[g].gate2_cap = gst[g][1];
	}
	u->noise_shift = nshift;
	u->noise_state = nstate;
	u->noise_subcount = nsub;
	u->noise_cr = ncr;
	u->final_cap = fcap;
	u->acc = acc;
	u->acc_n = acc_n;
}

static void sound_to(usb_t *u, int64_t tick)
{
	if (u->snd_tick >= tick)
		return;
	if (s_exact)
		sound_to_exact(u, tick);
	else
		sound_to_fast(u, tick);
}

// ---- the timers and envelopes (timer_w / env_w) ----
static void timer_w(usb_t *u, int which, int offset, uint8_t data)
{
	usb_group *g = &u->grp[which];
	if (offset < 3) {
		usb_chan *ch = &g->chan[offset];
		const int was_holding = ch->holding;
		switch (ch->latchmode) {
		case 1: ch->count = data; ch->holding = 0; break;
		case 2: ch->count = (uint16_t)(data << 8); ch->holding = 0; break;
		case 3:
			if (ch->latchtoggle == 0) {
				ch->count = (uint16_t)((ch->count & 0xff00) | data);
				ch->latchtoggle = 1;
			} else {
				ch->count = (uint16_t)((ch->count & 0x00ff) | (data << 8));
				ch->holding = 0;
				ch->latchtoggle = 0;
			}
			break;
		}
		if (was_holding && !ch->holding)
			ch->remain = 1;
	} else if (((data & 0xc0) >> 6) < 3) {
		usb_chan *ch = &g->chan[(data & 0xc0) >> 6];
		ch->holding = 1;
		ch->latchmode = (data >> 4) & 3;
		ch->clockmode = (data >> 1) & 7;
		ch->bcdmode = data & 1;
		ch->latchtoggle = 0;
		ch->output = ch->clockmode == 1;
	}
}

// a write to the sound's registers (work RAM 00-17: the 8253s, the envelopes, the configuration)
static void sound_w(usb_t *u, int offset, uint8_t data)
{
	const int grp = offset >> 3;
	if (!(offset & 4))
		timer_w(u, grp, offset & 3, data);
	else if ((offset & 3) < 3)
		u->grp[grp].env[offset & 3] = (float)data;
	else
		u->grp[grp].config = data & 1;
}

// ---- the sound on the rbx_aux worker (usb_set_thread) ----
// The queue: the sound to a time, then a register write there (offset < 0: none). The board's side fills it, the
// worker's job empties it in order: the same calls in the same order as the serial way
#define USB_RING 4096
#define USB_PUSH_TICKS 4096   // (usb_run_to queues the sound up to its time at most this often: ~2 ms)
typedef struct {
	int64_t tick;
	int32_t offset;
	uint8_t data;
} usb_ev;
static usb_ev s_ring[USB_RING];
static unsigned s_head, s_tail;   // (the board's side, the worker's)
static usb_t *s_tu;

static void usb_job(void)
{
	usb_t *u = s_tu;
	unsigned t = s_tail;
	const unsigned h = __atomic_load_n(&s_head, __ATOMIC_ACQUIRE);
	if (!u)
		return;
	while (t != h) {
		const usb_ev *e = &s_ring[t % USB_RING];
		sound_to(u, e->tick);
		if (e->offset >= 0)
			sound_w(u, e->offset, e->data);
		t++;
		__atomic_store_n(&s_tail, t, __ATOMIC_RELEASE);
	}
}

static void ev_push(usb_t *u, int64_t tick, int offset, uint8_t data)
{
	if (s_head - __atomic_load_n(&s_tail, __ATOMIC_ACQUIRE) >= USB_RING)
		rbx_aux_sync();
	usb_ev *e = &s_ring[s_head % USB_RING];
	e->tick = tick;
	e->offset = offset;
	e->data = data;
	__atomic_store_n(&s_head, s_head + 1, __ATOMIC_RELEASE);
	u->pushed = tick;
	rbx_aux_kick();
}

void usb_flush(usb_t *u)
{
	if (!u->threaded)
		return;
	if (u->snd_target > u->pushed)
		ev_push(u, u->snd_target, -1, 0);
	rbx_aux_sync();
}

void usb_set_thread(usb_t *u, int on)
{
	if (on && getenv("RBX_USB_NOTHREAD"))
		on = 0;
	if (!on) {
		if (u->threaded) {
			usb_flush(u);
			rbx_aux_set_job(NULL);   // (syncs first)
			s_tu = NULL;
			u->threaded = 0;
		}
		return;
	}
	s_head = s_tail = 0;
	s_tu = u;
	u->pushed = u->snd_target = u->snd_tick;
	u->threaded = 1;
	rbx_aux_set_job(usb_job);
	rbx_aux_set_spin(200);
}

// ---- the I8035 ----
static int64_t cpu_now(usb_t *u) { return u->slice_tick + (int64_t)(u->slice_req - u->cpu.icount) * 5; }

static void t1_to(usb_t *u, int64_t tick)   // (increment_t1_clock_timer_cb every 256 ticks)
{
	while (u->t1_next <= tick) {
		if (!(u->last_p2 & 0x80))
			u->t1_clock++;
		u->t1_next += 256;
	}
}

static uint8_t c_port_r(void *user, int port)
{
	usb_t *u = (usb_t *)user;
	return port == 1 ? (uint8_t)(u->in_latch & 0x7f) : 0xff;
}
static void c_port_w(void *user, int port, uint8_t data)
{
	usb_t *u = (usb_t *)user;
	if (port == 1) {
		u->out_latch = (uint8_t)((u->out_latch & 0xfe) | (data >> 7));
		return;
	}
	t1_to(u, cpu_now(u));
	const uint8_t old = u->last_p2;
	u->last_p2 = data;
	u->work_bank = data & 3;
	u->out_latch = (uint8_t)(((data & 0x40) << 1) | (u->out_latch & 0x7f));
	if ((data & 0x40) == 0)
		u->in_latch = 0;
	if ((old & 0x80) && !(data & 0x80))
		u->t1_clock = 0;
}
static int c_test_r(void *user, int t)
{
	usb_t *u = (usb_t *)user;
	if (t != 1)
		return 0;
	t1_to(u, cpu_now(u));
	return (u->t1_clock & u->t1_mask) != 0;
}
static uint8_t c_ext_r(void *user, uint8_t a)
{
	usb_t *u = (usb_t *)user;
	return u->work_ram[a + 256 * u->work_bank];
}
static void c_ext_w(void *user, uint8_t a, uint8_t data)
{
	usb_t *u = (usb_t *)user;
	const int offset = a + 256 * u->work_bank;
	u->work_ram[offset] = data;
	if (offset >= 0x18)
		return;
	if (u->threaded) {
		// (at the sound's time as the serial way has it: the latest of the board's times so far, a write a few ticks
		// behind the last usb_run_to — the I8035 stops on a whole machine cycle — lands there)
		const int64_t t = cpu_now(u);
		if (u->snd_target < t)
			u->snd_target = t;
		ev_push(u, u->snd_target, offset, data);
		return;
	}
	sound_to(u, cpu_now(u));   // (m_stream->update())
	sound_w(u, offset, data);
}

static void cpu_config(usb_t *u)
{
	u->cpu.rom = u->rom;
	u->cpu.rom_mask = 0xfff;
	u->cpu.userdata = u;
	u->cpu.port_r = c_port_r;
	u->cpu.port_w = c_port_w;
	u->cpu.test_r = c_test_r;
	u->cpu.ext_r = c_ext_r;
	u->cpu.ext_w = c_ext_w;
}

void usb_init(usb_t *u, const uint8_t *rom, void (*put)(int32_t))
{
	memset(u, 0, sizeof(*u));
	u->rom = rom;
	u->put = put;
	mcs48_init(&u->cpu, MCS48_I8035);
	cpu_config(u);
	s_exp_chan = rc_exp(10e3, 1e-6);
	s_exp_gate1[0] = rc_exp(100e3, 0.01e-6);
	s_exp_gate1[1] = rc_exp(1e3, 0.01e-6);
	s_exp_gate2[0] = rc_exp(2 * 100e3, 0.01e-6);
	s_exp_gate2[1] = rc_exp(2 * 1e3, 0.01e-6);
	s_exp_noise4 = rc_exp(33e3, 0.1e-6);
	s_exp_final = rc_exp(100e3, 4.7e-6);
	s_exact = getenv("RBX_USB_EXACT") != NULL;
	fast_init();
}

void usb_restore(usb_t *u)
{
	usb_flush(u);   // (the worker idle: the state was loaded under it before, at a frame's end)
	cpu_config(u);
	u->pushed = u->snd_target = u->snd_tick;
}

void usb_reset(usb_t *u)
{
	usb_flush(u);
	u->pushed = u->snd_target = 0;
	memset(&u->state_begin, 0, USB_STATE_SIZE);
	u->noise_shift = 0x15555;
	u->t1_mask = 0x10;
	u->in_reset = 1;   // (device_reset: the I8035 held in reset)
	u->t1_next = 256;
	mcs48_reset(&u->cpu);
}

void usb_run_to(usb_t *u, int64_t tick)
{
	if (u->in_reset) {
		if (u->cpu_tick < tick)
			u->cpu_tick = tick;
	} else {
		while (u->cpu_tick + 5 <= tick) {
			const int n = (int)((tick - u->cpu_tick) / 5);
			u->slice_tick = u->cpu_tick;
			u->slice_req = n;
			const int ran = mcs48_execute(&u->cpu, n);
			u->cpu_tick += (int64_t)ran * 5;
		}
		u->slice_req = u->cpu.icount = 0;
		u->slice_tick = u->cpu_tick;
	}
	t1_to(u, tick);
	if (u->threaded) {
		if (u->snd_target < tick)
			u->snd_target = tick;
		if (u->snd_target - u->pushed >= USB_PUSH_TICKS)
			ev_push(u, u->snd_target, -1, 0);
	} else
		sound_to(u, tick);
}

uint8_t usb_status_r(usb_t *u, int64_t tick)
{
	usb_run_to(u, tick);
	return (uint8_t)((u->out_latch & 0x81) | (u->in_latch & 0x7e));
}

void usb_data_w(usb_t *u, int64_t tick, uint8_t data)
{
	usb_run_to(u, tick);
	// (delayed_usb_data_w) bit 7: the I8035's RESET line
	const int rst = (data & 0x80) != 0;
	if (rst && !u->in_reset)
		mcs48_reset(&u->cpu);
	u->in_reset = (uint8_t)rst;
	if ((u->last_p2 & 0x40) == 0)
		data &= 0x80;
	u->in_latch = data;
}

void usb_rebase(usb_t *u, int64_t ticks)
{
	usb_flush(u);
	u->pushed -= ticks;
	u->snd_target -= ticks;
	u->cpu_tick -= ticks;
	u->snd_tick -= ticks;
	u->t1_next -= ticks;
	u->slice_tick -= ticks;
}
