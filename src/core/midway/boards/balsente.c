/*  Bally/Sente SAC-1 (Chicken Shift, Goalie Ghost, Hat Trick, Team Hat Trick, Off the Wall, Snake Pit, Snacks'n
    Jaxson, Stocker, Trivial Pursuit, Gimme A Break, Mini Golf, Toggle, Night Stocker, Street Football, Spiker,
    Stompin', Name That Tune, Grudge Match, Rescue Raider, the Sente diagnostic cartridge). Ported from MAME 0.289
    src/mame/bally/balsente.cpp, balsente_m.cpp, balsente_v.cpp (BSD-3-Clause, copyright-holders: Aaron Giles) and
    src/mame/bally/sente6vb.cpp (the 6VB sound board; BSD-3-Clause, copyright-holders: Aaron Giles), with the parts of
    src/devices/machine/6850acia.cpp (BSD-3-Clause, copyright-holders: smf), machine/x2212.cpp (BSD-3-Clause,
    copyright-holders: smf, Barry Rodewald), machine/74259.cpp (the LS259 output latch; BSD-3-Clause, copyright-
    holders: AJR) and sound/mm5837.cpp (the noise source; BSD-3-Clause, copyright-holders: Dirk Best) the board uses.
    The 8253 and the CEM3394 voices are machine/pit8253.c and sound/cem3394.c.
    This file is part of ReBOX. GPL-2.0-or-later.

    Main board: an MC6809E at 1.25 MHz (20 MHz / 16), a 256 x 240 4 bpp bitmap (two pixels a byte) with 40 16 x 16
    sprites whose pens combine with the bitmap pixel under them (256 of 1024 colours, the bank switched between lines:
    MAME's partial update), IRQ at lines 64, 128, 192, 256 (off at the line's hblank), the ADC (50 us), two X2212
    NOVRAMs, ROM banking from the cartridge. A 6850 ACIA talks to the 6VB sound board's: a Z80 at 4 MHz, its own
    6850, an 8253 (counter 0 clocked through a flip-flop at the loudest voice's frequency for calibration, counter 2 the
    IRQ), a 12-bit DAC setting the control voltages of six CEM3394 voices, an MM5837 noise source (AC coupled) into
    their external inputs.
    The serial link is modelled a byte at a time (MAME shifts the bits through both ACIAs at 500 kHz): a byte written
    to an ACIA starts at its next transmit clock edge (TDRE set), and lands in the other ACIA (RDRF) when that
    receiver would have sampled its last data bit; both CPUs run in slices of one scanline, shorter than a byte.
    Not done: Shrike Avenger's 68000 and motion board, the Maibesa Trivial Pursuit boards (MAME: not working), the
    lamps and coin counters.
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/pit8253.h"
#include "../../sound/cem3394.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// time in 20 MHz master clocks
#define U_MAIN 16                     // 6809E at 1.25 MHz
#define U_Z80 5                       // Z80 at 4 MHz
#define U_PIT 10                      // the 8253's CLK1 / CLK2 at 2 MHz
#define U_UART 40                     // the 500 kHz serial clock
#define U_LINE 1280                   // 320 pixels at 5 MHz
#define LINES 264
#define FRAME (U_LINE * LINES)        // 337920: 59.186 Hz
#define FPS_MHZ 59186
#define HBSTART 256
#define VBEND 16
#define VBSTART 256
#define VIS_W 256
#define VIS_H 240
#define SLICE U_LINE                  // the two CPUs' lockstep (shorter than any byte on the serial link)
#define RATE 48000                    // the voices' rate (MAME's 48 kHz); one sample = 1250 / 3 master clocks
#define NOISE_HZ 17293                // mm5837_source::frequency(-8.0)
#define MIXN 2048
#define NEVER INT64_MAX
#define POLY17_SIZE ((1 << 17) - 1)

enum { M_BALSENTE, M_TEAMHT, M_GRUDGE, M_ST1002, M_SPIKER, M_RESCRAID, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "balsente", "teamht", "grudge", "st1002", "spiker", "rescraid" };

#define EXPAND_ALL  0x00
#define EXPAND_NONE 0x3f
#define SWAP_HALVES 0x80
static const struct { const char *name; uint8_t mask, shooter, adc_shift; } s_inits[] = {
	{ "sentetst", EXPAND_ALL, 0, 0 }, { "cshift", EXPAND_ALL, 0, 0 }, { "gghost", EXPAND_ALL, 0, 1 },
	{ "hattrick", EXPAND_ALL, 0, 0 }, { "otwalls", EXPAND_ALL, 0, 0 }, { "snakepit", EXPAND_ALL, 0, 1 },
	{ "snakjack", EXPAND_ALL, 0, 1 }, { "stocker", EXPAND_ALL, 0, 0 }, { "triviag1", EXPAND_ALL, 0, 0 },
	{ "triviag2", EXPAND_NONE, 0, 0 }, { "triviaes", EXPAND_NONE | SWAP_HALVES, 0, 0 },
	{ "triviaes2", EXPAND_NONE, 0, 0 }, { "gimeabrk", EXPAND_ALL, 0, 1 }, { "minigolf", EXPAND_NONE, 0, 2 },
	{ "minigolf2", 0x0c, 0, 2 }, { "toggle", EXPAND_ALL, 0, 0 }, { "nametune", EXPAND_NONE | SWAP_HALVES, 0, 0 },
	{ "nstocker", EXPAND_NONE | SWAP_HALVES, 1, 1 }, { "sfootbal", EXPAND_ALL | SWAP_HALVES, 0, 0 },
	{ "spiker", EXPAND_ALL | SWAP_HALVES, 0, 1 }, { "stompin", 0x0c | SWAP_HALVES, 0, 32 },
	{ "rescraid", EXPAND_NONE, 0, 0 }, { "grudge", EXPAND_NONE, 0, 0 }, { "shrike", EXPAND_ALL, 0, 32 },
};
#define N_INITS ((int)(sizeof(s_inits) / sizeof(s_inits[0])))

// the 6850 ACIA (one each end of the link)
#define SR_RDRF 0x01
#define SR_TDRE 0x02
#define SR_OVRN 0x20
#define SR_IRQ 0x80
typedef struct {
	uint8_t status, tdr, rdr, divide, bits, parity, stopbits;
	uint8_t tx_irq_enable, rx_irq_enable, overrun_pending, irq, pad_;
	int64_t tx_start;                 // the pending transmission's start bit (NEVER: none)
	int64_t tx_free;                  // the transmitter is back in its start state after this
	int nq;
	int64_t rx_t[4];                  // bytes on their way in (their RDRF time)
	uint8_t rx_v[4];
} acia_t;
enum { A_MAIN, A_SND };

static int s_m, s_init;
static int s_shooter, s_adc_shift;
static uint8_t *s_rom, *s_gfx, *s_srom;
static uint32_t s_rom_size, s_gfx_size, s_srom_size;
static const uint8_t *s_bank_ab[16], *s_bank_cd[16], *s_bank_ef[2];
static uint8_t *s_rand17;
static int s_port_swh, s_port_swg, s_port_in0, s_port_in1, s_port_an[4], s_port_fakex, s_port_fakey, s_port_ex[4];
static m6809_t s_main;
static z80 s_snd;
static const uint8_t *s_zmap[256];
static char s_nv_path[512];

static struct bs_state {
	uint8_t ram[0x800], vram[0x7800], pal[0x1000];
	uint8_t snd_ram[0x4000];
	uint8_t nov_sram[2][256], nov_e2[2][256];
	uint8_t bank_ab, bank_cd, bank_ef, palettebank_vis;
	uint8_t line_bank[VIS_H];
	int bank_upto;
	uint8_t outlatch, nov_recall[2];
	// main board
	int64_t now;                      // (master clocks: both CPUs have run up to here)
	int64_t vb_next;                  // (the next vblank's start)
	int64_t irq_t, irq_off_t;
	int irq_param;
	int64_t adc_t;
	int adc_which;
	uint8_t adc_value, nstocker_bits, shooter_x, shooter_y;
	uint8_t spiker_expand_color, spiker_expand_bgcolor, spiker_expand_bits, grudge_steering_result;
	uint8_t grudge_last_steering[3], teamht_input;
	int8_t analog[4];
	acia_t acia[2];
	// the 6VB sound board
	int64_t snd_base;                 // (the Z80's cycle 0 in master clocks)
	int z80_int;                      // (the 8253's OUT2)
	uint8_t counter_control, counter_0_ff, counter_0_out, counter_0_timer_active;
	uint8_t dac_register, chip_select, uint_, nmi_line;
	uint16_t dac_value;
	double ff_t, ff_period;           // (the flip-flop's clock: the loudest voice's frequency)
	pit8253_t pit;
	cem3394_t cem[6];
	uint32_t noise_shift;
	float noise_val, noise_mem, noise_k;
	uint32_t noise_frac;
	// the voices' output: samples made up to aud_n (aud_n0 at master clock aud_base, a multiple of 1250)
	int64_t aud_base, aud_n0, aud_n;
	int n_mix;
	float mix[MIXN];
	float ext[MIXN * 2];
	uint8_t state_end;
} *b;

static struct {
	uint8_t vram[0x8000];             // (padded: the sprites read the bitmap under them up to 8 pixels past the end)
	uint8_t spr[0x100];
	uint32_t pal[1024];
	uint8_t line_bank[VIS_H];
} *s_snap;

// ---- the ACIAs ----
static void main_firq(void);
static void snd_uint(void);

static void acia_update_irq(int w)
{
	acia_t *a = &b->acia[w];
	const int tx = a->tx_irq_enable && a->divide && (a->status & SR_TDRE);
	const int rx = a->rx_irq_enable && a->divide && (a->status & SR_RDRF);
	const uint8_t irq = (uint8_t)(tx || rx);
	if (irq)
		a->status |= SR_IRQ;
	else
		a->status &= (uint8_t)~SR_IRQ;
	if (irq != a->irq) {
		a->irq = irq;
		if (w == A_MAIN)
			main_firq();
		else
			snd_uint();
	}
}

// the transmit edges: the main ACIA's on the serial clock's rising edges (its clock is inverted), the sound board's
// on the falling ones; a receiver samples on the other edge
static int64_t next_edge(int64_t t, int phase)   // (the first edge after t)
{
	int64_t e = (t - phase) / U_UART * U_UART + phase;
	while (e <= t)
		e += U_UART;
	return e;
}

static void acia_ctrl_w(int w, uint8_t data)
{
	static const uint8_t divs[4] = { 1, 16, 64, 0 };
	static const uint8_t wsel[8][3] = { { 7, 1, 2 }, { 7, 1, 2 }, { 7, 1, 1 }, { 7, 1, 1 },
	                                    { 8, 0, 2 }, { 8, 0, 1 }, { 8, 1, 1 }, { 8, 1, 1 } };
	acia_t *a = &b->acia[w];
	a->divide = divs[data & 3];
	a->bits = wsel[(data >> 2) & 7][0];
	a->parity = wsel[(data >> 2) & 7][1];
	a->stopbits = wsel[(data >> 2) & 7][2];
	a->tx_irq_enable = ((data >> 5) & 3) == 1;
	a->rx_irq_enable = (data >> 7) & 1;
	if (a->divide == 0) {   // master reset
		a->overrun_pending = 0;
		a->tx_start = NEVER;
		a->status |= SR_TDRE;
		a->status &= SR_TDRE;
	}
	acia_update_irq(w);
}

static void acia_data_w(int w, uint8_t data, int64_t now)
{
	acia_t *a = &b->acia[w];
	if (a->divide) {
		a->tdr = data;
		a->status &= (uint8_t)~SR_TDRE;
		if (a->tx_start == NEVER) {
			const int phase = w == A_MAIN ? 0 : U_UART / 2;
			int64_t t = next_edge(now, phase);
			if (t <= a->tx_free)
				t = next_edge(a->tx_free, phase);
			a->tx_start = t;
		}
	}
	acia_update_irq(w);
}

static uint8_t acia_status_r(int w)
{
	const acia_t *a = &b->acia[w];
	uint8_t st = a->status;
	if (a->divide == 0)
		st &= (uint8_t)~SR_TDRE;
	return st;
}

static uint8_t acia_data_r(int w)
{
	acia_t *a = &b->acia[w];
	if (a->overrun_pending) {
		a->status |= SR_OVRN;
		a->overrun_pending = 0;
	} else {
		a->status &= (uint8_t)~SR_OVRN;
		a->status &= (uint8_t)~SR_RDRF;
	}
	acia_update_irq(w);
	return a->rdr;
}

static int64_t acia_next(int w)
{
	const acia_t *a = &b->acia[w];
	int64_t t = a->tx_start;
	if (a->nq && a->rx_t[0] < t)
		t = a->rx_t[0];
	return t;
}

// the ACIA's events up to now
static void acia_events(int w, int64_t now)
{
	acia_t *a = &b->acia[w];
	for (;;) {
		const int tx = a->tx_start <= now;
		const int rx = a->nq && a->rx_t[0] <= now;
		if (!tx && !rx)
			break;
		if (tx && (!rx || a->tx_start <= a->rx_t[0])) {
			// the start bit: TDR to the shift register, the byte on its way to the other end
			const int64_t s = a->tx_start;
			a->tx_start = NEVER;
			a->status |= SR_TDRE;
			const int d = a->divide ? a->divide : 1;
			a->tx_free = s + (int64_t)(1 + a->bits + a->parity + a->stopbits) * d * U_UART;
			acia_t *r = &b->acia[w ^ 1];
			const int rd = r->divide ? r->divide : 1;
			// (the main ACIA's start bit is seen by the sound board's receiver on the same edge, the sound board's
			// by the main one's an edge later)
			int64_t e = w == A_MAIN ? s : s + U_UART;
			e += (int64_t)(rd >= 2 ? rd / 2 - 1 : 0) * U_UART;
			e += (int64_t)(r->bits + r->parity) * rd * U_UART;
			uint8_t v = a->tdr;
			if (a->bits == 7)
				v &= 0x7f;
			if (r->nq < 4) {
				r->rx_t[r->nq] = e;
				r->rx_v[r->nq] = v;
				r->nq++;
			}
			acia_update_irq(w);
		} else {
			const uint8_t v = a->rx_v[0];
			a->nq--;
			memmove(a->rx_t, a->rx_t + 1, sizeof(a->rx_t[0]) * (size_t)a->nq);
			memmove(a->rx_v, a->rx_v + 1, (size_t)a->nq);
			if (a->divide) {
				if (a->status & SR_RDRF)
					a->overrun_pending = 1;
				else {
					a->rdr = (a->bits == 7 && a->parity) ? (uint8_t)(v & 0x7f) : v;
					a->status |= SR_RDRF;
				}
				acia_update_irq(w);
			}
		}
	}
}

// ---- the 6VB sound board ----
static inline int64_t snd_time(void) { return b->snd_base + (int64_t)s_snd.cyc * U_Z80; }

static void snd_nmi_update(void)
{
	if (!(b->counter_control & 0x20))
		return;
	if (b->uint_ && !b->nmi_line)
		z80_gen_nmi(&s_snd);
	b->nmi_line = b->uint_;
}
static void snd_uint(void)
{
	b->uint_ = b->acia[A_SND].irq;
	snd_nmi_update();
}

// ---- the voices on the aux worker ----
// The six CEM3394s' samples are made by a job on the rbx_aux worker from a queue: render steps (k samples into
// b->mix at an offset, with the noise's samples copied to a ring) and control writes, in the order the emulation made
// them, so the samples are the same as made in place. The voices' state (b->cem) belongs to the job; the emulation
// keeps a copy (s_ctl) for what it reads (the gains and frequencies of update_counter_0_timer) and applies the writes
// to both. Synced before the mix is read (audio_out), at the reset, the exit and a save state.
enum { VQ_RENDER, VQ_SET, VQ_GAIN };
typedef struct { uint8_t kind, voice, reg; int32_t k, off, ext; double v; } vq_op;
#define VQ_N 4096
#define VQ_EXT (MIXN * 8)
static vq_op s_vq[VQ_N];
static float s_vq_ext[VQ_EXT];
static unsigned s_vq_w, s_vq_r;   // (ops written by the emulation, done by the job; they only grow)
static unsigned s_vq_ew;          // (the next free float of s_vq_ext)
static int s_vq_kicked;           // (samples queued since the last kick)
static cem3394_t s_ctl[6];

static void cem_set(cem3394_t *c, int reg, double voltage)
{
	switch (reg) {
	case 0: cem3394_set_vco_freq_cv(c, voltage); break;
	case 1: cem3394_set_final_gain_cv(c, voltage); break;
	case 2: cem3394_set_filt_res_cv(c, voltage); break;
	case 3: cem3394_set_filt_freq_cv(c, voltage); break;
	case 4: cem3394_set_mixer_balance_cv(c, voltage); break;
	case 5: cem3394_set_mod_amount_cv(c, voltage); break;
	case 6: cem3394_set_pulse_width_cv(c, voltage); break;
	case 7: cem3394_set_wave_select_cv(c, voltage); break;
	}
}

static void vq_job(void)
{
	unsigned r = s_vq_r;
	const unsigned w = __atomic_load_n(&s_vq_w, __ATOMIC_ACQUIRE);
	for (; r != w; r++) {
		const vq_op *o = &s_vq[r % VQ_N];
		switch (o->kind) {
		case VQ_RENDER: {
			float *out = b->mix + o->off;
			memset(out, 0, sizeof(float) * (size_t)o->k);
			for (int v = 0; v < 6; v++)
				cem3394_render(&b->cem[v], o->k, s_vq_ext + o->ext, out, 0.5f);
			break;
		}
		case VQ_SET:
			cem_set(&b->cem[o->voice], o->reg, o->v);
			break;
		default:
			b->cem[o->voice].out_gain = (float)o->v;
			break;
		}
	}
	__atomic_store_n(&s_vq_r, r, __ATOMIC_RELEASE);
}

static void vq_sync(void)
{
	rbx_aux_sync();
	s_vq_kicked = 0;
}

static vq_op *vq_put(void)
{
	if (s_vq_w - __atomic_load_n(&s_vq_r, __ATOMIC_ACQUIRE) >= VQ_N - 1) {
		rbx_aux_kick();
		vq_sync();
	}
	return &s_vq[s_vq_w % VQ_N];
}

static void vq_done(int samples)
{
	__atomic_store_n(&s_vq_w, s_vq_w + 1, __ATOMIC_RELEASE);
	s_vq_kicked += samples;
	if (s_vq_kicked >= 64) {
		rbx_aux_kick();
		s_vq_kicked = 0;
	}
}

// all the queue done, the copy made again from the job's state (after a sync: the reset, a state load)
static void vq_flush(void)
{
	rbx_aux_kick();
	vq_sync();
	s_vq_ew = 0;
	memcpy(s_ctl, b->cem, sizeof(s_ctl));
}

// the voices and the noise up to master clock t
static void audio_to_(int64_t t);
static void audio_to(int64_t t)
{
	const unsigned pa = rbx_prof_enter(RBX_PA_DRV + 0);
	audio_to_(t);
	rbx_prof_leave(pa);
}
static void audio_to_(int64_t t)
{
	int64_t n = b->aud_n0 + (int64_t)((uint32_t)(t - b->aud_base) * 3u / 1250u);
	int k = (int)(n - b->aud_n);
	if (k <= 0)
		return;
	if (b->n_mix + k > MIXN)
		k = MIXN - b->n_mix;
	if (k <= 0) {
		b->aud_n = n;
		return;
	}
	// the noise (MM5837 at 17293 Hz) through the AC coupling (68k + 1k, 2.2 uF), at the filters' 96 kHz
	for (int i = 0; i < k * 2; i++) {
		b->noise_frac += NOISE_HZ;
		while (b->noise_frac >= RATE * 2) {
			b->noise_frac -= RATE * 2;
			const uint32_t s = b->noise_shift;
			const uint32_t bit = ((s >> 13) ^ (s >> 16) ^ (s == 0)) & 1;
			b->noise_shift = ((s << 1) | bit) & 0x1ffff;
			b->noise_val = (float)((b->noise_shift >> 16) & 1);
		}
		const float in = b->noise_val;
		b->ext[i] = in - b->noise_mem;
		b->noise_mem += (in - b->noise_mem) * b->noise_k;
	}
	if (s_vq_ew + (unsigned)k * 2 > VQ_EXT) {   // (the ring's start again: what the job reads there done first)
		rbx_aux_kick();
		vq_sync();
		s_vq_ew = 0;
	}
	memcpy(s_vq_ext + s_vq_ew, b->ext, sizeof(float) * (size_t)k * 2);
	vq_op *o = vq_put();
	o->kind = VQ_RENDER;
	o->k = k;
	o->off = b->n_mix;
	o->ext = (int32_t)s_vq_ew;
	s_vq_ew += (unsigned)k * 2;
	vq_done(k);
	b->n_mix += k;
	b->aud_n += k;
}

static void update_counter_0_timer(int64_t now)
{
	double maxfreq = 0.0;
	b->counter_0_timer_active = 0;
	for (int i = 0; i < 6; i++)
		if (cem3394_final_gain(&s_ctl[i]) > 0.1) {
			double f = cem3394_filt_res(&s_ctl[i]) > 3 ? cem3394_filt_freq(&s_ctl[i]) : cem3394_vco_freq(&s_ctl[i]);
			if (f > maxfreq)
				maxfreq = f;
		}
	if (maxfreq > 0.0) {
		b->counter_0_timer_active = 1;
		b->ff_period = 20000000.0 / maxfreq;
		b->ff_t = (double)now + b->ff_period;
	}
}

static void set_counter_0_ff(int64_t now, int state)
{
	pit8253_clk(&b->pit, now, 0, !state);
	b->counter_0_ff = (uint8_t)state;
}

static int64_t s_pit_now;   // (the time of the 8253 call in progress, for its output callbacks)
static void pit_out(void *ctx, int counter, int state)
{
	(void)ctx;
	if (counter == 0) {   // OUT0 to counter 1's GATE through an inverter
		pit8253_gate(&b->pit, s_pit_now, 1, !state);
		b->counter_0_out = (uint8_t)state;
	} else if (counter == 2)
		b->z80_int = state;
}

static void chip_select_w(int64_t now, uint8_t data)
{
	const double voltage = (double)b->dac_value * (8.0 / 4096.0) - 4.0;
	const int diffchip = data ^ b->chip_select;
	b->chip_select = data;
	for (int i = 0; i < 6; i++)
		if ((diffchip & (1 << i)) && (data & (1 << i))) {
			cem_set(&s_ctl[i], b->dac_register, voltage);
			vq_op *o = vq_put();
			o->kind = VQ_SET;
			o->voice = (uint8_t)i;
			o->reg = b->dac_register;
			o->v = voltage;
			vq_done(0);
		}
	if (b->counter_0_timer_active)
		update_counter_0_timer(now);
}

static void counter_control_w(int64_t now, uint8_t data)
{
	const uint8_t diff = b->counter_control ^ data;
	b->counter_control = data;
	if (diff & 0x01) {   // audio enable
		audio_to(now);
		for (int i = 0; i < 6; i++) {
			s_ctl[i].out_gain = (data & 1) ? 1.0f : 0.0f;
			vq_op *o = vq_put();
			o->kind = VQ_GAIN;
			o->voice = (uint8_t)i;
			o->v = s_ctl[i].out_gain;
			vq_done(0);
		}
	}
	if (diff & 0x02) {   // counter 0's gate: the flip-flop's clock on / off
		if ((data & 2) && !b->counter_0_timer_active)
			update_counter_0_timer(now);
		else if (!(data & 2) && b->counter_0_timer_active)
			b->counter_0_timer_active = 0;
	}
	s_pit_now = now;
	pit8253_gate(&b->pit, now, 0, (data >> 1) & 1);
	if (!(data & 0x10))
		set_counter_0_ff(now, 0);
	else if (!(data & 0x04))
		set_counter_0_ff(now, 1);
	if ((diff & 0x20) && !(data & 0x20))
		b->nmi_line = 0;
	snd_nmi_update();
}

static uint8_t snd_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0xe000) {   // the ACIA (reads)
		const int64_t now = snd_time();
		acia_events(A_SND, now);
		return (a & 1) ? acia_data_r(A_SND) : acia_status_r(A_SND);
	}
	return 0;
}
static void snd_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x2000 && a < 0x6000)
		b->snd_ram[a - 0x2000] = v;
	else if (a >= 0x6000 && a < 0x8000) {   // the ACIA (writes)
		const int64_t now = snd_time();
		acia_events(A_SND, now);
		if (a & 1)
			acia_data_w(A_SND, v, now);
		else
			acia_ctrl_w(A_SND, v);
	}
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	const int64_t now = snd_time();
	if (port < 4) {
		s_pit_now = now;
		return pit8253_read(&b->pit, now, port);
	}
	if (port >= 8 && port < 0x10)   // counter_state_r
		return (uint8_t)(!b->counter_0_ff | (b->counter_0_out ? 2 : 0));
	return 0;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	const int64_t now = snd_time();
	if (port < 4) {
		s_pit_now = now;
		pit8253_write(&b->pit, now, port, v);
		return;
	}
	switch (port) {
	case 0x08: case 0x09: counter_control_w(now, v); break;
	case 0x0a: case 0x0b:   // dac_data_w
		if (port & 1)
			b->dac_value = (uint16_t)((b->dac_value & 0xfc0) | ((v >> 2) & 0x03f));
		else
			b->dac_value = (uint16_t)((b->dac_value & 0x03f) | ((v << 6) & 0xfc0));
		if ((b->chip_select & 0x3f) != 0x3f) {
			const uint8_t temp = b->chip_select;
			audio_to(now);
			chip_select_w(now, 0x3f);
			chip_select_w(now, temp);
		}
		break;
	case 0x0c: case 0x0d: b->dac_register = v & 7; break;
	case 0x0e: case 0x0f: audio_to(now); chip_select_w(now, v); break;
	}
}

static int64_t snd_next_event(void)
{
	int64_t t = pit8253_next(&b->pit);
	if (b->counter_0_timer_active) {
		const int64_t f = (int64_t)ceil(b->ff_t);
		if (f < t)
			t = f;
	}
	const int64_t a = acia_next(A_SND);
	return a < t ? a : t;
}

static void snd_events(int64_t now)
{
	for (;;) {
		int64_t p = pit8253_next(&b->pit);
		int64_t f = b->counter_0_timer_active ? (int64_t)ceil(b->ff_t) : NEVER;
		int64_t a = acia_next(A_SND);
		if (p > now && f > now && a > now)
			break;
		if (p <= f && p <= a) {
			s_pit_now = p;
			pit8253_update(&b->pit, p);
		} else if (f <= a) {
			b->ff_t += b->ff_period;
			s_pit_now = f;
			set_counter_0_ff(f, (b->counter_control >> 3) & 1);
		} else
			acia_events(A_SND, a);
	}
}

static void snd_run_to(int64_t target)
{
	for (;;) {
		int64_t now = snd_time();
		snd_events(now);
		if (now >= target)
			break;
		int64_t stop = snd_next_event();
		if (stop > target)
			stop = target;
		const int64_t end = (stop - b->snd_base + U_Z80 - 1) / U_Z80;
		z80_run(&s_snd, (unsigned long)end, &b->z80_int, 0);
	}
}

// ---- the main board ----
static inline int64_t main_time(void) { return s_main.cycles * U_MAIN; }

static void main_firq(void) { m6809_set_firq(&s_main, b->acia[A_MAIN].irq); }

static void set_banks(void)
{
	for (int p = 0; p < 0x20; p++) {
		s_main.rpage[0xa0 + p] = s_bank_ab[b->bank_ab] + p * 256;
		s_main.rpage[0xc0 + p] = s_bank_cd[b->bank_cd] + p * 256;
		s_main.rpage[0xe0 + p] = s_bank_ef[b->bank_ef] + p * 256;
	}
}

static void palette_select_w(uint8_t data)
{
	if (b->palettebank_vis != (data & 3)) {
		// MAME's update_partial(vpos - 1 + VBEND): the lines above the beam with the old bank
		const int vpos = (int)((main_time() % FRAME) / U_LINE);
		if (vpos < VBSTART) {
			int upto = vpos;
			if (upto > VIS_H)
				upto = VIS_H;
			for (int y = b->bank_upto; y < upto; y++)
				b->line_bank[y] = b->palettebank_vis;
			if (b->bank_upto < upto)
				b->bank_upto = upto;
		}
		b->palettebank_vis = data & 3;
	}
}

static void nvrecall(int state)   // (x2212 recall(!state), both chips)
{
	for (int i = 0; i < 2; i++) {
		const int rc = !state;
		if (rc && !b->nov_recall[i])
			memcpy(b->nov_sram[i], b->nov_e2[i], 256);
		b->nov_recall[i] = (uint8_t)rc;
	}
}

static void outlatch_w(int bit, int d)
{
	const uint8_t q = (uint8_t)((b->outlatch & ~(1 << bit)) | (d << bit));
	if ((q ^ b->outlatch) & 0x80)
		nvrecall((q >> 7) & 1);
	b->outlatch = q;   // (bits 0-6: lamps)
}

static uint8_t port_rd(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }

static uint8_t random_num_r(void)
{
	// the CPU at 1.25 MHz, the noise source at 100 kHz: x 12.5
	uint32_t cc = (uint32_t)s_main.cycles;
	cc = (cc << 3) + (cc << 2) + (cc >> 1);
	return s_rand17[cc & POLY17_SIZE];
}

static void adc_finished(int which)
{
	if (s_adc_shift == 32) {   // Stompin' / Shrike Avenger
		b->adc_value = which < 4 ? (uint8_t)b->analog[which] : 0;
		return;
	}
	int val = b->analog[which / 2] * (1 << s_adc_shift);
	if (val < 0)
		val -= 8;
	else if (val > 0)
		val += 8;
	if (val < -0xff)
		val = -0xff;
	else if (val > 0xff)
		val = 0xff;
	if (!(which & 1))
		b->adc_value = (val < 0) ? 0xff : 0x00;
	else
		b->adc_value = (uint8_t)((val < 0) ? -val : val);
}

static void update_grudge_steering(void)
{
	uint8_t wheel[3];
	int8_t diff[3];
	for (int i = 0; i < 3; i++) {
		wheel[i] = port_rd(s_port_an[i]);
		diff[i] = (int8_t)(wheel[i] - b->grudge_last_steering[i]);
		b->grudge_last_steering[i] = (uint8_t)(b->grudge_last_steering[i] + diff[i]);
	}
	b->grudge_steering_result = 0xff;
	for (int i = 0; i < 3; i++)
		if (diff[i]) {
			b->grudge_steering_result ^= (uint8_t)(1 << (i * 2));
			if (diff[i] > 0)
				b->grudge_steering_result ^= (uint8_t)(2 << (i * 2));
		}
}

static uint8_t spiker_expand_r(void)
{
	b->spiker_expand_bits = (uint8_t)(((b->spiker_expand_bits << 1) & 0xee) | ((b->spiker_expand_bits >> 3) & 0x11));
	const uint8_t left = (b->spiker_expand_bits & 0x10) ? b->spiker_expand_color : b->spiker_expand_bgcolor;
	const uint8_t right = (b->spiker_expand_bits & 0x01) ? b->spiker_expand_color : b->spiker_expand_bgcolor;
	b->spiker_expand_bgcolor = 0;
	return (uint8_t)((left & 0xf0) | (right & 0x0f));
}

static uint8_t main_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0x9f80 && a < 0x9f90 && s_m == M_SPIKER)
		return spiker_expand_r();
	switch (a >> 8) {
	case 0x94:
		if (a == 0x9400 && s_m == M_GRUDGE) {
			b->grudge_steering_result |= 0x80;
			return b->grudge_steering_result;
		}
		if (a == 0x9404 && s_m == M_TEAMHT)
			return b->teamht_input;
		return a <= 0x9401 ? b->adc_value : 0;
	case 0x99:
		switch (a) {
		case 0x9900: return port_rd(s_port_swh);
		case 0x9901: return port_rd(s_port_swg);
		case 0x9902:
			if (s_shooter && s_port_in0 >= 0)
				rbx_port_custom(s_port_in0, 0x0f, b->nstocker_bits);
			return port_rd(s_port_in0);
		case 0x9903: {
			const int vpos = (int)((main_time() % FRAME) / U_LINE);
			if (s_port_in1 >= 0)
				rbx_port_custom(s_port_in1, 0x80, (vpos >= VBSTART || vpos < VBEND) ? 0x80 : 0);
			return port_rd(s_port_in1);
		}
		}
		return 0;
	case 0x9a:
		if (a < 0x9a04)
			return random_num_r();
		if (a < 0x9a06) {
			acia_events(A_MAIN, main_time());
			return (a & 1) ? acia_data_r(A_MAIN) : acia_status_r(A_MAIN);
		}
		return 0;
	case 0x9b:
		if (s_m == M_RESCRAID)
			return (uint8_t)((b->nov_sram[0][a & 0xff] & 0x0f) | (b->nov_sram[1][a & 0xff] << 4));
		return b->nov_sram[0][a & 0xff] & 0x0f;
	case 0x9c:
		if (s_m == M_RESCRAID)
			return 0;
		return b->nov_sram[1][a & 0xff] & 0x0f;
	}
	return 0;
}

static void main_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x9000)
		return;   // (the ROM: the RAM pages are written directly)
	if (s_m == M_SPIKER && a >= 0x9f80 && a < 0x9f90) {
		const int o = a & 0x0f;
		if (o == 0)
			b->spiker_expand_bits = v;
		else if (o == 1)
			b->spiker_expand_bgcolor = v;
		else if (o == 2)
			b->spiker_expand_color = v;
		return;
	}
	if (a == 0x9f00 && (s_m == M_ST1002 || s_m == M_SPIKER)) {   // rombank2_select_w
		int bank = v & 7;
		if (s_rom_size > 0x20000)
			bank |= (v >> 4) & 8;
		if (v & 0x20) {
			b->bank_ab = (uint8_t)bank;
			b->bank_cd = 6;
			b->bank_ef = 0;
		} else {
			b->bank_ab = (uint8_t)bank;
			b->bank_cd = (uint8_t)bank;
			b->bank_ef = (uint8_t)((bank >> 3) & 1);
		}
		set_banks();
		return;
	}
	switch (a >> 8) {
	case 0x90:
		if (a < 0x9008) {
			if (s_m == M_TEAMHT) {   // teamht_multiplex_select_w
				const int o = a & 7;
				if (o >= 4)
					b->teamht_input = port_rd(s_port_ex[o - 4]);
			} else {   // adc_select_w: the value 50 us later
				b->adc_t = main_time() + 1000;
				b->adc_which = a & 7;
			}
		}
		return;
	case 0x98:
		if (a < 0x9880) {
			outlatch_w((a & 0x1f) >> 2, (v >> 7) & 1);
			return;
		}
		if (a < 0x98a0)
			return;   // random_reset_w
		if (a < 0x98c0) {   // rombank_select_w
			b->bank_ab = b->bank_cd = (uint8_t)((v >> 4) & 7);
			b->bank_ef = 0;
			set_banks();
			return;
		}
		if (a < 0x98e0) {
			palette_select_w(v);
			return;
		}
		return;   // (the watchdog)
	case 0x9a:
		if (a == 0x9a04 || a == 0x9a05) {
			const int64_t now = main_time();
			acia_events(A_MAIN, now);
			if (a & 1)
				acia_data_w(A_MAIN, v, now);
			else
				acia_ctrl_w(A_MAIN, v);
		}
		return;
	case 0x9b:
		if (s_m == M_RESCRAID) {
			b->nov_sram[0][a & 0xff] = v & 0x0f;
			b->nov_sram[1][a & 0xff] = v >> 4;
		} else
			b->nov_sram[0][a & 0xff] = v & 0x0f;
		return;
	case 0x9c:
		if (s_m != M_RESCRAID)
			b->nov_sram[1][a & 0xff] = v & 0x0f;
		return;
	}
}

static void interrupt_timer(void)
{
	const int param = b->irq_param;
	const int64_t t0 = b->irq_t;
	// next: after line 256, line 64 of the next frame
	if (param == 256) {
		b->irq_t += (int64_t)(LINES - 256 + 64) * U_LINE;
		b->irq_param = 64;
	} else {
		b->irq_t += 64 * U_LINE;
		b->irq_param = param + 64;
	}
	// the IRQ from the line's start to its hblank
	m6809_set_irq(&s_main, 1);
	b->irq_off_t = t0 + HBSTART * (U_LINE / 320);
	if (b->grudge_steering_result & 0x80)
		update_grudge_steering();
	if (s_shooter) {
		if (param == 64) {
			b->shooter_x = port_rd(s_port_fakex);
			b->shooter_y = port_rd(s_port_fakey);
		}
		const int sh = (param - 64) / 64;
		const uint8_t tempx = (uint8_t)(sh >= 0 ? b->shooter_x << sh : b->shooter_x >> -sh);
		const uint8_t tempy = (uint8_t)(sh >= 0 ? b->shooter_y << sh : b->shooter_y >> -sh);
		b->nstocker_bits = (uint8_t)(((tempx >> 4) & 0x08) | ((tempx >> 1) & 0x04) | ((tempy >> 6) & 0x02) |
		                             ((tempy >> 3) & 0x01));
	}
}

static int64_t main_next_event(void)
{
	int64_t t = b->irq_t;
	if (b->irq_off_t < t)
		t = b->irq_off_t;
	if (b->adc_t < t)
		t = b->adc_t;
	const int64_t a = acia_next(A_MAIN);
	return a < t ? a : t;
}

static void main_events(int64_t now)
{
	for (;;) {
		const int64_t e = main_next_event();
		if (e > now)
			break;
		if (e == b->irq_off_t) {
			b->irq_off_t = NEVER;
			m6809_set_irq(&s_main, 0);
		} else if (e == b->irq_t)
			interrupt_timer();
		else if (e == b->adc_t) {
			b->adc_t = NEVER;
			adc_finished(b->adc_which);
		} else
			acia_events(A_MAIN, e);
	}
}

static void main_run_to(int64_t target)
{
	for (;;) {
		const int64_t now = main_time();
		main_events(now);
		if (now >= target)
			break;
		int64_t stop = main_next_event();
		if (stop > target)
			stop = target;
		m6809_run_until(&s_main, (stop + U_MAIN - 1) / U_MAIN);
	}
}

static void run_to(int64_t target)
{
	while (b->now < target) {
		int64_t t = b->now + SLICE;
		if (t > target)
			t = target;
		main_run_to(t);
		snd_run_to(t);
		b->now = t;
	}
}

// ---- video ----
static void bs_render(void)
{
	for (int i = 0; i < 1024; i++)
		rbx_video.palette[i] = s_snap->pal[i];
	const uint8_t *vr = s_snap->vram;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint16_t base = (uint16_t)(s_snap->line_bank[y] * 256);
		const uint8_t *row = vr + y * 128;
		for (int x = 0; x < VIS_W; x += 2) {
			const uint8_t p = row[x >> 1];
			d[x] = (uint16_t)(base | (p >> 4));
			d[x + 1] = (uint16_t)(base | (p & 15));
		}
	}
	// the sprites (draw_one_sprite): pens = sprite nibble << 4 | the bitmap pixel under it
	const uint32_t mask = s_gfx_size - 1;
	for (int i = 0; i < 40; i++) {
		const uint8_t *sp = &s_snap->spr[(0xe0 + i * 4) & 0xff];
		const int flags = sp[0];
		const int image = sp[1] | ((flags & 7) << 8);
		int ypos = sp[2] + 17 + VBEND;
		const int xpos = sp[3];
		const uint8_t *src = &s_gfx[(64u * (uint32_t)image) & mask];
		if (flags & 0x80)
			src += 4 * 15;
		for (int y = 0; y < 16; y++, ypos = (ypos + 1) & 255) {
			if (ypos >= 16 + VBEND && ypos <= VBSTART - 1) {
				const int row = ypos - VBEND;
				uint16_t *d = rbx_video.bitmap + row * rbx_video.pitch;
				const uint16_t base = (uint16_t)(s_snap->line_bank[row] * 256);
				uint32_t old = (uint32_t)row * 256 + (uint32_t)xpos;   // (the expanded bitmap's index)
#define NIB(i) ((vr[((i) >> 1) & 0x7fff] >> (((i) & 1) ? 0 : 4)) & 15)
				int currx = xpos;
				if (!(flags & 0x40)) {
					for (int x = 0; x < 4; x++, old += 2) {
						const int ipixel = *src++;
						const int left = ipixel & 0xf0;
						const int right = (ipixel << 4) & 0xf0;
						if (left && currx < 256)
							d[currx] = (uint16_t)(base | left | NIB(old));
						currx++;
						if (right && currx < 256)
							d[currx] = (uint16_t)(base | right | NIB(old + 1));
						currx++;
					}
				} else {
					src += 4;
					for (int x = 0; x < 4; x++, old += 2) {
						const int ipixel = *--src;
						const int left = (ipixel << 4) & 0xf0;
						const int right = ipixel & 0xf0;
						if (left && currx < 256)
							d[currx] = (uint16_t)(base | left | NIB(old));
						currx++;
						if (right && currx < 256)
							d[currx] = (uint16_t)(base | right | NIB(old + 1));
						currx++;
					}
					src += 4;
				}
#undef NIB
			} else
				src += 4;
			if (flags & 0x80)
				src -= 2 * 4;
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	for (int y = b->bank_upto; y < VIS_H; y++)
		b->line_bank[y] = b->palettebank_vis;
	b->bank_upto = 0;
	memcpy(s_snap->vram, b->vram, sizeof(b->vram));
	memcpy(s_snap->spr, b->ram, sizeof(s_snap->spr));
	memcpy(s_snap->line_bank, b->line_bank, sizeof(s_snap->line_bank));
	for (int i = 0; i < 1024; i++) {
		const uint8_t *p = &b->pal[i * 4];
		const uint32_t r = p[0] & 15, g = p[1] & 15, bl = p[2] & 15;
		s_snap->pal[i] = (r * 0x11) << 16 | (g * 0x11) << 8 | bl * 0x11;
	}
	rbx_video_frame_done();
}

// ---- frame ----
static void audio_out(void)
{
	rbx_aux_kick();
	vq_sync();
	s_vq_ew = 0;
	for (int i = 0; i < b->n_mix; i++)
		rbx_audio_put((int32_t)lrintf(b->mix[i] * 32767.0f));
	b->n_mix = 0;
}

static void bs_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	run_to(b->vb_next);
	audio_to(b->now);
	// the vblank: the screen first (VIDEO_UPDATE_BEFORE_VBLANK), then the analog inputs (update_analog_inputs)
	vblank_capture();
	for (int i = 0; i < 4; i++)
		b->analog[i] = (int8_t)(s_port_an[i] >= 0 ? rbx_port_read(s_port_an[i]) : 0);
	b->vb_next += FRAME;
	audio_out();
	// rebase the Z80's clock and the audio's (32-bit sums)
	const unsigned long k = s_snd.cyc & ~0xfffffUL;
	if (k) {
		s_snd.cyc -= k;
		b->snd_base += (int64_t)k * U_Z80;
	}
	const int64_t nb = b->now / 1250 * 1250;
	b->aud_n0 = b->aud_n0 + (int64_t)((uint32_t)(nb - b->aud_base) * 3u / 1250u);
	b->aud_base = nb;
}

// ---- init ----
static void main_map(void)
{
	memset(s_main.rpage, 0, sizeof(s_main.rpage));
	memset(s_main.wpage, 0, sizeof(s_main.wpage));
	for (int p = 0; p < 0x08; p++)
		s_main.rpage[p] = s_main.wpage[p] = b->ram + p * 256;
	for (int p = 0x08; p < 0x80; p++)
		s_main.rpage[p] = s_main.wpage[p] = b->vram + (p - 0x08) * 256;
	for (int p = 0x80; p < 0x90; p++)
		s_main.rpage[p] = s_main.wpage[p] = b->pal + (p - 0x80) * 256;
	s_main.read = main_read;
	s_main.write = main_write;
	s_main.read_op = NULL;
	s_main.ctx = NULL;
	set_banks();
}

static void snd_map(void)
{
	for (int p = 0; p < 256; p++)
		s_zmap[p] = p < 0x20 ? s_srom + p * 256 : p < 0x60 ? b->snd_ram + (p - 0x20) * 256 : NULL;
	s_snd.read_byte = snd_read;
	s_snd.write_byte = snd_write;
	s_snd.port_in = snd_in;
	s_snd.port_out = snd_out;
	s_snd.userdata = NULL;
	s_snd.read_map = s_zmap;
	s_snd.op_rom = NULL;
}

static void expand_roms(uint8_t cd_rom_mask)
{
	const int numbanks = (s_rom_size > 0x20000) ? 16 : 8;
	const uint32_t bxor = (cd_rom_mask & SWAP_HALVES) ? 0x02000 : 0;
	for (int bk = 0; bk < numbanks; bk += 8) {
		const uint32_t base = 0x4000u * (uint32_t)bk;
		const uint8_t *ab_base = &s_rom[base];
		const uint8_t *cd_base = &s_rom[base + 0x10000];
		const uint8_t *cd_common = &s_rom[base + (0x1c000 ^ bxor)];
		const uint8_t *ef_common = &s_rom[base + (0x1e000 ^ bxor)];
		s_bank_ef[bk / 8] = ef_common;
		for (int e = 0; e < 8; e++) {
			const int expand = e < 6 && ((cd_rom_mask >> e) & 1);
			s_bank_cd[bk + e] = expand ? &cd_base[(0x2000u * (uint32_t)e) ^ bxor] : cd_common;
			s_bank_ab[bk + e] = &ab_base[(0x2000u * (uint32_t)e) ^ bxor];
		}
	}
	for (int e = numbanks; e < 16; e++) {
		s_bank_ab[e] = s_bank_ab[e & 7];
		s_bank_cd[e] = s_bank_cd[e & 7];
	}
	if (numbanks < 16)
		s_bank_ef[1] = s_bank_ef[0];
}

static void bs_reset(void)
{
	rbx_video_wait_idle();
	rbx_aux_kick();
	vq_sync();
	uint8_t e2[2][256];
	memcpy(e2, b->nov_e2, sizeof(e2));
	memset(b, 0, offsetof(struct bs_state, state_end));
	memcpy(b->nov_e2, e2, sizeof(e2));
	memset(b->nov_sram, 0xff, sizeof(b->nov_sram));
	// the LS259's reset clears its outputs: Q7 low recalls the NOVRAMs
	b->outlatch = 0xff;
	for (int i = 0; i < 8; i++)
		outlatch_w(i, 0);
	b->vb_next = (int64_t)VBSTART * U_LINE;
	b->irq_t = FRAME;   // (time_until_pos(0) at the reset: the next frame's line 0)
	b->irq_param = 0;
	b->irq_off_t = NEVER;
	b->adc_t = NEVER;
	for (int w = 0; w < 2; w++) {
		b->acia[w].status = SR_TDRE;
		b->acia[w].tx_start = NEVER;
		b->acia[w].bits = 8;
		b->acia[w].stopbits = 1;
	}
	m6809_init(&s_main);
	main_map();
	m6809_reset(&s_main);
	s_main.cycles = 4;   // (MAME's reset sequence: a dead cycle, the vector, a dead cycle; the random numbers count them)
	// the sound board
	z80_init(&s_snd);
	snd_map();
	b->snd_base = 0;
	pit8253_init(&b->pit, 0, U_PIT, U_PIT);
	b->pit.out = pit_out;
	pit8253_reset(&b->pit, 0);
	b->chip_select = 0x3f;
	for (int i = 0; i < 6; i++) {
		cem3394_init(&b->cem[i], RATE, 301e3, 0.002e-6, 0.033e-6, 10e-6);
		cem3394_reset(&b->cem[i]);
	}
	b->noise_shift = 0x1ffff;
	b->noise_k = (float)(1.0 - exp(-1 / ((68e3 + 1e3) * 2.2e-6) / (RATE * 2)));
	vq_flush();
}

static int parse_machine(const char *machine, int *m, int *init)
{
	const char *c = strchr(machine, ':');
	const size_t l = c ? (size_t)(c - machine) : strlen(machine);
	*m = *init = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strncmp(machine, s_mnames[i], l) && strlen(s_mnames[i]) == l)
			*m = i;
	if (c)
		for (int i = 0; i < N_INITS; i++)
			if (!strcmp(c + 1, s_inits[i].name))
				*init = i;
	return *m >= 0 && *init >= 0;
}
static int bs_supported(const char *machine)
{
	int m, i;
	return parse_machine(machine, &m, &i);
}

static void nv_save(void)
{
	if (s_nv_path[0] && b) {
		uint8_t buf[512];   // (auto-save: the RAM stored at the exit)
		memcpy(buf, b->nov_sram[0], 256);
		memcpy(buf + 256, b->nov_sram[1], 256);
		rbx_file_put_now(s_nv_path, buf, sizeof(buf));
	}
	s_nv_path[0] = 0;
}

static void bs_exit(void)
{
	rbx_video_wait_idle();
	rbx_aux_set_job(NULL);
	nv_save();
	free(s_snap);
	s_snap = NULL;
	free(s_rand17);
	s_rand17 = NULL;
	free(b);
	b = NULL;
}

static int bs_init(const rbx_game *g)
{
	if (!parse_machine(g->machine, &s_m, &s_init)) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_shooter = s_inits[s_init].shooter;
	s_adc_shift = s_inits[s_init].adc_shift;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx1", &s_gfx_size);
	s_srom = rbx_region("audio6vb:audiocpu", &s_srom_size);
	if (!s_rom || s_rom_size < 0x20000 || !s_gfx || !s_gfx_size || (s_gfx_size & (s_gfx_size - 1)) || !s_srom ||
	    s_srom_size < 0x2000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	b = calloc(1, sizeof(*b));
	s_snap = calloc(1, sizeof(*s_snap));
	s_rand17 = malloc(POLY17_SIZE + 1);
	static const char *const prof_names[1] = { "bs cem3394" };
	rbx_prof_name(RBX_PA_DRV, prof_names, 1);
	if (!b || !s_snap || !s_rand17 || rbx_audio_setup(RATE) || rbx_video_setup(VIS_W, VIS_H, 1024)) {
		rbx_fail("%s: out of memory", g->set);
		bs_exit();
		return -1;
	}
	// the hardware random numbers (poly17_init)
	{
		uint32_t x = 0;
		for (uint32_t i = 0; i < POLY17_SIZE; i++) {
			s_rand17[i] = (uint8_t)(x >> 3);
			x = ((x << 7) + (x >> 10) + 0x18000) & POLY17_SIZE;
		}
		s_rand17[POLY17_SIZE] = 0;
	}
	expand_roms(s_inits[s_init].mask);
	s_port_swh = rbx_port_find("SWH");
	s_port_swg = rbx_port_find("SWG");
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	static const char *const an[4] = { "AN0", "AN1", "AN2", "AN3" };
	static const char *const ex[4] = { "EX0", "EX1", "EX2", "EX3" };
	for (int i = 0; i < 4; i++) {
		s_port_an[i] = rbx_port_find(an[i]);
		s_port_ex[i] = rbx_port_find(ex[i]);
	}
	s_port_fakex = rbx_port_find("FAKEX");
	s_port_fakey = rbx_port_find("FAKEY");
	// the NOVRAMs' EEPROM (all 0xff without a file)
	memset(b->nov_e2, 0xff, sizeof(b->nov_e2));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t buf[512];
				if (fread(buf, 1, sizeof(buf), f) == sizeof(buf)) {
					memcpy(b->nov_e2[0], buf, 256);
					memcpy(b->nov_e2[1], buf + 256, 256);
				}
				fclose(f);
			}
		}
	}
	s_vq_w = s_vq_r = s_vq_ew = 0;
	s_vq_kicked = 0;
	rbx_aux_set_job(vq_job);
	bs_reset();
	return 0;
}

// ---- save state ----
static int bs_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	vq_flush();
	rc |= rbx_state_io(ctx, "balsente", b, (uint32_t)offsetof(struct bs_state, state_end));
	rc |= rbx_state_io(ctx, "bs_main", &s_main, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "bs_snd", &s_snd, sizeof(s_snd));
	if (rc)
		return -1;
	if (load) {
		main_map();
		snd_map();
		b->pit.out = pit_out;
		memcpy(s_ctl, b->cem, sizeof(s_ctl));
	}
	return 0;
}

static int bs_save(void *ctx) { return bs_state(ctx, 0); }
static int bs_load(void *ctx) { return bs_state(ctx, 1); }

const rbx_driver rbx_drv_balsente = { "Bally/Sente SAC-1", bs_init, bs_exit, bs_reset, bs_frame, bs_save, bs_load,
                                      bs_supported, bs_render, NULL };
