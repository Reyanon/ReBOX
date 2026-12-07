/*  Gottlieb / Mylstar System 80 video hardware (Reactor, Q*bert and its sets, Insector, Tylz, Argus, Mad Planets, Krull,
    Knightmare, Q*bert's Qubes, Curve Ball, Screw Loose, The Three Stooges, Video Vince, Wiz Warz). Ported from MAME 0.289
    src/mame/gottlieb/gottlieb.cpp (BSD-3-Clause, copyright-holders: Fabrice Frances, Nicola Salmoria, Aaron Giles) and
    src/mame/gottlieb/gottlieb_a.cpp (the sound boards; BSD-3-Clause, copyright-holders: Aaron Giles), with the parts of
    src/devices/machine/mos6530.cpp (the 6532 RIOT; BSD-3-Clause, copyright-holders: Curt Coder), sound/dac.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles) and lib/util/resnet.cpp (BSD-3-Clause, copyright-holders: Couriersud)
    the boards use.
    An 8088 at 5 MHz (cpu/i86): a 32 x 32 tilemap of 8 x 8 4 bpp tiles (RAM characters, ROM characters or both), 64
    16 x 16 4 bpp sprites, 16 colours from resistor weights, the NMI at vblank, the priority of the background against
    the sprites switched between lines (MAME's partial update). Sound: rev. 1 (MA-309 / MA-216): a 6502 at 894886 Hz
    with a 6532 RIOT and an MC1408 DAC, the speech boards a Votrax SC-01 / SC-01-A (sound/votrax) whose clock a DAC sets;
    rev. 2: two 6502 at 1 MHz, an AD7528 DAC pair (volume and value), two AY-3-8913 and an SP0250 (sound/sp0250).
    Q*bert's knocker: MAME's sample set (samples/qbert.zip), when present.
    The laserdisc games (M.A.C.H. 3, Cobra Command, Us vs. Them) are not emulated.
    This file is part of ReBOX. GPL-2.0-or-later.

    Timing as MAME's: the frame starts at vblank (line 240 of 256, 318 clocks a line), the main CPU's slice ends at the
    sound command writes (MAME's synchronize), when the sound CPUs catch up to it before the command reaches them. The
    priority switch draws the lines up to the beam with the old priority (the RAM at the frame's end: MAME draws those
    lines at the switch).
    Not done: the NVRAM file (the RAM starts at 0xff each time, as MAME's without one), the coin counters / LEDs.
*/
#include "../../rbx.h"
#include "../../cpu/i86/i86.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/ay8910.h"
#include "../../sound/samples.h"
#include "../../sound/sp0250.h"
#include "../../sound/votrax.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_HZ 5000000
#define HTOTAL 318
#define VTOTAL 256
#define VBSTART 240
#define FRAME (HTOTAL * VTOTAL)      // 81408 clocks
#define FPS_MHZ 61418                 // 5 MHz / 81408
#define VIS_W 256
#define VIS_H 240
#define SND1_HZ 894886                // 3.579545 MHz / 4
#define OUT1_DIV 20                   // rev. 1: 44744 Hz
#define SND2_HZ 1000000               // 4 MHz / 4
#define OUT2_DIV 32                   // rev. 2: 31250 Hz (an AY output sample: 8 native samples at 2 MHz / 8)
#define SP_DIV 100                    // the SP0250's 10 kHz frames (3.12 MHz / 2 / 156) in 1 MHz clocks
#define MIXN 2048

enum { M_REACTOR, M_QBERT, M_QBERT_OLD, M_G1, M_G1_VOTRAX, M_G1_ROM, M_G2, M_G2_RAM_ROM, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "reactor", "qbert", "qbert_old", "gottlieb1", "gottlieb1_votrax",
                                               "gottlieb1_rom", "gottlieb2", "gottlieb2_ram_rom" };
enum { I_RAMTILES, I_ROMTILES, I_QBERT, I_QBERTQUB, I_STOOGES, I_SCREWLOO, I_VIDVINCE, I_COUNT };
static const char *const s_inames[I_COUNT] = { "ramtiles", "romtiles", "qbert", "qbertqub", "stooges", "screwloo",
                                               "vidvince" };

static int s_m, s_init;
static int s_rev2, s_speech, s_reactor;
static uint8_t *s_rom, *s_srom, *s_yrom, *s_vox_rom;
static uint32_t s_rom_size, s_srom_size, s_yrom_size;
static uint8_t *s_bgtiles;            // (decoded: 256 x 64 pens)
static uint8_t *s_sprites;            // (decoded: s_nspr x 256 pens)
static uint32_t s_nspr;
static double s_weights[4];
static int s_port_dsw, s_port_in[5], s_port_trackx, s_port_tracky, s_port_joy[3];
static i86_t s_main;
static m6502_t s_snd, s_ycpu;         // (rev. 1: s_snd; rev. 2: s_snd the DAC CPU, s_ycpu the speech CPU)
static votrax_t s_vox;
static ay8910_t s_ay[2];
static sp0250_t s_sp;
static int16_t *s_knock;
static uint32_t s_knock_len;
static int32_t s_aytmp[256];

static struct gt_state {
	uint8_t ram[0x3000], vram[0x400], charram[0x1000], spr[0x100], pal[0x20];
	uint8_t snd_ram[0x400], y_ram[0x400];
	uint8_t video_control, spritebank, joystick_select, knocker_prev, track[2];
	uint8_t prio_lines[VIS_H];
	int prio_upto;
	int watchdog;
	int pending_cmd;
	int64_t now;                      // (main CPU clocks since power on)
	int64_t vb_next;                  // (the next vblank's start)
	// rev. 1
	uint8_t pa_in, pa_out, pa_ddr, pa7, pa7_dir, pb_out, pb_ddr;
	uint8_t ie_timer, irq_timer, ie_edge, irq_edge, timershift, timer_counting;
	int64_t timer_end, timeout;
	uint8_t nmi_in0, nmi_in1, dac, pad1_;
	uint32_t speech_clock;
	uint64_t vfrac;
	// rev. 2
	uint8_t dcpu_latch, ycpu_latch, last_command, speech_control, psg_latch, sp_latch, nmi_rate, nmi_state;
	uint8_t dacvol, dac2, pad2_[2];
	int64_t nmi_set_at, nmi_clr_at;
	int64_t sp_t;                     // (the SP0250's samples made up to here)
	int sp_val;
	// the output: the DAC integrated over each output sample (rev. 1 with the Votrax), the SP0250, the AYs
	int64_t out_t, acc_t;
	double acc;
	int64_t sp_out_t;
	int64_t ay_t;
	int n_dac, n_sp, n_ay;
	int32_t mix_dac[MIXN], mix_sp[MIXN], mix_ay[MIXN];
	int knock_pos;                    // (-1 = not playing)
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t vram[0x400], charram[0x1000], spr[0x100];
	uint32_t pal[16];
	uint8_t prio_lines[VIS_H];
	uint8_t flipx, flipy, spritebank;
} *s_snap;

// ---- resistor weights (resnet.cpp compute_resistor_weights(0, 255, -1.0, ...), one network for the three guns) ----
static void res_weights(void)
{
	static const int res[4] = { 2000, 1000, 470, 240 };
	double sum = 0;
	for (int n = 0; n < 4; n++) {
		double R0 = 1.0 / 180, R1 = 1.0 / 1e12;
		for (int j = 0; j < 4; j++) {
			if (j == n)
				R1 += 1.0 / res[j];
			else
				R0 += 1.0 / res[j];
		}
		R0 = 1.0 / R0;
		R1 = 1.0 / R1;
		double v = 255.0 * R0 / (R1 + R0);
		if (v < 0)
			v = 0;
		if (v > 255)
			v = 255;
		s_weights[n] = v;
		sum += v;
	}
	for (int n = 0; n < 4; n++)
		s_weights[n] *= 255.0 / sum;
}
static int combine4(int v)
{
	return (int)(s_weights[0] * (v & 1) + s_weights[1] * ((v >> 1) & 1) + s_weights[2] * ((v >> 2) & 1) +
	             s_weights[3] * ((v >> 3) & 1) + 0.5);
}

// ---- rev. 1: the 6532 RIOT, the DAC and the Votrax ----
static void snd1_nmi(void) { m6502_set_nmi(&s_snd, t->nmi_in0 || t->nmi_in1); }
static void riot_update_irq(void)
{
	m6502_set_irq(&s_snd, (t->ie_timer && t->irq_timer) || (t->ie_edge && t->irq_edge));
}
static void riot_update_pb(void)
{
	const uint8_t data = (uint8_t)((t->pb_out & t->pb_ddr) | (t->pb_ddr ^ 0xff));
	t->nmi_in0 = !(data & 0x80);   // (PB7 inverted to the NMI merger)
	snd1_nmi();
}
static void riot_timer_check(void)   // the timer's expiries (timer_end) up to now
{
	const int64_t now = s_snd.cycles;
	while (t->timer_end <= now) {
		if (t->timer_counting) {
			t->timeout = t->timer_end;
			t->irq_timer = 1;
			riot_update_irq();
		}
		t->timer_counting = 0;
		t->timer_end += 256;
	}
}
static void riot_timer_start(uint8_t data)
{
	t->timer_counting = 1;
	t->timer_end = s_snd.cycles + 1 + ((int64_t)data << t->timershift);
}
static uint8_t riot_get_timer(void)
{
	const int shift = t->timer_counting ? t->timershift : 0;
	const int64_t remain = t->timer_end - s_snd.cycles;
	const uint8_t val = (uint8_t)(remain >> shift);
	return (remain & ((1 << shift) - 1)) ? val : (uint8_t)(val - 1);
}
static void riot_edge(void)
{
	const uint8_t data = (uint8_t)((t->pa_out & t->pa_ddr) | (t->pa_in & ~t->pa_ddr));
	const int state = (data >> 7) & 1;
	if ((t->pa7 ^ state) && !(t->pa7_dir ^ state) && !t->irq_edge) {
		t->irq_edge = 1;
		riot_update_irq();
	}
	t->pa7 = (uint8_t)state;
}
static uint8_t riot_sb1(void) { return (uint8_t)(0x7f | (s_speech ? (votrax_request(&s_vox) ? 0x80 : 0) : 0x80)); }
static uint8_t riot_io_r(int o)
{
	switch (o & 0x1f) {
	case 0x00: case 0x08: case 0x10: case 0x18: return (uint8_t)((t->pa_out & t->pa_ddr) | (t->pa_in & ~t->pa_ddr));
	case 0x01: case 0x09: case 0x11: case 0x19: return t->pa_ddr;
	case 0x02: case 0x0a: case 0x12: case 0x1a: return (uint8_t)((t->pb_out & t->pb_ddr) | (riot_sb1() & ~t->pb_ddr));
	case 0x03: case 0x0b: case 0x13: case 0x1b: return t->pb_ddr;
	}
	if (o & 1) {   // irq_r (0x05 mirror 0x1a)
		const uint8_t d = (uint8_t)((t->irq_timer ? 0x80 : 0) | (t->irq_edge ? 0x40 : 0));
		if (t->irq_edge) {
			t->irq_edge = 0;
			riot_update_irq();
		}
		return d;
	}
	{   // timer_r (0x04 / 0x0c mirror 0x12)
		const uint8_t d = riot_get_timer();
		if (t->timeout < s_snd.cycles) {   // (not the very clock the IRQ was raised)
			t->irq_timer = 0;
			if (!t->timer_counting)
				riot_timer_start(d);
		}
		t->ie_timer = (uint8_t)((o >> 3) & 1);
		riot_update_irq();
		return d;
	}
}
static void riot_io_w(int o, uint8_t v)
{
	if (!(o & 4)) {
		switch (o & 3) {
		case 0: t->pa_out = v; riot_edge(); break;
		case 1: t->pa_ddr = v; riot_edge(); break;
		case 2: t->pb_out = v; riot_update_pb(); break;
		case 3: t->pb_ddr = v; riot_update_pb(); break;
		}
		return;
	}
	if (o & 0x10) {   // timer_w (0x14-0x17 off, 0x1c-0x1f on)
		static const uint8_t ts[4] = { 0, 3, 6, 10 };
		t->timershift = ts[o & 3];
		riot_timer_start(v);
		t->irq_timer = 0;
		t->ie_timer = (uint8_t)((o >> 3) & 1);
		riot_update_irq();
	} else {          // edge_w (0x04-0x07 mirror 0x08)
		t->pa7_dir = o & 1;
		t->ie_edge = (o >> 1) & 1;
		riot_update_irq();
	}
}

static double dac1_level(void) { return (-1.0 + 2.0 * t->dac / 256.0) * (s_speech ? 0.20 : 0.25); }

// the rev. 1 output up to the sound CPU's clock tt: the DAC's level integrated over each output sample, the Votrax run
// along (its request line to the NMI merger)
static void out1_to(int64_t tt)
{
	while (t->out_t + OUT1_DIV <= tt) {
		const int64_t b = t->out_t + OUT1_DIV;
		t->acc += dac1_level() * (double)(b - t->acc_t);
		double v = t->acc / OUT1_DIV;
		t->acc = 0;
		t->acc_t = b;
		t->out_t = b;
		if (s_speech) {
			t->vfrac += (uint64_t)OUT1_DIV * s_vox.mainclock;
			const uint32_t n = (uint32_t)(t->vfrac / SND1_HZ);
			t->vfrac -= (uint64_t)n * SND1_HZ;
			votrax_run(&s_vox, n);
			v += votrax_take(&s_vox) * 0.80;
			const uint8_t ar = (uint8_t)votrax_request(&s_vox);
			if (ar != t->nmi_in1) {
				t->nmi_in1 = ar;
				snd1_nmi();
			}
		}
		if (t->n_dac < MIXN)
			t->mix_dac[t->n_dac++] = (int32_t)(v * 32767.0);
	}
	if (tt > t->acc_t) {
		t->acc += dac1_level() * (double)(tt - t->acc_t);
		t->acc_t = tt;
	}
}

static uint8_t snd1_r(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (a < 0x1000) {
		if (a & 0x200) {
			riot_timer_check();
			return riot_io_r(a & 0x1f);
		}
		return t->snd_ram[a & 0x7f];
	}
	if (a >= 0x6000)
		return s_srom[a];
	return 0xff;
}
static void snd1_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	a &= 0x7fff;
	switch (a >> 12) {
	case 0:
		if (a & 0x200) {
			riot_timer_check();
			riot_io_w(a & 0x1f, v);
		} else
			t->snd_ram[a & 0x7f] = v;
		break;
	case 1:   // the DAC
		out1_to(s_snd.cycles);
		t->dac = v;
		break;
	case 2:   // votrax_data_w
		if (s_speech) {
			out1_to(s_snd.cycles);
			votrax_inflection_w(&s_vox, (uint8_t)(v >> 6));
			votrax_write(&s_vox, (uint8_t)(~v & 0x3f));
		}
		break;
	case 3:   // speech_clock_dac_w
		if (s_speech) {
			out1_to(s_snd.cycles);
			if (v < 0x40)
				v = 0x40;
			t->speech_clock = (uint32_t)(950000 + (v - 0xa0) * 5500);
			votrax_set_clock(&s_vox, t->speech_clock);
		}
		break;
	}
}

static void snd1_run_to(int64_t target)
{
	while (s_snd.cycles < target) {
		int64_t stop = t->out_t + OUT1_DIV;
		if (stop > target)
			stop = target;
		if (t->timer_end > s_snd.cycles && t->timer_end < stop)
			stop = t->timer_end;
		m6502_run_until(&s_snd, stop);
		riot_timer_check();
		out1_to(s_snd.cycles);
	}
}

static void write_sync1(uint8_t data)
{
	// the command to PA0-5 (inverted), the low 4 bits NANDed to PA7 (pa_w mask 0xbf)
	const uint8_t pa = (uint8_t)((~data & 0x3f) | (((data & 0x0f) != 0x0f) << 7));
	t->pa_in = (uint8_t)((t->pa_in & ~0xbf) | (pa & 0xbf));
	riot_edge();
}

// ---- rev. 2: two 6502, the DAC pair, two AY-3-8913, the SP0250 ----
static double dac2_level(void)
{
	const double dv = t->dacvol / 256.0, m = t->dac2 / 256.0;
	return dv * (2.0 * m - 1.0) * 0.25;
}
static void out2_dac_to(int64_t tt)   // (the DAC CPU's clock)
{
	while (t->out_t + OUT2_DIV <= tt) {
		const int64_t b = t->out_t + OUT2_DIV;
		t->acc += dac2_level() * (double)(b - t->acc_t);
		if (t->n_dac < MIXN)
			t->mix_dac[t->n_dac++] = (int32_t)(t->acc / OUT2_DIV * 32767.0);
		t->acc = 0;
		t->acc_t = b;
		t->out_t = b;
	}
	if (tt > t->acc_t) {
		t->acc += dac2_level() * (double)(tt - t->acc_t);
		t->acc_t = tt;
	}
}
static void out2_sp_to(int64_t tt)    // (the speech CPU's clock): the SP0250's samples, held, at the output rate
{
	for (;;) {
		const int64_t ns = t->sp_t + SP_DIV, no = t->sp_out_t + OUT2_DIV;
		if (ns <= no && ns <= tt) {
			t->sp_val = sp0250_next(&s_sp);
			t->sp_t = ns;
		} else if (no <= tt) {
			if (t->n_sp < MIXN)
				t->mix_sp[t->n_sp++] = t->sp_val * 32767 / 128;
			t->sp_out_t = no;
		} else
			break;
	}
}
static void out2_ay_to(int64_t tt)    // (the speech CPU's clock)
{
	while (tt > t->ay_t) {
		int64_t n = tt - t->ay_t;
		if (n > 1024)
			n = 1024;
		memset(s_aytmp, 0, sizeof(s_aytmp));
		const int k = ay8910_render(&s_ay[0], (uint32_t)n * 2, s_aytmp, 256);
		ay8910_render(&s_ay[1], (uint32_t)n * 2, s_aytmp, 256);
		for (int i = 0; i < k && t->n_ay < MIXN; i++)
			t->mix_ay[t->n_ay++] = s_aytmp[i];
		t->ay_t += n;
	}
}

static void nmi_state_update(void) { m6502_set_nmi(&s_ycpu, t->nmi_state && (t->speech_control & 1)); }

static void speech_control_w(uint8_t data)
{
	const uint8_t previous = t->speech_control;
	t->speech_control = data;
	nmi_state_update();
	// bit 2 to the 8913s' BDIR, bit 3 selects the chip, bit 4 to BC1
	if ((previous & 0x04) && !(data & 0x04)) {
		out2_ay_to(s_ycpu.cycles);
		ay8910_write(&s_ay[(data & 0x08) ? 0 : 1], ((data >> 4) & 1) ^ 1, t->psg_latch);
	}
	// bit 6: the SP0250's DATA PRESENT (rising: the latch read); bit 7: its RESET
	if (!(previous & 0x40) && (data & 0x40)) {
		out2_sp_to(s_ycpu.cycles);
		sp0250_write(&s_sp, t->sp_latch);
	}
	if ((previous ^ data) & 0x80) {
		out2_sp_to(s_ycpu.cycles);
		sp0250_reset(&s_sp);
	}
}

static uint8_t dcpu_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x4000)
		return t->snd_ram[a & 0x3ff];
	if (a < 0x8000)
		return 0xff;
	if (a < 0xc000) {   // audio_data_r
		m6502_set_irq(&s_snd, 0);
		return t->dcpu_latch;
	}
	return s_srom[0xc000 | (a & 0x1fff)];
}
static void dcpu_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x4000)
		t->snd_ram[a & 0x3ff] = v;
	else if (a < 0x8000) {
		out2_dac_to(s_snd.cycles);
		if (a & 1)
			t->dac2 = v;
		else
			t->dacvol = v;
	}
}
static void signal_audio_nmi(void)
{
	m6502_set_nmi(&s_snd, 1);
	m6502_set_nmi(&s_snd, 0);
}
static uint8_t ycpu_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x2000)
		return t->y_ram[a & 0x3ff];
	if (a >= 0xc000)
		return s_yrom[a];
	switch (a >> 11) {
	case 0x6000 >> 11: case 0x6800 >> 11: case 0x7000 >> 11: case 0x7800 >> 11:   // SB2
		out2_sp_to(s_ycpu.cycles);
		return (uint8_t)(0x7f | (sp0250_drq(&s_sp) ? 0x80 : 0));
	case 0xa800 >> 11:   // speech_data_r
		m6502_set_irq(&s_ycpu, 0);
		return t->ycpu_latch;
	case 0xb000 >> 11:
		signal_audio_nmi();
		return 0xff;
	}
	return 0xff;
}
static void ycpu_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x2000) {
		t->y_ram[a & 0x3ff] = v;
		return;
	}
	switch (a >> 13) {
	case 1: t->sp_latch = v; return;
	case 2: speech_control_w(v); return;
	case 4: t->psg_latch = v; return;
	case 5:
		if (a < 0xa800)
			t->nmi_rate = v;   // (picked up when the timer next expires)
		else if (a >= 0xb000 && a < 0xb800)
			signal_audio_nmi();
		return;
	}
}

static void snd2_run_to(int64_t target)
{
	while (s_snd.cycles < target || s_ycpu.cycles < target) {
		int64_t stop = t->out_t + OUT2_DIV;
		if (stop > target)
			stop = target;
		const int64_t ev = t->nmi_clr_at >= 0 && t->nmi_clr_at < t->nmi_set_at ? t->nmi_clr_at : t->nmi_set_at;
		if (ev < stop && ev > s_ycpu.cycles)
			stop = ev;
		// (the DAC CPU first, as MAME's device order)
		if (s_snd.cycles < stop)
			m6502_run_until(&s_snd, stop);
		if (s_ycpu.cycles < stop)
			m6502_run_until(&s_ycpu, stop);
		const int64_t now = stop;
		if (t->nmi_clr_at >= 0 && t->nmi_clr_at <= now) {
			t->nmi_state = 0;
			nmi_state_update();
			t->nmi_clr_at = -1;
		}
		if (t->nmi_set_at <= now) {
			t->nmi_state = 1;
			nmi_state_update();
			t->nmi_clr_at = t->nmi_set_at + 4;   // (SOUND2_CLOCK / 16)
			t->nmi_set_at += 4 * 256 * (256 - (int64_t)t->nmi_rate);
		}
		out2_dac_to(s_snd.cycles);
		out2_sp_to(s_ycpu.cycles);
		out2_ay_to(s_ycpu.cycles);
	}
}

static void write_sync2(uint8_t data)
{
	if (data != 0xff) {
		t->dcpu_latch = data;
		t->ycpu_latch = data;
		if (t->last_command == 0xff) {
			m6502_set_irq(&s_snd, 1);
			m6502_set_irq(&s_ycpu, 1);
		}
	}
	t->last_command = data;
}

// ---- the sound board against the main CPU's clock ----
static void snd_sync(void)
{
	if (s_rev2)
		snd2_run_to(t->now / (MAIN_HZ / SND2_HZ));
	else
		snd1_run_to((int64_t)((uint64_t)t->now * SND1_HZ / MAIN_HZ));
}

// ---- main CPU ----
static int64_t s_slice_start;
static int s_slice_n;
static inline int64_t main_clock(void) { return s_slice_start + (s_slice_n - s_main.icount); }

static uint8_t port_rd(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }

static uint8_t io_r(int o)
{
	switch (o) {
	case 0: return port_rd(s_port_dsw);
	case 1: return port_rd(s_port_in[1]);
	case 2:
		if (s_port_trackx >= 0)
			return (uint8_t)(port_rd(s_port_trackx) - t->track[0]);
		return port_rd(s_port_in[2]);
	case 3:
		if (s_port_tracky >= 0)
			return (uint8_t)(port_rd(s_port_tracky) - t->track[1]);
		return port_rd(s_port_in[3]);
	case 4:
		if (s_init == I_STOOGES) {   // stooges_joystick_r: P2, P3, P1, none
			static const int sel[4] = { 1, 2, 0, -1 };
			const int j = sel[t->joystick_select & 3];
			const uint8_t joy = j >= 0 ? (uint8_t)(port_rd(s_port_joy[j]) & 0x0f) : 0x0f;
			return (uint8_t)((port_rd(s_port_in[4]) & 0xf0) | joy);
		}
		return port_rd(s_port_in[4]);
	}
	return 0;
}

static void video_control_w(uint8_t data)
{
	// bit 0: the background's priority (MAME's update_partial up to the beam), bit 1 / 2: flip x / y
	if ((t->video_control ^ data) & 1) {
		const int v = (int)((main_clock() % FRAME) / HTOTAL);
		if (v < VIS_H) {
			for (int y = t->prio_upto; y <= v; y++)
				t->prio_lines[y] = t->video_control & 1;
			if (t->prio_upto < v + 1)
				t->prio_upto = v + 1;
		}
	}
	t->video_control = data & 7;
}

static void output_w(uint8_t data)
{
	if (s_reactor)
		data &= (uint8_t)~0xe0;
	else if (s_init == I_QBERT) {
		const uint8_t knock = (data >> 5) & 1;
		if (knock & ~t->knocker_prev && s_knock)
			t->knock_pos = 0;
		t->knocker_prev = knock;
		data &= (uint8_t)~0x20;
	} else if (s_init == I_QBERTQUB) {
		t->spritebank = (data >> 4) & 1;
		data = (uint8_t)(((data >> 1) & 0x10) | (data & ~0x30));
	} else if (s_init == I_STOOGES) {
		t->joystick_select = (data >> 5) & 3;
		data &= (uint8_t)~0x60;
	}
	video_control_w(data);   // (bit 4: the coin counter)
}

static void io_w(int o, uint8_t v)
{
	switch (o) {
	case 0: t->watchdog = 16; break;
	case 1:   // analog_reset_w
		t->track[0] = s_port_trackx >= 0 ? port_rd(s_port_trackx) : 0;
		t->track[1] = s_port_tracky >= 0 ? port_rd(s_port_tracky) : 0;
		break;
	case 2:   // sound_w (MAME's synchronize: the slice ends, the sound board catches up, then the command)
		t->pending_cmd = v;
		i86_abort(&s_main);
		break;
	case 3: output_w(v); break;
	}
}

static uint8_t main_r(void *ctx, uint32_t a)
{
	(void)ctx;
	a &= 0xffff;
	if (s_reactor) {
		switch (a >> 12) {
		case 3: return t->vram[a & 0x3ff];
		case 7: return (a & 7) < 5 ? io_r(a & 7) : 0;
		}
		return 0;
	}
	switch (a >> 12) {
	case 3: return (a & 0x800) ? t->vram[a & 0x3ff] : 0;
	case 5: return (a & 0x800) && (a & 7) < 5 ? io_r(a & 7) : 0;
	}
	return 0;
}
static void main_w(void *ctx, uint32_t a, uint8_t v)
{
	(void)ctx;
	a &= 0xffff;
	if (s_reactor) {
		switch (a >> 12) {
		case 2: t->spr[a & 0xff] = v; break;
		case 3: t->vram[a & 0x3ff] = v; break;
		case 6: t->pal[a & 0x1f] = v; break;
		case 7: io_w(a & 7, v); break;
		}
		return;
	}
	switch (a >> 12) {
	case 3:
		if (a & 0x800)
			t->vram[a & 0x3ff] = v;
		else
			t->spr[a & 0xff] = v;
		break;
	case 5:
		if (a & 0x800)
			io_w(a & 7, v);
		else
			t->pal[a & 0x1f] = v;
		break;
	}
}
static uint8_t main_in(void *ctx, uint16_t p) { (void)ctx; (void)p; return 0; }

static void main_map(void)
{
	for (int p = 0; p < 256; p++) {
		const int q = p & 15;   // (A16-A19 not decoded)
		const uint8_t *r = NULL;
		uint8_t *w = NULL;
		if (s_reactor) {
			if (q < 2)
				r = w = t->ram + q * 0x1000;
			else if (q == 4)
				r = w = t->charram;
			else if (q >= 8)
				r = s_rom + q * 0x1000;
		} else {
			if (q == 0)
				r = w = t->ram;
			else if (q == 1 || q == 2) {
				const int ram = s_m == M_G1_ROM ? 0 : s_m == M_G2_RAM_ROM ? q == 1 : 1;
				if (ram)
					r = w = t->ram + q * 0x1000;
				else
					r = s_rom + q * 0x1000;
			} else if (q == 4)
				r = w = t->charram;
			else if (q >= 6)
				r = s_rom + q * 0x1000;
		}
		s_main.rpage[p] = r;
		s_main.wpage[p] = w;
	}
	s_main.read = main_r;
	s_main.write = main_w;
	s_main.in = main_in;
	s_main.out = NULL;
	s_main.irq_ack = NULL;
	s_main.ctx = NULL;
}

static void snd_map(void)
{
	memset(s_snd.rpage, 0, sizeof(s_snd.rpage));
	memset(s_snd.wpage, 0, sizeof(s_snd.wpage));
	if (!s_rev2) {
		s_snd.read = snd1_r;
		s_snd.write = snd1_w;
		for (int p = 0x60; p < 0x80; p++)
			s_snd.rpage[p] = s_snd.rpage[p + 0x80] = s_srom + p * 256;
	} else {
		s_snd.read = dcpu_r;
		s_snd.write = dcpu_w;
		for (int p = 0; p < 0x40; p++)
			s_snd.rpage[p] = s_snd.wpage[p] = t->snd_ram + (p & 3) * 256;
		for (int p = 0xc0; p < 0x100; p++)
			s_snd.rpage[p] = s_srom + 0xc000 + (p & 0x1f) * 256;
		memset(s_ycpu.rpage, 0, sizeof(s_ycpu.rpage));
		memset(s_ycpu.wpage, 0, sizeof(s_ycpu.wpage));
		s_ycpu.read = ycpu_r;
		s_ycpu.write = ycpu_w;
		s_ycpu.ctx = NULL;
		for (int p = 0; p < 0x20; p++)
			s_ycpu.rpage[p] = s_ycpu.wpage[p] = t->y_ram + (p & 3) * 256;
		for (int p = 0xc0; p < 0x100; p++)
			s_ycpu.rpage[p] = s_yrom + p * 256;
	}
	s_snd.ctx = NULL;
}

// ---- video ----
static void gt_render(void)
{
	// charram: gfx_8x8x4_packed_msb, 128 characters; bgtiles: decoded at init
	static uint8_t chars[128 * 64];
	for (int c = 0; c < 128; c++)
		for (int i = 0; i < 32; i++) {
			const uint8_t b = s_snap->charram[c * 32 + i];
			chars[c * 64 + i * 2] = b >> 4;
			chars[c * 64 + i * 2 + 1] = b & 15;
		}
	for (int i = 0; i < 16; i++)
		rbx_video.palette[i] = s_snap->pal[i];
	const int fx = s_snap->flipx, fy = s_snap->flipy;
	const int lo = s_init == I_ROMTILES || s_init == I_QBERT || s_init == I_QBERTQUB || s_init == I_VIDVINCE;
	const int hi = s_init == I_ROMTILES || s_init == I_QBERT || s_init == I_QBERTQUB || s_init == I_SCREWLOO;
	const int himask = s_init == I_SCREWLOO ? 0xc0 : 0x80;
	// the bands of one priority
	int y0 = 0;
	while (y0 < VIS_H) {
		const int prio = s_snap->prio_lines[y0];
		int y1 = y0 + 1;
		while (y1 < VIS_H && s_snap->prio_lines[y1] == prio)
			y1++;
		// the background: opaque under the sprites, else pen 0 then the sprites then the background over them
		for (int y = y0; y < y1; y++) {
			uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
			const int ty = fy ? 239 - y : y;   // (MAME flips the tilemap about the visible area: 240 lines)
			const uint8_t *row = s_snap->vram + (ty >> 3) * 32;
			if (prio) {
				for (int x = 0; x < VIS_W; x++)
					d[x] = 0;
				continue;
			}
			for (int x = 0; x < VIS_W; x++) {
				const int tx = fx ? 255 - x : x;
				const uint8_t code = row[tx >> 3];
				const int rom = (code & himask) ? hi : lo;
				const uint8_t *g = rom ? s_bgtiles + code * 64 : chars + (code & 0x7f) * 64;
				d[x] = g[(ty & 7) * 8 + (tx & 7)];
			}
		}
		// the sprites (clip: x from 8)
		for (int offs = 0; offs < 256; offs += 4) {
			int sx = s_snap->spr[offs + 1] - 4;
			int sy = s_snap->spr[offs] - 13;
			const uint32_t code = ((255 ^ s_snap->spr[offs + 2]) + 256u * s_snap->spritebank) % s_nspr;
			if (fx)
				sx = 233 - sx;
			if (fy)
				sy = 228 - sy;
			if (sy >= y1 || sy + 16 <= y0 || sx >= VIS_W || sx + 16 <= 8)
				continue;
			const uint8_t *src = s_sprites + code * 256;
			for (int j = 0; j < 16; j++) {
				const int yy = sy + j;
				if (yy < y0 || yy >= y1)
					continue;
				const uint8_t *s = src + (fy ? 15 - j : j) * 16;
				uint16_t *d = rbx_video.bitmap + yy * rbx_video.pitch;
				for (int i = 0; i < 16; i++) {
					const int xx = sx + i;
					if (xx < 8 || xx >= VIS_W)
						continue;
					const uint8_t p = s[fx ? 15 - i : i];
					if (p)
						d[xx] = p;
				}
			}
		}
		if (prio) {
			for (int y = y0; y < y1; y++) {
				uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
				const int ty = fy ? 239 - y : y;   // (MAME flips the tilemap about the visible area: 240 lines)
				const uint8_t *row = s_snap->vram + (ty >> 3) * 32;
				for (int x = 0; x < VIS_W; x++) {
					const int tx = fx ? 255 - x : x;
					const uint8_t code = row[tx >> 3];
					const int rom = (code & himask) ? hi : lo;
					const uint8_t *g = rom ? s_bgtiles + code * 64 : chars + (code & 0x7f) * 64;
					const uint8_t p = g[(ty & 7) * 8 + (tx & 7)];
					if (p)
						d[x] = p;
				}
			}
		}
		y0 = y1;
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	for (int y = t->prio_upto; y < VIS_H; y++)
		t->prio_lines[y] = t->video_control & 1;
	t->prio_upto = 0;
	memcpy(s_snap->vram, t->vram, sizeof(s_snap->vram));
	memcpy(s_snap->charram, t->charram, sizeof(s_snap->charram));
	memcpy(s_snap->spr, t->spr, sizeof(s_snap->spr));
	memcpy(s_snap->prio_lines, t->prio_lines, sizeof(s_snap->prio_lines));
	for (int i = 0; i < 16; i++) {
		const uint8_t gb = t->pal[i * 2], r = t->pal[i * 2 + 1];
		s_snap->pal[i] = (uint32_t)combine4(r & 15) << 16 | (uint32_t)combine4(gb >> 4) << 8 | (uint32_t)combine4(gb & 15);
	}
	s_snap->flipx = (t->video_control >> 1) & 1;
	s_snap->flipy = (t->video_control >> 2) & 1;
	s_snap->spritebank = t->spritebank;
	rbx_video_frame_done();
}

// ---- frame ----
static void soft_reset(void);

static void run_main_to(int64_t target)
{
	while (t->now < target) {
		s_slice_start = t->now;
		s_slice_n = (int)(target - t->now);
		const int ran = i86_execute(&s_main, s_slice_n);
		t->now += ran;
		if (t->pending_cmd >= 0) {
			snd_sync();
			if (s_rev2)
				write_sync2((uint8_t)t->pending_cmd);
			else
				write_sync1((uint8_t)t->pending_cmd);
			t->pending_cmd = -1;
		}
	}
}

static void audio_out(void)
{
	int n = t->n_dac;
	if (s_rev2) {
		if (t->n_sp < n)
			n = t->n_sp;
		if (t->n_ay < n)
			n = t->n_ay;
	}
	for (int i = 0; i < n; i++) {
		int32_t v = t->mix_dac[i];
		if (s_rev2)
			v += t->mix_sp[i] + t->mix_ay[i];
		if (t->knock_pos >= 0) {
			v += s_knock[t->knock_pos];
			if ((uint32_t)++t->knock_pos >= s_knock_len)
				t->knock_pos = -1;
		}
		rbx_audio_put(v);
	}
	memmove(t->mix_dac, t->mix_dac + n, sizeof(int32_t) * (size_t)(t->n_dac - n));
	t->n_dac -= n;
	if (s_rev2) {
		memmove(t->mix_sp, t->mix_sp + n, sizeof(int32_t) * (size_t)(t->n_sp - n));
		t->n_sp -= n;
		memmove(t->mix_ay, t->mix_ay + n, sizeof(int32_t) * (size_t)(t->n_ay - n));
		t->n_ay -= n;
	}
}

static void gt_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	// the vblank's end (line 0): the NMI line drops
	const int64_t vb_end = t->vb_next - FRAME + (VTOTAL - VBSTART) * HTOTAL;
	if (t->now < vb_end) {
		run_main_to(vb_end);
	}
	i86_set_nmi(&s_main, 0);
	run_main_to(t->vb_next);
	snd_sync();
	vblank_capture();
	t->vb_next += FRAME;
	audio_out();
	// the vblank's start: the NMI, the watchdog (16 vblanks)
	i86_set_nmi(&s_main, 1);
	if (--t->watchdog <= 0)
		soft_reset();
}

// ---- init ----
static void sound_reset(void)
{
	if (!s_rev2) {
		// the 6532's device_reset (its timer keeps running from power on)
		t->pa_out = t->pa_ddr = t->pb_out = t->pb_ddr = 0;
		t->ie_timer = t->ie_edge = t->irq_edge = 0;
		t->pa7_dir = 0;
		riot_update_pb();
		riot_update_irq();
		riot_edge();
		if (s_speech)
			votrax_reset(&s_vox);
		m6502_reset(&s_snd);
	} else {
		sp0250_reset(&s_sp);
		ay8910_reset(&s_ay[0]);
		ay8910_reset(&s_ay[1]);
		m6502_reset(&s_snd);
		m6502_reset(&s_ycpu);
	}
}

static void soft_reset(void)   // (the watchdog: MAME's soft reset, the RAM kept)
{
	i86_reset(&s_main);
	sound_reset();
	t->watchdog = 16;
}

static void gt_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct gt_state, state_end));
	memset(t->ram, 0xff, 0x1000);   // (the NVRAM's DEFAULT_ALL_1)
	if (s_reactor)
		memset(t->ram, 0, 0x1000);
	t->pending_cmd = -1;
	t->knock_pos = -1;
	t->watchdog = 16;
	t->vb_next = VBSTART * HTOTAL;
	i86_init(&s_main);
	main_map();
	i86_reset(&s_main);
	m6502_init(&s_snd, M6502_NMOS);
	if (!s_rev2) {
		t->pa_in = 0xff;
		t->pa7 = 1;
		t->timershift = 10;
		t->timer_counting = 1;
		t->timer_end = (int64_t)256 << 10;
		t->timeout = -1000;
		t->speech_clock = 422000;   // (convert_speech_clock(0))
		if (s_speech)
			votrax_init(&s_vox, s_vox_rom, t->speech_clock);
	} else {
		m6502_init(&s_ycpu, M6502_NMOS);
		sp0250_init(&s_sp);
		for (int i = 0; i < 2; i++)
			ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, 2000000, AY8910_LEGACY_OUTPUT, 128, 8, 0);   // (0.5)
		t->nmi_set_at = 4 * 256 * 256;   // (device_start: rate 0)
		t->nmi_clr_at = -1;
		t->sp_t = -SP_DIV;   // (the first frame at the start)
	}
	snd_map();
	sound_reset();
}

static int match(const char *s, const char *name, size_t l) { return !strncmp(s, name, l) && strlen(name) == l; }

static int parse_machine(const char *machine, int *m, int *init)
{
	const char *c = strchr(machine, ':');
	const size_t l = c ? (size_t)(c - machine) : strlen(machine);
	*m = *init = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (match(machine, s_mnames[i], l))
			*m = i;
	if (c)
		for (int i = 0; i < I_COUNT; i++)
			if (!strcmp(c + 1, s_inames[i]))
				*init = i;
	return *m >= 0 && *init >= 0;
}
static int gt_supported(const char *machine)
{
	int m, i;
	return parse_machine(machine, &m, &i);
}

static void gt_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	s_snap = NULL;
	free(s_bgtiles);
	s_bgtiles = NULL;
	free(s_sprites);
	s_sprites = NULL;
	free(s_knock);
	s_knock = NULL;
	free(t);
	t = NULL;
}

static void decode_gfx(const uint8_t *bg, uint32_t bg_size, const uint8_t *spr, uint32_t spr_size)
{
	// bgtiles: gfx_8x8x4_packed_msb (256 characters)
	for (uint32_t c = 0; c < 256; c++)
		for (int i = 0; i < 32; i++) {
			const uint32_t o = c * 32 + (uint32_t)i;
			const uint8_t b = bg && o < bg_size ? bg[o] : 0;
			s_bgtiles[c * 64 + (uint32_t)i * 2] = b >> 4;
			s_bgtiles[c * 64 + (uint32_t)i * 2 + 1] = b & 15;
		}
	// sprites: 16 x 16, four planes a quarter of the region apart (the first the most significant)
	const uint32_t q = spr_size / 4;
	for (uint32_t c = 0; c < s_nspr; c++)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				int p = 0;
				for (int pl = 0; pl < 4; pl++) {
					const uint32_t bit = c * 256 + (uint32_t)y * 16 + (uint32_t)x;
					p = p << 1 | ((spr[pl * q + bit / 8] >> (7 - bit % 8)) & 1);
				}
				s_sprites[c * 256 + (uint32_t)y * 16 + (uint32_t)x] = (uint8_t)p;
			}
}

static int gt_init(const rbx_game *g)
{
	if (!parse_machine(g->machine, &s_m, &s_init)) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_reactor = s_m == M_REACTOR;
	s_rev2 = s_m == M_G2 || s_m == M_G2_RAM_ROM;
	s_speech = s_m == M_REACTOR || s_m == M_QBERT || s_m == M_QBERT_OLD || s_m == M_G1_VOTRAX;
	uint32_t bg_size = 0, spr_size = 0, vs = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *bg = rbx_region_opt("bgtiles", &bg_size);
	const uint8_t *spr = rbx_region("sprites", &spr_size);
	s_srom = rbx_region(s_rev2 ? "r2sound:audiocpu" : "r1sound:audiocpu", &s_srom_size);
	s_yrom = s_rev2 ? rbx_region("r2sound:speechcpu", &s_yrom_size) : NULL;
	s_vox_rom = s_speech ? rbx_region("votrax", &vs) : NULL;
	if (!s_rom || s_rom_size < 0x10000 || !spr || spr_size < 0x8000 || !s_srom || s_srom_size < 0x10000 ||
	    (s_rev2 && (!s_yrom || s_yrom_size < 0x10000)) || (s_speech && (!s_vox_rom || vs < 0x200))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_nspr = spr_size / 4 / 32;
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_bgtiles = malloc(256 * 64);
	s_sprites = malloc((size_t)s_nspr * 256);
	if (!t || !s_snap || !s_bgtiles || !s_sprites) {
		rbx_fail("%s: out of memory", g->set);
		gt_exit();
		return -1;
	}
	decode_gfx(bg, bg_size, spr, spr_size);
	res_weights();
	s_knock = NULL;
	s_knock_len = 0;
	const uint32_t rate = s_rev2 ? SND2_HZ / OUT2_DIV : SND1_HZ / OUT1_DIV;
	if (s_init == I_QBERT) {
		rbx_zip *z = rbx_samples_open("qbert");
		if (z) {
			s_knock = rbx_sample_load(z, "knocker", rate, &s_knock_len);
			rbx_zip_close(z);
		}
	}
	if (rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 16)) {
		rbx_fail("%s: out of memory", g->set);
		gt_exit();
		return -1;
	}
	s_port_dsw = rbx_port_find("DSW");
	static const char *const in_names[5] = { NULL, "IN1", "IN2", "IN3", "IN4" };
	for (int i = 1; i < 5; i++)
		s_port_in[i] = rbx_port_find(in_names[i]);
	s_port_trackx = rbx_port_find("TRACKX");
	s_port_tracky = rbx_port_find("TRACKY");
	s_port_joy[0] = rbx_port_find("P1JOY");
	s_port_joy[1] = rbx_port_find("P2JOY");
	s_port_joy[2] = rbx_port_find("P3JOY");
	gt_reset();
	return 0;
}

// ---- save state ----
static int cpu6502_state(void *ctx, const char *tag, m6502_t *c)
{
	return rbx_state_io(ctx, tag, c, M6502_STATE_SIZE);
}

static int gt_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "gottlieb", t, (uint32_t)offsetof(struct gt_state, state_end));
	rc |= rbx_state_io(ctx, "gt_main", &s_main, I86_STATE_SIZE);
	rc |= cpu6502_state(ctx, "gt_snd", &s_snd);
	if (!s_rev2) {
		if (s_speech)
			rc |= rbx_state_io(ctx, "gt_vox", &s_vox, sizeof(s_vox));
	} else {
		rc |= cpu6502_state(ctx, "gt_ycpu", &s_ycpu);
		rc |= rbx_state_io(ctx, "gt_sp", &s_sp, sizeof(s_sp));
		rc |= rbx_state_io(ctx, "gt_ay0", &s_ay[0], ay8910_state_size());
		rc |= rbx_state_io(ctx, "gt_ay1", &s_ay[1], ay8910_state_size());
	}
	return rc ? -1 : 0;
}

static int gt_save(void *ctx) { return gt_state(ctx, 0); }
static int gt_load(void *ctx) { return gt_state(ctx, 1); }

const rbx_driver rbx_drv_gottlieb = { "Gottlieb System 80", gt_init, gt_exit, gt_reset, gt_frame, gt_save, gt_load,
                                      gt_supported, gt_render, NULL };
