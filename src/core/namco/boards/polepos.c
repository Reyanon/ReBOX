/*  Namco Pole Position / Pole Position II: a Z80 (3.072 MHz) with the 06XX bus interface to the customs (51XX I/O
    and coins: MB8843, 52XX sample player: MB8843, 53XX I/O (steering, DIPs): MB8843, 54XX noise effects: MB8844), two
    Z8002s (3.072 MHz) drawing into the shared 16-bit video RAM, 256 x 224 at 60.6 Hz.
    Video: the 64 x 16 scrolling background in the top half, the road from the road ROMs in the bottom half, 64 zoomed
    16x16 / 32x32 4bpp sprites, the 32 x 32 alpha tilemap on top.
    Sound: the 8-voice quadrophonic WSG, the engine (a sample ROM through three filters), the 52XX's samples and the
    54XX's noises through their filters.
    Ported from MAME 0.289 src/mame/namco/polepos.cpp, polepos.h, polepos_v.cpp (BSD-3-Clause, copyright-holders:
    Ernesto Corvi, Juergen Buchmueller, Alex Pasadyn, Aaron Giles, Nicola Salmoria), polepos_a.cpp (BSD-3-Clause,
    copyright-holders: Derrick Renaud), namco06.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria), namco51.cpp
    (BSD-3-Clause, copyright-holders: Mike Harris, Aaron Giles), namco52.cpp, namco53.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles), namco54.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria, Aaron Giles),
    src/devices/sound/namco.cpp (POLEPOS_WSG, BSD-3-Clause, copyright-holders: Nicola Salmoria, Aaron Giles),
    src/devices/machine/74259.cpp (BSD-3-Clause, copyright-holders: AJR), adc0804.cpp (BSD-3-Clause,
    copyright-holders: AJR) and the filter models of src/devices/sound/disc_flt.cpp / disc_wav.cpp (BSD-3-Clause,
    copyright-holders: K.Wilkins, Derrick Renaud).
    This file is part of ReBOX. GPL-2.0-or-later.

    Machines: polepos (polepos, poleposj, poleposa1, poleposa1n, poleposa2, topracer, topracera, ppspeed, polepos2b),
    polepos2 (polepos2, polepos2a: the IC25 multiplier on the first Z8002).
    Not supported: the bootlegs without the Namco customs (topracern, polepos2bi, polepos2bs, grally).

    Sound differences: the 52XX / 54XX filters are the circuit's op-amp band-pass / two-pole filters as MAME's
    discrete models compute them, run at the output rate; the engine is computed at its own 24 kHz and held.
    Not done: the watchdog, coin counters / lockout, NVRAM kept across sessions (it starts all 0xff).

    Timing as MAME's: the screen starts at its vblank (line 240); the scanline timer cuts the CPUs' timeslices at
    every line; the 06XX's clock edges on their own grid from the control write's memory cycle.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/z8000/z8000.h"
#include "../../cpu/mb88xx/mb88xx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_H 224
#define VIS_Y0 16
#define LINES 264
#define VBL_LINE 240
#define LINE_CYCLES 192          // 24.576 MHz / 4 a 384-pixel line, in 3.072 MHz clocks
#define FRAME_CYCLES (LINES * LINE_CYCLES)
#define FRAME_MHZ 60606
#define CPU_CLOCK 3072000
#define SND_RATE 48000
#define SND_DIV (CPU_CLOCK / SND_RATE)   // (64 clocks a sample)
#define MCU_DIV 12               // (the MB88xx's cycle: 1.536 MHz / 6)
#define N06_TICK 64              // (24.576 MHz / 8 / 64)
#define ADC_CYCLES (74 * 8)      // (74 clocks of 384 kHz)
#define NPENS 0xf00

enum { M_POLEPOS, M_POLEPOS2 };
enum { CPU_MAIN, CPU_SUB1, CPU_SUB2, NCPU };
enum { C51, C52, C53, C54, NMCU };   // (also the customs' order: MAME's device order)
#define NDEV (NCPU + NMCU)

// ---- the set's configuration ----
static int s_m;
static const uint8_t *s_wave;
static uint8_t *s_rom_main, *s_rom_sub[2], *s_proms, *s_road, *s_scalelut, *s_engine, *s_s52;
static uint32_t s_s52_size;
static uint16_t *s_oprom[2];       // (the Z8002s' ROMs as host words, for the opcode fetches)
static uint8_t *s_chr, *s_tile, *s_spr, *s_bigspr;   // decoded, a byte a pixel
static uint32_t s_chr_n, s_tile_n, s_spr_n, s_bigspr_n;
static uint32_t s_pal[NPENS];
static uint8_t s_tx_trans[128];    // (the alpha colours' transparent pens, a bit a pen)
static uint16_t s_spr_trans[128];  // (the sprite colours' transparent pens)
static uint16_t s_vpm[256];        // (the vertical position modifier)
static const uint8_t *s_mcurom[NMCU];
static int s_port_in0, s_port_dswa, s_port_dswb, s_port_brake, s_port_accel, s_port_steer;

static z80 s_z80;
static z8002 s_z8k[2];
static mb88 s_mcu[NMCU];
static const uint8_t *s_rmap[256];

// ---- the board's state (saved) ----
typedef struct {
	uint8_t ctrl, state, stretch, on, nmi_line;
	int64_t next, period;
} n06_t;

typedef struct {
	uint32_t frequency, counter;
	int32_t volume[4];
	uint16_t waveform_select;
} wsg_voice_t;

typedef struct { double x0, x1, x2, y0, y1, y2, a1, a2, b0, b1, b2; } filt2_t;

static struct {
	uint16_t sprite16[0x800], road16[0x400], alpha16[0x400], view16[0x800];
	uint8_t nvram[0x800], ram[0x400];
	uint8_t latch;                // (the LS259's outputs)
	uint8_t in_reset[NDEV];
	int32_t irq_line;             // (the Z80's IRQ line)
	n06_t n06;
	struct { uint8_t cmd, porto, rw; } mc[NMCU];
	uint16_t addr52;              // (the 52XX's ROM address)
	uint8_t p52, o54[3];          // (the 52XX's / 54XX's DAC inputs)
	uint16_t scroll, vscroll;
	uint8_t sub_irq_mask, auto_start_mask, adc_input, chacl;
	// the ADC0804
	uint8_t adc_result, adc_intr, adc_busy;
	int64_t adc_done;
	// the controls
	uint8_t steer, steer_last, steer_delta, brake, accel;
	int16_t steer_accum;
	// polepos2: IC25
	int16_t last_result;
	int8_t last_signed;
	uint8_t last_unsigned;
	// the WSG
	uint8_t wsg_enable;
	uint8_t soundregs[0x40];
	wsg_voice_t v[8];
	// the engine
	uint32_t eng_pos;
	uint8_t eng_msb, eng_lsb, eng_enable;
	filt2_t eng_f[3];
	uint32_t eng_frac;
	double eng_out;
	// the 52XX / 54XX filters
	filt2_t d_f[3], d52[2];
	int64_t t;                    // (the scheduler's base time, CPU clocks)
	int64_t cpu_t[NDEV];
	uint64_t snd_frac;
} b;

// ---- the drawing's copy ----
typedef struct {
	uint16_t sprite16[0x800], road16[0x400], alpha16[0x400], view16[0x800];
	uint16_t scroll, vscroll;
	uint8_t chacl;
} snap_t;
static snap_t *s_snap;

// ---- the synced changes (a Z80 write's synchronize / set_input_line: applied at the end of the timeslice) ----
enum { P_RESET, P_N06_CTRL, P_N06_DATA };
static struct { uint8_t kind, a, v; int64_t t; } s_pend[32];
static int s_npend;
static int64_t s_now;

static void post(int kind, int a, int v)
{
	if (s_npend < (int)(sizeof(s_pend) / sizeof(s_pend[0]))) {
		s_pend[s_npend].kind = (uint8_t)kind;
		s_pend[s_npend].a = (uint8_t)a;
		s_pend[s_npend].v = (uint8_t)v;
		s_pend[s_npend].t = s_now;
		s_npend++;
	}
	z80_break = 1;
}

static int64_t main_now(void) { return b.cpu_t[CPU_MAIN] + (long)(s_z80.cyc - (unsigned long)b.cpu_t[CPU_MAIN]); }

// ---- the 06XX: the 51XX on channel 0, the 53XX on 1, the 52XX on 2, the 54XX on 3 ----
static const int s_ch[4] = { C51, C53, C52, C54 };

static void set_nmi(int state)
{
	if (state && !b.n06.nmi_line)
		z80_gen_nmi(&s_z80);
	b.n06.nmi_line = (uint8_t)(state != 0);
}

static void n06_edge(void)   // nmi_generate
{
	n06_t *x = &b.n06;
	const uint8_t c = x->ctrl;
	x->state ^= 1;
	if (x->state)
		b.mc[C51].rw = (c >> 4) & 1;   // (only the 51XX has the rw callback)
	set_nmi(x->state && !x->stretch);
	x->stretch = 0;
	for (int ch = 0; ch < 4; ch++)
		mb88_set_irq(&s_mcu[s_ch[ch]], ((c >> ch) & 1) && x->state);
	x->next += x->period;
}

static void n06_ctrl_sync(uint8_t data, int64_t now)
{
	n06_t *x = &b.n06;
	x->ctrl = data;
	if ((data & 0xe0) == 0) {
		x->on = 0;
		x->state = 0;
		set_nmi(0);
		for (int ch = 0; ch < 4; ch++)
			mb88_set_irq(&s_mcu[s_ch[ch]], 0);
	} else {
		if (data & 0x10) {
			set_nmi(0);
			x->stretch = 1;
		} else
			x->stretch = 0;
		x->period = (int64_t)(N06_TICK / 2) << ((data & 0xe0) >> 5);
		x->next = (now + N06_TICK - 1) / N06_TICK * N06_TICK;
		x->on = 1;
	}
}

static void n06_data_sync(uint8_t data)
{
	const n06_t *x = &b.n06;
	if (x->ctrl & 0x10)   // (write in read mode)
		return;
	if (x->ctrl & 1) b.mc[C51].porto = data;   // namco_51xx_device::write
	if (x->ctrl & 4) b.mc[C52].cmd = data;     // namco_52xx_device::write
	if (x->ctrl & 8) b.mc[C54].cmd = data;     // namco_54xx_device::write
}

static uint8_t n06_data_r(void)
{
	const n06_t *x = &b.n06;
	if (!(x->ctrl & 0x10))   // (read in write mode)
		return 0;
	uint8_t r = 0xff;
	if (x->ctrl & 1) r &= b.mc[C51].porto;
	if (x->ctrl & 2) r &= b.mc[C53].porto;
	return r;
}

// ---- the controls ----
static uint8_t steering_changed_r(void)
{
	const uint8_t steer_new = b.steer;
	b.steer_accum = (int16_t)(b.steer_accum + (int8_t)(steer_new - b.steer_last) * 2);
	b.steer_last = steer_new;
	if (b.steer_accum < 0) {
		b.steer_delta = 0;
		b.steer_accum++;
	} else if (b.steer_accum > 0) {
		b.steer_delta = 1;
		b.steer_accum--;
	}
	return (uint8_t)(b.steer_accum & 1);
}

static uint32_t in0_r(void)
{
	uint32_t v = rbx_port_read(s_port_in0);
	return (v & ~4u) | ((uint32_t)b.auto_start_mask << 2);   // (IPT_CUSTOM auto_start_r)
}

// ---- the custom MCUs' pins ----
static uint8_t mcu_k(void *u)
{
	const int m = (int)(intptr_t)u;
	switch (m) {
	case C51: return (uint8_t)((b.mc[m].rw << 3) | (b.mc[m].porto & 7));
	case C52: return (uint8_t)(b.mc[m].cmd & 0x0f);
	case C53: return 0;   // (hardwired to 0)
	default: return (uint8_t)(b.mc[m].cmd >> 4);
	}
}

static uint8_t mcu_r(void *u, int port)
{
	const int m = (int)(intptr_t)u;
	switch (m) {
	case C51: {
		const uint32_t v = port < 2 ? rbx_port_read(s_port_dswb) : in0_r();
		return (uint8_t)((port & 1 ? v >> 4 : v) & 0x0f);
	}
	case C52: {
		const uint8_t d = b.addr52 < s_s52_size ? s_s52[b.addr52] : 0xff;
		return port == 0 ? (uint8_t)(d & 0x0f) : port == 1 ? (uint8_t)(d >> 4) : 0;
	}
	case C53:
		if (port == 0) return steering_changed_r();
		if (port == 1) return b.steer_delta;
		return (uint8_t)(((port & 1) ? rbx_port_read(s_port_dswa) >> 4 : rbx_port_read(s_port_dswa)) & 0x0f);
	default:
		return port == 0 ? (uint8_t)(b.mc[m].cmd & 0x0f) : 0;
	}
}

static void mcu_o(void *u, uint8_t v, uint8_t mask)
{
	const int m = (int)(intptr_t)u;
	if (m == C54) {
		if (mask == 0x0f)
			b.o54[0] = v & 0x0f;
		else
			b.o54[1] = v >> 4;
	} else if (m == C52)
		b.addr52 = (uint16_t)((b.addr52 & 0x00ff) | (v << 8));
	else
		b.mc[m].porto = v;
}

static void mcu_p(void *u, uint8_t v)
{
	if ((int)(intptr_t)u == C52)
		b.p52 = v & 0x0f;
}

static void mcu_rw(void *u, int port, uint8_t v)
{
	const int m = (int)(intptr_t)u;
	if (m == C54 && port == 1)
		b.o54[2] = v & 0x0f;
	else if (m == C52 && port == 2)
		b.addr52 = (uint16_t)((b.addr52 & 0xfff0) | (v & 0x0f));
	else if (m == C52 && port == 3)
		b.addr52 = (uint16_t)((b.addr52 & 0xff0f) | ((v & 0x0f) << 4));
}

static int mcu_si(void *u) { (void)u; return 1; }   // (the 52XX's SI: pulled to +5V)

// ---- the WSG (POLEPOS_WSG) ----
static void wsg_w(int offset, uint8_t data)
{
	offset &= 0x3f;
	if (b.soundregs[offset] == data)
		return;
	b.soundregs[offset] = data;
	const int ch = (offset & 0x1f) >> 2;
	wsg_voice_t *voice = &b.v[ch];
	const uint8_t *r = b.soundregs;
	switch (offset & 0x23) {
	case 0x00:
	case 0x01:
		voice->frequency = r[ch * 4 + 0x00];
		voice->frequency += (uint32_t)r[ch * 4 + 0x01] << 8;
		break;
	case 0x23:
		voice->waveform_select = data & 7;
		/* fall through */
	case 0x02:
	case 0x03:
		voice->volume[0] = r[ch * 4 + 0x03] >> 4;
		voice->volume[1] = r[ch * 4 + 0x03] & 0x0f;
		voice->volume[2] = r[ch * 4 + 0x23] >> 4;
		voice->volume[3] = r[ch * 4 + 0x02] >> 4;
		if (r[ch * 4 + 0x23] & 8)
			voice->volume[0] = voice->volume[1] = voice->volume[2] = voice->volume[3] = 0;
		break;
	}
}

// ---- the engine (polepos_sound_device) ----
static void engine_lsb_w(uint8_t data)
{
	b.eng_lsb = data & 62;
	b.eng_enable = data & 1;
}

static void engine_msb_w(uint8_t data) { b.eng_msb = data & 63; }

// ---- the LS259 ----
static void latch_w(int bit, int d)
{
	if (((b.latch >> bit) & 1) == d)
		return;
	b.latch = (uint8_t)(b.latch ^ (1 << bit));
	switch (bit) {
	case 0:   // IRQON: 0 clears the Z80's IRQ
		if (!d)
			b.irq_line = 0;
		break;
	case 1:   // IOSEL: the customs' RESET (active low)
		for (int m = 0; m < NMCU; m++)
			post(P_RESET, NCPU + m, !d);
		break;
	case 2:   // CLSON
		b.wsg_enable = (uint8_t)d;
		if (!d) {
			engine_lsb_w(0);
			engine_msb_w(0);
		}
		break;
	case 3: b.adc_input = (uint8_t)d; break;
	case 4: post(P_RESET, CPU_SUB1, !d); break;   // RESB
	case 5: post(P_RESET, CPU_SUB2, !d); break;   // RESA
	case 6: b.auto_start_mask = (uint8_t)!d; break;
	case 7: b.chacl = (uint8_t)d; break;
	}
}

// ---- the ADC0804 ----
static uint8_t analog_r(void) { return b.adc_input & 1 ? b.accel : b.brake; }

static void adc_poll(void)
{
	if (b.adc_busy && main_now() >= b.adc_done) {
		b.adc_busy = 0;
		b.adc_result = analog_r();
		b.adc_intr = 1;
	}
}

static uint8_t port_in(z80 *z, uint8_t port)
{
	(void)z;
	(void)port;
	adc_poll();
	b.adc_intr = 0;
	return b.adc_result;
}

static void port_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	(void)port;
	(void)v;
	adc_poll();
	b.adc_intr = 0;
	if (!b.adc_busy) {
		b.adc_busy = 1;
		b.adc_done = main_now() + ADC_CYCLES;
	}
}

// ---- the Z80's map ----
static int vpos_now(void)
{
	const int64_t d = main_now() - (b.t - (b.t % FRAME_CYCLES));
	return (int)((VBL_LINE + (d / LINE_CYCLES)) % LINES);
}

static uint8_t mem_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x3000) return s_rom_main[a];
	if (a < 0x4000) return b.nvram[a & 0x7ff];
	if (a < 0x4800) return (uint8_t)b.sprite16[a & 0x7ff];
	if (a < 0x4c00) return (uint8_t)b.road16[a & 0x3ff];
	if (a < 0x5000) return (uint8_t)b.alpha16[a & 0x3ff];
	if (a < 0x5800) return (uint8_t)b.view16[a & 0x7ff];
	if (a < 0x8000) return 0;
	if (a < 0x9000) return b.ram[a & 0x3ff];   // (0x3c0-0x3ff: the sound registers, as written)
	if (a < 0xa000) return (a & 0x100) ? b.n06.ctrl : n06_data_r();
	if (a < 0xb000 && !(a & 0x300)) {   // READY
		uint8_t ret = 0xff;
		if (vpos_now() >= 128)
			ret ^= 0x02;
		adc_poll();
		if (b.adc_intr)
			ret ^= 0x08;
		return ret;
	}
	return 0;
}

static void mem_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x3000) return;
	if (a < 0x4000) { b.nvram[a & 0x7ff] = v; return; }
	if (a < 0x4800) { b.sprite16[a & 0x7ff] = (uint16_t)((b.sprite16[a & 0x7ff] & 0xff00) | v); return; }
	if (a < 0x4c00) { b.road16[a & 0x3ff] = (uint16_t)((b.road16[a & 0x3ff] & 0xff00) | v); return; }
	if (a < 0x5000) { b.alpha16[a & 0x3ff] = (uint16_t)((b.alpha16[a & 0x3ff] & 0xff00) | v); return; }
	if (a < 0x5800) { b.view16[a & 0x7ff] = (uint16_t)((b.view16[a & 0x7ff] & 0xff00) | v); return; }
	if (a < 0x8000) return;
	if (a < 0x9000) {
		b.ram[a & 0x3ff] = v;
		if ((a & 0x3c0) == 0x3c0)
			wsg_w(a & 0x3f, v);
		return;
	}
	if (a < 0xa000) {
		s_now = main_now() - 3;   // (MAME's time of the write: the start of its memory cycle)
		post((a & 0x100) ? P_N06_CTRL : P_N06_DATA, 0, v);
		return;
	}
	if (a < 0xb000) {
		switch (a & 0x300) {
		case 0x000: latch_w(a & 7, v & 1); break;
		case 0x100: break;   // (the watchdog)
		case 0x200: engine_lsb_w(v); break;
		case 0x300: engine_msb_w(v); break;
		}
	}
}

// ---- the Z8002s' map ----
static uint16_t ic25_r(uint32_t offset)
{
	int result;
	offset &= 0x1ff;
	if (offset < 0x100) {
		b.last_signed = (int8_t)(offset & 0xff);
		result = b.last_result & 0xff;
	} else {
		b.last_unsigned = (uint8_t)(offset & 0xff);
		result = (b.last_result >> 8) & 0xff;
		b.last_result = (int16_t)((int8_t)b.last_signed * (uint8_t)b.last_unsigned);
	}
	return (uint16_t)(result | (result << 8));
}

static uint16_t z8k_r(void *ctx, uint32_t a)
{
	const int n = (int)(intptr_t)ctx;
	a &= 0xffff;
	if (a < 0x8000) {
		if (n == 0 && s_m == M_POLEPOS2 && a >= 0x4000 && a < 0x6000)
			return ic25_r(a >> 1);
		const uint8_t *r = s_rom_sub[n] + a;
		return (uint16_t)(r[0] << 8 | r[1]);
	}
	if (a < 0x9000) return b.sprite16[(a >> 1) & 0x7ff];
	if (a < 0x9800) return b.road16[(a >> 1) & 0x3ff];
	if (a < 0xa000) return b.alpha16[(a >> 1) & 0x3ff];
	if (a < 0xb000) return b.view16[(a >> 1) & 0x7ff];
	return 0;
}

#define COMBINE(p, v, m) (*(p) = (uint16_t)((*(p) & ~(m)) | ((v) & (m))))

static void z8k_w(void *ctx, uint32_t a, uint16_t v, uint16_t mask)
{
	const int n = (int)(intptr_t)ctx;
	a &= 0xffff;
	if (a < 0x6000) return;
	if (a < 0x8000) {   // NVI enable: the mask shared, the line of this CPU
		v &= 1;
		b.sub_irq_mask = (uint8_t)v;
		if (!v)
			z8002_set_input(&s_z8k[n], Z8002_NVI_LINE, 0);
		return;
	}
	if (a < 0x9000) { COMBINE(&b.sprite16[(a >> 1) & 0x7ff], v, mask); return; }
	if (a < 0x9800) { COMBINE(&b.road16[(a >> 1) & 0x3ff], v, mask); return; }
	if (a < 0xa000) { COMBINE(&b.alpha16[(a >> 1) & 0x3ff], v, mask); return; }
	if (a < 0xb000) { COMBINE(&b.view16[(a >> 1) & 0x7ff], v, mask); return; }
	if (a >= 0xc000) {
		if ((a & 0x700) == 0x000) COMBINE(&b.scroll, v, mask);
		else if ((a & 0x700) == 0x100) COMBINE(&b.vscroll, v, mask);
	}
}

// ---- the video ----
static void draw_bg_line(const snap_t *sn, uint16_t *d, int y)
{
	const int row = y >> 3, fy = y & 7;
	for (int x = 0; x < VIS_W; x++) {
		const int tx = (x + sn->scroll) & 511;
		const uint16_t w = sn->view16[(tx >> 3) * 16 + row];
		const uint32_t code = ((w & 0xff) | ((w & 0x4000) >> 6)) % s_tile_n;
		const int color = (w & 0x3f00) >> 8;
		d[x] = (uint16_t)(0x200 + color * 4 + s_tile[code * 64 + (uint32_t)(fy * 8 + (tx & 7))]);
	}
}

static void draw_road_line(const snap_t *sn, uint16_t *d, int y)
{
	const uint8_t *road_bits1 = s_road + 0x2000, *road_bits2 = s_road + 0x4000;
	uint16_t scanline[256 + 8];
	uint16_t *dest = scanline;
	const int yoffs = ((s_vpm[y] + sn->vscroll) >> 3) & 0x1ff;
	const int roadpal = sn->road16[yoffs] & 15;
	const uint16_t pen_base = (uint16_t)(0x0b00 + (roadpal << 6));
	int xoffs = sn->road16[0x380 + (y & 0x7f)] & 0x3ff;
	const int xscroll = xoffs & 7;
	xoffs &= ~7;
	for (int x = 0; x < 256 / 8 + 1; x++, xoffs += 8) {
		if (xoffs & 0x200) {
			for (int i = 0; i < 8; i++)
				*dest++ = pen_base;
		} else {
			const int romoffs = ((y & 0x07f) << 6) + ((xoffs & 0x1f8) >> 3);
			const int control = s_road[romoffs];
			const int bits1 = road_bits1[romoffs];
			const int bits2 = road_bits2[(romoffs & 0xfff) | ((romoffs & 0x1000) >> 1)];
			int roadval = control & 0x3f;
			const int carin = control >> 7;
			for (int i = 8; i > 0; i--) {
				int bits = ((bits1 >> i) & 1) + (((bits2 >> i) & 1) << 1);
				if (!carin && bits) bits++;
				*dest++ = (uint16_t)(pen_base | (roadval & 0x3f));
				roadval += bits;
			}
		}
	}
	memcpy(d, &scanline[xscroll], VIS_W * sizeof(uint16_t));
}

static void zoom_sprite(uint16_t *bm, int pitch, int big, uint32_t code, int color, int flipx, int sx, int sy, int sizex,
                        int sizey)
{
	const int w = big ? 32 : 16;
	const uint8_t *gfxdata = big ? s_bigspr + (code % s_bigspr_n) * 1024 : s_spr + (code % s_spr_n) * 256;
	const uint32_t transmask = s_spr_trans[color];
	const int coloroffs = 0x300 + color * 16;
	const int offsxor = flipx ? (big ? 0x1f : 0x0f) : 0;
	for (int y = 0; y <= sizey; y++) {
		const int yy = (sy + y) & 0x1ff;
		if (yy >= 0x10 && yy < 0xf0) {
			int dy = s_scalelut[(y << 6) + sizey] & 0x1f;
			int xx = sx & 0x3ff;
			int siz = 0, offs = 0;
			if (!big) dy >>= 1;
			const uint8_t *src = gfxdata + dy * w;
			uint16_t *row = bm + (yy - VIS_Y0) * pitch;
			for (int x = big ? 0x40 : 0x20; x > 0; x--) {
				if (xx < 0x100) {
					const int pen = src[(offs / 2) ^ offsxor];
					if (!((transmask >> pen) & 1))
						row[xx] = (uint16_t)(pen + coloroffs);
				}
				offs++;
				siz = siz + 1 + sizex;
				if (siz & 0x40) {
					siz &= 0x3f;
					xx = (xx + 1) & 0x3ff;
				}
			}
		}
	}
}

static void pp_render(void)
{
	const snap_t *sn = s_snap;
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = bm + (y - VIS_Y0) * pitch;
		if (y < 128)
			draw_bg_line(sn, d, y);
		else
			draw_road_line(sn, d, y);
	}
	// sprites
	const uint16_t *posmem = &sn->sprite16[0x380], *sizmem = &sn->sprite16[0x780];
	for (int i = 0; i < 64; i++, posmem += 2, sizmem += 2) {
		const int sx = (posmem[1] & 0x3ff) - 0x40 + 4;
		const int sy = 512 - (posmem[0] & 0x1ff) + 1;
		const int sizex = (sizmem[1] & 0x3f00) >> 8;
		const int sizey = (sizmem[0] & 0x3f00) >> 8;
		const int code = sizmem[0] & 0x7f;
		const int flipx = (sizmem[0] >> 7) & 1;
		int color = sizmem[1] & 0x3f;
		if (sy >= 128) color |= 0x40;
		zoom_sprite(bm, pitch, (sizmem[0] >> 15) & 1, (uint32_t)code, color, flipx, sx, sy, sizex, sizey);
	}
	// the alpha layer
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = bm + (y - VIS_Y0) * pitch;
		const int row = y >> 3, fy = y & 7;
		for (int col = 0; col < 32; col++) {
			const int idx = row * 32 + col;
			const uint16_t w = sn->alpha16[idx];
			uint32_t code = (w & 0xff) | ((w & 0x4000) >> 6);
			int color = (w & 0x3f00) >> 8;
			if (!sn->chacl) {
				code &= 0xff;
				color = 0;
			}
			if (idx >= 32 * 16) color |= 0x40;
			code %= s_chr_n;
			const uint8_t *src = s_chr + code * 64 + fy * 8;
			const uint8_t tm = s_tx_trans[color];
			uint16_t *o = d + col * 8;
			for (int x = 0; x < 8; x++) {
				const int pen = src[x];
				if (!((tm >> pen) & 1))
					o[x] = (uint16_t)(color * 4 + pen);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	snap_t *sn = s_snap;
	memcpy(sn->sprite16, b.sprite16, sizeof(sn->sprite16));
	memcpy(sn->road16, b.road16, sizeof(sn->road16));
	memcpy(sn->alpha16, b.alpha16, sizeof(sn->alpha16));
	memcpy(sn->view16, b.view16, sizeof(sn->view16));
	sn->scroll = b.scroll;
	sn->vscroll = b.vscroll;
	sn->chacl = b.chacl;
	rbx_video_frame_done();
}

// ---- the sound ----
// filter2_context::setup (polepos_a.cpp) / calculate_filter2_coefficients (disc_flt.cpp)
enum { F_LOW, F_HIGH, F_BAND };
static void filt2_setup(filt2_t *f, int type, double fc, double d, double gain, double rate)
{
	const double two_over_T = 2 * rate, tt2 = two_over_T * two_over_T;
	const double w = rate * 2.0 * tan(M_PI * fc / rate), w2 = w * w;
	const double den = tt2 + d * w * two_over_T + w2;
	f->a1 = 2.0 * (-tt2 + w2) / den;
	f->a2 = (tt2 - d * w * two_over_T + w2) / den;
	switch (type) {
	case F_LOW: f->b0 = f->b2 = w2 / den; f->b1 = 2.0 * f->b0; break;
	case F_BAND: f->b0 = d * w * two_over_T / den; f->b1 = 0.0; f->b2 = -f->b0; break;
	default: f->b0 = f->b2 = tt2 / den; f->b1 = -2.0 * f->b0; break;
	}
	f->b0 *= gain;
	f->b1 *= gain;
	f->b2 *= gain;
	f->x0 = f->x1 = f->x2 = f->y0 = f->y1 = f->y2 = 0;
}

static void filt2_mbp(filt2_t *f, double r1, double r2, double r3, double c1, double c2, double rate)
{
	double r_in, gain;
	if (r2 == 0) {
		gain = 1;
		r_in = r1;
	} else {
		gain = r2 / (r1 + r2);
		r_in = 1.0 / (1.0 / r1 + 1.0 / r2);
	}
	const double fc = 1.0 / (2 * M_PI * sqrt(r_in * r3 * c1 * c2));
	const double d = (c1 + c2) / sqrt(r3 / r_in * c1 * c2);
	gain *= -r3 / r_in * c2 / (c1 + c2);
	filt2_setup(f, F_BAND, fc, d, gain, rate);
}

static inline double filt2_step(filt2_t *f, double x)
{
	f->x0 = x;
	f->y0 = -f->a1 * f->y1 - f->a2 * f->y2 + f->b0 * f->x0 + f->b1 * f->x1 + f->b2 * f->x2;
	f->x2 = f->x1;
	f->x1 = f->x0;
	f->y2 = f->y1;
	f->y1 = f->y0;
	return f->y0;
}

#define ENG_RATE 24000
static double s_vol_table[8];
static double s_r_filt_out[3], s_r_filt_total;

static void engine_setup(void)
{
	const double r166 = 1000.0, r167 = 2200.0, r168 = 4700.0, sh = 1.0 / (1.0 / r166 + 1.0 / 250);
	for (int i = 0; i < 8; i++)
		s_vol_table[i] = (((i & 4) ? r168 : sh) + ((i & 2) ? r167 : sh) + ((i & 1) ? r166 : sh) + 2200) / 10000;
	s_r_filt_out[0] = 4700;
	s_r_filt_out[1] = 7500;
	s_r_filt_out[2] = 10000;
	s_r_filt_total = 1.0 / (1.0 / 4700 + 1.0 / 7500 + 1.0 / 10000);
	filt2_mbp(&b.eng_f[0], 220e3, 33e3, 390e3, 0.01e-6, 0.01e-6, ENG_RATE);
	filt2_mbp(&b.eng_f[1], 150e3, 22e3, 330e3, 0.0047e-6, 0.0047e-6, ENG_RATE);
	filt2_setup(&b.eng_f[2], F_HIGH, 950, 1.0 / .707, 1, ENG_RATE);
}

static double engine_sample(void)
{
	if (!b.eng_enable)
		return 0;
	const uint32_t clock = (uint32_t)((CPU_CLOCK / 16) * ((b.eng_msb + 1) * 64 + b.eng_lsb + 1) / (64 * 64));
	const uint32_t step = (clock << 12) / ENG_RATE;
	const unsigned slot = (b.eng_msb >> 3) & 7;
	const double volume = s_vol_table[slot];
	const uint8_t *base = s_engine + slot * 0x800;
	const double x = (3.4 / 255 * base[(b.eng_pos >> 12) & 0x7ff] - 2) * volume;
	double i_total = 0;
	for (int k = 0; k < 3; k++) {
		double y = filt2_step(&b.eng_f[k], x);
		if (y > 1.5) y = 1.5;
		if (y < -2) y = -2;
		b.eng_f[k].y0 = y;   // (y1 keeps the unclipped value, as MAME)
		i_total += y / s_r_filt_out[k];
	}
	b.eng_pos += step;
	return i_total * s_r_filt_total / 2;
}

// the discrete circuit: the 54XX's three DACs into their band-pass filters, the 52XX's DAC into its two filters
#define VREF (5.0 * (1000.0 / (1500.0 + 1000.0)))
static double s_dac54[16], s_dac52[16];

static void disc_setup(void)
{
	static const double r54[4] = { 47e3, 22e3, 10e3, 4.7e3 }, r52[4] = { 100e3, 47e3, 22e3, 10e3 };
	double g54 = 0, g52 = 0;
	for (int i = 0; i < 4; i++) {
		g54 += 1.0 / r54[i];
		g52 += 1.0 / r52[i];
	}
	for (int v = 0; v < 16; v++) {
		double s54 = 0, s52 = 0;
		for (int i = 0; i < 4; i++)
			if ((v >> i) & 1) {
				s54 += 1.0 / r54[i];
				s52 += 1.0 / r52[i];
			}
		s_dac54[v] = 4.0 * s54 / g54;
		s_dac52[v] = 4.0 * s52 / g52;
	}
	const double rdac = 1.0 / g54;
	// (CHANL1 from the 54XX's R1, CHANL2 from its high nibble, CHANL3 from its low nibble)
	filt2_mbp(&b.d_f[0], rdac + 22e3, 12e3, 120e3, 0.0022e-6, 0.0022e-6, SND_RATE);
	filt2_mbp(&b.d_f[1], rdac + 15e3, 15e3, 120e3, 0.022e-6, 0.022e-6, SND_RATE);
	filt2_mbp(&b.d_f[2], rdac + 22e3, 22e3, 180e3, 0.047e-6, 0.047e-6, SND_RATE);
	filt2_setup(&b.d52[0], F_HIGH, 100, 1.0 / 0.3, 1, SND_RATE);
	filt2_setup(&b.d52[1], F_LOW, 1200, 1.0 / 0.8, 1, SND_RATE);
}

static double disc_sample(void)
{
	static const int src[3] = { 2, 1, 0 };   // (54XX_2, 54XX_1, 54XX_0)
	double out = 0;
	for (int k = 0; k < 3; k++) {
		// (the input through R1 and the shunt R3: the Millman voltage; the output clipped to the op-amp's rails, the
		// clipped value fed back)
		double y = filt2_step(&b.d_f[k], s_dac54[b.o54[src[k]]] - VREF);
		if (y > 5 - 1.5 - VREF) y = 5 - 1.5 - VREF;
		if (y < -VREF) y = -VREF;
		b.d_f[k].y1 = y;
		out += y;
	}
	double y = filt2_step(&b.d52[1], filt2_step(&b.d52[0], s_dac52[b.p52] - VREF)) * 0.5;
	if (y < 0) y = 0;
	if (y > 5.0 - 1.5 - VREF) y = 5.0 - 1.5 - VREF;
	return out + y;
}

// the WSG's voices for n output samples (MAME's 192 kHz stream averaged: 4 chip samples an output sample)
static void sound_render(int n)
{
	for (int i = 0; i < n; i++) {
		int32_t acc = 0;
		if (b.wsg_enable) {
			for (int vi = 0; vi < 8; vi++) {
				wsg_voice_t *v = &b.v[vi];
				const int vol = v->volume[0] + v->volume[1] + v->volume[2] + v->volume[3];
				if (!vol) {
					continue;
				}
				uint32_t c = v->counter;
				int32_t s = 0;
				for (int k = 0; k < 4; k++) {
					s += (int32_t)(s_wave[((v->waveform_select << 5) + ((c >> 17) & 0x1f)) & 0xff] & 0x0f) - 8;
					c += v->frequency;
				}
				v->counter = c;
				acc += s * vol;
			}
		}
		// (MAME: x / (128 x 8) a sample, 0.80 to each speaker; the four channels averaged to two, then mono)
		double out = (double)acc / 4.0 / 1024.0 * 0.80 / 4.0 * 32768.0;

		b.eng_frac += ENG_RATE;   // (the engine's 24 kHz samples held)
		if (b.eng_frac >= SND_RATE) {
			b.eng_frac -= SND_RATE;
			b.eng_out = engine_sample();
		}
		out += b.eng_out * 0.90 * 0.77 * 32768.0;
		out += disc_sample() * 0.90 * 16383.0;
		int32_t s = (int32_t)out;
		if (s > 32767) s = 32767;
		if (s < -32768) s = -32768;
		rbx_audio_put(s);
	}
}

// ---- scheduling ----
static void z80_reset_cpu(void)
{
	z80 *z = &s_z80;
	const unsigned long cyc = (unsigned long)b.cpu_t[CPU_MAIN];
	z80_init(z);
	z->read_byte = mem_r;
	z->write_byte = mem_w;
	z->port_in = port_in;
	z->port_out = port_out;
	z->userdata = NULL;
	z->read_map = s_rmap;
	z->int_data = 0xff;
	z->cyc = cyc;
}

static void z8k_setup(int n)
{
	z8002 *c = &s_z8k[n];
	c->user = (void *)(intptr_t)n;
	c->read_word = z8k_r;
	c->write_word = z8k_w;
	c->read_port = NULL;
	c->write_port = NULL;
	c->op_rom = s_oprom[n];
	c->op_rom_end = (n == 0 && s_m == M_POLEPOS2) ? 0x4000 : 0x8000;
}

static void apply_pending(void)
{
	for (int k = 0; k < s_npend; k++) {
		const int a = s_pend[k].a, v = s_pend[k].v;
		switch (s_pend[k].kind) {
		case P_RESET:
			if (v)
				b.in_reset[a] = 1;
			else if (b.in_reset[a]) {
				if (b.cpu_t[a] < b.t)
					b.cpu_t[a] = b.t;
				if (a == CPU_SUB1 || a == CPU_SUB2)
					z8002_reset(&s_z8k[a - CPU_SUB1]);
				else
					mb88_reset(&s_mcu[a - NCPU]);
				b.in_reset[a] = 0;
			}
			break;
		case P_N06_CTRL:
			n06_ctrl_sync((uint8_t)v, s_pend[k].t < b.t ? s_pend[k].t : b.t);
			break;
		case P_N06_DATA:
			n06_data_sync((uint8_t)v);
			break;
		}
	}
	s_npend = 0;
}

static void run_main(int64_t target)
{
	z80 *z = &s_z80;
	z80_break = 0;
	z80_check_interrupts(z, b.irq_line);
	z80_run(z, (unsigned long)target, &b.irq_line, 0);
	b.cpu_t[CPU_MAIN] += (long)(z->cyc - (unsigned long)b.cpu_t[CPU_MAIN]);
	z80_break = 0;
}

static void run_sub(int i, int64_t target)
{
	if (b.in_reset[i]) {
		b.cpu_t[i] = target;
		return;
	}
	const int64_t d = target - b.cpu_t[i];
	if (d <= 0)
		return;
	b.cpu_t[i] += z8002_execute(&s_z8k[i - CPU_SUB1], (int)d);
}

static void run_mcu(int i, int64_t target)
{
	if (b.in_reset[i]) {
		b.cpu_t[i] = target;
		return;
	}
	const int64_t d = target - b.cpu_t[i];
	if (d <= 0)
		return;
	const int used = mb88_execute(&s_mcu[i - NCPU], (int)((d + MCU_DIV - 1) / MCU_DIV));
	b.cpu_t[i] += (int64_t)used * MCU_DIV;
}

static void timeslice(int64_t target)
{
	if (b.cpu_t[CPU_MAIN] < target) {
		run_main(target);
		if (b.cpu_t[CPU_MAIN] < target)   // (a sync point)
			target = b.cpu_t[CPU_MAIN] > b.t ? b.cpu_t[CPU_MAIN] : b.t;
	}
	for (int i = CPU_SUB1; i <= CPU_SUB2; i++)
		if (b.cpu_t[i] < target)
			run_sub(i, target);
	for (int m = 0; m < NMCU; m++)
		run_mcu(NCPU + m, target);
	b.snd_frac += (uint64_t)(target - b.t);
	b.t = target;
	const int k = (int)(b.snd_frac / SND_DIV);
	if (k > 0) {
		b.snd_frac -= (uint64_t)k * SND_DIV;
		sound_render(k);
	}
	apply_pending();
}

// the controls once a frame: the wheel on the d-pad / stick (a dial), the gas on button 1, the brake on button 2
static void controls_frame(void)
{
	b.steer = (uint8_t)(b.steer + rbx_analog_dpad(1, RBX_IPT_DIAL, 4));
	const uint32_t in = rbx_input_bits(1);
	const int gas = (in & (RBX_IN_B1 | RBX_IN_PEDAL1)) != 0, brk = (in & (RBX_IN_B2 | RBX_IN_PEDAL2)) != 0;
	int a = b.accel + (gas ? 16 : -16), k = b.brake + (brk ? 16 : -16);
	b.accel = (uint8_t)(a < 0 ? 0 : a > 0x90 ? 0x90 : a);
	b.brake = (uint8_t)(k < 0 ? 0 : k > 0x90 ? 0x90 : k);
}

static void pp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	controls_frame();
	// a frame from the vblank's start (line 240): the vblank's end at line 16, the 64V IRQ at lines 64 and 192
	const int64_t start = b.t, end = start + FRAME_CYCLES;
	const int64_t ev_vbend = start + (LINES - VBL_LINE + VIS_Y0) * LINE_CYCLES;
	const int64_t ev64 = start + (LINES - VBL_LINE + 64) * LINE_CYCLES;
	const int64_t ev192 = start + (LINES - VBL_LINE + 192) * LINE_CYCLES;
	while (b.t < end) {
		int64_t target = b.t + LINE_CYCLES - (b.t - start) % LINE_CYCLES;   // (the scanline timer)
		if (end < target)
			target = end;
		if (b.n06.on && b.n06.next < target)
			target = b.n06.next > b.t ? b.n06.next : b.t;
		timeslice(target);
		if (b.n06.on && b.n06.next <= b.t)
			n06_edge();
		if (b.t == ev_vbend)
			mb88_set_tc(&s_mcu[C51], 1);
		if ((b.t == ev64 || b.t == ev192) && (b.latch & 1))
			b.irq_line = 1;
	}
	vblank_capture();
	mb88_set_tc(&s_mcu[C51], 0);
	if (b.sub_irq_mask) {
		z8002_set_input(&s_z8k[0], Z8002_NVI_LINE, 1);
		z8002_set_input(&s_z8k[1], Z8002_NVI_LINE, 1);
	}
}

// ---- init / reset ----
static void pp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(b.nvram, 0xff, sizeof(b.nvram));   // (DEFAULT_ALL_1)
	s_npend = 0;
	z80_break = 0;
	z80_reset_cpu();
	for (int n = 0; n < 2; n++) {
		z8002_init(&s_z8k[n]);
		z8k_setup(n);
		z8002_reset(&s_z8k[n]);
	}
	static const int types[NMCU] = { MB88_MB8843, MB88_MB8843, MB88_MB8843, MB88_MB8844 };
	for (int m = 0; m < NMCU; m++) {
		mb88 *c = &s_mcu[m];
		mb88_init(c, types[m]);
		c->rom = s_mcurom[m];
		c->rom_size = 0x400;
		c->userdata = (void *)(intptr_t)m;
		c->read_k = mcu_k;
		c->read_r = mcu_r;
		c->write_o = mcu_o;
		c->write_p = mcu_p;
		c->write_r = mcu_rw;
		c->read_si = m == C52 ? mcu_si : NULL;
		mb88_reset(c);
	}
	// the LS259 cleared at reset (from 0xff): the IRQ off, the customs and the Z8002s held in reset, the sound off,
	// the start line up (auto_start_mask 1)
	b.latch = 0;
	b.auto_start_mask = 1;
	b.in_reset[CPU_SUB1] = b.in_reset[CPU_SUB2] = 1;
	for (int m = 0; m < NMCU; m++)
		b.in_reset[NCPU + m] = 1;
	engine_setup();
	disc_setup();
}

static void pp_exit(void);

static void build_palette(void)
{
	uint32_t ind[128];
	for (int i = 0; i < 128; i++) {
		int c[3];
		for (int k = 0; k < 3; k++) {
			const int v = s_proms[i + k * 0x100];
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		ind[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
	}
	memset(s_tx_trans, 0, sizeof(s_tx_trans));
	memset(s_spr_trans, 0, sizeof(s_spr_trans));
	for (int i = 0; i < 64 * 4; i++) {   // alpha
		const int color = s_proms[0x300 + i] & 0x0f;
		s_pal[0x0000 + i] = ind[(color != 15) ? (0x020 + color) : 0x2f];
		s_pal[0x0100 + i] = ind[(color != 15) ? (0x060 + color) : 0x2f];
		if (color == 15) {
			s_tx_trans[i >> 2] |= (uint8_t)(1 << (i & 3));
			s_tx_trans[64 + (i >> 2)] |= (uint8_t)(1 << (i & 3));
		}
	}
	for (int i = 0; i < 64 * 4; i++)     // background
		s_pal[0x0200 + i] = ind[s_proms[0x400 + i] & 0x0f];
	for (int i = 0; i < 64 * 16; i++) {  // sprites
		const int color = s_proms[0xc00 + i] & 0x0f;
		s_pal[0x0300 + i] = ind[(color != 15) ? (0x010 + color) : 0x1f];
		s_pal[0x0700 + i] = ind[(color != 15) ? (0x050 + color) : 0x1f];
		if (color == 15) {
			s_spr_trans[i >> 4] |= (uint16_t)(1 << (i & 15));
			s_spr_trans[64 + (i >> 4)] |= (uint16_t)(1 << (i & 15));
		}
	}
	for (int i = 0; i < 64 * 16; i++)    // road
		s_pal[0x0b00 + i] = ind[0x040 + (s_proms[0x800 + i] & 0x0f)];
	for (int i = 0; i < 256; i++)
		s_vpm[i] = (uint16_t)((s_proms[0x500 + i] & 0x0f) + ((s_proms[0x600 + i] & 0x0f) << 4) + ((s_proms[0x700 + i] & 0x0f) << 8));
}

// charlayout_2bpp: planes at bits 0 / 4, pixels 0-3 from byte 0, 4-7 from byte 8
static void decode_char2(uint8_t *dst, const uint8_t *rom, uint32_t n)
{
	for (uint32_t t = 0; t < n; t++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint8_t v = rom[t * 16 + (uint32_t)((x < 4 ? 0 : 8) + y)];
				const int k = x & 3;
				dst[t * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)((((v >> (7 - k)) & 1) << 1) | ((v >> (3 - k)) & 1));
			}
}

// small / big sprite layouts: 4bpp, planes 0 / 4 in each half of the region, 4-pixel groups a byte apart
static void decode_spr(uint8_t *dst, const uint8_t *rom, uint32_t size, int w)
{
	const uint32_t half = size / 2, ebytes = (uint32_t)(w * w / 2) / 2, n = half / ebytes;
	for (uint32_t t = 0; t < n; t++)
		for (int y = 0; y < w; y++)
			for (int x = 0; x < w; x++) {
				const uint32_t o = t * ebytes + (uint32_t)(y * (w / 4) + (x >> 2));
				const int k = x & 3;
				const uint8_t lo = rom[o], hi = rom[half + o];
				dst[t * (uint32_t)(w * w) + (uint32_t)(y * w + x)] =
				    (uint8_t)((((lo >> (7 - k)) & 1) << 3) | (((lo >> (3 - k)) & 1) << 2) | (((hi >> (7 - k)) & 1) << 1) |
				              ((hi >> (3 - k)) & 1));
			}
}

static int find_machine(const char *m)
{
	return !strcmp(m, "polepos") ? M_POLEPOS : !strcmp(m, "polepos2") ? M_POLEPOS2 : -1;
}

static int pp_init(const rbx_game *g)
{
	uint32_t sz_main = 0, sz_sub[2] = { 0, 0 }, chars_sz = 0, tiles_sz = 0, spr_sz = 0, big_sz = 0, road_sz = 0;
	uint32_t lut_sz = 0, proms_sz = 0, wave_sz = 0, eng_sz = 0;
	s_m = find_machine(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine not supported", g->set);
		return -1;
	}
	s_rom_main = rbx_region("maincpu", &sz_main);
	s_rom_sub[0] = rbx_region("sub1", &sz_sub[0]);
	s_rom_sub[1] = rbx_region("sub2", &sz_sub[1]);
	uint8_t *chars = rbx_region("chars", &chars_sz);
	uint8_t *tiles = rbx_region("tiles", &tiles_sz);
	uint8_t *spr = rbx_region("sprites", &spr_sz);
	uint8_t *big = rbx_region("bigsprites", &big_sz);
	s_road = rbx_region("road", &road_sz);
	s_scalelut = rbx_region("scalelut", &lut_sz);
	s_proms = rbx_region("proms", &proms_sz);
	s_wave = rbx_region("namco", &wave_sz);
	s_engine = rbx_region("engine", &eng_sz);
	s_s52 = rbx_region("52xx", &s_s52_size);
	static const char *const regs[NMCU] = { "51xx:mcu", "52xx:mcu", "53xx:mcu", "54xx:mcu" };
	int ok = 1;
	for (int m = 0; m < NMCU; m++) {
		uint32_t n = 0;
		s_mcurom[m] = rbx_region(regs[m], &n);
		if (!s_mcurom[m] || n < 0x400)
			ok = 0;
	}
	if (!s_rom_main || sz_main < 0x3000 || !s_rom_sub[0] || sz_sub[0] < 0x8000 || !s_rom_sub[1] || sz_sub[1] < 0x8000 ||
	    !chars || chars_sz < 0x1000 || !tiles || tiles_sz < 0x1000 || !spr || spr_sz < 0x4000 || !big || big_sz < 0x10000 ||
	    !s_road || road_sz < 0x5000 || !s_scalelut || lut_sz < 0x1000 || !s_proms || proms_sz < 0x1000 || !s_wave ||
	    wave_sz < 0x100 || !s_engine || eng_sz < 0x4000 || !s_s52)
		ok = 0;
	if (!ok) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_chr_n = chars_sz / 16;
	s_tile_n = tiles_sz / 16;
	s_spr_n = (spr_sz / 2) / 64;
	s_bigspr_n = (big_sz / 2) / 256;
	s_chr = (uint8_t *)malloc(s_chr_n * 64);
	s_tile = (uint8_t *)malloc(s_tile_n * 64);
	s_spr = (uint8_t *)malloc(s_spr_n * 256);
	s_bigspr = (uint8_t *)malloc(s_bigspr_n * 1024);
	s_snap = (snap_t *)calloc(1, sizeof(snap_t));
	for (int n = 0; n < 2; n++)
		s_oprom[n] = (uint16_t *)malloc(0x8000);
	if (!s_chr || !s_tile || !s_spr || !s_bigspr || !s_snap || !s_oprom[0] || !s_oprom[1]) {
		pp_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	for (int n = 0; n < 2; n++)
		for (int i = 0; i < 0x4000; i++)
			s_oprom[n][i] = (uint16_t)(s_rom_sub[n][i * 2] << 8 | s_rom_sub[n][i * 2 + 1]);
	decode_char2(s_chr, chars, s_chr_n);
	decode_char2(s_tile, tiles, s_tile_n);
	decode_spr(s_spr, spr, spr_sz, 16);
	decode_spr(s_bigspr, big, big_sz, 32);
	build_palette();
	s_port_in0 = rbx_port_find("IN0");
	s_port_dswa = rbx_port_find("DSWA");
	s_port_dswb = rbx_port_find("DSWB");
	s_port_brake = rbx_port_find("BRAKE");
	s_port_accel = rbx_port_find("ACCEL");
	s_port_steer = rbx_port_find("STEER");
	for (int p = 0; p < 256; p++)
		s_rmap[p] = p < 0x30 ? s_rom_main + p * 256 : (p >= 0x30 && p < 0x40) ? b.nvram + (p & 7) * 256
		          : (p >= 0x80 && p < 0x90) ? b.ram + (p & 3) * 256 : NULL;
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		pp_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	pp_reset();
	return 0;
}

static void pp_exit(void)
{
	rbx_video_wait_idle();
	free(s_chr);
	free(s_tile);
	free(s_spr);
	free(s_bigspr);
	free(s_snap);
	free(s_oprom[0]);
	free(s_oprom[1]);
	s_chr = s_tile = s_spr = s_bigspr = NULL;
	s_snap = NULL;
	s_oprom[0] = s_oprom[1] = NULL;
}

// ---- save states ----
static int pp_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "pp", &b, sizeof(b));
	z80 c = s_z80;
	rc |= rbx_state_io(ctx, "pp_z80", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "pp_z8k0", (uint8_t *)&s_z8k[0] + Z8002_STATE_OFFSET, (uint32_t)Z8002_STATE_SIZE);
	rc |= rbx_state_io(ctx, "pp_z8k1", (uint8_t *)&s_z8k[1] + Z8002_STATE_OFFSET, (uint32_t)Z8002_STATE_SIZE);
	static const char *const mtags[NMCU] = { "pp_mcu0", "pp_mcu1", "pp_mcu2", "pp_mcu3" };
	for (int m = 0; m < NMCU; m++)
		rc |= rbx_state_io(ctx, mtags[m], (uint8_t *)&s_mcu[m] + MB88_STATE_OFFSET, (uint32_t)MB88_STATE_SIZE);
	if (!rc && load) {
		c.read_byte = mem_r;
		c.write_byte = mem_w;
		c.port_in = port_in;
		c.port_out = port_out;
		c.userdata = NULL;
		c.read_map = s_rmap;
		c.op_rom = NULL;
		s_z80 = c;
		s_npend = 0;
	}
	return rc ? -1 : 0;
}

static int pp_save(void *ctx) { return pp_state(ctx, 0); }
static int pp_load(void *ctx) { return pp_state(ctx, 1); }
static int pp_supported(const char *machine) { return find_machine(machine) >= 0; }

const rbx_driver rbx_drv_polepos = { "Namco Pole Position", pp_init, pp_exit, pp_reset, pp_frame, pp_save, pp_load,
                                     pp_supported, pp_render, NULL };
