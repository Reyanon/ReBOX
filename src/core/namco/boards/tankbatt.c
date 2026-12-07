/*  Namco Tank Battalion. Ported from MAME src/mame/namco/tankbatt.cpp (BSD-3-Clause, copyright-holders: Brad Oliver);
    the sound follows the netlist of src/mame/namco/nl_tankbatt.cpp (BSD-3-Clause, copyright-holders: Ryan Holtz).
    A 6502 at 768 kHz, a 32x32 layer of 1 bpp characters, eight 3x3 bullets from RAM, an IRQ every 32 lines and the NMI
    at vblank when enabled. The sound board is TTL and op-amp circuitry; MAME solves it as a netlist, here it is an
    approximation of the same parts: the noise shift register (CD4006 + XOR), the two square waves through CD4066
    switches, the hit and shoot envelopes chopped by the noise into multiple-feedback band-pass filters, the engine's
    Schmitt-trigger oscillator into the 7492 divider and its RC low-pass, mixed through the netlist's resistors.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define LINES 264
#define LINE_CYCLES 48          // (384 pixels a line at 6.144 MHz, the CPU at 768 kHz)
#define VY0 16
#define VH 224
#define SND_RATE 48000          // (3 samples per line: 16000 lines a second)
#define SUB 2                   // (the sound's steps per output sample: 96 kHz)

static uint8_t *s_rom, *s_chars, *s_prom;
static uint32_t s_rom_size, s_chars_size, s_prom_size;
static m6502_t s_cpu;
static int s_port_p1, s_port_p2, s_port_dsw;
static uint8_t s_bullet_pix;

// the sound's constants (from the netlist's parts)
static float s_dt;
static float s_mfb[2][2][2][2];   // [hit / shoot][switch][row][col]: (I - dt A)^-1
static float s_mfb_k[2][3];       // [filter]: 1 / (R3 C2), the input's conductance 1 / (R1 + Ron), 1 / C1
static float s_mfb_r2[2];         // [filter]: 1 / R2
static float s_osc_k;             // (the engine's RC step factor)

static struct {
	uint8_t ram[0x800], vram[0x400];
	uint8_t latch0, latch1, vblank, irq;
	int64_t end;
	uint32_t frame;
	// sound
	int64_t snd_steps;            // (the sound's steps done: CPU cycles x 3 / 8)
	uint32_t lfsr;                // (the CD4006: bit k = stage k + 1 from D2's input)
	uint8_t div_cnt, div_qa, osc_hi, ckb, cka, sub;
	float cap_hit, cap_shoot;     // (C10, C11: the envelopes)
	float mfb[2][2];              // (the band-pass filters: C16's and C15's voltages)
	float osc_v;                  // (C14)
	float c13;                    // (the engine's low-pass)
	float dc_x, dc_y, acc;
	uint8_t state_end;
} t;

static struct { uint8_t ram[0x10], vram[0x400]; } s_vs;

// ---- video ----
static void tankbatt_render(void)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int row = VY0 / 8; row < (VY0 + VH) / 8; row++)
		for (int col = 0; col < 32; col++) {
			const uint8_t code = s_vs.vram[row * 32 + col];
			const uint8_t *f = s_chars + code * 8;
			const uint16_t on = (uint16_t)(code | 1);
			uint16_t *d = bm + (row * 8 - VY0) * pitch + col * 8;
			for (int j = 0; j < 8; j++, d += pitch) {
				const int v = f[j];
				for (int k = 0; k < 8; k++)
					d[k] = (v >> (7 - k)) & 1 ? on : 0;
			}
		}
	const uint16_t b = s_bullet_pix ? 0xff : 0;
	for (int offs = 0; offs < 0x10; offs += 2) {
		const int x = s_vs.ram[offs + 1], y = 255 - s_vs.ram[offs] - 2 - VY0;
		for (int j = 0; j < 3; j++) {
			if (y + j < 0 || y + j >= VH)
				continue;
			for (int k = 0; k < 3; k++)
				if (x + k < 256)
					bm[(y + j) * pitch + x + k] = b;
		}
	}
}

// ---- sound ----
// netlist parts: R31 / R32 470, R35 / R36 4.7k, R37 6.8k, R42 / R43 22k, R44 33k, R45 47k, R46-R49 4.7k, R50 / R51 150k,
// R52 220k, R54 470k, R56 / R58-R61 1k, C10-C13 2.2u, C14 0.1u, C15-C18 0.01u; the CD4066's on resistance
#define RON 270.0f
#define V_TTL_HI 4.0f
#define V_TTL_LO 0.1f
#define V_OP_HI 3.5f
#define V_OP_LO 0.05f
// the engine oscillator: the netlist has R46 4.7k with C14 0.1u, but MAME clocks the 7492 at about 220 Hz (measured from
// its output), not the 1.3 kHz this model gives with 4.7k: R46 is set for MAME's rate
#define R46 24e3f
#define V_BIAS (5.0f * 22.0f / (22.0f + 33.0f))   // (R43 / R44: the LM324s' + inputs)

static void snd_consts(void)
{
	s_dt = 1.0f / (float)(SND_RATE * SUB);
	static const float r1[2] = { 150e3f, 47e3f }, r2[2] = { 22e3f, 6.8e3f }, r3[2] = { 470e3f, 150e3f };
	const float c = 0.01e-6f;
	for (int f = 0; f < 2; f++) {
		s_mfb_k[f][0] = 1.0f / (r3[f] * c);
		s_mfb_k[f][1] = 1.0f / (r1[f] + RON);
		s_mfb_k[f][2] = 1.0f / c;
		s_mfb_r2[f] = 1.0f / r2[f];
		for (int sw = 0; sw < 2; sw++) {
			// state x = C16's voltage (node - bias), y = C15's (node - output):
			//   dx/dt = (y - x) / (R3 C2), dy/dt = (g s (Vc - x - Vb) - (x + Vb) / R2 - (y - x) / R3) / C1
			const float a = s_mfb_k[f][0], g = sw ? s_mfb_k[f][1] : 0.0f;
			const float a00 = -a, a01 = a;
			const float a10 = -(g + s_mfb_r2[f] - 1.0f / r3[f]) / c, a11 = -1.0f / (r3[f] * c);
			const float m00 = 1.0f - s_dt * a00, m01 = -s_dt * a01, m10 = -s_dt * a10, m11 = 1.0f - s_dt * a11;
			const float det = m00 * m11 - m01 * m10;
			s_mfb[f][sw][0][0] = m11 / det;
			s_mfb[f][sw][0][1] = -m01 / det;
			s_mfb[f][sw][1][0] = -m10 / det;
			s_mfb[f][sw][1][1] = m00 / det;
		}
	}
	// C14 through R46 and R52 (220k)
	const float rp = R46 * 220e3f / (R46 + 220e3f);
	s_osc_k = 1.0f - expf(-s_dt / (rp * 0.1e-6f));
}

// one band-pass step: the envelope cap (charged through 470 ohms and a diode, drained into the filter when the noise
// closes the switch); returns the op-amp's output
static float mfb_step(int f, int trig, int sw, float *cap)
{
	float *v = t.mfb[f];
	if (trig) {
		const float i = (V_TTL_HI - 0.65f - *cap) / 470.0f;
		if (i > 0)
			*cap += i * s_dt / 2.2e-6f;
	}
	const float vc = *cap;
	const float g = sw ? s_mfb_k[f][1] : 0.0f;
	const float b1 = (g * (vc - V_BIAS) - V_BIAS * s_mfb_r2[f]) * s_mfb_k[f][2];
	const float x = v[0], y = v[1] + s_dt * b1;
	v[0] = s_mfb[f][sw][0][0] * x + s_mfb[f][sw][0][1] * y;
	v[1] = s_mfb[f][sw][1][0] * x + s_mfb[f][sw][1][1] * y;
	if (sw)   // (the cap's current into the filter's node)
		*cap -= g * (vc - (v[0] + V_BIAS)) * s_dt / 2.2e-6f;
	float o = v[0] + V_BIAS - v[1];
	if (o > V_OP_HI)
		o = V_OP_HI;
	if (o < V_OP_LO)
		o = V_OP_LO;
	return o;
}

static void snd_step(int64_t step)
{
	const int line = (int)((step / (6 * SUB / 2)) % LINES);   // (6 steps a line at 96 kHz)
	const uint8_t l1 = t.latch1;
	// the noise: the CD4006 shifts on 2V's falling edge
	if ((step % (6 * SUB / 2)) == 0 && (line & 3) == 0) {
		uint32_t in = ((t.lfsr >> 4) ^ (t.lfsr >> 16)) & 1;   // (D2+5 xor D4+4)
		if (!(t.lfsr & 0x3ffff))
			in = 1;   // (the op-amp's lock-up guard)
		t.lfsr = ((t.lfsr << 1) | in) & 0x3ffff;
	}
	const int noise = (t.lfsr >> 12) & 1;   // (D3+4)
	const float hit = mfb_step(0, (l1 >> 5) & 1, noise, &t.cap_hit);
	const float shoot = mfb_step(1, (l1 >> 4) & 1, noise, &t.cap_shoot);
	// the engine: the Schmitt trigger (R47-R49) on C14, its output through the XOR gates into the 7492
	{
		const int b = (int)(((l1 >> 3) & 1) ^ !t.osc_hi);   // (6K B: ENGINE_HI xor the inverted op-amp)
		const float vo = t.osc_hi ? V_OP_HI : V_OP_LO, vb = b ? V_TTL_HI : V_TTL_LO;
		const float target = (vo / R46 + vb / 220e3f) / (1.0f / R46 + 1.0f / 220e3f);
		t.osc_v += (target - t.osc_v) * s_osc_k;
		const float th = (5.0f + vo) / 3.0f;
		if (t.osc_hi && t.osc_v > th)
			t.osc_hi = 0;
		else if (!t.osc_hi && t.osc_v < th)
			t.osc_hi = 1;
		const int ckb = (int)(((l1 >> 3) & 1) ^ !t.osc_hi);
		if ((l1 >> 2) & 1) {   // (OFF: the 7492 held in reset)
			t.div_cnt = 0;
			t.div_qa = 0;
		} else if (t.ckb && !ckb)
			t.div_cnt = (uint8_t)(t.div_cnt == 5 ? 0 : t.div_cnt + 1);
		t.ckb = (uint8_t)ckb;
		static const uint8_t seq[6] = { 0, 1, 2, 4, 5, 6 };   // (QD QC QB)
		const int q = seq[t.div_cnt];
		const int cka = (q & 1) ^ ((q >> 2) & 1);   // (6K D: QB xor QD clocks the 7492's A half)
		if (!((l1 >> 2) & 1) && t.cka && !cka)
			t.div_qa ^= 1;
		t.cka = (uint8_t)cka;
	}
	// the mix: R35 / R36 (when their switches close), R56 x2 and R59 meet at the output; C13 behind R59
	float gs = 1e-3f * 3.0f, is = (hit + shoot + t.c13) * 1e-3f;
	if (l1 & 1) {
		const float g = 1.0f / (4.7e3f + RON);
		gs += g;
		is += g * ((line >> 2) & 1 ? V_TTL_HI : V_TTL_LO);
	}
	if (l1 & 2) {
		const float g = 1.0f / (4.7e3f + RON);
		gs += g;
		is += g * ((line >> 1) & 1 ? V_TTL_HI : V_TTL_LO);
	}
	const float m = is / gs;
	{
		static const uint8_t seq[6] = { 0, 1, 2, 4, 5, 6 };
		const int qq = seq[t.div_cnt];
		const float vq = (t.div_qa ? V_TTL_HI : V_TTL_LO) + (qq & 1 ? V_TTL_HI : V_TTL_LO) + (qq & 4 ? V_TTL_HI : V_TTL_LO);
		t.c13 += ((vq - 3.0f * t.c13) * 1e-3f + (m - t.c13) * 1e-3f) * s_dt / 2.2e-6f;
	}
	t.acc += m;
	if (++t.sub == SUB) {
		const float x = t.acc * (1.0f / SUB);
		t.acc = 0;
		t.sub = 0;
		t.dc_y = x - t.dc_x + 0.99993f * t.dc_y;   // (a DC block; MAME's stream keeps the op-amps' bias)
		t.dc_x = x;
		rbx_audio_put((int32_t)lrintf(t.dc_y * 10000.0f));   // (NETLIST_STREAM_OUTPUT: 10000 / 32768 a volt)
	}
}

static void snd_sync(int64_t cycles)
{
	const int64_t target = cycles * (6 * SUB / 2) / LINE_CYCLES;
	while (t.snd_steps < target)
		snd_step(t.snd_steps++);
}

// ---- the 6502's bus ----
static uint8_t rd(void *c, uint16_t a)
{
	(void)c;
	a &= 0x3fff;
	if ((a & 0x0c00) == 0x0c00 && !(a & 0x2000)) {
		const int o = a & 0x1f;
		if (o < 0x08)
			return (uint8_t)(((rbx_port_read(s_port_p1) >> o) & 1) << 7);
		if (o < 0x10)
			return (uint8_t)(((rbx_port_read(s_port_p2) >> (o & 7)) & 1) << 7);
		if (o >= 0x18)
			return (uint8_t)(((rbx_port_read(s_port_dsw) >> (o & 7)) & 1) << 7);
	}
	return 0;
}

static void update_nmi(void) { m6502_set_nmi(&s_cpu, t.vblank && (t.latch1 & 0x80)); }

static void wr(void *c, uint16_t a, uint8_t v)
{
	(void)c;
	a &= 0x3fff;
	if ((a & 0x0c00) != 0x0c00 || (a & 0x2000))
		return;
	const int o = a & 0x1f;
	if (o < 0x08)
		t.latch0 = (uint8_t)((t.latch0 & ~(1 << o)) | ((v & 1) << o));
	else if (o < 0x10) {
		snd_sync(s_cpu.cycles);
		t.latch1 = (uint8_t)((t.latch1 & ~(1 << (o & 7))) | ((v & 1) << (o & 7)));
		update_nmi();
	} else if (o < 0x18) {   // (INTACK)
		t.irq = 0;
		m6502_set_irq(&s_cpu, 0);
	}
}

// ---- init / frame ----
static void tankbatt_reset(void);

static int tankbatt_init(const rbx_game *g)
{
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_chars = rbx_region("chars", &s_chars_size);
	s_prom = rbx_region("proms", &s_prom_size);
	if (!s_rom || s_rom_size < 0x2000 || !s_chars || s_chars_size < 0x800 || !s_prom || s_prom_size < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw = rbx_port_find("DSW");
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(256, VH, 256)) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	rbx_audio.frame_mhz = (uint32_t)(16000ull * 1000000ull / LINES / 1000);
	for (int i = 0; i < 256; i++) {   // (MAME's guessed resistors: 0xc0 + 0x3f with the intensity bit)
		const int v = s_prom[i], lvl = 0xc0 + 0x3f * (v & 1);
		rbx_video.palette[i] = (uint32_t)((((v >> 1) & 1) * lvl) << 16 | (((v >> 2) & 1) * lvl) << 8 | ((v >> 3) & 1) * lvl);
	}
	s_bullet_pix = (uint8_t)((s_chars[8] >> 3) & 1);   // (bulletlayout: the bit 64 + 2 + 2 of the characters)
	snd_consts();
	tankbatt_reset();
	return 0;
}

static void tankbatt_exit(void) { }

static void tankbatt_reset(void)
{
	memset(&t, 0, offsetof(__typeof__(t), state_end));
	memset(&s_vs, 0, sizeof(s_vs));
	t.osc_v = 2.0f;
	t.c13 = V_TTL_LO;
	t.dc_x = (2.0f * V_BIAS + V_TTL_LO) / 3.0f;   // (the DC block starts at the resting level)
	for (int f = 0; f < 2; f++) {   // (the filters at rest: the node at 0 V, the output at the bias)
		t.mfb[f][0] = -V_BIAS;
		t.mfb[f][1] = -V_BIAS;
	}
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = rd;
	s_cpu.write = wr;
	for (int p = 0; p < 256; p++) {
		const int q = p & 0x3f;
		if (q >= 0x20)
			s_cpu.rpage[p] = s_rom + (q - 0x20) * 256;
		else if ((q & 0x0f) < 0x08)
			s_cpu.rpage[p] = s_cpu.wpage[p] = t.ram + (q & 7) * 256;
		else if ((q & 0x0f) < 0x0c)
			s_cpu.rpage[p] = s_cpu.wpage[p] = t.vram + (q & 3) * 256;
	}
	m6502_reset(&s_cpu);
}

static void tankbatt_frame(void)
{
	for (int line = 0; line < LINES; line++) {
		if (line == VY0 + VH) {   // (vblank: the update, the NMI gate)
			rbx_video_wait_idle();
			memcpy(s_vs.ram, t.ram, sizeof(s_vs.ram));
			memcpy(s_vs.vram, t.vram, sizeof(s_vs.vram));
			rbx_video_frame_done();
			t.vblank = 1;
			update_nmi();
		} else if (line == VY0) {
			t.vblank = 0;
			update_nmi();
		}
		if (line >= 16 && ((line - 16) & 31) == 0) {   // (the 16V timer: lines 16, 48, ... 240)
			t.irq = 1;
			m6502_set_irq(&s_cpu, 1);
		}
		t.end += LINE_CYCLES;
		m6502_run_until(&s_cpu, t.end);
	}
	snd_sync(t.end);
	t.frame++;
}

static int tankbatt_state(void *ctx, int load)
{
	int rc = 0;
	rc |= rbx_state_io(ctx, "tankbatt", &t, (uint32_t)offsetof(__typeof__(t), state_end));
	rc |= rbx_state_io(ctx, "tankbatt_cpu", &s_cpu, M6502_STATE_SIZE);
	(void)load;
	return rc ? -1 : 0;
}

static int tankbatt_save(void *ctx) { return tankbatt_state(ctx, 0); }
static int tankbatt_load(void *ctx) { return tankbatt_state(ctx, 1); }
static int tankbatt_supported(const char *machine) { return !strcmp(machine, "tankbatt"); }

const rbx_driver rbx_drv_tankbatt = { "Namco Tank Battalion", tankbatt_init, tankbatt_exit, tankbatt_reset, tankbatt_frame,
                                      tankbatt_save, tankbatt_load, tankbatt_supported, tankbatt_render, NULL };
