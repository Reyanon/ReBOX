/*  Sun Electronics Route 16 hardware (Route 16 and its licenses / bootlegs, Route X, Speak & Rescue, Stratovox, Space
    Echo, Speak & Help). Ported from MAME 0.289 src/mame/sunelectronics/route16.cpp (BSD-3-Clause, copyright-holders:
    Zsolt Vasvari).
    Two Z80 at 2.5 MHz sharing 1 KB of RAM (MAME's quantum: 4 cycles), each with its own 256 x 256 bitmap of 2 bits a
    pixel; the two colour PROMs (with the palette registers) give a 3-bit colour each, ORed. IRQ 0 of the first CPU at
    vblank (Space Echo: the second CPU's IRQ 0 at 2880 Hz too). An AY-3-8910 at 1.25 MHz; Stratovox and the Speak &
    Rescue family also an SN76477 (from the AY's port A) and an 8-bit DAC on the second CPU (the voice).
    Not done: Jongputer, T.T Mahjong, VS Computer Mahjong (mahjong).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/sn76477.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 2500000
#define AY_CLOCK 1250000
#define LINES 260
#define LINE_CYCLES 160          // (320 pixels at 5 MHz: 64 us)
#define FRAME_MHZ 60096          // (5 MHz / (320 x 260))
#define VIS_Y0 8
#define VIS_H 240
#define VIS_W 256
#define SLICE 4                  // (MAME set_maximum_quantum: cpu clock / 4)

enum { M_ROUTE16, M_ROUTEX, M_STRATVOX, M_SPEAKRES, M_SPACECHO, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "route16", "routex", "stratvox", "speakres", "spacecho" };

static int s_m;
static uint8_t *s_rom1, *s_rom2, *s_proms;
static uint32_t s_rom1_size, s_rom2_size, s_proms_size;
static int s_port[3];
static z80 s_cpu1, s_cpu2;
static const uint8_t *s_map1[256], *s_map2[256];
static ay8910_t s_ay;
static sn76477_t s_sn;
static int32_t *s_mix;
static float *s_snbuf;
static int s_mix_cap;
static uint32_t s_rate;

static struct {
	uint8_t shared[0x400];
	uint8_t vram[2][0x4000];
	uint8_t palreg[2], flip, prot, dac;
	int irq1, irq2;
	uint64_t spk_cyc;              // (speakres_out2_w: the first CPU's cycle count at the write)
	uint64_t ay_frac, irq2_frac;
	uint64_t end1, end2;           // (the CPUs' cycle targets: the slices on a fixed grid)
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t vram[2][0x4000];
	uint8_t palreg[2], flip;
} *s_snap;

static uint8_t z_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }
static void z_out1(z80 *z, uint8_t port, uint8_t v)   // cpu1_io_map (by the port address's high byte)
{
	(void)port;
	if (z->mem_ptr & 0x0100)
		ay8910_address_w(&s_ay, v);
	else
		ay8910_data_w(&s_ay, v);
}

// ---- the first CPU ----
static uint8_t cpu1_read(void *u, uint16_t a)
{
	(void)u;
	const uint32_t romend = s_m == M_ROUTE16 ? 0x3000 : 0x4000;
	if (a < romend) return a < s_rom1_size ? s_rom1[a] : 0;
	if (s_m == M_ROUTE16 && a < 0x3002) {   // route16_prot_r
		t->prot++;
		return (uint8_t)(1 << ((t->prot >> 1) & 7));
	}
	if (a >= 0x4000 && a < 0x4400) return t->shared[a - 0x4000];
	if (a == 0x4800) return (uint8_t)rbx_port_read(s_port[0]);
	if (a == 0x5000) return (uint8_t)rbx_port_read(s_port[1]);
	if (a == 0x5800) return (uint8_t)rbx_port_read(s_port[2]);
	if (a == 0x6000 && (s_m == M_SPEAKRES || s_m == M_SPACECHO)) {   // speakres_in3_r
		const uint64_t us = ((uint64_t)s_cpu1.cyc - t->spk_cyc) * 2 / 5;   // (2.5 cycles a us)
		uint8_t d = 0;
		if (us > 0x3000) d |= 1;
		if (us > 0x2000) d |= 2;
		if (us > 0x3000) d |= 4;
		return (uint8_t)~d;
	}
	if (a == 0x6400 && s_m == M_ROUTEX)   // routex_prot_r (the read of LD A,(6400) at 002f)
		return s_cpu1.pc - 3 == 0x2f ? 0xfb : 0x00;
	if (a >= 0x8000 && a < 0xc000) return t->vram[0][a - 0x8000];
	return 0;
}
static void cpu1_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4400) t->shared[a - 0x4000] = v;
	else if (a == 0x4800) t->palreg[0] = v & 0x1f;
	else if (a == 0x5000) {
		t->palreg[1] = v & 0x1f;
		t->flip = (v >> 5) & 1;
	} else if (a == 0x5800 && (s_m == M_SPEAKRES || s_m == M_SPACECHO))
		t->spk_cyc = s_cpu1.cyc;
	else if (a >= 0x8000 && a < 0xc000) t->vram[0][a - 0x8000] = v;
}

// ---- the second CPU ----
static uint8_t cpu2_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_rom2_size ? s_rom2[a] : 0;
	if (a >= 0x4000 && a < 0x4400) return t->shared[a - 0x4000];
	if (a >= 0x8000 && a < 0xc000) return t->vram[1][a - 0x8000];
	return 0;
}
static void cpu2_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a == 0x2800 && s_m != M_ROUTE16 && s_m != M_ROUTEX) t->dac = v ^ 0x80;   // stratvox_dac_w
	else if (a >= 0x4000 && a < 0x4400) t->shared[a - 0x4000] = v;
	else if (a >= 0x8000 && a < 0xc000) t->vram[1][a - 0x8000] = v;
}

static void sn_w(void *user, uint8_t data)   // stratvox_sn76477_w (the AY's port A)
{
	(void)user;
	sn76477_enable_w(&s_sn, data & 1);
	sn76477_vco_w(&s_sn, (data >> 1) & 1);
	sn76477_envelope_w(&s_sn, (data >> 2) & 1, (data >> 3) & 1);
	sn76477_mixer_w(&s_sn, (data >> 4) & 1, (data >> 5) & 1, (data >> 6) & 1);
}

static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map,
                    void (*out)(z80 *, uint8_t, uint8_t))
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = z_in;
	z->port_out = out;
	z->read_map = map;
}

// ---- video ----
static void r16_render(void)
{
	static const uint32_t rgb[8] = { 0x000000, 0xff0000, 0x00ff00, 0xffff00, 0x0000ff, 0xff00ff, 0x00ffff, 0xffffff };
	for (int i = 0; i < 8; i++)
		rbx_video.palette[i] = rgb[i];
	const uint8_t *p1 = s_proms, *p2 = s_proms + 0x100;
	const int strat = s_m != M_ROUTE16 && s_m != M_ROUTEX;
	const uint32_t pr0 = s_snap->palreg[0], pr1 = s_snap->palreg[1];
	const uint32_t b1 = strat ? pr0 << 2 : (((pr0 << 6) & 0x80) | (pr0 << 2)) & 0xff;
	const uint32_t b2 = strat ? pr1 << 2 : (((pr1 << 6) & 0x80) | (pr1 << 2)) & 0xff;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		const int sy = s_snap->flip ? 255 - y : y;
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		const uint8_t *v1 = s_snap->vram[0] + sy * 64, *v2 = s_snap->vram[1] + sy * 64;
		for (int x = 0; x < VIS_W; x++) {
			const int sx = s_snap->flip ? 255 - x : x;
			const int sh = sx & 3;
			const uint8_t d1 = (uint8_t)(v1[sx >> 2] >> sh), d2 = (uint8_t)(v2[sx >> 2] >> sh);
			const uint32_t i1 = ((d1 >> 3) & 2) | (d1 & 1), i2 = ((d2 >> 3) & 2) | (d2 & 1);
			const uint32_t x2 = strat ? (((uint32_t)d1 << 3) & 0x80) | (((uint32_t)d1 << 7) & 0x80) : 0;
			const uint8_t c1 = p1[(b1 | i1) & 0xff], c2 = p2[(x2 | b2 | i2) & 0xff];
			d[x] = (uint16_t)((c1 | c2) & 7);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->vram, sizeof(t->vram));
	s_snap->palreg[0] = t->palreg[0];
	s_snap->palreg[1] = t->palreg[1];
	s_snap->flip = t->flip;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void r16_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	z_setup(&s_cpu1, cpu1_read, cpu1_write, s_map1, z_out1);
	z_setup(&s_cpu2, cpu2_read, cpu2_write, s_map2, z_out);
	ay8910_reset(&s_ay);
	t->dac = 0x80;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int r16_supported(const char *machine) { return machine_of(machine) >= 0; }

static void r16_exit(void)
{
	rbx_video_wait_idle();
	free(s_mix);
	s_mix = NULL;
	free(s_snbuf);
	s_snbuf = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static void patch(uint32_t a, uint8_t v)
{
	if (a < s_rom1_size)
		s_rom1[a] = v;
}

static int r16_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom1 = rbx_region("cpu1", &s_rom1_size);
	s_rom2 = rbx_region("cpu2", &s_rom2_size);
	s_proms = rbx_region("proms", &s_proms_size);
	if (!s_rom1 || !s_rom2 || !s_proms || s_proms_size < 0x200) {
		rbx_fail("%s: ROM regions missing", g->set);
		r16_exit();
		return -1;
	}
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	if (!strcmp(init, "route16") || !strcmp(init, "route16a") || !strcmp(init, "route16d")) {
		patch(0x105, 0); patch(0x106, 0); patch(0x107, 0);   // (remove jp nz,4109)
	}
	if (!strcmp(init, "route16")) {
		patch(0x731, 0); patch(0x732, 0); patch(0x733, 0);
		patch(0x0e9, 0x3a); patch(0x747, 0xc3); patch(0x748, 0x56); patch(0x749, 0x07);
	} else if (!strcmp(init, "route16a") || !strcmp(init, "route16c")) {
		patch(0x0e9, 0x3a); patch(0x754, 0xc3); patch(0x755, 0x63); patch(0x756, 0x07);   // (init_route16c)
		if (!strcmp(init, "route16a")) {
			patch(0x72a, 0); patch(0x72b, 0); patch(0x72c, 0);
		}
	} else if (!strcmp(init, "route16d")) {
		patch(0x0e9, 0x3a); patch(0x735, 0); patch(0x736, 0); patch(0x737, 0);
		patch(0x74b, 0xc3); patch(0x74c, 0x5a); patch(0x74d, 0x07);
	}
	ay8910_init(&s_ay, 0, AY_CLOCK, 0, 128, 3, 0);   // (AY8910_LEGACY_OUTPUT, 0.5)
	if (s_m != M_ROUTE16 && s_m != M_ROUTEX)
		s_ay.port_a_write = sn_w;
	s_rate = ay8910_rate(&s_ay);
	sn76477_init(&s_sn, s_rate);
	s_sn.noise_clock_res = 47e3;
	s_sn.noise_filter_res = 150e3;
	s_sn.noise_filter_cap = 0.001e-6;
	s_sn.decay_res = 3.3e6;
	s_sn.attack_decay_cap = 1e-6;
	s_sn.attack_res = 4.7e3;
	s_sn.amplitude_res = 200e3;
	s_sn.feedback_res = 55e3;
	s_sn.vco_voltage = 5.0 * 2 / (2 + 10);
	s_sn.vco_cap = 0.022e-6;
	s_sn.vco_res = 100e3;
	s_sn.pitch_voltage = 5.0;
	s_sn.slf_cap = 1e-6;
	s_sn.slf_res = 75e3;
	s_sn.one_shot_cap = 2.2e-6;
	s_sn.one_shot_res = 4.7e3;
	sn76477_start(&s_sn, 0, 0, 0, 0, 0, 0, 1);
	s_mix_cap = (int)(s_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snbuf = (float *)calloc((size_t)s_mix_cap, sizeof(float));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_snbuf || !s_snap || rbx_audio_setup(s_rate) || rbx_video_setup(VIS_W, VIS_H, 8)) {
		rbx_fail("%s: out of memory", g->set);
		r16_exit();
		return -1;
	}
	memset(s_map1, 0, sizeof(s_map1));
	memset(s_map2, 0, sizeof(s_map2));
	const uint32_t romend = s_m == M_ROUTE16 ? 0x30 : 0x40;
	for (uint32_t p = 0; p < romend; p++)
		if (p * 256 + 256 <= s_rom1_size)
			s_map1[p] = s_rom1 + p * 256;
	for (uint32_t p = 0; p < 0x20; p++)
		if (p * 256 + 256 <= s_rom2_size)
			s_map2[p] = s_rom2 + p * 256;
	static const char *const names[3] = { "DSW", "P1", "P2" };
	for (int i = 0; i < 3; i++)
		s_port[i] = rbx_port_find(names[i]);
	r16_reset();
	return 0;
}

static void r16_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int strat = s_m != M_ROUTE16 && s_m != M_ROUTEX;
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {
			vblank_capture();
			s_cpu1.int_data = 0xff;
			t->irq1 = 1;   // (irq0_line_hold)
		}
		for (int c = 0; c < LINE_CYCLES; c += SLICE) {
			t->end1 += SLICE;
			if (s_cpu1.cyc < t->end1)
				z80_run(&s_cpu1, (unsigned long)t->end1, &t->irq1, 1);
			if (s_m == M_SPACECHO) {   // (the second CPU's IRQ at 48 x 60 Hz)
				t->irq2_frac += (uint64_t)SLICE * 2880;
				if (t->irq2_frac >= CPU_CLOCK) {
					t->irq2_frac -= CPU_CLOCK;
					s_cpu2.int_data = 0xff;
					t->irq2 = 1;
				}
			}
			t->end2 += SLICE;
			if (s_cpu2.cyc < t->end2)
				z80_run(&s_cpu2, (unsigned long)t->end2, &t->irq2, 1);
		}
		// (the AY at its clock for the line, the SN76477 and the DAC at the AY's samples)
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		int k = ay8910_render(&s_ay, clocks, s_mix + n, s_mix_cap - n);
		if (strat && k > 0) {
			sn76477_render(&s_sn, s_snbuf, k);
			const int32_t dac = ((int32_t)t->dac - 128) * 64;   // (0.25 of full scale, centred)
			for (int i = 0; i < k; i++)
				s_mix[n + i] += (int32_t)(s_snbuf[i] * 16384.0f) + dac;
		}
		n += k;
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map, void (*out)(z80 *, uint8_t, uint8_t))
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = z_in;
		c.port_out = out;
		c.userdata = NULL;
		c.read_map = map;
		*z = c;
	}
	return rc;
}

static int r16_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "route16", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "r16_cpu1", &s_cpu1, load, cpu1_read, cpu1_write, s_map1, z_out1);
	rc |= z_state(ctx, "r16_cpu2", &s_cpu2, load, cpu2_read, cpu2_write, s_map2, z_out);
	rc |= rbx_state_io(ctx, "r16_ay", &s_ay, (uint32_t)AY8910_STATE_END);
	rc |= rbx_state_io(ctx, "r16_sn", (uint8_t *)&s_sn + SN76477_STATE_OFFSET, (uint32_t)SN76477_STATE_SIZE);
	return rc ? -1 : 0;
}

static int r16_save(void *ctx) { return r16_state(ctx, 0); }
static int r16_load(void *ctx) { return r16_state(ctx, 1); }

const rbx_driver rbx_drv_route16 = { "Sun Electronics Route 16", r16_init, r16_exit, r16_reset, r16_frame, r16_save,
                                     r16_load, r16_supported, r16_render, NULL };
