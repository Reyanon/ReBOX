/*  Atari Tempest. Ported from MAME 0.289 src/mame/atari/tempest.cpp (BSD-3-Clause, copyright-holders: Brad Oliver,
    Bernd Wiebelt, Allard van der Bas).
    A 6502 at 1.512 MHz, an IRQ at 246 Hz (cleared by the watchdog write), the AVG (Tempest's colour RAM) drawing from
    the vector RAM at 0x2000 and the vector ROM at 0x3000, the Math Box, two POKEYs whose pots read the spinner, the
    cabinet and the DIP switches a bit each (0 or 228), the ER2055 EAROM; a 60 Hz screen.
    The spinner (MAME IPT_DIAL, 4 bits): the right stick / the second stick's keys / the d-pad's left and right.
    Sound: the POKEYs' RC outputs (10k, 0.015u) as a one-pole low pass, mixed at 0.5 each.
    The vector list loops (a JMPL back to 0, no HALT nor GO for many frames): avgdvg shows each pass as a frame. The
    beam's x / y come out swapped against MAME's picture: turned back at the frame's end (checked on its snapshots).
    A POKEY read sees the chip as of the last scheduler sync point as MAME's does (the pot counter matches MAME's;
    RANDOM still drifts from it after some frames: MAME's other sync points are not all modelled).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../machine/er2055.h"
#include "../machine/mathbox.h"
#include "../machine/pokeyq.h"
#include "../video/avgdvg.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MASTER_CLOCK 12096000
#define CPU_HZ (MASTER_CLOCK / 8)
#define IRQ_CYCLES 6144             // (CLOCK_3KHZ / 12)
#define FRAME_CYCLES (CPU_HZ / 60)  // (25200)
#define VIS_W 581                   // (the visible area: 0..580 x 0..570)
#define VIS_H 571

static const uint8_t *s_rom;          // maincpu (0x10000)
static const uint8_t *s_vrom;         // vectorrom (0x1000)
static int s_port_in0, s_port_in1, s_port_in2, s_port_dsw1, s_port_dsw2, s_port_btn[2];
static m6502_t s_cpu;
static avgdvg_t s_vg;
static rbx_vpoint *s_vsnap;
static int s_vsnap_n;
static rbx_vector_frame s_vframe;
static pokeyq_t s_pk[2];
static int16_t *s_pmix[2];
static int s_pmix_cap;
static char s_nv_path[512];
static FILE *s_ramlog;
static uint32_t s_ramevery = 100;

static struct tp_state {
	uint8_t ram[0x800];
	uint8_t vram[0x1000];
	uint8_t colorram[16];
	er2055_t er;
	mathbox_t mb;
	int64_t next_irq;
	int64_t sync;   // (the last scheduler sync point: what a POKEY read sees)
	uint32_t frame;
	uint8_t player_select, knob[2], pad_;
	double f_lp;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static inline int64_t now_cyc(void) { return s_cpu.cycles - 1; }
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }

// the pots: a bit each of IN1_DSW0 (the spinner, the cabinet) / IN2 (DIPs, buttons, starts): 0 when set, else 228
static void set_pots(void)
{
	rbx_port_custom(s_port_in1, 0x0f, b.knob[b.player_select ? 1 : 0] & 0x0f);
	rbx_port_custom(s_port_in2, 0x18, (uint32_t)(portv(s_port_btn[b.player_select ? 1 : 0]) & 3) << 3);
	const uint8_t in1 = portv(s_port_in1), in2 = portv(s_port_in2);
	for (int n = 0; n < 8; n++) {
		pokey_set_pot(&s_pk[0].chip, n, (in1 >> n) & 1 ? 0 : 228);
		pokey_set_pot(&s_pk[1].chip, n, (in2 >> n) & 1 ? 0 : 228);
	}
}

static uint8_t vg_read(void *ctx, uint32_t a)
{
	(void)ctx;
	a &= 0xffff;
	if (a >= 0x2000 && a < 0x3000)
		return b.vram[a - 0x2000];
	if (a >= 0x3000 && a < 0x4000)
		return s_vrom[a - 0x3000];
	return s_rom[a];
}

static uint32_t s_iotrace;   // (RBX_VEC_IOTRACE=n: the I/O reads of the first n frames to stderr)
static uint8_t cpu_read_(uint16_t a)
{
	if (a < 0x800)
		return b.ram[a];
	if (a >= 0x2000 && a < 0x3000)
		return b.vram[a - 0x2000];
	if (a >= 0x3000 && a < 0x4000)
		return s_vrom[a - 0x3000];
	if (a >= 0x9000)
		return (a < 0xe000 || a >= 0xf000) ? s_rom[a] : 0;
	switch (a) {
	case 0x0c00: {
		const int64_t t = now_cyc();
		rbx_port_custom(s_port_in0, 0x40, avgdvg_done(&s_vg, t * 8) ? 0x40 : 0);
		rbx_port_custom(s_port_in0, 0x80, (t & 0x100) ? 0x80 : 0);
		return portv(s_port_in0);
	}
	case 0x0d00: return portv(s_port_dsw1);
	case 0x0e00: return portv(s_port_dsw2);
	case 0x6040: return mathbox_status_r(&b.mb);
	case 0x6050: return b.er.data;
	case 0x6060: return mathbox_lo_r(&b.mb);
	case 0x6070: return mathbox_hi_r(&b.mb);
	}
	if (a >= 0x60c0 && a < 0x60e0) {
		const int i = (a >> 4) & 1;
		const int64_t t = now_cyc();
		// MAME runs the POKEY as its own device: a read sees it as of the last scheduler sync point (the previous
		// access, a timer: the IRQ, the vector generator's slices, the frame)
		avgdvg_run(&s_vg, t * 8);
		int64_t vis = s_vg.last_ev / 8 > b.sync ? s_vg.last_ev / 8 : b.sync;
		if (vis > t)
			vis = t;
		const uint8_t v = pokeyq_read(&s_pk[i], vis, a & 0x0f);
		b.sync = t;
		return v;
	}
	return 0;
}
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	const uint8_t v = cpu_read_(a);
	if (b.frame < s_iotrace && a >= 0x0800 && !(a >= 0x2000 && a < 0x4000) && a < 0x9000)
		fprintf(stderr, "io %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
	return v;
}

static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x800) {
		b.ram[a] = v;
		return;
	}
	if (a >= 0x2000 && a < 0x3000) {
		avgdvg_run(&s_vg, now_cyc() * 8);
		b.vram[a - 0x2000] = v;
		return;
	}
	if (a >= 0x0800 && a < 0x0810) {
		avgdvg_run(&s_vg, now_cyc() * 8);
		b.colorram[a & 0x0f] = v;
		return;
	}
	if (a >= 0x6000 && a < 0x6040) {
		er2055_write(&b.er, a, v);
		return;
	}
	if (a >= 0x6080 && a < 0x60a0) {
		mathbox_go_w(&b.mb, a & 0x1f, v);
		return;
	}
	if (a >= 0x60c0 && a < 0x60e0) {
		const int i = (a >> 4) & 1;
		if (b.frame < s_iotrace)
			fprintf(stderr, "wr %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
		if ((a & 0x0f) == 0x0b)   // (POTGO: the pots read now)
			set_pots();
		const int64_t t = now_cyc();
		pokeyq_write(&s_pk[i], t + 1, a & 0x0f, v);   // (applied after the instruction)
		b.sync = t;
		return;
	}
	if (b.frame < s_iotrace)
		fprintf(stderr, "wr %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
	switch (a) {
	case 0x4000:   // tempest_coin_w: the flip bits
		avgdvg_run(&s_vg, now_cyc() * 8);
		s_vg.flip_x = (uint8_t)((v >> 3) & 1);
		s_vg.flip_y = (uint8_t)((v >> 4) & 1);
		return;
	case 0x4800: avgdvg_go(&s_vg, now_cyc() * 8); return;
	case 0x5000:   // (wdclr_w: the IRQ line set through a scheduler sync)
		m6502_set_irq(&s_cpu, 0);
		b.sync = now_cyc();
		return;
	case 0x5800: avgdvg_run(&s_vg, now_cyc() * 8); avgdvg_reset_w(&s_vg); return;
	case 0x6040: er2055_control_w(&b.er, v); return;
	case 0x60e0: b.player_select = (uint8_t)(v & 0x04); return;
	}
}

// the periodic IRQ as MAME's timer raises it: seen by the first opcode fetch from one clock before it on
static void tp_sync(void *ctx)
{
	(void)ctx;
	if (s_cpu.cycles + 1 >= b.next_irq) {
		m6502_set_irq(&s_cpu, 1);
		if (b.sync < b.next_irq)
			b.sync = b.next_irq;
		b.next_irq += IRQ_CYCLES;
	}
}

static void tp_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	for (int p = 0; p < 2; p++)   // (the spinners: counts this frame)
		b.knob[p] = (uint8_t)((b.knob[p] + rbx_dial(p + 1, 2, 1)) & 0x0f);
	const int64_t end = (int64_t)(b.frame + 1) * FRAME_CYCLES;
	m6502_run_until(&s_cpu, end);
	avgdvg_run(&s_vg, end * 8);
	if (b.sync < end)
		b.sync = end;
	rbx_video_wait_idle();
	// the beam's picture is MAME's ROT270 picture already (checked against its snapshots): turned here so the game's
	// ROT270 shows it upright (x' = y / h * w, y' = x / w * h over the visible area)
	for (int i = 0; i < s_vg.count; i++) {
		const rbx_vpoint *p = &s_vg.list[i];
		rbx_vpoint *q = &s_vsnap[i];
		*q = *p;
		q->x = p->y + (((VIS_W - VIS_H) / 2) << 16);
		q->y = p->x - (((VIS_W - VIS_H) / 2) << 16);
	}
	s_vsnap_n = s_vg.count;
	rbx_video_frame_done();
	// sound: each POKEY's RC output (10k, 0.015u) at 0.5
	const int n0 = pokeyq_frame(&s_pk[0], end, s_pmix[0], s_pmix_cap);
	const int n1 = pokeyq_frame(&s_pk[1], end, s_pmix[1], s_pmix_cap);
	const int n = n0 < n1 ? n0 : n1;
	const double lp = 1.0 - exp(-1.0 / (10e3 * 0.015e-6 * pokey_rate(&s_pk[0].chip)));
	for (int i = 0; i < n; i++) {
		b.f_lp += ((s_pmix[0][i] + s_pmix[1][i]) * 0.5 - b.f_lp) * lp;
		int o = (int)b.f_lp;
		if (o > 32767) o = 32767;
		if (o < -32768) o = -32768;
		rbx_audio_put(o);
	}
	b.frame++;
	if (s_ramlog) {
		uint32_t h = 0;
		for (int a = 0; a < 0x800; a++)
			h = h * 31 + b.ram[a];
		for (int a = 0; a < 0x1000; a++)
			h = h * 31 + b.vram[a];
		fprintf(s_ramlog, "%u %08x\n", b.frame, h);
		if (b.frame <= 4 || b.frame % s_ramevery == 0) {   // (some frames in full)
			for (int a = 0; a < 0x800; a++)
				fprintf(s_ramlog, "%02x", b.ram[a]);
			for (int a = 0; a < 0x1000; a++)
				fprintf(s_ramlog, "%02x", b.vram[a]);
			fprintf(s_ramlog, "\n");
		}
	}
}

static void tp_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void tp_reset(void)
{
	rbx_video_wait_idle();
	uint8_t keep[64];
	memcpy(keep, b.er.rom, sizeof(keep));
	memset(&b, 0, offsetof(struct tp_state, state_end));
	memcpy(b.er.rom, keep, sizeof(keep));
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	s_cpu.sync_w = tp_sync;
	m6502_reset(&s_cpu);
	avgdvg_reset(&s_vg);
	s_vg.flip_x = s_vg.flip_y = 0;
	b.next_irq = IRQ_CYCLES;
	mathbox_reset(&b.mb);
	set_pots();
	for (int i = 0; i < 2; i++)
		pokeyq_reset(&s_pk[i]);
	er2055_control_w(&b.er, 0);
	s_vsnap_n = 0;
}

static void tp_exit(void)
{
	rbx_video_wait_idle();
	if (s_bp)
		er2055_save(&b.er, s_nv_path);
	if (s_ramlog) {
		fclose(s_ramlog);
		s_ramlog = NULL;
	}
	avgdvg_exit(&s_vg);
	free(s_vsnap); s_vsnap = NULL;
	for (int i = 0; i < 2; i++) {
		pokeyq_exit(&s_pk[i]);
		free(s_pmix[i]);
		s_pmix[i] = NULL;
	}
	free(s_bp); s_bp = NULL;
	s_vsnap_n = 0;
}

static int tp_init(const rbx_game *g)
{
	if (strcmp(g->machine, "tempest"))
		return -1;
	uint32_t rsize = 0, vsize = 0, psize = 0;
	s_rom = rbx_region("maincpu", &rsize);
	s_vrom = rbx_region("vectorrom", &vsize);
	const uint8_t *prom = rbx_region("avg:prom", &psize);
	if (!s_rom || rsize < 0x10000 || !s_vrom || vsize < 0x1000 || !prom || psize < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(*s_bp));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	if (!s_bp || !s_vsnap)
		goto oom;
	if (avgdvg_init(&s_vg, VG_AVG_TEMPEST, prom, vg_read, NULL, 0x2000, 0, 580, 0, 570))
		goto oom;
	s_vg.colorram = b.colorram;
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1_DSW0");
	s_port_in2 = rbx_port_find("IN2");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_btn[0] = rbx_port_find("BUTTONSP1");
	s_port_btn[1] = rbx_port_find("BUTTONSP2");
	// the picture: the visible area scaled to the Vita's 544 lines (MAME scales by max - min + 1)
	s_vframe.vis_x0 = 0;
	s_vframe.vis_y0 = 0;
	s_vframe.vis_w = 581;
	s_vframe.vis_h = 571;
	s_vframe.bh = 544;
	s_vframe.bw = 580 * 544 / 570;
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	s_pmix_cap = CPU_HZ / 28 / 30 + 256;
	for (int i = 0; i < 2; i++) {
		s_pmix[i] = calloc((size_t)s_pmix_cap, sizeof(int16_t));
		if (pokeyq_init(&s_pk[i], CPU_HZ) || !s_pmix[i])
			goto oom;
	}
	if (rbx_audio_setup(pokey_rate(&s_pk[0].chip)))
		goto oom;
	er2055_load(&b.er, s_nv_path, sizeof(s_nv_path), g->set, 0xff);   // (no "earom" region: MAME fills 0xff)
	s_iotrace = getenv("RBX_VEC_IOTRACE") ? (uint32_t)atoi(getenv("RBX_VEC_IOTRACE")) : 0;
	if (getenv("RBX_VEC_RAMLOG"))
		s_ramlog = fopen(getenv("RBX_VEC_RAMLOG"), "w");
	s_ramevery = getenv("RBX_VEC_RAMEVERY") ? (uint32_t)atoi(getenv("RBX_VEC_RAMEVERY")) : 100;
	if (!s_ramevery)
		s_ramevery = 100;
	tp_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	tp_exit();
	return -1;
}

static int tp_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "tp", &b, (uint32_t)offsetof(struct tp_state, state_end));
	rc |= avgdvg_state(&s_vg, ctx, load);
	rc |= pokeyq_state(&s_pk[0], ctx, load, "pokey0");
	rc |= pokeyq_state(&s_pk[1], ctx, load, "pokey1");
	if (!rc && load)
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
	return rc ? -1 : 0;
}

static int tp_save(void *ctx) { return tp_state(ctx, 0); }
static int tp_load(void *ctx) { return tp_state(ctx, 1); }
static int tp_supported(const char *m) { return !strcmp(m, "tempest"); }

const rbx_driver rbx_drv_tempest = { "Atari Tempest", tp_init, tp_exit, tp_reset, tp_frame, tp_save, tp_load,
                                     tp_supported, tp_render, NULL };
