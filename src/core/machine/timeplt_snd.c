/*  The Konami Time Pilot / Loco-Motion sound board. Ported from MAME 0.289 src/mame/shared/timeplt_a.cpp
    (BSD-3-Clause, copyright-holders: Nicola Salmoria): the timeplt_sound_map / locomotn_sound_map, the AY's port B
    timer (portB_r), filter_w, sh_irqtrigger_w, mute_w. Run as pooyan.c does: a frame behind on the worker, the
    latch, the IRQ and the mute queued with the main CPU's time.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "timeplt_snd.h"
#include "../rbx.h"
#include "../cpu/z80/z80.h"
#include "../sound/ay8910.h"
#include "../sound/filter_rc.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define Z80_CLOCK 1789772u   // (14.318 MHz / 8; the AYs too)
#define Q_MAX 2048
#define OUT_MAX 2048

enum { Q_ADV, Q_LATCH, Q_IRQ, Q_MUTE };
typedef struct { uint16_t kind, arg; uint32_t v; } q_ev_t;

static const uint8_t *s_rom;
static uint32_t s_rom_size;
static int s_loco;
static z80 s_z;
static const uint8_t *s_zmap[256];
static ay8910_t s_ay[2];
static q_ev_t (*s_q_hp)[2][Q_MAX];
#define s_q (*s_q_hp)
static int s_qn[2], s_qcur;
static int32_t s_out[OUT_MAX];
static int s_out_n, s_out_pos;
static volatile int s_job_frame;

static struct {
	uint8_t zram[0x400], soundlatch, z80_irq, mute, last_irq;
	uint64_t z_frac, z_end, ay_frac;
	filter_rc_t flt[2][3];          // (each AY channel's RC filter: filter_w)
	int32_t div_acc[2], div_n[2];   // (the filtered native samples averaged four to one)
	uint8_t state_end;
} t;

static void q_put(int kind, uint32_t v)
{
	const int c = s_qcur;
	if (s_qn[c] < Q_MAX) {
		s_q[c][s_qn[c]].kind = (uint16_t)kind;
		s_q[c][s_qn[c]].v = v;
		s_qn[c]++;
	}
}

void tpsnd_data_w(uint8_t v) { q_put(Q_LATCH, v); }

void tpsnd_irq_w(int state)
{
	if (!t.last_irq && state)   // (HOLD_LINE, IM 1)
		q_put(Q_IRQ, 0);
	t.last_irq = (uint8_t)(state != 0);
}

void tpsnd_mute_w(int state) { q_put(Q_MUTE, (uint32_t)(state != 0)); }

void tpsnd_advance(int samples)
{
	if (samples > 0)
		q_put(Q_ADV, (uint32_t)samples);
}

// ---- the sound CPU's bus ----
static const int s_timer[10] = { 0x00, 0x10, 0x20, 0x30, 0x40, 0x90, 0xa0, 0xb0, 0xa0, 0xd0 };
static uint8_t ay_port_a(void *u) { (void)u; return t.soundlatch; }
static uint8_t ay_port_b(void *u) { (void)u; return (uint8_t)s_timer[(s_z.cyc / 512) % 10]; }   // (portB_r)

static uint8_t z_rd(void *u, uint16_t a)
{
	(void)u;
	const uint32_t rom_end = s_loco ? 0x2000 : 0x3000;
	if (a < rom_end)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < (s_loco ? 0x3000 : 0x4000))
		return t.zram[a & 0x3ff];
	if (a >= 0x4000 && a < 0x5000)
		return ay8910_data_r(&s_ay[0]);
	if (a >= 0x6000 && a < 0x7000)
		return ay8910_data_r(&s_ay[1]);
	return 0;
}

static void filter_w(uint32_t o)   // (the address lines choose each channel's capacitors, 0.22 uF and 0.047 uF)
{
	for (int i = 0; i < 6; i++) {
		const int d = (int)(o >> (2 * i)) & 3;
		const double c = ((d & 1) ? 220000e-12 : 0) + ((d & 2) ? 47000e-12 : 0);
		filter_rc_lowpass_3r(&t.flt[i < 3 ? 1 : 0][i % 3], 1000, 5100, 0, c, Z80_CLOCK / 8.0);
	}
}

static void z_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_loco) {
		if (a >= 0x2000 && a < 0x3000)
			t.zram[a & 0x3ff] = v;
		else if (a >= 0x3000 && a < 0x4000)
			filter_w(a - 0x3000u);
	} else {
		if (a >= 0x3000 && a < 0x4000)
			t.zram[a & 0x3ff] = v;
		else if (a >= 0x8000)
			filter_w(a - 0x8000u);
	}
	if (a >= 0x4000 && a < 0x5000)
		ay8910_data_w(&s_ay[0], v);
	else if (a >= 0x5000 && a < 0x6000)
		ay8910_address_w(&s_ay[0], v);
	else if (a >= 0x6000 && a < 0x7000)
		ay8910_data_w(&s_ay[1], v);
	else if (a >= 0x7000 && a < 0x8000)
		ay8910_address_w(&s_ay[1], v);
}

static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// an AY's channels at 0.60 through their filters at its own rate, four native samples to one
static int ay_filtered(int c, uint32_t clocks, int32_t *dst, int max)
{
	static int16_t ch[3 * 512];
	const int nn = ay8910_render_ch(&s_ay[c], clocks, ch, 512);
	int n = 0;
	for (int i = 0; i < nn; i++) {
		t.div_acc[c] += (filter_rc_step(&t.flt[c][0], ch[3 * i]) + filter_rc_step(&t.flt[c][1], ch[3 * i + 1]) +
		                 filter_rc_step(&t.flt[c][2], ch[3 * i + 2])) * 154 >> 8;
		if (++t.div_n[c] == 4) {
			if (n < max)
				dst[n++] = t.div_acc[c] / 4;
			t.div_acc[c] = 0;
			t.div_n[c] = 0;
		}
	}
	return n;
}

static void sound_run(int n)   // (n samples: the Z80, the two AYs' channels 0.60 each)
{
	if (n <= 0)
		return;
	t.z_frac += (uint64_t)Z80_CLOCK * (uint64_t)n;
	const unsigned long cyc = (unsigned long)(t.z_frac / TPSND_RATE);
	t.z_frac -= (uint64_t)cyc * TPSND_RATE;
	int line = t.z80_irq;
	t.z_end += cyc;
	z80_run(&s_z, (unsigned long)t.z_end, &line, 1);
	t.z80_irq = (uint8_t)line;
	if (n > 64)
		n = 64;
	int32_t a1[96], a2[96];
	memset(a1, 0, sizeof(a1));
	memset(a2, 0, sizeof(a2));
	t.ay_frac += (uint64_t)Z80_CLOCK * (uint64_t)n;
	const uint32_t ac = (uint32_t)(t.ay_frac / TPSND_RATE);
	t.ay_frac -= (uint64_t)ac * TPSND_RATE;
	const int n1 = ay_filtered(0, ac, a1, 96), n2 = ay_filtered(1, ac, a2, 96);
	for (int i = 0; i < n && s_out_pos < OUT_MAX; i++)
		s_out[s_out_pos++] = t.mute ? 0 : (n1 > 0 ? a1[i * n1 / n] : 0) + (n2 > 0 ? a2[i * n2 / n] : 0);
}

static void job(void)
{
	if (!__atomic_load_n(&s_job_frame, __ATOMIC_ACQUIRE))
		return;
	const int b = s_qcur ^ 1;
	s_out_pos = 0;
	for (int i = 0; i < s_qn[b]; i++) {
		const q_ev_t *e = &s_q[b][i];
		switch (e->kind) {
		case Q_ADV: sound_run((int)e->v); break;
		case Q_LATCH: t.soundlatch = (uint8_t)e->v; break;
		case Q_IRQ: t.z80_irq = 1; break;
		case Q_MUTE: t.mute = (uint8_t)e->v; break;
		}
	}
	s_qn[b] = 0;
	s_out_n = s_out_pos;
	__atomic_store_n(&s_job_frame, 0, __ATOMIC_RELEASE);
}

void tpsnd_frame(void)
{
	rbx_aux_sync();
	for (int i = 0; i < s_out_n; i++)
		rbx_audio_put(s_out[i]);
	s_out_n = 0;
	s_qcur ^= 1;
	__atomic_store_n(&s_job_frame, 1, __ATOMIC_RELEASE);
	rbx_aux_kick();
}

int tpsnd_init(const uint8_t *rom, uint32_t size, int locomotn)
{
	if (!s_q_hp && !(s_q_hp = calloc(1, sizeof(*s_q_hp))))
		return -1;
	s_rom = rom;
	s_rom_size = size;
	s_loco = locomotn;
	for (int i = 0; i < 2; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, Z80_CLOCK, AY8910_LEGACY_OUTPUT, 154, 4, 0);   // (0.60)
	tpsnd_reset();
	rbx_aux_set_job(job);
	return 0;
}

void tpsnd_exit(void)
{
	rbx_aux_set_job(NULL);
	free(s_q_hp);
	s_q_hp = NULL;
}

void tpsnd_reset(void)
{
	rbx_aux_sync();
	s_qn[0] = s_qn[1] = 0;
	s_qcur = 0;
	s_out_n = s_out_pos = 0;
	s_job_frame = 0;
	memset(&t, 0, offsetof(__typeof__(t), state_end));
	for (int i = 0; i < 2; i++)
		ay8910_reset(&s_ay[i]);
	for (int i = 0; i < 2; i++)
		for (int c = 0; c < 3; c++)
			t.flt[i][c].k = 0x10000;
	s_ay[0].port_a_read = ay_port_a;
	s_ay[0].port_b_read = ay_port_b;
	z80_init(&s_z);
	s_z.read_byte = z_rd;
	s_z.write_byte = z_wr;
	s_z.port_in = z_in;
	s_z.port_out = z_out;
	s_z.int_data = 0xff;
	memset(s_zmap, 0, sizeof(s_zmap));
	const int rom_pages = s_loco ? 0x20 : 0x30;
	for (int p = 0; p < rom_pages; p++)
		s_zmap[p] = (uint32_t)p * 256 + 256 <= s_rom_size ? s_rom + p * 256 : NULL;
	for (int p = rom_pages; p < rom_pages + 0x10; p++)
		s_zmap[p] = t.zram + (p & 3) * 256;
	s_z.read_map = s_zmap;
}

int tpsnd_state(void *ctx, int load)
{
	int rc = 0;
	rbx_aux_sync();
	rc |= rbx_state_io(ctx, "tps", &t, (uint32_t)offsetof(__typeof__(t), state_end));
	rc |= rbx_state_io(ctx, "tps_ay0", &s_ay[0], ay8910_state_size());
	rc |= rbx_state_io(ctx, "tps_ay1", &s_ay[1], ay8910_state_size());
	int32_t qn = s_out_n;
	rc |= rbx_state_io(ctx, "tps_q", &qn, sizeof(qn));
	rc |= rbx_state_io(ctx, "tps_out", s_out, sizeof(s_out));
	z80 z = s_z;
	rc |= rbx_state_io(ctx, "tps_z80", &z, sizeof(z));
	if (!rc && load) {
		s_out_n = qn >= 0 && qn <= OUT_MAX ? qn : 0;
		s_qn[0] = s_qn[1] = 0;
		s_job_frame = 0;
		z.read_byte = s_z.read_byte;
		z.write_byte = s_z.write_byte;
		z.port_in = s_z.port_in;
		z.port_out = s_z.port_out;
		z.userdata = NULL;
		z.read_map = s_z.read_map;
		z.op_rom = NULL;
		s_z = z;
	}
	return rc;
}
