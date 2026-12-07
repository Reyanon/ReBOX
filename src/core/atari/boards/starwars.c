/*  Atari Star Wars / The Empire Strikes Back. Ported from MAME 0.289 src/mame/atari/starwars.cpp, starwars_m.cpp
    (BSD-3-Clause, copyright-holders: Steve Baines, Frank Palazzolo).
    A 6809E at 1.512 MHz (an IRQ at 246 Hz, acknowledged by a write), the AVG (Star Wars: 8-bit intensity, 3 colour
    bits) drawing from the CPU's space (RAM at 0x0000, the vector ROM at 0x3000), the matrix processor (the PROMs'
    microcode: multiply-accumulate on the math RAM at 0x5000) and the divider, the ADC (the yoke), the X2212 NVRAM;
    the sound board: a 6809E at 1.512 MHz, a 6532 RIOT (its timer the sound IRQ, port A the TMS5220's strobes and the
    latches' flags, port B the TMS5220's data), four POKEYs (write only) and the TMS5220. The two latches between the
    boards. The Empire Strikes Back adds the slapstic (137412-101) at 0x8000 and a second ROM bank.
    The PRNG at 0x4703 is MAME's machine().rand() (MAME does not emulate the board's LFSR).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"
#include "../../machine/mos6532.h"
#include "../../sound/tms5220.h"
#include "../machine/pokeyq.h"
#include "../machine/slapstic.h"
#include "../video/avgdvg.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ (12096000 / 8)
#define IRQ_CYCLES 6144             // (CLOCK_3KHZ / 12)
#define FRAME_CYCLES (IRQ_CYCLES * 6)
#define QUANTUM 64                  // (the boards' interleave, CPU cycles)
#define TMS_HZ (12096000 / 2 / 9)

static int s_esb;
static uint8_t *s_rom;                // maincpu (0x12000 / 0x22000)
static const uint8_t *s_vrom, *s_srom, *s_prom_user2;
static int s_port_in0, s_port_in1, s_port_dsw0, s_port_dsw1, s_port_sticky, s_port_stickx;
static m6809_t s_cpu, s_snd;
static avgdvg_t s_vg;
static rbx_vpoint *s_vsnap;
static int s_vsnap_n;
static rbx_vector_frame s_vframe;
static pokeyq_t s_pk[4];
static tms5220_t s_tms;
static slapstic_t s_slap;
static int16_t *s_pmix[4], *s_tbuf, *s_out;
static int s_pmix_cap, s_tbuf_cap, s_tbuf_n;
static uint8_t s_str[1024], s_mas[1024], s_am[1024];   // (the matrix processor's predecoded PROMs)
static char s_nv_path[512];
static FILE *s_ramlog;
static uint32_t s_iotrace;

static struct sw_state {
	uint8_t ram[0x3000];
	uint8_t ram2[0x1800];      // 0x4800-0x5fff (0x5000-0x5fff the math RAM)
	uint8_t sram[0x800];
	uint8_t nvram[0x100];
	mos6532_t riot;
	int64_t next_irq, tms_last;
	uint64_t tms_acc;
	uint32_t frame;
	uint32_t rand_seed;
	int64_t math_end;          // (CPU cycles x 8: math_run until then)
	int MPA, BIC;
	uint16_t dvd_shift, quotient_shift, divisor, dividend;
	int16_t A, B, C;
	int32_t ACC;
	uint8_t soundlatch, mainlatch, sl_pend, ml_pend;
	uint8_t outlatch, adc_sar, adc_ch, bank2;
	int64_t adc_end;
	uint8_t slap_bank, state_end;
} *s_bp;
#define b (*s_bp)

const char *rbx_nvram_dir(void);
static void snd_run(int64_t t);

static inline int64_t now_cyc(void) { return s_cpu.cycles - 1; }
static inline int64_t snd_now(void) { return s_snd.cycles; }
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }

// ---- memory map helpers ----
static void map_bank1(void)
{
	const uint8_t *base = s_rom + ((b.outlatch & 0x10) ? 0x10000 : 0x6000);
	for (int p = 0; p < 0x20; p++)
		s_cpu.rpage[0x60 + p] = base + p * 256;
}
static void map_bank2(void)
{
	if (!s_esb)
		return;
	const uint8_t *base = s_rom + ((b.outlatch & 0x10) ? 0x1c000 : 0xa000);
	for (int p = 0; p < 0x60; p++)
		s_cpu.rpage[0xa0 + p] = base + p * 256;
}

static uint8_t vg_read(void *ctx, uint32_t a)
{
	(void)ctx;
	a &= 0xffff;
	if (a < 0x3000)
		return b.ram[a];
	if (a < 0x4000)
		return s_vrom[a - 0x3000];
	return 0;
}

// ---- the TMS5220 (its clock: CPU cycles x 4 / 9) ----
static void tms_sync(void)
{
	const int64_t now = snd_now();
	if (now <= b.tms_last)
		return;
	b.tms_acc += (uint64_t)(now - b.tms_last) * 4;
	b.tms_last = now;
	const uint32_t clocks = (uint32_t)(b.tms_acc / 9);
	b.tms_acc -= (uint64_t)clocks * 9;
	const int got = tms5220_advance(&s_tms, clocks, s_tbuf + s_tbuf_n, s_tbuf_cap - s_tbuf_n);
	s_tbuf_n += got;
}

// ---- the latches (generic_latch_8: the pending flags on the RIOT's PA7 / PA6) ----
static void riot_flags(void)
{
	mos6532_pa_w(&b.riot, (uint8_t)((b.sl_pend ? 0x80 : 0) | (b.ml_pend ? 0x40 : 0)), 0xc0);
}

static void riot_pa_out(void *user, uint8_t d)
{
	(void)user;
	tms_sync();
	tms5220_wsq_w(&s_tms, d & 1);
	tms5220_rsq_w(&s_tms, (d >> 1) & 1);
}
static void riot_pb_out(void *user, uint8_t d)
{
	(void)user;
	tms_sync();
	tms5220_data_w(&s_tms, d);
}
static void riot_irq(void *user, int state)
{
	(void)user;
	m6809_set_irq(&s_snd, state);
}

// ---- the matrix processor (starwars_m.cpp run_mproc) ----
static void run_mproc(void)
{
	int mptime = 0;
	uint8_t *mram = b.ram2 + 0x800;
	for (int stop = 100000; stop > 0; stop--) {
		mptime += 5;
		const int ip15_8 = s_str[b.MPA], ip7 = s_am[b.MPA], ip6_0 = s_mas[b.MPA];
		const int ma = ip7 == 0 ? (ip6_0 & 3) | ((b.BIC & 0x1ff) << 2) : ip6_0;
		const int mab = (ma << 1) & 0xfff;
		const int ramword = mram[mab + 1] | (mram[mab] << 8);
		if (ip15_8 & 0x10)   // CLEAR_ACC
			b.ACC = 0;
		if (ip15_8 & 0x01)   // LAC
			b.ACC = (int32_t)((uint32_t)ramword << 16);
		if (ip15_8 & 0x02) {   // READ_ACC
			mram[mab + 1] = (uint8_t)(b.ACC >> 16);
			mram[mab] = (uint8_t)(b.ACC >> 24);
		}
		if (ip15_8 & 0x04)   // M_HALT
			stop = 0;
		if (ip15_8 & 0x08)   // INC_BIC
			b.BIC = (b.BIC + 1) & 0x1ff;
		if (ip15_8 & 0x20) {   // LDC: ACC += (A - B) * C
			b.C = (int16_t)ramword;
			b.ACC += (int32_t)((uint32_t)(((int32_t)(int16_t)(b.A - b.B) << 1) * b.C) << 1);
			b.A = (int16_t)((b.A & 0x8000) ? 0xffff : 0);
			b.B = (int16_t)((b.B & 0x8000) ? 0xffff : 0);
			mptime += 33;
		}
		if (ip15_8 & 0x40)   // LDB
			b.B = (int16_t)ramword;
		if (ip15_8 & 0x80)   // LDA
			b.A = (int16_t)ramword;
		b.MPA = (b.MPA & 0x300) | ((b.MPA + 1) & 0xff);
	}
	b.math_end = now_cyc() * 8 + mptime;   // (MASTER_CLOCK periods)
}

static void math_w(int off, uint8_t data)
{
	switch (off) {
	case 0: b.MPA = data << 2; run_mproc(); break;
	case 1: b.BIC = (b.BIC & 0xff) | ((data & 1) << 8); break;
	case 2: b.BIC = (b.BIC & 0x100) | data; break;
	case 4:
		b.divisor = (uint16_t)((b.divisor & 0xff) | (data << 8));
		b.dvd_shift = b.dividend;
		b.quotient_shift = 0;
		break;
	case 5:
		b.divisor = (uint16_t)((b.divisor & 0xff00) | data);
		for (int i = 1; i < 16; i++) {
			b.quotient_shift = (uint16_t)(b.quotient_shift << 1);
			if (((int32_t)b.dvd_shift + (b.divisor ^ 0xffff) + 1) & 0x10000) {
				b.quotient_shift |= 1;
				b.dvd_shift = (uint16_t)((b.dvd_shift + (b.divisor ^ 0xffff) + 1) << 1);
			} else
				b.dvd_shift = (uint16_t)(b.dvd_shift << 1);
		}
		break;
	case 6: b.dividend = (uint16_t)((b.dividend & 0xff) | (data << 8)); break;
	case 7: b.dividend = (uint16_t)((b.dividend & 0xff00) | data); break;
	}
}

static uint8_t mame_rand(void)   // (running_machine::rand)
{
	b.rand_seed = 1664525u * b.rand_seed + 1013904223u;
	return (uint8_t)(b.rand_seed >> 16);
}

// ---- main CPU I/O ----
static uint8_t main_io_r(uint16_t a)
{
	if (a >= 0x4300 && a < 0x4320) return portv(s_port_in0);
	if (a >= 0x4320 && a < 0x4340) {
		const int64_t t = now_cyc();
		rbx_port_custom(s_port_in1, 0x40, avgdvg_done(&s_vg, t * 8) ? 0x40 : 0);
		rbx_port_custom(s_port_in1, 0x80, t * 8 < b.math_end ? 0x80 : 0);
		return portv(s_port_in1);
	}
	if (a >= 0x4340 && a < 0x4360) return portv(s_port_dsw0);
	if (a >= 0x4360 && a < 0x4380) return portv(s_port_dsw1);
	if (a >= 0x4380 && a < 0x43a0) {
		if (b.adc_end >= 0 && now_cyc() >= b.adc_end) {   // (the conversion done: the input sampled)
			b.adc_sar = b.adc_ch == 0 ? portv(s_port_sticky) : b.adc_ch == 1 ? portv(s_port_stickx) : 0;
			b.adc_end = -1;
		}
		return b.adc_sar;
	}
	if (a == 0x4400) {
		b.ml_pend = 0;
		riot_flags();
		return b.mainlatch;
	}
	if (a == 0x4401)
		return (uint8_t)((b.sl_pend << 7) | (b.ml_pend << 6));
	if (a >= 0x4500 && a < 0x4600)
		return (uint8_t)(b.nvram[a & 0xff] | 0xf0);
	if (a == 0x4700) return (uint8_t)(b.quotient_shift >> 8);
	if (a == 0x4701) return (uint8_t)b.quotient_shift;
	if (a == 0x4703) return mame_rand();
	return 0;
}

static uint8_t main_read(void *ctx, uint16_t a)
{
	(void)ctx;
	uint8_t v;
	if (a >= 0x8000 && a < 0xa000 && s_esb) {
		b.slap_bank = (uint8_t)slapstic_access(&s_slap, a);
		v = s_rom[0x14000 + b.slap_bank * 0x2000 + (a & 0x1fff)];
		return v;
	}
	v = main_io_r(a);
	if (b.frame < s_iotrace)
		fprintf(stderr, "io %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
	return v;
}

static void outlatch_w(int bit, int v)
{
	const uint8_t old = b.outlatch;
	b.outlatch = (uint8_t)(v ? b.outlatch | (1 << bit) : b.outlatch & ~(1 << bit));
	if ((old ^ b.outlatch) & 0x10) {
		map_bank1();
		map_bank2();
	}
}

static void main_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x3000) {
		avgdvg_run(&s_vg, now_cyc() * 8);
		b.ram[a] = v;
		return;
	}
	if (a >= 0x8000 && a < 0xa000 && s_esb) {
		b.slap_bank = (uint8_t)slapstic_access(&s_slap, a);
		return;
	}
	if (b.frame < s_iotrace)
		fprintf(stderr, "wr %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
	if (a == 0x4400) {   // soundlatch
		b.soundlatch = v;
		b.sl_pend = 1;
		riot_flags();
		s_cpu.stop = 1;   // (MAME: a perfect quantum: the sound CPU sees it at once)
		return;
	}
	if (a >= 0x4500 && a < 0x4600) { b.nvram[a & 0xff] = v & 0x0f; return; }
	if (a >= 0x4600 && a < 0x4620) { avgdvg_go(&s_vg, now_cyc() * 8); return; }
	if (a >= 0x4620 && a < 0x4640) { avgdvg_run(&s_vg, now_cyc() * 8); avgdvg_reset_w(&s_vg); return; }
	if (a >= 0x4660 && a < 0x4680) { m6809_set_irq(&s_cpu, 0); return; }
	if (a >= 0x4680 && a < 0x46a0) { outlatch_w(a & 7, v >> 7); return; }
	if (a >= 0x46c0 && a < 0x46c4) {   // adc start (ADC0809 at MASTER / 16: 66 clocks)
		b.adc_ch = (uint8_t)(a & 3);
		b.adc_end = now_cyc() + 132;
		return;
	}
	if (a == 0x46e0) {   // soundrst
		b.sl_pend = b.ml_pend = 0;
		riot_flags();
		snd_run(now_cyc());
		const int64_t keep = s_snd.cycles;
		m6809_reset(&s_snd);
		s_snd.cycles = keep;
		return;
	}
	if (a >= 0x4700 && a < 0x4708) { math_w(a & 7, v); return; }
}

// ---- sound CPU ----
static uint8_t snd_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0x0800 && a < 0x1000) {
		b.sl_pend = 0;
		riot_flags();
		return b.soundlatch;
	}
	if (a >= 0x1000 && a < 0x1080)
		return b.riot.ram[a & 0x7f];
	if (a >= 0x1080 && a < 0x10a0) {
		const int o = a & 0x1f;
		if (!(o & 4) && !(o & 2)) {   // PA: PA2 the TMS5220's /READY, PA4 1 (no sound self-test)
			tms_sync();
			mos6532_pa_w(&b.riot, (uint8_t)((tms5220_readyq_r(&s_tms) ? 0x04 : 0) | 0x10), 0x14);
		} else if (!(o & 4) && (o & 3) == 2) {
			tms_sync();
			b.riot.pb_in = tms5220_status_r(&s_tms);
		}
		return mos6532_io_r(&b.riot, o, snd_now());
	}
	return 0;
}

static void snd_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x0800) {   // mainlatch
		b.mainlatch = v;
		b.ml_pend = 1;
		riot_flags();
		s_snd.stop = 1;
		return;
	}
	if (a >= 0x1000 && a < 0x1080) { b.riot.ram[a & 0x7f] = v; return; }
	if (a >= 0x1080 && a < 0x10a0) { mos6532_io_w(&b.riot, a & 0x1f, v, snd_now()); return; }
	if (a >= 0x1800 && a < 0x1840) {   // quad_pokeyn_w
		const int off = a & 0x3f;
		const int n = (off >> 3) & 3, reg = (off & 7) | ((off & 0x20) >> 2);
		pokeyq_write(&s_pk[n], snd_now(), reg, v);
	}
}

static void snd_run(int64_t t)
{
	while (s_snd.cycles < t) {
		int64_t e = mos6532_next_event(&b.riot);
		if (e <= s_snd.cycles || e > t)
			e = t;
		m6809_run_until(&s_snd, e);
		mos6532_update(&b.riot, s_snd.cycles);
	}
}

static void sw_frame(void)
{
	rbx_audio.frame_mhz = (uint32_t)((int64_t)CPU_HZ * 1000 / FRAME_CYCLES);
	const int64_t end = (int64_t)(b.frame + 1) * FRAME_CYCLES;
	while (s_cpu.cycles < end) {
		int64_t t = s_cpu.cycles + QUANTUM;
		if (t > end)
			t = end;
		if (t > b.next_irq)
			t = b.next_irq;
		m6809_run_until(&s_cpu, t);
		snd_run(s_cpu.cycles);
		if (s_cpu.cycles >= b.next_irq) {
			m6809_set_irq(&s_cpu, 1);   // (irq0_line_assert)
			b.next_irq += IRQ_CYCLES;
		}
	}
	snd_run(end);
	avgdvg_run(&s_vg, end * 8);
	rbx_video_wait_idle();
	memcpy(s_vsnap, s_vg.list, (size_t)s_vg.count * sizeof(rbx_vpoint));
	s_vsnap_n = s_vg.count;
	rbx_video_frame_done();
	// sound: four POKEYs at 0.2, the TMS5220 at 0.5 (resampled to the POKEYs' rate)
	tms_sync();
	int n = 0;
	for (int i = 0; i < 4; i++)
		n = pokeyq_frame(&s_pk[i], s_snd.cycles, s_pmix[i], s_pmix_cap);
	for (int i = 0; i < n; i++) {
		int o = (s_pmix[0][i] + s_pmix[1][i] + s_pmix[2][i] + s_pmix[3][i]) / 5;
		if (s_tbuf_n)
			o += s_tbuf[(int64_t)i * s_tbuf_n / n] / 2;
		rbx_audio_put((int16_t)(o > 32767 ? 32767 : o < -32768 ? -32768 : o));
	}
	s_tbuf_n = 0;
	b.frame++;
	if (s_ramlog) {
		uint32_t h = 0;
		for (int a = 0; a < 0x3000; a++)
			h = h * 31 + b.ram[a];
		for (int a = 0; a < 0x1800; a++)
			h = h * 31 + b.ram2[a];
		fprintf(s_ramlog, "%u %08x\n", b.frame, h);
		if (b.frame <= 4 || b.frame % 100 == 0) {
			for (int a = 0; a < 0x3000; a++)
				fprintf(s_ramlog, "%02x", b.ram[a]);
			for (int a = 0; a < 0x1800; a++)
				fprintf(s_ramlog, "%02x", b.ram2[a]);
			fprintf(s_ramlog, "\n");
		}
	}
}

static void sw_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void setup_pages(void)
{
	for (int p = 0; p < 0x30; p++)
		s_cpu.rpage[p] = b.ram + p * 256;
	for (int p = 0; p < 0x10; p++)
		s_cpu.rpage[0x30 + p] = s_vrom + p * 256;
	for (int p = 0; p < 0x18; p++)
		s_cpu.rpage[0x48 + p] = s_cpu.wpage[0x48 + p] = b.ram2 + p * 256;
	map_bank1();
	for (int p = 0x80; p < 0x100; p++)
		s_cpu.rpage[p] = (s_esb && p < 0xa0) ? NULL : s_rom + p * 256;
	map_bank2();
	for (int p = 0; p < 8; p++)
		s_snd.rpage[0x20 + p] = s_snd.wpage[0x20 + p] = b.sram + p * 256;
	for (int p = 0x40; p < 0x80; p++)
		s_snd.rpage[p] = s_srom + p * 256;
	for (int p = 0xb0; p < 0x100; p++)
		s_snd.rpage[p] = s_srom + p * 256;
}

static void sw_reset(void)
{
	rbx_video_wait_idle();
	uint8_t keep[0x100];
	memcpy(keep, b.nvram, sizeof(keep));
	memset(&b, 0, offsetof(struct sw_state, state_end));
	memcpy(b.nvram, keep, sizeof(keep));
	b.rand_seed = 0x9d14abd7u;
	b.adc_end = -1;
	b.adc_sar = 0xff;
	m6809_init(&s_cpu);
	s_cpu.read = main_read;
	s_cpu.write = main_write;
	m6809_init(&s_snd);
	s_snd.read = snd_read;
	s_snd.write = snd_write;
	setup_pages();
	m6809_reset(&s_cpu);
	m6809_reset(&s_snd);
	avgdvg_reset(&s_vg);
	b.next_irq = IRQ_CYCLES;
	mos6532_init(&b.riot);
	b.riot.pa_out_cb = riot_pa_out;
	b.riot.pb_out_cb = riot_pb_out;
	b.riot.irq_cb = riot_irq;
	mos6532_reset(&b.riot, 0);
	riot_flags();
	for (int i = 0; i < 4; i++)
		pokeyq_reset(&s_pk[i]);
	tms5220_reset(&s_tms);
	s_tbuf_n = 0;
	if (s_esb) {
		slapstic_reset(&s_slap);
		b.slap_bank = s_slap.current_bank;
	}
	s_vsnap_n = 0;
}

static void nv_save(void)
{
	if (!s_nv_path[0] || !s_bp)
		return;
	FILE *f = fopen(s_nv_path, "wb");
	if (f) {
		fwrite(b.nvram, 1, sizeof(b.nvram), f);
		fclose(f);
	}
}

static void sw_exit(void)
{
	rbx_video_wait_idle();
	nv_save();
	if (s_ramlog) {
		fclose(s_ramlog);
		s_ramlog = NULL;
	}
	avgdvg_exit(&s_vg);
	free(s_vsnap); s_vsnap = NULL;
	for (int i = 0; i < 4; i++) {
		pokeyq_exit(&s_pk[i]);
		free(s_pmix[i]);
		s_pmix[i] = NULL;
	}
	free(s_tbuf); s_tbuf = NULL;
	free(s_out); s_out = NULL;
	free(s_bp); s_bp = NULL;
	s_vsnap_n = 0;
}

static int sw_init(const rbx_game *g)
{
	s_esb = !strncmp(g->machine, "esb", 3);
	uint32_t rsize = 0, vsize = 0, ssize = 0, psize = 0, usize = 0;
	s_rom = (uint8_t *)rbx_region("maincpu", &rsize);
	s_vrom = rbx_region("vectorrom", &vsize);
	s_srom = rbx_region("audiocpu", &ssize);
	const uint8_t *prom = rbx_region("avg:prom", &psize);
	s_prom_user2 = rbx_region("user2", &usize);
	if (!s_rom || rsize < (s_esb ? 0x22000u : 0x12000u) || !s_vrom || vsize < 0x1000 || !s_srom || ssize < 0x10000 ||
	    !prom || psize < 0x100 || !s_prom_user2 || usize < 0x1000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 1024; i++) {   // starwars_mproc_init
		int val = s_prom_user2[0xc00 + i] & 0x0f;
		val |= (s_prom_user2[0x800 + i] << 4) & 0xf0;
		val |= (s_prom_user2[0x400 + i] << 8) & 0xf00;
		val |= (s_prom_user2[i] << 12) & 0xf000;
		s_str[i] = (uint8_t)(val >> 8);
		s_mas[i] = (uint8_t)(val & 0x7f);
		s_am[i] = (uint8_t)((val >> 7) & 1);
	}
	s_bp = calloc(1, sizeof(*s_bp));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	if (!s_bp || !s_vsnap)
		goto oom;
	if (avgdvg_init(&s_vg, VG_AVG_STARWARS, prom, vg_read, NULL, 0x0000, 0, 250, 0, 280))
		goto oom;
	if (s_esb && slapstic_init(&s_slap, 101, 0x8000, 0x9fff, 0, 8)) {
		rbx_fail("%s: slapstic", g->set);
		goto fail;
	}
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw0 = rbx_port_find("DSW0");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_sticky = rbx_port_find("STICKY");
	s_port_stickx = rbx_port_find("STICKX");
	s_vframe.vis_x0 = 0;
	s_vframe.vis_y0 = 0;
	s_vframe.vis_w = 251;
	s_vframe.vis_h = 281;
	s_vframe.bh = 544;
	s_vframe.bw = 250 * 544 / 280;
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	for (int i = 0; i < 4; i++)
		if (pokeyq_init(&s_pk[i], CPU_HZ))
			goto oom;
	s_pmix_cap = (int)(pokey_rate(&s_pk[0].chip) / 30) + 256;
	for (int i = 0; i < 4; i++)
		if (!(s_pmix[i] = calloc((size_t)s_pmix_cap, sizeof(int16_t))))
			goto oom;
	tms5220_init(&s_tms, TMS5220_VARIANT_5220, TMS_HZ);
	s_tbuf_cap = TMS_HZ / 80 / 20 + 256;
	s_tbuf = calloc((size_t)s_tbuf_cap, sizeof(int16_t));
	if (!s_tbuf || rbx_audio_setup(pokey_rate(&s_pk[0].chip)))
		goto oom;
	// the X2212 (256 x 4 bits): <nvram dir><set>.nv
	memset(s_bp->nvram, 0, sizeof(s_bp->nvram));
	s_nv_path[0] = 0;
	{
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(s_bp->nvram, 1, sizeof(s_bp->nvram), f) != sizeof(s_bp->nvram))
					memset(s_bp->nvram, 0, sizeof(s_bp->nvram));
				fclose(f);
			}
		}
	}
	s_iotrace = getenv("RBX_VEC_IOTRACE") ? (uint32_t)atoi(getenv("RBX_VEC_IOTRACE")) : 0;
	if (getenv("RBX_VEC_RAMLOG"))
		s_ramlog = fopen(getenv("RBX_VEC_RAMLOG"), "w");
	sw_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
fail:
	sw_exit();
	return -1;
}

static int sw_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	m6809_t c = s_cpu, d = s_snd;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6809", &c, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "m6809s", &d, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sw", &b, (uint32_t)offsetof(struct sw_state, state_end));
	rc |= avgdvg_state(&s_vg, ctx, load);
	for (int i = 0; i < 4; i++) {
		char t[8] = "pokey0";
		t[5] = (char)('0' + i);
		rc |= pokeyq_state(&s_pk[i], ctx, load, t);
	}
	rc |= tms5220_state(&s_tms, ctx, load, "tms");
	if (s_esb)
		rc |= rbx_state_io(ctx, "slap", &s_slap, 3);
	if (!rc && load) {
		memcpy(&s_cpu, &c, M6809_STATE_SIZE);
		memcpy(&s_snd, &d, M6809_STATE_SIZE);
		b.riot.pa_out_cb = riot_pa_out;
		b.riot.pb_out_cb = riot_pb_out;
		b.riot.irq_cb = riot_irq;
		setup_pages();
	}
	return rc ? -1 : 0;
}

static int sw_save(void *ctx) { return sw_state(ctx, 0); }
static int sw_load(void *ctx) { return sw_state(ctx, 1); }
static int sw_supported(const char *m) { return !strcmp(m, "starwars:starwars") || !strcmp(m, "esb:esb"); }

const rbx_driver rbx_drv_starwars = { "Atari Star Wars", sw_init, sw_exit, sw_reset, sw_frame, sw_save, sw_load,
                                      sw_supported, sw_render, NULL };
