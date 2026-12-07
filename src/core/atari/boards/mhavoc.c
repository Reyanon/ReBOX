/*  Atari Major Havoc / Alpha One. Ported from MAME 0.289 src/mame/atari/mhavoc.cpp (BSD-3-Clause,
    copyright-holders: Mike Appolo).
    Major Havoc: the alpha 6502 at 2.5 MHz (RAM / ROM banks, the AVG with its colour RAM and the paged vector ROM, an
    IRQ from the 5 kHz clock's LS161) and the gamma 6502 at 1.25 MHz (four POKEYs, the EEPROM, the roller, its own IRQ
    from the LS161), talking through two latches (an alpha write is an NMI to the gamma). Return to Vax adds a TMS5220.
    Alpha One: the alpha board alone with two POKEYs and the EEPROM.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/tms5220.h"
#include "../machine/pokeyq.h"
#include "../video/avgdvg.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ALPHA_HZ 2500000
#define TICK 512                    // (alpha cycles per 5 kHz clock: 2.5 MHz / (625 kHz / 128))
#define FRAME_CYCLES (ALPHA_HZ / 50)
#define QUANTUM 128

enum { M_MHAVOC, M_MHAVOCRV, M_ALPHAONE };

const char *rbx_nvram_dir(void);

static int s_m, s_npk;
static const uint8_t *s_arom, *s_vrom, *s_grom, *s_avgrom;
static uint32_t s_vrom_size;
static int s_port_in0, s_port_in1, s_port_dial, s_port_dsw1, s_port_dsw2, s_port_coin, s_port_service;
static m6502_t s_cpu, s_gam;
static avgdvg_t s_vg;
static rbx_vpoint *s_vsnap;
static int s_vsnap_n;
static rbx_vector_frame s_vframe;
static pokeyq_t s_pk[4];
static tms5220_t s_tms;
static int16_t *s_pmix[4], *s_tbuf;
static int s_pmix_cap, s_tbuf_cap, s_tbuf_n;
static char s_nv_path[512];
static FILE *s_ramlog;

static struct mh_state {
	uint8_t ram[0x200], ram2[0x200], zram[2][0x600], bram[0x800], vram[0x1000], colorram[0x20];
	uint8_t gram[0x800];
	uint8_t eeprom[0x200];
	uint32_t frame;
	int64_t next_tick, tms_last;
	uint64_t tms_acc;
	uint8_t rambank, rombank;
	uint8_t alpha_irq_clock, alpha_irq_enable, gamma_irq_clock;
	uint8_t alpha_data, alpha_rcvd, alpha_xmtd, gamma_data, gamma_rcvd, gamma_xmtd, player_1, gamma_reset;
	uint8_t speech_buf, state_end;
} *s_bp;
#define b (*s_bp)

static inline int64_t now_cyc(void) { return s_cpu.cycles - 1; }
static inline int64_t vgt(int64_t t) { return t * 12096 / 2500; }   // (alpha cycles to the AVG's 12.096 MHz)
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }

static uint8_t allpot_dsw1(void *ctx)
{
	pokey_t *p = ctx;
	if ((p->SKCTL & 3) == 0)
		return p->ALLPOT;
	return p->ALLPOT = portv(s_port_dsw1);
}

static void map_banks(void)
{
	uint8_t *z = b.zram[b.rambank & 1];
	for (int p = 0; p < 6; p++) {
		s_cpu.rpage[0x02 + p] = s_cpu.wpage[0x02 + p] = z + p * 256;
		s_cpu.rpage[0x0a + p] = s_cpu.wpage[0x0a + p] = z + p * 256;
	}
	const uint8_t *r = s_arom + 0x10000 + (b.rombank & 3) * 0x2000;
	for (int p = 0; p < 0x20; p++)
		s_cpu.rpage[0x20 + p] = r + p * 256;
}

static uint8_t vg_read(void *ctx, uint32_t a)
{
	(void)ctx;
	a &= 0xffff;
	if (a >= 0x4000 && a < 0x5000)
		return b.vram[a - 0x4000];
	if (a >= 0x5000 && a < 0x6000)
		return s_vrom[a - 0x5000];
	if (a >= 0x6000 && a < 0x8000)
		return s_vrom[(s_vrom_size > 0x1000 ? 0x1000 : 0) + (a & 0xfff)];
	return 0;
}

// ---- the gamma side (its clock: alpha cycles / 2) ----
static inline int64_t gam_now(void) { return s_gam.cycles; }

static void tms_sync(void)
{
	if (s_m != M_MHAVOCRV)
		return;
	const int64_t now = gam_now();
	if (now <= b.tms_last)
		return;
	b.tms_acc += (uint64_t)(now - b.tms_last) * 4;   // (MHAVOC_CLOCK / 2 / 9 = 1.25 MHz x 4 / 9)
	b.tms_last = now;
	const uint32_t clocks = (uint32_t)(b.tms_acc / 9);
	b.tms_acc -= (uint64_t)clocks * 9;
	s_tbuf_n += tms5220_advance(&s_tms, clocks, s_tbuf + s_tbuf_n, s_tbuf_cap - s_tbuf_n);
}

static uint8_t gam_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x2000)
		return b.gram[a & 0x7ff];
	if (a < 0x2800) {   // quad_pokeyn_r
		const int off = a & 0x3f;
		return pokeyq_read(&s_pk[(off >> 3) & 3], gam_now(), (off & 7) | ((off & 0x20) >> 2));
	}
	if (a < 0x3000) {
		uint8_t v = portv(s_port_in1);
		v = (uint8_t)((v & ~3) | b.alpha_xmtd | (b.alpha_rcvd << 1));
		if (s_m == M_MHAVOCRV) {
			tms_sync();
			v = (uint8_t)((v & ~4) | (tms5220_readyq_r(&s_tms) ? 4 : 0));
		}
		return v;
	}
	if (a < 0x3800) {   // alpha_r
		b.gamma_rcvd = 1;
		b.alpha_xmtd = 0;
		return b.alpha_data;
	}
	if (a < 0x4000) return portv(s_port_dial);
	if (a < 0x4800) return portv(s_port_dsw2);
	if (a >= 0x6000 && a < 0x8000) return b.eeprom[a & 0x1ff];
	if (a >= 0x8000) return s_grom[a & 0x3fff];
	return 0;
}

static void gam_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x2000) { b.gram[a & 0x7ff] = v; return; }
	if (a < 0x2800) {
		const int off = a & 0x3f;
		pokeyq_write(&s_pk[(off >> 3) & 3], gam_now(), (off & 7) | ((off & 0x20) >> 2), v);
		return;
	}
	if (a >= 0x4000 && a < 0x4800) {   // gamma_irq_ack_w
		m6502_set_irq(&s_gam, 0);
		b.gamma_irq_clock = 0;
		return;
	}
	if (a >= 0x5000 && a < 0x5800) {   // alpha_w
		b.alpha_rcvd = 0;
		b.gamma_xmtd = 1;
		b.gamma_data = v;
		return;
	}
	if (s_m == M_MHAVOCRV && a >= 0x5800 && a < 0x6000) {
		if ((a & 0x100) == 0)
			b.speech_buf = v;
		else {
			tms_sync();
			tms5220_data_w(&s_tms, b.speech_buf);
		}
		return;
	}
	if (a >= 0x6000 && a < 0x8000)
		b.eeprom[a & 0x1ff] = v;
}

static void gam_run(int64_t alpha_t)
{
	const int64_t t = alpha_t / 2;
	if (b.gamma_reset) {
		if (s_gam.cycles < t)
			s_gam.cycles = t;
		return;
	}
	m6502_run_until(&s_gam, t);
}

// ---- the alpha side ----
static uint8_t in0(void)
{
	const int64_t t = now_cyc();
	uint8_t v = portv(s_port_in0);
	v &= (uint8_t)~0x03;
	v |= avgdvg_done(&s_vg, vgt(t)) ? 1 : 0;
	v |= (t & 0x400) ? 0 : 2;
	if (s_m != M_ALPHAONE) {
		v = (uint8_t)((v & ~0xcc) | (b.gamma_xmtd << 2) | (b.gamma_rcvd << 3));
		v |= (uint8_t)((portv(b.player_1 ? s_port_service : s_port_coin) & 3) << 6);
	}
	return v;
}

static uint8_t alpha_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (s_m == M_ALPHAONE) {
		if (a >= 0x1020 && a < 0x1040) {
			const int off = a & 0x1f;
			return pokeyq_read(&s_pk[(off >> 3) & 1], now_cyc() / 2, (off & 7) | ((off & 0x10) >> 1));
		}
		if (a == 0x1040) return in0();
		if (a == 0x1060) return portv(s_port_in1);
		if (a == 0x1080) return portv(s_port_dial);
		if (a >= 0x1800 && a < 0x1900) return b.eeprom[a & 0xff];
		return 0;
	}
	if (a == 0x1000) {   // gamma_r
		gam_run(now_cyc());
		b.alpha_rcvd = 1;
		b.gamma_xmtd = 0;
		return b.gamma_data;
	}
	if (a == 0x1200) {
		gam_run(now_cyc());
		return in0();
	}
	if (a >= 0x1400 && a < 0x1420) return b.colorram[a & 0x1f];
	return 0;
}

static void alpha_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x4000 && a < 0x5000) {
		avgdvg_run(&s_vg, vgt(now_cyc()));
		b.vram[a - 0x4000] = v;
		return;
	}
	const int ao = s_m == M_ALPHAONE;
	if (ao) {
		if (a >= 0x1020 && a < 0x1040) {
			const int off = a & 0x1f;
			pokeyq_write(&s_pk[(off >> 3) & 1], now_cyc() / 2, (off & 7) | ((off & 0x10) >> 1), v);
			return;
		}
		if (a >= 0x10e0 && a < 0x1100) { avgdvg_run(&s_vg, vgt(now_cyc())); b.colorram[a & 0x1f] = v; return; }
		if (a >= 0x1800 && a < 0x1900) { b.eeprom[a & 0xff] = v; return; }
	} else if (a >= 0x1400 && a < 0x1420) {
		avgdvg_run(&s_vg, vgt(now_cyc()));
		b.colorram[a & 0x1f] = v;
		return;
	}
	switch (ao ? a - 0x10a0 : a - 0x1600) {
	case 0x00:   // out_0_w
		if (!ao) {
			gam_run(now_cyc());
			b.player_1 = (v >> 5) & 1;
			const uint8_t rst = !(v & 0x08);
			if (rst) {
				b.alpha_rcvd = b.alpha_xmtd = b.gamma_rcvd = b.gamma_xmtd = 0;
			} else if (b.gamma_reset) {
				const int64_t keep = s_gam.cycles;
				m6502_reset(&s_gam);
				s_gam.cycles = keep;
			}
			b.gamma_reset = rst;
		}
		return;
	}
	if (ao) {
		switch (a) {
		case 0x10a4: avgdvg_go(&s_vg, vgt(now_cyc())); return;
		case 0x10ac: avgdvg_run(&s_vg, vgt(now_cyc())); avgdvg_reset_w(&s_vg); return;
		case 0x10b0: goto irq_ack;
		case 0x10b4: b.rombank = v & 3; map_banks(); return;
		case 0x10b8: b.rambank = v & 1; map_banks(); return;
		}
		return;
	}
	switch (a) {
	case 0x1640: avgdvg_go(&s_vg, vgt(now_cyc())); return;
	case 0x16c0: avgdvg_run(&s_vg, vgt(now_cyc())); avgdvg_reset_w(&s_vg); return;
	case 0x1700: goto irq_ack;
	case 0x1740: b.rombank = v & 3; map_banks(); return;
	case 0x1780: b.rambank = v & 1; map_banks(); return;
	case 0x17c0:   // gamma_w: the gamma's NMI, the boards run in step after it
		gam_run(now_cyc());
		b.gamma_rcvd = 0;
		b.alpha_xmtd = 1;
		b.alpha_data = v;
		if (!b.gamma_reset) {
			m6502_set_nmi(&s_gam, 1);
			m6502_set_nmi(&s_gam, 0);
		}
		return;
	}
	return;
irq_ack:
	m6502_set_irq(&s_cpu, 0);
	b.alpha_irq_clock = 0;
	b.alpha_irq_enable = 1;
}

static void tick(void)   // cpu_irq_clock
{
	if (b.alpha_irq_enable) {
		b.alpha_irq_clock++;
		if ((b.alpha_irq_clock & 0x0c) == 0x0c) {
			m6502_set_irq(&s_cpu, 1);
			b.alpha_irq_enable = 0;
		}
	}
	if (s_m != M_ALPHAONE) {
		b.gamma_irq_clock++;
		m6502_set_irq(&s_gam, (b.gamma_irq_clock & 0x08) ? 1 : 0);
	}
}

static void mh_frame(void)
{
	rbx_audio.frame_mhz = 50000;
	const int64_t end = (int64_t)(b.frame + 1) * FRAME_CYCLES;
	while (s_cpu.cycles < end) {
		int64_t t = s_cpu.cycles + QUANTUM;
		if (t > end)
			t = end;
		if (t > b.next_tick)
			t = b.next_tick;
		m6502_run_until(&s_cpu, t);
		if (s_m != M_ALPHAONE)
			gam_run(s_cpu.cycles);
		if (s_cpu.cycles >= b.next_tick) {
			tick();
			b.next_tick += TICK;
		}
	}
	avgdvg_run(&s_vg, vgt(end));
	rbx_video_wait_idle();
	memcpy(s_vsnap, s_vg.list, (size_t)s_vg.count * sizeof(rbx_vpoint));
	s_vsnap_n = s_vg.count;
	rbx_video_frame_done();
	// sound: the POKEYs at 0.25 each (+ the TMS5220 at 1.0), at the POKEYs' rate
	tms_sync();
	int n = 0;
	for (int i = 0; i < s_npk; i++)
		n = pokeyq_frame(&s_pk[i], end / 2, s_pmix[i], s_pmix_cap);
	for (int i = 0; i < n; i++) {
		int o = 0;
		for (int k = 0; k < s_npk; k++)
			o += s_pmix[k][i];
		o /= 4;
		if (s_tbuf_n)
			o += s_tbuf[(int64_t)i * s_tbuf_n / n];
		rbx_audio_put((int16_t)(o > 32767 ? 32767 : o < -32768 ? -32768 : o));
	}
	s_tbuf_n = 0;
	b.frame++;
	if (s_ramlog) {
		uint32_t h = 0;
		for (int a = 0; a < 0x200; a++) h = h * 31 + b.ram[a];
		for (int a = 0; a < 0x1000; a++) h = h * 31 + b.vram[a];
		fprintf(s_ramlog, "%u %08x\n", b.frame, h);
		if (b.frame <= 4 || b.frame % 100 == 0) {
			for (int a = 0; a < 0x200; a++) fprintf(s_ramlog, "%02x", b.ram[a]);
			for (int a = 0; a < 0x1000; a++) fprintf(s_ramlog, "%02x", b.vram[a]);
			fprintf(s_ramlog, "\n");
		}
	}
}

static void mh_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void setup_pages(void)
{
	for (int p = 0; p < 2; p++) {
		s_cpu.rpage[p] = s_cpu.wpage[p] = b.ram + p * 256;
		s_cpu.rpage[0x08 + p] = s_cpu.wpage[0x08 + p] = b.ram2 + p * 256;
	}
	if (s_m != M_ALPHAONE)
		for (int p = 0; p < 8; p++)
			s_cpu.rpage[0x18 + p] = s_cpu.wpage[0x18 + p] = b.bram + p * 256;
	for (int p = 0; p < 0x10; p++)
		s_cpu.rpage[0x40 + p] = b.vram + p * 256;
	for (int p = 0; p < 0x10; p++)
		s_cpu.rpage[0x50 + p] = s_vrom + p * 256;
	for (int p = 0; p < 0x20; p++)
		s_cpu.rpage[0x60 + p] = s_vrom + (s_vrom_size > 0x1000 ? 0x1000 : 0) + (p & 0xf) * 256;
	for (int p = 0x80; p < 0x100; p++)
		s_cpu.rpage[p] = s_arom + p * 256;
	map_banks();
	if (s_m != M_ALPHAONE) {
		for (int p = 0; p < 0x20; p++)
			s_gam.rpage[p] = s_gam.wpage[p] = b.gram + (p & 7) * 256;
		for (int p = 0x80; p < 0x100; p++)
			s_gam.rpage[p] = s_grom + (p & 0x3f) * 256;
	}
}

static void mh_reset(void)
{
	rbx_video_wait_idle();
	uint8_t keep[0x200];
	memcpy(keep, b.eeprom, sizeof(keep));
	memset(&b, 0, offsetof(struct mh_state, state_end));
	memcpy(b.eeprom, keep, sizeof(keep));
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = alpha_read;
	s_cpu.write = alpha_write;
	m6502_init(&s_gam, M6502_NMOS);
	s_gam.read = gam_read;
	s_gam.write = gam_write;
	setup_pages();
	m6502_reset(&s_cpu);
	m6502_reset(&s_gam);
	b.alpha_irq_enable = 1;

	b.next_tick = TICK;
	avgdvg_reset(&s_vg);
	for (int i = 0; i < s_npk; i++)
		pokeyq_reset(&s_pk[i]);
	if (s_m == M_MHAVOCRV)
		tms5220_reset(&s_tms);
	s_tbuf_n = 0;
	s_vsnap_n = 0;
}

static void mh_exit(void)
{
	rbx_video_wait_idle();
	if (s_bp && s_nv_path[0]) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(b.eeprom, 1, sizeof(b.eeprom), f);
			fclose(f);
		}
	}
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
	free(s_bp); s_bp = NULL;
	s_vsnap_n = 0;
}

static int mh_init(const rbx_game *g)
{
	if (!strcmp(g->machine, "mhavoc"))
		s_m = M_MHAVOC;
	else if (!strcmp(g->machine, "mhavocrv"))
		s_m = M_MHAVOCRV;
	else if (!strcmp(g->machine, "alphaone"))
		s_m = M_ALPHAONE;
	else
		return -1;
	const int ao = s_m == M_ALPHAONE;
	s_npk = ao ? 2 : 4;
	uint32_t asz = 0, gsz = 0, bsz = 0, psz = 0;
	s_arom = rbx_region("alpha", &asz);
	s_vrom = rbx_region("vectorrom", &s_vrom_size);
	s_avgrom = rbx_region("avg", &bsz);
	s_grom = ao ? NULL : rbx_region("gamma", &gsz);
	const uint8_t *prom = rbx_region("avg:prom", &psz);
	if (!s_arom || asz < 0x18000 || !s_vrom || s_vrom_size < 0x1000 || !s_avgrom || bsz < 0x8000 || !prom || psz < 0x100 ||
	    (!ao && (!s_grom || gsz < 0x4000))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(*s_bp));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	if (!s_bp || !s_vsnap)
		goto oom;
	const int vmaxx = ao ? 580 : 300, vmaxy = ao ? 500 : 260;
	if (avgdvg_init(&s_vg, VG_AVG_MHAVOC, prom, vg_read, NULL, 0x4000, 0, vmaxx, 0, vmaxy))
		goto oom;
	s_vg.colorram = s_bp->colorram;
	s_vg.bankrom = s_avgrom;
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dial = rbx_port_find("DIAL");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_coin = rbx_port_find("COIN");
	s_port_service = rbx_port_find("SERVICE");
	s_vframe.vis_x0 = 0;
	s_vframe.vis_y0 = 0;
	s_vframe.vis_w = vmaxx + 1;
	s_vframe.vis_h = vmaxy + 1;
	s_vframe.bh = 544;
	s_vframe.bw = vmaxx * 544 / vmaxy;
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	for (int i = 0; i < s_npk; i++)
		if (pokeyq_init(&s_pk[i], ALPHA_HZ / 2))
			goto oom;
	s_pmix_cap = (int)(pokey_rate(&s_pk[0].chip) / 30) + 256;
	for (int i = 0; i < s_npk; i++)
		if (!(s_pmix[i] = calloc((size_t)s_pmix_cap, sizeof(int16_t))))
			goto oom;
	if (s_m == M_MHAVOCRV) {
		tms5220_init(&s_tms, TMS5220_VARIANT_5220, 10000000 / 2 / 9);
		s_tbuf_cap = 10000000 / 2 / 9 / 80 / 25 + 256;
		if (!(s_tbuf = calloc((size_t)s_tbuf_cap, sizeof(int16_t))))
			goto oom;
	}
	if (!ao) {   // the ALLPOT of the first POKEY: DSW1
		s_pk[0].chip.allpot_ctx = &s_pk[0].chip;
		s_pk[0].chip.allpot_r = allpot_dsw1;
	}
	if (rbx_audio_setup(pokey_rate(&s_pk[0].chip)))
		goto oom;
	memset(s_bp->eeprom, 0xff, sizeof(s_bp->eeprom));
	s_nv_path[0] = 0;
	{
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(s_bp->eeprom, 1, sizeof(s_bp->eeprom), f) != sizeof(s_bp->eeprom))
					memset(s_bp->eeprom, 0xff, sizeof(s_bp->eeprom));
				fclose(f);
			}
		}
	}
	if (getenv("RBX_VEC_RAMLOG"))
		s_ramlog = fopen(getenv("RBX_VEC_RAMLOG"), "w");
	mh_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	mh_exit();
	return -1;
}

static int mh_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	m6502_t c = s_cpu, d = s_gam;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "m6502g", &d, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "mh", &b, (uint32_t)offsetof(struct mh_state, state_end));
	rc |= avgdvg_state(&s_vg, ctx, load);
	for (int i = 0; i < s_npk; i++) {
		char t[8] = "pokey0";
		t[5] = (char)('0' + i);
		rc |= pokeyq_state(&s_pk[i], ctx, load, t);
	}
	if (s_m == M_MHAVOCRV)
		rc |= tms5220_state(&s_tms, ctx, load, "tms");
	if (!rc && load) {
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
		memcpy(&s_gam, &d, M6502_STATE_SIZE);
		setup_pages();
	}
	return rc ? -1 : 0;
}

static int mh_save(void *ctx) { return mh_state(ctx, 0); }
static int mh_load(void *ctx) { return mh_state(ctx, 1); }
static int mh_supported(const char *m) { return !strcmp(m, "mhavoc") || !strcmp(m, "mhavocrv") || !strcmp(m, "alphaone"); }

const rbx_driver rbx_drv_mhavoc = { "Atari Major Havoc", mh_init, mh_exit, mh_reset, mh_frame, mh_save, mh_load,
                                    mh_supported, mh_render, NULL };
