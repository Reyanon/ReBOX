/*  Atari Black Widow, Gravitar, Lunar Battle, Space Duel. Ported from MAME 0.289 src/mame/atari/bwidow.cpp,
    bwidow_a.cpp (BSD-3-Clause, copyright-holders: Brad Oliver, Bernd Wiebelt, Allard van der Bas).
    A 6502 at 1.512 MHz, an IRQ at 246 Hz (acknowledged by a write), the AVG (atari/video/avgdvg) drawing from the
    vector RAM / ROM at 0x2000 (the Black Widow prototype 0x4000), two POKEYs (their ALLPOT the DIP switches), the
    ER2055 EAROM; the screen refreshes at 61.5 Hz. Space Duel / Lunar Battle read the controls a bit pair at a time
    (spacduel_IN3_r) and flip the picture for the second player.
    Sound: MAME's discrete stage after the POKEYs (bwidow_discrete / gravitar_discrete: the second POKEY through an
    op-amp band pass, both into an op-amp mixer, AC coupled) as one-pole filters with the same corners and gains;
    the POKEYs' op-amp output stages are left out (linear outputs).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../machine/pokeyq.h"
#include "../machine/er2055.h"
#include "../video/avgdvg.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MASTER_CLOCK 12096000
#define IRQ_CYCLES 6144             // (CLOCK_3KHZ / 12 at MASTER_CLOCK / 8)
#define FRAME_CYCLES (IRQ_CYCLES * 4)

enum { M_BWIDOW, M_BWIDOWP, M_GRAVITAR, M_LUNARBAT, M_SPACDUEL, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "bwidow", "bwidowp", "gravitar", "lunarbat", "spacduel" };

static int s_m;
static const uint8_t *s_rom;          // maincpu (0x10000)
static int s_port_in0, s_port_dsw0, s_port_dsw1, s_port_dsw2, s_port_in3, s_port_in4, s_port_cab;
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
static uint16_t s_vram_base, s_vrom_end;

static struct bw_state {
	uint8_t ram[0x800];
	uint8_t vram[0x800];
	er2055_t er;
	int64_t next_irq;
	uint32_t frame;
	uint8_t irq, lastdata;
	double f_hp1, f_hp2, f_lp, f_lp2, f_x1, f_x2;   // (the discrete stage)
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static inline int64_t now_cyc(void) { return s_cpu.cycles - 1; }
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }
// MAME pokey read ALLPOT: with SKCTL in reset the latched value, else the callback's (latched)
static uint8_t allpot(pokey_t *p, int port)
{
	if ((p->SKCTL & 3) == 0)
		return p->ALLPOT;
	return p->ALLPOT = portv(port);
}
static uint8_t allpot0(void *ctx) { return allpot(ctx, s_port_dsw0); }
static uint8_t allpot1(void *ctx) { return allpot(ctx, s_port_dsw1); }

static uint8_t vg_read(void *ctx, uint32_t a)
{
	(void)ctx;
	a &= 0xffff;
	if (a >= s_vram_base && a < s_vram_base + 0x800u)
		return b.vram[a - s_vram_base];
	return s_rom[a];
}

static uint8_t in0(void)
{
	const int64_t t = now_cyc();
	rbx_port_custom(s_port_in0, 0x40, avgdvg_done(&s_vg, t * 8) ? 0x40 : 0);
	rbx_port_custom(s_port_in0, 0x80, (t & 0x100) ? 0x80 : 0);
	return portv(s_port_in0);
}

static uint8_t spacduel_in3(int offset)
{
	enum { IN_LEFT = 1, IN_RIGHT = 2, IN_FIRE = 4, IN_SHIELD = 8, IN_THRUST = 16, IN_P1 = 32, IN_P2 = 64 };
	int res = 0;
	const int r1 = portv(s_port_in3), r2 = portv(s_port_in4), r3 = s_port_dsw2 >= 0 ? portv(s_port_dsw2) : 0;
	const int cab = s_port_cab >= 0 ? portv(s_port_cab) & 0x80 : 0;   // (the uncovered bits read 0 in MAME)
	switch (offset & 7) {
	case 0: if (r1 & IN_SHIELD) res |= 0x80; if (r1 & IN_FIRE) res |= 0x40; break;
	case 1: if (r2 & IN_SHIELD) res |= 0x80; if (r2 & IN_FIRE) res |= 0x40; break;
	case 2: if (r1 & IN_LEFT) res |= 0x80; if (r1 & IN_RIGHT) res |= 0x40; break;
	case 3: if (r2 & IN_LEFT) res |= 0x80; if (r2 & IN_RIGHT) res |= 0x40; break;
	case 4: if (r1 & IN_THRUST) res |= 0x80; if (r1 & IN_P1) res |= 0x40; break;
	case 5: if (r2 & IN_THRUST) res |= 0x80; if ((r3 & 1) == 0) res |= 0x40; break;
	case 6: if (r1 & IN_P2) res |= 0x80; if ((r3 & 2) == 0) res |= 0x40; break;
	case 7: res = cab; if ((r3 & 4) == 0) res |= 0x40; break;
	}
	return (uint8_t)res;
}

static uint32_t s_iotrace;   // (RBX_VEC_IOTRACE=n: the I/O reads of the first n frames to stderr)
static uint8_t cpu_read_(void *ctx, uint16_t a);
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	const uint8_t v = cpu_read_(ctx, a);
	if (b.frame < s_iotrace && !(a >= s_vram_base && a < s_vram_base + 0x800u) && a >= 0x400 &&
	    !((s_m == M_SPACDUEL || s_m == M_LUNARBAT) ? a >= 0x2800 : s_m == M_BWIDOWP ? ((a >= 0x4800 && a < 0x7000) || a >= 0xa000)
	                                                                       : ((a >= 0x2800 && a < 0x6000) || a >= 0x9000)) &&
	    !(s_m != M_SPACDUEL && s_m != M_LUNARBAT && a < 0x800))
		fprintf(stderr, "io %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
	return v;
}
static uint8_t cpu_read_(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= s_vram_base && a < s_vram_base + 0x800u)
		return b.vram[a - s_vram_base];
	if (s_m == M_SPACDUEL || s_m == M_LUNARBAT) {
		if (a < 0x400)
			return b.ram[a];
		if (a >= 0x2800)
			return s_rom[a];
		if (a == 0x0800)
			return in0();
		if (a >= 0x0900 && a <= 0x0907)
			return spacduel_in3(a & 7);
		if (a == 0x0a00)
			return b.er.data;
		if (a >= 0x1000 && a < 0x1800) {
			const int i = (a >> 10) & 1;
			return pokeyq_read(&s_pk[i], now_cyc(), a & 0x0f);
		}
		return 0;
	}
	if (s_m == M_BWIDOWP) {
		if (a < 0x800)
			return b.ram[a];
		if ((a >= 0x4800 && a < 0x7000) || a >= 0xa000)
			return s_rom[a];
		if (a >= 0x0800 && a < 0x0820) {
			const int i = (a >> 4) & 1;
			return pokeyq_read(&s_pk[i], now_cyc(), a & 0x0f);
		}
		if (a == 0x1000)
			return (uint8_t)((portv(s_port_in4) & 0x0f) | ((portv(s_port_in3) & 0x0f) << 4));
		if (a == 0x1800)
			return in0();
		if (a == 0x9000)
			return b.er.data;
		return 0;
	}
	if (a < 0x800)
		return b.ram[a];
	if ((a >= 0x2800 && a < 0x6000) || a >= 0x9000)
		return s_rom[a];
	if (a >= 0x6000 && a < 0x7000) {
		const int i = (a >> 11) & 1;
		return pokeyq_read(&s_pk[i], now_cyc(), a & 0x0f);
	}
	if (a == 0x7000)
		return b.er.data;
	if (a == 0x7800)
		return in0();
	if (a == 0x8000)
		return portv(s_port_in3);
	if (a == 0x8800)
		return portv(s_port_in4);
	return 0;
}

static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= s_vram_base && a < s_vram_base + 0x800u) {
		avgdvg_run(&s_vg, now_cyc() * 8);
		b.vram[a - s_vram_base] = v;
		return;
	}
	if (s_m == M_SPACDUEL || s_m == M_LUNARBAT) {
		if (a < 0x400) { b.ram[a] = v; return; }
		if (a >= 0x1000 && a < 0x1800) {
			const int i = (a >> 10) & 1;
			pokeyq_write(&s_pk[i], now_cyc(), a & 0x0f, v);
			return;
		}
		switch (a) {
		case 0x0c00:   // spacduel_coin_counter_w: the flip bits
			if (v != b.lastdata) {
				s_vg.flip_x = (uint8_t)(((~v) >> 6) & 1);
				s_vg.flip_y = (uint8_t)(((~v) >> 7) & 1);
				b.lastdata = v;
			}
			return;
		case 0x0c80: avgdvg_go(&s_vg, now_cyc() * 8); return;
		case 0x0d80: avgdvg_run(&s_vg, now_cyc() * 8); avgdvg_reset_w(&s_vg); return;
		case 0x0e00: b.irq = 0; m6502_set_irq(&s_cpu, 0); return;
		case 0x0e80: er2055_control_w(&b.er, v); return;
		}
		if (a >= 0x0f00 && a < 0x0f40)
			er2055_write(&b.er, a, v);
		return;
	}
	if (s_m == M_BWIDOWP) {
		if (a < 0x800) { b.ram[a] = v; return; }
		if (a >= 0x0800 && a < 0x0820) {
			const int i = (a >> 4) & 1;
			pokeyq_write(&s_pk[i], now_cyc(), a & 0x0f, v);
			return;
		}
		switch (a) {
		case 0x2000: avgdvg_go(&s_vg, now_cyc() * 8); return;
		case 0x2800: avgdvg_run(&s_vg, now_cyc() * 8); avgdvg_reset_w(&s_vg); return;
		case 0x3800: b.lastdata = v; return;
		case 0x6000: b.irq = 0; m6502_set_irq(&s_cpu, 0); return;
		case 0x8800: er2055_control_w(&b.er, v); return;
		}
		if (a >= 0x8000 && a < 0x8040)
			er2055_write(&b.er, a, v);
		return;
	}
	if (a < 0x800) { b.ram[a] = v; return; }
	if (a >= 0x6000 && a < 0x7000) {
		const int i = (a >> 11) & 1;
		pokeyq_write(&s_pk[i], now_cyc(), a & 0x0f, v);
		return;
	}
	switch (a) {
	case 0x8800: b.lastdata = v; return;
	case 0x8840: avgdvg_go(&s_vg, now_cyc() * 8); return;
	case 0x8880: avgdvg_run(&s_vg, now_cyc() * 8); avgdvg_reset_w(&s_vg); return;
	case 0x88c0: b.irq = 0; m6502_set_irq(&s_cpu, 0); return;
	case 0x8900: er2055_control_w(&b.er, v); return;
	}
	if (a >= 0x8940 && a < 0x8980)
		er2055_write(&b.er, a, v);
}

// ---- the frame ----
// the periodic IRQ as MAME's timer raises it: seen by the first opcode fetch from one clock before it on
static void bw_sync(void *ctx)
{
	(void)ctx;
	if (s_cpu.cycles + 1 >= b.next_irq) {   // (a fetch starting one clock before it: matched against MAME)
		b.irq = 1;
		m6502_set_irq(&s_cpu, 1);
		b.next_irq += IRQ_CYCLES;
	}
}

static void bw_frame(void)
{
	rbx_audio.frame_mhz = 61523;
	const int64_t end = (int64_t)(b.frame + 1) * FRAME_CYCLES;
	m6502_run_until(&s_cpu, end);   // (the IRQ raised at the opcode fetches: bw_sync)
	avgdvg_run(&s_vg, end * 8);
	rbx_video_wait_idle();
	memcpy(s_vsnap, s_vg.list, (size_t)s_vg.count * sizeof(rbx_vpoint));
	s_vsnap_n = s_vg.count;
	rbx_video_frame_done();
	// sound: pokey 1 straight, pokey 2 through the op-amp band pass (gain 10, the corner of C1 x rF), both AC
	// coupled into the mixer (rF / r of each input); bwidow_discrete / gravitar_discrete's values
	const int n0 = pokeyq_frame(&s_pk[0], end, s_pmix[0], s_pmix_cap);
	const int n1 = pokeyq_frame(&s_pk[1], end, s_pmix[1], s_pmix_cap);
	const int n = n0 < n1 ? n0 : n1;
	const double rate = pokey_rate(&s_pk[0].chip);
	const int grav = s_m != M_BWIDOW && s_m != M_BWIDOWP;
	// stage 1 (band pass: rF 1M, C1 100p / 1n on the high side, C2 0.22u coupling) then the mixer (op-amp, rF 3.9k)
	const double lp = 1.0 - exp(-1.0 / ((grav ? 1e6 * 1e-9 : 1e6 * 100e-12) * rate));
	const double hp = exp(-1.0 / (100e3 * 0.22e-6 * rate));
	const double hpo = exp(-1.0 / (3.9e3 * 0.22e-6 * rate));
	const double g2 = (1e6 / 100e3) * (3.9e3 / (grav ? 10e3 : 22e3));
	for (int i = 0; i < n; i++) {
		const double x1 = s_pmix[0][i] * (5.0 / 32768), x2 = s_pmix[1][i] * (5.0 / 32768);
		b.f_hp2 = hp * (b.f_hp2 + x2 - b.f_x2);   // (C2: the band pass's low corner)
		b.f_x2 = x2;
		b.f_lp += (b.f_hp2 - b.f_lp) * lp;        // (rF x C1: its high corner)
		b.f_hp1 = hpo * (b.f_hp1 + x1 - b.f_x1);  // (pokey 1 through C33 into the mixer)
		b.f_x1 = x1;
		const double v = -(b.f_hp1 * (3.9e3 / 3.9e3) + b.f_lp * g2) * 4096.0;
		int o = (int)v;
		if (o > 32767) o = 32767;
		if (o < -32768) o = -32768;
		rbx_audio_put(o);
	}
	b.frame++;
	if (s_ramlog) {
		uint32_t h = 0;
		for (int a = 0; a < 0x800; a++)
			h = h * 31 + b.ram[a];
		for (int a = 0; a < 0x800; a++)
			h = h * 31 + b.vram[a];
		fprintf(s_ramlog, "%u %08x\n", b.frame, h);
		if (b.frame <= 4 || b.frame % 100 == 0) {   // (some frames in full)
			for (int a = 0; a < 0x400; a++)
				fprintf(s_ramlog, "%02x", b.ram[a]);
			fprintf(s_ramlog, "\n");
		}
	}
}

static void bw_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void bw_reset(void)
{
	rbx_video_wait_idle();
	uint8_t keep[64];
	memcpy(keep, b.er.rom, sizeof(keep));
	memset(&b, 0, offsetof(struct bw_state, state_end));
	memcpy(b.er.rom, keep, sizeof(keep));
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	s_cpu.sync_w = bw_sync;
	m6502_reset(&s_cpu);
	avgdvg_reset(&s_vg);
	b.next_irq = IRQ_CYCLES;
	for (int i = 0; i < 2; i++)
		pokeyq_reset(&s_pk[i]);
	er2055_control_w(&b.er, 0);
	s_vsnap_n = 0;
}

static void bw_exit(void)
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

static int bw_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	uint32_t rsize = 0, psize = 0;
	s_rom = rbx_region("maincpu", &rsize);
	const uint8_t *prom = rbx_region("avg:prom", &psize);
	if (!s_rom || rsize < 0x10000 || !prom || psize < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(*s_bp));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	if (!s_bp || !s_vsnap)
		goto oom;
	s_vram_base = s_m == M_BWIDOWP ? 0x4000 : 0x2000;
	int vw = 480, vh = 440;
	if (s_m == M_GRAVITAR) { vw = 420; vh = 400; }
	if (s_m == M_LUNARBAT) { vw = 500; vh = 440; }
	if (s_m == M_SPACDUEL) { vw = 540; vh = 400; }
	if (avgdvg_init(&s_vg, VG_AVG, prom, vg_read, NULL, s_vram_base, 0, vw, 0, vh))
		goto oom;
	s_port_in0 = rbx_port_find("IN0");
	s_port_dsw0 = rbx_port_find("DSW0");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_in3 = rbx_port_find("IN3");
	s_port_in4 = rbx_port_find("IN4");
	s_port_cab = rbx_port_find("CABINET");
	// the picture: the visible area scaled to the Vita's 544 lines
	s_vframe.vis_x0 = 0;
	s_vframe.vis_y0 = 0;
	s_vframe.vis_w = vw + 1;   // (MAME scales by the visible area's width, max - min + 1)
	s_vframe.vis_h = vh + 1;
	s_vframe.bh = 544;
	s_vframe.bw = vw * 544 / vh;
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	s_pmix_cap = (MASTER_CLOCK / 8) / 28 / 30 + 256;
	for (int i = 0; i < 2; i++) {
		s_pmix[i] = calloc((size_t)s_pmix_cap, sizeof(int16_t));
		if (pokeyq_init(&s_pk[i], MASTER_CLOCK / 8) || !s_pmix[i])
			goto oom;
		s_pk[i].chip.allpot_ctx = &s_pk[i].chip;
	}
	s_pk[0].chip.allpot_r = allpot0;
	s_pk[1].chip.allpot_r = allpot1;
	if (rbx_audio_setup(pokey_rate(&s_pk[0].chip)))
		goto oom;
	er2055_load(&b.er, s_nv_path, sizeof(s_nv_path), g->set, 0xff);   // (no "earom" region: MAME fills 0xff)
	s_iotrace = getenv("RBX_VEC_IOTRACE") ? (uint32_t)atoi(getenv("RBX_VEC_IOTRACE")) : 0;
	if (getenv("RBX_VEC_RAMLOG"))
		s_ramlog = fopen(getenv("RBX_VEC_RAMLOG"), "w");
	bw_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	bw_exit();
	return -1;
}

static int bw_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "bw", &b, (uint32_t)offsetof(struct bw_state, state_end));
	rc |= avgdvg_state(&s_vg, ctx, load);
	rc |= pokeyq_state(&s_pk[0], ctx, load, "pokey0");
	rc |= pokeyq_state(&s_pk[1], ctx, load, "pokey1");
	if (!rc && load)
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
	return rc ? -1 : 0;
}

static int bw_save(void *ctx) { return bw_state(ctx, 0); }
static int bw_load(void *ctx) { return bw_state(ctx, 1); }
static int bw_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_bwidow = { "Atari Black Widow", bw_init, bw_exit, bw_reset, bw_frame, bw_save, bw_load,
                                    bw_supported, bw_render, NULL };
