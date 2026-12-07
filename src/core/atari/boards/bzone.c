/*  Atari Battlezone / Bradley Trainer / Red Baron. Ported from MAME 0.289 src/mame/atari/bzone.cpp (BSD-3-Clause,
    copyright-holders: Brad Oliver, Nicola Salmoria), the sound as bzone_snd.c ports bzone_a.cpp / redbaron.cpp.
    A 6502 at 1.512 MHz on a 15-bit bus, an NMI at 246 Hz (none while the self-test switch is on), the AVG (Battlezone's
    clipping window) drawing from the vector RAM at 0x2000 and the vector ROM at 0x3000, the Math Box, a POKEY (its
    ALLPOT the controls: IN3, Red Baron's stick X or Y), Battlezone's discrete sound latch / Red Baron's custom sound
    and EAROM (ER2055), Bradley's analog inputs. The screen: 41 Hz (Battlezone, Bradley) / 61.5 Hz (Red Baron).
    Desert Wars (MAME: not working) is left out.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../machine/er2055.h"
#include "../machine/mathbox.h"
#include "../machine/pokeyq.h"
#include "../video/avgdvg.h"
#include "bzone_snd.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ (12096000 / 8)
#define NMI_CYCLES 6144             // (BZONE_CLOCK_3KHZ / 12)
#define MAX_EV 256

enum { M_BZONE, M_BRADLEY, M_REDBARON };

static int s_m;
static const uint8_t *s_rom;          // maincpu (0x8000)
static int s_port_in0, s_port_dsw0, s_port_dsw1, s_port_in3, s_port_in4, s_port_fake[2], s_port_1808, s_port_1809,
           s_port_an[3];
static m6502_t s_cpu;
static avgdvg_t s_vg;
static rbx_vpoint *s_vsnap;
static int s_vsnap_n;
static rbx_vector_frame s_vframe;
static pokeyq_t s_pk;
static uint32_t s_pk_hz;
static int16_t *s_pmix, *s_out;
static int s_pmix_cap;
static int64_t s_frame_cycles;
static char s_nv_path[512];
static FILE *s_ramlog;

static struct bz_state {
	uint8_t ram[0x800];
	uint8_t vram[0x1000];
	er2055_t er;
	mathbox_t mb;
	bz_snd_t snd;
	int64_t next_nmi;
	int64_t sync;              // (the last scheduler sync point: what a POKEY read sees)
	uint32_t frame;
	uint8_t analog_data, input_select;
	int ev_n;
	int64_t ev_t[MAX_EV];      // (the sound latch writes this frame: POKEY clock, value)
	uint8_t ev_v[MAX_EV];
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static inline int64_t now_cyc(void) { return s_cpu.cycles - 1; }
static inline int64_t pk_time(int64_t t) { return s_pk_hz == CPU_HZ ? t : t * s_pk_hz / CPU_HZ; }
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }

static uint8_t allpot(void *ctx)
{
	pokey_t *p = ctx;
	if ((p->SKCTL & 3) == 0)
		return p->ALLPOT;
	const int port = s_m == M_REDBARON ? s_port_fake[b.input_select ? 0 : 1] : s_port_in3;
	return p->ALLPOT = portv(port);
}

static uint8_t vg_read(void *ctx, uint32_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if (a >= 0x2000 && a < 0x3000)
		return b.vram[a - 0x2000];
	return s_rom[a];
}

static uint8_t pokey_r(int off)
{
	const int64_t t = now_cyc();
	avgdvg_run(&s_vg, t * 8);
	int64_t vis = s_vg.last_ev / 8 > b.sync ? s_vg.last_ev / 8 : b.sync;
	if (vis > t)
		vis = t;
	const uint8_t v = pokeyq_read(&s_pk, pk_time(vis), off);
	b.sync = t;
	return v;
}

static void pokey_w(int off, uint8_t v)
{
	const int64_t t = now_cyc();
	pokeyq_write(&s_pk, pk_time(t + 1), off, v);   // (applied after the instruction)
	b.sync = t;
}

static void snd_w(uint8_t v)
{
	if (b.ev_n < MAX_EV) {
		b.ev_t[b.ev_n] = pk_time(now_cyc());
		b.ev_v[b.ev_n++] = v;
	} else
		b.ev_v[MAX_EV - 1] = v;
}

static uint8_t cpu_read_(uint16_t a)
{
	a &= 0x7fff;
	if (a < 0x800)
		return (a < 0x400 || s_m == M_BRADLEY) ? b.ram[a] : 0;
	if (a >= 0x2000 && a < 0x3000)
		return b.vram[a - 0x2000];
	if (a >= 0x3000)
		return s_rom[a];
	switch (a) {
	case 0x0800: {
		const int64_t t = now_cyc();
		rbx_port_custom(s_port_in0, 0x40, avgdvg_done(&s_vg, t * 8) ? 0x40 : 0);
		rbx_port_custom(s_port_in0, 0x80, (t & 0x100) ? 0x80 : 0);
		return portv(s_port_in0);
	}
	case 0x0a00: return portv(s_port_dsw0);
	case 0x0c00: return portv(s_port_dsw1);
	case 0x1800: return mathbox_status_r(&b.mb);
	}
	if (s_m == M_REDBARON) {
		switch (a) {
		case 0x1802: return portv(s_port_in4);
		case 0x1804: return mathbox_lo_r(&b.mb);
		case 0x1806: return mathbox_hi_r(&b.mb);
		}
		if (a >= 0x1810 && a < 0x1820)
			return pokey_r(a & 0x0f);
		if (a >= 0x1820 && a < 0x1860)
			return b.er.data;
		return 0;
	}
	switch (a) {
	case 0x1810: return mathbox_lo_r(&b.mb);
	case 0x1818: return mathbox_hi_r(&b.mb);
	}
	if (a >= 0x1820 && a < 0x1830)
		return pokey_r(a & 0x0f);
	if (s_m == M_BRADLEY)
		switch (a) {
		case 0x1808: return portv(s_port_1808);
		case 0x1809: return portv(s_port_1809);
		case 0x180a: return b.analog_data;
		}
	return 0;
}

static uint32_t s_iotrace;   // (RBX_VEC_IOTRACE=n: the I/O reads and writes of the first n frames to stderr)
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	const uint8_t v = cpu_read_(a);
	a &= 0x7fff;
	if (b.frame < s_iotrace && a >= 0x0800 && a < 0x2000)
		fprintf(stderr, "io %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
	return v;
}

static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	a &= 0x7fff;
	if (b.frame < s_iotrace && a >= 0x0800 && a < 0x2000)
		fprintf(stderr, "wr %u %04x %02x %lld %04x\n", b.frame, a, v, (long long)now_cyc(), s_cpu.pc);
	if (a < 0x800) {
		if (a < 0x400 || s_m == M_BRADLEY)
			b.ram[a] = v;
		return;
	}
	if (a >= 0x2000 && a < 0x3000) {
		avgdvg_run(&s_vg, now_cyc() * 8);
		b.vram[a - 0x2000] = v;
		return;
	}
	switch (a) {
	case 0x1200: avgdvg_go(&s_vg, now_cyc() * 8); return;
	case 0x1600: avgdvg_run(&s_vg, now_cyc() * 8); avgdvg_reset_w(&s_vg); return;
	}
	if (a >= 0x1860 && a < 0x1880) {
		mathbox_go_w(&b.mb, a & 0x1f, v);
		return;
	}
	if (s_m == M_REDBARON) {
		if (a == 0x1808) {   // redbaron_joysound_w: the stick's axis on the ALLPOT, the custom sound
			b.input_select = v & 1;
			snd_w(v);
		} else if (a == 0x180c)
			er2055_control_w(&b.er, v);
		else if (a >= 0x1810 && a < 0x1820)
			pokey_w(a & 0x0f, v);
		else if (a >= 0x1820 && a < 0x1860)
			er2055_write(&b.er, ((a - 0x1820) ^ 0x20) & 0x3f, v);
		return;
	}
	if (a >= 0x1820 && a < 0x1830)
		pokey_w(a & 0x0f, v);
	else if (a == 0x1840)
		snd_w(v);
	else if (s_m == M_BRADLEY && a >= 0x1848 && a <= 0x1850) {   // analog_select_w
		const int off = a - 0x1848;
		if (off <= 2)
			b.analog_data = portv(s_port_an[off]);
	}
}

static void bz_frame(void)
{
	rbx_audio.frame_mhz = (uint32_t)((int64_t)CPU_HZ * 1000 / s_frame_cycles);
	const int64_t end = (int64_t)(b.frame + 1) * s_frame_cycles;
	const int64_t out0 = s_pk.out;
	while (b.next_nmi <= end) {
		m6502_run_until(&s_cpu, b.next_nmi);
		if (b.sync < b.next_nmi)
			b.sync = b.next_nmi;   // (the interrupt timer: a sync point)
		if (portv(s_port_in0) & 0x10) {
			m6502_set_nmi(&s_cpu, 1);
			m6502_set_nmi(&s_cpu, 0);
		}
		b.next_nmi += NMI_CYCLES;
	}
	m6502_run_until(&s_cpu, end);
	avgdvg_run(&s_vg, end * 8);
	if (b.sync < end)
		b.sync = end;
	rbx_video_wait_idle();
	memcpy(s_vsnap, s_vg.list, (size_t)s_vg.count * sizeof(rbx_vpoint));
	s_vsnap_n = s_vg.count;
	rbx_video_frame_done();
	// sound: the POKEY's samples through the discrete / custom sound, the latch writes at their samples
	const int n = pokeyq_frame(&s_pk, pk_time(end), s_pmix, s_pmix_cap);
	int done = 0;
	for (int e = 0; e < b.ev_n; e++) {
		int at = (int)(b.ev_t[e] / 28 - out0 / 28);
		at = at < done ? done : at > n ? n : at;
		bz_snd_run(&b.snd, s_pmix + done, s_out + done, at - done);
		done = at;
		bz_snd_write(&b.snd, b.ev_v[e]);
	}
	bz_snd_run(&b.snd, s_pmix + done, s_out + done, n - done);
	b.ev_n = 0;
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_out[i]);
	b.frame++;
	if (s_ramlog) {
		uint32_t h = 0;
		const int nram = s_m == M_BRADLEY ? 0x800 : 0x400;
		for (int a = 0; a < nram; a++)
			h = h * 31 + b.ram[a];
		for (int a = 0; a < 0x1000; a++)
			h = h * 31 + b.vram[a];
		fprintf(s_ramlog, "%u %08x\n", b.frame, h);
		if (b.frame <= 4 || b.frame % 100 == 0) {   // (some frames in full)
			for (int a = 0; a < nram; a++)
				fprintf(s_ramlog, "%02x", b.ram[a]);
			for (int a = 0; a < 0x1000; a++)
				fprintf(s_ramlog, "%02x", b.vram[a]);
			fprintf(s_ramlog, "\n");
		}
	}
}

static void bz_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void bz_reset(void)
{
	rbx_video_wait_idle();
	uint8_t keep[64];
	memcpy(keep, b.er.rom, sizeof(keep));
	memset(&b, 0, offsetof(struct bz_state, state_end));
	memcpy(b.er.rom, keep, sizeof(keep));
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	m6502_reset(&s_cpu);
	avgdvg_reset(&s_vg);
	b.next_nmi = NMI_CYCLES;
	mathbox_reset(&b.mb);
	pokeyq_reset(&s_pk);
	bz_snd_reset(&b.snd, s_m == M_REDBARON, s_pk_hz / 28.0);
	er2055_control_w(&b.er, 0);
	s_vsnap_n = 0;
}

static void bz_exit(void)
{
	rbx_video_wait_idle();
	if (s_bp && s_m == M_REDBARON)
		er2055_save(&b.er, s_nv_path);
	if (s_ramlog) {
		fclose(s_ramlog);
		s_ramlog = NULL;
	}
	avgdvg_exit(&s_vg);
	free(s_vsnap); s_vsnap = NULL;
	pokeyq_exit(&s_pk);
	free(s_pmix); s_pmix = NULL;
	free(s_out); s_out = NULL;
	free(s_bp); s_bp = NULL;
	s_vsnap_n = 0;
}

static int bz_init(const rbx_game *g)
{
	if (!strcmp(g->machine, "bzone"))
		s_m = M_BZONE;
	else if (!strcmp(g->machine, "bradley"))
		s_m = M_BRADLEY;
	else if (!strcmp(g->machine, "redbaron"))
		s_m = M_REDBARON;
	else
		return -1;
	uint32_t rsize = 0, psize = 0;
	s_rom = rbx_region("maincpu", &rsize);
	const uint8_t *prom = rbx_region("avg:prom", &psize);
	if (!s_rom || rsize < 0x8000 || !prom || psize < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(*s_bp));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	if (!s_bp || !s_vsnap)
		goto oom;
	const int rb = s_m == M_REDBARON;
	const int vmaxx = rb ? 520 : 580, vmaxy = 400;
	if (avgdvg_init(&s_vg, VG_AVG_BZONE, prom, vg_read, NULL, 0x2000, 0, vmaxx, 0, vmaxy))
		goto oom;
	s_frame_cycles = NMI_CYCLES * (rb ? 4 : 6);
	s_port_in0 = rbx_port_find("IN0");
	s_port_dsw0 = rbx_port_find("DSW0");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_in3 = rbx_port_find("IN3");
	s_port_in4 = rbx_port_find("IN4");
	s_port_fake[0] = rbx_port_find("FAKE1");
	s_port_fake[1] = rbx_port_find("FAKE2");
	s_port_1808 = rbx_port_find("1808");
	s_port_1809 = rbx_port_find("1809");
	s_port_an[0] = rbx_port_find("AN0");
	s_port_an[1] = rbx_port_find("AN1");
	s_port_an[2] = rbx_port_find("AN2");
	// the picture: the visible area scaled to the Vita's 544 lines (MAME scales by max - min + 1)
	s_vframe.vis_x0 = 0;
	s_vframe.vis_y0 = 0;
	s_vframe.vis_w = vmaxx + 1;
	s_vframe.vis_h = vmaxy + 1;
	s_vframe.bh = 544;
	s_vframe.bw = vmaxx * 544 / vmaxy;
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	s_pk_hz = rb ? 1500000 : CPU_HZ;
	s_pmix_cap = (int)(s_pk_hz / 28 / 30) + 256;
	s_pmix = calloc((size_t)s_pmix_cap, sizeof(int16_t));
	s_out = calloc((size_t)s_pmix_cap, sizeof(int16_t));
	if (!s_pmix || !s_out || pokeyq_init(&s_pk, s_pk_hz))
		goto oom;
	s_pk.chip.allpot_ctx = &s_pk.chip;
	s_pk.chip.allpot_r = allpot;
	if (rbx_audio_setup(pokey_rate(&s_pk.chip)))
		goto oom;
	if (rb)
		er2055_load(&b.er, s_nv_path, sizeof(s_nv_path), g->set, 0xff);   // (no "earom" region: MAME fills 0xff)
	s_iotrace = getenv("RBX_VEC_IOTRACE") ? (uint32_t)atoi(getenv("RBX_VEC_IOTRACE")) : 0;
	if (getenv("RBX_VEC_RAMLOG"))
		s_ramlog = fopen(getenv("RBX_VEC_RAMLOG"), "w");
	bz_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	bz_exit();
	return -1;
}

static int bz_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "bz", &b, (uint32_t)offsetof(struct bz_state, state_end));
	rc |= avgdvg_state(&s_vg, ctx, load);
	rc |= pokeyq_state(&s_pk, ctx, load, "pokey");
	if (!rc && load)
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
	return rc ? -1 : 0;
}

static int bz_save(void *ctx) { return bz_state(ctx, 0); }
static int bz_load(void *ctx) { return bz_state(ctx, 1); }
static int bz_supported(const char *m) { return !strcmp(m, "bzone") || !strcmp(m, "bradley") || !strcmp(m, "redbaron"); }

const rbx_driver rbx_drv_bzone = { "Atari Battlezone", bz_init, bz_exit, bz_reset, bz_frame, bz_save, bz_load,
                                   bz_supported, bz_render, NULL };
