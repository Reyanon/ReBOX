/*  Sega System E. Ported from MAME src/mame/sega/segae.cpp (BSD-3-Clause, copyright-holders: David Haywood),
    with the ADC0804 (src/devices/machine/adc0804.cpp, BSD-3-Clause, AJR) and uPD4701 (src/devices/machine/
    upd4701.cpp, BSD-3-Clause, smf) of Hang-On Jr. / Riddle of Pythagoras / Megumi Rescue.
    A Z80 at 5.37 MHz (Opa Opa / Fantasy Zone II: MC-8123, Astro Flash: 315-5177), 16 ROM banks at 0x8000; two 315-5124
    VDPs (video/sms_vdp.c) with two 16 KB VRAM banks each (port 0xf7; the Z80 writes them through 0x8000-0xbfff), the
    second's pixels over the first's where it draws one (MAME's y1 bitmap), its interrupt the Z80's; each VDP's PSG.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../machine/segacrpt.h"
#include "../../sound/sn76496.h"
#include "../../machine/mc8123.h"
#include "../video/sms_vdp.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define XTAL 10738635u
#define CPU_CLOCK (XTAL / 2)
#define PSG_CLOCK (XTAL / 3)
#define FRAME_MHZ 59922          // XTAL / 2 / 342 / 262
#define VIS_W 256
#define VIS_H 192
#define ADC_CYCLES 295           // (74 clocks of the 10K / 82 pF RC oscillator)

enum { M_SYSE, M_HANGONJR, M_RIDLEOFP };
enum { E_NONE, E_5177, E_FANTZN2, E_OPAOPA };
enum { P_E0, P_E1, P_E2, P_F2, P_F3, P_IN2, P_IN3, P_PAD1, P_PAD2, P_BUTTONS, P_NPORTS };

// ---- configuration ----
static int s_m, s_enc;
static uint8_t *s_rom, *s_dec;
static uint32_t s_rom_size;
static uint8_t *s_mem;            // 64 KB: the opcodes' space (encrypted sets) with the work RAM at 0xc000
static const uint8_t *s_map[256];
static int s_port[P_NPORTS];
static uint8_t s_cover[P_NPORTS];
static z80 s_z80;
static i8255_t s_ppi;
static sn76496_t s_psg[2];
static smsvdp_t s_vdp[2];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

// ---- state ----
static struct {
	uint8_t vram[2][0x8000];
	uint8_t ram[0x4000];          // (copied to / from s_mem for the save state)
	uint8_t fb[VIS_H * VIS_W];
	uint8_t bank, rombank;
	// ADC0804 (Hang-On Jr.)
	uint8_t port_select, adc_result, adc_intr, adc_rd, adc_wr, adc_busy;
	uint32_t adc_done;
	uint8_t steer, pedal;
	// uPD4701 (Riddle of Pythagoras, Megumi Rescue)
	uint8_t u_cs, u_xy, u_ul, u_resetx, u_resety, u_switches, u_latchsw;
	uint16_t u_latchx, u_latchy, u_startx, u_starty, u_x, u_y;
	uint32_t frame;
	uint64_t psg_frac;
	uint8_t state_end;
} *t;

static struct {
	uint8_t fb[VIS_H * VIS_W];
} *s_snap;

static int s_hpos;
static unsigned long s_hpos_base;
static int s_irq;   // (the second VDP's /INT, the Z80's IRQ line)

static uint8_t port8(int i)
{
	if (s_port[i] < 0)
		return 0;
	return (uint8_t)(rbx_port_read(s_port[i]) & s_cover[i]);
}
static uint32_t cyc_now(void) { return (uint32_t)s_z80.cyc; }

// ---- banking (bank_write) ----
static void map_rombank(void)
{
	const uint32_t base = 0x10000u + (uint32_t)t->rombank * 0x4000u;
	for (int p = 0; p < 0x40; p++)
		s_map[0x80 + p] = base + 0x4000 <= s_rom_size ? s_rom + base + (uint32_t)p * 256 : NULL;
	if (s_enc == E_OPAOPA && base + 0x4000 <= s_rom_size)
		memcpy(s_mem + 0x8000, s_dec + base, 0x4000);
	else if (s_enc != E_NONE && base + 0x4000 <= s_rom_size)
		memcpy(s_mem + 0x8000, s_rom + base, 0x4000);
}
static void map_vram(void)
{
	s_vdp[0].vram = t->vram[0] + ((t->bank >> 7) & 1) * 0x4000;
	s_vdp[1].vram = t->vram[1] + ((t->bank >> 6) & 1) * 0x4000;
}
static void bank_write(uint8_t d)
{
	t->bank = d;
	map_vram();
	if ((d & 0x0f) != t->rombank) {
		t->rombank = d & 0x0f;
		map_rombank();
	}
}
static uint8_t *vram_write_ptr(void)   // (membank "vram_write", entry bank >> 5)
{
	const int i = t->bank >> 5;
	if (i & 1)
		return t->vram[0] + ((i & 4) ? 0 : 0x4000);
	return t->vram[1] + ((i & 2) ? 0 : 0x4000);
}

// ---- ADC0804 (bit-banged RD) ----
static void adc_update(void)
{
	if (t->adc_busy && (int32_t)(cyc_now() - t->adc_done) >= 0) {
		t->adc_busy = 0;
		t->adc_result = (t->port_select & 1) ? t->pedal : t->steer;   // hangonjr_analog_read
		if (!t->adc_rd && !t->adc_wr)
			t->adc_intr = 1;
	}
}
static void adc_start(void)
{
	if (!t->adc_busy) {
		t->adc_busy = 1;
		t->adc_done = cyc_now() + ADC_CYCLES;
	}
}

// ---- uPD4701 ----
static void u_cs_w(int s)
{
	if (t->u_cs != s) {
		t->u_cs = (uint8_t)s;
		if (!s) {
			t->u_latchx = (uint16_t)((t->u_x - t->u_startx) & 0xfff);
			t->u_latchy = (uint16_t)((t->u_y - t->u_starty) & 0xfff);
			t->u_latchsw = t->u_switches;
			if (t->u_switches)
				t->u_latchsw |= 8;
		}
	}
}
static void u_resetx_w(int s) { if (t->u_resetx != s) { t->u_resetx = (uint8_t)s; if (s) t->u_startx = t->u_x; } }
static void u_resety_w(int s) { if (t->u_resety != s) { t->u_resety = (uint8_t)s; if (s) t->u_starty = t->u_y; } }
static uint8_t u_d_r(void)
{
	if (t->u_cs)
		return 0;
	uint16_t d = t->u_xy ? t->u_latchy : t->u_latchx;
	d |= (uint16_t)(t->u_latchsw << 12);
	return t->u_ul ? (uint8_t)(d >> 8) : (uint8_t)d;
}
static void u_switch(uint8_t mask, int state)
{
	if (!state && !(t->u_switches & mask))
		t->u_switches |= mask;
	else if (state && (t->u_switches & mask))
		t->u_switches &= (uint8_t)~mask;
}

// ---- the 8255 ----
static uint8_t ppi_pa(void *u)
{
	(void)u;
	if (s_m == M_HANGONJR) {
		adc_update();
		return t->adc_rd ? t->adc_result : 0xff;   // (RD_BITBANGED: open bus while RD is high)
	}
	if (s_m == M_RIDLEOFP)
		return u_d_r();
	return 0;
}
static uint8_t ppi_pc(void *u)
{
	(void)u;
	if (s_m == M_HANGONJR) {
		adc_update();
		return (uint8_t)((t->adc_intr ? 0 : 1) << 4);   // (intr_r, active low)
	}
	return 0;
}
static void ppi_out_pc(void *u, uint8_t d)
{
	(void)u;
	if (s_m == M_HANGONJR) {
		adc_update();
		t->port_select = d;
		const int rd = (d >> 2) & 1, wr = (d >> 3) & 1;
		if (!rd && !t->adc_rd) { t->adc_rd = 1; t->adc_intr = 0; }
		else if (rd && t->adc_rd) t->adc_rd = 0;
		if (!wr && !t->adc_wr) { t->adc_wr = 1; t->adc_intr = 0; }
		else if (wr && t->adc_wr) { t->adc_wr = 0; adc_start(); }
	} else if (s_m == M_RIDLEOFP) {
		u_cs_w((d >> 4) & 1);
		t->u_xy = (d >> 3) & 1;
		t->u_ul = (d >> 2) & 1;
		u_resetx_w((d >> 1) & 1);
		u_resety_w(d & 1);
	}
}

// ---- the Z80 ----
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	(void)a;
	return 0xff;   // (every page is mapped)
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000)
		s_mem[a] = v;
	else if (a >= 0x8000)
		vram_write_ptr()[a & 0x3fff] = v;
}
static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	for (int i = 0; i < 2; i++)
		s_vdp[i].hpos = s_hpos + (int)(s_z80.cyc - s_hpos_base);
	switch (p) {
	case 0x7e: return smsvdp_vcount(&s_vdp[0]);
	case 0xba: return smsvdp_data_r(&s_vdp[0]);
	case 0xbb: return smsvdp_ctrl_r(&s_vdp[0]);
	case 0xbe: return smsvdp_data_r(&s_vdp[1]);
	case 0xbf: {
		const uint8_t r = smsvdp_ctrl_r(&s_vdp[1]);
		s_irq = smsvdp_int(&s_vdp[1]);
		return r;
	}
	case 0xe0: return port8(P_E0);
	case 0xe1: return port8(P_E1);
	case 0xe2: return port8(P_E2);
	case 0xf2: return port8(P_F2);
	case 0xf3: return port8(P_F3);
	case 0xf8: case 0xf9: case 0xfa: case 0xfb: return i8255_read(&s_ppi, p & 3);
	}
	return 0xff;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	for (int i = 0; i < 2; i++)
		s_vdp[i].hpos = s_hpos + (int)(s_z80.cyc - s_hpos_base);
	switch (p) {
	case 0x7b: sn76496_write(&s_psg[0], v); break;
	case 0x7e: case 0x7f: sn76496_write(&s_psg[1], v); break;
	case 0xba: smsvdp_data_w(&s_vdp[0], v); break;
	case 0xbb: smsvdp_ctrl_w(&s_vdp[0], v); break;
	case 0xbe: smsvdp_data_w(&s_vdp[1], v); break;
	case 0xbf: smsvdp_ctrl_w(&s_vdp[1], v); s_irq = smsvdp_int(&s_vdp[1]); break;
	case 0xf7: bank_write(v); break;
	case 0xf8: case 0xf9: case 0xfa: case 0xfb: i8255_write(&s_ppi, p & 3, v); break;
	}
}

// ---- video ----
static void se_render(void)
{
	static const uint8_t level[4] = { 0, 78, 160, 238 }, blue[4] = { 0, 98, 160, 238 };   // sega315_5124_palette
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < 64; i++)
		pal[i] = (uint32_t)level[i & 3] << 16 | (uint32_t)level[(i >> 2) & 3] << 8 | blue[(i >> 4) & 3];
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *s = s_snap->fb + y * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[x];
	}
}

static void draw_line(void)
{
	uint8_t c1[256], y1a[256], c2[256], y1b[256];
	const int r1 = smsvdp_draw(&s_vdp[0], c1, y1a);
	const int r2 = smsvdp_draw(&s_vdp[1], c2, y1b);
	const int line = s_vdp[1].vpos - SMSVDP_ACTIVE_START;
	if (!r1 || !r2 || line < 0 || line >= VIS_H)
		return;
	uint8_t *d = t->fb + line * VIS_W;
	for (int x = 0; x < VIS_W; x++)   // (screen_update: the second VDP where its y1 is set)
		d[x] = y1b[x] ? c2[x] : c1[x];
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fb, t->fb, sizeof(t->fb));
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = s_map;
	s_z80.op_rom = s_enc != E_NONE ? s_mem : NULL;
	s_z80.int_data = 0xff;
}

static void se_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	memset(s_mem + 0xc000, 0, 0x4000);
	t->steer = 0x80;
	t->u_cs = 1;
	t->rombank = 0xff;
	bank_write(0);
	for (int i = 0; i < 2; i++) {
		smsvdp_reset(&s_vdp[i]);
		sn76496_reset(&s_psg[i]);
	}
	map_vram();
	i8255_reset(&s_ppi);
	z_setup();
	s_mix_n = 0;
}

static void se_exit(void);

static int se_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	s_m = !strcmp(mach, "hangonjr") ? M_HANGONJR : !strcmp(mach, "ridleofp") ? M_RIDLEOFP : M_SYSE;
	s_enc = !strcmp(mach, "systemex_315_5177") ? E_5177 : !strcmp(init, "fantzn2") ? E_FANTZN2 : !strcmp(init, "opaopa") ? E_OPAOPA : E_NONE;
	s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom || s_rom_size < 0x18000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	free(s_mem);
	free(s_dec);
	s_dec = NULL;
	s_mem = (uint8_t *)calloc(1, 0x10000);
	if (!s_mem) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	if (s_enc == E_5177) {
		segacrpt_decode("315-5177", s_rom, s_mem);
	} else if (s_enc == E_FANTZN2 || s_enc == E_OPAOPA) {
		uint32_t ks;
		const uint8_t *key = rbx_region("maincpu:key", &ks);
		if (!key || ks < 0x2000) {
			rbx_fail("%s: ROM regions missing", g->set);
			se_exit();
			return -1;
		}
		if (s_enc == E_FANTZN2)
			mc8123_decode(s_rom, s_mem, 0x8000, key);
		else {
			s_dec = (uint8_t *)malloc(s_rom_size);
			if (!s_dec) {
				rbx_fail("%s: out of memory", g->set);
				se_exit();
				return -1;
			}
			mc8123_decode(s_rom, s_dec, s_rom_size, key);
			memcpy(s_mem, s_dec, 0x8000);
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	for (int i = 0; i < 2; i++) {
		sn76496_init(&s_psg[i], PSG_CLOCK, 0x8000, 0x01, 0x08, 1, 8, 128, 32, 0);   // (SEGAPSG 1.0 in the VDP, 0.5)
		sn76496_set_sega(&s_psg[i], 1);
	}
	const uint32_t rate = sn76496_rate(&s_psg[0]);
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_snap || !s_mix || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 64)) {
		rbx_fail("%s: out of memory", g->set);
		se_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	for (int p = 0; p < 0x80; p++)
		s_map[p] = s_rom + p * 256;
	for (int p = 0xc0; p < 0x100; p++)
		s_map[p] = s_mem + p * 256;
	memset(&s_ppi, 0, sizeof(s_ppi));
	s_ppi.in_pa = ppi_pa;
	s_ppi.in_pc = ppi_pc;
	s_ppi.out_pc = ppi_out_pc;
	s_ppi.tri_pa = s_ppi.tri_pc = 0xff;
	s_ppi.tri_pb = 0;
	static const char *const names[P_NPORTS] = { "e0", "e1", "e2", "f2", "f3", "IN2", "IN3", "PAD1", "PAD2", "BUTTONS" };
	for (int i = 0; i < P_NPORTS; i++) {
		s_port[i] = rbx_port_find(names[i]);
		s_cover[i] = 0;
		for (int k = 0; g->ports[k].tag; k++)
			if (!strcmp(g->ports[k].tag, names[i]))
				for (int f = g->ports[k].first; f < g->ports[k].first + g->ports[k].count; f++)
					s_cover[i] |= (uint8_t)g->fields[f].mask;
	}
	se_reset();
	return 0;
}

static void se_exit(void)
{
	rbx_video_wait_idle();
	free(s_mem);
	s_mem = NULL;
	free(s_dec);
	s_dec = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static void run_to(int hpos)
{
	s_hpos_base = s_z80.cyc;
	s_irq = smsvdp_int(&s_vdp[1]);
	const int n = hpos - s_hpos;
	if (n > 0)
		z80_run(&s_z80, s_z80.cyc + (unsigned long)n, &s_irq, 0);
	s_hpos = hpos + (int)(s_z80.cyc - s_hpos_base) - n;   // (the overshoot carried into the next step)
}

static void inputs(void)
{
	if (s_m == M_HANGONJR) {   // IN2 the handle (0x20 - 0xe0), IN3 the accelerator
		const int a = rbx_analog(1, RBX_IPT_PADDLE);
		int st = t->steer;
		if (a)
			st = 0x80 + a * 0x60 / 128;
		else
			st += rbx_analog_dpad(1, RBX_IPT_PADDLE, 4);
		t->steer = (uint8_t)(st < 0x20 ? 0x20 : st > 0xe0 ? 0xe0 : st);
		const int pd = rbx_analog(1, RBX_IPT_PEDAL);
		t->pedal = (rbx_player_input(1) & (RBX_IN_B1 | RBX_IN_PEDAL1)) ? 0xff : (uint8_t)(pd > 0 ? (pd * 2 > 255 ? 255 : pd * 2) : 0);
	} else if (s_m == M_RIDLEOFP) {   // the dials into the uPD4701's counters, the buttons its switches
		for (int p = 0; p < 2; p++) {
			const int d = rbx_dial(p + 1, 40, 1);
			if (!d)
				continue;
			if (p == 0 && !t->u_resetx) t->u_x = (uint16_t)(t->u_x + d);
			if (p == 1 && !t->u_resety) t->u_y = (uint16_t)(t->u_y + d);
		}
		const uint8_t b = port8(P_BUTTONS);
		u_switch(1, b & 1);
		u_switch(2, (b >> 1) & 1);
		u_switch(4, (b >> 2) & 1);
	}
}

static void se_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	inputs();
	static int32_t a[512], b[512];
	for (int vpos = 0; vpos < SMSVDP_LINES; vpos++) {
		s_hpos -= SMSVDP_WIDTH;   // (the previous line's overshoot)
		if (s_hpos < 0 || s_hpos > 64) s_hpos = 0;
		run_to(2);
		for (int i = 0; i < 2; i++)
			smsvdp_line_start(&s_vdp[i], vpos);
		run_to(SMSVDP_VINT_HPOS);
		for (int i = 0; i < 2; i++)
			smsvdp_vint(&s_vdp[i]);
		run_to(SMSVDP_HINT_HPOS);
		for (int i = 0; i < 2; i++)
			smsvdp_hint(&s_vdp[i]);
		run_to(SMSVDP_DRAW_HPOS);
		draw_line();
		if (vpos == SMSVDP_ACTIVE_START + VIS_H)
			vblank_capture();
		run_to(SMSVDP_WIDTH);
		for (int i = 0; i < 2; i++)
			smsvdp_line_end(&s_vdp[i]);
		// the PSGs
		const uint32_t pc = (uint32_t)rbx_line_cycles(&t->psg_frac, PSG_CLOCK, FRAME_MHZ, SMSVDP_LINES);
		memset(a, 0, 64 * sizeof(int32_t));   // (a line gives 3 or 4 samples)
		memset(b, 0, 64 * sizeof(int32_t));
		const int n = sn76496_render(&s_psg[0], pc, a, 64);
		sn76496_render(&s_psg[1], pc, b, 64);
		for (int i = 0; i < n && s_mix_n < s_mix_cap; i++)
			s_mix[s_mix_n++] = a[i] + b[i];
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
	t->frame++;
}

static int se_state(void *ctx, int load)
{
	if (!load)
		memcpy(t->ram, s_mem + 0xc000, 0x4000);
	int rc = rbx_state_io(ctx, "se", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	z80 c = s_z80;
	rc |= rbx_state_io(ctx, "se_z80", &c, sizeof(c));
	for (int i = 0; i < 2; i++) {
		rc |= rbx_state_io(ctx, i ? "se_vdp1" : "se_vdp0", (uint8_t *)&s_vdp[i] + SMSVDP_STATE_OFFSET, (uint32_t)SMSVDP_STATE_SIZE);
		rc |= rbx_state_io(ctx, i ? "se_psg1" : "se_psg0", &s_psg[i], (uint32_t)sn76496_state_size());
	}
	rc |= rbx_state_io(ctx, "se_ppi", (uint8_t *)&s_ppi + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	rc |= rbx_state_io(ctx, "se_hpos", &s_hpos, sizeof(s_hpos));
	if (!rc && load) {
		s_z80 = c;
		s_z80.read_byte = z_read;
		s_z80.write_byte = z_write;
		s_z80.port_in = z_in;
		s_z80.port_out = z_out;
		s_z80.userdata = NULL;
		s_z80.read_map = s_map;
		s_z80.op_rom = s_enc != E_NONE ? s_mem : NULL;
		memcpy(s_mem + 0xc000, t->ram, 0x4000);
		map_rombank();
		map_vram();
	}
	return rc ? -1 : 0;
}

static int se_save(void *ctx) { return se_state(ctx, 0); }
static int se_load(void *ctx) { return se_state(ctx, 1); }
static int se_supported(const char *machine)
{
	static const char *const ok[] = { "systeme", "hangonjr", "ridleofp", "systemex", "systemex_315_5177", "systemeb" };
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_segae = { "Sega System E", se_init, se_exit, se_reset, se_frame, se_save, se_load, se_supported,
                                   se_render, NULL };
