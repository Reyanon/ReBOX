/*  Amstar Phoenix hardware (Phoenix and its bootlegs, Pleiads, Capitol, Survival / Germ Wars). Ported from MAME 0.289
    src/mame/phoenix/phoenix.cpp, phoenix_v.cpp, phoenix.h (BSD-3-Clause, copyright-holders: Richard Davies), the
    palette's compute_res_net from src/emu/video/resnet.cpp and normalize_range from src/lib/util/palette.cpp
    (BSD-3-Clause, copyright-holders: Couriersud, Aaron Giles).
    An 8085A at 2.75 MHz (the Z80 bootlegs: a Z80 at the same rate) with no interrupts: the game polls vblank. Two
    pages of 4 KB video RAM (also the work RAM) holding a scrolling background and a foreground of 8x8 tiles, 2 bpp;
    the colours from two 4-bit PROMs (or one 8-bit). Sound: the MM6221AA / TMS3615 melody chip and the custom circuits
    (phoenix_a.c); Survival: an AY-3-8910 and an input-mangling protection read back through the AY and the 8085's SID.
    Not done: Pleiads's Epson melody IC (not in MAME either), the cocktail rows 26-31 that MAME's tilemap never
    refreshes on a write.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/i8080/i8080.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"
#include "phoenix_a.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_H 208               // (VBSTART)
#define LINES 256               // (VTOTAL)
#define LINE_CYC 176            // (2.75 MHz / (5.5 MHz / 352))
#define FPS_MHZ 61035           // (5.5 MHz / 352 / 256)

enum { M_PHOENIX, M_PLEIADS, M_SURVIVAL, M_CONDOR };
static int s_mach, s_coindsw, s_prot_field;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_bg, s_fg;
static uint32_t s_pens[256];
static int s_port_in0, s_port_in1, s_port_dsw0, s_port_dsw1, s_port_cab, s_port_ctrl;
static i8080_t s_cpu;
static z80 s_z80;
static ay8910_t s_ay;
static int32_t s_mix[2048];
static int s_mix_n;

static struct phx_state {
	uint8_t vram[2][0x1000];
	uint8_t page, palette_bank, cocktail, scroll;
	uint8_t prot_question, surv_prot_value, surv_input_latches[2], surv_input_readc;
	int surv_sid_value;
	int line, z80_line;
	uint64_t afrac, zclk, zbase;
	uint8_t state_end;
} b;

static struct { uint8_t vram[0x1000], palette_bank, cocktail, scroll; } *s_snap;

// ---- inputs ----
static uint8_t in0_r(void)
{
	const uint32_t ctrl = rbx_port_read(s_port_ctrl);
	rbx_port_custom(s_port_in0, 0xf0, (b.cocktail ? (ctrl & 0xf0) >> 4 : ctrl & 0x0f) << 4);   // (player_input_r)
	if (s_prot_field) {   // (pleiads_protection_r)
		int bit = 0;
		switch (b.prot_question) {
		case 0x0c: case 0x30: bit = 1; break;
		default: break;
		}
		rbx_port_custom(s_port_in0, 0x08, bit ? 0x08 : 0);
	}
	return (uint8_t)rbx_port_read(s_port_in0);
}

static int vblank_now(void)
{   // (the screen's vblank at the CPU's own time, as MAME's: the frame starts at vblank start)
	long t;
	if (s_mach == M_CONDOR)   // (the Z80 adds an instruction's clocks first; MAME reads in the last M-cycle)
		t = (long)(s_z80.cyc - 3 - (unsigned long)b.zbase);
	else   // (the 8085 takes the instruction's clocks first, as MAME's)
		t = (long)b.line * LINE_CYC + LINE_CYC - s_cpu.s.icount;
	t %= (long)LINES * LINE_CYC;
	if (t < 0) t += (long)LINES * LINE_CYC;
	return t < (long)(LINES - VIS_H) * LINE_CYC;
}

static uint8_t dsw0_r(void)
{
	rbx_port_custom(s_port_dsw0, 0x80, vblank_now() ? 0x80 : 0);
	return (uint8_t)rbx_port_read(s_port_dsw0);
}

#define REMAP_JS(js) ((ret & 0xf) | (((js) & 0xf) << 4))
static uint8_t survival_input_port_0_r(void)
{
	uint8_t ret = (uint8_t)~rbx_port_read(b.cocktail ? s_port_in1 : s_port_in0);
	if (b.surv_input_readc++ == 2) {
		b.surv_input_readc = 0;
		b.surv_prot_value = 0;
		return (uint8_t)~ret;
	}
	// (a value remapping the joystick to 0, 2 or 4 clears bit 0 of the AY's port B; the others set it)
	b.surv_prot_value = 0xff;
	b.surv_sid_value = 0;
	switch ((ret >> 4) & 0xf) {
	case 0: ret = (uint8_t)REMAP_JS(7); break;
	case 1: ret = (uint8_t)REMAP_JS(8); break;
	case 2: b.surv_sid_value = 0x80; b.surv_prot_value = 0xfe; ret = (uint8_t)REMAP_JS(2); break;
	case 3: b.surv_sid_value = 0x80; ret = (uint8_t)REMAP_JS(0xa); break;
	case 4: b.surv_sid_value = 0x80; b.surv_prot_value = 0xfe; ret = (uint8_t)REMAP_JS(4); break;
	case 5: b.surv_sid_value = 0x80; ret = (uint8_t)REMAP_JS(0xc); break;
	case 8: ret = (uint8_t)REMAP_JS(1); break;
	case 0xa: b.surv_sid_value = 0x80; ret = (uint8_t)REMAP_JS(3); break;
	case 0xc: b.surv_sid_value = 0x80; ret = (uint8_t)REMAP_JS(5); break;
	default: break;
	}
	b.surv_input_latches[0] = b.surv_input_latches[1];
	b.surv_input_latches[1] = (uint8_t)~ret;
	return b.surv_input_latches[0];
}

// ---- memory ----
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x5000)
		return b.vram[b.page][a & 0xfff];
	if (a == 0x5000 && s_coindsw)
		return (uint8_t)rbx_port_read(s_port_dsw1);
	if (s_mach == M_SURVIVAL && a >= 0x6900 && a < 0x6a00)
		return ay8910_data_r(&s_ay);
	if (a >= 0x7000 && a < 0x7400)
		return s_mach == M_SURVIVAL ? survival_input_port_0_r() : in0_r();
	if (a >= 0x7800 && a < 0x7c00)
		return dsw0_r();
	return 0;
}

static void videoreg_w(uint8_t data)
{
	if (b.page != (data & 1)) {
		b.page = data & 1;
		b.cocktail = b.page && (rbx_port_read(s_port_cab) & 1);
	}
	if (s_mach == M_PLEIADS) {   // (four palettes a level; the protection's question; two bits to the sound)
		b.palette_bank = (data >> 1) & 3;
		b.prot_question = data & 0xfc;
		phx_snd_control_c_w(data);
	} else
		b.palette_bank = (data >> 1) & 1;
}

static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x4000)
		return;
	if (a < 0x5000) {
		b.vram[b.page][a & 0xfff] = v;
		return;
	}
	if (a < 0x5400) { videoreg_w(v); return; }
	if (a >= 0x5800 && a < 0x5c00) { b.scroll = v; return; }
	if (s_mach == M_SURVIVAL) {
		if (a >= 0x6800 && a < 0x6900)
			ay8910_address_w(&s_ay, v);
		else if (a >= 0x6900 && a < 0x6a00)
			ay8910_data_w(&s_ay, v);
		return;
	}
	if (a >= 0x6000 && a < 0x6400)
		phx_snd_control_a_w(v);
	else if (a >= 0x6800 && a < 0x6c00)
		phx_snd_control_b_w(v);
}

static uint8_t cpu_r(void *u, uint16_t a) { return mem_r(u, a); }
static void cpu_w(void *u, uint16_t a, uint8_t v) { mem_w(u, a, v); }
static uint8_t cpu_in(void *u, uint8_t p) { (void)u; (void)p; return 0; }
static void cpu_out(void *u, uint8_t p, uint8_t v) { (void)u; (void)p; (void)v; }
static int cpu_sid(void *u) { (void)u; return b.surv_sid_value ? 1 : 0; }
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }
static uint8_t ay_pb(void *u) { (void)u; return b.surv_prot_value; }

// ---- video ----
static void phx_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fl = s_snap->cocktail;
	const uint8_t *vr = s_snap->vram;
	const int bank = s_snap->palette_bank << 4;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *row = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			int bx, by, fx, fy;
			if (!fl) {
				bx = (x + s_snap->scroll) & 255; by = y;
				fx = x; fy = y;
			} else {   // (the flipped tilemaps: the scroll negated, the map mirrored)
				bx = 255 - ((x - s_snap->scroll) & 255); by = 255 - y;
				fx = 255 - x; fy = 255 - y;
			}
			const uint8_t fc = vr[(fy >> 3) * 32 + (fx >> 3)];
			const uint8_t fp = s_fg.pix[(size_t)fc * 64 + (fy & 7) * 8 + (fx & 7)];
			if (fp) {
				row[x] = (uint16_t)((((fc >> 5) | 8 | bank) << 2) | fp);
				continue;
			}
			const uint8_t bc = vr[0x800 + (by >> 3) * 32 + (bx >> 3)];
			const uint8_t bp = s_bg.pix[(size_t)bc * 64 + (by & 7) * 8 + (bx & 7)];
			row[x] = (uint16_t)((((bc >> 5) | bank) << 2) | bp);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram[b.page], 0x1000);
	s_snap->palette_bank = b.palette_bank;
	s_snap->cocktail = b.cocktail;
	s_snap->scroll = b.scroll;
	rbx_video_frame_done();
}

// ---- frame ----
static void phx_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	// a frame from vblank start to the next (MAME's screen starts at vblank: its first is a whole frame after power on)
	b.zbase = b.zclk;
	for (int line = 0; line < LINES; line++) {
		b.line = line;
		if (s_mach == M_CONDOR) {
			b.zclk += LINE_CYC;   // (the line's end: the overshoot carried)
			if ((long)(s_z80.cyc - (unsigned long)b.zclk) < 0)
				z80_run(&s_z80, (unsigned long)b.zclk, &b.z80_line, 0);
		} else
			i8080_run(&s_cpu, LINE_CYC);
		if (s_mach == M_SURVIVAL) {
			const uint32_t c = (uint32_t)rbx_line_cycles(&b.afrac, 2750000, FPS_MHZ, LINES);
			s_mix_n += ay8910_render(&s_ay, c, s_mix + s_mix_n, 2048 - s_mix_n);
		} else {
			const int n = rbx_line_cycles(&b.afrac, PHX_SND_RATE, FPS_MHZ, LINES);
			if (s_mix_n + n <= 2048) {
				phx_snd_render(s_mix + s_mix_n, n);
				s_mix_n += n;
			}
		}
	}
	vblank_capture();
	for (int i = 0; i < s_mix_n; i++) {
		const int32_t v = s_mix[i];
		rbx_audio_put(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
	}
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_setup(void)
{
	if (s_mach == M_CONDOR) {
		z80_init(&s_z80);
		s_z80.read_byte = mem_r;
		s_z80.write_byte = mem_w;
		s_z80.port_in = z_in;
		s_z80.port_out = z_out;
		s_z80.int_data = 0xff;
	} else {
		memset(&s_cpu, 0, sizeof(s_cpu));
		s_cpu.read = cpu_r;
		s_cpu.write = cpu_w;
		s_cpu.in = cpu_in;
		s_cpu.out = cpu_out;
		s_cpu.sid = s_mach == M_SURVIVAL ? cpu_sid : NULL;
		i8080_init(&s_cpu, 1);
		i8080_reset(&s_cpu);
	}
}

static void phx_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct phx_state, state_end));
	cpu_setup();
	if (s_mach == M_SURVIVAL)
		ay8910_reset(&s_ay);
	else
		phx_snd_reset();
	memset(s_mix, 0, sizeof(s_mix));
	s_mix_n = 0;
}

static int phx_supported(const char *m)
{
	return !strcmp(m, "phoenix") || !strcmp(m, "pleiads") || !strcmp(m, "survival") || !strncmp(m, "condor", 6);
}

static void phx_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_bg);
	rbx_gfx_free(&s_fg);
	free(s_snap);
	s_snap = NULL;
}

// compute_res_net: RES_NET_VCC_5V | RES_NET_VBIAS_5V | RES_NET_VIN_OPEN_COL, no amplifier, 2 inputs (r0, 1 ohm),
// rBias 100, rGnd 270
static int res_net(int inputs, double r0)
{
	const double r[2] = { r0, 1 };
	double rtotal = 0, v = 0;
	for (int i = 0; i < 2; i++)
		if (!((inputs >> i) & 1)) {
			rtotal += 1.0 / r[i];
			v += 0.05 / r[i];   // (TTL_VOL)
		}
	rtotal += 1.0 / 100;
	v += 5.0 / 100;
	rtotal += 1.0 / 270;
	rtotal = 1.0 / rtotal;   // (high inputs: open collector, no current)
	v *= rtotal;
	if (v < 0) v = 0;
	return (int)(v * 255 / 5.0 + 0.4);
}

static inline int clamp255(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

static void make_palette(const uint8_t *prom)
{
	const double r0 = s_mach == M_SURVIVAL ? 180 : 270;
	int rgb[256][3];
	for (int i = 0; i < 256; i++) {   // (compute_res_net_all over the PROM pair)
		const int t0 = (prom[i] & 1) | ((prom[i + 256] << 1) & 2);
		const int t1 = ((prom[i] >> 2) & 1) | ((prom[i + 256] >> 1) & 2);
		const int t2 = ((prom[i] >> 1) & 1) | (prom[i + 256] & 2);
		rgb[i][0] = res_net(t0, r0);
		rgb[i][1] = res_net(t1, r0);
		rgb[i][2] = res_net(t2, r0);
	}
	int pr[256], pg[256], pb[256];
	for (int i = 0; i < 256; i++) {
		int col;
		if (s_mach == M_PLEIADS)   // bitswap<8>(i, 7,6,5,1,0,4,3,2)
			col = (i & 0xe0) | ((i & 3) << 3) | ((i >> 2) & 7);
		else   // bitswap<7>(i, 6,5,1,0,4,3,2)
			col = (i & 0x60) | ((i & 3) << 3) | ((i >> 2) & 7);
		pr[i] = rgb[col][0];
		pg[i] = rgb[col][1];
		pb[i] = rgb[col][2];
	}
	int32_t ymin = 1000 * 255, ymax = 0;   // (normalize_range(0, 255))
	for (int i = 0; i < 256; i++) {
		const int32_t y = 299 * pr[i] + 587 * pg[i] + 114 * pb[i];
		if (y < ymin) ymin = y;
		if (y > ymax) ymax = y;
	}
	const int32_t tmin = 0, tmax = 255;
	for (int i = 0; i < 256; i++) {
		const int32_t y = 299 * pr[i] + 587 * pg[i] + 114 * pb[i];
		const int32_t uu = (pb[i] - y / 1000) * 492 / 1000, vv = (pr[i] - y / 1000) * 877 / 1000;
		const int32_t target = ymax > ymin ? tmin + ((y - ymin) * (tmax - tmin + 1)) / (ymax - ymin) : tmin;
		const int r = clamp255(target + 1140 * vv / 1000), g = clamp255(target - 395 * uu / 1000 - 581 * vv / 1000);
		const int bl = clamp255(target + 2032 * uu / 1000);
		s_pens[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
}

static int decode(rbx_gfx *g, const uint8_t *rom)
{
	static const uint32_t planes[2] = { 256 * 8 * 8, 0 };
	static const uint32_t xo[8] = { 7, 6, 5, 4, 3, 2, 1, 0 };
	static const uint32_t yo[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	const rbx_gfx_layout l = { 8, 8, 2, planes, xo, yo, 64 };
	return rbx_gfx_decode(g, &l, rom, 0x800);
}

static int phx_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_mach = !strcmp(m, "pleiads") ? M_PLEIADS : !strcmp(m, "survival") ? M_SURVIVAL :
	         !strncmp(m, "condor", 6) ? M_CONDOR : M_PHOENIX;
	s_coindsw = strstr(m, "coindsw") != NULL;
	uint32_t bs = 0, fs = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *bg = rbx_region("bgtiles", &bs), *fg = rbx_region("fgtiles", &fs);
	uint8_t *prom = rbx_region("proms", &ps);
	if (!s_rom || !bg || bs < 0x1000 || !fg || fs < 0x1000 || !prom || ps < 0x200) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// (MAME's palette is made at device start, before the driver init: init_oneprom's PROM layout comes too late for it)
	make_palette(prom);
	if (strstr(m, "oneprom")) {   // init_oneprom: the 8-bit PROM in the layout of the two 4-bit ones
		for (int i = 0; i < 0x100; i++) {
			prom[i] = (uint8_t)((prom[i + 0x100] & 0xf0) >> 4);
			prom[i + 0x100] &= 0x0f;
		}
	}
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw0 = rbx_port_find("DSW0");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_cab = rbx_port_find("CAB");
	s_port_ctrl = rbx_port_find("CTRL");
	s_prot_field = 0;   // (Pleiads's protection bit: IN0 bit 3 a custom field)
	for (const rbx_ipt_port *p = g->ports; p && p->tag; p++)
		if (!strcmp(p->tag, "IN0"))
			for (int i = 0; i < p->count; i++)
				if (g->fields[p->first + i].mask == 0x08 && g->fields[p->first + i].type == RBX_IPT_CUSTOM)
					s_prot_field = 1;
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || decode(&s_bg, bg) || decode(&s_fg, fg)) {
		rbx_fail("%s: out of memory", g->set);
		phx_exit();
		return -1;
	}
	uint32_t rate;
	if (s_mach == M_SURVIVAL) {
		ay8910_init(&s_ay, AY8910_TYPE_AY8910, 2750000, AY8910_LEGACY_OUTPUT, 128, 7, 0);   // (0.50)
		s_ay.port_b_read = ay_pb;
		rate = ay8910_rate(&s_ay);
	} else {
		phx_snd_init(s_mach == M_PLEIADS);
		rate = PHX_SND_RATE;
	}
	if (rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		phx_exit();
		return -1;
	}
	phx_reset();
	return 0;
}

static int phx_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "phoenix", &b, (uint32_t)offsetof(struct phx_state, state_end));
	if (s_mach == M_CONDOR) {
		z80 z = s_z80;
		rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
		if (!rc && load) {
			const z80 keep = s_z80;
			z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
			z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
			s_z80 = z;
		}
	} else
		rc |= rbx_state_io(ctx, "i8085", &s_cpu.s, sizeof(s_cpu.s));
	if (s_mach == M_SURVIVAL)
		rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	else
		rc |= phx_snd_state(ctx, load);
	return rc ? -1 : 0;
}
static int phx_save(void *ctx) { return phx_state(ctx, 0); }
static int phx_load(void *ctx) { return phx_state(ctx, 1); }

const rbx_driver rbx_drv_phoenix = { "Amstar Phoenix", phx_init, phx_exit, phx_reset, phx_frame, phx_save, phx_load,
                                     phx_supported, phx_render, NULL };
