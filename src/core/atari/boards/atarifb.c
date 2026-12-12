/*  Atari Football / 4 Player Football / Baseball / Soccer. Ported from MAME 0.289 src/mame/atari/atarifb.cpp,
    atarifb_m.cpp, atarifb_v.cpp, atarifb_a.cpp (BSD-3-Clause, copyright-holders: Mike Balfour, Patrick Lawrence,
    Brad Oliver; sound: Derrick Renaud).
    A 6502 at 756 kHz; two 3 x 32 text columns at the screen's sides, a 32 x 30 scrolling field and 16 objects
    (Soccer: 8 x 16 objects with a shading mask), 1 bpp graphics in nibble ROMs; IRQ at lines 64, 128, 192, 256 and at
    vblank, acknowledged by a write; trackballs read as 4-bit counters with separate sign bits.
    Sound: MAME's discrete network (atarifb_a.cpp): LFSR crowd noise through a 4-bit DAC and a band-pass op-amp filter,
    a 555 whistle, the hit pulse, an op-amp mixer.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../machine/atdisc.h"

#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 304
#define VIS_Y0 8
#define VIS_H 240
#define LINES 262
#define CLK_LINE 48                // 12.096 MHz / 16 per 384-pixel line
#define FRAME_MHZ 60115            // 6.048 MHz / (384 x 262)
#define SND_RATE 48000

enum { G_FB, G_FB4, G_BASEB, G_SOCCER };
static int s_game;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static uint8_t s_chars[64][8][8];      // gfx1, the text
static uint8_t s_field[64][8][8];      // the field tiles (atarifb: gfx2; soccer: gfx3 + 0x400)
static uint8_t s_spr[64][16][8];       // soccer: gfx2 objects
static uint8_t s_mask[64][16][8];      // soccer: gfx3 object masks
static int s_port_in0, s_port_in1, s_port_extra, s_port_dsw, s_port_tb[8];

static struct fb_state {
	uint8_t ram[0x400];      // 0x200 - 0x25f: text 1, 0x3a0 - 0x3ff: text 2
	uint8_t fram[0x400];     // the field (0x3c0) and the objects (0x40)
	uint8_t scroll, ctrld, out2, vblank;
	uint8_t sign_x[4], sign_y[4];
	uint8_t cx_in0, cy_in0, cx_in0b, cy_in0b, cx_in2, cy_in2, cx_in2b, cy_in2b;
	uint8_t inv;             // abaseb: out1 bit 7 swaps pens 0 and 1
	double snd_frac;
	atd_lfsr lfsr;
	atd_dac_r1 dac;
	atd_opfilt filt;
	atd_555astbl whistle;
	atd_mixer mix;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static m6502_t s_cpu;
typedef struct {
	uint8_t ram[0x400], fram[0x400];
	uint8_t scroll, inv;
} fb_band;
// MAME updates the screen in four bands (its IRQ timer calls update_partial at lines 64, 128 and 192, then vblank);
// each band is drawn with the state at its end
static fb_band (*s_stage)[3];   // bands 0 .. 2 of the frame in progress
static fb_band (*s_snap)[4];

// ---- the discrete sound (atarifb_discrete, abaseb_discrete) ----
static const atd_lfsr_desc s_lfsr_desc = { 16, 0, 0, 14, ATD_XNOR, ATD_OR, ATD_REPLACE, 1, 0, 16 };
#define PAR4 (1.0 / (1.0 / 390e3 + 1.0 / 220e3 + 1.0 / 100e3 + 1.0 / 56e3))
static const atd_dac_r1_desc s_fb_dac = { 4, { 390e3, 220e3, 100e3, 56e3 }, 0, 0, 0, 0.1e-6 };
static const atd_opfilt_desc s_fb_filt = { PAR4, 0, 0, 0, 330e3, 0.01e-6, 0.01e-6, 0, 5, 12, 0 };
static const atd_mixer_desc s_fb_mixer = { ATD_MIX_OP_AMP, { 47e3, 47e3, 220e3 }, { 0.01e-6, 0.01e-6, 0.01e-6 }, 0,
                                           47e3, 0.001e-6, 0.1e-6, 5, 40000 };
static const atd_dac_r1_desc s_bb_dac = { 4, { 390e3, 220e3, 100e3, 56e3 }, 0, 0, 1e3, 0 };
static const atd_opfilt_desc s_bb_filt = { 1.0 / (1.0 / PAR4 + 1.0 / 1e3), 0, 0, 0, 470e3, 0.01e-6, 0.022e-6, 0, 5, 12, 0 };
static const atd_mixer_desc s_bb_mixer = { ATD_MIX_OP_AMP, { 330e3, 220e3, 220e3 }, { 0.01e-6, 0.01e-6, 0.01e-6 }, 0,
                                           47e3, 0.001e-6, 10e-6, 5, 25000 };

static void snd_reset(void)
{
	const double dt = 1.0 / SND_RATE;
	const int bb = s_game == G_BASEB;
	b.lfsr.d = &s_lfsr_desc;
	atd_lfsr_reset(&b.lfsr, 15750.0, 1, 0.5);
	atd_dac_r1_reset(&b.dac, bb ? &s_bb_dac : &s_fb_dac, 3.4, dt);
	atd_opfilt_bp1m_reset(&b.filt, bb ? &s_bb_filt : &s_fb_filt, SND_RATE);
	atd_555astbl_reset(&b.whistle, ATD_555A_CAP, 5, 2.2e3, 2.2e3, 0.1e-6, dt);
	atd_mixer_reset(&b.mix, bb ? &s_bb_mixer : &s_fb_mixer, 3, dt);
}
static int16_t snd_sample(void)
{
	const double dt = 1.0 / SND_RATE;
	const int bb = s_game == G_BASEB;
	const int noise_en = (b.ctrld >> 2) & 1;
	const double noise = atd_lfsr_step(&b.lfsr, dt, noise_en, 1, 0, 0.5, 15750.0);
	const double dac = atd_dac_r1_step(&b.dac, noise != 0 ? (b.out2 & 0x0f) : 0);
	const double crowd = atd_opfilt_bp1m_step(&b.filt, bb ? &s_bb_filt : &s_fb_filt, 1, dac);
	double w = atd_555astbl_step(&b.whistle, dt, b.ctrld & 1) - 0.5;   // (Q10's drop)
	if (!(w > 0))
		w = 0;
	const double in[3] = { (b.ctrld & 2) ? 3.4 : 0, w, crowd };
	double v = atd_mixer_step(&b.mix, bb ? &s_bb_mixer : &s_fb_mixer, !((b.ctrld >> 4) & 1), in);
	v *= bb ? 0.24 : 0.18;
	if (v > 32767) v = 32767;
	if (v < -32768) v = -32768;
	return (int16_t)v;
}

// ---- the 6502 ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t tb(int i) { return s_port_tb[i] >= 0 ? (uint8_t)rbx_port_read(s_port_tb[i]) : 0; }
// one trackball read: IN<y>, IN<x> (port indexes into s_port_tb), its counters and sign bits
static uint8_t tb_read(int py, int px, uint8_t *cx, uint8_t *cy, int sign)
{
	const uint8_t nx = tb(px), ny = tb(py);
	if (nx != *cx) {
		b.sign_x[sign] = (uint8_t)((nx - *cx) & 0x80);
		*cx = nx;
	}
	if (ny != *cy) {
		b.sign_y[sign] = (uint8_t)((ny - *cy) & 0x80);
		*cy = ny;
	}
	return (uint8_t)(((*cy & 0x0f) << 4) | (*cx & 0x0f));
}
static uint8_t in0_r(void)
{
	if (!(b.ctrld & 0x20)) {
		if (s_port_in0 >= 0)
			rbx_port_custom(s_port_in0, 0x40, b.vblank ? 0x40 : 0);
		return (uint8_t)((b.sign_y[1] >> 7) | (b.sign_x[1] >> 6) | (b.sign_y[0] >> 5) | (b.sign_x[0] >> 4) |
		                 portv(s_port_in0));
	}
	return tb_read(0, 1, &b.cx_in0, &b.cy_in0, 0);
}
static uint8_t in2_r(void)
{
	if (!(b.ctrld & 0x20))
		return portv(s_port_in1);
	return tb_read(2, 3, &b.cx_in2, &b.cy_in2, 1);
}
static uint8_t in0_4_r(void)
{
	switch (b.ctrld & 0x60) {
	case 0x00:
		return (uint8_t)((b.sign_x[3] >> 7) | (b.sign_y[3] >> 6) | (b.sign_x[1] >> 5) | (b.sign_y[1] >> 4) |
		                 (b.sign_x[2] >> 3) | (b.sign_y[2] >> 2) | (b.sign_x[0] >> 1) | (b.sign_y[0] >> 0));
	case 0x60: return tb_read(0, 1, &b.cx_in0, &b.cy_in0, 0);
	case 0x40: return tb_read(2, 3, &b.cx_in0b, &b.cy_in0b, 1);
	}
	return 0;
}
static uint8_t in2_4_r(void)
{
	if (!(b.ctrld & 0x40))
		return portv(s_port_in1);
	if ((b.ctrld & 0x60) == 0x60)
		return tb_read(4, 5, &b.cx_in2, &b.cy_in2, 2);
	return tb_read(6, 7, &b.cx_in2b, &b.cy_in2b, 3);   // (0x40)
}
static uint8_t extra_r(void)
{
	if (s_port_extra >= 0)
		rbx_port_custom(s_port_extra, 0x80, b.vblank ? 0x80 : 0);
	return portv(s_port_extra);
}
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (s_game == G_SOCCER) {
		a &= 0x3fff;
		if (a < 0x400) return b.ram[a];
		if (a >= 0x800 && a < 0xc00) return b.fram[a - 0x800];
		if (a >= 0x2000) return s_rom[a];
		switch (a) {
		case 0x1800: return in0_4_r();
		case 0x1801: return extra_r();
		case 0x1802: return in2_4_r();
		case 0x1803: return portv(s_port_dsw);
		}
		return 0;
	}
	a &= 0x7fff;
	if (a < 0x400) return b.ram[a];
	if (a >= 0x1000 && a < 0x1400) return b.fram[a - 0x1000];
	if (a >= 0x6000) return s_rom[a];
	if (s_game == G_FB4) {
		switch (a) {
		case 0x4000: return in0_4_r();
		case 0x4001: return extra_r();
		case 0x4002: return in2_4_r();
		}
	} else {
		switch (a) {
		case 0x4000: return in0_r();
		case 0x4002: return in2_r();
		}
	}
	return 0;
}
static void out1_w(uint8_t v)
{
	b.ctrld = v;
	if (s_game == G_BASEB)
		b.inv = (uint8_t)((v >> 7) & 1);
}
static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (s_game == G_SOCCER) {
		a &= 0x3fff;
		if (a < 0x400) { b.ram[a] = v; return; }
		if (a >= 0x800 && a < 0xc00) { b.fram[a - 0x800] = v; return; }
		switch (a) {
		case 0x1000: b.scroll = v; break;
		case 0x1001: out1_w(v); break;
		case 0x1002: b.out2 = v; break;
		case 0x1004: m6502_set_irq(&s_cpu, 0); break;
		}
		return;
	}
	a &= 0x7fff;
	if (a < 0x400) { b.ram[a] = v; return; }
	if (a >= 0x1000 && a < 0x1400) { b.fram[a - 0x1000] = v; return; }
	switch (a) {
	case 0x2000: b.scroll = v; break;
	case 0x2001: out1_w(v); break;
	case 0x2002: b.out2 = v; break;
	case 0x3000: m6502_set_irq(&s_cpu, 0); break;
	}
}

// ---- the screen ----
static int s_y0, s_y1;   // (the band being drawn, bitmap rows)
static void put_px(int sx, int sy, uint16_t pen)   // (screen coordinates; the objects' clip: x 32 .. 271)
{
	if (sx < 32 || sx > 271 || sy < VIS_Y0 + s_y0 || sy >= VIS_Y0 + s_y1)
		return;
	rbx_video.bitmap[(sy - VIS_Y0) * rbx_video.pitch + sx] = pen;
}
static void render_band(const fb_band *bd, int y0, int y1)
{
	const uint8_t *ram = bd->ram, *fr = bd->fram;
	const int xoff = s_game == G_BASEB ? -8 : 0;
	const int scroll_x = -(int)bd->scroll + 32 + xoff;
	s_y0 = y0;
	s_y1 = y1;
	for (int y = y0; y < y1; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = 1;
		// the text columns: tilemaps of 3 x 32 (column-major), at x 0 (text 2) and 280 (text 1)
		for (int side = 0; side < 2; side++) {
			const uint8_t *vr = ram + (side ? 0x3a0 : 0x200);
			const int x0 = side ? 0 : 280;
			for (int col = 0; col < 3; col++) {
				const uint8_t t = vr[col * 32 + (y >> 3)];
				const int code = (t & 0x80) ? 0 : (t & 0x3f), flip = t & 0x40;
				const int ty = flip ? 7 - (y & 7) : (y & 7);
				for (int px = 0; px < 8; px++)
					d[x0 + col * 8 + px] = s_chars[code][ty][flip ? 7 - px : px];
			}
		}
		// the field, scrolled, clipped to x 32 .. 271
		const int fy = y % 240;
		for (int x = 32; x < 272; x++) {
			const int fx = (x - scroll_x) & 255;
			const uint8_t t = fr[(fy >> 3) * 32 + (fx >> 3)];
			const int tx = (t & 0x40) ? 7 - (fx & 7) : (fx & 7), ty = (t & 0x80) ? 7 - (fy & 7) : (fy & 7);
			d[x] = (uint16_t)(2 + s_field[t & 0x3f][ty][tx]);
		}
	}
	for (int obj = 0; obj < 16; obj++) {
		const int code = fr[0x3c0 + obj * 2] & 0x3f, flipx = fr[0x3c0 + obj * 2] & 0x40, flipy = fr[0x3c0 + obj * 2] & 0x80;
		const int sx = fr[0x3c0 + obj * 2 + 0x20] + 8 * 3;
		if (s_game != G_SOCCER) {
			const int sy = 256 - fr[0x3c0 + obj * 2 + 1];
			for (int py = 0; py < 8; py++)
				for (int px = 0; px < 8; px++)
					if (s_field[code][flipy ? 7 - py : py][flipx ? 7 - px : px])
						put_px(sx + px, sy + py, 5);
		} else {
			const int sy = 256 - fr[0x3c0 + obj * 2 + 1] - 8;
			const int shade = fr[0x3c0 + obj * 2 + 1 + 0x20];
			const int mc = (shade & 7) % 3, sc = (shade >> 3) & 1;
			for (int py = 0; py < 16; py++)
				for (int px = 0; px < 8; px++)
					if (s_mask[code][flipy ? 15 - py : py][flipx ? 7 - px : px])
						put_px(sx + px, sy + py, (uint16_t)(8 + mc * 2 + 1));
			for (int py = 0; py < 16; py++)
				for (int px = 0; px < 8; px++)
					if (s_spr[code][flipy ? 15 - py : py][flipx ? 7 - px : px])
						put_px(sx + px, sy + py, (uint16_t)(4 + sc * 2 + 1));
		}
	}
}
static void fb_render(void)
{
	static const uint32_t pal[14] = { 0xffffff, 0x000000, 0x404040, 0xc0c0c0, 0x404040, 0xffffff, 0x404040,
	                                  0x000000, 0x404040, 0x808080, 0x404040, 0x000000, 0x404040, 0xffffff };
	for (int i = 0; i < 14; i++)
		rbx_video.palette[i] = pal[i];
	if ((*s_snap)[3].inv) {
		rbx_video.palette[0] = 0x000000;
		rbx_video.palette[1] = 0xffffff;
	}
	for (int band = 0; band < 4; band++)   // (screen lines 8 .. 63, 64 .. 127, 128 .. 191, 192 .. 247)
		render_band(&(*s_snap)[band], band ? band * 64 - VIS_Y0 : 0, band < 3 ? (band + 1) * 64 - VIS_Y0 : VIS_H);
}
static void band_save(fb_band *bd)
{
	memcpy(bd->ram, b.ram, sizeof(b.ram));
	memcpy(bd->fram, b.fram, sizeof(b.fram));
	bd->scroll = b.scroll;
	bd->inv = b.inv;
}

// ---- the frame ----
static void fb_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int64_t target = s_cpu.cycles;
	const double spl = (double)SND_RATE * 384 / 6048000.0;
	// as MAME's screen, a frame runs from vblank's start (line 248, where the machine starts) to the next
	for (int i = 0; i < LINES; i++) {
		const int line = (VIS_Y0 + VIS_H + i) % LINES;
		b.vblank = (uint8_t)(line < VIS_Y0 || line >= VIS_Y0 + VIS_H);
		if (line == 64 || line == 128 || line == 192)
			band_save(&(*s_stage)[line / 64 - 1]);
		if (line && (line & 63) == 0)   // (the 32V timer at 64, 128, 192, 256)
			m6502_set_irq(&s_cpu, 1);
		target += CLK_LINE;
		m6502_run_until(&s_cpu, target);
		b.snd_frac += spl;
		while (b.snd_frac >= 1.0) {
			b.snd_frac -= 1.0;
			rbx_audio_put(snd_sample());
		}
	}
	rbx_video_wait_idle();   // (vblank's start: the last band, the frame shown, the vblank IRQ)
	memcpy(*s_snap, *s_stage, sizeof(*s_stage));
	band_save(&(*s_snap)[3]);
	rbx_video_frame_done();
	m6502_set_irq(&s_cpu, 1);
}

static void fb_reset(void)
{
	memset(&b, 0, offsetof(struct fb_state, state_end));
	snd_reset();
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	m6502_reset(&s_cpu);
}

static void fb_exit(void)
{
	free(s_snap);
	free(s_stage);
	s_stage = NULL;
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static void nib_merge(const char *name)   // ROM_LOAD_NIB_HIGH / LOW: the nibbles into the region
{
	uint32_t n = 0, ls = 0, hs = 0;
	uint8_t *d = rbx_region(name, &n);
	char t[32];
	snprintf(t, sizeof(t), "%s:nib_low", name);
	const uint8_t *lo = rbx_region_opt(t, &ls);
	snprintf(t, sizeof(t), "%s:nib_high", name);
	const uint8_t *hi = rbx_region_opt(t, &hs);
	if (!d)
		return;
	for (uint32_t i = 0; i < n; i++) {
		if (lo && i < ls) d[i] = (uint8_t)((d[i] & 0xf0) | (lo[i] & 0x0f));
		if (hi && i < hs) d[i] = (uint8_t)((d[i] & 0x0f) | (hi[i] << 4));
	}
}

static int fb_init(const rbx_game *g)
{
	s_game = !strcmp(g->machine, "atarifb4") ? G_FB4 : !strcmp(g->machine, "abaseb") ? G_BASEB :
	         !strcmp(g->machine, "soccer") ? G_SOCCER : G_FB;
	nib_merge("maincpu");
	nib_merge("gfx1");
	nib_merge("gfx2");
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint32_t n1 = 0, n2 = 0, n3 = 0;
	const uint8_t *g1 = rbx_region("gfx1", &n1), *g2 = rbx_region("gfx2", &n2);
	const uint8_t *g3 = rbx_region_opt("gfx3", &n3);
	if (!s_rom || s_rom_size < (s_game == G_SOCCER ? 0x4000u : 0x8000u) || !g1 || n1 < 0x400 || !g2 ||
	    (s_game == G_SOCCER ? (n2 < 0x400 || !g3 || n3 < 0x800) : n2 < 0x200)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int c = 0; c < 64; c++)
		for (int y = 0; y < 8; y++) {
			static const int xb[8] = { 15, 14, 13, 12, 7, 6, 5, 4 };   // (charlayout)
			for (int x = 0; x < 8; x++) {
				const int bit = c * 128 + y * 16 + xb[x];
				s_chars[c][y][x] = (uint8_t)((g1[bit >> 3] >> (7 - (bit & 7))) & 1);
			}
			const uint8_t fb = s_game == G_SOCCER ? g3[0x400 + c * 16 + y] : g2[c * 8 + y];
			for (int x = 0; x < 8; x++)
				s_field[c][y][x] = (uint8_t)((fb >> (7 - x)) & 1);
		}
	if (s_game == G_SOCCER)
		for (int c = 0; c < 64; c++)
			for (int y = 0; y < 16; y++)
				for (int x = 0; x < 8; x++) {
					s_spr[c][y][x] = (uint8_t)((g2[c * 16 + y] >> (7 - x)) & 1);
					s_mask[c][y][x] = (uint8_t)((g3[c * 16 + y] >> (7 - x)) & 1);
				}
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_extra = rbx_port_find("EXTRA");
	s_port_dsw = rbx_port_find("DSW1");
	for (int i = 0; i < 8; i++) {
		char t[8];
		snprintf(t, sizeof(t), "IN%d", i + 2);
		s_port_tb[i] = rbx_port_find(t);
	}
	s_bp = (struct fb_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	s_stage = calloc(1, sizeof(*s_stage));
	if (!s_bp || !s_snap || !s_stage || rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 14)) {
		rbx_fail("%s: out of memory", g->set);
		fb_exit();
		return -1;
	}
	fb_reset();
	return 0;
}

static int fb_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "atarifb", &b, (uint32_t)offsetof(struct fb_state, state_end));
	if (!rc && load) {
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
		b.lfsr.d = &s_lfsr_desc;
	}
	return rc ? -1 : 0;
}

static int fb_save(void *ctx) { return fb_state(ctx, 0); }
static int fb_load(void *ctx) { return fb_state(ctx, 1); }
static int fb_supported(const char *machine)
{
	return !strcmp(machine, "atarifb") || !strcmp(machine, "atarifb4") || !strcmp(machine, "abaseb") ||
	       !strcmp(machine, "soccer");
}

const rbx_driver rbx_drv_atarifb = { "Atari Football", fb_init, fb_exit, fb_reset, fb_frame, fb_save, fb_load,
                                     fb_supported, fb_render, NULL };
