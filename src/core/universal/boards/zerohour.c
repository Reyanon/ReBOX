/*  Universal's Zero Hour and Kaneko's Red Clash (Lady Bug-like hardware).
    Ported from MAME 0.289 src/mame/universal/zerohour.cpp and zerohour_stars.cpp (BSD-3-Clause, copyright-holders:
    inkling, David Haywood (the stars)).
    One Z80 at 4 MHz without a VBLANK interrupt: the left coin asserts the IRQ (cleared by a write to 0x7800), the
    right coin is the NMI. Two LS259s to the sound board: MAME's samples (samples/zerohour.zip / redclash.zip, silent
    without, as MAME), Zero Hour's 1-bit DAC, Red Clash's beeper (a clock at 8 x freq + 32 Hz, 20 % duty, for 100 ms).
    A 32 x 32 tilemap of 8x8 2 bpp characters (the last four columns coloured by row), sprites of 8x8 / 16x16 / 24x24
    in 32 blocks of 8 (a block's list ends at its first zero byte), 32 bullets, the 17-bit LFSR stars of the star
    board (two starfields on alternate frames; the stars of each start state listed once here instead of the 65536
    LFSR steps a frame). 240 x 192 of 312 x 262 at 4.914 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/samples.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 4000000u
#define PIX_HZ 4914000u                   // 9.828 MHz / 2
#define HTOTAL 312
#define LINES 262
#define VBL_LINE 224
#define VIS_X0 8
#define VIS_Y0 32
#define VIS_W 240
#define VIS_H 192
#define FPS_MHZ 60115                     // 4.914 MHz / (312 x 262)
#define LINE_Q ((uint32_t)(((uint64_t)CPU_HZ * HTOTAL << 16) / PIX_HZ))
#define SND_RATE 48000
#define NSAMP 10
#define PEN_BLACK 0x80
#define PEN_WHITE 0x81

static int s_red;                         // (Red Clash: redclash_state)
static uint8_t *s_rom, *s_gfx3;
static rbx_gfx s_chr, s_spr8, s_spr16, s_spr24, s_spr16b[2];
static uint32_t s_pens[0x82];
static int s_in0, s_in1, s_dsw1, s_dsw2, s_coin;
static z80 s_cpu;
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];
static struct { uint16_t i; uint8_t c; } *s_stars[2];   // (the stars of the start states 0 and 0x1fc71)
static int s_nstars[2];

static struct zh_state {
	uint8_t ram[0x800], spr[0x400], vram[0x400];
	uint8_t latch[2];                      // (the two LS259s' outputs)
	int irq;
	uint8_t coin, sound_on, sample_asteroid, gfxbank, background, beep_freq;
	uint8_t st_enable, st_speed, st_count, st_start;   // (the star board: st_start 1 = the state 0x1fc71)
	uint16_t st_offset;
	uint32_t beep_left, beep_period, beep_pos;   // (the beeper: samples left, its period in 1/65536 samples, phase)
	uint32_t smp_pos[NSAMP];
	uint8_t smp_on[NSAMP], smp_id[NSAMP];
	uint64_t snd_frac;
	unsigned long fstart;
	uint64_t tq;
	uint8_t state_end;
} b;

static struct {
	uint8_t spr[0x400], vram[0x400];
	uint8_t flip, gfxbank, background, st_enable, st_start;
	uint16_t st_offset;
} *s_snap;

// ---- the sound ----
static void sample_start(int ch, int id)
{
	b.smp_on[ch] = 1;
	b.smp_id[ch] = (uint8_t)id;
	b.smp_pos[ch] = 0;
}
// the LS259 outputs' callbacks (zerohour::sample_w<N> / redclash::sample_w, beep_trigger_w, sound_enable_w ...)
static void latch_out(int l, int q, int state)
{
	if (l == 1) {
		if (q == 0 || q == 5 || q == 6) {   // star_w<0 .. 2>
			const uint8_t mask = (uint8_t)(1u << (q == 0 ? 0 : q - 4));
			b.st_speed = (uint8_t)((b.st_speed & ~mask) | (state ? mask : 0));
			return;
		}
		if (q == 7)
			return;   // (flip_screen_set: read from the latch)
		if (q == 2) {   // sound_enable_w
			if (!state)
				memset(b.smp_on, 0, sizeof(b.smp_on));
			b.sound_on = (uint8_t)state;
			return;
		}
		if (s_red) {
			if (q == 1)
				b.gfxbank = (uint8_t)state;
			return;
		}
		if (q == 1)
			q = 8;   // (sample_w<8>)
		else if (q == 4)
			q = 9;   // (sample_w<9>)
		else
			return;   // (q 3: the DAC, read from the latch)
	} else if (s_red) {
		if (q == 0 && state && b.sound_on)   // redclash sample_w
			sample_start(0, 0);
		if (q == 4 && state) {   // beep_trigger_w: the 100 ms one-shot, the clock at 8 x freq + 32 Hz
			b.beep_left = SND_RATE / 10;
			const uint32_t f = b.beep_freq != 0xff ? b.beep_freq * 8u + 32u : 0;
			b.beep_period = f ? (uint32_t)(((uint64_t)SND_RATE << 16) / f) : 0;
		}
		return;
	}
	// zerohour sample_w<q>
	int sample = q;
	if (state && q == 1) {
		sample += b.sample_asteroid & 1;
		b.sample_asteroid ^= 1;
	}
	if (q == 2)
		return;
	if (b.sound_on && state)
		sample_start(q, sample);
	else if (q == 8)
		b.smp_on[q] = 0;
}
static void latch_w(int l, uint16_t a, uint8_t v)
{
	const int q = a & 7, d = v & 1;
	if (((b.latch[l] >> q) & 1) == d)
		return;
	b.latch[l] = (uint8_t)((b.latch[l] & ~(1u << q)) | (unsigned)d << q);
	latch_out(l, q, d);
}
static int32_t snd_step(void)
{
	int32_t out = 0;
	for (int c = 0; c < NSAMP; c++) {
		if (!b.smp_on[c])
			continue;
		const int id = b.smp_id[c];
		if (!s_samp[id] || b.smp_pos[c] >= s_samp_len[id]) {
			b.smp_on[c] = 0;
			continue;
		}
		out += s_samp[id][b.smp_pos[c]++] / 2;   // (0.5)
	}
	if (!s_red) {
		if ((b.latch[1] >> 3) & 1)   // the 1-bit DAC (0.25)
			out += 32767 / 4;
	} else if (b.beep_left) {   // the beeper (0.2; the level as MAME's output measures it): high the first 20 % of the period
		b.beep_left--;
		if (b.beep_period) {
			if (b.beep_pos < b.beep_period / 5)
				out += 3700;
			b.beep_pos += 65536;
			while (b.beep_pos >= b.beep_period)
				b.beep_pos -= b.beep_period;
		}
	}
	return out;
}

// ---- the CPU ----
static uint8_t port_r(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
// VBLANK (lines 224-261 and 0-31): the first 70 lines of the frame, at the CPU's time (screen_device::vblank)
static int vblank(void)
{
	const uint64_t pos = (uint64_t)(uint32_t)(s_cpu.cyc - b.fstart) << 16;
	return pos < (uint64_t)(LINES - VBL_LINE + VIS_Y0) * LINE_Q;
}
static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x3000) return s_rom[a];
	if (!s_red) {
		if (a < 0x3800) return b.ram[a & 0x7ff];
		if (a < 0x3c00) return b.spr[a & 0x3ff];
	} else {
		if (a >= 0x6000 && a < 0x6800) return b.ram[a & 0x7ff];
		if (a >= 0x6800 && a < 0x6c00) return b.spr[a & 0x3ff];
	}
	if (a >= 0x4000 && a < 0x4400) return b.vram[a & 0x3ff];
	switch (a) {
	case 0x4800: return port_r(s_in0);
	case 0x4801: return (uint8_t)((port_r(s_in1) & 0x3f) | (vblank() ? 0x80 : 0x40));   // (bits 6 / 7: the VBLANK)
	case 0x4802: return port_r(s_dsw1);
	case 0x4803: return port_r(s_dsw2);
	}
	return 0;
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x3000) return;
	if (!s_red) {
		if (a < 0x3800) { b.ram[a & 0x7ff] = v; return; }
		if (a < 0x3c00) { b.spr[a & 0x3ff] = v; return; }
	} else {
		if (a == 0x3000) { b.background = v; return; }
		if (a == 0x3800) { b.beep_freq = v; return; }
		if (a >= 0x6000 && a < 0x6800) { b.ram[a & 0x7ff] = v; return; }
		if (a >= 0x6800 && a < 0x6c00) { b.spr[a & 0x3ff] = v; return; }
	}
	if (a >= 0x4000 && a < 0x4400) { b.vram[a & 0x3ff] = v; return; }
	if (a >= 0x5000 && a < 0x5008) { latch_w(0, a, v); return; }
	if (a >= 0x5800 && a < 0x5808) { latch_w(1, a, v); return; }
	if (a == 0x7000) {   // star_reset_w
		if (!b.st_enable)
			b.st_offset = 0;
		b.st_enable = 1;
		return;
	}
	if (a == 0x7800) b.irq = 0;   // irqack_w
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the video ----
static void put(int x, int y, uint16_t pen)   // (screen coordinates, clipped to the visible area)
{
	x -= VIS_X0;
	y -= VIS_Y0;
	if ((unsigned)x < VIS_W && (unsigned)y < VIS_H)
		rbx_video.bitmap[y * rbx_video.pitch + x] = pen;
}
static void draw_gfx(const rbx_gfx *g, uint32_t code, int color, int sx, int sy)
{
	const int w = g->width, h = g->height;
	const uint8_t *t = g->pix + rbx_wrap(code, g->count) * (uint32_t)(w * h);
	const uint16_t base = (uint16_t)(0x20 + color * 4);
	for (int yy = 0; yy < h; yy++) {
		const int y = sy + yy - VIS_Y0;
		if ((unsigned)y >= VIS_H)
			continue;
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *row = t + yy * w;
		for (int xx = 0; xx < w; xx++) {
			const int x = sx + xx - VIS_X0;
			if (row[xx] && (unsigned)x < VIS_W)
				d[x] = (uint16_t)(base + row[xx]);
		}
	}
}
static void zh_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint8_t *vram = s_snap->vram, *spr = s_snap->spr;
	const int flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = PEN_BLACK;
	if (s_snap->st_enable) {   // zerohour_stars_device::draw
		const int k = s_snap->st_start;
		for (int n = 0; n < s_nstars[k]; n++) {
			const uint16_t p = (uint16_t)(s_snap->st_offset + s_stars[k][n].i);
			const int x = p & 0xff, y = p >> 8;
			const int hcond = ((x + 8) >> 4) & 1, vcond = !s_red || (y & 1);
			if (hcond == vcond)
				put(x, y, (uint16_t)(0x60 + s_stars[k][n].c));
		}
	}
	if (s_red && (s_snap->background & 0xf))
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < VIS_W; x++)
				bm[y * pitch + x] = PEN_WHITE;
	for (int offs = 0; offs < 0x20; offs++) {   // draw_bullets
		int sx = 8 * offs + 8;
		const int sy = 0xff - vram[offs + 0x20];
		const int width = 8 - ((vram[offs] >> 5) & 6);
		const uint16_t color = (uint16_t)(((vram[offs] >> 3) & 0x10) | 5);
		if (flip)
			sx = 264 - sx;
		sx -= (vram[offs] >> 3) & 7;
		for (int y = 0; y < 2; y++)
			for (int x = 0; x < width; x++)
				put(sx + x, sy - y, color);
	}
	for (int offs = 0x400 - 0x20; offs >= 0; offs -= 0x20) {   // draw_sprites
		int i = 0;
		while (i < 0x20 && spr[offs + i] != 0)
			i += 4;
		while (i > 0) {
			i -= 4;
			const uint8_t *s = spr + offs + i;
			if (!(s[0] & 0x80))
				continue;
			const int sx = s[3], sy = offs / 4 + (s[0] & 7) - 16;
			const int color = ((s[2] >> 5) & 1) << 3 | (s[2] & 7);
			const int gb = s_snap->gfxbank & 1;
			const rbx_gfx *g = NULL;
			uint32_t code = 0;
			switch ((s[0] & 0x18) >> 3) {
			case 1:
				g = &s_spr8;
				code = s[1] + ((uint32_t)gb << 8);
				break;
			case 2:
				if (s[0] & 0x20) {
					g = &s_spr16b[(s[1] & 2) >> 1];
					code = ((s[1] & 0xf8u) >> 3) + ((uint32_t)gb << 5);
				} else {
					g = &s_spr16;
					code = ((s[1] & 0xf0u) >> 4) + ((uint32_t)gb << 4);
				}
				break;
			case 3:
				g = &s_spr24;
				code = ((s[1] & 0xf0u) >> 4) + ((uint32_t)gb << 4);
				break;
			}
			if (g) {
				draw_gfx(g, code, color, sx, sy);
				draw_gfx(g, code, color, sx - 256, sy);
			}
		}
	}
	for (int y = 0; y < VIS_H; y++) {   // the tilemap (pen 0 transparent), flipped around 256 x 256
		const int oy = flip ? 255 - (y + VIS_Y0) : y + VIS_Y0;
		const int r = oy >> 3, py = (oy & 7) * 8;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int ox = flip ? 255 - (x + VIS_X0) : x + VIS_X0;
			const int ti = r * 32 + (ox >> 3);
			const uint8_t v = vram[ti];
			const uint8_t p = s_chr.pix[rbx_wrap(v, s_chr.count) * 64 + py + (ox & 7)];
			if (!p)
				continue;
			int color = (v & 0x70) >> 4;
			if ((ti & 0x1f) > 0x1b)
				color = ((((ti >> 5) + 12) & 0x1f) >> 3) ^ 7;
			d[x] = (uint16_t)(color * 4 + p);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	s_snap->flip = (b.latch[1] >> 7) & 1;
	s_snap->gfxbank = b.gfxbank;
	s_snap->background = b.background;
	s_snap->st_enable = b.st_enable;
	s_snap->st_start = b.st_start;
	s_snap->st_offset = b.st_offset;
	rbx_video_frame_done();
}

// ---- the frame ----
static void zh_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	{   // the coins (PORT_CHANGED_MEMBER): left = the IRQ asserted, right = the NMI, when inserted
		const uint8_t c = s_coin >= 0 ? (uint8_t)(rbx_port_read(s_coin) & 3) : 0;
		const uint8_t rise = (uint8_t)(c & ~b.coin);
		b.coin = c;
		if (rise & 1)
			b.irq = 1;
		if (rise & 2)
			z80_gen_nmi(&s_cpu);
	}
	// (a frame from VBLANK start to VBLANK start; line 70 = the VBLANK's end, the star board's update_state)
	b.fstart = (unsigned long)(b.tq >> 16);
	for (int line = 0; line < LINES; line++) {
		if (line == LINES - VBL_LINE + VIS_Y0 && b.st_enable) {
			b.st_count ^= 1;
			if (!b.st_count) {
				b.st_offset = (uint16_t)(b.st_offset + (b.st_speed * 2 - 9));
				b.st_start = 0;
			} else
				b.st_start = 1;
		}
		b.tq += LINE_Q;
		z80_run(&s_cpu, (unsigned long)(b.tq >> 16), &b.irq, 0);
		const int n = rbx_line_cycles(&b.snd_frac, SND_RATE, FPS_MHZ, LINES);
		for (int i = 0; i < n; i++)
			rbx_audio_put(snd_step());
	}
	vblank_capture();
}

static void cpu_setup(z80 *z)
{
	z->read_byte = cpu_r;
	z->write_byte = cpu_w;
	z->port_in = no_in;
	z->port_out = no_out;
	z->userdata = NULL;
	z->op_rom = NULL;
}

static void zh_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	s_cpu.int_data = 0xff;
}

static int zh_supported(const char *machine) { return !strcmp(machine, "zerohour") || !strcmp(machine, "redclash"); }

static void zh_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr);
	rbx_gfx_free(&s_spr8);
	rbx_gfx_free(&s_spr16);
	rbx_gfx_free(&s_spr24);
	rbx_gfx_free(&s_spr16b[0]);
	rbx_gfx_free(&s_spr16b[1]);
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	for (int k = 0; k < 2; k++) {
		free(s_stars[k]);
		s_stars[k] = NULL;
		s_nstars[k] = 0;
	}
	free(s_gfx3);
	s_gfx3 = NULL;
	free(s_snap);
	s_snap = NULL;
}

static void palette_init(const uint8_t *prom)
{
	uint32_t rgb[64];
	for (int i = 0; i < 32; i++) {
		const uint8_t c = prom[i];
		const int r = 0x47 * (c & 1) + 0x97 * ((c >> 5) & 1);
		const int g = 0x47 * ((c >> 2) & 1) + 0x97 * ((c >> 6) & 1);
		const int bb = 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 7) & 1);
		rgb[i] = (uint32_t)(r << 16 | g << 8 | bb);
	}
	for (int i = 0; i < 32; i++) {   // (the stars)
		const int r = 0x97 * (i & 1);
		const int g = 0x47 * ((i >> 2) & 1) + 0x97 * ((i >> 1) & 1);
		const int bb = 0x47 * ((i >> 4) & 1) + 0x97 * ((i >> 3) & 1);
		rgb[32 + i] = (uint32_t)(r << 16 | g << 8 | bb);
	}
	for (int i = 0; i < 32; i++)
		s_pens[i] = rgb[((i << 3) & 0x18) | ((i >> 2) & 7)];
	for (int i = 0; i < 32; i++) {
		const uint8_t lo = prom[0x20 + i] & 0x0f, hi = prom[0x20 + i] >> 4;
		const uint8_t rl = (uint8_t)((lo & 1) << 3 | (lo & 2) << 1 | (lo & 4) >> 1 | (lo & 8) >> 3);
		const uint8_t rh = (uint8_t)((hi & 1) << 3 | (hi & 2) << 1 | (hi & 4) >> 1 | (hi & 8) >> 3);
		s_pens[0x20 + i] = rgb[rl];
		s_pens[0x40 + i] = rgb[rh];
	}
	for (int i = 0; i < 32; i++)
		s_pens[0x60 + i] = rgb[0x20 + i];
	s_pens[PEN_BLACK] = 0;
	s_pens[PEN_WHITE] = 0xffffff;
}

// the stars of a start state: the LFSR's 65536 steps from it (zerohour_stars_device::draw without the position test)
static int stars_list(int k, uint32_t state)
{
	int n = 0;
	for (int pass = 0; pass < 2; pass++) {
		uint32_t st = state;
		n = 0;
		for (int i = 0; i < 0x10000; i++) {
			const int tempbit = !(st & 0x10000);
			const int feedback = (st & 0x20) ? !tempbit : tempbit;
			if ((st & 0xff) == 0xff && !feedback) {
				if (pass) {
					s_stars[k][n].i = (uint16_t)i;
					s_stars[k][n].c = (uint8_t)((st >> 9) & 0x1f);
				}
				n++;
			}
			st = ((st << 1) & 0x1fffe) | (feedback ? 1u : 0u);
		}
		if (!pass && !(s_stars[k] = calloc((size_t)(n ? n : 1), sizeof(*s_stars[k]))))
			return -1;
	}
	s_nstars[k] = n;
	return 0;
}

static int zh_init(const rbx_game *g)
{
	static const char *const zh_names[NSAMP] = { "shoot", "asteroid_hit_1", "asteroid_hit_2", "enemy_descend",
		"shield_hit", "player_dies", "enemy_fire", "bonus_warn", "thrust", "coin" };
	s_red = !strcmp(g->machine, "redclash");
	uint32_t rs = 0, g1s = 0, g2s = 0, ps = 0;
	s_rom = rbx_region("maincpu", &rs);
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *g2 = rbx_region("gfx2", &g2s), *prom = rbx_region("proms", &ps);
	if (!s_rom || rs < 0x3000 || !g1 || !g1s || !g2 || g2s < 0x100 || !prom || ps < 0x40) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	palette_init(prom);
	s_gfx3 = malloc(g2s);   // (init_zerohour: the sprite graphics rearranged for the 8x8 sprites)
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_gfx3 || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		zh_exit();
		return -1;
	}
	for (uint32_t i = 0; i < g2s; i++)
		s_gfx3[i] = g2[(i & ~0x3eu) | ((i & 0x0eu) << 2) | ((i & 0x30u) >> 3)];
	{
		static const uint32_t cp[2] = { 64, 0 }, cx[8] = { 7, 6, 5, 4, 3, 2, 1, 0 },
		                      cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sp[2] = { 1, 0 };
		static const uint32_t x8[8] = { 0, 2, 4, 6, 8, 10, 12, 14 }, y8[8] = { 112, 96, 80, 64, 48, 32, 16, 0 };
		static uint32_t x16[16], y16[16], x24[24], y24[24], x16b[16], y16b[16];
		for (int i = 0; i < 8; i++) {
			x16[i] = 48 + 2 * (uint32_t)i;
			x16[8 + i] = 512 + 48 + 2 * (uint32_t)i;
			y16[i] = 23 * 64 - 64 * (uint32_t)i;
			y16[8 + i] = 7 * 64 - 64 * (uint32_t)i;
			for (int k = 0; k < 3; k++) {
				x24[k * 8 + i] = 16 * (uint32_t)k + 2 * (uint32_t)i;
				y24[k * 8 + i] = (23 - 8 * (uint32_t)k) * 64 - 64 * (uint32_t)i;
			}
			x16b[i] = 2 * (uint32_t)i;
			x16b[8 + i] = 16 + 2 * (uint32_t)i;
			y16b[i] = 15 * 64 - 64 * (uint32_t)i;
			y16b[8 + i] = 7 * 64 - 64 * (uint32_t)i;
		}
		const rbx_gfx_layout lc = { 8, 8, 2, cp, cx, cy, 128 }, l8 = { 8, 8, 2, sp, x8, y8, 128 },
		                     l16 = { 16, 16, 2, sp, x16, y16, 2048 }, l24 = { 24, 24, 2, sp, x24, y24, 2048 },
		                     l16b = { 16, 16, 2, sp, x16b, y16b, 1024 };
		if (rbx_gfx_decode(&s_chr, &lc, g1, g1s) || rbx_gfx_decode(&s_spr8, &l8, s_gfx3, g2s) ||
		    rbx_gfx_decode(&s_spr16, &l16, g2, g2s) || rbx_gfx_decode(&s_spr24, &l24, g2, g2s) ||
		    rbx_gfx_decode(&s_spr16b[0], &l16b, g2, g2s) || rbx_gfx_decode(&s_spr16b[1], &l16b, g2 + 4, g2s - 4) ||
		    stars_list(0, 0) || stars_list(1, 0x1fc71)) {
			rbx_fail("%s: out of memory", g->set);
			zh_exit();
			return -1;
		}
	}
	s_in0 = rbx_port_find("IN0");
	s_in1 = rbx_port_find("IN1");
	s_dsw1 = rbx_port_find("DSW1");
	s_dsw2 = rbx_port_find("DSW2");
	s_coin = rbx_port_find("FAKE");
	{
		rbx_zip *z = rbx_samples_open(s_red ? "redclash" : "zerohour");
		for (int i = 0; z && i < (s_red ? 1 : NSAMP); i++)
			s_samp[i] = rbx_sample_load(z, zh_names[i], SND_RATE, &s_samp_len[i]);
		if (z)
			rbx_zip_close(z);
	}
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 0x82)) {
		rbx_fail("%s: out of memory", g->set);
		zh_exit();
		return -1;
	}
	zh_reset();
	return 0;
}

static int zh_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "zerohour", &b, (uint32_t)offsetof(struct zh_state, state_end));
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
	}
	return rc ? -1 : 0;
}

static int zh_save(void *ctx) { return zh_state_io(ctx, 0); }
static int zh_load(void *ctx) { return zh_state_io(ctx, 1); }

const rbx_driver rbx_drv_zerohour = { "Universal Zero Hour", zh_init, zh_exit, zh_reset, zh_frame, zh_save, zh_load,
                                      zh_supported, zh_render, NULL };
