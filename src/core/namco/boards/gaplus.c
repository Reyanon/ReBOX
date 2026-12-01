/*  Namco Gaplus / Galaga 3: three MC6809E (main, sub, sound), the 56XX and 58XX custom I/O chips, the "custom I/O #3"
    (the 62XX's interface: the cabinet and service inputs), the 15XX wavetable sound, a 36 x 28 tilemap of 8x8 2bpp
    characters with two priorities, 3bpp 16x16 sprites (single, double wide / tall, quad) and a starfield.
    Ported from MAME 0.289 src/mame/namco/gaplus.cpp, gaplus.h, gaplus_m.cpp, gaplus_v.cpp (BSD-3-Clause,
    copyright-holders: Manuel Abadia, Ernesto Corvi, Nicola Salmoria).
    The scheduling of the CPUs is mappy.c's (MAME's 6 kHz quantum and synced input lines).
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the 62XX MCU (MAME disables it too: its interface is customio_3), the "bang" explosion sample (MAME's
    samples device: an external WAV, not in the ROM set), the lamps and coin counters / lockout, the watchdog.
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"
#include "../../sound/namco_wsg.h"
#include "../machine/namcoio.h"

#include <stdlib.h>
#include <string.h>

#define VIS_W 288
#define VIS_H 224
#define FRAME_MHZ 60606         // (set_refresh_hz(60.606060))
#define FRAME_CYCLES 25344      // (the CPUs' clocks a frame: 1.536 MHz / 60.606060)
#define CPU_CLOCK 1536000       // 24.576 MHz / 16
#define SND_RATE 48000
#define QUANTUM 256             // (set_maximum_quantum 6000 Hz)
#define IO_DELAY 76             // (the custom I/O's run timers: 50 us after the vblank, 76.8 clocks)
#define NPENS (64 * 4 + 64 * 8)
#define NCHR 512
#define NSPR 384                // (RGN_FRAC(1,2) of 0xc000 bytes, 64 bytes an element)
#define MAX_STARS 250
#define STARFIELD_CLIPPING_X 16

enum { M_GAPLUS, M_GAPLUSO, M_GAPLUSD };

// ---- the set's configuration ----
static int s_mach;
static uint8_t *s_rom[3], *s_gfx1, *s_gfx2, *s_proms, *s_sndprom;
static uint8_t *s_chrpix, *s_sprpix;   // decoded, a byte a pixel
static uint32_t s_pal[NPENS];
static uint8_t s_chr_trans[64];        // (configure_groups(gfx 0, 0xff): the pens drawn transparent)
static uint8_t s_spr_trans[64];        // (transpen_mask(gfx 1, colour, 0xff))
static int s_port_p1, s_port_p2, s_port_buttons, s_port_coins, s_port_dswa_lo, s_port_dswa_hi, s_port_dswb_lo,
           s_port_dswb_hi, s_port_in2;
static int s_total_stars;
static int16_t s_star_col[MAX_STARS];
static uint8_t s_star_set[MAX_STARS];

static m6809_t s_cpu[3];   // main, sub, sub2 (sound)
static namcoio_t s_io[2];  // 0x6800 (namcoio_1), 0x6810 (namcoio_2)
static namco_wsg_t s_wsg;

// ---- the board's state (saved) ----
static struct {
	uint8_t main_irq_mask, sub_irq_mask, sub2_irq_mask, pad;
	uint8_t io_armed[2];    // (namcoio run timers pending)
	uint8_t in_reset[3];    // (a CPU held in reset: its time runs on, it does not execute)
	uint8_t customio_3[16];
	uint8_t starfield_control[4];
	int32_t starfield_framecount;
	float star_x[MAX_STARS], star_y[MAX_STARS];
	int64_t t;              // (the scheduler's base time)
	uint64_t snd_frac;
	uint8_t vram[0x800];
	uint8_t spr[0x1800];
} b;

// ---- the drawing's copy ----
typedef struct {
	uint8_t vram[0x800];
	uint8_t spr[0x1800];
	uint8_t starfield_control[4];
	int32_t starfield_framecount;
	float star_x[MAX_STARS], star_y[MAX_STARS];
} snap_t;
static snap_t *s_snap;
static int32_t s_mix[16];   // (a timeslice's samples)

// ---- the synced input line changes (MAME's set_input_line: applied at the end of the timeslice) ----
static int s_sync;
static uint8_t s_pend_irq_clear[3];
static int8_t s_pend_reset[3][4];   // (the RESET line changes posted, in order)
static int s_pend_reset_n[3];

static void post_irq_clear(int cpu)
{
	s_pend_irq_clear[cpu] = 1;
	s_sync = 1;
}

static void post_reset(int cpu, int state)
{
	if (s_pend_reset_n[cpu] < 4)
		s_pend_reset[cpu][s_pend_reset_n[cpu]++] = (int8_t)state;
	s_sync = 1;
}

// ---- the I/O chips' pins ----
static uint8_t io_in(void *ctx, int n)
{
	const int chip = (int)(intptr_t)ctx;
	// gaplusd: namcoio_1 is the 58XX with the controls, namcoio_2 the 56XX with the DIP switches; the others the
	// reverse chips with the same ports
	static const int *const ctrl[4] = { &s_port_coins, &s_port_p1, &s_port_p2, &s_port_buttons };
	static const int *const dsw[4] = { &s_port_dswa_hi, &s_port_dswb_lo, &s_port_dswb_hi, &s_port_dswa_lo };
	return (uint8_t)rbx_port_read(*(chip == 0 ? ctrl : dsw)[n & 3]);
}

static void io_out(void *ctx, int n, uint8_t data)
{
	(void)ctx;
	(void)n;
	(void)data;   // (out_lamps0 / 1: the lamps, coin lockout and counters, not done)
}

// the 56XX's and 58XX's reset lines (freset_w)
static void io_reset_lines(int state)
{
	namcoio_set_reset_line(&s_io[0], state);
	namcoio_set_reset_line(&s_io[1], state);
}

// ---- custom I/O #3 (gaplus_m.cpp) ----
static uint8_t customio_3_r(int offset)
{
	const int mode = b.customio_3[8];
	switch (offset) {
	case 0: return (uint8_t)rbx_port_read(s_port_in2);   // cabinet & test mode
	case 1: return mode == 2 ? b.customio_3[offset] : 0x0f;
	case 2: return mode == 2 ? 0x0f : 0x0e;
	case 3: return mode == 2 ? b.customio_3[offset] : 0x01;
	default: return b.customio_3[offset];
	}
}

// ---- the main CPU (cpu1_map) ----
static uint8_t main_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0x6000 && a < 0x6400) return namco_15xx_amap_r(&s_wsg, a & 0x3ff);
	if (a >= 0x6800 && a < 0x6820) return namcoio_read(&s_io[(a >> 4) & 1], a & 0x0f);
	if (a >= 0x6820 && a < 0x6830) return customio_3_r(a & 0x0f);
	return 0;   // (0x7800: the watchdog)
}

static void main_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x6000 && a < 0x6400)
		namco_15xx_amap_w(&s_wsg, a & 0x3ff, v);
	else if (a >= 0x6800 && a < 0x6820)
		namcoio_write(&s_io[(a >> 4) & 1], a & 0x0f, v);
	else if (a >= 0x6820 && a < 0x6830)
		b.customio_3[a & 0x0f] = v;   // (offset 9 >= 0x0f: the "bang" sample, not done)
	else if (a >= 0x7000 && a < 0x8000) {   // irq_1_ctrl_w
		const int bit = !((a >> 11) & 1);
		b.main_irq_mask = (uint8_t)bit;
		if (!bit)
			post_irq_clear(0);
	} else if (a >= 0x8000 && a < 0x9000) {   // sreset_w: the sub CPUs' reset, the sound enable
		const int bit = !((a >> 11) & 1);
		post_reset(1, !bit);
		post_reset(2, !bit);
		namco_wsg_sound_enable_w(&s_wsg, bit);
	} else if (a >= 0x9000 && a < 0xa000)   // freset_w
		io_reset_lines(!((a >> 11) & 1) ? 0 : 1);
	else if (a >= 0xa000 && a < 0xa800)   // starfield_control_w
		b.starfield_control[a & 3] = v;
}

// ---- the sub CPU (cpu2_map) ----
static uint8_t sub_r(void *ctx, uint16_t a)
{
	(void)ctx;
	(void)a;
	return 0;
}

static void sub_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	(void)v;
	if (a >= 0x6000 && a < 0x7000) {   // irq_2_ctrl_w
		const int bit = a & 1;
		b.sub_irq_mask = (uint8_t)bit;
		if (!bit)
			post_irq_clear(1);
	}
}

// ---- the sound CPU (cpu3_map) ----
static uint8_t sub2_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x0400) return namco_15xx_amap_r(&s_wsg, a);
	return 0;   // (0x2000-0x3fff: the watchdog)
}

static void sub2_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x0400)
		namco_15xx_amap_w(&s_wsg, a, v);
	else if (a >= 0x4000 && a < 0x8000) {   // irq_3_ctrl_w
		const int bit = !((a >> 13) & 1);
		b.sub2_irq_mask = (uint8_t)bit;
		if (!bit)
			post_irq_clear(2);
	}
}

// ---- drawing ----
static inline int tilemap_scan(int col, int row)   // (36 x 28 from the 32 x 32 RAM)
{
	row += 2;
	col -= 2;
	return (col & 0x20) ? row + ((col & 0x1f) << 5) : col + (row << 5);
}

// the stars (starfield_render; drawn over the cleared bitmap, not flipped)
static void draw_stars(const snap_t *sn, uint16_t *bm, int pitch)
{
	if (!(sn->starfield_control[0] & 1))
		return;
	for (int i = 0; i < s_total_stars; i++) {
		const int x = (int)sn->star_x[i], y = (int)sn->star_y[i];
		if (s_star_set[i] == 1 && sn->starfield_control[2] != 0x85 && i % 2 == 0) {
			const int f = sn->starfield_framecount + i;
			const int bit = ((f >> 3) & 1) ? 1 : 2;
			if ((f >> bit) & 1)
				continue;
		}
		if (x >= 0 && x < VIS_W && y >= 0 && y < VIS_H)
			bm[y * pitch + x] = (uint16_t)s_star_col[i];
	}
}

// the tilemap's category (attr bit 6) pass, the pens of configure_groups transparent; flipped: the tilemap mirrored
static void draw_bg(const snap_t *sn, uint16_t *bm, int pitch, int cat, int flip)
{
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		const int ly = flip ? VIS_H - 1 - y : y;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = flip ? VIS_W - 1 - x : x;
			const int idx = tilemap_scan(lx >> 3, ly >> 3);
			const int attr = sn->vram[idx + 0x400];
			if (((attr >> 6) & 1) != cat)
				continue;
			const int code = sn->vram[idx] + ((attr & 0x80) << 1);
			const int color = attr & 0x3f;
			const int pen = s_chrpix[code * 64 + (ly & 7) * 8 + (lx & 7)];
			if ((s_chr_trans[color] >> pen) & 1)
				continue;
			d[x] = (uint16_t)(color * 4 + pen);
		}
	}
}

// drawgfx transmask of a 16x16 sprite (clipped to the screen)
static void blit(uint16_t *bm, int pitch, uint32_t code, int color, int fx, int fy, int sx, int sy)
{
	const uint8_t *src = s_sprpix + (code % NSPR) * 256;
	const uint32_t trans = s_spr_trans[color];
	const uint16_t base = (uint16_t)(256 + color * 8);
	const int x0 = sx < 0 ? -sx : 0, x1 = sx + 16 > VIS_W ? VIS_W - sx : 16;
	const int y0 = sy < 0 ? -sy : 0, y1 = sy + 16 > VIS_H ? VIS_H - sy : 16;
	for (int j = y0; j < y1; j++) {
		const uint8_t *s = src + (fy ? 15 - j : j) * 16;
		uint16_t *d = bm + (sy + j) * pitch + sx;
		for (int i = x0; i < x1; i++) {
			const uint8_t p = s[fx ? 15 - i : i];
			if (!((trans >> p) & 1))
				d[i] = (uint16_t)(base + p);
		}
	}
}

static void draw_sprites(const snap_t *sn, uint16_t *bm, int pitch, int flip)
{
	static const uint8_t gfx_offs[2][2] = { { 0, 1 }, { 2, 3 } };
	const uint8_t *s1 = sn->spr + 0x780, *s2 = s1 + 0x800, *s3 = s2 + 0x800;
	for (int offs = 0; offs < 0x80; offs += 2) {
		if (s3[offs + 1] & 2)   // (off)
			continue;
		const int sprite = s1[offs] | ((s3[offs] & 0x40) << 2);
		const int color = s1[offs + 1] & 0x3f;
		const int sx = s2[offs + 1] + 0x100 * (s3[offs + 1] & 1) - 71;
		int sy = 256 - s2[offs] - 8;
		int flipx = s3[offs] & 1, flipy = (s3[offs] >> 1) & 1;
		const int sizex = (s3[offs] >> 3) & 1, sizey = (s3[offs] >> 5) & 1;
		const int duplicate = s3[offs] & 0x80;
		if (flip) {
			flipx ^= 1;
			flipy ^= 1;
		}
		sy -= 16 * sizey;
		sy = (sy & 0xff) - 32;   // fix wraparound
		for (int y = 0; y <= sizey; y++)
			for (int x = 0; x <= sizex; x++)
				blit(bm, pitch, (uint32_t)(sprite + (duplicate ? 0 : gfx_offs[y ^ (sizey * flipy)][x ^ (sizex * flipx)])),
				     color, flipx, flipy, sx + 16 * x, sy + 16 * y);
	}
}

static void gp_render(void)
{
	const snap_t *sn = s_snap;
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int flip = sn->spr[0x1f7f - 0x800] & 1;   // (the flip screen control is embedded in RAM)
	for (int y = 0; y < VIS_H; y++)
		memset(bm + y * pitch, 0, VIS_W * sizeof(uint16_t));
	draw_stars(sn, bm, pitch);
	draw_bg(sn, bm, pitch, 0, flip);   // the low priority characters
	draw_sprites(sn, bm, pitch, flip);
	draw_bg(sn, bm, pitch, 1, flip);   // the high priority characters
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	snap_t *sn = s_snap;
	memcpy(sn->vram, b.vram, sizeof(b.vram));
	memcpy(sn->spr, b.spr, sizeof(b.spr));
	memcpy(sn->starfield_control, b.starfield_control, sizeof(sn->starfield_control));
	sn->starfield_framecount = b.starfield_framecount;
	memcpy(sn->star_x, b.star_x, sizeof(sn->star_x));
	memcpy(sn->star_y, b.star_y, sizeof(sn->star_y));
	rbx_video_frame_done();
}

// screen_vblank's falling edge (vblank_time 0: right after the vblank's start): the starfields moved
static void stars_update(void)
{
	b.starfield_framecount++;
	if (!(b.starfield_control[0] & 1))
		return;
	for (int i = 0; i < s_total_stars; i++) {
		float *x = &b.star_x[i], *y = &b.star_y[i];
		switch (b.starfield_control[s_star_set[i] + 1]) {
		case 0x87: break;                         // stand still
		case 0x85: case 0x86: *x += 1.0f; break;  // scroll down (speed 1)
		case 0x06: *x += 2.0f; break;             // scroll down (speed 2)
		case 0x80: *x -= 1.0f; break;             // scroll up (speed 1)
		case 0x82: *x -= 2.0f; break;             // scroll up (speed 2)
		case 0x81: *x -= 3.0f; break;             // scroll up (speed 3)
		case 0x9f: *y += 3.0f; break;             // scroll left (speed 3)
		case 0xaf: *y -= 3.0f; break;             // scroll right (speed 3)
		default: break;
		}
		if (*x < STARFIELD_CLIPPING_X)
			*x = (float)(VIS_W - STARFIELD_CLIPPING_X * 2) + *x;
		if (*x >= (float)(VIS_W - STARFIELD_CLIPPING_X))
			*x -= (float)(VIS_W - STARFIELD_CLIPPING_X * 2);
		if (*y < 0)
			*y = (float)VIS_H + *y;
		if (*y >= (float)VIS_H)
			*y -= (float)VIS_H;
	}
}

// ---- frame (mappy.c's scheduling: timeslices of the quantum, the synced line changes at their end) ----
static void apply_pending(void)
{
	for (int i = 0; i < 3; i++) {
		if (s_pend_irq_clear[i]) {
			s_pend_irq_clear[i] = 0;
			m6809_set_irq(&s_cpu[i], 0);
		}
		for (int k = 0; k < s_pend_reset_n[i]; k++) {
			if (s_pend_reset[i][k])
				b.in_reset[i] = 1;
			else if (b.in_reset[i]) {   // (the line released: the device reset, then it runs again)
				const int64_t now = s_cpu[i].cycles;
				m6809_reset(&s_cpu[i]);
				s_cpu[i].cycles = now + 4;   // (the reset vector fetch takes 4 clocks)
				b.in_reset[i] = 0;
			}
		}
		s_pend_reset_n[i] = 0;
	}
}

static void timeslice(int64_t target)
{
	for (int i = 0; i < 3; i++) {
		m6809_t *c = &s_cpu[i];
		if (c->cycles >= target)
			continue;
		if (b.in_reset[i]) {
			c->cycles = target;
			continue;
		}
		s_sync = 0;
		while (c->cycles < target) {
			m6809_step(c);
			if (s_sync)
				break;
		}
		if (c->cycles < target)
			target = c->cycles > b.t ? c->cycles : b.t;
	}
	b.snd_frac += (uint64_t)(target - b.t);
	b.t = target;
	const int k = (int)(b.snd_frac / (CPU_CLOCK / SND_RATE));   // (48 kHz: a sample every 32 clocks)
	if (k > 0) {
		b.snd_frac -= (uint64_t)k * (CPU_CLOCK / SND_RATE);
		memset(s_mix, 0, (size_t)k * sizeof(s_mix[0]));
		namco_wsg_render(&s_wsg, s_mix, NULL, k, SND_RATE);
		for (int i = 0; i < k; i++)
			rbx_audio_put(s_mix[i]);
	}
	apply_pending();
}

static void gp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int64_t start = b.t, end = b.t + FRAME_CYCLES;
	while (b.t < end) {
		int64_t target = b.t + QUANTUM;
		if (end < target)
			target = end;
		const int io_due = (b.io_armed[0] || b.io_armed[1]) && start + IO_DELAY > b.t;
		if (io_due && start + IO_DELAY < target)
			target = start + IO_DELAY;
		timeslice(target);
		if (io_due && b.t == start + IO_DELAY)
			for (int k = 0; k < 2; k++)
				if (b.io_armed[k]) {
					b.io_armed[k] = 0;
					namcoio_run(&s_io[k]);
				}
	}
	// vblank: vblank_irq, the frame drawn, then the falling edge (the stars)
	if (b.main_irq_mask)
		m6809_set_irq(&s_cpu[0], 1);
	for (int k = 0; k < 2; k++)
		if (!namcoio_read_reset_line(&s_io[k]))   // give the cpu a tiny bit of time to write the command
			b.io_armed[k] = 1;
	if (b.sub_irq_mask)
		m6809_set_irq(&s_cpu[1], 1);
	if (b.sub2_irq_mask)
		m6809_set_irq(&s_cpu[2], 1);
	vblank_capture();
	stars_update();
}

// ---- init / reset ----
static void starfield_init(void)
{
	int generator = 0, set = 0;
	s_total_stars = 0;
	b.starfield_framecount = 0;
	for (int y = 0; y < VIS_H; y++)
		for (int x = VIS_W - STARFIELD_CLIPPING_X * 2 - 1; x >= 0; x--) {
			generator <<= 1;
			const int bit1 = (~generator >> 17) & 1, bit2 = (generator >> 5) & 1;
			if (bit1 ^ bit2)
				generator |= 1;
			if (((~generator >> 16) & 1) && (generator & 0xff) == 0xff) {
				const int color = (~(generator >> 8)) % 7 + 1;
				const int color_base = set == 0 ? 0x250 : set == 1 ? 0x230 : 0x210;
				if (color && s_total_stars < MAX_STARS) {
					b.star_x[s_total_stars] = (float)(x + STARFIELD_CLIPPING_X);
					b.star_y[s_total_stars] = (float)y;
					s_star_col[s_total_stars] = (int16_t)(color_base + color);
					s_star_set[s_total_stars] = (uint8_t)set++;
					if (set == 3)
						set = 0;
					s_total_stars++;
				}
			}
		}
}

static void gp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));   // (the RAM, the IRQ masks, the custom I/O #3, the starfield)
	starfield_init();
	s_sync = 0;
	memset(s_pend_irq_clear, 0, sizeof(s_pend_irq_clear));
	memset(s_pend_reset_n, 0, sizeof(s_pend_reset_n));
	for (int i = 0; i < 3; i++) {
		m6809_set_irq(&s_cpu[i], 0);
		m6809_reset(&s_cpu[i]);
		s_cpu[i].cycles = 4;   // (MAME: the reset vector fetch takes 4 clocks)
	}
	namco_wsg_init(&s_wsg, NAMCO_WSG_TYPE_15XX, 24576000 / 1024, 0, s_sndprom, 256);
	for (int k = 0; k < 2; k++) {
		namcoio_init(&s_io[k], (k == 0) == (s_mach == M_GAPLUSD) ? NAMCOIO_58XX : NAMCOIO_56XX);
		s_io[k].in = io_in;
		s_io[k].out = io_out;
		s_io[k].ctx = (void *)(intptr_t)k;
		namcoio_reset(&s_io[k]);
	}
}

static void gp_exit(void);

static void map_pages(m6809_t *c, int first, int n, uint8_t *mem)
{
	for (int p = 0; p < n; p++)
		c->rpage[first + p] = c->wpage[first + p] = mem + p * 256;
}

static void map_rom(m6809_t *c, int first, const uint8_t *rom)
{
	for (int p = first; p < 0x100; p++)
		c->rpage[p] = rom + p * 256;
}

static void map_15xx_ram(m6809_t *c, int first)   // (the 15XX's shared RAM past the register page)
{
	for (int p = 1; p < 4; p++)
		c->rpage[first + p] = c->wpage[first + p] = s_wsg.ram + p * 256;
}

// gaplus_palette: the 220 / 470 / 1k / 2.2k resistors as MAME's constants; characters use colours 0xf0-0xff
static void build_palette(void)
{
	uint32_t rgb[256];
	for (int i = 0; i < 256; i++) {
		int c[3];
		for (int k = 0; k < 3; k++) {
			const uint8_t v = s_proms[i + k * 0x100];
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		rgb[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
	}
	uint8_t ind[NPENS];
	for (int i = 0; i < 64 * 4; i++)
		ind[i] = (uint8_t)(0xf0 + (s_proms[0x300 + i] & 0x0f));
	for (int i = 0; i < 64 * 8; i++)
		ind[256 + i] = (uint8_t)((s_proms[0x400 + i] & 0x0f) + ((s_proms[0x600 + i] & 0x0f) << 4));
	for (int i = 0; i < NPENS; i++)
		s_pal[i] = rgb[ind[i]];
	for (int c = 0; c < 64; c++) {
		s_chr_trans[c] = s_spr_trans[c] = 0;
		for (int p = 0; p < 4; p++)
			if (ind[c * 4 + p] == 0xff)
				s_chr_trans[c] |= (uint8_t)(1 << p);
		for (int p = 0; p < 8; p++)
			if (ind[256 + c * 8 + p] == 0xff)
				s_spr_trans[c] |= (uint8_t)(1 << p);
	}
}

// one element of a MAME gfx_layout (MSB-first bit offsets; the first plane the pen's high bit)
static void decode_elem(uint8_t *dst, const uint8_t *rom, uint32_t base_bits, int w, int h, int np,
                        const uint32_t *planes, const uint32_t *xo, const uint32_t *yo)
{
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			int p = 0;
			for (int pl = 0; pl < np; pl++) {
				const uint32_t o = base_bits + planes[pl] + yo[y] + xo[x];
				p = p << 1 | ((rom[o >> 3] >> (7 - (o & 7))) & 1);
			}
			dst[y * w + x] = (uint8_t)p;
		}
}

static int find_machine(const char *m)
{
	return !strcmp(m, "gaplus") ? M_GAPLUS : !strcmp(m, "gapluso") ? M_GAPLUSO : !strcmp(m, "gaplusd") ? M_GAPLUSD : -1;
}

static int gp_init(const rbx_game *g)
{
	s_mach = find_machine(g->machine);
	if (s_mach < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	uint32_t sz[3] = { 0, 0, 0 }, gfx1_size = 0, gfx2_size = 0, proms_size = 0, snd_size = 0;
	s_rom[0] = rbx_region("maincpu", &sz[0]);
	s_rom[1] = rbx_region("sub", &sz[1]);
	s_rom[2] = rbx_region("sub2", &sz[2]);
	s_gfx1 = rbx_region("gfx1", &gfx1_size);
	s_gfx2 = rbx_region("gfx2", &gfx2_size);
	s_proms = rbx_region("proms", &proms_size);
	s_sndprom = rbx_region("namco", &snd_size);
	if (!s_rom[0] || sz[0] < 0x10000 || !s_rom[1] || sz[1] < 0x10000 || !s_rom[2] || sz[2] < 0x10000 || !s_gfx1 ||
	    gfx1_size < 0x4000 || !s_gfx2 || gfx2_size < 0xc000 || !s_proms || proms_size < 0x800 || !s_sndprom ||
	    snd_size < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_chrpix = (uint8_t *)malloc(NCHR * 64);
	s_sprpix = (uint8_t *)malloc(NSPR * 256);
	s_snap = (snap_t *)calloc(1, sizeof(snap_t));
	if (!s_chrpix || !s_sprpix || !s_snap) {
		gp_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	// driver_init: the characters' and the sprites' third plane unpacked
	for (int i = 0; i < 0x2000; i++)
		s_gfx1[i + 0x2000] = (uint8_t)(s_gfx1[i] >> 4);
	for (int i = 0; i < 0x2000; i++)
		s_gfx2[0x8000 + i] = (uint8_t)(s_gfx2[0x6000 + i] << 4);
	{   // charlayout / spritelayout
		static const uint32_t cpl[2] = { 4, 6 };
		static const uint32_t cxo[8] = { 128, 129, 192, 193, 0, 1, 64, 65 };
		static const uint32_t cyo[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t spl[3] = { 0x6000 * 8, 0, 4 };
		static const uint32_t sxo[16] = { 0, 1, 2, 3, 64, 65, 66, 67, 128, 129, 130, 131, 192, 193, 194, 195 };
		static const uint32_t syo[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 256, 264, 272, 280, 288, 296, 304, 312 };
		for (uint32_t t = 0; t < NCHR; t++)
			decode_elem(s_chrpix + t * 64, s_gfx1, t * 256, 8, 8, 2, cpl, cxo, cyo);
		for (uint32_t t = 0; t < NSPR; t++)
			decode_elem(s_sprpix + t * 256, s_gfx2, t * 512, 16, 16, 3, spl, sxo, syo);
	}
	build_palette();
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_buttons = rbx_port_find("BUTTONS");
	s_port_coins = rbx_port_find("COINS");
	s_port_dswa_lo = rbx_port_find("DSWA_LOW");
	s_port_dswa_hi = rbx_port_find("DSWA_HIGH");
	s_port_dswb_lo = rbx_port_find("DSWB_LOW");
	s_port_dswb_hi = rbx_port_find("DSWB_HIGH");
	s_port_in2 = rbx_port_find("IN2");

	memset(&b, 0, sizeof(b));
	memset(&s_wsg, 0, sizeof(s_wsg));
	for (int i = 0; i < 3; i++)
		m6809_init(&s_cpu[i]);
	m6809_t *c = &s_cpu[0];
	c->read = main_r;
	c->write = main_w;
	map_pages(c, 0x00, 0x08, b.vram);
	map_pages(c, 0x08, 0x18, b.spr);
	map_15xx_ram(c, 0x60);
	map_rom(c, 0xa0, s_rom[0]);
	for (int p = 0xa0; p < 0xa8; p++)   // (0xa000-0xa7ff writes: starfield_control_w)
		c->wpage[p] = NULL;
	c = &s_cpu[1];
	c->read = sub_r;
	c->write = sub_w;
	map_pages(c, 0x00, 0x08, b.vram);
	map_pages(c, 0x08, 0x18, b.spr);
	map_rom(c, 0xa0, s_rom[1]);
	c = &s_cpu[2];
	c->read = sub2_r;
	c->write = sub2_w;
	map_15xx_ram(c, 0x00);
	map_rom(c, 0xe0, s_rom[2]);
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		gp_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	gp_reset();
	return 0;
}

static void gp_exit(void)
{
	rbx_video_wait_idle();
	free(s_chrpix);
	free(s_sprpix);
	free(s_snap);
	s_chrpix = s_sprpix = NULL;
	s_snap = NULL;
}

static int gp_state(void *ctx, int load)
{
	(void)load;
	int rc = 0;
	rc |= rbx_state_io(ctx, "board", &b, sizeof(b));
	rc |= rbx_state_io(ctx, "cpu0", &s_cpu[0], M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "cpu1", &s_cpu[1], M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "cpu2", &s_cpu[2], M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "io0", &s_io[0], (uint32_t)NAMCOIO_STATE_SIZE);
	rc |= rbx_state_io(ctx, "io1", &s_io[1], (uint32_t)NAMCOIO_STATE_SIZE);
	rc |= rbx_state_io(ctx, "wsg", &s_wsg, (uint32_t)NAMCO_WSG_STATE_SIZE);
	return rc;
}

static int gp_save(void *ctx) { return gp_state(ctx, 0); }
static int gp_load(void *ctx) { return gp_state(ctx, 1); }
static int gp_supported(const char *machine) { return find_machine(machine) >= 0; }

const rbx_driver rbx_drv_gaplus = { "Namco Gaplus", gp_init, gp_exit, gp_reset, gp_frame, gp_save, gp_load,
                                    gp_supported, gp_render, NULL };
