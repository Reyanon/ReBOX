/*  Namco "Universal System 16": Libble Rabble, Toypop. An MC6809E main CPU (1.536 MHz) with the text tilemap and the
    sprites, a 68000 (6.144 MHz) drawing the 4bpp background bitmap, a sound MC6809E with the 15XX wavetable sound, the
    58XX / 56XX / 56XX custom I/O chips; 288 x 224 at 60.6 Hz.
    Ported from MAME 0.289 src/mame/namco/toypop.cpp (BSD-3-Clause, copyright-holders: Angelo Salese).
    This file is part of ReBOX. GPL-2.0-or-later.

    Not done: the LEDs / coin counters, the watchdog (none in MAME either).
*/
#include "../../rbx.h"
#include "../../cheat_cpu.h"
#include "../../cpu/m6809/m6809.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/namco_wsg.h"
#include "../machine/namcoio.h"

#include <stdlib.h>
#include <string.h>

#define VIS_W 288
#define VIS_H 224
#define LINES 264
#define LINE_CLK 384             // (6.144 MHz master clocks a line: the 68000's clock)
#define FRAME_CLK (LINES * LINE_CLK)
#define FRAME_MHZ 60606          // 6.144 MHz / (384 x 264)
#define MASTER 6144000
#define SND_RATE 48000
#define SND_DIV (MASTER / SND_RATE)   // (128 master clocks a sample)
#define SOUND_IRQ_PERIOD (MASTER / 60)   // (set_periodic_int 60 Hz: not locked to the screen)
#define NPENS (128 * 4 + 64 * 4 + 16 * 2)
#define SUBRAM_SIZE 0x40000      // 0x080000-0x0bffff
#define BGVRAM_SIZE 0x50000      // 0x190000-0x1dffff (16-bit words)

enum { M_LIBLRABL, M_TOYPOP };
enum { CPU_MAIN, CPU_SUB, CPU_SOUND, NCPU };

// ---- the set's configuration ----
static int s_m;
static uint8_t *s_mainrom, *s_sndrom, *s_subrom, *s_proms;
static const uint8_t *s_wave;
static uint8_t *s_chr, *s_spr;   // decoded, a byte a pixel (512 characters, 256 sprites)
static uint32_t s_pal[NPENS];
static uint8_t s_ind[NPENS];     // (pen_indirect)
static int s_port_coins, s_port_p1r, s_port_p2r, s_port_buttons, s_port_dsw1, s_port_dsw2, s_port_p1l, s_port_p2l,
           s_port_service;

static m6809_t s_cpu[2];          // main, sound
static namcoio_t s_io[3];         // 58XX, 56XX #1, 56XX #2
static namco_wsg_t s_wsg;
static uint8_t *s_subram, *s_bgvram;   // (the 68000's RAM and the background bitmap, host-order words)
static int32_t s_mix[16];

// ---- the board's state (saved) ----
static struct {
	uint8_t txvram[0x800];    // 0x0000-0x07ff
	uint8_t spriteram[0x1800];   // 0x0800-0x1fff
	uint8_t sharedram[0x800]; // 0x2800-0x2fff (the 68000's 0x100000-0x100fff, low bytes)
	uint8_t pal_bank, flip;
	uint8_t main_irq_enable, sub_irq_enable;
	uint8_t in_reset[NCPU];   // (RESET held: the CPU's time runs on, it does not execute)
	int64_t t;                // (the scheduler's base time, master clocks)
	int64_t cpu_t[NCPU];      // (each CPU's time, master clocks)
	int64_t snd_irq_next;     // (the sound CPU's periodic interrupt)
	uint64_t snd_frac;
} b;

// ---- the drawing's copy ----
typedef struct {
	uint8_t txvram[0x800];
	uint8_t spriteram[0x1800];
	uint16_t bg[0x100 + VIS_H * 144];
	uint8_t pal_bank, flip;
} snap_t;
static snap_t *s_snap;

// ---- the synced changes (set_input_line from the main CPU: applied at the end of the timeslice) ----
static int s_sync;
static int8_t s_pend_reset[NCPU][4];
static int s_pend_reset_n[NCPU];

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
	uint32_t v = 0;
	if (chip == 0) {   // 58XX: COINS, P1_RIGHT, P2_RIGHT, BUTTONS
		static const int *const ports[4] = { &s_port_coins, &s_port_p1r, &s_port_p2r, &s_port_buttons };
		v = rbx_port_read(*ports[n]);
	} else if (chip == 1) {   // 56XX #1: dip_h<0>, dip_l<1>, dip_h<1>, dip_l<0>
		switch (n) {
		case 0: v = rbx_port_read(s_port_dsw1) >> 4; break;
		case 1: v = rbx_port_read(s_port_dsw2); break;
		case 2: v = rbx_port_read(s_port_dsw2) >> 4; break;
		default: v = rbx_port_read(s_port_dsw1); break;
		}
	} else {   // 56XX #2: -, P1_LEFT, P2_LEFT, SERVICE
		static const int *const ports[4] = { NULL, &s_port_p1l, &s_port_p2l, &s_port_service };
		v = ports[n] ? rbx_port_read(*ports[n]) : 0;
	}
	return (uint8_t)(v & 0x0f);
}

static void io_out(void *ctx, int n, uint8_t data)
{
	if ((int)(intptr_t)ctx == 1 && n == 0)   // (56XX #1 out 0: flip)
		b.flip = data & 1;
}

// ---- the main CPU (liblrabl_main_map / toypop_main_map) ----
static uint8_t main_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (s_m == M_LIBLRABL) {
		if (a >= 0x6000 && a < 0x6400) return namco_15xx_amap_r(&s_wsg, a & 0x3ff);
		if (a >= 0x6800 && a < 0x6830) return namcoio_read(&s_io[(a >> 4) & 3], a & 0x0f);
	} else {
		if (a >= 0x6000 && a < 0x6030) return namcoio_read(&s_io[(a >> 4) & 3], a & 0x0f);
		if (a >= 0x6800 && a < 0x6c00) return namco_15xx_amap_r(&s_wsg, a & 0x3ff);
		if (a == 0x7000) {   // irq_enable_r
			b.main_irq_enable = 1;
			return 0;
		}
	}
	return 0;
}

static void main_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x8000 && a < 0x9000) {   // sub_halt_ctrl_w: RESET = address bit 11
		post_reset(CPU_SUB, (a >> 11) & 1);
		return;
	}
	if (a >= 0x9000 && a < 0xa000) {   // sound_halt_ctrl_w
		post_reset(CPU_SOUND, (a >> 11) & 1);
		return;
	}
	if (a == 0xa000 || a == 0xa001) {   // pal_bank_w
		b.pal_bank = a & 1;
		return;
	}
	if (s_m == M_LIBLRABL) {
		if (a >= 0x6000 && a < 0x6400) namco_15xx_amap_w(&s_wsg, a & 0x3ff, v);
		else if (a >= 0x6800 && a < 0x6830) namcoio_write(&s_io[(a >> 4) & 3], a & 0x0f, v);
		else if (a >= 0x7000) b.main_irq_enable = !((a >> 11) & 1);   // irq_ctrl_w
	} else {
		if (a >= 0x6000 && a < 0x6030) namcoio_write(&s_io[(a >> 4) & 3], a & 0x0f, v);
		else if (a >= 0x6800 && a < 0x6c00) namco_15xx_amap_w(&s_wsg, a & 0x3ff, v);
		else if (a == 0x7000) b.main_irq_enable = 0;   // irq_disable_w
	}
}

// ---- the sound CPU (sound_map) ----
static uint8_t snd_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x0400) return namco_15xx_amap_r(&s_wsg, a);
	return 0;
}

static void snd_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x0400)
		namco_15xx_amap_w(&s_wsg, a, v);
}

// ---- the 68000 (sub_map) ----
static inline uint16_t *bgw(uint32_t i) { return (uint16_t *)(s_bgvram + (i & (BGVRAM_SIZE / 2 - 1)) * 2); }

static uint8_t bg_rmw_r(uint32_t offset)
{
	const uint16_t w = *bgw(offset);
	return (uint8_t)(((w & 0x0f00) >> 4) | (w & 0x000f));
}

static void bg_rmw_w(uint32_t offset, uint8_t data) { *bgw(offset) = (uint16_t)((data & 0xf) | ((data & 0xf0) << 4)); }

static uint8_t sub_read8(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x100000 && a < 0x101000) return (a & 1) ? b.sharedram[(a - 0x100000) >> 1] : 0;   // (umask16 0x00ff)
	if (a >= 0x180000 && a < 0x188000) return bg_rmw_r(a - 0x180000);
	return 0;
}

static uint16_t sub_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x100000 && a < 0x101000) return b.sharedram[(a - 0x100000) >> 1];
	if (a >= 0x180000 && a < 0x188000) return (uint16_t)(bg_rmw_r(a - 0x180000) << 8 | bg_rmw_r(a - 0x180000 + 1));
	return 0;
}

static void sub_write8(uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	if (a >= 0x100000 && a < 0x101000) {
		if (a & 1)
			b.sharedram[(a - 0x100000) >> 1] = v;
	} else if (a >= 0x180000 && a < 0x188000)
		bg_rmw_w(a - 0x180000, v);
	else if (a >= 0x300000 && a < 0x400000)
		b.sub_irq_enable = !((a >> 19) & 1);   // sub_irq_enable_w: BIT(~offset, 18) of the word offset
}

static void sub_write16(uint32_t a, uint16_t v)
{
	a &= 0xffffff;
	if (a >= 0x100000 && a < 0x101000)
		b.sharedram[(a - 0x100000) >> 1] = (uint8_t)v;
	else if (a >= 0x180000 && a < 0x188000) {
		bg_rmw_w(a - 0x180000, (uint8_t)(v >> 8));
		bg_rmw_w(a - 0x180000 + 1, (uint8_t)v);
	} else if (a >= 0x300000 && a < 0x400000)
		b.sub_irq_enable = !((a >> 19) & 1);
}

// ---- drawing ----
static inline int scan36(int c, int r)   // (36 x 28 from the 32 x 32 RAM)
{
	const int row = r + 2, col = c - 2;
	return (col & 0x20) ? row + ((col & 0x1f) << 5) : col + (row << 5);
}

static void tp_render(void)
{
	static const int gfx_offs[2][2] = { { 0, 1 }, { 2, 3 } };
	const snap_t *sn = s_snap;
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = sn->flip;
	// draw_background: two 4-bit pixels a word, 144 words a line from word 0x100
	const uint16_t pal_base = (uint16_t)(0x300 + (sn->pal_bank << 4));
	for (int y = 0; y < VIS_H; y++) {
		const uint16_t *src = sn->bg + 0x100 + y * 144;
		uint16_t *d = bm + (flip ? VIS_H - 1 - y : y) * pitch;
		for (int x = 0; x < VIS_W; x += 2) {
			const uint16_t w = *src++;
			const uint16_t p1 = (uint16_t)(((w >> 8) & 0xf) + pal_base), p2 = (uint16_t)((w & 0xf) + pal_base);
			if (!flip) {
				d[x] = p1;
				d[x + 1] = p2;
			} else {
				d[VIS_W - 1 - x] = p1;
				d[VIS_W - 2 - x] = p2;
			}
		}
	}
	// the text tilemap (transparent pen 0); flipped: the place mirrored, the glyph flipped in X and Y
	for (int r = 0; r < 28; r++)
		for (int c = 0; c < 36; c++) {
			const int idx = scan36(c, r);
			const int color = (sn->txvram[idx + 0x400] & 0x3f) + (sn->pal_bank << 6);
			const uint8_t *glyph = s_chr + (uint32_t)sn->txvram[idx] * 64;
			const int x0 = flip ? VIS_W - 8 - c * 8 : c * 8, y0 = flip ? VIS_H - 8 - r * 8 : r * 8;
			for (int y = 0; y < 8; y++) {
				const uint8_t *s = glyph + (flip ? 7 - y : y) * 8;
				uint16_t *d = bm + (y0 + y) * pitch + x0;
				for (int x = 0; x < 8; x++) {
					const int p = s[flip ? 7 - x : x];
					if (p)
						d[x] = (uint16_t)(color * 4 + p);
				}
			}
		}
	// draw_sprites (transpen_mask: the pens whose indirect colour is 0xff)
	const uint8_t *sr = sn->spriteram;
	for (int count = 0x780; count < 0x800; count += 2) {
		if (sr[count + 0x1000 + 1] & 2)
			continue;
		int tile = sr[count];
		const int color = sr[count + 1] % 64;
		int x = sr[count + 0x800 + 1] + (sr[count + 0x1000 + 1] << 8);
		x -= 71;
		int y = sr[count + 0x800];
		y += 7;
		y = 224 - y;
		int fx = (sr[count + 0x1000] & 1) == 1, fy = (sr[count + 0x1000] & 2) == 2;
		const int width = ((sr[count + 0x1000] & 4) >> 2) + 1, height = ((sr[count + 0x1000] & 8) >> 3) + 1;
		tile &= ~(width - 1);
		tile &= ~((height - 1) << 1);
		if (flip) {
			fx ^= 1;
			fy ^= 1;
		}
		if (height == 2)
			y -= 16;
		const int base = 512 + color * 4;
		for (int yi = 0; yi < height; yi++)
			for (int xi = 0; xi < width; xi++) {
				const int code = (tile + gfx_offs[yi ^ ((height - 1) * fy)][xi ^ ((width - 1) * fx)]) & 0xff;
				const uint8_t *src = s_spr + code * 256;
				const int sx = x + xi * 16, sy = y + yi * 16;
				const int i0 = sx < 0 ? -sx : 0, i1 = sx + 16 > VIS_W ? VIS_W - sx : 16;
				const int j0 = sy < 0 ? -sy : 0, j1 = sy + 16 > VIS_H ? VIS_H - sy : 16;
				for (int j = j0; j < j1; j++) {
					const uint8_t *s = src + (fy ? 15 - j : j) * 16;
					uint16_t *d = bm + (sy + j) * pitch + sx;
					for (int i = i0; i < i1; i++) {
						const int p = s[fx ? 15 - i : i];
						if (s_ind[base + p] != 0xff)
							d[i] = (uint16_t)(base + p);
					}
				}
			}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	snap_t *sn = s_snap;
	memcpy(sn->txvram, b.txvram, sizeof(sn->txvram));
	memcpy(sn->spriteram, b.spriteram, sizeof(sn->spriteram));
	for (uint32_t i = 0; i < sizeof(sn->bg) / 2; i++)
		sn->bg[i] = *bgw(i);
	sn->pal_bank = b.pal_bank;
	sn->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
// MAME's scheduling: the scanline timer cuts the 60 Hz quantum into lines; the CPUs run in the order main, sub (68000),
// sound; a RESET line change from the main CPU ends its timeslice there, the later CPUs run only up to that time and the
// change applies at the end of the timeslice. A CPU held in reset eats its clocks. The screen starts at its vblank
// (vpos 224 at time 0): a frame here runs from a vblank's start to the next, line 0 forty lines on.
static void apply_pending(void)
{
	for (int i = CPU_SUB; i < NCPU; i++) {
		for (int k = 0; k < s_pend_reset_n[i]; k++) {
			if (s_pend_reset[i][k])
				b.in_reset[i] = 1;
			else if (b.in_reset[i]) {   // (the line released: the CPU reset, then it runs again)
				if (b.cpu_t[i] < b.t)
					b.cpu_t[i] = b.t;
				if (i == CPU_SUB) {
					m68k_bus_irq_reset();
					m68k_pulse_reset();
				} else {
					m6809_reset(&s_cpu[1]);
					s_cpu[1].cycles = b.cpu_t[i] / 4 + 4;   // (MAME: the reset vector fetch takes 4 clocks)
					b.cpu_t[i] = s_cpu[1].cycles * 4;
				}
				b.in_reset[i] = 0;
			}
		}
		s_pend_reset_n[i] = 0;
	}
}

static void run_6809(int i, int64_t target)
{
	m6809_t *c = &s_cpu[i == CPU_MAIN ? 0 : 1];
	if (b.in_reset[i]) {
		b.cpu_t[i] = target;
		c->cycles = target / 4;
		return;
	}
	const int64_t tc = (target + 3) / 4;   // (the CPU's clock: 6.144 MHz / 4)
	s_sync = 0;
	while (c->cycles < tc) {
		m6809_step(c);
		if (s_sync)
			break;
	}
	b.cpu_t[i] = c->cycles * 4;
}

static void run_68000(int64_t target)
{
	if (b.in_reset[CPU_SUB]) {
		b.cpu_t[CPU_SUB] = target;
		return;
	}
	const int64_t d = target - b.cpu_t[CPU_SUB];
	if (d > 0)
		b.cpu_t[CPU_SUB] += m68k_execute((int)d);
}

static void timeslice(int64_t target)
{
	if (b.cpu_t[CPU_MAIN] < target) {
		run_6809(CPU_MAIN, target);
		if (b.cpu_t[CPU_MAIN] < target)   // (a sync point)
			target = b.cpu_t[CPU_MAIN] > b.t ? b.cpu_t[CPU_MAIN] : b.t;
	}
	if (b.cpu_t[CPU_SUB] < target)
		run_68000(target);
	if (b.cpu_t[CPU_SOUND] < target)
		run_6809(CPU_SOUND, target);
	b.snd_frac += (uint64_t)(target - b.t);
	b.t = target;
	const int k = (int)(b.snd_frac / SND_DIV);
	if (k > 0) {
		b.snd_frac -= (uint64_t)k * SND_DIV;
		memset(s_mix, 0, (size_t)k * sizeof(s_mix[0]));
		namco_wsg_render(&s_wsg, s_mix, NULL, k, SND_RATE);
		for (int i = 0; i < k; i++)
			rbx_audio_put(s_mix[i]);
	}
	apply_pending();
}

static void tp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int64_t start = b.t;
	for (int line = 0; line < LINES; line++) {
		const int64_t end = start + (int64_t)(line + 1) * LINE_CLK;
		while (b.t < end) {
			int64_t target = end;
			if (b.snd_irq_next > b.t && b.snd_irq_next < target)
				target = b.snd_irq_next;
			timeslice(target);
			if (b.t == b.snd_irq_next) {   // irq0_line_hold
				m6809_hold_irq(&s_cpu[1]);
				b.snd_irq_next += SOUND_IRQ_PERIOD;
			}
		}
		if (line == LINES - VIS_H - 1)   // (the line 0 timer, 40 lines after the vblank's start: the I/O chips run)
			for (int k = 0; k < 3; k++)
				if (!namcoio_read_reset_line(&s_io[k]))
					namcoio_run(&s_io[k]);
	}
	// the vblank's start (scanline 224): the frame drawn, the main CPU's IRQ, the 68000's level 6
	vblank_capture();
	if (b.main_irq_enable)
		m6809_hold_irq(&s_cpu[0]);
	if (b.sub_irq_enable)
		m68k_bus_hold_irq(6);
}

// ---- init / reset ----
static void tp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_subram, 0, SUBRAM_SIZE);
	memset(s_bgvram, 0, BGVRAM_SIZE);
	s_sync = 0;
	memset(s_pend_reset_n, 0, sizeof(s_pend_reset_n));
	for (int i = 0; i < 2; i++) {
		m6809_set_irq(&s_cpu[i], 0);
		m6809_reset(&s_cpu[i]);
		s_cpu[i].cycles = 4;   // (MAME: the reset vector fetch takes 4 clocks)
	}
	b.cpu_t[CPU_MAIN] = 16;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	b.in_reset[CPU_SUB] = b.in_reset[CPU_SOUND] = 1;   // (machine_reset: both held)
	b.snd_irq_next = SOUND_IRQ_PERIOD;
	namco_wsg_init(&s_wsg, NAMCO_WSG_TYPE_15XX, MASTER / 256, 0, s_wave, 256);
	for (int k = 0; k < 3; k++)
		namcoio_reset(&s_io[k]);
}

static void tp_exit(void);

static void build_palette(void)   // toypop_palette
{
	uint32_t rgb[256];
	for (int i = 0; i < 256; i++) {
		int c[3];
		for (int k = 0; k < 3; k++) {
			const int v = s_proms[i + k * 0x100];
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		rgb[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
	}
	for (int i = 0; i < 256; i++) {
		s_ind[i] = (uint8_t)((s_proms[i + 0x300] & 0x0f) | 0x70);         // characters
		s_ind[i + 256] = (uint8_t)((s_proms[i + 0x300] & 0x0f) | 0xf0);
		s_ind[i + 512] = s_proms[i + 0x500];                               // sprites
	}
	for (int i = 0; i < 16; i++) {   // background
		s_ind[768 + i] = (uint8_t)(0x60 + i);
		s_ind[768 + 16 + i] = (uint8_t)(0xe0 + i);
	}
	for (int i = 0; i < NPENS; i++)
		s_pal[i] = rgb[s_ind[i]];
}

static void map_pages(m6809_t *c, int first, int n, uint8_t *mem)
{
	for (int p = 0; p < n; p++)
		c->rpage[first + p] = c->wpage[first + p] = mem + p * 256;
}

static int tp_init(const rbx_game *g)
{
	uint32_t main_size, snd_size, sub_size, tiles_size, spr_size, proms_size, wave_size;
	s_m = !strcmp(g->machine, "toypop") ? M_TOYPOP : M_LIBLRABL;
	s_mainrom = rbx_region("maincpu", &main_size);
	s_sndrom = rbx_region("soundcpu", &snd_size);
	uint8_t *sub = rbx_region("sub", &sub_size);
	uint8_t *tiles = rbx_region("tiles", &tiles_size);
	uint8_t *sprites = rbx_region("sprites", &spr_size);
	s_proms = rbx_region("proms", &proms_size);
	s_wave = rbx_region("namco", &wave_size);
	if (!s_mainrom || main_size < 0x8000 || !s_sndrom || snd_size < 0x2000 || !sub || sub_size < 0x8000 || !tiles ||
	    tiles_size < 0x2000 || !sprites || spr_size < 0x4000 || !s_proms || proms_size < 0x600 || !s_wave ||
	    wave_size < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_chr = (uint8_t *)malloc(512 * 64);
	s_spr = (uint8_t *)malloc(256 * 256);
	s_snap = (snap_t *)calloc(1, sizeof(snap_t));
	s_subrom = (uint8_t *)malloc(0x8000);
	s_subram = (uint8_t *)calloc(1, SUBRAM_SIZE);
	s_bgvram = (uint8_t *)calloc(1, BGVRAM_SIZE);
	if (!s_chr || !s_spr || !s_snap || !s_subrom || !s_subram || !s_bgvram) {
		tp_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	for (uint32_t t = 0; t < 512; t++)   // charlayout: 8x8 2bpp, planes at bits 0 / 4, pixels 0-3 from byte 8
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint8_t v = tiles[t * 16 + (uint32_t)((x < 4 ? 8 : 0) + y)];
				const int k = x & 3;
				s_chr[t * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)((((v >> (7 - k)) & 1) << 1) | ((v >> (3 - k)) & 1));
			}
	for (uint32_t t = 0; t < 256; t++)   // spritelayout: 4-pixel columns of 8 bytes, rows 8-15 32 bytes on
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				const uint8_t v = sprites[t * 64 + (uint32_t)((x >> 2) * 8 + (y & 7) + (y >> 3) * 32)];
				const int k = x & 3;
				s_spr[t * 256 + (uint32_t)(y * 16 + x)] = (uint8_t)((((v >> (7 - k)) & 1) << 1) | ((v >> (3 - k)) & 1));
			}
	build_palette();
	s_port_coins = rbx_port_find("COINS");
	s_port_p1r = rbx_port_find("P1_RIGHT");
	s_port_p2r = rbx_port_find("P2_RIGHT");
	s_port_buttons = rbx_port_find("BUTTONS");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_p1l = rbx_port_find("P1_LEFT");
	s_port_p2l = rbx_port_find("P2_LEFT");
	s_port_service = rbx_port_find("SERVICE");

	memset(&b, 0, sizeof(b));
	memset(&s_wsg, 0, sizeof(s_wsg));
	// the main CPU: txvram, spriteram, sharedram, the ROM at 0x8000 (its writes go to the halt controls)
	m6809_t *c = &s_cpu[0];
	m6809_init(c);
	rbx_cheat_prefer_cpu(c);   // cheats target this 6809 (MAME maincpu), not the 68000 on the shared bus
	c->read = main_r;
	c->write = main_w;
	map_pages(c, 0x00, 0x08, b.txvram);
	map_pages(c, 0x08, 0x18, b.spriteram);
	map_pages(c, 0x28, 0x08, b.sharedram);
	for (int p = 0; p < 0x80; p++)
		c->rpage[0x80 + p] = s_mainrom + p * 256;
	// the sound CPU: the 15XX's shared RAM past its register page, the ROM at 0xe000
	c = &s_cpu[1];
	m6809_init(c);
	c->read = snd_r;
	c->write = snd_w;
	for (int p = 1; p < 4; p++)
		c->rpage[p] = c->wpage[p] = s_wsg.ram + p * 256;
	for (int p = 0; p < 0x20; p++)
		c->rpage[0xe0 + p] = s_sndrom + p * 256;
	if (s_m == M_LIBLRABL)   // (the main CPU's window on the 15XX: 0x6000-0x63ff)
		for (int p = 1; p < 4; p++)
			s_cpu[0].rpage[0x60 + p] = s_cpu[0].wpage[0x60 + p] = s_wsg.ram + p * 256;
	else   // (0x6800-0x6bff)
		for (int p = 1; p < 4; p++)
			s_cpu[0].rpage[0x68 + p] = s_cpu[0].wpage[0x68 + p] = s_wsg.ram + p * 256;
	// the 68000
	memcpy(s_subrom, sub, 0x8000);
	m68k_bus_swap16(s_subrom, 0x8000);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x007fff, s_subrom, 0x8000, 1, 0);
	m68k_bus_map(0x080000, 0x0bffff, s_subram, SUBRAM_SIZE, 1, 1);
	m68k_bus_map(0x190000, 0x1dffff, s_bgvram, BGVRAM_SIZE, 1, 1);
	m68k_bus.read8 = sub_read8;
	m68k_bus.read16 = sub_read16;
	m68k_bus.write8 = sub_write8;
	m68k_bus.write16 = sub_write16;
	static const int types[3] = { NAMCOIO_58XX, NAMCOIO_56XX, NAMCOIO_56XX };
	for (int k = 0; k < 3; k++) {
		namcoio_init(&s_io[k], types[k]);
		s_io[k].in = io_in;
		s_io[k].out = io_out;
		s_io[k].ctx = (void *)(intptr_t)k;
	}
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		tp_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	tp_reset();
	return 0;
}

static void tp_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	free(s_chr);
	free(s_spr);
	free(s_snap);
	free(s_subrom);
	free(s_subram);
	free(s_bgvram);
	s_chr = s_spr = s_subrom = s_subram = s_bgvram = NULL;
	s_snap = NULL;
}

static int tp_state(void *ctx, int load)
{
	uint8_t cpu[1024];
	const uint32_t csize = m68k_context_size();
	if (csize > sizeof(cpu))
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	int rc = 0;
	rc |= rbx_state_io(ctx, "board", &b, sizeof(b));
	rc |= rbx_state_io(ctx, "cpu0", &s_cpu[0], M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "cpu1", &s_cpu[1], M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, 4);
	rc |= rbx_state_io(ctx, "subram", s_subram, SUBRAM_SIZE);
	rc |= rbx_state_io(ctx, "bgvram", s_bgvram, BGVRAM_SIZE);
	for (int k = 0; k < 3; k++) {
		static const char *const tags[3] = { "io0", "io1", "io2" };
		rc |= rbx_state_io(ctx, tags[k], &s_io[k], (uint32_t)NAMCOIO_STATE_SIZE);
	}
	rc |= rbx_state_io(ctx, "wsg", &s_wsg, (uint32_t)NAMCO_WSG_STATE_SIZE);
	if (rc)
		return -1;
	if (load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		s_sync = 0;
		memset(s_pend_reset_n, 0, sizeof(s_pend_reset_n));
	}
	return 0;
}

static int tp_save(void *ctx) { return tp_state(ctx, 0); }
static int tp_load(void *ctx) { return tp_state(ctx, 1); }
static int tp_supported(const char *machine) { return !strcmp(machine, "toypop") || !strcmp(machine, "liblrabl"); }

const rbx_driver rbx_drv_toypop = { "Namco Toypop", tp_init, tp_exit, tp_reset, tp_frame, tp_save, tp_load,
                                    tp_supported, tp_render, NULL };
