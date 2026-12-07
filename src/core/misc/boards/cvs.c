/*  Century CVS (Cosmos, Dark Warrior, Space Fortress, Video Eight Ball, Logger, Dazzler, Wall Street, Radar Zone,
    Outline, Gold Bug, Digger, Heart Attack, Hunchback, Superbike, Raiders, Hero, Hunchback Olympic). Ported from MAME
    0.289 src/mame/misc/cvs.cpp (BSD-3-Clause, copyright-holders: Mike Coates, Couriersud), with the parts of
    src/devices/machine/s2636.cpp (the Signetics 2636 PVI; BSD-3-Clause, copyright-holders: Vas Crabb),
    machine/clock.cpp (BSD-3-Clause, copyright-holders: hap), sound/beep.cpp (BSD-3-Clause, copyright-holders: Kevin
    Thacker) and sound/dac.cpp (BSD-3-Clause, copyright-holders: Aaron Giles) the board uses.
    Three Signetics 2650 (cpu/s2650): the main CPU at 1.79 MHz, a 32 x 32 character screen (ROM characters and up to 128
    RAM characters, 3 bpp, a PROM mapping each attribute's pens to 16 programmable colours), eight columns of which the
    middle five scroll, three S2636 PVIs (four objects each), the bullets, the stars and the collision register. Sound:
    a 2650 at 895 kHz writing an 8-bit DAC, a 4-bit DAC and the "beeper" triggers, a second 2650 feeding a TMS5100
    (sound/tms5110) with bits from the speech data ROM.
    This file is part of ReBOX. GPL-2.0-or-later.

    Timing as MAME's: a 50 Hz frame from vblank to vblank (the screen starts at vblank, the sense line high for its
    2.5 ms), the 380 Hz sense oscillator of the sound CPUs, the main CPU's slice ended at a sound command write (MAME's
    synchronize) and the sound CPUs brought to it; the 2650 looks at its IRQ line where MAME's does (each timeslice's
    start: the vblank, its end, the oscillator's edges and the command writes).
    The TMS5100 runs to the speech CPU's clock where MAME brings its stream up to date (the CTL and PDC writes, the
    status read) and at the frame's end, so the data ROM's address is read as MAME's stream reads it.
    Not done: the lamps.
*/
#include "../../rbx.h"
#include "../../cpu/s2650/s2650.h"
#include "../../sound/tms5110.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_HZ 1789772                // 14.318181 MHz / 8 (MAME's whole-Hz clock)
#define AUD_HZ 894886                  // 14.318181 MHz / 16: the sound CPUs (exactly half the main clock)
#define FPS_MHZ 50000
#define VBL_X100 447443                // the 2.5 ms vblank in main clocks x 100 (4474.43)
#define OSC_HZ 380                     // the sense oscillator
#define OUT_RATE 48000
#define OUT_PER_FRAME (OUT_RATE * 1000 / FPS_MHZ)
#define TMS_RATE 7750                  // 620 kHz / 80
#define TMS_RING 4096
#define VIS_W 240
#define VIS_H 248                      // lines 8 .. 255

enum { M_CVS, M_HUNCHBAKA, M_SUPERBIK, M_RAIDERS, M_HERO, M_HUNCHOLY, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "cvs", "cvs:hunchbaka", "cvs:superbik", "cvs:raiders", "cvs:hero",
	"cvs:huncholy" };
static int s_m;
static uint8_t *s_rom, *s_arom, *s_srom, *s_sdata, *s_tiles, *s_prom;
static uint32_t s_sdata_size;
static int s_port_in[4], s_port_dsw2, s_port_dsw3;
static uint8_t s_lut[256][8];          // attribute, pixel -> colour (the PROM, bits 0 and 2 swapped)
static uint16_t s_star_x[0x800];
static uint8_t s_star_y[0x800];
static int s_nstars;
static s2650_t s_main, s_aud, s_sp;
static tms5110_t s_tms;
static int s_pending;                  // (a sound command written: 0x100 | data)

// the S2636 PVI
typedef struct {
	uint8_t reg[0x100];
	int obj_cnt[4];
	uint8_t obj_disp[4], obj_dup[4];
} s2636_t;

static struct cvs_state {
	uint8_t ram[0x400], bullet[0x100], color_ram[0x400], video_ram[0x400], pal[16];
	uint8_t char_ram[3 * 0x800];
	s2636_t pvi[3];
	uint8_t aram[0x80];
	uint8_t view, prot_counter, char_mode, audio_command, scroll_reg, collision, stars_on, main_irq;
	uint16_t char_page, speech_addr, stars_scroll;
	uint8_t dac4[4], sh_trig[4], dac8, tms_ctl[3];
	uint8_t beep_on[3], beep_half;     // (beep 2's output gain halved)
	int32_t beep_incr[3];
	int8_t beep_sig[3];
	uint32_t beep_freq[3];
	int64_t frame;                     // frames run (this one starts at vblank `frame`)
	int64_t vbl;                       // the main clock of this frame's vblank start
	// sound output: positions in audio clocks x OUT_RATE (an output sample is AUD_HZ of them)
	int64_t out_pos, out_n, acc8, acc4;
	int64_t tms_done;                  // TMS5100 samples made
	uint8_t state_end;
} b;

static int16_t *s_tms_ring;
static float *s_mix;                   // (this frame's output samples before the TMS5100's are added)
static int s_mix_n;
#define MIX_CAP 2048

// the drawing buffers
static uint8_t *s_bg, *s_coll;         // the characters (colours) and their collision pens, 256 x 256
static uint8_t *s_pvi_bm;              // the three PVIs' lines, 256 x 256 each
static struct snap {
	uint8_t px[VIS_W * VIS_H];
	uint8_t pal[16];
} *s_snap;

static inline uint8_t pal2bit(uint8_t v) { v &= 3; return (uint8_t)(v << 6 | v << 4 | v << 2 | v); }
static inline uint8_t pal3bit(uint8_t v) { v &= 7; return (uint8_t)(v << 5 | v << 2 | v >> 1); }

// ---- the S2636 ----
static void pvi_mask(int *o) { *o &= ((*o & 0xc0) == 0xc0) ? 0xcf : 0xff; }
static uint8_t pvi_read(s2636_t *p, int o)
{
	pvi_mask(&o);
	const uint8_t v = p->reg[o];
	if (o == 0xca || o == 0xcb)   // (the collision / completion / VRESET flags reset on a read)
		p->reg[o] = 0;
	return v;
}
static void pvi_write(s2636_t *p, int o, uint8_t v) { pvi_mask(&o); p->reg[o] = v; }

static const int s_offs_obj[4] = { 0x000, 0x010, 0x020, 0x040 };
static const int s_score_x[2][4] = { { 48, 64, 96, 112 }, { 48, 64, 80, 96 } };
static const int s_score_y[2] = { 20, 200 };
static const uint16_t s_score_font[16][5] = {
	{ 0x0fff, 0x0f0f, 0x0f0f, 0x0f0f, 0x0fff }, { 0x0f00, 0x0f00, 0x0f00, 0x0f00, 0x0f00 },
	{ 0x0fff, 0x0f00, 0x0fff, 0x000f, 0x0fff }, { 0x0fff, 0x0f00, 0x0fff, 0x0f00, 0x0fff },
	{ 0x0f0f, 0x0f0f, 0x0fff, 0x0f00, 0x0f00 }, { 0x0fff, 0x000f, 0x0fff, 0x0f00, 0x0fff },
	{ 0x0fff, 0x000f, 0x0fff, 0x0f0f, 0x0fff }, { 0x0fff, 0x0f00, 0x0f00, 0x0f00, 0x0f00 },
	{ 0x0fff, 0x0f0f, 0x0fff, 0x0f0f, 0x0fff }, { 0x0fff, 0x0f0f, 0x0fff, 0x0f00, 0x0fff },
};
#define PVI_YOFF (-5)
#define PVI_XOFF (-26)
#define VIS_MINY 8
#define VIS_MAXY 255
#define VIS_MAXX 239

// update(): the visible lines into bm (256 x 256), MAME's render_next_line
static void pvi_update(s2636_t *p, uint8_t *bm)
{
	int vrst = 1, vis_line = 0;
	uint8_t *const reg = p->reg;
	for (int line = VIS_MINY; line <= VIS_MAXY; line++, vis_line++) {
		uint8_t *row = bm + line * 256;
		memset(row, 0, 256);
		if (vrst) {   // the first visible line: latch the objects' vertical positions, clear the flags
			for (int i = 0; i < 4; i++) {
				p->obj_cnt[i] = reg[s_offs_obj[i] + 0x0c] + PVI_YOFF;
				p->obj_disp[i] = 0;
				p->obj_dup[i] = 0;
			}
			reg[0xca] = 0;
			reg[0xcb] = 0;
			vrst = 0;
			vis_line = 0;
		}
		for (int i = 0; i < 4; i++) {
			if (!p->obj_cnt[i]) {
				p->obj_cnt[i] = 10 << 3;
				p->obj_disp[i] = 1;
			}
			if (p->obj_disp[i]) {
				const int scale = (reg[0xc0] >> (2 * i)) & 3;
				const int obj_inc = 1 << (3 - scale);
				p->obj_cnt[i] -= obj_inc;
				const uint8_t obj_bits = reg[s_offs_obj[i] + 10 - 1 - (p->obj_cnt[i] >> 3)];
				const uint8_t color = (uint8_t)((reg[0xc1 + (i >> 1)] >> ((i & 1) ? 0 : 3)) & 7);
				const uint8_t obj_clr = (uint8_t)(color | 0x08 | (0x10 << i));
				const int h = reg[s_offs_obj[i] + (p->obj_dup[i] ? 0x0b : 0x0a)] + PVI_XOFF;
				for (int x = 0, col = h; (8 << 3) > x && VIS_MAXX >= col;) {
					if (((obj_bits << (x >> 3)) & 0x80) && col >= 0)
						row[col] |= obj_clr;
					x += obj_inc;
					col++;
				}
				if (!p->obj_cnt[i]) {   // the object done: flag it, count down to its duplicate
					reg[0xca] |= (uint8_t)(0x01 << (3 - i));
					p->obj_cnt[i] = 1 + reg[s_offs_obj[i] + 0x0d];
					p->obj_disp[i] = 0;
					p->obj_dup[i] = 1;
				}
			} else
				p->obj_cnt[i]--;
		}
		// the score
		const uint8_t bg_clr = reg[0xc6] & 7;
		const int score_row = vis_line - PVI_YOFF - s_score_y[reg[0xc3] & 1];
		if (score_row >= 0 && score_row < 20) {
			const int *sx = s_score_x[(reg[0xc3] >> 1) & 1];
			for (int i = 0; i < 4; i++) {
				const int digit = (reg[0xc8 + (i >> 1)] >> ((i & 1) ? 0 : 4)) & 0x0f;
				uint16_t bits = s_score_font[digit][score_row >> 2];
				int col = sx[i] + PVI_XOFF;
				while (bits && VIS_MAXX >= col) {
					if (bits & 1)
						row[col] |= (uint8_t)(bg_clr | 0x08);
					bits >>= 1;
					col++;
				}
			}
		}
		// the background pattern
		const int bg_enable = (reg[0xc6] & 0x08) != 0;
		const int bg_row = vis_line - PVI_YOFF - 20;
		const int bg_draw = bg_enable && bg_row >= 0 && bg_row < 200;
		// (MAME computes these for any row: C's division and remainder of a negative row, its table reads in range)
		const int vbar = 0x80 + ((bg_row / 20) << 2) + (((bg_row % 20) >= 2) ? 2 : 0);
		const int hbar = 0xa8 + (bg_row / 40);
		const uint16_t vbar_bits = (uint16_t)((reg[vbar & 0xff] << 8) | reg[(vbar + 1) & 0xff]);
		const uint8_t hbar_bits = reg[hbar & 0xff];
		const int stretch = (hbar_bits >> ((((bg_row % 40) >= 20) ? 3 : 0) +
		                    (((bg_row % 20) >= 11) ? 2 : ((bg_row % 20) >= 2) ? 1 : 0))) & 1;
		const int hbar_w = stretch ? 8 : (0xc0 == (hbar_bits & 0xc0)) ? 4 : (0x40 == (hbar_bits & 0xc0)) ? 2 : 1;
		const uint8_t scrn_clr = bg_enable ? (uint8_t)((reg[0xc6] >> 4) & 7) : 0;
		for (int col = 0; col <= VIS_MAXX; col++) {
			const uint8_t px = row[col];
			if (px & 0xf0) {
				if ((px & 0x10) && (px & 0x20)) reg[0xcb] |= 0x20;
				if ((px & 0x10) && (px & 0x40)) reg[0xcb] |= 0x10;
				if ((px & 0x10) && (px & 0x80)) reg[0xcb] |= 0x08;
				if ((px & 0x20) && (px & 0x40)) reg[0xcb] |= 0x04;
				if ((px & 0x20) && (px & 0x80)) reg[0xcb] |= 0x02;
				if ((px & 0x40) && (px & 0x80)) reg[0xcb] |= 0x01;
			}
			const int bg_col = col - PVI_XOFF - 32;
			int bg = 0;
			if (bg_draw && bg_col >= 0 && bg_col < 128) {
				bg = (vbar_bits >> (15 - (bg_col >> 3))) & 1;
				if (bg && !(hbar_w > (bg_col & 7)))
					bg = 0;
			}
			if (bg) {
				if (px & 0x10) reg[0xca] |= 0x80;
				if (px & 0x20) reg[0xca] |= 0x40;
				if (px & 0x40) reg[0xca] |= 0x20;
				if (px & 0x80) reg[0xca] |= 0x10;
				if (!(px & 0x08)) row[col] = bg_clr;
			} else if (!(px & 0x08))
				row[col] = scrn_clr;
			row[col] &= 0x0f;
		}
	}
}

// ---- the stars ----
static void init_stars(void)
{
	uint32_t gen = 0;
	s_nstars = 0;
	for (int y = 0; y < 256; y++)
		for (int x = 0; x < 480; x++) {
			gen <<= 1;
			gen |= ((~gen >> 17) & 1) ^ ((gen >> 5) & 1);
			if ((gen & 0x100fe) == 0xfe && s_nstars != 0x800) {
				s_star_x[s_nstars] = (uint16_t)x;
				s_star_y[s_nstars] = (uint8_t)y;
				s_nstars++;
			}
		}
}

// ---- the screen (MAME's screen_update, at vblank: the collisions are the main CPU's to read) ----
static void screen_update(void)
{
	static const int ram_start[4] = { 0xe0, 0xc0, 0x100, 0x80 };
	rbx_video_wait_idle();
	uint8_t *out = s_snap->px;
	for (int i = 0; i < 16; i++)
		s_snap->pal[i] = b.pal[i];
	// the characters and their collision pens
	const int rs = ram_start[b.char_mode];
	for (int offs = 0; offs < 0x400; offs++) {
		const uint8_t code = b.video_ram[offs], color = b.color_ram[offs];
		const int x = (offs & 31) << 3, y = (offs >> 5) << 3;
		const uint8_t *pl = code < rs ? s_tiles : b.char_ram;
		const uint8_t cmask = (color & 0x80) ? 6 : ((color & 3) == 3) ? 4 : ((color & 1) == 0) ? 2 : 0;
		const uint8_t *lut = s_lut[color];
		for (int r = 0; r < 8; r++) {
			const uint8_t p0 = pl[code * 8 + r], p1 = pl[0x800 + code * 8 + r], p2 = pl[0x1000 + code * 8 + r];
			uint8_t *d = s_bg + (y + r) * 256 + x, *dc = s_coll + (y + r) * 256 + x;
			for (int px = 0; px < 8; px++) {
				const int sh = 7 - px;
				const int pen = ((p0 >> sh) & 1) << 2 | ((p1 >> sh) & 1) << 1 | ((p2 >> sh) & 1);
				d[px] = lut[pen];
				dc[px] = (uint8_t)(pen & cmask);
			}
		}
	}
	for (int k = 0; k < 3; k++)
		pvi_update(&b.pvi[k], s_pvi_bm + k * 65536);
	const uint8_t *p0b = s_pvi_bm, *p1b = s_pvi_bm + 65536, *p2b = s_pvi_bm + 131072;
	// the columns: 1-5 scroll
	for (int y = VIS_MINY; y <= VIS_MAXY; y++) {
		uint8_t *o = out + (y - VIS_MINY) * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int c = x >> 5;
			const int sy = (c >= 1 && c <= 5) ? ((y - b.scroll_reg) & 255) : y;
			o[x] = s_bg[sy * 256 + x];
		}
	}
	// the bullets
	for (int y = 8; y < 256; y++) {
		if (!b.bullet[y])
			continue;
		for (int ct = 0; ct < 4; ct++) {
			const int bx = 255 - 7 - b.bullet[y] - ct;
			if (bx < 0 || bx > VIS_MAXX)
				continue;
			const int i = y * 256 + bx;
			if (p0b[i] || p1b[i] || p2b[i])
				b.collision |= 0x08;
			const int c = bx >> 5;
			const int sy = (c >= 1 && c <= 5) ? ((y - b.scroll_reg) & 255) : y;
			if (s_coll[sy * 256 + bx])
				b.collision |= 0x80;
			out[(y - VIS_MINY) * VIS_W + bx] = 7;
		}
	}
	// the PVIs' objects and their collisions
	for (int y = VIS_MINY; y <= VIS_MAXY; y++) {
		uint8_t *o = out + (y - VIS_MINY) * VIS_W;
		const uint8_t *r0 = p0b + y * 256, *r1 = p1b + y * 256, *r2 = p2b + y * 256;
		for (int x = 0; x < VIS_W; x++) {
			const uint8_t a = r0[x], bb = r1[x], cc = r2[x];
			const uint8_t pix = a | bb | cc;
			if (!(pix & 0x08))
				continue;
			o[x] = (uint8_t)((pix & 7) | 8);
			const int d0 = (a & 8) != 0, d1 = (bb & 8) != 0, d2 = (cc & 8) != 0;
			if (d0 && d1) b.collision |= 0x01;
			if (d1 && d2) b.collision |= 0x02;
			if (d0 && d2) b.collision |= 0x04;
			const int col = x >> 5;
			const int sy = (col >= 1 && col <= 5) ? ((y - b.scroll_reg) & 255) : y;
			if (s_coll[sy * 256 + x]) {
				if (d0) b.collision |= 0x10;
				if (d1) b.collision |= 0x20;
				if (d2) b.collision |= 0x40;
			}
		}
	}
	// the stars
	if (b.stars_on)
		for (int i = 0; i < s_nstars; i++) {
			const uint8_t x = (uint8_t)(((s_star_x[i] + b.stars_scroll) >> 1) % 240);
			const uint8_t y = s_star_y[i];
			if (((y >> 4) ^ (x >> 5)) & 1) {
				if (x <= VIS_MAXX && y >= VIS_MINY) {
					uint8_t *o = out + (y - VIS_MINY) * VIS_W + x;
					if (*o == 0)
						*o = 7;
				}
			}
		}
	rbx_video_frame_done();
}

static void cvs_render(void)
{
	for (int i = 0; i < 16; i++) {
		const uint8_t p = (uint8_t)~s_snap->pal[i];
		rbx_video.palette[i] = (uint32_t)pal2bit(p) << 16 | (uint32_t)pal3bit(p >> 2) << 8 | pal3bit(p >> 5);
	}
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < VIS_H; y++) {
		const uint8_t *s = s_snap->px + y * VIS_W;
		uint16_t *d = bm + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[x];
	}
}

// ---- sound ----
// the TMS5100's samples up to a sound CPU clock
static void tms_update(int64_t acyc)
{
	const int64_t due = (int64_t)(((uint64_t)acyc * TMS_RATE) / AUD_HZ);
	while (b.tms_done < due) {
		int16_t v;
		tms5110_process(&s_tms, &v, 1);
		s_tms_ring[b.tms_done & (TMS_RING - 1)] = v;
		b.tms_done++;
	}
}

static int speech_bit(void *user)
{
	(void)user;
	b.speech_addr &= (uint16_t)(s_sdata_size * 8 - 1);
	const int bit = (s_sdata[b.speech_addr >> 3] >> (b.speech_addr & 7)) & 1;
	b.speech_addr++;
	return bit;
}

// a beeper's mean over an output sample (MAME's stream at 48000 x 32 Hz, the wave restarted at each change)
static float beep_out(int i)
{
	if (!b.beep_on[i] || !b.beep_freq[i])
		return 0.0f;
	const int32_t f = (int32_t)b.beep_freq[i], half = OUT_RATE * 32 / 2;
	int sum = 0;
	for (int n = 32; n > 0;) {
		// the samples before the next flip: incr - k f < 0 at k = incr / f + 1
		const int32_t k = b.beep_incr[i] / f + 1;
		if (k > n) {
			sum += b.beep_sig[i] * n;
			b.beep_incr[i] -= f * n;
			break;
		}
		sum += b.beep_sig[i] * (k - 1);
		b.beep_incr[i] -= f * k;
		while (b.beep_incr[i] < 0) {
			b.beep_incr[i] += half;
			b.beep_sig[i] = (int8_t)-b.beep_sig[i];
		}
		sum += b.beep_sig[i];
		n -= k;
	}
	return (float)sum / 32.0f;
}

// the output samples (the DACs integrated, the beepers) up to a sound CPU clock
static void snd_advance(int64_t acyc)
{
	const int64_t to = acyc * OUT_RATE;
	while ((b.out_n + 1) * (int64_t)AUD_HZ <= to) {
		const int64_t end = (b.out_n + 1) * (int64_t)AUD_HZ, dt = end - b.out_pos;
		b.acc8 += dt * b.dac8;
		b.acc4 += dt * (b.dac4[0] | b.dac4[1] << 1 | b.dac4[2] << 2 | b.dac4[3] << 3);
		const double v8 = (double)b.acc8 / AUD_HZ, v4 = (double)b.acc4 / AUD_HZ;
		float v = (float)((-1.0 + 2.0 * v8 / 255.0) * 0.15 + (-1.0 + 2.0 * v4 / 15.0) * 0.20);
		v += (beep_out(0) + beep_out(1)) * 0.15f + beep_out(2) * 0.075f * (b.beep_half ? 0.5f : 1.0f);
		if (s_mix_n < MIX_CAP)
			s_mix[s_mix_n++] = v;
		b.acc8 = b.acc4 = 0;
		b.out_pos = end;
		b.out_n++;
	}
	const int64_t dt = to - b.out_pos;
	if (dt > 0) {
		b.acc8 += dt * b.dac8;
		b.acc4 += dt * (b.dac4[0] | b.dac4[1] << 1 | b.dac4[2] << 2 | b.dac4[3] << 3);
		b.out_pos = to;
	}
}

static void beep_set_state(int i, int on)
{
	if (b.beep_on[i] == (on != 0))
		return;
	b.beep_on[i] = (uint8_t)(on != 0);
	b.beep_incr[i] = 0;
	b.beep_sig[i] = 1;
}

static void beep_set_clock(int i, uint32_t f)
{
	if (b.beep_freq[i] == f)
		return;
	b.beep_freq[i] = f;
	b.beep_incr[i] = 0;
	b.beep_sig[i] = 1;
}

// ---- the main CPU ----
static inline int64_t vbl_at(int64_t k) { return (k * MAIN_HZ + 49) / 50; }

static uint8_t charram_r(int which, int o) { return b.char_ram[(which * 0x800) | 0x400 | b.char_page | o]; }
static void charram_w(int which, int o, uint8_t v) { b.char_ram[(which * 0x800) | 0x400 | b.char_page | o] = v; }

static uint8_t main_r(void *ctx, uint16_t a)
{
	(void)ctx;
	switch (s_m) {
	case M_SUPERBIK:
		if (a == 0x73f1 || a == 0x73f2) {
			b.prot_counter++;
			return ((b.prot_counter & 0x0f) == 0x02) ? 0 : 0xff;
		}
		break;
	case M_HERO:
		if (a >= 0x73f0 && a <= 0x73ff) {
			switch (a) {
			case 0x73f0: return 0xff;
			case 0x73f1: return 0;
			case 0x73f2: return 0xff & 0x7e;
			case 0x73f9: return 0x00;
			case 0x73fe: return 0xff;
			}
			return s_rom[a];
		}
		break;
	case M_HUNCHOLY:
		if (a == 0x6ff1 || a == 0x6ff2) {
			if (a == 0x6ff2) {
				b.prot_counter++;
				return ((b.prot_counter & 0x0f) == 0x01) ? 0 : 0xff;
			}
			return 0;
		}
		break;
	case M_RAIDERS:
		if ((a & 0x3fff) >= 0x3400 && (a & 0x3fff) <= 0x3bff)
			return 0;
		break;
	}
	const int m = a & 0x1fff;
	if (m < 0x1400)
		return s_rom[a];
	if (m >= 0x1c00)
		return b.ram[m - 0x1c00];
	const int o = m - 0x1400;
	if (!b.view) {
		if (o < 0x100) return b.bullet[o];
		if (o < 0x200) return pvi_read(&b.pvi[2], o & 0xff);
		if (o < 0x300) return pvi_read(&b.pvi[1], o & 0xff);
		if (o < 0x400) return pvi_read(&b.pvi[0], o & 0xff);
		return b.color_ram[o - 0x400];
	}
	if (o < 0x100) return b.pal[o & 15];
	if (o < 0x200) return charram_r(2, o & 0xff);
	if (o < 0x300) return charram_r(1, o & 0xff);
	if (o < 0x400) return charram_r(0, o & 0xff);
	return b.video_ram[o - 0x400];
}

static void main_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (s_m == M_RAIDERS && (a & 0x3fff) >= 0x3400 && (a & 0x3fff) <= 0x3bff)
		return;
	const int m = a & 0x1fff;
	if (m < 0x1400)
		return;
	if (m >= 0x1c00) {
		b.ram[m - 0x1c00] = v;
		return;
	}
	const int o = m - 0x1400;
	if (!b.view) {
		if (o < 0x100) b.bullet[o] = v;
		else if (o < 0x200) pvi_write(&b.pvi[2], o & 0xff, v);
		else if (o < 0x300) pvi_write(&b.pvi[1], o & 0xff, v);
		else if (o < 0x400) pvi_write(&b.pvi[0], o & 0xff, v);
		else b.color_ram[o - 0x400] = v;
		return;
	}
	if (o < 0x100) b.pal[o & 15] = v;
	else if (o < 0x200) charram_w(2, o & 0xff, v);
	else if (o < 0x300) charram_w(1, o & 0xff, v);
	else if (o < 0x400) charram_w(0, o & 0xff, v);
	else b.video_ram[o - 0x400] = v;
}

static uint8_t main_data_r(void *ctx, int port)
{
	(void)ctx;
	if (port == 0)
		return b.collision;
	b.collision = 0;   // (collision_clear_r)
	return 0;
}

static void main_data_w(void *ctx, int port, uint8_t v)
{
	(void)ctx;
	if (port == 1) {   // video_fx_w (the lamps not done)
		b.stars_on = v & 1;
		return;
	}
	if (v != b.audio_command) {   // audio_command_w: synchronize (the main CPU's slice ends here)
		s_pending = 0x100 | v;
		s_main.target = s_main.cycles;
	}
}

static uint8_t main_io_r(void *ctx, uint8_t o)
{
	(void)ctx;
	b.char_mode = (o >> 4) & 3;
	b.char_page = (uint16_t)((o << 2) & 0x300);
	switch (o & 0x0f) {
	case 0x00: return (uint8_t)rbx_port_read(s_port_in[0]);
	case 0x02: return (uint8_t)rbx_port_read(s_port_in[1]);
	case 0x03: return (uint8_t)rbx_port_read(s_port_in[2]);
	case 0x04: return (uint8_t)rbx_port_read(s_port_in[3]);
	case 0x06: return (uint8_t)rbx_port_read(s_port_dsw3);
	case 0x07: return (uint8_t)rbx_port_read(s_port_dsw2);
	}
	return 0;
}

static void main_io_w(void *ctx, uint8_t o, uint8_t v) { (void)ctx; (void)o; b.scroll_reg = (uint8_t)(255 - v); }
static int main_sense(void *ctx) { (void)ctx; return (s_main.cycles - b.vbl) * 100 < VBL_X100; }
static void main_flag(void *ctx, int state) { (void)ctx; b.view = (uint8_t)state; }
static uint8_t main_intack(void *ctx) { (void)ctx; b.main_irq = 0; s2650_set_irq(&s_main, 0); return 0x03; }

// ---- the sound CPUs ----
static int osc_sense(void *ctx)   // the 380 Hz oscillator at a sound CPU's clock (low first)
{
	const s2650_t *c = (const s2650_t *)ctx;
	return (int)(((uint64_t)c->cycles * (2 * OSC_HZ) / AUD_HZ) & 1);
}

static uint8_t aud_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x1000) return s_arom[a];
	if (a >= 0x1000 && a < 0x1080) return b.aram[a - 0x1000];
	if (a == 0x1800) return b.audio_command;
	return 0;
}

static void aud_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x1000 && a < 0x1080) {
		b.aram[a - 0x1000] = v;
		return;
	}
	if (a == 0x1840) {   // the 8-bit DAC (and the 8038's frequency)
		snd_advance(s_aud.cycles);
		b.dac8 = v;
		beep_set_clock(2, (uint32_t)v * 4);
	} else if (a >= 0x1880 && a <= 0x1883) {
		snd_advance(s_aud.cycles);
		b.dac4[a - 0x1880] = (uint8_t)(v >> 7);
	} else if (a >= 0x1884 && a <= 0x1887) {
		const int o = a - 0x1884;
		snd_advance(s_aud.cycles);
		b.sh_trig[o] = v & 1;
		if (o != 1)
			beep_set_state(o == 0 ? 2 : (o & 1), v & 1);
		else
			b.beep_half = v & 1;
	}
}

static uint8_t aud_intack(void *ctx) { (void)ctx; s2650_set_irq(&s_aud, 0); return 0x03; }

static uint8_t sp_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x800) return s_srom[a];
	if (a == 0x1d80) {   // speech_command_r: bit 7 the TMS status (active low)
		tms_update(s_sp.cycles);
		return (uint8_t)((((tms5110_ctl_r(&s_tms) ^ 1) << 7) | (b.audio_command & 0x7f)) & 0xff);
	}
	return 0;
}

static void sp_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a == 0x1d00)
		b.speech_addr = (uint16_t)((b.speech_addr & 0xf800) | (v << 3));
	else if (a == 0x1d40)
		b.speech_addr = (uint16_t)((b.speech_addr & 0x07ff) | (v << 11));
	else if (a >= 0x1ddc && a <= 0x1dde) {
		b.tms_ctl[a - 0x1ddc] = (uint8_t)((~v >> 7) & 1);
		const uint8_t ctl = (uint8_t)((b.tms_ctl[1] << 1) | (b.tms_ctl[2] << 2) | (b.tms_ctl[1] << 3));
		tms_update(s_sp.cycles);
		tms5110_ctl_w(&s_tms, ctl);
	} else if (a == 0x1ddf) {
		tms_update(s_sp.cycles);
		tms5110_pdc_w(&s_tms, (~v >> 7) & 1);
	}
}

// ---- the frame ----
// a timeslice to main clock `end`: the main CPU, then the sound CPUs to where it stopped; a sound command written
// ends it there (MAME's synchronize) and reaches the sound CPUs after they caught up
static void run_slice(int64_t end)
{
	for (;;) {
		s_pending = 0;
		s2650_run(&s_main, end);
		const int64_t mt = s_pending ? s_main.cycles : end;
		s2650_run(&s_aud, mt / 2);
		s2650_run(&s_sp, mt / 2);
		if (!s_pending)
			break;
		const uint8_t v = (uint8_t)s_pending;
		snd_advance(s_aud.cycles);
		if (~b.audio_command & v & 0x80)
			s2650_set_irq(&s_aud, 1);
		b.audio_command = v;
		if (s_main.cycles >= end)
			break;
	}
}

static void cvs_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	s_mix_n = 0;
	const int64_t v0 = b.vbl, v1 = vbl_at(b.frame + 1);
	const int64_t vend = v0 + (VBL_X100 + 99) / 100;
	int64_t t = v0;
	while (t < v1) {
		int64_t nb = v1;
		if (vend > t && vend < nb)
			nb = vend;
		// the oscillator's next edge (main clocks: edge j at j x MAIN_HZ / 760)
		const int64_t j = (t * (2 * OSC_HZ)) / MAIN_HZ + 1;
		const int64_t edge = (j * MAIN_HZ + 2 * OSC_HZ - 1) / (2 * OSC_HZ);
		if (edge < nb)
			nb = edge;
		run_slice(nb);
		t = nb;
	}
	// vblank: the screen update, then the IRQ and the stars' scroll
	screen_update();
	b.main_irq = 1;
	s2650_set_irq(&s_main, 1);
	b.stars_scroll = (uint16_t)((b.stars_scroll + 1) % 480);
	b.frame++;
	b.vbl = v1;
	// the sound: the TMS5100 to the frame's end, added to the other outputs (held at its 7750 Hz)
	tms_update(v1 / 2);
	snd_advance(v1 / 2);
	const int64_t first = b.out_n - s_mix_n;
	for (int i = 0; i < s_mix_n; i++) {
		int64_t ti = ((first + i) * TMS_RATE) / OUT_RATE;
		if (ti >= b.tms_done)
			ti = b.tms_done - 1;
		const float sp = ti >= 0 ? s_tms_ring[ti & (TMS_RING - 1)] / 32768.0f : 0.0f;
		rbx_audio_put((int32_t)((s_mix[i] + sp * 0.30f) * 32767.0f));
	}
}

static void cvs_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int i = 0; i < 0x1800; i++)   // (cosmos relies on non-0 initial character RAM for the title screen)
		b.char_ram[i | 0x400] = 0xff;
	b.beep_freq[0] = 600;
	b.beep_freq[1] = 150;
	for (int i = 0; i < 3; i++)
		b.beep_sig[i] = 1;
	s2650_t *cpus[3] = { &s_main, &s_aud, &s_sp };
	for (int i = 0; i < 3; i++) {
		s2650_init(cpus[i]);
		cpus[i]->ctx = cpus[i];
	}
	s_main.read = main_r; s_main.write = main_w;
	s_main.data_r = main_data_r; s_main.data_w = main_data_w;
	s_main.io_r = main_io_r; s_main.io_w = main_io_w;
	s_main.sense = main_sense; s_main.flag = main_flag; s_main.intack = main_intack;
	s_aud.read = aud_r; s_aud.write = aud_w; s_aud.sense = osc_sense; s_aud.intack = aud_intack;
	s_sp.read = sp_r; s_sp.write = sp_w; s_sp.sense = osc_sense;
	// the ROM pages read directly (the protection pages through main_r)
	for (int p = 0; p < 128; p++) {
		const int a = p << 8;
		int direct = (a & 0x1fff) < 0x1400;
		if ((s_m == M_SUPERBIK || s_m == M_HERO) && p == 0x73)
			direct = 0;
		if (s_m == M_HUNCHOLY && p == 0x6f)
			direct = 0;
		s_main.rpage[p] = direct ? s_rom + a : NULL;
		s_aud.rpage[p] = a < 0x1000 ? s_arom + a : NULL;
		s_sp.rpage[p] = a < 0x800 ? s_srom + a : NULL;
	}
	for (int i = 0; i < 3; i++)
		s2650_reset(cpus[i]);
	tms5110_init(&s_tms);
	tms5110_set_tms5100(&s_tms);
	s_tms.data = speech_bit;
	s_mix_n = 0;
}

static int cvs_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

static void cvs_exit(void)
{
	rbx_video_wait_idle();
	free(s_bg); s_bg = NULL;
	free(s_coll); s_coll = NULL;
	free(s_pvi_bm); s_pvi_bm = NULL;
	free(s_snap); s_snap = NULL;
	free(s_tms_ring); s_tms_ring = NULL;
	free(s_mix); s_mix = NULL;
}

static int cvs_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	uint32_t sz, asz, ssz, tsz, psz;
	s_rom = rbx_region("maincpu", &sz);
	s_arom = rbx_region("audiocpu", &asz);
	s_srom = rbx_region("speechcpu", &ssz);
	s_sdata = rbx_region("speechdata", &s_sdata_size);
	s_tiles = rbx_region("tiles", &tsz);
	s_prom = rbx_region("proms", &psz);
	if (!s_rom || sz < 0x8000 || !s_arom || asz < 0x1000 || !s_srom || ssz < 0x800 || !s_sdata || !s_tiles ||
	    tsz < 0x1800 || !s_prom || psz < 0x800) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_m == M_HUNCHBAKA)   // (data lines D2 and D5 swapped)
		for (int o = 0; o < 0x7400; o++) {
			const uint8_t v = s_rom[o];
			s_rom[o] = (uint8_t)((v & 0xdb) | ((v >> 3) & 0x04) | ((v << 3) & 0x20));
		}
	if (s_m == M_RAIDERS)   // (data lines D1 and D6 swapped)
		for (int o = 0; o < 0x7400; o++) {
			const uint8_t v = s_rom[o];
			s_rom[o] = (uint8_t)((v & 0xbd) | ((v >> 5) & 0x02) | ((v << 5) & 0x40));
		}
	for (int attr = 0; attr < 256; attr++)
		for (int i = 0; i < 8; i++) {
			const uint8_t c = s_prom[(i << 8) | attr] & 7;
			s_lut[attr][i] = (uint8_t)((c & 2) | (c >> 2) | ((c & 1) << 2));
		}
	init_stars();
	s_bg = calloc(1, 256 * 256);
	s_coll = calloc(1, 256 * 256);
	s_pvi_bm = calloc(3, 256 * 256);
	s_snap = calloc(1, sizeof(*s_snap));
	s_tms_ring = calloc(TMS_RING, sizeof(int16_t));
	s_mix = calloc(MIX_CAP, sizeof(float));
	if (!s_bg || !s_coll || !s_pvi_bm || !s_snap || !s_tms_ring || !s_mix)
		goto oom;
	static const char *const in_names[4] = { "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 4; i++)
		s_port_in[i] = rbx_port_find(in_names[i]);
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_dsw3 = rbx_port_find("DSW3");
	if (rbx_audio_setup(OUT_RATE) || rbx_video_setup(VIS_W, VIS_H, 16))
		goto oom;
	cvs_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	cvs_exit();
	return -1;
}

static int cvs_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "cvs", &b, (uint32_t)offsetof(struct cvs_state, state_end));
	s2650_t *cpus[3] = { &s_main, &s_aud, &s_sp };
	static const char *const tags[3] = { "main", "aud", "sp" };
	for (int i = 0; i < 3; i++)
		rc |= rbx_state_io(ctx, tags[i], cpus[i], S2650_STATE_SIZE);
	rc |= rbx_state_io(ctx, "tms", &s_tms, TMS5110_STATE_SIZE);
	rc |= rbx_state_io(ctx, "tmsr", s_tms_ring, TMS_RING * sizeof(int16_t));
	return rc ? -1 : 0;
}

static int cvs_save(void *ctx) { return cvs_state(ctx, 0); }
static int cvs_load(void *ctx) { return cvs_state(ctx, 1); }

const rbx_driver rbx_drv_cvs = { "Century CVS", cvs_init, cvs_exit, cvs_reset, cvs_frame, cvs_save, cvs_load,
                                 cvs_supported, cvs_render, NULL };
