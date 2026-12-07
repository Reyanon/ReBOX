/*  Sega G-80 raster hardware (Astro Blaster, 005, Space Odyssey, Monster Bash, Pig Newton, Sindbad Mystery). Ported
    from MAME 0.289 src/mame/sega/segag80r.cpp, segag80r_v.cpp, segag80r_a.cpp, segag80_m.cpp (security chips),
    segaspeech.cpp, segausb.cpp (BSD-3-Clause, copyright-holders: Aaron Giles), src/devices/machine/i8243.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles); Astro Blaster's sound board as MAME 0.220 src/mame/audio/segag80r.cpp's
    samples (BSD-3-Clause, copyright-holders: Aaron Giles; MAME 0.289 makes it with a netlist instead).
    A Z80 at 3.867 MHz with 2 wait states on every memory access (4 on an opcode fetch, 2 on the encrypted 315-5006 /
    315-5028 CPUs' fetches: MAME's opcodes and program taps; none where a board's handlers are installed after them),
    its "LD (nn),A" writes scrambled by the security chip. Video I board: 256 characters decoded from the video RAM,
    a 64-entry palette RAM, the 555 vblank latch; the background boards of Space Odyssey (two scrolling tilemaps,
    collision detection with partial updates), Monster Bash (page scrolling), Pig Newton / Monster Bash 2-board (pixel
    scrolling) and Sindbad Mystery (page scrolling).
    Sound: Astro Blaster's speech board (I8035 + SP0250) and samples, 005's samples and melody counter, Space Odyssey's
    samples, Monster Bash's N7751 (I8048 core) + I8243 + DAC, TMS3617 and samples, Pig Newton's Universal Sound Board,
    Sindbad Mystery's Z80 with two SN76496. Samples: samples/<set>.zip (MAME's sets), silent without them.
    Timing as MAME's scheduler: attoseconds from the vblank, the CPU's divisor.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/mcs48/mcs48.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../machine/segacrpt.h"
#include "../../sound/samples.h"
#include "../../sound/sn76496.h"
#include "../../sound/tms36xx.h"
#include "../machine/segag80_sec.h"
#include "../machine/segaspeech.h"
#include "../machine/segausb.h"

#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ---- times (attoseconds) ----
#define PIX_AS 193942779122LL             // HZ_TO_ATTOSECONDS(15468480 / 3)
#define FRAME_AS (PIX_AS * 328 * 262)     // the screen's refresh (60 Hz)
#define SCAN_AS (FRAME_AS / 262)
#define LATCH_AS 61600000000000LL         // PERIOD_OF_555_MONOSTABLE(1000 pF, 56 kOhm)
#define CPU_AS 258590372163LL             // HZ_TO_ATTOSECONDS(3867120)
#define CPU_SHIFT 7
#define CPU_DIV 2020237282ULL
#define WAIT_STATES 2
#define OUT_RATE 50000                    // the board's sound (the USB's rate)
#define OUT_AS 20000000000000LL           // an output sample
#define OUT_MAX 900                       // output samples a frame at most
#define USB_TICK_AS 500000000000LL        // a USB tick (2 MHz)
#define AUD_AS 250000000000LL             // Sindbad Mystery's sound Z80 (4 MHz)
#define AIRQ_AS 4166666666666666LL        // its IRQ (4 x 60 Hz)
#define N7751_AS 2500000000000LL          // the N7751's machine cycle (6 MHz / 15)
#define S005_AS 10000000000000LL          // the 005 melody counter's stream (100 kHz)
#define W 256
#define H 224

enum { M_ASTROB, M_005, M_SPACEOD, M_MONSTERB, M_MONSTER2, M_PIGNEWT, M_SINDBADM, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "astrob:astrob", "sega005:005", "spaceod:spaceod",
	"monsterb:monsterb", "monster2:monster2", "pignewt:pignewt", "sindbadm:sindbadm" };
static const int s_security[M_COUNT] = { 62, 70, 63, 82, 0, 63, 0 };
enum { BG_NONE, BG_SPACEOD, BG_MONSTERB, BG_PIGNEWT, BG_SINDBADM };
static const int s_bgtype[M_COUNT] = { BG_NONE, BG_NONE, BG_SPACEOD, BG_MONSTERB, BG_PIGNEWT, BG_PIGNEWT, BG_SINDBADM };

static int s_m, s_bg;
static uint8_t *s_rom;                // 48 KB: the main program (decrypted data on the encrypted CPUs)
static uint8_t *s_op;                 // the encrypted CPUs' decrypted opcodes (0x0000-0x7fff), else NULL
static uint8_t *s_gfx1;               // the background's tiles (Monster Bash's ROMs expanded to 16 banks)
static uint32_t s_gfx1_size;
static uint8_t *s_dec;                // the background's tiles decoded (8 x 8 pixels each)
static uint32_t s_ntiles;
static const uint8_t *s_gfx2;         // the background's tile map
static uint32_t s_gfx2_size;
static const uint8_t *s_prom;         // 005: the melody PROM; Monster Bash: the TMS3617 enable PROM
static const uint8_t *s_005rom;       // 005: the melody ROM
static const uint8_t *s_7751rom;      // Monster Bash: the N7751's program and its sample ROMs
static const uint8_t *s_7751data;
static uint32_t s_7751data_size;
static const uint8_t *s_audrom;       // Sindbad Mystery's sound program
static z80 s_z, s_a;
static int s_port[6];
enum { P_D7D6, P_D5D4, P_D3D2, P_D1D0, P_FC, P_SERVICE };
static uint8_t *s_screen;             // MAME's bitmap (palette indices), W x H
static uint8_t *s_snap;               // the last frame for render
static uint32_t s_rgb[128], s_snap_rgb[128];
static double s_rw[3], s_gw[3], s_bw[2];
static int s_has_speech, s_has_usb;
static segaspeech_t s_sp;
static usb_t s_usb;
static i8255_t s_ppi;
static mcs48 s_n7751;
static tms36xx_t s_tms;
static sn76496_t s_sn[2];
static int s_sn_div[2];
// the samples
#define NCH 11
#define NSAMP 16
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];
static float s_samp_gain;
static int32_t s_mix[OUT_MAX];
static int32_t s_usbbuf[OUT_MAX + 64];
static int s_usb_n;

static struct g80r_state {
	uint8_t mainram[0x800];
	uint8_t videoram[0x2000];
	uint8_t paletteram[0x80];
	uint8_t usbram[0x1000];           // the USB's program RAM (MAME's pgmram)
	uint8_t audram[0x800];            // Sindbad Mystery's sound RAM
	int64_t local;                    // the Z80's time from the frame's start (as)
	uint16_t scrambled_pc;
	uint8_t video_control, video_flip, vblank_latch, line, nmi_req, service_last;
	uint16_t spaceod_hcounter, spaceod_vcounter;
	uint8_t spaceod_fixed_color, spaceod_bg_control, spaceod_bg_detect;
	uint8_t bg_enable, bg_char_bank, pignewt_bg_color_offset;
	uint16_t bg_scrollx, bg_scrolly;
	int last_scan;                    // (MAME's m_last_partial_scan; 0 once the frame's first line has begun)
	uint8_t sound_state[2], sound_rate, muted;
	struct { int8_t idx; uint8_t loop, playing, pad_; uint32_t pos, frac, step; } ch[NCH];
	int mixed;                        // output samples made this frame
	int64_t out_ph;                   // the frame's first output sample's time
	int out_n;                        // this frame's output samples
	int64_t usb_base;                 // (as) the USB's time base past the frame's start
	double sp_base;                   // (as) the speech board's time base past the frame's start
	// 005's melody counter
	uint16_t s005_addr;
	uint8_t s005_data, s005_sq_state, s005_sq_count, s005_pb;
	int64_t s005_timer;               // its 555's next tick (as from the frame's start; INT64_MAX = off)
	int64_t s005_t;                   // its stream's next sample
	// Monster Bash
	uint8_t n_command, n_busy, i43_p[4], i43_p2, i43_p2out, i43_opcode, i43_prog, dac;
	uint16_t n_addr;
	int64_t n_local;                  // the N7751's time (as from the frame's start)
	uint32_t tms_pos;
	int16_t tms_prev, tms_cur;
	// Sindbad Mystery
	int64_t a_local;                  // the sound Z80's time
	int64_t airq_next;                // its next IRQ
	int a_irq, a_nmi;
	uint32_t sn_clk;
	uint8_t state_end;
} b;

// ---- time ----
// MAME's Z80 (z80.lst) makes each memory / I/O access at the start of its machine cycle and may stop a timeslice
// after any of them; the events (the vblank; Sindbad Mystery's sound CPU's timers) are done before the first access
// at or past them (see segag80v.c)
static long s_ist;                    // the current instruction's first cycle
static uint32_t s_off;                // the cycles into it before its next access
static uint8_t s_pfx;
static long s_vbl_at;                 // this frame's vblank (cycles)
static int s_vbl_due;
static long s_ev_at;                  // the next event (cycles), LONG_MAX: none
static uint8_t s_gap[4];
static int s_k;
static int s_m1wait;
static void ev_fire(void);
static inline long cur_pos(void) { return s_ist + (long)s_off; }
static inline void acc_begin(void)
{
	if (s_k < 4)
		s_off += s_gap[s_k];
	s_k++;
	if (cur_pos() >= s_ev_at)
		ev_fire();
}
static int64_t main_now(void) { return b.local + (int64_t)cur_pos() * CPU_AS; }
static long pos_of(int64_t t)   // (MAME's cycles to a time from the frame's start)
{
	const int64_t d = t - b.local;
	return d < CPU_AS ? 0 : (long)(((uint64_t)d >> CPU_SHIFT) / CPU_DIV);
}

// ======================================================================== sound
static void s_start(int ch, int idx, int loop)
{
	if (idx >= NSAMP || !s_samp[idx] || !s_samp_len[idx])
		return;
	b.ch[ch].idx = (int8_t)idx;
	b.ch[ch].pos = 0;
	b.ch[ch].frac = 0;
	b.ch[ch].step = 0x10000;
	b.ch[ch].loop = (uint8_t)loop;
	b.ch[ch].playing = 1;
}
static void s_stop(int ch) { b.ch[ch].playing = 0; }
static int s_playing(int ch) { return b.ch[ch].playing; }
static float samples_out(void)
{
	float s = 0;
	for (int c = 0; c < NCH; c++) {
		if (!b.ch[c].playing)
			continue;
		const int idx = b.ch[c].idx;
		s += s_samp[idx][b.ch[c].pos];
		b.ch[c].frac += b.ch[c].step;
		b.ch[c].pos += b.ch[c].frac >> 16;
		b.ch[c].frac &= 0xffff;
		if (b.ch[c].pos >= s_samp_len[idx]) {
			if (b.ch[c].loop)
				b.ch[c].pos %= s_samp_len[idx];
			else
				b.ch[c].playing = 0;
		}
	}
	return s * s_samp_gain;
}

// ---- 005's melody counter (segag80r_a.cpp sega005_sound_device) ----
static const int64_t S005_555_AS = (int64_t)(1e18 / (1.44 / ((15000 + 2 * 4700) * 1.5e-6)));
static void s005_update_data(int64_t now)
{
	const uint8_t newval = s_005rom[b.s005_addr & 0x7ff];
	const uint8_t diff = newval ^ b.s005_data;
	b.s005_data = newval;
	if ((diff & 0x20) && !(newval & 0x20))
		b.s005_timer = INT64_MAX;
	if ((diff & 0x20) && (newval & 0x20))
		b.s005_timer = now + S005_555_AS;
}
static void s005_tick(int64_t now)   // (the 555's auto timer)
{
	if ((b.s005_pb & 0x20) && !(b.s005_pb & 0x10)) {
		b.s005_addr = (uint16_t)((b.s005_addr & 0x780) | ((b.s005_addr + 1) & 0x07f));
		s005_update_data(now);
	}
}
static int s005_step(void)   // (one 100 kHz stream sample)
{
	if (!(b.s005_pb & 0x10) && (++b.s005_sq_count & 0xff) == 0) {
		b.s005_sq_count = s_prom[b.s005_data & 0x1f];
		if (b.s005_sq_count != 0xff)
			b.s005_sq_state += 2;
	}
	return (b.s005_sq_state & 2) ? 1 : 0;
}
static int32_t s005_to(int64_t t)   // the stream to t: its average over the samples made
{
	int n = 0, sum = 0;
	while (b.s005_t < t) {
		while (b.s005_timer <= b.s005_t) {
			const int64_t at = b.s005_timer;
			b.s005_timer += S005_555_AS;
			s005_tick(at);
		}
		sum += s005_step();
		n++;
		b.s005_t += S005_AS;
	}
	return n ? sum * 8192 / n - 4096 : 0;   // (0.25, centred)
}
static void s005_b_w(uint8_t data)
{
	const uint8_t diff = data ^ b.s005_pb;
	b.s005_pb = data;
	b.s005_addr = (uint16_t)(((data & 0x0f) << 7) | (b.s005_addr & 0x7f));
	if (data & 0x10) {
		b.s005_addr &= 0x780;
		b.s005_sq_state = 0;
	}
	if ((diff & 0x40) && (data & 0x40) && !(data & 0x20) && !(data & 0x10))
		b.s005_addr = (uint16_t)((b.s005_addr & 0x780) | ((b.s005_addr + 1) & 0x07f));
	s005_update_data(main_now());
}

// ---- Monster Bash: the N7751 (I8048 core), its I8243 and DAC ----
static void i8243_prog_w(void *u, int state)
{
	(void)u;
	if (b.i43_prog && !state) {
		b.i43_opcode = b.i43_p2;
		b.i43_p2out = (b.i43_opcode >> 2) == 0 ? (uint8_t)(b.i43_p[b.i43_opcode & 3] & 0x0f) : 0x0f;
	} else if (!b.i43_prog && state) {
		const int w = b.i43_opcode & 3;
		int out = 1;
		switch (b.i43_opcode >> 2) {
		case 0: b.i43_p2out = 0x0f; out = 0; break;
		case 1: b.i43_p[w] = b.i43_p2 & 0x0f; break;
		case 2: b.i43_p[w] |= b.i43_p2 & 0x0f; break;
		default: b.i43_p[w] &= b.i43_p2 & 0x0f; break;
		}
		if (out) {
			const uint8_t d = b.i43_p[w];
			if (w < 3)
				b.n_addr = (uint16_t)((b.n_addr & ~(0x00f << (4 * w))) | ((d & 0x0f) << (4 * w)));
			else {   // (P7: the ROM selects)
				const int numroms = (int)(s_7751data_size / 0x1000);
				b.n_addr &= 0xfff;
				if (!(d & 0x01) && numroms >= 1) b.n_addr |= 0x0000;
				if (!(d & 0x02) && numroms >= 2) b.n_addr |= 0x1000;
				if (!(d & 0x04) && numroms >= 3) b.n_addr |= 0x2000;
				if (!(d & 0x08) && numroms >= 4) b.n_addr |= 0x3000;
			}
		}
	}
	b.i43_prog = (uint8_t)state;
}
static uint8_t n_port_r(void *u, int port)
{
	(void)u;
	if (port == 2)
		return (uint8_t)(0x80 | ((b.n_command & 0x07) << 4));
	return 0xff;
}
static void n_port_w(void *u, int port, uint8_t v)
{
	(void)u;
	if (port == 1)
		b.dac = v;
	else {
		b.i43_p2 = v & 0x0f;
		b.n_busy = v >> 7;
	}
}
static uint8_t n_bus_r(void *u)
{
	(void)u;
	return b.n_addr < s_7751data_size ? s_7751data[b.n_addr] : 0xff;
}
static int n_test_r(void *u, int t) { (void)u; (void)t; return 0; }
static void n7751_run_to(int64_t t)
{
	while (b.n_local + N7751_AS <= t) {
		const int64_t n = (t - b.n_local) / N7751_AS;
		const int ran = mcs48_execute(&s_n7751, (int)(n > 4000 ? 4000 : n));
		b.n_local += (int64_t)ran * N7751_AS;
	}
}

// ---- Sindbad Mystery's sound Z80 ----
static uint8_t a_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return s_audrom[a];
	if (a >= 0x8000 && a < 0xa000)
		return b.audram[a & 0x7ff];
	if (a >= 0xe000)
		return i8255_acka_r(&s_ppi);
	return 0;
}
static void sn_sync(int64_t t);
static void a_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0xa000)
		b.audram[a & 0x7ff] = v;
	else if (a >= 0xa000 && a < 0xe000) {
		sn_sync(b.a_local + (int64_t)s_a.cyc * AUD_AS);
		uint8_t r = 0;   // (the data lines are flipped)
		for (int i = 0; i < 8; i++)
			r |= (uint8_t)(((v >> i) & 1) << (7 - i));
		sn76496_write(&s_sn[a < 0xc000 ? 0 : 1], r);
	}
}
static uint8_t a_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void a_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }
static int s_in_aud;
static void aud_run_to(int64_t t)
{
	const int64_t d = t - b.a_local;
	if (d <= 0)
		return;
	const unsigned long end = (unsigned long)(d / AUD_AS);
	if ((long)(s_a.cyc - end) < 0) {
		s_in_aud = 1;   // (the PPI's strobes made by its own reads change its NMI without a catch-up)
		z80_run(&s_a, end, &b.a_irq, 1);
		s_in_aud = 0;
	}
}

// ---- the mix: an output sample at b.out_ph + k * OUT_AS ----
static void mix_to_n(int target)
{
	if (target > b.out_n)
		target = b.out_n;
	for (int i = b.mixed; i < target; i++) {
		const int64_t ti = b.out_ph + (int64_t)i * OUT_AS;
		int32_t v = (int32_t)samples_out();
		switch (s_m) {
		case M_005:
			v += s005_to(ti + OUT_AS);
			break;
		case M_MONSTERB: case M_MONSTER2: {
			n7751_run_to(ti);
			v += ((int)b.dac - 0x80) * 128;   // (DAC_8BIT_R2R: -1..1, 0.5)
			const uint32_t step = (uint32_t)(((uint64_t)tms36xx_rate(&s_tms) << 16) / OUT_RATE);
			b.tms_pos += step;
			while (b.tms_pos >= 0x10000) {
				b.tms_pos -= 0x10000;
				b.tms_prev = b.tms_cur;
				tms36xx_render(&s_tms, &b.tms_cur, 1);
			}
			const int frac = (int)b.tms_pos;
			v += (b.tms_prev + (int)(((int64_t)(b.tms_cur - b.tms_prev) * frac) >> 16)) / 2;
			break;
		}
		case M_SINDBADM: {
			int32_t t0[2] = { 0, 0 }, t1[2] = { 0, 0 };
			sn76496_render(&s_sn[0], (uint32_t)(2 * s_sn_div[0]), t0, 1);
			sn76496_render(&s_sn[1], (uint32_t)(2 * s_sn_div[1]), t1, 1);
			v += t0[0] + t1[0];
			break;
		}
		}
		s_mix[i] = v;
	}
	if (target > b.mixed)
		b.mixed = target;
}
static int out_count(int64_t t) { return t <= b.out_ph ? 0 : (int)((t - b.out_ph + OUT_AS - 1) / OUT_AS); }
static void snd_sync(void) { mix_to_n(out_count(main_now())); }
static void sn_sync(int64_t t) { mix_to_n(out_count(t)); }
static int32_t speech_now(void)
{
	const double t = (double)main_now() + b.sp_base;
	return (int32_t)((t < 0 ? 0 : t) * (double)SPEECH_CPU_HZ / 1e18);
}
static int64_t usb_now(void) { const int64_t t = main_now() + b.usb_base; return (t < 0 ? 0 : t) / USB_TICK_AS; }
static void usb_put(int32_t v)
{
	if (s_usb_n < (int)(sizeof(s_usbbuf) / sizeof(s_usbbuf[0])))
		s_usbbuf[s_usb_n++] = v;
}

// ---- the sound boards' triggers ----
static void astrob_sound_w(int offset, uint8_t data)
{
	static const float attack_resistor[10] = { 120.0f, 82.0f, 62.0f, 56.0f, 47.0f, 39.0f, 33.0f, 27.0f, 24.0f, 22.0f };
	snd_sync();
	const uint8_t diff = data ^ b.sound_state[offset];
	b.sound_state[offset] = data;
	if (offset == 0) {
		for (int c = 0; c < 4; c++) {   // INVADER-1..4: channels 0-3
			const uint8_t m = (uint8_t)(1 << c);
			if ((diff & m) && !(data & m)) s_start(c, 2 * c + ((data & 0x80) ? 0 : 1), 1);
			if ((data & m) && s_playing(c)) s_stop(c);
		}
		if ((diff & 0x10) && !(data & 0x10)) s_start(4, 8, 1);   // asteroids
		if ((data & 0x10) && s_playing(4)) s_stop(4);
		b.muted = (data & 0x20) != 0;   // (MUTE: the machine's sound)
		if (!(data & 0x40) && !s_playing(5)) s_start(5, 9, 0);   // refill
		if ((data & 0x40) && s_playing(5)) s_stop(5);
		if (diff & 0x80)   // (WARP: the other invader samples)
			for (int c = 0; c < 4; c++)
				if (s_playing(c)) s_start(c, 2 * c + ((data & 0x80) ? 0 : 1), 1);
	} else {
		if ((diff & 0x01) && !(data & 0x01)) s_start(6, 10, 0);   // laser 1
		if ((diff & 0x02) && !(data & 0x02)) s_start(7, 11, 0);   // laser 2
		if ((diff & 0x04) && !(data & 0x04)) s_start(8, 12, 0);   // short explosion
		if ((diff & 0x08) && !(data & 0x08)) s_start(8, 13, 0);   // long explosion
		if ((diff & 0x10) && !(data & 0x10)) b.sound_rate = (uint8_t)((b.sound_rate + 1) % 10);   // attack rate
		if (!(data & 0x20)) b.sound_rate = 0;   // rate reset
		if ((diff & 0x40) && !(data & 0x40)) s_start(9, 14, 0);   // bonus
		if ((diff & 0x80) && !(data & 0x80)) s_start(10, 15, 0);   // sonar
	}
	// (the invader samples' rate: recorded at sound_rate 0)
	float f = (11.5f - 8.163f) * (-22.0f / attack_resistor[0]) + 8.163f;
	f /= (11.5f - 8.163f) * (-22.0f / attack_resistor[b.sound_rate]) + 8.163f;
	for (int c = 0; c < 4; c++)
		if (s_playing(c))
			b.ch[c].step = (uint32_t)(f * 65536.0f);
}
static void sega005_sound_a_w(uint8_t data)
{
	snd_sync();
	const uint8_t diff = data ^ b.sound_state[0];
	b.sound_state[0] = data;
	for (int c = 0; c < 5; c++) {
		const uint8_t m = (uint8_t)(1 << c);
		if ((diff & m) && !(data & m)) s_start(c, c, 0);
	}
	if ((diff & 0x20) && !(data & 0x20) && !s_playing(5)) s_start(5, 5, 1);   // helicopter
	if ((diff & 0x20) && (data & 0x20)) s_stop(5);
	if ((diff & 0x40) && !(data & 0x40) && !s_playing(6)) s_start(6, 6, 1);   // whistle
	if ((diff & 0x40) && (data & 0x40)) s_stop(6);
}
static void spaceod_sound_w(int offset, uint8_t data)
{
	snd_sync();
	const uint8_t diff = data ^ b.sound_state[offset];
	b.sound_state[offset] = data;
	if (offset == 0) {
		if ((diff & 0x01) && !(data & 0x01) && !s_playing(0)) s_start(0, 7, 1);   // back G
		if ((diff & 0x01) && (data & 0x01)) s_stop(0);
		if ((diff & 0x04) && !(data & 0x04)) s_start(1, 2, 0);   // short explosion
		if ((diff & 0x10) && !(data & 0x10)) s_start(2, 8, 0);   // accelerate
		if ((diff & 0x20) && !(data & 0x20)) s_start(3, 10, 0);   // battle star
		if ((diff & 0x40) && !(data & 0x40)) s_start(4, 1, 0);   // D bomb
		if ((diff & 0x80) && !(data & 0x80)) s_start(5, 3, 0);   // long explosion
	} else {
		if ((diff & 0x01) && !(data & 0x01)) s_start(6, 0, 0);   // shot
		if ((diff & 0x02) && !(data & 0x02)) s_start(7, 6, 0);   // bonus up
		if ((diff & 0x08) && !(data & 0x08)) s_start(8, 4, 0);   // warp
		if ((diff & 0x40) && !(data & 0x40)) s_start(9, 5, 0);   // appearance UFO
		if ((diff & 0x80) && !(data & 0x80)) s_start(10, 9, 0);   // black hole
	}
}
static void monsterb_sound_a_w(uint8_t data)
{
	snd_sync();
	tms36xx_note_w(&s_tms, 0, data & 15);
	tms3617_enable_w(&s_tms, s_prom[(data & 0xf0) >> 4] >> 2);
}
static void monsterb_sound_b_w(uint8_t data)
{
	snd_sync();
	const uint8_t diff = data ^ b.sound_state[1];
	b.sound_state[1] = data;
	if ((diff & 0x01) && !(data & 0x01)) s_start(0, 0, 0);   // shot
	if ((diff & 0x02) && !(data & 0x02)) s_start(1, 1, 0);   // dive
}

// ---- the PPI ----
static void ppi_out_pa(void *u, uint8_t v)
{
	(void)u;
	if (s_m == M_005) sega005_sound_a_w(v);
	else if (s_m == M_MONSTERB || s_m == M_MONSTER2) monsterb_sound_a_w(v);
}
static void ppi_out_pb(void *u, uint8_t v)
{
	(void)u;
	if (s_m == M_005) { snd_sync(); s005_b_w(v); }
	else if (s_m == M_MONSTERB || s_m == M_MONSTER2) monsterb_sound_b_w(v);
}
static uint8_t ppi_in_pb(void *u) { (void)u; return s_port[P_FC] >= 0 ? (uint8_t)rbx_port_read(s_port[P_FC]) : 0xff; }
static uint8_t ppi_in_pc(void *u)
{
	(void)u;
	if (s_m == M_MONSTERB || s_m == M_MONSTER2) {
		snd_sync();   // (the N7751 to now: MAME's perfect quantum after a command)
		return (uint8_t)(b.n_busy << 4);
	}
	return 0xff;
}
static void ppi_out_pc(void *u, uint8_t v)
{
	(void)u;
	if (s_m == M_MONSTERB || s_m == M_MONSTER2) {
		snd_sync();
		b.n_command = v & 0x07;
		mcs48_set_irq(&s_n7751, (v & 0x08) == 0);
	} else if (s_m == M_SINDBADM) {   // (misc_w: the sound CPU's NMI, synchronised)
		const int nmi = !(v & 0x80);
		if (nmi != b.a_nmi) {
			if (!s_in_aud)
				aud_run_to(main_now());
			if (nmi)
				z80_gen_nmi(&s_a);
			b.a_nmi = nmi;
		}
	}
}

// ======================================================================== video
// MAME's compute_resistor_weights(0, 255, -1.0, ...) (src/lib/util/resnet.cpp, BSD-3-Clause, copyright-holders:
// Couriersud) for up to three networks with a pull-down each: all scaled so that the greatest output gives 255
static void res_weights(int nnet, const int *cnt, const int *const *rs, double *const *ws, int pd)
{
	double max = 0.0;
	for (int i = 0; i < nnet; i++) {
		double sum = 0.0;
		for (int n = 0; n < cnt[i]; n++) {
			double R0 = 1.0 / pd, R1 = 1.0 / 1e12;
			for (int j = 0; j < cnt[i]; j++) {
				if (j == n)
					R1 += 1.0 / rs[i][j];
				else
					R0 += 1.0 / rs[i][j];
			}
			R0 = 1.0 / R0;
			R1 = 1.0 / R1;
			double v = 255.0 * R0 / (R1 + R0);
			if (v < 0) v = 0;
			if (v > 255) v = 255;
			ws[i][n] = v;
			sum += v;
		}
		if (sum > max)
			max = sum;
	}
	const double scale = 255.0 / max;
	for (int i = 0; i < nnet; i++)
		for (int n = 0; n < cnt[i]; n++)
			ws[i][n] *= scale;
}
static void set_pal(int e)
{
	const uint8_t d = b.paletteram[e];
	const int r = (int)(s_rw[0] * (d & 1) + s_rw[1] * ((d >> 1) & 1) + s_rw[2] * ((d >> 2) & 1) + 0.5);
	const int g = (int)(s_gw[0] * ((d >> 3) & 1) + s_gw[1] * ((d >> 4) & 1) + s_gw[2] * ((d >> 5) & 1) + 0.5);
	const int bl = (int)(s_bw[0] * ((d >> 6) & 1) + s_bw[1] * ((d >> 7) & 1) + 0.5);
	s_rgb[e] = (uint32_t)(r << 16 | g << 8 | bl);
}

static void videoram_w(uint16_t offset, uint8_t data)   // (segag80r_videoram_w)
{
	if ((offset & 0x1000) && (b.video_control & 0x02)) {
		b.paletteram[offset & 0x3f] = data;
		set_pal(offset & 0x3f);
		return;
	}
	b.videoram[offset] = data;
}
static void bg_palette_w(uint16_t offset, uint8_t data)
{
	b.paletteram[0x40 | (offset & 0x3f)] = data;
	set_pal(0x40 | (offset & 0x3f));
}
static void vidram_w(uint16_t offset, uint8_t data)
{
	switch (s_bg) {
	case BG_MONSTERB:
		if ((offset & 0x1fc0) == 0x1040 && (b.video_control & 0x40))
			bg_palette_w(offset, data);   // (and through to the video RAM)
		break;
	case BG_PIGNEWT:
		if ((offset & 0x1fc0) == 0x1040 && (b.video_control & 0x02)) {
			bg_palette_w(offset, data);
			return;
		}
		break;
	case BG_SINDBADM:
		if ((offset & 0x1fc0) == 0x1000 && (b.video_control & 0x02)) {
			bg_palette_w(offset, data);
			return;
		}
		break;
	}
	videoram_w(offset, data);
}

// the Video I board's characters over a line: pen = color * 4 + pixel; transparent pixel 0 left alone (trans)
static void draw_fg_line(uint8_t *dst, int y, int trans)
{
	const int flip = b.video_flip;
	const int flipmask = flip ? 0x1f : 0;
	const int effy = flip ? 27 - (y >> 3) : (y >> 3);
	const int row = flip ? 7 - (y & 7) : (y & 7);
	const uint8_t *vr = b.videoram;
	for (int tx = 0; tx < 32; tx++) {
		const uint8_t tile = vr[(effy * 32 + (tx ^ flipmask)) & 0x7ff];
		const uint8_t lo = vr[0x800 + tile * 8 + row], hi = vr[0x1800 + tile * 8 + row];
		const int color = (tile >> 4) * 4;
		uint8_t *d = dst + tx * 8;
		for (int i = 0; i < 8; i++) {
			const int col = flip ? 7 - i : i;
			const int pix = (((hi << col) & 0x80) >> 6) | (((lo << col) & 0x80) >> 7);
			if (!trans || pix)
				d[i] = (uint8_t)(color + pix);
		}
	}
}
// the 2bpp background tiles (gfx_8x8x2_planar, colour base 64): the pixmap's pixel at (px, py)
static inline uint8_t bg_pix(int px, int py, int cols)
{
	const uint8_t code = s_gfx2[((uint32_t)((py >> 3) * cols + (px >> 3))) & (s_gfx2_size - 1)];
	const uint32_t tile = ((uint32_t)code + 0x100u * b.bg_char_bank) & (s_ntiles - 1);
	return (uint8_t)(64 + (code >> 4) * 4 + s_dec[tile * 64 + (py & 7) * 8 + (px & 7)]);
}
static void draw_bg_page_line(uint8_t *dst, int y, int cols, int xmask, int ymask)
{
	if (!b.bg_enable) {
		memset(dst, 0, W);
		return;
	}
	const int flipmask = (b.video_control & 0x08) ? 0xff : 0;
	const int effy = (b.bg_scrolly + (((y ^ flipmask) + (flipmask & 0xe0)) & 0xff)) & ymask;
	for (int x = 0; x < W; x++)
		dst[x] = bg_pix((b.bg_scrollx + (x ^ flipmask)) & xmask, effy, cols);
}
static void draw_bg_full_line(uint8_t *dst, int y, int cols, int xmask, int ymask)
{
	if (!b.bg_enable) {
		memset(dst, 0, W);
		return;
	}
	const int flipmask = (b.video_control & 0x08) ? 0x3ff : 0;
	const int effy = ((y + b.bg_scrolly) ^ flipmask) & ymask;
	for (int x = 0; x < W; x++)
		dst[x] = bg_pix(((x + b.bg_scrollx) ^ flipmask) & xmask, effy, cols);
}
// Space Odyssey's background (6bpp tiles, two 4-section tilemaps), drawn where the foreground is black; the
// collision flag set where both are
static void draw_bg_spaceod_line(uint8_t *dst, int y)
{
	const int vert = (b.spaceod_bg_control & 0x02) != 0;
	const int flipmask = (b.spaceod_bg_control & 0x01) ? 0xff : 0;
	const int xoffset = vert ? 0x10 : 0;
	const int xmask = vert ? 255 : 1023, ymask = vert ? 1023 : 255;
	const int effy = ((y + b.spaceod_vcounter + 22) ^ flipmask) & ymask;
	const uint32_t rombase = 0x1000u * (b.spaceod_bg_control >> 6);
	const uint32_t bank = 0x100u * ((b.spaceod_bg_control >> 2) & 1);
	const int row = (effy >> 3) & 31, rowsec = effy >> 8, trow = effy & 7;
	for (int x = 0; x < W; x++) {
		const int effx = (((x + b.spaceod_hcounter) ^ flipmask) + xoffset) & xmask;
		const int col = effx >> 3;
		const uint32_t idx = (uint32_t)(row * 32 + (col & 31) + rowsec * 1024 + (col >> 5) * 1024);
		const uint32_t tile = ((uint32_t)s_gfx2[(idx + rombase) & (s_gfx2_size - 1)] + bank) & (s_ntiles - 1);
		const int bgpix = s_dec[tile * 64 + trow * 8 + (effx & 7)];
		const uint8_t fgpix = b.paletteram[dst[x]];
		if (bgpix != 0 && fgpix != 0 && (dst[x] >> 2) == 1)
			b.spaceod_bg_detect = 1;
		if (fgpix == 0 && b.bg_enable == 0)
			dst[x] = (uint8_t)(bgpix | b.spaceod_fixed_color | 0x40);
	}
}
static void draw_lines(int y0, int y1)   // (screen_update_segag80r over the lines y0-y1)
{
	for (int y = y0; y <= y1; y++) {
		uint8_t *dst = s_screen + y * W;
		switch (s_bg) {
		case BG_NONE: draw_fg_line(dst, y, 0); break;
		case BG_SPACEOD: draw_fg_line(dst, y, 0); draw_bg_spaceod_line(dst, y); break;
		case BG_MONSTERB: draw_bg_page_line(dst, y, 32, 255, 2047); draw_fg_line(dst, y, 1); break;
		case BG_PIGNEWT: draw_bg_full_line(dst, y, 128, 1023, 1023); draw_fg_line(dst, y, 1); break;
		default: draw_bg_page_line(dst, y, 128, 1023, 2047); draw_fg_line(dst, y, 1); break;
		}
	}
}
static int vpos_now(void)
{
	const int64_t d = main_now() + PIX_AS / 2;
	return (int)((H + (d < 0 ? 0 : d) / SCAN_AS) % 262);
}
static void update_partial(int scanline)   // (screen_device::update_partial; the frame's first line resets it)
{
	if (scanline < H && b.last_scan >= H)
		b.last_scan = 0;
	if (scanline < b.last_scan)
		return;
	const int y1 = scanline < H - 1 ? scanline : H - 1;
	if (b.last_scan > y1)
		return;
	draw_lines(b.last_scan, y1);
	b.last_scan = scanline + 1;
}

// ======================================================================== main CPU
static uint16_t decrypt_offset(uint16_t offset)
{
	if (b.scrambled_pc == 0xffff)
		return offset;
	const uint16_t pc = b.scrambled_pc;
	b.scrambled_pc = 0xffff;
	return (uint16_t)((offset & 0xff00) | g80sec_decrypt(s_security[s_m], pc, (uint8_t)(offset & 0xff)));
}
static inline uint8_t mem_r(uint16_t a)
{
	if (a < 0xc000)
		return s_rom[a];
	if (a >= 0xe000)
		return b.videoram[a - 0xe000];
	if (a >= 0xc800 && a < 0xd000)
		return b.mainram[a - 0xc800];
	if (s_has_usb && a >= 0xd000 && a < 0xe000)
		return b.usbram[a - 0xd000];
	return 0;
}
static inline int read_waits(uint16_t a) { return s_has_usb && (a & 0xf000) == 0xd000 ? 0 : WAIT_STATES; }
static inline int write_waits(uint16_t a)
{
	if (s_has_usb && (a & 0xf000) == 0xd000)
		return 0;
	if (a >= 0xe000 && (s_bg == BG_MONSTERB || s_bg == BG_PIGNEWT || s_bg == BG_SINDBADM))
		return 0;   // (the background boards' video RAM handlers replace the tap)
	return WAIT_STATES;
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	acc_begin();
	const uint8_t v = mem_r(a);
	const int w = read_waits(a);
	s_z.cyc += (unsigned long)w;
	s_off += 3 + (uint32_t)w;
	return v;
}
static void set_gaps(uint8_t pfx, uint8_t op)   // (MAME's internal cycles before the accesses: see segag80v.c)
{
	memset(s_gap, 0, sizeof(s_gap));
	if (pfx == 0) {
		if ((op & 0xcf) == 0xc5 || (op & 0xc7) == 0xc7 || (op & 0xc7) == 0xc0)
			s_gap[0] = 1;
		else if (op == 0xcd || (op & 0xc7) == 0xc4 || op == 0xe3)
			s_gap[2] = 1;
		else if (op == 0x34 || op == 0x35)
			s_gap[1] = 1;
	} else if (pfx == 0xcb) {
		if ((op & 7) == 6 && (op & 0xc0) != 0x40)
			s_gap[1] = 1;
	} else if (pfx == 0xed) {
		if (op == 0x67 || op == 0x6f)
			s_gap[1] = 4;
		else if ((op & 0xe6) == 0xa2)
			s_gap[0] = 1;
	} else {
		if (op == 0x34 || op == 0x35) {
			s_gap[1] = 5;
			s_gap[2] = 1;
		} else if (op == 0x36)
			s_gap[2] = 2;
		else if (((op & 0xc7) == 0x46 && op != 0x76) || ((op & 0xf8) == 0x70 && op != 0x76) || (op & 0xc7) == 0x86)
			s_gap[1] = 5;
		else if (op == 0xe5)
			s_gap[0] = 1;
		else if (op == 0xe3)
			s_gap[2] = 1;
		else if (op == 0xcb) {
			s_gap[2] = 2;
			s_gap[3] = 1;
		}
	}
}
static uint8_t z_m1(z80 *z, uint16_t a)
{
	if (z != &s_z)   // (the sound Z80: a plain fetch)
		return z->read_byte(z->userdata, a);
	const uint8_t pfx = s_pfx;
	if (!pfx) {
		s_ist = (long)z->cyc;
		s_off = 0;
	} else if (cur_pos() >= s_ev_at)
		ev_fire();
	const uint8_t op = (s_op && a < 0x8000) ? s_op[a] : mem_r(a);
	z->cyc += (unsigned long)s_m1wait;
	s_off += 4 + (uint32_t)s_m1wait;
	s_pfx = (!pfx && (op == 0xcb || op == 0xdd || op == 0xed || op == 0xfd)) ? op : 0;
	if (!s_pfx) {
		s_k = 0;
		set_gaps(pfx, op);
	}
	if (!s_op)
		b.scrambled_pc = op == 0x32 ? a : 0xffff;
	return op;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	acc_begin();
	const int w = write_waits(a);
	s_z.cyc += (unsigned long)w;
	s_off += 3 + (uint32_t)w;
	if (a >= 0xe000)
		vidram_w(decrypt_offset((uint16_t)(a - 0xe000)), v);
	else if (a >= 0xc800 && a < 0xd000)
		b.mainram[decrypt_offset((uint16_t)(a - 0xc800))] = v;
	else if (s_has_usb && a >= 0xd000 && a < 0xe000) {
		const uint16_t o = decrypt_offset((uint16_t)(a - 0xd000));
		usb_run_to(&s_usb, usb_now());
		if (s_usb.in_latch & 0x80)
			b.usbram[o] = v;
	}
}

static uint8_t raw_port(int p) { return s_port[p] >= 0 ? (uint8_t)rbx_port_read(s_port[p]) : 0xff; }
static uint8_t demangle(uint8_t d7d6, uint8_t d5d4, uint8_t d3d2, uint8_t d1d0)
{
	return (uint8_t)(((d7d6 << 7) & 0x80) | ((d7d6 << 2) & 0x40) | ((d5d4 << 5) & 0x20) | ((d5d4 << 0) & 0x10) |
	                 ((d3d2 << 3) & 0x08) | ((d3d2 >> 2) & 0x04) | ((d1d0 << 1) & 0x02) | ((d1d0 >> 4) & 0x01));
}
static uint8_t mangled_ports_r(int offset)
{
	uint8_t d7d6 = raw_port(P_D7D6), d5d4 = raw_port(P_D5D4);
	const uint8_t d3d2 = raw_port(P_D3D2), d1d0 = raw_port(P_D1D0);
	const int shift = offset & 3;
	if (s_m == M_SPACEOD && (d3d2 & 0x04)) {   // (Space Odyssey's upright wiring)
		const uint8_t fc = raw_port(P_FC);
		d7d6 |= 0x60;
		d5d4 = (uint8_t)((d5d4 & ~0x1c) | ((~fc & 0x20) >> 3) | ((~fc & 0x10) >> 1) | ((~fc & 0x08) << 1) | 0xc0);
	}
	return demangle((uint8_t)(d7d6 >> shift), (uint8_t)(d5d4 >> shift), (uint8_t)(d3d2 >> shift), (uint8_t)(d1d0 >> shift));
}
static uint8_t port_fc_r(void)
{
	uint8_t fc = raw_port(P_FC);
	if (s_m == M_SPACEOD && (raw_port(P_D3D2) & 0x04)) {
		fc = (uint8_t)((fc & ~0x03) | ((fc & 0x02) >> 1) | ((fc & 0x01) << 1));
		fc &= 0x07;
	}
	return fc;
}
static uint8_t video_port_r(int offset)
{
	if (offset == 0)
		return 0xff;
	return (uint8_t)((b.vblank_latch << 0) | (b.video_flip << 1) | (b.video_control & 0x04) | 0xf8);
}

static uint8_t z_in1(uint8_t port)
{
	if (s_m == M_SINDBADM) {
		if (port == 0x42 || port == 0x43) return video_port_r(port & 1);
		if (port >= 0x80 && port <= 0x83) return i8255_read(&s_ppi, port & 3);
		if (port >= 0xf8 && port <= 0xfb) return mangled_ports_r(port);
		return 0;
	}
	switch (port) {
	case 0xbe: case 0xbf: return video_port_r(port & 1);
	case 0xf8: case 0xf9: case 0xfa: case 0xfb: return mangled_ports_r(port);
	case 0xfc: return port_fc_r();
	}
	if ((s_m == M_005 || s_m == M_MONSTERB || s_m == M_MONSTER2) && port >= 0x0c && port <= 0x0f)
		return i8255_read(&s_ppi, port & 3);
	if (s_m == M_SPACEOD && port >= 0x08 && port <= 0x0f) {   // (spaceod_back_port_r)
		update_partial(vpos_now());
		return (uint8_t)(0xfe | b.spaceod_bg_detect);
	}
	if (s_has_usb && port == 0x3f) {
		const uint8_t r = usb_status_r(&s_usb, usb_now());
		s_z.cyc += 200;   // (status_r: adjust_icount(-200))
		s_off += 200;
		return r;
	}
	return 0;
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	acc_begin();
	const uint8_t v = z_in1(port);
	s_off += 4;
	return v;
}

static void spaceod_back_port_w(int offset, uint8_t data)
{
	switch (offset & 7) {
	case 0: b.spaceod_bg_control = data; break;
	case 1: b.spaceod_hcounter = 0; b.spaceod_vcounter = 0; break;
	case 2:
		if (!(b.spaceod_bg_control & 0x02)) {
			if (!(b.spaceod_bg_control & 0x01)) b.spaceod_hcounter++;
			else b.spaceod_hcounter--;
		} else {
			if (!(b.spaceod_bg_control & 0x01)) b.spaceod_vcounter++;
			else b.spaceod_vcounter--;
		}
		break;
	case 3: update_partial(vpos_now()); b.spaceod_bg_detect = 0; break;
	case 4: b.bg_enable = data & 1; break;
	case 5: b.spaceod_fixed_color = data & 0x3f; break;
	}
}
static void monsterb_back_port_w(int offset, uint8_t data)
{
	if ((offset & 7) == 4) {
		b.bg_char_bank = data & 0x0f;
		b.bg_scrolly = (uint16_t)((data << 4) & 0x700);
		b.bg_enable = data & 0x80;
	}
}
static void pignewt_back_port_w(int offset, uint8_t data)
{
	switch (offset & 7) {
	case 0: b.bg_scrollx = (uint16_t)((b.bg_scrollx & 0x300) | data); break;
	case 1: b.bg_scrollx = (uint16_t)((b.bg_scrollx & 0x0ff) | ((data << 8) & 0x300)); b.bg_enable = data & 0x80; break;
	case 2: b.bg_scrolly = (uint16_t)((b.bg_scrolly & 0x300) | data); break;
	case 3: b.bg_scrolly = (uint16_t)((b.bg_scrolly & 0x0ff) | ((data << 8) & 0x300)); break;
	case 4:
		data = (uint8_t)((data & 0x09) | ((data >> 2) & 0x02) | ((data << 2) & 0x04));
		b.bg_char_bank = data & 0x0f;
		break;
	}
}
static void sindbadm_back_port_w(int offset, uint8_t data)
{
	if ((offset & 3) == 0)
		b.line = 0;   // (the IRQ's manual acknowledge)
	else if ((offset & 3) == 1) {
		b.bg_enable = data & 0x80;
		b.bg_scrollx = (uint16_t)((data << 6) & 0x300);
		b.bg_scrolly = (uint16_t)((data << 4) & 0x700);
		b.bg_char_bank = data & 0x03;
	}
}

static void z_out1(uint8_t port, uint8_t v)
{
	if (s_m == M_SINDBADM) {
		if (port == 0x42 || port == 0x43) { if (port & 1) b.video_control = v; }
		else if (port == 0x40 || port == 0x41) sindbadm_back_port_w(port & 1, v);
		else if (port >= 0x80 && port <= 0x83) i8255_write(&s_ppi, port & 3, v);
		return;
	}
	if (port == 0xbe || port == 0xbf) {
		if (port & 1)
			b.video_control = v;
		return;
	}
	switch (s_m) {
	case M_ASTROB:
		if (port == 0x38) segaspeech_data_w(&s_sp, speech_now(), v);
		else if (port == 0x3b) segaspeech_control_w(&s_sp, speech_now(), v);
		else if (port == 0x3e || port == 0x3f) astrob_sound_w(port & 1, v);
		break;
	case M_005: case M_MONSTERB: case M_MONSTER2:
		if (port >= 0x0c && port <= 0x0f)
			i8255_write(&s_ppi, port & 3, v);
		else if (s_m == M_MONSTERB && port >= 0xb8 && port <= 0xbd)
			monsterb_back_port_w(port - 0xb8, v);
		else if (s_m == M_MONSTER2 && port >= 0xb8 && port <= 0xbd)
			pignewt_back_port_w(port - 0xb8, v);
		else if (s_m == M_MONSTER2 && (port == 0xb4 || port == 0xb5)) {
			if (port == 0xb4) b.pignewt_bg_color_offset = v;
		}
		break;
	case M_SPACEOD:
		if (port == 0x0e || port == 0x0f) spaceod_sound_w(port & 1, v);
		else if (port >= 0x08 && port <= 0x0d) spaceod_back_port_w(port - 0x08, v);
		break;
	case M_PIGNEWT:
		if (port >= 0xb8 && port <= 0xbd) pignewt_back_port_w(port - 0xb8, v);
		else if (port == 0xb4) b.pignewt_bg_color_offset = v;
		else if (port == 0x3f) usb_data_w(&s_usb, usb_now(), v);
		break;
	}
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	acc_begin();
	z_out1(port, v);
	s_off += 4;
}

// ======================================================================== frame
static void irq_ack(void)
{
	if (s_m != M_SINDBADM)   // (Sindbad Mystery: a manual acknowledge)
		b.line = 0;
}

// the vblank (MAME's frame update at the screen's VBLANK, then its interrupt): the picture finished and taken, the
// inputs, the 555 latch, the flip latched, the IRQ when enabled
static void vblank(void)
{
	s_vbl_due = 0;
	if (s_bg == BG_SPACEOD)
		update_partial(H - 1);
	else
		draw_lines(0, H - 1);
	b.last_scan = H;
	rbx_video_wait_idle();
	memcpy(s_snap, s_screen, W * H);
	memcpy(s_snap_rgb, s_rgb, sizeof(s_rgb));
	rbx_video_frame_done();
	const uint8_t svc = raw_port(P_SERVICE) & 1;
	if (svc && !b.service_last)
		b.nmi_req = 1;
	b.service_last = svc;
	b.vblank_latch = 1;
	b.video_flip = b.video_control & 1;
	if (s_m == M_SINDBADM || (b.video_control & 0x04))
		b.line = 1;
}

// the events: [0] the 555 latch's clear, [1] the frame's first line (a timer: a timeslice's end), [2..] Sindbad
// Mystery's sound CPU's IRQs, the vblank last
#define NEV 8
static struct { long pos; int64_t t; int type; } s_ev[NEV];
static int s_nev, s_evi;
enum { EV_LATCH, EV_SCAN0, EV_AIRQ, EV_VBL };
static void ev_fire(void)
{
	const long q = cur_pos();
	while (s_evi < s_nev && s_ev[s_evi].pos <= q) {
		const int type = s_ev[s_evi].type;
		const int64_t t = s_ev[s_evi].t;
		s_evi++;
		if (s_m == M_SINDBADM)
			aud_run_to(t);
		switch (type) {
		case EV_LATCH: b.vblank_latch = 0; break;
		case EV_AIRQ: b.a_irq = 1; b.airq_next += AIRQ_AS; break;
		case EV_VBL: vblank(); break;
		}
	}
	s_ev_at = s_evi < s_nev ? s_ev[s_evi].pos : LONG_MAX;
}
static void ev_add(int64_t t, int type)
{
	if (s_nev >= NEV)
		return;
	const long p = pos_of(t);
	int i = s_nev++;
	while (i > 0 && (s_ev[i - 1].pos > p || (s_ev[i - 1].pos == p && s_ev[i - 1].t > t))) {
		s_ev[i] = s_ev[i - 1];
		i--;
	}
	s_ev[i].pos = p;
	s_ev[i].t = t;
	s_ev[i].type = type;
}

// the Z80 to cycle end, as MAME's z80.lst (see segag80v.c)
static void run_to(long end)
{
	while ((long)(s_z.cyc - (unsigned long)end) < 0) {
		const int nmi = b.nmi_req;
		if (nmi || (b.line && s_z.iff1 && !s_z.iff_delay && !z80_after_ei(&s_z))) {
			s_ist = (long)s_z.cyc;
			s_off = nmi ? 5 : 7;
			s_pfx = 0;
			s_k = 0;
			memset(s_gap, 0, sizeof(s_gap));
			if (nmi) {
				b.nmi_req = 0;
				z80_gen_nmi(&s_z);
			}
			z80_check_interrupts(&s_z, nmi ? 0 : 1);
			if (!nmi)
				irq_ack();
			continue;
		}
		if (s_z.halted) {
			// (a halted CPU fetches at PC: s_m1wait + 4 cycles a time; up to the next event)
			const long stop = s_ev_at < end ? s_ev_at : end;
			const unsigned long per = 4 + (unsigned long)s_m1wait;
			const long left = stop - (long)s_z.cyc;
			const unsigned long n = left > 0 ? ((unsigned long)left + per - 1) / per : 1;
			s_z.cyc += per * n;
			s_z.r = (uint8_t)((s_z.r & 0x80) | ((s_z.r + n) & 0x7f));
			s_ist = (long)s_z.cyc;
			s_off = 0;
			if (s_z.cyc >= (unsigned long)s_ev_at && s_ev_at != LONG_MAX)
				ev_fire();
			continue;
		}
		s_z.int_pending = 0;
		z80_step(&s_z);
	}
}

static void g80r_frame(void)
{
	b.mixed = 0;
	s_usb_n = 0;
	b.out_n = out_count(FRAME_AS);
	if (b.out_n > OUT_MAX)
		b.out_n = OUT_MAX;
	// the events of this frame (the vblank at its end)
	s_nev = s_evi = 0;
	if (b.vblank_latch)
		ev_add(LATCH_AS, EV_LATCH);
	if (s_m == M_SINDBADM) {
		ev_add(38 * SCAN_AS, EV_SCAN0);
		for (int64_t t = b.airq_next; t < FRAME_AS && s_nev < NEV - 1; t += AIRQ_AS)
			ev_add(t, EV_AIRQ);
	}
	ev_add(FRAME_AS, EV_VBL);
	s_vbl_due = 1;
	s_vbl_at = pos_of(FRAME_AS);
	s_ev_at = s_ev[0].pos;
	if (s_ev_at <= 0)
		ev_fire();
	if (s_vbl_at > 0)
		run_to(s_vbl_at);
	if (s_evi < s_nev) {   // (the events left, the vblank at the latest: at the CPU's time)
		const long save_ist = s_ist;
		const uint32_t save_off = s_off;
		s_ist = (long)s_z.cyc;
		s_off = 0;
		s_ev_at = s_ev[s_evi].pos;
		ev_fire();
		s_ist = save_ist;
		s_off = save_off;
	}
	b.local += (int64_t)s_z.cyc * CPU_AS;
	s_ist -= (long)s_z.cyc;
	s_z.cyc = 0;
	// the sound to the vblank
	if (s_m == M_SINDBADM) {
		aud_run_to(FRAME_AS);
		b.a_local += (int64_t)s_a.cyc * AUD_AS - FRAME_AS;
		s_a.cyc = 0;
		b.airq_next -= FRAME_AS;
	}
	mix_to_n(b.out_n);
	if (s_has_usb) {
		const int64_t ticks = (FRAME_AS + b.usb_base) / USB_TICK_AS;
		usb_run_to(&s_usb, ticks);
		usb_rebase(&s_usb, ticks);
		b.usb_base = FRAME_AS + b.usb_base - ticks * USB_TICK_AS;
	}
	int32_t spf = 0;
	if (s_has_speech) {
		spf = (int32_t)(((double)FRAME_AS + b.sp_base) * (double)SPEECH_CPU_HZ / 1e18);
		segaspeech_frame(&s_sp, spf);
		b.sp_base = (double)FRAME_AS + b.sp_base - (double)spf * 1e18 / (double)SPEECH_CPU_HZ;
	}
	for (int i = 0; i < b.out_n; i++) {
		int32_t ext = s_mix[i] + (s_has_usb ? s_usbbuf[i < s_usb_n ? i : (s_usb_n ? s_usb_n - 1 : 0)] : 0);
		if (s_has_usb && !s_usb_n)
			ext = s_mix[i];
		int32_t v = ext;
		if (s_has_speech) {
			int k = s_sp.nsamp ? i * s_sp.nsamp / b.out_n : 0;
			v = (k < s_sp.nsamp ? s_sp.out[k] : 0) + (k < s_sp.nsamp && !s_sp.ext_on[k] ? 0 : ext);
		}
		rbx_audio_put(b.muted ? 0 : v);
	}
	if (s_has_speech)
		s_sp.nsamp = 0;
	// the next frame's time base
	b.out_ph = b.out_ph + (int64_t)b.out_n * OUT_AS - FRAME_AS;
	if (b.s005_timer != INT64_MAX)
		b.s005_timer -= FRAME_AS;
	b.s005_t -= FRAME_AS;
	b.n_local -= FRAME_AS;
	b.local -= FRAME_AS;
	s_ist = 0;
	s_off = 0;
}

static void g80r_render(void)
{
	for (int i = 0; i < 128; i++)
		rbx_video.palette[i] = s_snap_rgb[i];
	for (int y = 0; y < H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *s = s_snap + y * W;
		for (int x = 0; x < W; x++)
			d[x] = s[x];
	}
}

static void g80r_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.scrambled_pc = 0xffff;
	b.last_scan = H;
	b.s005_timer = INT64_MAX;
	b.airq_next = AIRQ_AS;
	for (int c = 0; c < NCH; c++)
		b.ch[c].idx = -1;
	for (int i = 0; i < 64; i++)
		set_pal(i);
	if (s_bg == BG_SPACEOD) {   // (the fixed background palette)
		static const int res[2] = { 1800, 1200 };
		double tw[2], tg[2], tb[2];
		const int cnt[3] = { 2, 2, 2 };
		const int *const rs[3] = { res, res, res };
		double *const ws[3] = { tw, tg, tb };
		res_weights(3, cnt, rs, ws, 220);
		for (int i = 0; i < 64; i++) {
			const int r = (i >> 4) & 3, g = (i >> 2) & 3, bl = i & 3;
			const int rr = (int)(tw[0] * (r & 1) + tw[1] * (r >> 1) + 0.5);
			const int gg = (int)(tw[0] * (g & 1) + tw[1] * (g >> 1) + 0.5);
			const int bb = (int)(tw[0] * (bl & 1) + tw[1] * (bl >> 1) + 0.5);
			s_rgb[64 + i] = (uint32_t)(rr << 16 | gg << 8 | bb);
		}
	} else
		for (int i = 64; i < 128; i++)
			set_pal(i);
	memset(s_screen, 0, W * H);
	z80_init(&s_z);
	s_z.read_byte = z_read;
	s_z.write_byte = z_write;
	s_z.port_in = z_in;
	s_z.port_out = z_out;
	s_z.userdata = NULL;
	s_z.int_data = 0xff;
	s_z.cyc = 0;
	s_pfx = 0;
	s_ist = 0;
	s_off = 0;
	if (s_has_speech)
		segaspeech_reset(&s_sp);
	if (s_has_usb)
		usb_reset(&s_usb);
	if (s_m == M_005 || s_m == M_MONSTERB || s_m == M_MONSTER2 || s_m == M_SINDBADM)
		i8255_reset(&s_ppi);
	if (s_m == M_005)
		s005_update_data(0);
	if (s_m == M_MONSTERB || s_m == M_MONSTER2) {
		mcs48_reset(&s_n7751);
		b.i43_p2out = 0x0f;
		static const double dec[6] = { 0.5, 0.5, 0.5, 0.5, 0.5, 0.5 };
		tms36xx_init(&s_tms, 247, dec, 0);
	}
	if (s_m == M_SINDBADM) {
		z80_init(&s_a);
		s_a.read_byte = a_read;
		s_a.write_byte = a_write;
		s_a.port_in = a_in;
		s_a.port_out = a_out;
		s_a.int_data = 0xff;
		sn76496_reset(&s_sn[0]);
		sn76496_reset(&s_sn[1]);
	}
	s_usb_n = 0;
}

static int g80r_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

static void g80r_exit(void)
{
	rbx_video_wait_idle();
	usb_set_thread(&s_usb, 0);
	z80_m1_read = NULL;
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
		s_samp_len[i] = 0;
	}
	free(s_rom); s_rom = NULL;
	free(s_op); s_op = NULL;
	free(s_gfx1); s_gfx1 = NULL;
	free(s_dec); s_dec = NULL;
	free(s_screen); s_screen = NULL;
	free(s_snap); s_snap = NULL;
}

static int g80r_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	s_bg = s_bgtype[s_m];
	uint32_t rsize = 0;
	const uint8_t *rom = rbx_region("maincpu", &rsize);
	if (!rom || rsize < 0xc000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_rom = malloc(0xc000);
	s_screen = calloc(W * H, 1);
	s_snap = calloc(W * H, 1);
	if (!s_rom || !s_screen || !s_snap)
		goto oom;
	memcpy(s_rom, rom, 0xc000);
	if (s_m == M_MONSTER2 || s_m == M_SINDBADM) {   // (the encrypted Z80s)
		s_op = malloc(0x8000);
		if (!s_op)
			goto oom;
		if (segacrpt_decode(s_m == M_MONSTER2 ? "315-5006" : "315-5028", s_rom, s_op) < 0) {
			rbx_fail("%s: decryption missing", g->set);
			g80r_exit();
			return -1;
		}
	}
	s_m1wait = s_op ? WAIT_STATES : 2 * WAIT_STATES;
	s_gfx1 = NULL;
	s_gfx1_size = s_gfx2_size = 0;
	if (s_bg != BG_NONE) {
		uint32_t s1 = 0, s2 = 0;
		const uint8_t *g1 = rbx_region("gfx1", &s1);
		s_gfx2 = rbx_region("gfx2", &s2);
		if (!g1 || !s_gfx2 || !s1 || !s2) {
			rbx_fail("%s: ROM regions missing", g->set);
			g80r_exit();
			return -1;
		}
		s_gfx1 = malloc(s1);
		if (!s_gfx1)
			goto oom;
		memcpy(s_gfx1, g1, s1);
		s_gfx1_size = s1;
		s_gfx2_size = s2;
		if ((s_m == M_MONSTERB || s_m == M_MONSTER2 || s_m == M_PIGNEWT) && s1 >= 0x10000) {   // (monsterb_expand_gfx)
			for (int i = 0; i < 16; i++) {
				memcpy(&s_gfx1[0x0000 + i * 0x800], &g1[0x0000 + (i & 3) * 0x800], 0x800);
				memcpy(&s_gfx1[0x8000 + i * 0x800], &g1[0x2000 + (i >> 2) * 0x800], 0x800);
			}
		}
		// the tiles decoded: Space Odyssey's 6 planes (gfx_8x8x6_planar, plane p at p / 6 of the region: bit p),
		// the others' 2 (gfx_8x8x2_planar: the upper half the high bit)
		const int planes = s_bg == BG_SPACEOD ? 6 : 2;
		const uint32_t frac = s1 / (uint32_t)planes;
		s_ntiles = frac / 8;
		s_dec = malloc((size_t)s_ntiles * 64);
		if (!s_dec)
			goto oom;
		for (uint32_t t = 0; t < s_ntiles; t++)
			for (int r = 0; r < 8; r++)
				for (int c = 0; c < 8; c++) {
					int v = 0;
					for (int p = 0; p < planes; p++)
						v |= ((s_gfx1[p * frac + t * 8 + r] >> (7 - c)) & 1) << p;
					s_dec[t * 64 + r * 8 + c] = (uint8_t)v;
				}
		free(s_gfx1);
		s_gfx1 = NULL;
	}
	s_has_speech = s_m == M_ASTROB;
	s_has_usb = s_m == M_PIGNEWT;
	if (s_has_speech) {
		uint32_t cs = 0, ds = 0;
		const uint8_t *cpu = rbx_region("speech:cpu", &cs), *data = rbx_region("speech:data", &ds);
		if (!cpu || cs < 0x800 || !data || ds < 0x4000) {
			rbx_fail("%s: ROM regions missing", g->set);
			g80r_exit();
			return -1;
		}
		segaspeech_init(&s_sp, cpu, data);
	}
	if (s_has_usb) {
		usb_init(&s_usb, b.usbram, usb_put);
		usb_set_thread(&s_usb, 1);   // (its sound on the rbx_aux worker)
	}
	uint32_t ps = 0;
	if (s_m == M_005) {
		uint32_t ss = 0;
		s_005rom = rbx_region("005", &ss);
		s_prom = rbx_region("proms", &ps);
		if (!s_005rom || ss < 0x800 || !s_prom || ps < 0x20) {
			rbx_fail("%s: ROM regions missing", g->set);
			g80r_exit();
			return -1;
		}
	}
	memset(&s_ppi, 0, sizeof(s_ppi));
	s_ppi.tri_pa = s_ppi.tri_pb = s_ppi.tri_pc = 0xff;
	s_ppi.out_pa = ppi_out_pa;
	s_ppi.out_pb = ppi_out_pb;
	s_ppi.out_pc = ppi_out_pc;
	s_ppi.in_pc = ppi_in_pc;
	if (s_m == M_SINDBADM) {
		s_ppi.in_pb = ppi_in_pb;
		s_ppi.tri_pc = 0x80;
		uint32_t as = 0;
		s_audrom = rbx_region("audiocpu", &as);
		if (!s_audrom || as < 0x2000) {
			rbx_fail("%s: ROM regions missing", g->set);
			g80r_exit();
			return -1;
		}
		for (int i = 0; i < 2; i++) {
			const uint32_t clk = i ? 2000000 : 4000000;
			s_sn_div[i] = (int)(clk / 2 / OUT_RATE);
			sn76496_init(&s_sn[i], clk, SN76496_CONFIG, 256, s_sn_div[i], 0);
		}
	}
	if (s_m == M_MONSTERB || s_m == M_MONSTER2) {
		uint32_t rs = 0;
		s_7751rom = rbx_region("soundbrd:audiocpu", &rs);
		s_7751data = rbx_region("soundbrd:upd7751", &s_7751data_size);
		s_prom = rbx_region("prom", &ps);
		if (!s_7751rom || rs < 0x400 || !s_7751data || !s_prom || ps < 0x10) {
			rbx_fail("%s: ROM regions missing", g->set);
			g80r_exit();
			return -1;
		}
		mcs48_init(&s_n7751, MCS48_I8048);
		s_n7751.rom = s_7751rom;
		s_n7751.rom_mask = 0x3ff;
		s_n7751.port_r = n_port_r;
		s_n7751.port_w = n_port_w;
		s_n7751.test_r = n_test_r;
		s_n7751.bus_r = n_bus_r;
		s_n7751.prog_w = i8243_prog_w;
	}
	z80_m1_read = z_m1;
	static const char *const port_tags[6] = { "D7D6", "D5D4", "D3D2", "D1D0", "FC", "SERVICESW" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(port_tags[i]);
	// the palette's resistor networks (video_start)
	static const int rg_res[3] = { 4700, 2400, 1200 }, b_res[2] = { 2000, 1000 };
	const int cnt[3] = { 3, 3, 2 };
	const int *const rs[3] = { rg_res, rg_res, b_res };
	double *const ws[3] = { s_rw, s_gw, s_bw };
	res_weights(3, cnt, rs, ws, 220);
	if (rbx_video_setup(W, H, 128) || rbx_audio_setup(OUT_RATE))
		goto oom;
	// the samples
	static const char *const astrob_names[] = { "invadr1", "winvadr1", "invadr2", "winvadr2", "invadr3", "winvadr3",
		"invadr4", "winvadr4", "asteroid", "refuel", "pbullet", "ebullet", "eexplode", "pexplode", "deedle", "sonar", NULL };
	static const char *const s005_names[] = { "lexplode", "sexplode", "dropbomb", "shoot", "missile", "helicopt",
		"whistle", NULL };
	static const char *const spaceod_names[] = { "fire", "bomb", "eexplode", "pexplode", "warp", "birth", "scoreup",
		"ssound", "accel", "damaged", "erocket", NULL };
	static const char *const monsterb_names[] = { "zap", "jumpdown", NULL };
	const char *const *names = NULL;
	const char *set = NULL;
	s_samp_gain = 0.25f;
	switch (s_m) {
	case M_ASTROB: names = astrob_names; set = "astrob"; break;
	case M_005: names = s005_names; set = "005"; break;
	case M_SPACEOD: names = spaceod_names; set = "spaceod"; break;
	case M_MONSTERB: case M_MONSTER2: names = monsterb_names; set = "monsterb"; break;
	}
	if (set) {
		rbx_zip *z = rbx_samples_open(set);
		for (int i = 0; z && names[i] && i < NSAMP; i++)
			s_samp[i] = rbx_sample_load(z, names[i], OUT_RATE, &s_samp_len[i]);
		if (z)
			rbx_zip_close(z);
	}
	g80r_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	g80r_exit();
	return -1;
}

static int g80r_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "g80r", &b, (uint32_t)offsetof(struct g80r_state, state_end));
	z80 z = s_z;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = z_read; z.write_byte = z_write; z.port_in = z_in; z.port_out = z_out; z.userdata = NULL;
		z.read_map = NULL; z.op_rom = NULL;
		s_z = z;
	}
	rc |= rbx_state_io(ctx, "screen", s_screen, W * H);
	if (s_has_speech) {
		rc |= rbx_state_io(ctx, "sp_cpu", (uint8_t *)&s_sp.cpu + MCS48_STATE_OFFSET, (uint32_t)MCS48_STATE_SIZE);
		rc |= rbx_state_io(ctx, "sp", (uint8_t *)&s_sp + SEGASPEECH_STATE_OFFSET, (uint32_t)SEGASPEECH_STATE_SIZE);
		if (load)
			segaspeech_restore(&s_sp);
	}
	if (s_has_usb) {
		rc |= rbx_state_io(ctx, "usb_cpu", (uint8_t *)&s_usb.cpu + MCS48_STATE_OFFSET, (uint32_t)MCS48_STATE_SIZE);
		rc |= rbx_state_io(ctx, "usb", (uint8_t *)&s_usb + USB_STATE_OFFSET, (uint32_t)USB_STATE_SIZE);
		if (load)
			usb_restore(&s_usb);
	}
	if (s_m == M_005 || s_m == M_MONSTERB || s_m == M_MONSTER2 || s_m == M_SINDBADM)
		rc |= rbx_state_io(ctx, "ppi", (uint8_t *)&s_ppi + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	if (s_m == M_MONSTERB || s_m == M_MONSTER2) {
		rc |= rbx_state_io(ctx, "n7751", (uint8_t *)&s_n7751 + MCS48_STATE_OFFSET, (uint32_t)MCS48_STATE_SIZE);
		rc |= rbx_state_io(ctx, "tms", &s_tms, TMS36XX_STATE_SIZE);
	}
	if (s_m == M_SINDBADM) {
		z80 a = s_a;
		rc |= rbx_state_io(ctx, "a80", &a, sizeof(a));
		if (!rc && load) {
			a.read_byte = a_read; a.write_byte = a_write; a.port_in = a_in; a.port_out = a_out; a.userdata = NULL;
			a.read_map = NULL; a.op_rom = NULL;
			s_a = a;
		}
		rc |= rbx_state_io(ctx, "sn0", &s_sn[0], sn76496_state_size());
		rc |= rbx_state_io(ctx, "sn1", &s_sn[1], sn76496_state_size());
	}
	if (load && !rc) {   // (the palette from its RAM)
		for (int i = 0; i < 64; i++)
			set_pal(i);
		if (s_bg != BG_SPACEOD)
			for (int i = 64; i < 128; i++)
				set_pal(i);
	}
	return rc ? -1 : 0;
}

static int g80r_save(void *ctx) { return g80r_state(ctx, 0); }
static int g80r_load(void *ctx) { return g80r_state(ctx, 1); }

const rbx_driver rbx_drv_segag80r = { "Sega G80 Raster", g80r_init, g80r_exit, g80r_reset, g80r_frame, g80r_save,
                                      g80r_load, g80r_supported, g80r_render, NULL };
