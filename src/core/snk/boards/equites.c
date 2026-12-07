/*  Alpha Denshi Equites hardware (Equites, Bull Fighter, The Koukou Yakyuu, Gekisou, Bingo Time). Ported from MAME 0.289
    src/mame/alpha/equites.cpp (BSD-3-Clause, copyright-holders: Acho A. Tang, Nicola Salmoria) and
    src/mame/alpha/ad_sound.cpp (BSD-3-Clause, the 59MC07 and 60MC01 sound boards), with the 8155 timer of
    src/devices/machine/i8155.cpp (BSD-3-Clause, copyright-holders: Curt Coder, AJR).
    A 68000 at 3 MHz (IRQ 2 at line 232, IRQ 1 at line 24), the ALPHA-8303 / 8505 protection MCU (machine/alpha8201: an
    HMCS44 at 500 kHz with MAME's perfect quantum against the 68000), a 32x32 2bpp text layer, a 16x16 3bpp scrolled
    background and 55 16x14 3bpp sprites, 256 PROM colours. Sound board 59MC07: an 8085A at 6.144 MHz with an 8155
    (RAM, ports, the timer on TRAP), an MSM5232 (its clock from the FRQ pot), an AY-3-8910 and two 6-bit DACs (the
    bongo samples are not played: no sample set, as MAME without one). Bingo Time's 60MC01: a Z80 and an AY-3-8910.
    256 x 208 at 60 Hz.
    Splendor Blast / High Voltage (src/mame/alpha/splendor.cpp, BSD-3-Clause, same authors, split from equites.cpp):
    the 68000 at 6 MHz, the same MCU and 59MC07 sound board, a 512x512 2bpp background squeezed by the scaling PROMs
    (MAME's copy_bg) and 24 32x32 3bpp sprites scaled by the sprite PROM in y (x by MAME's formula). 256 x 192.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/i8080/i8080.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/msm5232.h"
#include "../../video/gfxlayout.h"
#include "../machine/alpha8201.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { M_EQUITES, M_GEKISOU, M_BNGOTIME, M_SPLNDRBT, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "equites", "gekisou", "bngotime", "splndrbt" };

#define LINES 256
#define FRAME_MHZ 60000
#define EQ_VIS_Y0 24
#define EQ_VIS_H 208
#define SP_VIS_Y0 32          // (splendor: visarea 32-223)
#define SP_VIS_H 192
#define EQ_MAIN_CLOCK 3000000 // 12 MHz / 4
#define SP_MAIN_CLOCK 6000000 // (splendor) 24 MHz / 4
#define MCU_CLOCK 125000      // 4 MHz / 8, 4 clocks a cycle
#define SND_CLOCK 3072000     // the 8085A's 6.144 MHz / 2 (the 8155's clock too)
#define AY_CLOCK 1536000      // 6.144 MHz / 4
#define Z80_CLOCK 4000000     // (60MC01) 16 MHz / 4
#define Z80_AY_CLOCK 2000000  // 16 MHz / 8
#define MSM_MIN 214000
#define MSM_MAX 6144000

static int s_m;
static uint8_t *s_rom, *s_srom, *s_proms;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_chars, s_tiles, s_sprites;
static int s_p_in0, s_p_in1;
static uint32_t s_msm_clock, s_rate;
static alpha8201_t s_mcu;
static i8080_t s_snd;
static z80 s_z;
static ay8910_t s_ay;
static msm5232_t s_msm;
static int32_t *s_mix, *s_tmp, *s_msmq;
static int s_mix_cap, s_mix_n, s_msmq_n, s_msmq_cap;
static int32_t s_msm_last;
static int s_vis_y0, s_vis_h;
static uint32_t s_main_clock;
// (splendor) the scaling PROMs: per output line, the background's source columns (MAME copy_bg's walk) and line steps
static const uint8_t *s_scale1, *s_scale2;
static uint8_t (*s_bgx)[128];     // [256] source x of output column 128 + k (and 127 - k mirrored)
static uint8_t s_bgxn[256];       // the count of those columns
static uint8_t s_sprxx[16][32];   // sprite source column by scalex and x (MAME's formula, no division at draw time)
#define VIS_Y0 s_vis_y0
#define VIS_H s_vis_h

static struct eq_state {
	uint16_t ram[0x800];      // 040000-040fff
	uint16_t bgram[0x800];    // 0c0000-0c0fff (bg_videoram: the first 0x100 words)
	uint8_t fgram[0x800];     // 080000-080fff, low bytes
	uint16_t spr[0x100];      // 100000-1001ff
	uint8_t snd_ram[0x800];   // (60MC01) 8000-87ff
	uint8_t i8155_ram[0x100];
	uint16_t scroll;          // scrollreg: x << 8 | y
	uint8_t bgcolor, flip, latch, unknown_bit;
	uint8_t soundlatch;
	// main CPU / MCU time
	uint64_t frac_main, frac_mcu, frac_snd, frac_z;
	int32_t debt;
	// 8155 (in 8085 cycles)
	uint8_t c_cmd, c_status, c_out[3], c_to, c_even, c_timer_on, c_tc_on;
	uint16_t c_len, c_loaded;
	int64_t c_half, c_tc;
	int64_t snd_t;            // 8085 cycles given (the CPU is at snd_t - icount)
	// sound board
	uint8_t dac_latch, ay_pa, ay_pb, prom_addr;
	float cymvol, hihatvol;
	int64_t snd_done;         // the time the chips are rendered to (8085 cycles)
	uint32_t msm_ph;
	int64_t msm_acc;
	int32_t msm_cnt;
	int32_t z_irq_count;
	uint64_t z_t;             // (60MC01) Z80 cycles from the reset to its cycle counter's z_cyc0
	uint32_t z_cyc0;
	int64_t snd_target;
	uint8_t state_end;
	// (splendor, saved as its own chunk)
	uint16_t sp_scrollx, sp_scrolly;
	uint8_t sp_charbank;
	uint8_t sp_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint8_t fg[0x800];
	uint16_t bg[0x400];
	uint16_t spr[0x100];
	uint16_t scroll, scrollx, scrolly;
	uint8_t bgcolor, flip, charbank;
} *s_snap;
static uint32_t s_pal[256];
static uint8_t s_clut[0x80];
static uint8_t s_bgclut[0x80], s_spclut[0x100];   // (splendor) the background (+ 0x10) and sprite CLUTs

// ---- sound board 59MC07 ----
static int64_t snd_now(void) { return b.snd_t - s_snd.s.icount; }

static void msm_gains(void)
{
	// MAME's routes x output gains (8155 port A: group 1 / 2, port C: the solo outputs), 1/256
	static const double route[11] = { 0.7 / 2.2, 0.7 / 1.5, 0.7, 0.7, 0.7 / 2.2, 0.7 / 1.5, 0.7, 0.7, 0.7, 0.7, 0.084 };
	double g[11];
	for (int i = 0; i < 11; i++)
		g[i] = 1.0;
	if (b.c_cmd & 1) {   // (the gains are set by the port's writes once it is an output: MAME's default 1.0 before)
		for (int i = 0; i < 4; i++) g[i] = (b.c_out[0] >> 4) / 15.0;
		for (int i = 4; i < 8; i++) g[i] = (b.c_out[0] & 0x0f) / 15.0;
	}
	if ((b.c_cmd & 0x0c) == 0x0c) {
		g[8] = (b.c_out[2] & 0x0f) / 15.0;
		g[9] = (b.c_out[2] & 0x20) ? (b.c_out[2] & 0x0f) / 15.0 : 0;
	}
	g[10] = b.hihatvol + b.cymvol * (b.ay_pb & 3) * 0.33f;
	for (int i = 0; i < 11; i++)
		s_msm.gain[i] = (int32_t)(route[i] * g[i] * 256.0 + 0.5);
}

static int32_t s_dac_v[2];   // (the two DACs' levels, added to the AY's samples by snd_run_to)

// render the sound chips up to 8085 time t
static void snd_run_to(int64_t t)
{
	if (t <= b.snd_done)
		return;
	const int64_t t0 = b.snd_done;
	b.snd_done = t;
	if (s_m == M_BNGOTIME)
		return;
	// AY: half the 8085's clock
	const uint32_t ayclk = (uint32_t)((t >> 1) - (t0 >> 1));
	int room = s_mix_cap - s_mix_n;
	if (room > 0 && ayclk) {
		memset(s_tmp, 0, sizeof(int32_t) * (size_t)room);
		const int n = ay8910_render(&s_ay, ayclk, s_tmp, room);
		const int32_t dac = s_dac_v[0] + s_dac_v[1];
		int32_t *o = s_mix + s_mix_n;
		for (int i = 0; i < n; i++)
			o[i] = (int32_t)(((int64_t)s_tmp[i] * 6881) >> 16) + dac;   // (route 0.105)
		s_mix_n += n;
	}
	// MSM5232 at its own rate, averaged down to the output rate
	const uint64_t m1 = (uint64_t)t * s_msm_clock / SND_CLOCK, m0 = (uint64_t)t0 * s_msm_clock / SND_CLOCK;
	const uint32_t mclk = (uint32_t)(m1 - m0);
	if (mclk) {
		const uint32_t mrate = s_msm_clock / 16;
		int32_t nat[2048];
		uint32_t left = mclk;
		while (left) {
			uint32_t c = left > 16 * 1024 ? 16 * 1024 : left;
			left -= c;
			memset(nat, 0, sizeof(nat));
			const int n = msm5232_render(&s_msm, c, nat, 2048);
			for (int i = 0; i < n; i++) {
				b.msm_acc += nat[i];
				b.msm_cnt++;
				b.msm_ph += s_rate;
				if (b.msm_ph >= mrate) {
					b.msm_ph -= mrate;
					const int32_t v = (int32_t)(b.msm_acc / b.msm_cnt);
					b.msm_acc = 0;
					b.msm_cnt = 0;
					if (s_msmq_n < s_msmq_cap)
						s_msmq[s_msmq_n++] = v;
				}
			}
		}
	}
}

static void snd_sync(void) { snd_run_to(snd_now()); }

static void update_dac(void)
{
	// one latch for two DAC channels, enabled by 8155 port B bits 0 / 1 (6-bit R-2R, route 0.35)
	const int32_t v = (int32_t)(((b.dac_latch & 63) / 32.0 - 1.0) * 0.35 * 32768.0);   // (MAME's DAC range -1 .. 1)
	if (b.c_out[1] & 1)
		s_dac_v[0] = v;
	if (b.c_out[1] & 2)
		s_dac_v[1] = v;
}

static void dac_from_state(void)
{
	s_dac_v[0] = s_dac_v[1] = (int32_t)(-0.35 * 32768.0);   // (value 0: the range's low end)
}

static void timer_output(int to)
{
	if (to == b.c_to)
		return;
	b.c_to = (uint8_t)to;
	if (!to)   // i8155_timer_pulse: TRAP asserted on the low edge
		i8080_set_input(&s_snd, I8085_TRAP_LINE, 1);
}

static uint16_t timer_count(int64_t now)
{
	if (b.c_timer_on) {   // (counts down by twos)
		int64_t rem = b.c_half - now;
		if (rem < 0)
			rem = 0;
		uint32_t v = (uint32_t)((rem + 1) << 1);
		if (v > (uint32_t)(b.c_loaded & 0x3ffe))
			v = b.c_loaded & 0x3ffe;
		return (uint16_t)(v | (b.c_even ? 0 : 1));
	}
	return b.c_len;
}

static void timer_stop(int64_t now)
{
	if (b.c_timer_on) {
		b.c_loaded = (uint16_t)((b.c_loaded & 0xc000) | timer_count(now));
		b.c_timer_on = 0;
	}
	b.c_tc_on = 0;
	timer_output(1);
}

static void timer_reload(int64_t now)
{
	b.c_loaded = b.c_len;
	if ((b.c_len & 0x3fff) < 2) {
		timer_stop(now);
		return;
	}
	b.c_even = 0;
	b.c_half = now + ((b.c_len & 0x3ffe) >> 1) + (b.c_len & 1);
	b.c_timer_on = 1;
	timer_output(1);
}

static void timer_half(int64_t t)
{
	const int mode = (b.c_loaded >> 8) & 0xc0;
	if (b.c_even) {
		timer_output(1);
		b.c_even = 0;
		if (!(mode & 0x40) || (b.c_cmd & 0xc0) == 0x80)
			timer_stop(t);
		else
			timer_reload(t);
	} else {
		b.c_half = t + ((b.c_loaded & 0x3ffe) >> 1);
		b.c_even = 1;
		if (!(mode & 0x80))
			timer_output(0);
		else {
			const int l = (b.c_loaded & 0x3ffe) < 2 ? 2 : (b.c_loaded & 0x3ffe);
			b.c_tc = t + ((l - 2) >> 1);
			b.c_tc_on = 1;
		}
	}
}

static void timer_tc(void)
{
	b.c_tc_on = 0;
	if ((b.c_loaded >> 8) & 0x80)
		timer_output(0);
	b.c_status |= 0x40;
}

static void i8155_port_w(int port, uint8_t data)
{
	b.c_out[port] = data;
	const int out = port == 0 ? (b.c_cmd & 1) : port == 1 ? (b.c_cmd & 2) : ((b.c_cmd & 0x0c) == 0x0c);
	if (!out)
		return;
	snd_sync();
	if (port == 1)
		update_dac();
	else
		msm_gains();
}

static void i8155_command(uint8_t data)
{
	const uint8_t old = b.c_cmd;
	b.c_cmd = data;
	snd_sync();
	if ((data & 1) && !(old & 1))
		msm_gains();
	if ((data & 2) && !(old & 2))
		update_dac();
	if ((data & 0x0c) == 0x0c && (old & 0x0c) != 0x0c)
		msm_gains();
	switch (data & 0xc0) {
	case 0x40: timer_stop(snd_now()); break;
	case 0xc0:
		if (!b.c_timer_on)
			timer_reload(snd_now());
		break;
	}
}

static uint8_t i8155_io_r(int offset)
{
	switch (offset & 7) {
	case 0: {
		const uint8_t d = b.c_status;
		b.c_status &= (uint8_t)~0x40;
		return d;
	}
	case 1: return (b.c_cmd & 1) ? b.c_out[0] : 0;
	case 2: return (b.c_cmd & 2) ? b.c_out[1] : 0;
	case 3: return (uint8_t)((((b.c_cmd & 0x0c) == 0x0c) ? b.c_out[2] : 0) | 0xc0);
	case 4: return (uint8_t)(timer_count(snd_now()) & 0xff);
	case 5: return (uint8_t)(((timer_count(snd_now()) >> 8) & 0x3f) | ((b.c_loaded >> 8) & 0xc0));
	}
	return 0;
}

static void i8155_io_w(int offset, uint8_t data)
{
	switch (offset & 7) {
	case 0: i8155_command(data); break;
	case 1: i8155_port_w(0, data); break;
	case 2: i8155_port_w(1, data); break;
	case 3: i8155_port_w(2, data & 0x3f); break;
	case 4: b.c_len = (uint16_t)((b.c_len & 0xff00) | data); break;
	case 5: b.c_len = (uint16_t)(data << 8 | (b.c_len & 0xff)); break;
	}
}

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000)
		return a < s_srom_size ? s_srom[a] : 0;
	if (a == 0xc000)
		return b.soundlatch;
	if (a >= 0xe000 && a < 0xe100)
		return b.i8155_ram[a & 0xff];
	return 0;
}

static void ay_port_a_w(void *u, uint8_t data)
{
	(void)u;
	b.ay_pa = data;   // (the bongo samples: none)
}

static void ay_port_b_w(void *u, uint8_t data)
{
	(void)u;
	if (data & ~b.ay_pb & 0x08)
		b.cymvol = 1.0f;
	if (data & ~b.ay_pb & 0x04)
		b.hihatvol = 0.8f;
	if (~data & 0x40)
		b.hihatvol = 0.0f;
	b.ay_pb = data;
}

static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000 && a < 0xe100) {
		b.i8155_ram[a & 0xff] = v;
		return;
	}
	if (a >= 0xc080 && a <= 0xc08d) {
		snd_sync();
		msm5232_write(&s_msm, a - 0xc080, v);
		return;
	}
	if (a == 0xc0a0 || a == 0xc0a1) {   // data_address_w: c0a0 data, c0a1 address
		snd_sync();
		ay8910_write(&s_ay, a == 0xc0a0 ? 1 : 0, v);
		return;
	}
	if (a == 0xc0d0 || a == 0xc0e0) {
		snd_sync();
		b.dac_latch = v;
		update_dac();
		return;
	}
	if (a >= 0xc0f8 && a <= 0xc0ff) {
		switch (a & 7) {
		case 0: i8080_set_input(&s_snd, I8085_TRAP_LINE, 0); break;   // NMI ack
		case 1:   // RST7.5 pulse
			i8080_set_input(&s_snd, I8085_RST75_LINE, 1);
			i8080_set_input(&s_snd, I8085_RST75_LINE, 0);
			break;
		case 2: i8080_set_input(&s_snd, I8080_INTR_LINE, 1); break;   // INTR, HOLD_LINE
		case 4: b.prom_addr = (b.prom_addr + 1) & 0x1f; break;
		case 7: b.soundlatch = 0; break;   // latch clear
		}
	}
}

static uint8_t snd_in(void *u, uint8_t port)
{
	(void)u;
	if ((port & 0xf8) == 0xe0)
		return i8155_io_r(port & 7);
	return 0;
}

static void snd_out(void *u, uint8_t port, uint8_t data)
{
	(void)u;
	if ((port & 0xf8) == 0xe0)
		i8155_io_w(port & 7, data);
}

static uint8_t snd_irq_ack(void *u, int line)
{
	(void)u;
	if (line == I8080_INTR_LINE)
		i8080_set_input(&s_snd, I8080_INTR_LINE, 0);
	return 0xff;   // (RST 7)
}

static void snd_run(int64_t target)
{
	for (;;) {
		int64_t now = snd_now();
		// the 8155's timer events due
		for (;;) {
			int64_t e = INT64_MAX;
			int which = 0;
			if (b.c_timer_on && b.c_half <= now) { e = b.c_half; which = 1; }
			if (b.c_tc_on && b.c_tc <= now && b.c_tc < e) { e = b.c_tc; which = 2; }
			if (!which)
				break;
			if (which == 1)
				timer_half(e);
			else
				timer_tc();
		}
		if (now >= target)
			break;
		int64_t lim = target;
		if (b.c_timer_on && b.c_half < lim)
			lim = b.c_half;
		if (b.c_tc_on && b.c_tc < lim)
			lim = b.c_tc;
		const int n = (int)(lim - now);
		b.snd_t += n;
		i8080_run(&s_snd, n);
	}
}

// ---- sound board 60MC01 (Bingo Time) ----
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0x8000 && a < 0x8800)
		return b.snd_ram[a & 0x7ff];
	if (a == 0xc100)
		return b.soundlatch;
	return 0;
}

static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		b.snd_ram[a & 0x7ff] = v;
	else if (a == 0xc102)
		b.soundlatch = 0;
}

static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }

// render the AY to the Z80's time (its clock: 2 MHz = half the Z80's; the time counted from the reset in b.z_t)
static void z_render(void)
{
	const int64_t t = (int64_t)((b.z_t + (uint32_t)((uint32_t)s_z.cyc - b.z_cyc0)) >> 1);
	if (t <= b.snd_done)
		return;
	const uint32_t clk = (uint32_t)(t - b.snd_done);
	b.snd_done = t;
	const int room = s_mix_cap - s_mix_n;
	if (room > 0) {
		memset(s_tmp, 0, sizeof(int32_t) * (size_t)room);
		const int n = ay8910_render(&s_ay, clk, s_tmp, room);
		for (int i = 0; i < n; i++)
			s_mix[s_mix_n + i] = s_tmp[i] / 2;   // (route 0.5)
		s_mix_n += n;
	}
}

static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x80 || p == 0x81) {
		z_render();
		ay8910_write(&s_ay, p == 0x80 ? 1 : 0, v);   // data_address_w
	}
}

// ---- main CPU ----
static uint16_t in_port(int p) { return (uint16_t)rbx_port_read(p); }

static uint16_t in1_read(void)
{
	uint16_t v = in_port(s_p_in1);
	if (s_m == M_GEKISOU)
		v = (uint16_t)((v & 0x7fff) | (b.unknown_bit ? 0x8000 : 0));
	return v;
}

static uint16_t r16(uint32_t a)
{
	a &= 0xffffff;
	switch (a >> 16) {
	case 0x08:
		if (a < 0x081000)
			return (uint16_t)(0xff00 | b.fgram[(a & 0xfff) >> 1]);
		break;
	case 0x10:
		if (a < 0x100200) {
			if (a < 0x100002)   // spriteram_kludge_r
				return b.spr[0] == 0x5555 ? 0 : b.spr[0];
			return b.spr[(a & 0x1ff) >> 1];
		}
		break;
	case 0x14:
		if (a < 0x140800)
			return (uint16_t)(0xff00 | alpha8201_ext_ram_r(&s_mcu, (a & 0x7ff) >> 1));
		break;
	case 0x18:
		if (a < 0x180002)
			return in1_read();
		break;
	case 0x1c:
		if (a < 0x1c0002)
			return in_port(s_p_in0);
		break;
	}
	return 0xffff;
}

static uint8_t r8(uint32_t a)
{
	const uint16_t w = r16(a & ~1u);
	return (uint8_t)((a & 1) ? w : w >> 8);
}

static void latch_w(int offset)
{
	// LS259 write_a3: bit (offset & 7) = offset bit 3. Q1 flip screen, Q2 MCU start (INT0), Q3 bus direction (inverted)
	const int bit = offset & 7, d = (offset >> 3) & 1;
	const uint8_t old = b.latch;
	b.latch = (uint8_t)((b.latch & ~(1 << bit)) | (d << bit));
	if (old == b.latch)
		return;
	switch (bit) {
	case 1: b.flip = (uint8_t)d; break;
	case 2: alpha8201_mcu_start_w(&s_mcu, d); break;
	case 3: alpha8201_bus_dir_w(&s_mcu, !d); break;
	}
}

static void sound_command_w(uint8_t v)
{
	b.soundlatch = v;
}

// a write of the lanes in mask (0xff00 the even byte, 0x00ff the odd one)
static void wmask(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x080000 && a < 0x081000) {
		if (mask & 0x00ff)
			b.fgram[(a & 0xfff) >> 1] = (uint8_t)v;
		return;
	}
	if (a >= 0x100000 && a < 0x100200) {
		uint16_t *p = &b.spr[(a & 0x1ff) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (a >= 0x140000 && a < 0x140800) {
		if (mask & 0x00ff)
			alpha8201_ext_ram_w(&s_mcu, (a & 0x7ff) >> 1, (uint8_t)v);
		return;
	}
	if ((a & 0xfc3ffe) == 0x180000) {
		if ((mask & 0xff00) && (a & 0xfc3fff) == 0x180000)
			latch_w((int)((a >> 14) & 0xf));
		if ((mask & 0x00ff) && (a & ~1u) == 0x180000)
			sound_command_w((uint8_t)v);
		return;
	}
	if ((a & ~1u) == 0x1c0000) {
		if (mask & 0x00ff)
			b.scroll = (uint16_t)((b.scroll & 0xff00) | (v & 0xff));
		if (mask & 0xff00)
			b.scroll = (uint16_t)((b.scroll & 0x00ff) | (v & 0xff00));
		return;
	}
	if ((a & ~1u) == 0x380000) {
		if (mask & 0xff00)
			b.bgcolor = (uint8_t)(v >> 8);
		return;
	}
	if (s_m == M_GEKISOU && (a & ~0x020001u) == 0x580000) {
		b.unknown_bit = (a & 0x020000) ? 1 : 0;   // (the data bit is A17)
		return;
	}
}

static void w8(uint32_t a, uint8_t v) { wmask(a, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00); }
static void w16(uint32_t a, uint16_t v) { wmask(a, v, 0xffff); }

// ---- (splendor) main CPU ----
static uint16_t sp_r16(uint32_t a)
{
	a &= 0xffffff;
	if ((a & ~1u) == 0x080000)
		return in_port(s_p_in0);
	if ((a & ~1u) == 0x0c0000)
		return in_port(s_p_in1);
	if (a >= 0x180000 && a < 0x180800)
		return (uint16_t)(0xff00 | alpha8201_ext_ram_r(&s_mcu, (a & 0x7ff) >> 1));
	if (a >= 0x200000 && a < 0x202000)   // (mirror 0x1000)
		return (uint16_t)(0xff00 | b.fgram[(a & 0xfff) >> 1]);
	return 0xffff;
}

static uint8_t sp_r8(uint32_t a)
{
	const uint16_t w = sp_r16(a & ~1u);
	return (uint8_t)((a & 1) ? w : w >> 8);
}

static void sp_latch_w(int offset)
{
	// LS259 write_a3: Q0 flip screen, Q1 MCU start, Q2 bus direction (inverted), Q3 the text layer's char bank
	const int bit = offset & 7, d = (offset >> 3) & 1;
	const uint8_t old = b.latch;
	b.latch = (uint8_t)((b.latch & ~(1 << bit)) | (d << bit));
	if (old == b.latch)
		return;
	switch (bit) {
	case 0: b.flip = (uint8_t)d; break;
	case 1: alpha8201_mcu_start_w(&s_mcu, d); break;
	case 2: alpha8201_bus_dir_w(&s_mcu, !d); break;
	case 3: b.sp_charbank = (uint8_t)d; break;
	}
}

static void sp_wmask(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x200000 && a < 0x202000) {
		if (mask & 0x00ff)
			b.fgram[(a & 0xfff) >> 1] = (uint8_t)v;
		return;
	}
	if (a >= 0x180000 && a < 0x180800) {
		if (mask & 0x00ff)
			alpha8201_ext_ram_w(&s_mcu, (a & 0x7ff) >> 1, (uint8_t)v);
		return;
	}
	if ((a & ~1u) == 0x100000) {
		b.sp_scrollx = (uint16_t)((b.sp_scrollx & ~mask) | (v & mask));
		return;
	}
	if ((a & ~1u) == 0x1c0000) {
		b.sp_scrolly = (uint16_t)((b.sp_scrolly & ~mask) | (v & mask));
		return;
	}
	if ((a & ~1u) == 0x140000) {
		if (mask & 0x00ff)
			sound_command_w((uint8_t)v);
		return;
	}
	if (a >= 0x0c0000 && a < 0x100000) {
		if ((mask & 0xff00) && (a & ~0x020001u) == 0x0c0000)   // bgcolor_w (select 0x020000)
			b.bgcolor = (uint8_t)(v >> 8);
		if ((mask & 0x00ff) && (a & ~0x03c001u) == 0x0c0000)   // the latch (select 0x03c000)
			sp_latch_w((int)((a >> 14) & 0xf));
		return;
	}
}

static void sp_w8(uint32_t a, uint8_t v) { sp_wmask(a, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00); }
static void sp_w16(uint32_t a, uint16_t v) { sp_wmask(a, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	if (s_m == M_SPLNDRBT) {
		m68k_bus.read8 = sp_r8;
		m68k_bus.read16 = sp_r16;
		m68k_bus.write8 = sp_w8;
		m68k_bus.write16 = sp_w16;
		m68k_bus_map(0x000000, 0x00ffff, s_rom, 0x10000, 1, 0);
		m68k_bus_map(0x040000, 0x040fff, b.ram, sizeof(b.ram), 1, 1);
		m68k_bus_map(0x400000, 0x400fff, b.bgram, sizeof(b.bgram), 1, 1);
		m68k_bus_map(0x600000, 0x6001ff, b.spr, sizeof(b.spr), 1, 1);
		return;
	}
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x00ffff, s_rom, 0x10000, 1, 0);
	m68k_bus_map(0x040000, 0x040fff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x0c0000, 0x0c0fff, b.bgram, sizeof(b.bgram), 1, 1);
}

// ---- video ----
static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, b.fgram, sizeof(s_snap->fg));
	memcpy(s_snap->bg, b.bgram, sizeof(s_snap->bg));
	memcpy(s_snap->spr, b.spr, sizeof(s_snap->spr));
	s_snap->scroll = b.scroll;
	s_snap->scrollx = b.sp_scrollx;
	s_snap->scrolly = b.sp_scrolly;
	s_snap->charbank = b.sp_charbank;
	s_snap->bgcolor = b.bgcolor;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

static void draw_sprites_block(uint16_t *bm, int pitch, int start, int end)
{
	const int flip = s_snap->flip;
	for (int offs = end - 2; offs >= start; offs -= 2) {
		const int attr = s_snap->spr[offs + 1];
		if (attr & 0x800)
			continue;
		const uint32_t tile = (uint32_t)(attr & 0x1ff) % s_sprites.count;
		int fx = !(attr & 0x400), fy = !(attr & 0x200);
		const int color = (~attr >> 12) & 0xf;
		int sx = s_snap->spr[offs] >> 8, sy = s_snap->spr[offs] & 0xff;
		if (flip) {
			sx = 240 - sx;
			sy = 240 - sy;
			fx = !fx;
			fy = !fy;
		}
		sx -= 4;
		sy += 1;
		const uint8_t *clut = s_clut + color * 8;
		const uint8_t *src = s_sprites.pix + (size_t)tile * 16 * 14;
		for (int y = 0; y < 14; y++) {
			const int dy = sy + y - VIS_Y0;
			if (dy < 0 || dy >= VIS_H)
				continue;
			const uint8_t *row = src + (fy ? 13 - y : y) * 16;
			uint16_t *d = bm + dy * pitch;
			for (int x = 0; x < 16; x++) {
				const int dx = sx + x;
				if (dx < 0 || dx >= 256)
					continue;
				const uint8_t c = clut[row[fx ? 15 - x : x]];
				if (c)   // (transmask: the pens whose colour is 0)
					d[dx] = c;
			}
		}
	}
}

static void eq_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int flip = s_snap->flip;
	const int scx = s_snap->scroll >> 8, scy = s_snap->scroll & 0xff;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		uint16_t *d = bm + y * pitch;
		// background: 16x16 map of 16x16 tiles, pen 0 transparent over bgcolor
		int ly = flip ? 255 - ((sy - scy) & 0xff) : (sy + scy) & 0xff;
		for (int x = 0; x < 256; x++) {
			int lx = flip ? 255 - ((x - scx - 10) & 0xff) : (x + scx) & 0xff;
			const uint16_t data = s_snap->bg[(ly >> 4) * 16 + (lx >> 4)];
			const uint32_t tile = (uint32_t)(data & 0x1ff) % s_tiles.count;
			const int color = data >> 12;
			int px = lx & 15, py = ly & 15;
			if (data & 0x400) px = 15 - px;   // (TILE_FLIPXY: bit 9 flips y, bit 10 x)
			if (data & 0x200) py = 15 - py;
			const uint8_t p = s_tiles.pix[(size_t)tile * 256 + py * 16 + px];
			d[x] = p ? (uint16_t)(0x80 + color * 8 + p) : s_snap->bgcolor;
		}
	}
	draw_sprites_block(bm, pitch, 0x000 / 2, 0x060 / 2);
	draw_sprites_block(bm, pitch, 0x0e0 / 2, 0x100 / 2);
	draw_sprites_block(bm, pitch, 0x1a4 / 2, 0x200 / 2);
	// text: 32x32 columns-first, pen 0 transparent unless the colour's bit 4 (TILE_FORCE_LAYER0)
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		const int ly = flip ? 255 - sy : sy;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = flip ? 255 - x : x;
			const int idx = (lx >> 3) * 32 + (ly >> 3);
			const uint32_t tile = (uint32_t)s_snap->fg[2 * idx] % s_chars.count;
			const int color = s_snap->fg[2 * idx + 1] & 0x1f;
			const uint8_t p = s_chars.pix[(size_t)tile * 64 + (ly & 7) * 8 + (lx & 7)];
			if (p || (color & 0x10))
				d[x] = (uint16_t)(color * 4 + p);
		}
	}
}

// ---- (splendor) video ----
// the background tilemap's pixel (512x512, rows first) at x, y of its pixmap: the colour index, or -1 where transparent
static inline int sp_bg_pix(int x, int y)
{
	if (s_snap->flip) {   // (the flipped tilemap's pixmap)
		x = 511 - x;
		y = 511 - y;
	}
	const uint16_t data = s_snap->bg[(y >> 4) * 32 + (x >> 4)];
	const uint32_t tile = (uint32_t)(data & 0x1ff) % s_tiles.count;
	int px = x & 15, py = y & 15;
	if (data & 0x400) px = 15 - px;   // TILE_FLIPXY((data & 0x600) >> 9): bit 9 flips y, bit 10 x
	if (data & 0x200) py = 15 - py;
	const uint8_t p = s_tiles.pix[(size_t)tile * 256 + py * 16 + px];
	const uint8_t c = s_bgclut[(data >> 11) * 4 + p];
	return c == 0x10 ? -1 : c;
}

static void sp_copy_bg(uint16_t *bm, int pitch)
{
	const int flip = s_snap->flip, dinvert = flip ? 0xff : 0;
	int scroll_x = s_snap->scrollx, scroll_y = s_snap->scrolly;
	if (flip) {
		scroll_x = -scroll_x - 8;
		scroll_y = -scroll_y;
	}
	const uint8_t *yrom = s_scale1 + 0x2000;
	int src_y = 0;
	for (int dst_y = 32; dst_y < 256 - 32; dst_y++) {
		const int r = dst_y ^ dinvert;
		const int vy = dst_y - VIS_Y0;
		if (vy >= 0 && vy < VIS_H) {
			uint16_t *d = bm + vy * pitch;
			const int ly = (src_y + scroll_y) & 0x1ff;
			const uint8_t *xs = s_bgx[r];
			const int n = s_bgxn[r];
			for (int k = 0; k < n; k++) {
				const int src_x = xs[k];
				int c = sp_bg_pix((256 + 128 + scroll_x + src_x) & 0x1ff, ly);
				if (c >= 0)
					d[128 + k] = (uint16_t)c;
				c = sp_bg_pix((255 + 128 + scroll_x - src_x) & 0x1ff, ly);
				if (c >= 0)
					d[127 - k] = (uint16_t)c;
			}
		}
		src_y += 1 + yrom[r];
	}
}

static void sp_draw_sprites(uint16_t *bm, int pitch)
{
	const uint16_t *spr1 = s_snap->spr, *spr2 = s_snap->spr + 0x80;
	const uint8_t *yrom = s_scale2 + 0x100;
	for (int offs = 0x3f; offs < 0x6f; offs += 2) {   // 24 sprites
		const int data = spr1[offs];
		const uint32_t tile = (uint32_t)(data & 0x7f) % s_sprites.count;
		int fx = (data >> 13) & 1, fy = (data >> 12) & 1;
		const int scaley = (data >> 8) & 0x0f;
		const int data2 = spr1[offs + 1];
		const int sx = data2 & 0xff;
		const int color = (data2 >> 8) & 0x1f;
		int sy = spr2[offs] & 0xff;
		const int scalex = spr2[offs + 1] & 0x0f;
		const uint8_t *yline = yrom + (scaley << 4) + (15 - scaley);
		const uint8_t *src = s_sprites.pix + (size_t)tile * 32 * 32;
		const uint8_t *clut = s_spclut + color * 8;
		const uint8_t *xxs = s_sprxx[scalex];
		sy += 16;
		if (s_snap->flip) {   // (sx not inverted)
			fx ^= 1;
			fy ^= 1;
		} else
			sy = 256 - sy;
		for (int yy = 0; yy <= scaley; yy++) {
			const int line = yline[yy];
			for (int yhalf = 0; yhalf < 2; yhalf++) {   // top or bottom half
				const int vy = (yhalf ? sy + 1 + yy : sy - yy) - VIS_Y0;
				if (vy < 0 || vy >= VIS_H)
					continue;
				const int row = (fy ^ yhalf) ? 16 + line : 15 - line;
				if (row < 0 || row > 31)
					continue;
				const uint8_t *srow = src + row * 32;
				uint16_t *d = bm + vy * pitch;
				for (int x = 0; x <= (scalex << 1); x++) {
					const int xx = xxs[x];
					const uint8_t c = clut[srow[fx ? 31 - xx : xx]];
					if (c)   // (transmask: the pens whose colour is 0)
						d[(sx + x) & 0xff] = c;
				}
			}
		}
	}
}

static void sp_draw_fg(uint16_t *bm, int pitch)
{
	const int flip = s_snap->flip, bank = s_snap->charbank << 8;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		const int ly = flip ? 255 - sy : sy;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = flip ? 255 - ((x - 8) & 0xff) : (x - 8) & 0xff;   // (scrolldx 8, -8)
			const int idx = (lx >> 3) * 32 + (ly >> 3);
			const uint32_t tile = (uint32_t)(s_snap->fg[2 * idx] + bank) % s_chars.count;
			const int color = s_snap->fg[2 * idx + 1] & 0x3f;
			const uint8_t p = s_chars.pix[(size_t)tile * 64 + (ly & 7) * 8 + (lx & 7)];
			if (p || (color & 0x10))
				d[x] = (uint16_t)(color * 4 + p);
		}
	}
}

static void sp_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++)
			d[x] = s_snap->bgcolor;
	}
	sp_copy_bg(bm, pitch);
	if (s_snap->charbank)
		sp_draw_fg(bm, pitch);
	sp_draw_sprites(bm, pitch);
	if (!s_snap->charbank)
		sp_draw_fg(bm, pitch);
}

static void eq_render_any(void)
{
	if (s_m == M_SPLNDRBT)
		sp_render();
	else
		eq_render();
}

// ---- frame ----
static void run_main_line(void)
{
	const int mc = rbx_line_cycles(&b.frac_main, s_main_clock, FRAME_MHZ, LINES);
	const int uc = rbx_line_cycles(&b.frac_mcu, MCU_CLOCK, FRAME_MHZ, LINES);
	// (MAME's perfect quantum: the 68000 and the MCU take turns a MCU cycle at a time)
	int done = 0;
	for (int k = 0; k <= uc; k++) {
		const int upto = uc ? (int)((int64_t)mc * (k < uc ? k + 1 : uc) / uc) : mc;
		const int want = upto - done - b.debt;
		done = upto;
		const int ran = want > 0 ? m68k_execute(want) : 0;
		b.debt = ran - want;
		if (k < uc)
			alpha8201_run(&s_mcu, 1);
		if (upto >= mc)
			break;
	}
}

static void eq_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int irq2 = s_m == M_SPLNDRBT ? 224 : 232, irq1 = s_m == M_SPLNDRBT ? 32 : 24;
	for (int line = 0; line < LINES; line++) {
		if (line == irq2) {   // vblank-in
			vblank_capture();
			m68k_bus_hold_irq(2);
		} else if (line == irq1)   // vblank-out or sprite DMA done
			m68k_bus_hold_irq(1);
		run_main_line();
		if (s_m == M_BNGOTIME) {
			const int zc = rbx_line_cycles(&b.frac_z, Z80_CLOCK, FRAME_MHZ, LINES);
			const unsigned long end = s_z.cyc + (unsigned long)zc;
			while ((long)(s_z.cyc - end) < 0) {
				const unsigned long c0 = s_z.cyc;
				z80_step(&s_z);
				b.z_irq_count -= (int32_t)(s_z.cyc - c0);
				if (b.z_irq_count <= 0) {   // 128 Hz, HOLD_LINE
					b.z_irq_count += Z80_CLOCK / 128;
					s_z.int_pending = 1;
				}
			}
		} else {
			b.snd_target += rbx_line_cycles(&b.frac_snd, SND_CLOCK, FRAME_MHZ, LINES);
			snd_run(b.snd_target);
		}
	}
	// sound out
	if (s_m == M_BNGOTIME) {
		z_render();
		b.z_t += (uint32_t)((uint32_t)s_z.cyc - b.z_cyc0);
		b.z_cyc0 = (uint32_t)s_z.cyc;
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put(s_mix[i]);
		s_mix_n = 0;
		return;
	}
	snd_sync();
	const int n = s_mix_n;
	for (int i = 0; i < n; i++) {
		if (i < s_msmq_n)
			s_msm_last = s_msmq[i];
		rbx_audio_put(s_mix[i] + s_msm_last);
	}
	const int used = s_msmq_n < n ? s_msmq_n : n;
	memmove(s_msmq, s_msmq + used, sizeof(int32_t) * (size_t)(s_msmq_n - used));
	s_msmq_n -= used;
	s_mix_n = 0;
	// the FRQ adjuster's 60 Hz timer: the cymbal / hi-hat decay on the noise output
	b.cymvol *= 0.94f;
	b.hihatvol *= 0.94f;
	msm_gains();
}

// ---- init / reset ----
static int frq_of(const char *set)
{
	if (!strncmp(set, "equites", 7))
		return 25;
	if (!strcmp(set, "gekisou"))
		return 24;
	if (!strcmp(set, "hvoltage"))
		return 27;
	if (!strncmp(set, "splndrbt", 8))
		return 28;
	return 33;   // bullfgtr, kouyakyu
}

static void eq_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.c_to = 0;
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	alpha8201_reset(&s_mcu);
	s_mix_n = 0;
	s_msmq_n = 0;
	s_msm_last = 0;
	dac_from_state();
	ay8910_reset(&s_ay);
	s_ay.port_a_write = s_m == M_BNGOTIME ? NULL : ay_port_a_w;
	s_ay.port_b_write = s_m == M_BNGOTIME ? NULL : ay_port_b_w;
	if (s_m == M_BNGOTIME) {
		memset(&s_z, 0, sizeof(s_z));
		z80_init(&s_z);
		s_z.read_byte = z_read;
		s_z.write_byte = z_write;
		s_z.port_in = z_in;
		s_z.port_out = z_out;
		s_z.int_data = 0xff;
		b.z_irq_count = Z80_CLOCK / 128;
	} else {
		memset(&s_snd, 0, sizeof(s_snd));
		s_snd.read = snd_read;
		s_snd.write = snd_write;
		s_snd.in = snd_in;
		s_snd.out = snd_out;
		s_snd.irq_ack = snd_irq_ack;
		i8080_init(&s_snd, 1);
		i8080_reset(&s_snd);
		msm5232_reset(&s_msm);
		// the 8155's reset: outputs 0, ports to input, timer stopped (its output 1)
		b.c_to = 0;
		timer_stop(0);
		msm_gains();
	}
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(machine, s_mnames[i]))
			return i;
	return -1;
}
static int eq_supported(const char *machine) { return machine_of(machine) >= 0; }

static void eq_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_gfx_free(&s_chars);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	free(s_tmp);
	free(s_msmq);
	s_mix = s_tmp = s_msmq = NULL;
	free(s_bp);
	s_bp = NULL;
	free(s_bgx);
	s_bgx = NULL;
}

static void unpack_block(uint8_t *rom, int offset, int size)
{
	for (int i = 0; i < size; i++) {
		rom[offset + i + size] = (uint8_t)(rom[offset + i] >> 4);
		rom[offset + i] &= 0x0f;
	}
}

// (splendor) init_splndrbt (the sprite ROMs' nibbles unpacked), the layouts, palette, CLUTs and the scaling tables
static int sp_init_gfx(const uint8_t *g1, uint32_t gsz1, const uint8_t *g2, uint32_t gsz2, uint8_t *g3, uint32_t gsz3)
{
	unpack_block(g3, 0x0000, 0x2000);
	unpack_block(g3, 0x4000, 0x2000);
	static const uint32_t cplanes[2] = { 0, 4 };
	static const uint32_t cx[8] = { 67, 66, 65, 64, 3, 2, 1, 0 };
	static const uint32_t cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	const rbx_gfx_layout charlayout = { 8, 8, 2, cplanes, cx, cy, 16 * 8 };
	// tilelayout_2bpp: x STEP4(16*8+3,-1), STEP4(32*8+3,-1), STEP4(48*8+3,-1), STEP4(0*8+3,-1); y STEP16(0,8)
	static const uint32_t tx[16] = { 131, 130, 129, 128, 259, 258, 257, 256, 387, 386, 385, 384, 3, 2, 1, 0 };
	static const uint32_t ty[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120 };
	const rbx_gfx_layout tilelayout = { 16, 16, 2, cplanes, tx, ty, 64 * 8 };
	// spritelayout_32x32: planes 4, half, half + 4; x STEP4(n*8+3,-1) for n 0..7; y STEP16(0,64), STEP16(31*64,-64)
	const uint32_t half3 = gsz3 * 8 / 2;
	const uint32_t splanes[3] = { 4, half3, half3 + 4 };
	uint32_t sx[32], sy[32];
	for (int i = 0; i < 32; i++) {
		sx[i] = (uint32_t)((i >> 2) * 8 + 3 - (i & 3));
		sy[i] = (uint32_t)(i < 16 ? i * 64 : (31 - (i - 16)) * 64);
	}
	const rbx_gfx_layout spritelayout = { 32, 32, 3, splanes, sx, sy, 256 * 8 };
	if (rbx_gfx_decode(&s_chars, &charlayout, g1, gsz1) || rbx_gfx_decode(&s_tiles, &tilelayout, g2, gsz2) ||
	    rbx_gfx_decode(&s_sprites, &spritelayout, g3, gsz3 / 2))
		return -1;
	for (int i = 0; i < 256; i++)
		s_pal[i] = (uint32_t)((s_proms[i] & 15) * 0x11 << 16 | (s_proms[i + 0x100] & 15) * 0x11 << 8 | (s_proms[i + 0x200] & 15) * 0x11);
	for (int i = 0; i < 0x80; i++)
		s_bgclut[i] = (uint8_t)(s_proms[0x300 + i] + 0x10);
	memcpy(s_spclut, s_proms + 0x400, 0x100);
	// copy_bg's source columns per PROM line: the set bits of romline[31 - (src_x >> 3)] >> (src_x & 7), 128 at most
	for (int r = 0; r < 256; r++) {
		const uint8_t *romline = s_scale1 + (r << 5);
		int n = 0;
		for (int src_x = 0; src_x < 256 && n < 128; src_x++)
			if ((romline[31 - (src_x >> 3)] >> (src_x & 7)) & 1)
				s_bgx[r][n++] = (uint8_t)src_x;
		s_bgxn[r] = (uint8_t)n;
	}
	// the sprites' x: scalex ? (x * 29 + scalex) / (scalex << 1) + 1 : 16 (MAME's FIXME formula)
	for (int scx = 0; scx < 16; scx++)
		for (int x = 0; x < 32; x++)
			s_sprxx[scx][x] = (uint8_t)(scx ? ((x * 29 + scx) / (scx << 1) + 1) & 31 : 16);
	return 0;
}

static int eq_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s is not emulated", g->set, g->machine);
		return -1;
	}
	uint32_t mcu_size, gsz1, gsz2, gsz3, psize;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sound_board:audiocpu", &s_srom_size);
	uint8_t *mcu = rbx_region("alpha_8201:mcu", &mcu_size);
	uint8_t *g1 = rbx_region("gfx1", &gsz1), *g2 = rbx_region("gfx2", &gsz2), *g3 = rbx_region("gfx3", &gsz3);
	s_proms = rbx_region("proms", &psize);
	const int sp = s_m == M_SPLNDRBT;
	uint32_t sc1_size = 0, sc2_size = 0;
	s_scale1 = sp ? rbx_region("scale1", &sc1_size) : NULL;
	s_scale2 = sp ? rbx_region("scale2", &sc2_size) : NULL;
	if (!s_rom || s_rom_size < 0x10000 || !s_srom || !mcu || !g1 || !g2 || gsz2 < (sp ? 0x8000u : 0x10000u) || !g3 ||
	    gsz3 < 0x10000 || !s_proms || psize < (sp ? 0x500u : 0x400u) || (sp && (sc1_size < 0x2100 || sc2_size < 0x200))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = (struct eq_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	if (sp)
		s_bgx = calloc(256, sizeof(*s_bgx));
	if (!s_bp || !s_snap || (sp && !s_bgx) || alpha8201_init(&s_mcu, mcu, mcu_size)) {
		rbx_fail("%s: out of memory", g->set);
		eq_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_vis_y0 = sp ? SP_VIS_Y0 : EQ_VIS_Y0;
	s_vis_h = sp ? SP_VIS_H : EQ_VIS_H;
	s_main_clock = sp ? SP_MAIN_CLOCK : EQ_MAIN_CLOCK;
	if (sp) {
		if (sp_init_gfx(g1, gsz1, g2, gsz2, g3, gsz3)) {
			rbx_fail("%s: out of memory", g->set);
			eq_exit();
			return -1;
		}
		goto sound;
	}
	// init_equites: the tile and sprite ROMs' nibbles unpacked
	unpack_block(g2, 0x0000, 0x2000);
	unpack_block(g2, 0x4000, 0x2000);
	unpack_block(g3, 0x0000, 0x2000);
	unpack_block(g3, 0x4000, 0x2000);
	static const uint32_t cplanes[2] = { 0, 4 };
	static const uint32_t cx[8] = { 67, 66, 65, 64, 3, 2, 1, 0 };
	static const uint32_t cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	const rbx_gfx_layout charlayout = { 8, 8, 2, cplanes, cx, cy, 16 * 8 };
	const uint32_t half2 = gsz2 * 8 / 2, half3 = gsz3 * 8 / 2;
	const uint32_t tplanes[3] = { 4, half2, half2 + 4 };
	static const uint32_t tx[16] = { 131, 130, 129, 128, 259, 258, 257, 256, 387, 386, 385, 384, 3, 2, 1, 0 };
	static const uint32_t ty[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120 };
	const rbx_gfx_layout tilelayout = { 16, 16, 3, tplanes, tx, ty, 64 * 8 };
	const uint32_t splanes[3] = { 4, half3, half3 + 4 };
	static const uint32_t sx[16] = { 3, 2, 1, 0, 131, 130, 129, 128, 259, 258, 257, 256, 387, 386, 385, 384 };
	static const uint32_t sy[14] = { 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112 };
	const rbx_gfx_layout spritelayout = { 16, 14, 3, splanes, sx, sy, 64 * 8 };
	if (rbx_gfx_decode(&s_chars, &charlayout, g1, gsz1) || rbx_gfx_decode(&s_tiles, &tilelayout, g2, gsz2 / 2) ||
	    rbx_gfx_decode(&s_sprites, &spritelayout, g3, gsz3 / 2)) {
		rbx_fail("%s: out of memory", g->set);
		eq_exit();
		return -1;
	}
	for (int i = 0; i < 256; i++)
		s_pal[i] = (uint32_t)((s_proms[i] & 15) * 0x11 << 16 | (s_proms[i + 0x100] & 15) * 0x11 << 8 | (s_proms[i + 0x200] & 15) * 0x11);
	memcpy(s_clut, s_proms + 0x380, 0x80);
sound:
	s_p_in0 = rbx_port_find("IN0");
	s_p_in1 = rbx_port_find("IN1");
	if (s_m == M_BNGOTIME) {
		ay8910_init(&s_ay, AY8910_TYPE_AY8910, Z80_AY_CLOCK, AY8910_LEGACY_OUTPUT, 256, 5, 0);
		s_rate = Z80_AY_CLOCK / 8 / 5;
	} else {
		ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 256, 4, 0);
		s_rate = AY_CLOCK / 8 / 4;
		const int frq = frq_of(g->set);
		s_msm_clock = (uint32_t)(MSM_MIN + frq * (MSM_MAX - MSM_MIN) / 100);
		static const double caps[8] = { 0.47e-6, 0.47e-6, 0.47e-6, 0.47e-6, 0.47e-6, 0.47e-6, 0.47e-6, 0.47e-6 };
		msm5232_init(&s_msm, s_msm_clock, caps, 1);
	}
	s_mix_cap = (int)(s_rate / 50) + 64;
	s_msmq_cap = s_mix_cap * 2;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_msmq = (int32_t *)calloc((size_t)s_msmq_cap, sizeof(int32_t));
	if (!s_mix || !s_tmp || !s_msmq || rbx_audio_setup(s_rate) || rbx_video_setup(256, VIS_H, 256)) {
		eq_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);   // (MAME's 8 clocks for ADDQ.W to an address register: the POST's loops)
	eq_reset();
	return 0;
}

static int eq_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "equites", &b, (uint32_t)offsetof(struct eq_state, state_end));
	if (s_m == M_SPLNDRBT)
		rc |= rbx_state_io(ctx, "splendor", &b.sp_scrollx,
		                   (uint32_t)(offsetof(struct eq_state, sp_end) - offsetof(struct eq_state, sp_scrollx)));
	rc |= rbx_state_io(ctx, "a8201", &s_mcu.st, sizeof(s_mcu.st));
	rc |= rbx_state_io(ctx, "hmcs40", &s_mcu.mcu.st, sizeof(s_mcu.mcu.st));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	rc |= rbx_state_io(ctx, "dac", s_dac_v, sizeof(s_dac_v));
	if (s_m == M_BNGOTIME) {
		z80 t = s_z;
		rc |= rbx_state_io(ctx, "z80", &t, sizeof(t));
		if (!rc && load) {
			t.read_byte = s_z.read_byte;
			t.write_byte = s_z.write_byte;
			t.port_in = s_z.port_in;
			t.port_out = s_z.port_out;
			t.userdata = s_z.userdata;
			t.read_map = s_z.read_map;
			t.op_rom = s_z.op_rom;
			s_z = t;
		}
	} else {
		rc |= rbx_state_io(ctx, "i8085", &s_snd.s, sizeof(s_snd.s));
		rc |= rbx_state_io(ctx, "msm", &s_msm, msm5232_state_size());
	}
	int32_t q[2] = { s_msmq_n, s_msm_last };
	rc |= rbx_state_io(ctx, "msmq", q, sizeof(q));
	if (!rc && load) {
		s_msmq_n = q[0] < s_msmq_cap ? q[0] : 0;
		s_msm_last = q[1];
	}
	if (s_msmq_n)
		rc |= rbx_state_io(ctx, "msmqd", s_msmq, (uint32_t)(sizeof(int32_t) * (size_t)s_msmq_n));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int eq_save(void *ctx) { return eq_state(ctx, 0); }
static int eq_load(void *ctx) { return eq_state(ctx, 1); }

const rbx_driver rbx_drv_equites = { "Alpha Denshi Equites", eq_init, eq_exit, eq_reset, eq_frame, eq_save, eq_load,
                                     eq_supported, eq_render_any, NULL };
