/*  Sega G-80 vector hardware (Eliminator, Space Fury, Zektor, Tac/Scan, Star Trek). Ported from MAME 0.289
    src/mame/sega/segag80v.cpp, segag80v_v.cpp, segag80_m.cpp (security chips), segaspeech.cpp, segausb.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles); the sound boards of Eliminator, Space Fury and Zektor as MAME 0.220
    src/mame/audio/segag80v.cpp's samples (BSD-3-Clause, copyright-holders: Aaron Giles; MAME 0.289 makes them with
    netlists instead).
    A Z80 at 3.867 MHz with 2 wait states on every memory access (4 on an opcode fetch: MAME's opcodes and program
    taps), its "LD (nn),A" writes scrambled by the security chip. The XY board draws the symbol list in the vector RAM at
    the 40 Hz interrupt (MAME's point list, video/vector) and raises DRAW for as long as the beam takes.
    Sound: Space Fury / Zektor / Star Trek's speech board (I8035 + SP0250), Tac/Scan / Star Trek's Universal Sound Board
    (I8035 loaded by the main CPU, sega/machine/segausb), Zektor's AY-3-8912, and the samples (samples/<set>.zip, MAME
    0.220's sets; silent without them).
    Timing as MAME's scheduler: attoseconds from the vblank, the CPU's divisor.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/samples.h"
#include "../../video/vector.h"
#include "../machine/segag80_sec.h"
#include "../machine/segaspeech.h"
#include "../machine/segausb.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ---- times (attoseconds) ----
#define FRAME_AS 25000000000000000LL      // HZ_TO_ATTOSECONDS(40): the screen's refresh and the XY board's IRQ
#define CPU_HZ 3867120                    // VIDEO_CLOCK / 4
#define CPU_AS 258590372163LL             // HZ_TO_ATTOSECONDS(3867120)
#define CPU_SHIFT 7
#define CPU_DIV 2020237282ULL
#define VCL_AS 387885558244LL             // HZ_TO_ATTOSECONDS(15468480 / 3 / 2): a vector step
#define U51_AS 6206168931918LL            // HZ_TO_ATTOSECONDS(15468480 / 3 / 2 / 16): a phase
#define FPS_MHZ 40000
#define OUT_RATE 50000                    // the board's sound (the USB's rate)
#define OUT_FRAME (OUT_RATE / 40)
#define OUT_AS 20000000000000LL           // an output sample
#define USB_TICK_AS 500000000000LL        // a USB tick (2 MHz)
#define SPEECH_FRAME (SPEECH_CPU_HZ / 40)
#define AY_HZ (CPU_HZ / 2)
#define WAIT_STATES 2

enum { M_ELIM2, M_ELIM4, M_SPACFURY, M_SPACFURYBL, M_ZEKTOR, M_TACSCAN, M_STARTREK, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "elim2:elim2", "elim2:elim4", "spacfury:spacfury",
	"spacfurybl:spacfurybl", "zektor:zektor", "tacscan:tacscan", "startrek:startrek" };
static const int s_security[M_COUNT] = { 70, 76, 64, 0, 82, 76, 64 };

static int s_m;
static uint8_t *s_rom;                // 48 KB: the main program
static const uint8_t *s_sin;          // the XY board's sine PROM
static z80 s_z;
static int s_line;
static int s_port[8];
enum { P_D7D6, P_D5D4, P_D3D2, P_D1D0, P_FC, P_SERVICE, P_COINS, P_SPINNER };
static rbx_vpoint *s_vlist, *s_vsnap;
static int s_vcount, s_vsnap_n;
static rbx_vector_frame s_vframe;
static int s_has_speech, s_has_usb, s_has_ay;
static segaspeech_t s_sp;
static usb_t s_usb;
static ay8910_t s_ay;
static int s_dial;                    // (this frame's spinner delta: MAME's PORT_RESET dial)
// the samples (MAME 0.220)
#define NCH 8
#define NSAMP 12
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];
static float s_samp_gain;
static int32_t s_mix[OUT_FRAME + 8];  // samples + AY, this frame
static int32_t s_usbbuf[OUT_FRAME + 64];
static int s_usb_n;

static struct g80v_state {
	uint8_t mainram[0x800];
	uint8_t vectorram[0x1000];
	uint8_t usbram[0x1000];           // the USB's program RAM (MAME's pgmram)
	int64_t local;                    // the Z80's time from the frame's start (as)
	int64_t draw_end;                 // the XY board's DRAW end (as from the frame's start)
	uint16_t scrambled_pc;
	uint8_t mult_data[2];
	uint16_t mult_result;
	uint8_t spinner_select, spinner_sign, spinner_count;
	uint8_t coin_ff, coin_last, edgint_ff, service_last, nmi_req;
	uint8_t port_last[2];
	struct { int8_t idx; uint8_t loop, playing, pad_; uint32_t pos; } ch[NCH];
	int mixed;                        // output samples made this frame (samples + AY)
	uint32_t ay_clk;                  // AY clocks rendered this frame
	int32_t ay_x, ay_y;               // the AY's coupling high-pass (its last input / output)
	uint8_t state_end;
} b;

// ---- time ----
// MAME's Z80 (z80.lst) makes each memory / I/O access at the start of its machine cycle and may stop a timeslice
// after any of them: an instruction across the vblank makes its later accesses after it. The accesses' times are
// counted here as MAME does (an opcode fetch 4 cycles, a memory access 3, an I/O access 4, the wait states after each;
// internal cycles not placed), and the vblank is done before the first access at or past it.
static long s_ist;                    // the current instruction's first cycle
static uint32_t s_off;                // the cycles into it before its next access
static uint8_t s_pfx;                 // the prefix (CB / DD / ED / FD) when the next opcode fetch is its second byte
static long s_vbl_at;                 // this frame's run end (cycles)
static int s_vbl_due;
static void vblank(void);
static uint8_t s_gap[4];              // the internal cycles before the instruction's access k (after its opcode fetches)
static int s_k;                       // the instruction's accesses so far
static inline void acc_begin(void)
{
	if (s_k < 4)
		s_off += s_gap[s_k];
	s_k++;
	if (s_vbl_due && (long)(s_ist + (long)s_off) >= s_vbl_at)
		vblank();
}
static int64_t main_now(void) { return b.local + (int64_t)(s_ist + (long)s_off) * CPU_AS; }
static int32_t speech_now(void)
{
	const int64_t t = main_now();
	return (int32_t)((double)(t < 0 ? 0 : t) * (double)SPEECH_CPU_HZ / 1e18);
}
static int64_t usb_now(void) { const int64_t t = main_now(); return (t < 0 ? 0 : t) / USB_TICK_AS; }

// ---- sound: samples (MAME 0.220 segag80v.cpp) + Zektor's AY ----
static void mix_to(int target)
{
	if (target > OUT_FRAME) target = OUT_FRAME;
	for (int i = b.mixed; i < target; i++) {
		float s = 0;
		for (int c = 0; c < NCH; c++) {
			if (!b.ch[c].playing)
				continue;
			const int idx = b.ch[c].idx;
			s += s_samp[idx][b.ch[c].pos];
			if (++b.ch[c].pos >= s_samp_len[idx]) {
				if (b.ch[c].loop)
					b.ch[c].pos = 0;
				else
					b.ch[c].playing = 0;
			}
		}
		int32_t v = (int32_t)(s * s_samp_gain);
		if (s_has_ay) {   // (clock / 8 samples averaged into this output sample, at 0.33)
			const uint32_t end = (uint32_t)((uint64_t)(i + 1) * AY_HZ / OUT_RATE);
			int32_t tmp[16];
			memset(tmp, 0, sizeof(tmp));
			const int n = ay8910_render(&s_ay, end - b.ay_clk, tmp, 16);
			b.ay_clk = end;
			int32_t acc = 0;
			for (int k = 0; k < n; k++)
				acc += tmp[k];
			// the output's coupling (MAME 0.289's board: the AY's DC level, a silent channel's volume with its tone
			// and noise off, decays away; about 40 Hz)
			const int32_t x = n ? acc / n : b.ay_x;
			b.ay_y = (int32_t)(x - b.ay_x + (((int64_t)b.ay_y * 65209) >> 16));
			b.ay_x = x;
			v += b.ay_y;
		}
		s_mix[i] = v;
	}
	if (target > b.mixed)
		b.mixed = target;
}
static void snd_sync(void)
{
	const int64_t t = main_now();
	mix_to(t <= 0 ? 0 : (int)(t / OUT_AS));
}
static void s_start(int ch, int idx, int loop)
{
	if (idx >= NSAMP || !s_samp[idx] || !s_samp_len[idx])
		return;
	snd_sync();
	b.ch[ch].idx = (int8_t)idx;
	b.ch[ch].pos = 0;
	b.ch[ch].loop = (uint8_t)loop;
	b.ch[ch].playing = 1;
}
static void s_stop(int ch)
{
	snd_sync();
	b.ch[ch].playing = 0;
}
static int s_playing(int ch) { return b.ch[ch].playing; }

static void sound1_w(uint8_t data)   // (port 0x3e)
{
	data ^= 0xff;
	if (s_m == M_SPACFURY || s_m == M_SPACFURYBL) {
		if (data & 0x01) s_start(1, 0, 0);   // craft growing
		if (data & 0x02) { if (!s_playing(2)) s_start(2, 1, 1); }   // craft moving
		else s_stop(2);
		if (data & 0x04) { if (!s_playing(3)) s_start(3, 4, 1); }   // thrust
		else s_stop(3);
		if (data & 0x40) s_start(4, 8, 0);   // star spin
		if (data & 0x80) s_start(4, 9, 0);   // partial warship?
		return;
	}
	// Eliminator, Zektor
	if (data & 0x02) s_start(0, 0, 0);   // fireball
	if (data & 0x04) s_start(1, 10, 0);   // explosions
	if (data & 0x08) s_start(1, 9, 0);
	if (data & 0x10) s_start(1, 8, 0);
	if (data & 0x20) {   // bounce
		if (s_playing(2)) s_stop(2);
		s_start(2, 1, 0);
	}
	if (data & 0xc0) {   // laser
		if (s_playing(3)) s_stop(3);
		s_start(3, 5, 0);
	}
}
static void sound2_w(uint8_t data)   // (port 0x3f)
{
	data ^= 0xff;
	if (s_m == M_SPACFURY || s_m == M_SPACFURYBL) {
		if (data & 0x01) s_start(5, 2, 0);   // craft joining
		if (data & 0x02) {   // ship firing
			if (s_playing(6)) s_stop(6);
			s_start(6, 3, 0);
		}
		if (data & 0x04) s_start(7, 6, 0);   // fireball
		if (data & 0x08) s_start(7, 6, 0);   // small explosion
		if (data & 0x10) s_start(7, 5, 0);   // large explosion
		if (data & 0x20) s_start(0, 7, 0);   // docking bang
		return;
	}
	if (data & 0x0f) s_start(4, 6, 0);   // thrust
	else s_stop(4);
	if (data & 0x10) s_start(5, 2, 0);   // skitter
	if (data & 0x20) s_start(6, 3, 0);   // eliminator
	if (s_m == M_ZEKTOR)   // (MAME 0.220 plays samples 40 / 41 here: none)
		return;
	if (data & 0x40) s_start(7, 7, 0);   // electrons
	if (data & 0x80) s_start(7, 4, 0);
}

static void usb_put(int32_t v)
{
	if (s_usb_n < (int)(sizeof(s_usbbuf) / sizeof(s_usbbuf[0])))
		s_usbbuf[s_usb_n++] = v;
}

// ---- the XY board (segag80v_v.cpp) ----
static int adjust_xy(int rawx, int rawy, int *outx, int *outy)
{
	int clipped = 0;
	int x = (rawx & 0x7ff) ^ 0x200, y = (rawy & 0x7ff) ^ 0x200;
	if ((x & 0x600) == 0x200) x = 0x000, clipped = 1;
	else if ((x & 0x600) == 0x400) x = 0x3ff, clipped = 1;
	else x &= 0x3ff;
	if ((y & 0x600) == 0x200) y = 0x000, clipped = 1;
	else if ((y & 0x600) == 0x400) y = 0x3ff, clipped = 1;
	else y &= 0x3ff;
	*outx = x << 16;            // (visible area's min_x 512: x - (512 - 512))
	*outy = (y - 96) << 16;     // (min_y 608: y - (608 - 512))
	return clipped;
}
static uint32_t color222(int c)
{
	const uint32_t r = ((c >> 4) & 3) * 0x55, g = ((c >> 2) & 3) * 0x55, bl = (c & 3) * 0x55;
	return r << 16 | g << 8 | bl;
}
static void generate_vector_list(void)
{
	int64_t time_remaining = FRAME_AS;
	const uint8_t *vr = b.vectorram;
	uint16_t symaddr = 0;
	s_vcount = 0;
	while (time_remaining > 0) {
		const uint8_t draw = vr[symaddr++ & 0xfff];
		uint16_t curx = vr[symaddr++ & 0xfff];
		curx |= (uint16_t)((vr[symaddr++ & 0xfff] & 7) << 8);
		curx |= (curx << 1) & 0x800;
		uint16_t cury = vr[symaddr++ & 0xfff];
		cury |= (uint16_t)((vr[symaddr++ & 0xfff] & 7) << 8);
		cury |= (cury << 1) & 0x800;
		uint16_t vecaddr = vr[symaddr++ & 0xfff];
		vecaddr |= (uint16_t)((vr[symaddr++ & 0xfff] & 0xf) << 8);
		uint16_t symangle = vr[symaddr++ & 0xfff];
		symangle |= (uint16_t)((vr[symaddr++ & 0xfff] & 3) << 8);
		const uint8_t scale = vr[symaddr++ & 0xfff];
		time_remaining -= 10 * U51_AS;
		if (draw & 1) {
			int adjx, adjy;
			int clipped = adjust_xy(curx, cury, &adjx, &adjy);
			if (!clipped)
				rbx_vector_add(s_vlist, &s_vcount, adjx, adjy, 0, 0);
			while (time_remaining > 0) {
				const uint8_t attrib = vr[vecaddr++ & 0xfff];
				uint16_t length = (uint16_t)((vr[vecaddr++ & 0xfff] * scale) >> 7);
				uint16_t vecangle = vr[vecaddr++ & 0xfff];
				vecangle |= (uint16_t)((vr[vecaddr++ & 0xfff] & 3) << 8);
				const uint16_t deltax = s_sin[((vecangle + symangle) & 0x1ff) << 1];
				const uint16_t deltay = s_sin[((vecangle + symangle + 0x100) & 0x1ff) << 1];
				time_remaining -= 4 * U51_AS;
				const uint32_t color = color222((attrib >> 1) & 0x3f);
				const int intensity = ((attrib & 1) && color) ? 0xff : 0;
				clipped = adjust_xy(curx, cury, &adjx, &adjy);
				uint16_t xaccum = 0, yaccum = 0;
				const int xneg = ((vecangle + symangle) & 0x200) != 0;
				const int yneg = ((vecangle + symangle + 0x100) & 0x200) != 0;
				while (length-- != 0 && time_remaining > 0) {
					xaccum = (uint16_t)(xaccum + deltax + (deltax >> 7));
					if (!xneg) curx = (uint16_t)(curx + (xaccum >> 8));
					else curx = (uint16_t)(curx - (xaccum >> 8));
					xaccum &= 0xff;
					yaccum = (uint16_t)(yaccum + deltay + (deltay >> 7));
					if (!yneg) cury = (uint16_t)(cury + (yaccum >> 8));
					else cury = (uint16_t)(cury - (yaccum >> 8));
					yaccum &= 0xff;
					const int newclip = adjust_xy(curx, cury, &adjx, &adjy);
					if (newclip != clipped) {
						if (!newclip)
							rbx_vector_add(s_vlist, &s_vcount, adjx, adjy, 0, 0);
						else
							rbx_vector_add(s_vlist, &s_vcount, adjx, adjy, color, intensity);
					}
					clipped = newclip;
					time_remaining -= VCL_AS;
				}
				if (!clipped)
					rbx_vector_add(s_vlist, &s_vcount, adjx, adjy, color, intensity);
				if (attrib & 0x80)
					break;
			}
		}
		if (draw & 0x80)
			break;
	}
	b.draw_end = 2 * FRAME_AS - time_remaining;   // (the vblank: this frame's end)
}

// ---- interrupts ----
static void update_int(void)
{
	s_line = (b.coin_ff != 0 || b.edgint_ff != 0);
	b.coin_ff &= (uint8_t)~0x04;   // (SERVICE has no flip-flop)
}
static void irq_ack(void)   // (INTCL: both coin flip-flops and EDGINT cleared)
{
	b.coin_ff = 0;
	b.edgint_ff = 0;
	update_int();
}
static void coin_w(int idx, int state)
{
	const uint8_t mask = (uint8_t)(1 << idx);
	if (state == 0 && (b.coin_last & mask) != 0)
		b.coin_ff |= mask;
	else
		b.coin_ff &= (uint8_t)~mask;
	if (state)
		b.coin_last |= mask;
	else
		b.coin_last &= (uint8_t)~mask;
	update_int();
}

// ---- main CPU memory ----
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
	if (a >= 0xc800 && a < 0xd000)
		return b.mainram[a - 0xc800];
	if (a >= 0xe000 && a < 0xf000)
		return b.vectorram[a - 0xe000];
	if (s_has_usb && a >= 0xd000 && a < 0xe000)
		return b.usbram[a - 0xd000];
	return 0;
}
// the wait states: the program space's taps (MAME's init_waitstates), but for the USB's RAM, whose handlers are
// installed after them (in its place)
static inline int waits(uint16_t a) { return s_has_usb && (a & 0xf000) == 0xd000 ? 0 : WAIT_STATES; }
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	acc_begin();
	const uint8_t v = mem_r(a);
	const int w = waits(a);
	s_z.cyc += (unsigned long)w;
	s_off += 3 + (uint32_t)w;
	return v;
}
// MAME's internal cycles (z80.lst nomreq steps) before an instruction's memory / I/O accesses
static void set_gaps(uint8_t pfx, uint8_t op)
{
	memset(s_gap, 0, sizeof(s_gap));
	if (pfx == 0) {
		if ((op & 0xcf) == 0xc5 || (op & 0xc7) == 0xc7 || (op & 0xc7) == 0xc0)   // push, rst, ret cc
			s_gap[0] = 1;
		else if (op == 0xcd || (op & 0xc7) == 0xc4 || op == 0xe3)                // call (cc), ex (sp),hl
			s_gap[2] = 1;
		else if (op == 0x34 || op == 0x35)                                       // inc / dec (hl)
			s_gap[1] = 1;
	} else if (pfx == 0xcb) {
		if ((op & 7) == 6 && (op & 0xc0) != 0x40)                                // rot / set / res (hl)
			s_gap[1] = 1;
	} else if (pfx == 0xed) {
		if (op == 0x67 || op == 0x6f)                                            // rrd / rld
			s_gap[1] = 4;
		else if ((op & 0xe6) == 0xa2)                                            // ini / outi and the rest
			s_gap[0] = 1;
	} else {   // DD / FD
		if (op == 0x34 || op == 0x35) {
			s_gap[1] = 5;
			s_gap[2] = 1;
		} else if (op == 0x36)
			s_gap[2] = 2;
		else if (((op & 0xc7) == 0x46 && op != 0x76) || ((op & 0xf8) == 0x70 && op != 0x76) || (op & 0xc7) == 0x86)
			s_gap[1] = 5;                                                        // (ix+d) loads / stores / alu
		else if (op == 0xe5)
			s_gap[0] = 1;
		else if (op == 0xe3)
			s_gap[2] = 1;
		else if (op == 0xcb) {                                                   // (the 4th byte read as an argument)
			s_gap[2] = 2;
			s_gap[3] = 1;
		}
	}
}
static uint8_t z_m1(z80 *z, uint16_t a)
{
	const uint8_t pfx = s_pfx;
	if (!pfx) {
		s_ist = (long)z->cyc;
		s_off = 0;
	} else {
		if (s_vbl_due && (long)(s_ist + (long)s_off) >= s_vbl_at)
			vblank();
	}
	// (the opcodes space's tap and the program space's read inside opcode_r: two waits)
	const uint8_t op = mem_r(a);
	z->cyc += 2 * WAIT_STATES;
	s_off += 4 + 2 * WAIT_STATES;
	s_pfx = (!pfx && (op == 0xcb || op == 0xdd || op == 0xed || op == 0xfd)) ? op : 0;
	if (!s_pfx) {
		s_k = 0;
		set_gaps(pfx, op);
	}
	b.scrambled_pc = op == 0x32 ? a : 0xffff;
	return op;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	acc_begin();
	const int w = waits(a);
	s_z.cyc += (unsigned long)w;
	s_off += 3 + (uint32_t)w;
	if (a >= 0xc800 && a < 0xd000)
		b.mainram[decrypt_offset((uint16_t)(a - 0xc800))] = v;
	else if (a >= 0xe000 && a < 0xf000)
		b.vectorram[decrypt_offset((uint16_t)(a - 0xe000))] = v;
	else if (s_has_usb && a >= 0xd000 && a < 0xe000) {
		const uint16_t o = decrypt_offset((uint16_t)(a - 0xd000));
		usb_run_to(&s_usb, usb_now());
		if (s_usb.in_latch & 0x80)
			b.usbram[o] = v;
	}
}

static uint8_t raw_port(int p) { return s_port[p] >= 0 ? (uint8_t)rbx_port_read(s_port[p]) : 0xff; }
static uint8_t port_d7d6(void)
{
	uint8_t v = raw_port(P_D7D6);
	const int draw = main_now() < b.draw_end;
	v = (uint8_t)((v & ~0x20) | (draw << 5));
	if (s_m == M_ELIM4)   // (the four coins joined)
		v = (uint8_t)((v & ~0x01) | ((raw_port(P_COINS) & 0x0f) == 0x0f));   // (an active-low custom bit: MAME inverts the callback)
	return v;
}
static uint8_t mangled_ports_r(int offset)
{
	const uint8_t d7d6 = port_d7d6(), d5d4 = raw_port(P_D5D4), d3d2 = raw_port(P_D3D2), d1d0 = raw_port(P_D1D0);
	offset &= 3;
	return (uint8_t)((((d7d6 >> offset) & 1) << 7) | (((d7d6 >> (offset + 4)) & 1) << 6) |
	                 (((d5d4 >> offset) & 1) << 5) | (((d5d4 >> (offset + 4)) & 1) << 4) |
	                 (((d3d2 >> offset) & 1) << 3) | (((d3d2 >> (offset + 4)) & 1) << 2) |
	                 (((d1d0 >> offset) & 1) << 1) | (((d1d0 >> (offset + 4)) & 1) << 0));
}
static uint8_t spinner_input_r(void)
{
	if (b.spinner_select & 1)
		return raw_port(P_FC);
	const int8_t delta = (int8_t)s_dial;
	if (delta != 0) {
		b.spinner_sign = (uint8_t)((delta >> 7) & 1);
		b.spinner_count = (uint8_t)(b.spinner_count + abs(delta));
	}
	return (uint8_t)~((b.spinner_count << 1) | b.spinner_sign);
}
static uint8_t elim4_input_r(void)
{
	uint8_t result = 0;
	if (b.spinner_select & 8) {
		switch (b.spinner_select & 7) {
		case 6: result = raw_port(P_FC); break;
		case 7: result = raw_port(P_COINS); break;
		}
	}
	return (uint8_t)(result ^ 0xff);
}

static uint8_t z_in1(uint8_t port);
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	acc_begin();
	const uint8_t v = z_in1(port);
	s_off += 4;
	return v;
}
static uint8_t z_in1(uint8_t port)
{
	switch (port) {
	case 0xbe: {
		const uint8_t r = (uint8_t)b.mult_result;
		b.mult_result >>= 8;
		return r;
	}
	case 0xf8: case 0xf9: case 0xfa: case 0xfb:
		return mangled_ports_r(port);
	case 0xfc:
		if (s_m == M_ELIM4)
			return elim4_input_r();
		if (s_m == M_ZEKTOR || s_m == M_TACSCAN || s_m == M_STARTREK)
			return spinner_input_r();
		return raw_port(P_FC);
	case 0x3f:
		if (s_has_usb) {
			const uint8_t r = usb_status_r(&s_usb, usb_now());
			s_z.cyc += 200;   // (status_r: adjust_icount(-200))
			s_off += 200;
			return r;
		}
		break;
	}
	return 0;
}
static void z_out1(uint8_t port, uint8_t v);
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	acc_begin();
	z_out1(port, v);
	s_off += 4;
}
static void z_out1(uint8_t port, uint8_t v)
{
	switch (port) {
	case 0xbd: case 0xbe:
		b.mult_data[port - 0xbd] = v;
		if (port == 0xbe)
			b.mult_result = (uint16_t)(b.mult_data[0] * b.mult_data[1]);
		return;
	case 0xf8:
		if (s_m == M_ELIM4 || s_m == M_ZEKTOR || s_m == M_TACSCAN || s_m == M_STARTREK)
			b.spinner_select = v;
		return;
	case 0x38:
		if (s_has_speech)
			segaspeech_data_w(&s_sp, speech_now(), v);
		return;
	case 0x3b:
		if (s_has_speech)
			segaspeech_control_w(&s_sp, speech_now(), v);
		return;
	case 0x3c: case 0x3d:
		if (s_has_ay) {
			snd_sync();
			ay8910_write(&s_ay, port & 1, v);
		}
		return;
	case 0x3e:
		if (!s_has_usb)
			sound1_w(v);
		return;
	case 0x3f:
		if (s_has_usb)
			usb_data_w(&s_usb, usb_now(), v);
		else
			sound2_w(v);
		return;
	}
}

// ---- frame ----
static void inputs(void)
{
	// the port write-line callbacks (MAME's ioport frame update): coins, service coin, the service switch's NMI
	if (s_m != M_ELIM4) {
		const uint8_t d7d6 = raw_port(P_D7D6), d5d4 = raw_port(P_D5D4);
		const uint8_t c0 = d7d6 & 1, c1 = (d7d6 >> 4) & 1, sv = d5d4 & 1;
		if (c0 != (b.port_last[0] & 1)) coin_w(0, c0);
		if (c1 != ((b.port_last[0] >> 4) & 1)) coin_w(1, c1);
		if (sv != (b.port_last[1] & 1)) coin_w(2, sv);
		b.port_last[0] = (uint8_t)((b.port_last[0] & ~0x11) | c0 | (c1 << 4));
		b.port_last[1] = (uint8_t)((b.port_last[1] & ~0x01) | sv);
	}
	const uint8_t svc = raw_port(P_SERVICE) & 1;
	if (svc && !b.service_last)
		b.nmi_req = 1;   // (taken by run_to at the next instruction start)
	b.service_last = svc;
	s_dial = s_port[P_SPINNER] >= 0 ? rbx_dial(1, 10, 1) : 0;
}

// the vblank (MAME's frame update at the screen's VBLANK, then its EDGINT): the vector list from the vector RAM (DRAW
// raised for as long as the beam takes), the inputs, the IRQ
static void vblank(void)
{
	s_vbl_due = 0;
	rbx_video_wait_idle();
	generate_vector_list();
	memcpy(s_vsnap, s_vlist, (size_t)s_vcount * sizeof(rbx_vpoint));
	s_vsnap_n = s_vcount;
	rbx_video_frame_done();
	inputs();
	b.edgint_ff = 1;
	update_int();
}

// the Z80 to cycle end, as MAME's z80.lst: the interrupts checked at each instruction's start (an NMI, else the INT
// line when enabled and not right after EI; the acknowledge clears the flip-flops), a halted CPU fetching at PC (an
// opcode fetch with its wait states: 8 cycles)
static void run_to(long end)
{
	while ((long)(s_z.cyc - (unsigned long)end) < 0) {
		const int nmi = b.nmi_req;
		if (nmi || (s_line && s_z.iff1 && !s_z.iff_delay && !z80_after_ei(&s_z))) {
			s_ist = (long)s_z.cyc;
			s_off = nmi ? 5 : 7;   // (the pushes after 5 / 2 + 5 cycles)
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
			const unsigned long n = (unsigned long)(end - (long)s_z.cyc + 7) / 8;
			s_z.cyc += 8 * n;
			s_z.r = (uint8_t)((s_z.r & 0x80) | ((s_z.r + n) & 0x7f));
			s_ist = (long)s_z.cyc;
			s_off = 0;
			break;
		}
		s_z.int_pending = 0;
		z80_step(&s_z);
	}
}

static void g80v_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	b.mixed = 0;
	b.ay_clk = 0;
	s_usb_n = 0;
	// the Z80 to the vblank (MAME's divisor and rounding; its cycle count from 0 at the frame's start, an interrupt
	// taken at the vblank included); the IRQ acknowledged clears the flip-flops
	const int64_t delta = FRAME_AS - b.local;
	s_vbl_due = 1;
	s_vbl_at = 0;
	if (delta >= CPU_AS) {
		s_vbl_at = (long)(((uint64_t)delta >> CPU_SHIFT) / CPU_DIV);
		run_to(s_vbl_at);
	}
	b.local += (int64_t)s_z.cyc * CPU_AS;
	s_ist -= (long)s_z.cyc;
	s_z.cyc = 0;
	if (s_vbl_due)
		vblank();
	// the sound to the vblank
	mix_to(OUT_FRAME);
	if (s_has_usb) {
		usb_run_to(&s_usb, FRAME_AS / USB_TICK_AS);
		usb_rebase(&s_usb, FRAME_AS / USB_TICK_AS);
	}
	if (s_has_speech)
		segaspeech_frame(&s_sp, SPEECH_FRAME);
	for (int i = 0; i < OUT_FRAME; i++) {
		int32_t ext = s_mix[i] + (s_has_usb ? (i < s_usb_n ? s_usbbuf[i] : 0) : 0);
		int32_t v = ext;
		if (s_has_speech) {
			const int k = i * SPEECH_RATE / OUT_RATE;
			v = (k < s_sp.nsamp ? s_sp.out[k] : 0) + (k < s_sp.nsamp && !s_sp.ext_on[k] ? 0 : ext);
		}
		rbx_audio_put(v);
	}
	if (s_has_speech)
		s_sp.nsamp = 0;
	// the next frame's time base
	b.local -= FRAME_AS;
	b.draw_end -= FRAME_AS;
	s_ist = 0;
	s_off = 0;
}

static void g80v_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void g80v_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.scrambled_pc = 0xffff;
	b.port_last[0] = 0x11;   // (MAME's dynamic fields start at the ports' defaults: released)
	b.port_last[1] = 0x01;
	for (int c = 0; c < NCH; c++)
		b.ch[c].idx = -1;
	s_vcount = s_vsnap_n = 0;
	s_line = 0;
	s_dial = 0;
	z80_init(&s_z);
	s_z.read_byte = z_read;
	s_z.write_byte = z_write;
	s_z.port_in = z_in;
	s_z.port_out = z_out;
	s_z.userdata = NULL;
	s_z.int_data = 0xff;
	s_z.cyc = 0;
	if (s_has_speech)
		segaspeech_reset(&s_sp);
	if (s_has_usb)
		usb_reset(&s_usb);
	if (s_has_ay)
		ay8910_reset(&s_ay);
	s_usb_n = 0;
}

static int g80v_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

static void g80v_exit(void)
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
	free(s_vlist); s_vlist = NULL;
	free(s_vsnap); s_vsnap = NULL;
	s_vcount = s_vsnap_n = 0;
}

static int g80v_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	uint32_t rsize = 0, psize = 0;
	const uint8_t *rom = rbx_region("maincpu", &rsize);
	s_sin = rbx_region("proms", &psize);
	if (!rom || rsize < 0xc000 || !s_sin || psize < 0x400) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_rom = malloc(0xc000);
	s_vlist = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	if (!s_rom || !s_vlist || !s_vsnap)
		goto oom;
	memcpy(s_rom, rom, 0xc000);
	s_has_speech = s_m == M_SPACFURY || s_m == M_ZEKTOR || s_m == M_STARTREK;
	s_has_usb = s_m == M_TACSCAN || s_m == M_STARTREK;
	s_has_ay = s_m == M_ZEKTOR;
	if (s_has_speech) {
		uint32_t cs = 0, ds = 0;
		const uint8_t *cpu = rbx_region("speech:cpu", &cs), *data = rbx_region("speech:data", &ds);
		if (!cpu || cs < 0x800 || !data || ds < 0x4000) {
			rbx_fail("%s: ROM regions missing", g->set);
			g80v_exit();
			return -1;
		}
		segaspeech_init(&s_sp, cpu, data);
	}
	if (s_has_usb) {
		usb_init(&s_usb, b.usbram, usb_put);
		usb_set_thread(&s_usb, 1);   // (its sound on the rbx_aux worker)
	}
	if (s_has_ay)
		ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 84, 1, 0);   // (0.33)
	z80_m1_read = z_m1;
	static const char *const port_tags[8] = { "D7D6", "D5D4", "D3D2", "D1D0", "FC", "SERVICESW", "COINS", "SPINNER" };
	for (int i = 0; i < 8; i++)
		s_port[i] = rbx_port_find(port_tags[i]);
	// the picture: the visible area (512-1536 x 608-1440) at 2/3. adjust_xy has taken the area's start off already;
	// MAME's xoffs / yoffs (512 / 608 in 16.16 units: 0.005 pixel) are left out so that a line on the clip edge
	// (x 0, the Eliminator border) stays in the first column, as MAME's beam width keeps it
	s_vframe.vis_x0 = 0;
	s_vframe.vis_y0 = 0;
	s_vframe.vis_w = 1025;
	s_vframe.vis_h = 833;
	s_vframe.bw = 1025 * 2 / 3;
	s_vframe.bh = 833 * 2 / 3;
	s_vframe.flip_x = 0;
	s_vframe.flip_y = 1;   // (ORIENTATION_FLIP_Y; Tac/Scan's FLIP_X ^ ROT270 = the rotation of a Y-flipped picture)
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	if (rbx_audio_setup(OUT_RATE))
		goto oom;
	// the samples (MAME 0.220's sets)
	static const char *const elim_names[] = { "elim1", "elim2", "elim3", "elim4", "elim5", "elim6", "elim7", "elim8",
	                                          "elim9", "elim10", "elim11", "elim12", NULL };
	static const char *const sfury_names[] = { "sfury1", "sfury2", "sfury3", "sfury4", "sfury5", "sfury6", "sfury7",
	                                           "sfury8", "sfury9", "sfury10", NULL };
	const char *const *names = NULL;
	const char *set = NULL;
	if (s_m == M_ELIM2 || s_m == M_ELIM4) { names = elim_names; set = "elim2"; s_samp_gain = 1.0f; }
	else if (s_m == M_SPACFURY || s_m == M_SPACFURYBL) { names = sfury_names; set = "spacfury"; s_samp_gain = 0.1f; }
	else if (s_m == M_ZEKTOR) { names = elim_names; set = "zektor"; s_samp_gain = 0.1f; }
	if (set) {
		rbx_zip *z = rbx_samples_open(set);
		for (int i = 0; z && names[i] && i < NSAMP; i++)
			s_samp[i] = rbx_sample_load(z, names[i], OUT_RATE, &s_samp_len[i]);
		if (z)
			rbx_zip_close(z);
	}
	g80v_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	g80v_exit();
	return -1;
}

static int g80v_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "g80v", &b, (uint32_t)offsetof(struct g80v_state, state_end));
	z80 z = s_z;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = z_read; z.write_byte = z_write; z.port_in = z_in; z.port_out = z_out; z.userdata = NULL;
		z.read_map = NULL; z.op_rom = NULL;
		s_z = z;
	}
	rc |= rbx_state_io(ctx, "line", &s_line, sizeof(s_line));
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
	if (s_has_ay)
		rc |= rbx_state_io(ctx, "ay", &s_ay, (uint32_t)AY8910_STATE_END);
	if (load)
		s_vcount = 0;
	return rc ? -1 : 0;
}

static int g80v_save(void *ctx) { return g80v_state(ctx, 0); }
static int g80v_load(void *ctx) { return g80v_state(ctx, 1); }

const rbx_driver rbx_drv_segag80v = { "Sega G80 Vector", g80v_init, g80v_exit, g80v_reset, g80v_frame, g80v_save,
                                      g80v_load, g80v_supported, g80v_render, NULL };
