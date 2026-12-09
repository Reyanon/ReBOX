/*  Cinematronics vector hardware (Space Wars, Barrier, Speed Freak, Starhawk, Sundance, Tailgunner, Warrior, Armor
    Attack, Rip Off, Star Castle, Solar Quest, Boxing Bugs, War of the Worlds, Demon, QB-3). Ported from MAME 0.289
    src/mame/cinematronics/cinemat.cpp, cinemat_v.cpp, cinemat_a.cpp (Demon / QB-3 sound board) (BSD-3-Clause,
    copyright-holders: Aaron Giles; thanks to Neil Bradley, Zonn Moore and Jeff Mitchell of the Retrocade Alliance);
    the sample sounds of the other games from MAME 0.220 src/mame/audio/cinemat.cpp (BSD-3-Clause, copyright-holders:
    Aaron Giles), as MAME 0.289 makes them with netlists instead.
    The CCPU (cpu/ccpu) at 4.98 MHz draws its vectors with the DV instruction: the points go into MAME's vector list
    (video/vector), drawn at vblank. The FRM instruction waits for the vblank (the CPU's watchdog trigger) at 38 Hz.
    Inputs through 16 + 8 one-bit ports, outputs through an LS259 latch: coin reset, the vector brightness / colour
    (1 bit; Sundance 16 levels and Solar Quest 64 levels from X; Boxing Bugs / War of the Worlds colour 4-4-4 from X;
    QB-3 2-3-3 from Y), the joystick mux, and the sound board's inputs.
    Sound: Demon / QB-3: a Z80 with a CTC and three AY-3-8910s fed through a 16-entry FIFO. The others: MAME 0.220's
    samples (samples/<set>.zip next to the ROM folder, as MAME's sample sets; silent without), no netlist.
    Timing as MAME's scheduler (attoseconds, the CPU's divisor): the frame starts at vblank.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/ccpu/ccpu.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/z80ctc.h"
#include "../../sound/ay8910.h"
#include "../../sound/samples.h"
#include "../../video/vector.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ---- times (attoseconds) ----
#define FRAME_AS 26315715504693068LL      // HZ_TO_ATTOSECONDS(19.923 MHz / 4 / 16^4 / 2)
#define CPU_AS 200772975957LL             // HZ_TO_ATTOSECONDS(4980750)
#define CPU_SHIFT 7
#define CPU_DIV 1568538874ULL
#define Z80_HZ 3579545
#define Z80_AS 279365114840LL             // HZ_TO_ATTOSECONDS(3579545)
#define Z80_SHIFT 8
#define Z80_DIV 1091269979ULL
#define FPS_MHZ 38000
#define OUT_RATE 44100                    // the samples' stream
#define AY_DIV 8                          // AY native samples (clock / 8) averaged into one output sample
#define AY_RATE (Z80_HZ / 8 / AY_DIV)

enum { M_SPACEWAR, M_BARRIER, M_SPEEDFRK, M_STARHAWK, M_SUNDANCE, M_TAILG, M_WARRIOR, M_ARMORA, M_RIPOFF, M_STARCAS,
       M_SOLARQ, M_BOXINGB, M_WOTW, M_WOTWC, M_DEMON, M_QB3, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "spacewar", "barrier", "speedfrk:speedfrk", "starhawk", "sundance:sundance",
	"tailg", "warrior", "armora", "ripoff", "starcas", "solarq", "boxingb:boxingb", "wotw", "wotwc", "demon", "qb3:qb3" };
enum { C_MONO, C_16LEVEL, C_64LEVEL, C_COLOR, C_QB3 };
typedef struct {
	int map_k;            // the program map: 4, 8, 16, 32 KB
	int jmi;              // the JMI jumper (else the joystick comparator)
	int vis_w, vis_h;     // the visible area (from 0, 0)
	int color;
	int flip_x;           // (all: ORIENTATION_FLIP_Y; Solar Quest also FLIP_X)
	int mux;              // latch Q7: the mux select
	const char *samples;  // the sample set (NULL: none)
} mcfg_t;
static const mcfg_t s_cfgs[M_COUNT] = {
	{ 4, 0, 1024, 768, C_MONO, 0, 0, "spacewar" },
	{ 4, 1, 1024, 768, C_MONO, 0, 0, "barrier" },
	{ 8, 0, 1024, 768, C_MONO, 0, 0, "speedfrk" },
	{ 4, 1, 1024, 768, C_MONO, 0, 0, "starhawk" },
	{ 8, 1, 1024, 768, C_16LEVEL, 0, 0, "sundance" },
	{ 8, 0, 1024, 768, C_MONO, 0, 1, "tailg" },
	{ 8, 1, 1024, 768, C_MONO, 0, 0, "warrior" },
	{ 16, 1, 1024, 768, C_MONO, 0, 0, "armora" },
	{ 8, 1, 1024, 768, C_MONO, 0, 0, "ripoff" },
	{ 8, 1, 1024, 768, C_MONO, 0, 0, "starcas" },
	{ 16, 1, 1024, 768, C_64LEVEL, 1, 0, "solarq" },
	{ 32, 1, 1025, 789, C_COLOR, 0, 1, "boxingb" },
	{ 16, 1, 1121, 768, C_MONO, 0, 0, "wotw" },
	{ 16, 1, 1024, 768, C_COLOR, 0, 0, "wotw" },
	{ 16, 1, 1025, 806, C_MONO, 0, 0, NULL },
	{ 32, 1, 1121, 781, C_QB3, 0, 0, NULL },
};
static int s_m;
static const mcfg_t *s_c;
static uint8_t *s_prog;               // 32 KB: the program space
static uint8_t *s_srom;               // the sound Z80's ROM (Demon / QB-3; a copy: QB-3's patch)
static int s_port_inputs, s_port_switches, s_port_wheel, s_port_gearraw, s_port_ax, s_port_ay, s_port_dial;
static int s_port_pad1, s_port_pad2;
static ccpu_t s_cpu;
static rbx_vpoint *s_vlist, *s_vsnap;
static int s_vcount, s_vsnap_n;
static rbx_vector_frame s_vframe;
// sound: the samples
#define NCH 12
#define NSAMP 14
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP], s_samp_rate[NSAMP];
static int32_t *s_mix;
#define MIX_CAP 4096
static int s_run_n;                   // (the cycles of the CCPU's run in progress)
// sound: Demon / QB-3
static z80 s_z;
static z80ctc_t s_ctc;
static ay8910_t s_ay[3];
static int16_t *s_aych;
#define AYCH_CAP 16384
static int s_live_line;
static int s_nomute;                  // (RBX_CN_NOMUTE: the sound board's mute ignored, as MAME's -wavwrite records)

static struct cn_state {
	uint16_t ram[0x400];              // the data RAM (QB-3: 4 banks of 256 words)
	int64_t local;                    // the CCPU's time from the frame's start (as)
	uint32_t latch;                   // the LS259's outputs
	uint32_t color;                   // the vector colour (rgb)
	int16_t lastx, lasty;
	uint8_t coin_detected, mux_select, gear, bank, coin_last;
	int qb3_lastx, qb3_lasty;
	uint32_t frame;                   // (MAME's screen frame_number for the sample effects)
	// the samples (MAME 0.220 cinemat_a.cpp)
	uint32_t cur_shift, last_shift, last_shift2, cur_pitch, last_frame;
	float cur_volume, target_volume;
	struct { int8_t idx; uint8_t loop, playing, pad_; uint32_t pos, frac, step; float vol; } ch[NCH];
	uint32_t rng;
	uint64_t frac_out;
	int mixed;                        // the stream's samples made this frame
	int frame_n;                      // (its length)
	// Demon / QB-3 sound
	uint8_t sram[0x400];
	uint8_t fifo[16], fifo_in, fifo_out, last_portb, mute;
	int64_t zlocal;                   // the Z80's time from the frame's start (as)
	int64_t ctc_cyc;                  // the CTC advanced up to this Z80 cycle
	uint8_t irq_line, pad2_[3];
	int32_t ay_acc;
	int ay_acc_n;
	int nev;                          // FIFO writes of this frame: (main time, value)
	struct { int64_t t; uint8_t v; } ev[64];
	uint8_t state_end;
} b;

// ---- the vector callback (cinemat_v.cpp) ----
static void vec_cb(void *u, int16_t sx, int16_t sy, int16_t ex, int16_t ey, uint8_t shift)
{
	(void)u;
	int intensity = 0xff;
	if (sx == ex && sy == ey)   // (point intensity from the shift value)
		intensity = 0x1ff * shift / 8;
	if (sx != b.lastx || sy != b.lasty)
		rbx_vector_add(s_vlist, &s_vcount, sx * 65536, sy * 65536, 0, 0);
	rbx_vector_add(s_vlist, &s_vcount, ex * 65536, ey * 65536, b.color, intensity);
	b.lastx = ex;
	b.lasty = ey;
}

static void vector_control_w(int state)
{
	switch (s_c->color) {
	case C_MONO:   // (bright or dim)
		b.color = state ? 0x808080 : 0xffffff;
		break;
	case C_16LEVEL:   // (bits 0-3 of X latched on the rising edge)
		if (state) {
			const int i = ((s_cpu.X & 0x0f) + 1) * 255 / 16;
			b.color = (uint32_t)(i << 16 | i << 8 | i);
		}
		break;
	case C_64LEVEL:   // (bits 2-7 of X, inverted)
		if (state) {
			const int x = (~s_cpu.X >> 2) & 0x3f;
			const int i = (x + 1) * 255 / 64;
			b.color = (uint32_t)(i << 16 | i << 8 | i);
		}
		break;
	case C_COLOR:   // (X as 4-4-4 BGR, inverted)
		if (state) {
			const int x = s_cpu.X;
			const int r = ((~x >> 0) & 0x0f) * 255 / 15, g = ((~x >> 4) & 0x0f) * 255 / 15, bl = ((~x >> 8) & 0x0f) * 255 / 15;
			b.color = (uint32_t)(r << 16 | g << 8 | bl);
		}
		break;
	case C_QB3:
		// (the falling edge keeps X, Y; the rising edge latches Y as 2-3-3 BGR and puts them back: the Rock-Ola colour
		// hardware did not overwrite the beam position on an IV with data 0)
		if (!state) {
			b.qb3_lastx = s_cpu.X;
			b.qb3_lasty = s_cpu.Y;
		} else {
			const int y = s_cpu.Y;
			const int r = ((~y >> 0) & 0x07) * 255 / 7, g = ((~y >> 3) & 0x07) * 255 / 7, bl = ((~y >> 6) & 0x03) * 255 / 3;
			b.color = (uint32_t)(r << 16 | g << 8 | bl);
			s_cpu.X = (uint16_t)b.qb3_lastx;
			s_cpu.Y = (uint16_t)b.qb3_lasty;
		}
		break;
	}
}

// ---- the samples (MAME 0.220 cinemat_a.cpp) ----
static int64_t main_now(void)
{
	return b.local + (int64_t)(s_run_n - s_cpu.icount) * CPU_AS;
}

static void mix_to(int target)
{
	if (target > b.frame_n) target = b.frame_n;
	if (target > MIX_CAP) target = MIX_CAP;
	for (int i = b.mixed; i < target; i++) {
		int32_t s = 0;
		for (int c = 0; c < NCH; c++) {
			if (!b.ch[c].playing)
				continue;
			const int idx = b.ch[c].idx;
			const int16_t *d = s_samp[idx];
			s += (int32_t)(d[b.ch[c].pos] * b.ch[c].vol * 0.5f);
			uint32_t f = b.ch[c].frac + b.ch[c].step;
			b.ch[c].pos += f >> 16;
			b.ch[c].frac = f & 0xffff;
			if (b.ch[c].pos >= s_samp_len[idx]) {
				if (b.ch[c].loop)
					b.ch[c].pos %= s_samp_len[idx];
				else
					b.ch[c].playing = 0;
			}
		}
		s_mix[i] = s;
	}
	if (target > b.mixed)
		b.mixed = target;
}
static void snd_sync(void)
{
	int64_t t = main_now();
	if (t < 0) t = 0;
	mix_to((int)((double)t / (double)FRAME_AS * b.frame_n));
}
static void s_start(int ch, int idx, int loop)
{
	if (idx >= NSAMP || !s_samp[idx] || !s_samp_len[idx])
		return;
	snd_sync();
	b.ch[ch].idx = (int8_t)idx;
	b.ch[ch].pos = 0;
	b.ch[ch].frac = 0;
	b.ch[ch].step = 0x10000;
	b.ch[ch].loop = (uint8_t)loop;
	b.ch[ch].playing = 1;
}
static void s_stop(int ch)
{
	snd_sync();
	b.ch[ch].playing = 0;
}
static int s_playing(int ch) { return b.ch[ch].playing; }
static void s_freq(int ch, uint32_t hz)
{
	snd_sync();
	const int idx = b.ch[ch].idx;
	if (idx >= 0 && idx < NSAMP && s_samp_rate[idx])
		b.ch[ch].step = (uint32_t)((uint64_t)hz * 65536 / s_samp_rate[idx]);
}
static void s_volume(int ch, float v)
{
	snd_sync();
	b.ch[ch].vol = v;
}

static const char *const *const s_names[M_COUNT] = {
	(const char *const[]){ "explode1", "fire1", "idle", "thrust1", "thrust2", "pop", "explode2", "fire2", NULL },
	(const char *const[]){ "playrdie", "playmove", "enemmove", NULL },
	(const char *const[]){ "offroad", NULL },
	(const char *const[]){ "explode", "rlaser", "llaser", "k", "master", "kexit", NULL },
	(const char *const[]){ "bong", "whoosh", "explsion", "ping1", "ping2", "hatch", NULL },
	(const char *const[]){ "sexplode", "thrust1", "slaser", "shield", "bounce", "hypersp", NULL },
	(const char *const[]){ "bgmhum1", "bgmhum2", "killed", "fall", "appear", NULL },
	(const char *const[]){ "loexp", "jeepfire", "hiexp", "tankfire", "tankeng", "beep", "chopper", NULL },
	(const char *const[]){ "bonuslvl", "eattack", "shipfire", "efire", "explosn", "bg1", "bg2", "bg3", "bg4", "bg5", "bg6",
	                       "bg7", "bg8", NULL },
	(const char *const[]){ "cfire", "shield", "star", "thrust", "drone", "lexplode", "sexplode", "pfire", NULL },
	(const char *const[]){ "bigexpl", "smexpl", "lthrust", "slaser", "pickup", "nuke2", "nuke1", "music", NULL },
	(const char *const[]){ "softexpl", "loudexpl", "chirp", "eggcrack", "bugpusha", "bugpushb", "bugdie", "beetle", "music",
	                       "cannon", "bounce", "bell", NULL },
	(const char *const[]){ "cfire", "shield", "star", "thrust", "drone", "lexplode", "sexplode", "pfire", NULL },
	(const char *const[]){ "cfire", "shield", "star", "thrust", "drone", "lexplode", "sexplode", "pfire", NULL },
	NULL, NULL,
};

#define Q(n) ((b.latch >> (n)) & 1)
#define RISING_EDGE(bit, changed, val) (((changed) & (bit)) && ((val) & (bit)))
#define FALLING_EDGE(bit, changed, val) (((changed) & (bit)) && !((val) & (bit)))
#define SR_RISING(bit) RISING_EDGE(bit, (b.last_shift ^ b.cur_shift), b.cur_shift)
#define SR_FALLING(bit) FALLING_EDGE(bit, (b.last_shift ^ b.cur_shift), b.cur_shift)
#define SR2_RISING(bit) RISING_EDGE(bit, (b.last_shift2 ^ b.cur_shift), b.cur_shift)
#define SR2_FALLING(bit) FALLING_EDGE(bit, (b.last_shift2 ^ b.cur_shift), b.cur_shift)

static uint32_t rnd(void)
{
	b.rng = b.rng * 1103515245u + 12345u;
	return b.rng >> 16;
}

static void sound_w(int bit, int state)
{
	switch (s_m) {
	case M_SPACEWAR:
		switch (bit) {
		case 0: if (state) s_start(0, (rnd() & 1) ? 0 : 6, 0); break;   // explosion
		case 1: if (state) s_start(1, (rnd() & 1) ? 1 : 7, 0); break;   // fire
		case 2: if (!state) s_start(3, 3, 1); else s_stop(3); break;    // player 1 thrust
		case 3: if (!state) s_start(4, 4, 1); else s_stop(4); break;    // player 2 thrust
		case 4:   // mute
			if (!state)
				s_start(2, 2, 1);
			else {
				for (int i = 0; i < 5; i++)
					if (i != 2)
						s_stop(i);
				s_start(2, 5, 0);
			}
			break;
		}
		break;
	case M_BARRIER:
		if (bit == 0 && state) s_start(0, 0, 0);
		if (bit == 1 && !state) s_start(1, 1, 0);
		if (bit == 2 && !state) s_start(2, 2, 0);
		break;
	case M_SPEEDFRK:
		if (bit == 3 && !state)
			b.cur_shift = ((b.cur_shift >> 1) & 0x7fff) | ((~Q(2) << 13) & 1);
		if (bit == 4) {
			if (state) s_start(0, 0, 1);
			else s_stop(0);
		}
		break;
	case M_STARHAWK:
		switch (bit) {
		case 0: if (!state) s_start(0, 0, 0); break;
		case 1: if (!state) s_start(1, 1, 0); break;
		case 2: if (!state) s_start(2, 2, 0); break;
		case 3: if (!state) s_start(3, 3, 1); else s_stop(3); break;
		case 4: if (!state) s_start(4, 4, 1); else s_stop(4); break;
		case 7:
			if (state && !Q(3)) s_start(3, 5, 1);
			if (!state) s_stop(3);
			break;
		}
		break;
	case M_SUNDANCE:
		if (!state) {
			if (bit <= 4) s_start(bit, bit, 0);
			if (bit == 7) s_start(5, 5, 0);
		}
		break;
	case M_TAILG:
		if (bit == 4 && !state) {   // (bit 3 into the mux selected by bits 0-2)
			const int sel = b.latch & 7;
			b.cur_shift = (b.cur_shift & ~(1u << sel)) | (Q(3) << sel);
			if (SR_FALLING(0x01)) s_start(0, 0, 0);
			if (SR_FALLING(0x02)) s_start(1, 1, 1);
			if (SR_RISING(0x02)) s_stop(1);
			if (SR_FALLING(0x04)) s_start(2, 2, 1);
			if (SR_RISING(0x04)) s_stop(2);
			if (SR_FALLING(0x08)) s_start(3, 3, 1);
			if (SR_RISING(0x08)) s_stop(3);
			if (SR_FALLING(0x10)) s_start(4, 4, 0);
			if (SR_FALLING(0x20)) s_start(5, 5, 0);
			b.last_shift = b.cur_shift;
		}
		break;
	case M_WARRIOR:
		switch (bit) {
		case 0: if (!state) s_start(0, 0, 1); else s_stop(0); break;
		case 1: if (!state) s_start(1, 1, 1); else s_stop(1); break;
		case 2: if (!state) s_start(2, 2, 0); break;
		case 3: if (!state) s_start(3, 3, 0); break;
		case 4: if (!state) s_start(4, 4, 0); break;
		}
		break;
	case M_ARMORA:
		switch (bit) {
		case 4: if (state) b.cur_shift = ((b.cur_shift >> 1) & 0x7f) | (Q(7) << 7); break;
		case 0:
			if (state) {
				if (SR_FALLING(0x10)) s_start(0, 0, 0);
				if (SR_FALLING(0x20)) s_start(1, 1, 0);
				if (SR_FALLING(0x40)) s_start(2, 2, 0);
				if (SR_FALLING(0x80)) s_start(3, 3, 0);
				b.last_shift = b.cur_shift;
			}
			break;
		case 1: if (!state) s_start(4, 4, 1); else s_stop(4); break;
		case 2: if (!state) s_start(5, 5, 1); else s_stop(5); break;
		case 3: if (!state) s_start(6, 6, 1); else s_stop(6); break;
		}
		break;
	case M_RIPOFF:
		switch (bit) {
		case 1: if (state) b.cur_shift = ((b.cur_shift >> 1) & 0x7f) | (Q(0) << 7); break;
		case 2:
			if (state) {
				if ((((b.cur_shift ^ b.last_shift) & 0x38) && !(b.cur_shift & 0x04)) || SR_FALLING(0x04))
					s_start(5, 5 + ((b.cur_shift >> 5) & 7), 1);
				if (SR_RISING(0x04)) s_stop(5);
				if (SR_FALLING(0x02)) s_start(0, 0, 0);
				if (SR_FALLING(0x01)) s_start(1, 1, 1);
				if (SR_RISING(0x01)) s_stop(1);
				b.last_shift = b.cur_shift;
			}
			break;
		case 3: if (!state) s_start(2, 2, 0); break;
		case 4: if (!state) s_start(3, 3, 0); break;
		case 7: if (!state) s_start(4, 4, 0); break;
		}
		break;
	case M_STARCAS:
	case M_WOTW:
	case M_WOTWC: {
		const int wotw = s_m != M_STARCAS;
		switch (bit) {
		case 4: if (state) b.cur_shift = ((b.cur_shift >> 1) & 0x7f) | (Q(7) << 7); break;
		case 0:
			if (state) {
				if (SR_FALLING(0x80)) s_start(0, 0, 0);
				if (SR_FALLING(0x40)) s_start(1, 1, 0);
				if (SR_RISING(0x20)) s_start(2, 2, 1);
				if (SR_FALLING(0x20)) s_stop(2);
				if (SR_FALLING(0x10)) s_start(3, 3, 1);
				if (SR_RISING(0x10)) s_stop(3);
				if (SR_FALLING(0x08)) s_start(4, 4, 1);
				if (SR_RISING(0x08)) s_stop(4);
				// (the drone's pitch slid toward its target once a frame)
				uint32_t target = (b.cur_shift & 7) + ((b.cur_shift & 2) << 2);
				target = (wotw ? 0x10000 : 0x5800) + (target << 12);
				if (b.frame > b.last_frame) {
					if (b.cur_pitch > target) b.cur_pitch -= wotw ? 300 : 225;
					if (b.cur_pitch < target) b.cur_pitch += wotw ? 200 : 150;
					s_freq(4, b.cur_pitch);
					b.last_frame = b.frame;
				}
				b.last_shift = b.cur_shift;
			}
			break;
		case 1: if (!state) s_start(5, 5, 0); break;
		case 2: if (!state) s_start(6, 6, 0); break;
		case 3: if (!state) s_start(7, 7, 0); break;
		}
		break;
	}
	case M_SOLARQ:
		switch (bit) {
		case 4: if (state) b.cur_shift = ((b.cur_shift >> 1) & 0x7fff) | (Q(7) << 15); break;
		case 1:
			if (state) {
				b.cur_shift >>= 8;
				if (SR_FALLING(0x80)) s_start(0, 0, 0);
				if (SR_FALLING(0x40)) s_start(1, 1, 0);
				if (SR_FALLING(0x20)) {
					b.target_volume = 1.0f;
					if (!s_playing(2)) s_start(2, 2, 1);
				}
				if (SR_RISING(0x20)) b.target_volume = 0;
				if (s_playing(2) && b.frame > b.last_frame) {
					if (b.cur_volume > b.target_volume) b.cur_volume -= 0.078f;
					if (b.cur_volume < b.target_volume) b.cur_volume += 0.078f;
					if (b.cur_volume > 0) s_volume(2, b.cur_volume);
					else s_stop(2);
					b.last_frame = b.frame;
				}
				if (SR_FALLING(0x10)) s_start(3, 3, 0);
				if (SR_FALLING(0x08)) s_start(4, 4, 0);
				if (SR_RISING(0x04)) s_start(5, 5, 1);
				if (SR_FALLING(0x04)) s_stop(5);
				if (SR_FALLING(0x02)) s_start(6, 6, 0);
				b.last_shift = b.cur_shift;
			}
			break;
		case 0:
			if (state) {
				if (SR2_RISING(0x8000)) s_start(7, 7, 1);
				if (SR2_FALLING(0x8000)) s_stop(7);
				const int freq = (int)(56818.181818 / (4096 - (b.cur_shift & 0xfff)));
				s_freq(7, (uint32_t)(44100 * freq / 1050));
				s_volume(7, (float)((~b.cur_shift >> 12) & 7) / 7.0f);
				b.last_shift2 = b.cur_shift;
			}
			break;
		}
		break;
	case M_BOXINGB:
		switch (bit) {
		case 4: if (state) b.cur_shift = ((b.cur_shift >> 1) & 0x7fff) | (Q(7) << 15); break;
		case 1:
			if (state) {
				b.cur_shift >>= 8;
				if (SR_FALLING(0x80)) s_start(0, 0, 0);
				if (SR_FALLING(0x40)) s_start(1, 1, 0);
				if (SR_FALLING(0x20)) s_start(2, 2, 0);
				if (SR_RISING(0x20)) s_stop(2);
				if (SR_FALLING(0x10)) s_start(3, 3, 0);
				if (SR_RISING(0x08)) s_start(4, 4, 0);
				if (SR_RISING(0x04)) s_start(5, 5, 0);
				if (SR_FALLING(0x02)) s_start(6, 6, 0);
				if (SR_FALLING(0x01)) s_start(7, 7, 0);
				b.last_shift = b.cur_shift;
			}
			break;
		case 0:
			if (state) {
				if (SR2_RISING(0x8000)) s_start(8, 8, 1);
				if (SR2_FALLING(0x8000)) s_stop(8);
				const int freq = (int)(56818.181818 / (4096 - (b.cur_shift & 0xfff)));
				s_freq(8, (uint32_t)(44100 * freq / 1050));
				s_volume(8, (float)((~b.cur_shift >> 12) & 3) / 3.0f);
				if (SR2_RISING(0x4000)) s_start(9, 9, 0);
				b.last_shift2 = b.cur_shift;
			}
			break;
		case 2: if (state) s_start(10, 10, 0); break;
		case 3: if (state) s_start(11, 11, 0); break;
		}
		break;
	}
}

// ---- the LS259 output latch ----
static void latch_w(int bit, int state)
{
	const uint32_t old = (b.latch >> bit) & 1;
	if (old == (uint32_t)state)
		return;
	b.latch = (b.latch & ~(1u << bit)) | ((uint32_t)state << bit);
	if (bit == 5) {   // coin reset (rising edge clears the coin flag)
		if (state)
			b.coin_detected = 0;
		return;
	}
	if (bit == 6) {
		vector_control_w(state);
		return;
	}
	if (bit == 7 && s_c->mux) {
		b.mux_select = (uint8_t)state;
		if (s_m == M_TAILG)
			return;
	}
	if (s_m == M_DEMON) {
		if (bit == 4 && state) {   // (shift in: the low 4 latch bits, inverted, into the sound FIFO at this time)
			if (b.nev < 64) {
				b.ev[b.nev].t = main_now();
				b.ev[b.nev].v = (uint8_t)(~b.latch & 0x0f);
				b.nev++;
			}
		}
		return;
	}
	if (s_c->samples)
		sound_w(bit, state);
}

// ---- the CCPU's ports ----
static uint8_t inputs_r(int offset) { return (uint8_t)((rbx_port_read(s_port_inputs) >> offset) & 1); }

static uint8_t io_r(void *u, int port)
{
	(void)u;
	if (port < 16) {
		switch (s_m) {
		case M_SPEEDFRK:
			if (port <= 3) {   // (the steering wheel's shift register, cleared once a frame)
				static const uint8_t steer[] = { 0xe, 0x6, 0x2, 0x0, 0x3, 0x7, 0xf };
				int d = (int8_t)rbx_port_read(s_port_wheel) / 8;
				if (d > 3) d = 3;
				if (d < -3) d = -3;
				return (steer[d + 3] >> port) & 1;
			}
			if (port <= 6)
				return b.gear != port - 4;
			break;
		case M_SUNDANCE: {
			static const struct { int pad; uint16_t mask; } map[16] = {
				{ 1, 0x155 }, { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 },
				{ 2, 0x1a1 }, { 1, 0x1a1 }, { 2, 0x155 }, { 0, 0 }, { 1, 0x093 }, { 2, 0x093 }, { 1, 0x048 }, { 2, 0x048 } };
			if (map[port].pad)
				return (rbx_port_read(map[port].pad == 1 ? s_port_pad1 : s_port_pad2) & map[port].mask) ? 0 : 1;
			break;
		}
		case M_BOXINGB:
			if (port >= 0x0c) {
				const int off = (port - 0x0c) + (b.mux_select ? 0 : 4);
				return (uint8_t)((rbx_port_read(s_port_dial) >> off) & 1);
			}
			break;
		case M_QB3:
			if (port == 0x0f) {   // (the beam's place in the frame, an approximation)
				const int64_t until = FRAME_AS - main_now();
				return until / (FRAME_AS / 100) >= 10;
			}
			break;
		}
		return inputs_r(port);
	}
	if (port < 0x17) {
		static const uint8_t shuffle[8] = { 2, 5, 4, 3, 0, 1, 6, 7 };
		return (uint8_t)((rbx_port_read(s_port_switches) >> shuffle[port - 0x10]) & 1);
	}
	return !b.coin_detected;
}

static void io_w(void *u, int port, int data)
{
	(void)u;
	if (s_m == M_QB3) {
		if (port == 0) {   // (the RAM bank from P, not through the latch)
			b.bank = s_cpu.P & 3;
			s_cpu.ram = b.ram + b.bank * 0x100;
			return;
		}
		if (port == 4) {   // (the sound FIFO from A, not through the latch)
			if (b.nev < 64) {
				b.ev[b.nev].t = main_now();
				b.ev[b.nev].v = (uint8_t)(s_cpu.A & 0x0f);
				b.nev++;
			}
			return;
		}
	}
	latch_w(port, data & 1);
}

static uint8_t joystick_r(void *u)
{
	(void)u;
	const int xval = (int16_t)(s_cpu.X << 4) >> 4;
	const int port = b.mux_select ? s_port_ax : s_port_ay;
	const int v = port >= 0 ? (int)(rbx_port_read(port) & 0xfff) : 0;   // (the field's 12 bits, MAME's read)
	return (v - xval) < 0x800;
}

// ---- Demon / QB-3 sound board ----
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return s_srom[a];
	if (a >= 0x3000 && a < 0x3400)
		return b.sram[a & 0x3ff];
	if (a == 0x4000 || a == 0x4001) return ay8910_data_r(&s_ay[0]);
	if (a == 0x5000 || a == 0x5001) return ay8910_data_r(&s_ay[1]);
	if (a == 0x6000 || a == 0x6001) return ay8910_data_r(&s_ay[2]);
	return 0;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x3000 && a < 0x3400)
		b.sram[a & 0x3ff] = v;
	else if (a == 0x4002 || a == 0x4003)   // (data_address_w: offset 0 data, 1 address)
		ay8910_write(&s_ay[0], (a & 1) ^ 1, v);
	else if (a == 0x5002 || a == 0x5003)
		ay8910_write(&s_ay[1], (a & 1) ^ 1, v);
	else if (a == 0x6002 || a == 0x6003)
		ay8910_write(&s_ay[2], (a & 1) ^ 1, v);
}
static void ctc_sync(void)
{
	const int64_t now = (int64_t)s_z.cyc;
	if (now > b.ctc_cyc) {
		z80ctc_advance(&s_ctc, (int32_t)(now - b.ctc_cyc));
		b.ctc_cyc = now;
	}
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z; (void)port;
	return 0;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port <= 0x03 || (port >= 0x1c && port <= 0x1f)) {
		ctc_sync();
		z80ctc_write(&s_ctc, port & 3, v);
	}
}
static void ctc_intr(void *u, int state)
{
	(void)u;
	b.irq_line = (uint8_t)state;
	s_live_line = state;
	s_z.int_pending = state != 0;
	s_z.int_data = z80ctc_irq_vector(&s_ctc);
}
static void check_ack(void)
{
	if (b.irq_line && !s_live_line) {
		z80ctc_irq_ack(&s_ctc);
		s_z.int_data = z80ctc_irq_vector(&s_ctc);
	}
}
static void z_reti(z80 *z)
{
	if (z != &s_z)
		return;
	check_ack();
	ctc_sync();
	z80ctc_irq_reti(&s_ctc);
	z80_break = 1;
}
static uint8_t ay1_pa_r(void *u)
{
	(void)u;   // (bits 0-3 the sound data, bit 4 data ready)
	return (uint8_t)(b.fifo[b.fifo_out] | ((b.fifo_in != b.fifo_out) << 4));
}
static uint8_t ay1_pb_r(void *u) { (void)u; return b.last_portb; }
static void ay1_pb_w(void *u, uint8_t data)
{
	(void)u;
	if ((data & 1) != (b.last_portb & 1) && (data & 1))   // (shift out: the next entry)
		b.fifo_out = (b.fifo_out + 1) % 16;
	if ((data & 2) != (b.last_portb & 2) && (data & 2))   // (hard reset)
		b.fifo_in = b.fifo_out = 0;
	if ((data & 4) != (b.last_portb & 4))                 // (the global mute)
		b.mute = (data & 4) != 0;
	b.last_portb = data;
}

static void ay_render(uint32_t clocks)
{
	// the three AYs at 0.25 each (AY #0's channel A at 0: used as a low-pass filter), clock / 8 averaged by AY_DIV
	static int16_t *ch[3];
	int n = 0;
	for (int i = 0; i < 3; i++) {
		ch[i] = s_aych + i * AYCH_CAP * 3;
		n = ay8910_render_ch(&s_ay[i], clocks, ch[i], AYCH_CAP);
	}
	for (int k = 0; k < n; k++) {
		const int32_t v = ch[0][3 * k + 1] + ch[0][3 * k + 2] + ch[1][3 * k] + ch[1][3 * k + 1] + ch[1][3 * k + 2] +
		                  ch[2][3 * k] + ch[2][3 * k + 1] + ch[2][3 * k + 2];
		b.ay_acc += v;
		if (++b.ay_acc_n == AY_DIV) {
			const int32_t s = b.mute && !s_nomute ? 0 : b.ay_acc / AY_DIV / 4;
			if (b.mixed < MIX_CAP)
				s_mix[b.mixed++] = s;
			b.ay_acc = 0;
			b.ay_acc_n = 0;
		}
	}
}

// the Z80 from its time to t (as from the frame's start), in MAME's cycles
static void z_run_to(int64_t t)
{
	const int64_t delta = t - b.zlocal;
	if (delta < Z80_AS)
		return;
	const int64_t n = (int64_t)(((uint64_t)delta >> Z80_SHIFT) / Z80_DIV);
	const unsigned long start = s_z.cyc, end = start + (unsigned long)n;
	while ((long)(s_z.cyc - end) < 0) {
		ctc_sync();
		unsigned long stop = end;
		const int32_t nx = z80ctc_next(&s_ctc);
		if (nx != INT32_MAX && (long)(s_z.cyc + (unsigned long)nx - stop) < 0)
			stop = s_z.cyc + (unsigned long)nx;
		if (stop == s_z.cyc)
			stop = s_z.cyc + 1;
		s_live_line = b.irq_line;
		s_z.int_data = z80ctc_irq_vector(&s_ctc);
		z80_break = 0;
		const unsigned long c0 = s_z.cyc;
		z80_run(&s_z, stop, &s_live_line, 1);
		z80_break = 0;
		check_ack();
		ay_render((uint32_t)(s_z.cyc - c0));
	}
	ctc_sync();
	b.zlocal += (int64_t)(s_z.cyc - start) * Z80_AS;
}

static void demon_frame(void)
{
	for (int i = 0; i < b.nev; i++) {
		z_run_to(b.ev[i].t);
		b.fifo[b.fifo_in] = b.ev[i].v;
		b.fifo_in = (b.fifo_in + 1) % 16;
	}
	b.nev = 0;
	z_run_to(FRAME_AS);
	b.zlocal -= FRAME_AS;
	ctc_sync();   // (the cycle count from 0 each frame: unsigned long is 32 bits on the Vita)
	b.ctc_cyc = 0;
	s_z.cyc = 0;
}

// ---- frame ----
static void cn_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	// inputs: the coin's falling edge (MAME's PORT_CHANGED coin_inserted), Speed Freak's gear lever
	const int coin = (rbx_port_read(s_port_switches) >> 7) & 1;
	if (b.coin_last && !coin)
		b.coin_detected = 1;
	b.coin_last = (uint8_t)coin;
	if (s_m == M_SPEEDFRK && s_port_gearraw >= 0) {
		const uint32_t g = rbx_port_read(s_port_gearraw);
		for (int i = 0; i < 4; i++)
			if (g & (1u << i))
				b.gear = (uint8_t)i;
	}
	b.frame_n = s_c->samples ? rbx_line_cycles(&b.frac_out, OUT_RATE, FPS_MHZ, 1) : 0;
	b.mixed = 0;
	// the CCPU to the vblank (device_scheduler: its divisor, MAME's rounding)
	const int64_t delta = FRAME_AS - b.local;
	if (delta >= CPU_AS) {
		const int n = (int)(((uint64_t)delta >> CPU_SHIFT) / CPU_DIV);
		s_run_n = n;
		const int ran = ccpu_run(&s_cpu, n);
		s_run_n = 0;
		b.local += (int64_t)ran * CPU_AS;
	}
	// vblank: the screen update (the list drawn and cleared), then the CPU's watchdog trigger
	rbx_video_wait_idle();
	memcpy(s_vsnap, s_vlist, (size_t)s_vcount * sizeof(rbx_vpoint));
	s_vsnap_n = s_vcount;
	s_vcount = 0;
	rbx_video_frame_done();
	ccpu_wdt_trigger(&s_cpu);
	b.local -= FRAME_AS;
	b.frame++;
	// sound
	if (s_m == M_DEMON || s_m == M_QB3) {
		b.mixed = 0;
		demon_frame();
		for (int i = 0; i < b.mixed; i++)
			rbx_audio_put(s_mix[i]);
	} else if (s_c->samples) {
		mix_to(b.frame_n);
		for (int i = 0; i < b.frame_n && i < MIX_CAP; i++)
			rbx_audio_put(s_mix[i]);
	}
	b.mixed = 0;
}

static void cn_render(void)
{
	rbx_vector_draw(s_vsnap, s_vsnap_n, &s_vframe, rbx_video.bitmap, rbx_video.pitch);
}

static void cn_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.color = 0xffffff;
	b.coin_last = 1;
	b.cur_shift = b.last_shift = b.last_shift2 = 0xffff;
	b.cur_pitch = 0x10000;
	b.rng = 0x12345678;
	for (int c = 0; c < NCH; c++) {
		b.ch[c].idx = -1;
		b.ch[c].vol = 1.0f;
	}
	s_vcount = 0;
	s_vsnap_n = 0;
	s_cpu.ram = b.ram;
	ccpu_reset(&s_cpu);
	if (s_m == M_DEMON || s_m == M_QB3) {
		z80_init(&s_z);
		s_z.read_byte = z_read;
		s_z.write_byte = z_write;
		s_z.port_in = z_in;
		s_z.port_out = z_out;
		s_z.userdata = NULL;
		s_z.cyc = 0;
		memset(&s_ctc, 0, Z80CTC_STATE_OFFSET);
		s_ctc.user = NULL;
		s_ctc.intr = ctc_intr;
		z80ctc_reset(&s_ctc);
		s_live_line = 0;
		for (int i = 0; i < 3; i++) {
			ay8910_reset(&s_ay[i]);
		}
		b.last_portb = 0xff;
		if (s_m == M_QB3)   // (MAME's patch: the sound ROM eats itself on command 0x0a at a cube rotate)
			s_srom[0x11dc] = 0x09;
	}
}

static int cn_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

static void cn_exit(void)
{
	rbx_video_wait_idle();
	z80_reti_hook = NULL;
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
		s_samp_len[i] = s_samp_rate[i] = 0;
	}
	free(s_prog); s_prog = NULL;
	free(s_srom); s_srom = NULL;
	free(s_vlist); s_vlist = NULL;
	free(s_vsnap); s_vsnap = NULL;
	free(s_mix); s_mix = NULL;
	free(s_aych); s_aych = NULL;
	s_vcount = s_vsnap_n = 0;
}

static int cn_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	s_c = &s_cfgs[s_m];
	uint32_t rsize = 0;
	const uint8_t *rom = rbx_region("maincpu", &rsize);
	if (!rom || rsize < 0x1000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_prog = calloc(1, 0x8000);
	s_vlist = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	s_vsnap = calloc(RBX_VECTOR_MAX_POINTS, sizeof(rbx_vpoint));
	s_mix = calloc(MIX_CAP, sizeof(int32_t));
	if (!s_prog || !s_vlist || !s_vsnap || !s_mix)
		goto oom;
	// the program space (program_map_4k / 8k / 16k / 32k)
	for (uint32_t a = 0; a < 0x8000; a++) {
		uint32_t o;
		switch (s_c->map_k) {
		case 4: o = a & 0xfff; break;
		case 8: o = (a & 0x2000) ? 0x1000 + (a & 0xfff) : (a & 0xfff); break;
		case 16: o = a & 0x3fff; break;
		default: o = a & 0x7fff; break;
		}
		s_prog[a] = o < rsize ? rom[o] : 0;
	}
	memset(&s_cpu, 0, sizeof(s_cpu));
	s_cpu.prog = s_prog;
	s_cpu.ram = b.ram;
	s_cpu.io_r = io_r;
	s_cpu.io_w = io_w;
	s_cpu.ext_r = s_c->jmi ? NULL : joystick_r;
	s_cpu.vec = vec_cb;
	s_cpu.user = NULL;
	s_port_inputs = rbx_port_find("INPUTS");
	s_port_switches = rbx_port_find("SWITCHES");
	s_port_wheel = rbx_port_find("WHEEL");
	s_port_gearraw = rbx_port_find("GEARRAW");
	s_port_ax = rbx_port_find("ANALOGX");
	s_port_ay = rbx_port_find("ANALOGY");
	s_port_dial = rbx_port_find("DIAL");
	s_port_pad1 = rbx_port_find("PAD1");
	s_port_pad2 = rbx_port_find("PAD2");
	// the picture: the visible area at 2/3 (1024 x 768 -> 682 x 512)
	s_vframe.vis_x0 = 0;
	s_vframe.vis_y0 = 0;
	s_vframe.vis_w = s_c->vis_w;
	s_vframe.vis_h = s_c->vis_h;
	s_vframe.bw = s_c->vis_w * 2 / 3;
	s_vframe.bh = s_c->vis_h * 2 / 3;
	s_vframe.flip_x = s_c->flip_x;
	s_vframe.flip_y = 1;
	if (rbx_video_setup(s_vframe.bw, s_vframe.bh, 32768))
		goto oom;
	rbx_vector_palette(rbx_video.palette);
	// sound
	if (s_m == M_DEMON || s_m == M_QB3) {
		uint32_t ss = 0;
		const uint8_t *sr = rbx_region("audiocpu", &ss);
		if (!sr || ss < 0x2000) {
			rbx_fail("%s: ROM regions missing", g->set);
			cn_exit();
			return -1;
		}
		s_srom = malloc(0x2000);
		s_aych = calloc((size_t)AYCH_CAP * 3 * 3, sizeof(int16_t));
		if (!s_srom || !s_aych)
			goto oom;
		memcpy(s_srom, sr, 0x2000);
		for (int i = 0; i < 3; i++)
			ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, Z80_HZ, AY8910_LEGACY_OUTPUT, 64, 1, 0);
		s_ay[0].port_a_read = ay1_pa_r;
		s_ay[0].port_b_read = ay1_pb_r;
		s_ay[0].port_b_write = ay1_pb_w;
		z80_reti_hook = z_reti;
		s_nomute = getenv("RBX_CN_NOMUTE") != NULL;
		if (rbx_audio_setup(AY_RATE))
			goto oom;
	} else {
		if (rbx_audio_setup(OUT_RATE))
			goto oom;
		const char *const *names = s_names[s_m];
		rbx_zip *z = rbx_samples_open(s_c->samples);
		for (int i = 0; z && names && names[i] && i < NSAMP; i++) {
			s_samp[i] = rbx_sample_load(z, names[i], OUT_RATE, &s_samp_len[i]);
			s_samp_rate[i] = rbx_sample_rate(z, names[i]);
		}
		if (z)
			rbx_zip_close(z);
	}
	cn_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	cn_exit();
	return -1;
}

static int cn_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "cn", &b, (uint32_t)offsetof(struct cn_state, state_end));
	rc |= rbx_state_io(ctx, "ccpu", &s_cpu, (uint32_t)CCPU_STATE_SIZE);
	if (s_m == M_DEMON || s_m == M_QB3) {
		z80 z = s_z;
		rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
		if (!rc && load) {
			z.read_byte = z_read; z.write_byte = z_write; z.port_in = z_in; z.port_out = z_out; z.userdata = NULL;
			z.read_map = NULL; z.op_rom = NULL;
			s_z = z;
		}
		rc |= rbx_state_io(ctx, "ctc", (uint8_t *)&s_ctc + Z80CTC_STATE_OFFSET, (uint32_t)Z80CTC_STATE_SIZE);
		for (int i = 0; i < 3; i++) {
			char tag[8] = { 'a', 'y', (char)('0' + i), 0 };
			rc |= rbx_state_io(ctx, tag, &s_ay[i], (uint32_t)AY8910_STATE_END);
		}
	}
	if (load) {
		s_cpu.ram = b.ram + (s_m == M_QB3 ? b.bank * 0x100 : 0);
		s_live_line = b.irq_line;
		s_vcount = 0;
	}
	return rc ? -1 : 0;
}

static int cn_save(void *ctx) { return cn_state(ctx, 0); }
static int cn_load(void *ctx) { return cn_state(ctx, 1); }

const rbx_driver rbx_drv_cinemat = { "Cinematronics Vector", cn_init, cn_exit, cn_reset, cn_frame, cn_save, cn_load,
                                     cn_supported, cn_render, NULL };
