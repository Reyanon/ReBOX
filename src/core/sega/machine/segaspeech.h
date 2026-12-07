/*  Sega G-80 speech board: an I8035 at 3.12 MHz (208 000 machine cycles a second) reading its phrase data from a
    16 KB ROM through P2 / MOVX and feeding an SP0250 (10 kHz frames). Ported from MAME 0.289
    src/mame/sega/segaspeech.cpp (BSD-3-Clause, copyright-holders: Aaron Giles), without its netlist filter
    (ENABLE_NETLIST_FILTERING 0, MAME's default).
    The board only listens: the host's latch and control writes are queued with their times (speech cycles from the
    frame's start) and the board runs once a frame through them (segaspeech_frame).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SEGASPEECH_H
#define RBX_SEGASPEECH_H

#include <stddef.h>
#include <stdint.h>

#include "../../cpu/mcs48/mcs48.h"
#include "../../sound/sp0250.h"

#define SPEECH_CPU_HZ 208000      // (3.12 MHz / 15)
#define SPEECH_RATE 10000         // the SP0250's samples (3.12 MHz / 2 / 156)
#define SPEECH_MAX_FRAME 512      // samples a frame at most
#define SPEECH_MAX_EV 64

typedef struct {
	mcs48 cpu;                     // (configuration set by segaspeech_init; saved from MCS48_STATE_OFFSET)
	const uint8_t *data;           // the "speech:data" region (16 KB)
	// ---- state (plain data from here) ----
	uint8_t state_begin;
	sp0250_t sp;
	uint8_t latch, t0, p2, drq, gain_speech, gain_ext, pad_[2];
	int32_t cyc;                   // the board's time in this frame (speech cycles)
	int32_t slice_start, slice_req;
	int32_t nsamp;                 // SP0250 samples made this frame
	int32_t nev;
	struct { int32_t cyc; uint8_t type, v, pad_[2]; } ev[SPEECH_MAX_EV];
	// this frame's output: the SP0250's samples (gain applied, MAME's next() / 128 as 1.0 = 32767) and the control's
	// gate for the board's external input (the sound board routed through it) at each one
	int16_t out[SPEECH_MAX_FRAME];
	uint8_t ext_on[SPEECH_MAX_FRAME];
} segaspeech_t;

#define SEGASPEECH_STATE_OFFSET offsetof(segaspeech_t, state_begin)
#define SEGASPEECH_STATE_SIZE (offsetof(segaspeech_t, out) - offsetof(segaspeech_t, state_begin))

void segaspeech_init(segaspeech_t *s, const uint8_t *rom, const uint8_t *data);
void segaspeech_reset(segaspeech_t *s);
void segaspeech_restore(segaspeech_t *s);   // (after a state load: the CPU's configuration)
// the host's writes (MAME data_w / control_w) at cyc speech cycles from the frame's start
void segaspeech_data_w(segaspeech_t *s, int32_t cyc, uint8_t data);
void segaspeech_control_w(segaspeech_t *s, int32_t cyc, uint8_t data);
// run the frame's events and the board to frame_cyc; out / ext_on hold nsamp samples; the time base moved back
void segaspeech_frame(segaspeech_t *s, int32_t frame_cyc);

#endif
