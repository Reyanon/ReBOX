/*  SNK 6502 boards' sound (snk6502_a.c), ported from MAME src/mame/snk/snk6502_a.cpp (BSD-3-Clause,
    copyright-holders: Nicola Salmoria, Dan Boris).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SNK6502_A_H
#define RBX_SNK6502_A_H

#include <stdint.h>

enum { S6_SASUKE, S6_SATANSAT, S6_VANGUARD, S6_FANTASY, S6_NIBBLER, S6_PBALLOON };

#define S6_RATE 48000          // (MAME's SAMPLE_RATE of the custom and the machine's sample rate)
#define S6_TICK 960            // MAME's stream updates at 50 Hz: the custom chip's samples are made in these steps
#define S6_DELAY S6_TICK       // the output trails the emulated time by one update

int s6snd_init(int kind, const uint8_t *rom, uint32_t rom_size);   // 0 = ok
void s6snd_exit(void);
void s6snd_reset(void);
void s6snd_sound_w(int offset, uint8_t data);
void s6snd_speech_w(uint8_t data);
int s6snd_music0_playing(void);
// the custom chip's stream update (one 50 Hz step: S6_TICK samples)
void s6snd_tick(void);
// the SN76477 / discrete / samples streams brought up to the sample position pos (from the reset)
void s6snd_sync(int64_t pos);
// the frame's output up to pos - S6_DELAY into rbx_audio
void s6snd_output(int64_t pos);
int s6snd_state(void *ctx, int load);

#endif
