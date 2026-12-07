/*  The Konami Time Pilot sound board (and the Loco-Motion variant): a Z80 and two AY-3-8910s at 1.79 MHz, each channel
    through its RC filter, run a frame behind on the worker (rbx_aux). From MAME 0.289 src/mame/shared/timeplt_a.cpp
    (BSD-3-Clause, copyright-holders: Nicola Salmoria), as the Konami drivers of ReBOX (pooyan.c) run it.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_TIMEPLT_SND_H
#define RBX_TIMEPLT_SND_H

#include <stdint.h>

#define TPSND_RATE 48000

// rom: the "timeplt_audio:tpsound" region; locomotn: locomotn_sound_map (ROM 0000-1fff, RAM 2000, filters 3000-3fff)
// instead of timeplt_sound_map. Sets the rbx_aux job. 0 = ok
int tpsnd_init(const uint8_t *rom, uint32_t size, int locomotn);
void tpsnd_exit(void);
void tpsnd_reset(void);
void tpsnd_data_w(uint8_t v);      // sound_data_w (the latch)
void tpsnd_irq_w(int state);       // sh_irqtrigger_w (an IRQ on the rising edge)
void tpsnd_mute_w(int state);      // mute_w
void tpsnd_advance(int samples);   // the main CPU's time moved on by this many samples at TPSND_RATE
void tpsnd_frame(void);            // the frame's end: last frame's samples to rbx_audio_put, this frame's queued
int tpsnd_state(void *ctx, int load);

#endif
