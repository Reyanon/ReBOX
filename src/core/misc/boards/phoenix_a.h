/*  Phoenix / Pleiads sound (MAME 0.289 src/mame/phoenix/phoenix_a.cpp, pleiads.cpp): the boards' custom noise and
    tone circuits, Phoenix's discrete network, the TMS36XX melody chip. Mixed mono at PHX_SND_RATE.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_PHOENIX_A_H
#define RBX_PHOENIX_A_H

#include <stdint.h>

#define PHX_SND_RATE 48000   // (MAME's machine sample rate: the custom streams run at it)

void phx_snd_init(int pleiads);
void phx_snd_reset(void);
void phx_snd_control_a_w(uint8_t data);
void phx_snd_control_b_w(uint8_t data);
void phx_snd_control_c_w(uint8_t data);   // (Pleiads: two bits of the video register)
void phx_snd_render(int32_t *out, int n);
int phx_snd_state(void *ctx, int load);

#endif
