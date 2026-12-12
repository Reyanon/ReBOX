/*  Sanyo LC82310 MP3 decoder, ported to C99 from MAME 0.289 src/devices/sound/lc82310.cpp, lc82310.h (license:
    BSD-3-Clause, copyright-holders: windyfairy). This file is part of ReBOX. GPL-2.0-or-later.

    The control port (zcsctl / ckctl / dictl / doctl: commands and their parameter, the volume commands 0x13 / 0x15
    set the outputs' gains), the data port (dimpg_w into a 4 KB buffer, demand_r while it is not full) and the output:
    lc82310_render fills a frame's stereo pairs at the board's rate (out_rate), decoding as MAME's
    sound_stream_update does at the decoded frames' rate (44.1 kHz until a frame says otherwise; a rate change
    silences the rest of that update, the next takes the new rate) and resampling it linearly to out_rate. The gains
    are applied (MAME set_output_gain).

    The state is plain data (lc82310_t from state_begin: MAME's saved items and the resampler's place).
*/
#ifndef RBX_LC82310_H
#define RBX_LC82310_H

#include <stdint.h>
#include <stddef.h>
#include "mp3_audio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct lc82310_ahead lc82310_ahead;

typedef struct {
	lc82310_ahead *ahead;   // (not state: the frames decoded ahead on a worker, lc82310_ahead_start)
	uint8_t state_begin;
	uint8_t mp3data[0x1000];
	int16_t samples[1152 * 2];
	uint32_t mp3data_count;
	int32_t sample_count, samples_idx;
	int32_t frame_channels;
	uint32_t frame_sample_rate;   // the decoded frames' rate
	uint32_t stream_rate;         // the stream's rate (MAME: set to frame_sample_rate at the next sync)
	float output_gain[2];
	float gain[2];                // the outputs' gains as applied (MAME set_output_gain; 1.0 until a volume command)
	uint8_t csctl, ckctl, dictl, doctl, ctl_state, ctl_cmd, ctl_bits, ctl_byte, ctl_out_byte;
	// the resampler: the position between the last source pair and the next, in 1/out_rate of a source sample
	uint32_t rs_pos;
	int16_t rs_last[2];
	mp3_audio dec;
} lc82310_t;

#define LC82310_STATE_OFFSET offsetof(lc82310_t, state_begin)
#define LC82310_STATE_SIZE (sizeof(lc82310_t) - offsetof(lc82310_t, state_begin))

// MAME device_start + device_reset
void lc82310_init(lc82310_t *c);
void lc82310_reset(lc82310_t *c);
void lc82310_reset_playback(lc82310_t *c);

void lc82310_zcsctl_w(lc82310_t *c, int state);
void lc82310_ckctl_w(lc82310_t *c, int state);
void lc82310_dictl_w(lc82310_t *c, int state);
int lc82310_doctl_r(const lc82310_t *c);
int lc82310_demand_r(const lc82310_t *c);
void lc82310_dimpg_w(lc82310_t *c, uint8_t data);

// n stereo pairs at out_rate Hz, the gains applied, added into mix (32-bit sums, clamped by the caller)
void lc82310_render(lc82310_t *c, int32_t *mix, int n, uint32_t out_rate);

/*  Decoding ahead on the second worker (rbx_aux2): after each render, the frames already whole in the buffer that the
    decoder will take next (its header matches, the next header follows: mp3_audio_next_frame) are copied out and
    decoded on the worker from the decoder's state, in order. When the render later wants a frame, the decode is
    taken only if that call would read the very same bytes from the very same state; otherwise all ahead is dropped and
    the frame is decoded here. The samples, the decoder's state and the buffer are those of the plain decode.
    The board sets rbx_aux2's job to lc82310_ahead_job (one chip at a time). */
int lc82310_ahead_start(lc82310_t *c);   // 0: on
void lc82310_ahead_stop(lc82310_t *c);   // (syncs first)
void lc82310_ahead_job(void);
void lc82310_ahead_drop(lc82310_t *c);   // the state was set otherwise (a state load)
void lc82310_ahead_stats(const lc82310_t *c, uint32_t *taken, uint32_t *here, uint32_t *missed);   // (stats)

#ifdef __cplusplus
}
#endif

#endif
