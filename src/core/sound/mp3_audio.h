/*  MP3 audio decoder (minimp3), ported to C99 from MAME 0.289 src/devices/sound/mp3_audio.cpp, mp3_audio.h
    (license: BSD-3-Clause, copyright-holders: windyfairy). The decoder is minimp3 (sound/minimp3/minimp3.h,
    https://github.com/lieff/minimp3, public domain: CC0), as MAME's 3rdparty copy, with MAX_FRAME_SYNC_MATCHES 2.
    This file is part of ReBOX. GPL-2.0-or-later.

    The state is plain data (MAME's saved items are the decoder's header, reservoir, overlap and QMF state and
    m_found_stream: here the whole struct).
*/
#ifndef RBX_MP3_AUDIO_H
#define RBX_MP3_AUDIO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	// minimp3's mp3dec_t (sizes as minimp3.h; checked in mp3_audio.c)
	float mdct_overlap[2][9 * 32], qmf_state[15 * 2 * 32];
	int reserv, free_format_bytes;
	unsigned char header[4], reserv_buf[511];
	int found_stream;
} mp3_audio;

void mp3_audio_clear(mp3_audio *m);
// MAME mp3_audio::decode_buffer: base holds limit bytes; output gets up to 1152 stereo pairs. Returns 1 when a frame
// was decoded (pos = its bytes, output_samples, sample_rate, channels set)
int mp3_audio_decode_buffer(mp3_audio *m, const uint8_t *base, int *pos, int limit, int16_t *output, int *output_samples,
                            int *sample_rate, int *channels);

#ifdef __cplusplus
}
#endif

#endif
