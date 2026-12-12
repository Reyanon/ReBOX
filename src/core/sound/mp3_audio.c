/*  MP3 audio decoder (minimp3), ported to C99 from MAME 0.289 src/devices/sound/mp3_audio.cpp (license: BSD-3-Clause,
    copyright-holders: windyfairy): see mp3_audio.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include <stddef.h>
#include <string.h>

#include "mp3_audio.h"

#define MINIMP3_IMPLEMENTATION
#define MAX_FRAME_SYNC_MATCHES 2
#include "minimp3/minimp3.h"

// (mp3_audio starts with minimp3's mp3dec_t, field for field: MAME's mp3dec_local_t)
typedef char mp3_audio_layout_check[(offsetof(mp3_audio, found_stream) >= sizeof(mp3dec_t) &&
                                     offsetof(mp3_audio, reserv_buf) == offsetof(mp3dec_t, reserv_buf) &&
                                     offsetof(mp3_audio, reserv) == offsetof(mp3dec_t, reserv)) ? 1 : -1];

void mp3_audio_clear(mp3_audio *m)
{
	mp3dec_init((mp3dec_t *)m);
	m->found_stream = 0;
}

int mp3_audio_next_frame(const uint8_t *header, int free_format_bytes, const uint8_t *base, int limit)
{
	// (mp3dec_decode_frame's path when the header matches the decoder's and the next one follows: the frame and the
	// next header are all it reads)
	if (limit <= HDR_SIZE || header[0] != 0xff || !hdr_compare(header, base) || HDR_IS_FREE_FORMAT(base) ||
	    HDR_GET_LAYER(base) != 1)
		return 0;
	const int fs = hdr_frame_bytes(base, free_format_bytes) + hdr_padding(base);
	if (fs <= HDR_SIZE || fs + HDR_SIZE > limit || !hdr_compare(base, base + fs))
		return 0;
	return fs;
}

int mp3_audio_decode_buffer(mp3_audio *m, const uint8_t *base, int *pos, int limit, int16_t *output, int *output_samples,
                            int *sample_rate, int *channels)
{
	mp3dec_frame_info_t info;
	memset(&info, 0, sizeof(info));

	if (!m->found_stream) {
		// Guarantee a specified number of frames are buffered before starting decoding to ensure it's not full of
		// garbage that looks like a valid frame
		int free_format_bytes = 0;
		int frame_bytes = 0;
		const int frame_offset = mp3d_find_frame(base, limit, &free_format_bytes, &frame_bytes);

		if (frame_bytes && frame_offset + frame_bytes <= limit) {
			int i = 0, nmatch = 0;
			for (i = frame_offset, nmatch = 0; nmatch < MAX_FRAME_SYNC_MATCHES; nmatch++) {
				i += hdr_frame_bytes(base + i, frame_bytes) + hdr_padding(base + i);
				if (i + HDR_SIZE > limit || !hdr_compare(base + frame_offset, base + i))
					break;
			}
			m->found_stream = nmatch >= MAX_FRAME_SYNC_MATCHES;
		}

		if (!m->found_stream) {
			*output_samples = 0;
			*sample_rate = 0;
			*channels = 0;
			*pos = 0;
			return 0;
		}
	}

	*output_samples = mp3dec_decode_frame((mp3dec_t *)m, base, limit, output, &info);
	*sample_rate = info.hz;
	*channels = info.channels;
	*pos = info.frame_bytes;

	return *pos > 0 && *output_samples > 0;
}
