/*  MAME sample sets (samples/<set>.zip of WAV files, as MAME's samples_device loads them): the zip looked up next to
    the ROM folders, and a WAV decoded to signed 16-bit mono at a given rate (the first channel, linear interpolation).
    No sample data is shipped; a board without its set stays silent there (as MAME) or synthesises its own.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SAMPLES_H
#define RBX_SAMPLES_H

#include "../zip.h"

#include <stdint.h>

// samples/<name>.zip next to a ROM folder (then inside it); NULL: none
rbx_zip *rbx_samples_open(const char *name);
// a RIFF WAV (PCM 8 / 16 bit) to out_rate; NULL: not one; malloc'd, *len samples
int16_t *rbx_wav_decode(const uint8_t *b, uint32_t n, uint32_t out_rate, uint32_t *len);
// <name>.wav from the zip, decoded; NULL: missing
int16_t *rbx_sample_load(rbx_zip *z, const char *name, uint32_t out_rate, uint32_t *len);
// the sample rate of <name>.wav in the zip (0: missing / not a WAV)
uint32_t rbx_sample_rate(rbx_zip *z, const char *name);

#endif
