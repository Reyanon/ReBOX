#ifndef RBX_FRONTEND_AUDIO_H
#define RBX_FRONTEND_AUDIO_H

#include <stdint.h>

// SceAudio output (docs/RULES.md ch. 3)
// The emu thread pushes samples into the ring buffer each frame; the top-priority output thread
// feeds sceAudioOutOutput in 256-sample blocks. On push, resample by up to ±0.5% based on fill (DRC).

#define RBX_AUDIO_RATE 48000

int rbx_audio_init(void);
void rbx_audio_fini(void);     // game end (the output port stays open)
void rbx_audio_shutdown(void); // app exit: thread and port released
// (ADR-460) the gap fill of ADR-265 for this game (Cave boards only; others play silence when the ring runs dry).
// Call after rbx_audio_init
void rbx_audio_set_gap(int on);

// Interleaved stereo INT16, frames = sample pairs. Excess is dropped when full
void rbx_audio_push(const int16_t *samples, int frames);
// (ADR-180) 1 = the resampling and the gain as before ADR-180 (scalar loop, a pair at a time): the data folder's "feaudold"
void rbx_audio_set_old(int old);
// Options > Sound: normalize = the level-following gain (else a fixed one), volume in percent (0..200, 100 = as before)
void rbx_audio_set_level(int normalize, int volume);
// (ADR-195) frames the picture is shown later than without the frame buffer (0 or 1): the ring's target fill grows by
// as many frames of sound
void rbx_audio_set_extra_frames(int frames);

typedef struct {
	uint32_t underruns;  // times silence was output for lack of samples
	uint32_t overflows;  // times samples were dropped on a full ring
	int fill;            // current ring fill (sample pairs)
	int drc_ppm;         // current rate adjustment (ppm, + = fewer output samples)
} rbx_audio_stats;

void rbx_audio_get_stats(rbx_audio_stats *out);

#ifdef RBX_AUDIO_DUMP
// Diag: buffer the first RBX_AUDIO_DUMP_FRAMES in memory, then write them to a file at once.
// slot 0 = sound thread output (pre-DRC), 1 = what went to the device (post-DRC/ring)
void rbx_audio_dump(const char *path, int slot, const int16_t *samples, int frames);
#endif

#endif
