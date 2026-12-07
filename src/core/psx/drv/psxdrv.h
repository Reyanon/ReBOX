/*  The driver frame of the Namco PS1-based boards on the ReSys12 core (System 12, System 11; ADR-404, ADR-412): the
    PS1 core's start and stop, the GPU's displayed VRAM to rbx_video (snapshots at the flips, the conversion on the
    render thread), the C352 batches to rbx_audio (rendered on the aux worker one frame behind), the EEPROM in
    <set>.nv, the save states, the Vita's VM domain hand-over (ADR-407), the GPU thread's field rendering and the
    render thread's place (ADR-409). Moved out of namcos12.c; the board drivers keep their ROM regions, inputs and
    board hardware.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_NAMCO_PSXDRV_H
#define RBX_NAMCO_PSXDRV_H

#include <stdint.h>
#include "../../rbx.h"
#include "s12_sound.h"
#include "s12_bus.h"

typedef struct {
	const char *name;                  // log prefix ("namcos12": also the RBX_S12_HASH line's)
	const psx_board_t *bus;            // the board as the core reaches it (psx_board)
	int cycle_mult, cycle_mult_dynarec; // Config.cycle_multiplier (interpreter / ari64)
	void (*inputs)(void);              // the frame's inputs into the board (before the frame runs)
	S12SoundBatch *(*sound_frame)(const S12SoundBatch *prev); // the frame's C352 batch (prev: the one before, rendered)
	void (*core_down)(void);           // after the core's shutdown (may be NULL)
	uint8_t *nv;                       // EEPROM (AT28C16) saved in <set>.nv
	uint32_t nv_size;
	int *nv_dirty;
	const char *desc;                  // the init log line's board detail (protection)
	// (System 10) the PS1 SPU's samples instead of the C352 batches: the frame's stereo pairs (sound_frame NULL), at
	// audio_rate Hz (0: the C352's 88.2 kHz)
	int (*sound_direct)(const int16_t **pcm);
	uint32_t audio_rate;
} psxdrv_board;

// first part of an init: the snapshots, the sound buffer, rbx_video (640x480, 32768 colours) and rbx_audio (stereo
// 88.2 kHz). -1: failed (psxdrv_exit done)
int psxdrv_alloc(const rbx_game *g, const psxdrv_board *b);
// the EEPROM from <set>.nv (into b->nv), after the board filled its default
void psxdrv_nv_load(void);
// second part: the PS1 core (recompiler or interpreter, the GPU thread on the Vita), psxReset, the sound worker.
// c352: the wave ROM (RBX_S12_C352CMP). -1: failed (psxdrv_exit done)
int psxdrv_start(const uint8_t *c352, uint32_t c352_size);
void psxdrv_exit(void);
void psxdrv_reset(void);
void psxdrv_frame(void);
// ReBOX (ADR-541): the board's part of a spike line (RBX_S12_SPIKE): its text for the frame into buf (NULL: none)
extern void (*psxdrv_spike_board)(char *buf, int size);
// the spike line's threshold in ms (-1: off), for the board's own per-frame counters
int psxdrv_spike_on(void);
int psxdrv_save(void *ctx);
int psxdrv_load(void *ctx);
void psxdrv_render(void);
// the frontend's light gun aim (rbx_gun_frac, ADR-425) of a player (1, 2) as fractions of MAME's raster, which the
// boards' gun ranges cover (ReSys12 set_gun: x through rs12_gpu_gun_x, the picture shown inside the raster); off the
// screen 0, 0 (the ranges' minimum). 0 = not aimed (the board moves its gun by rbx_analog as before)
int psxdrv_gun(int player, float *fx, float *fy);

#endif
