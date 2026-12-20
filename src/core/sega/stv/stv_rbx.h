/*  ReBOX side of the ST-V core: the seam between the ReST-V core (Yabause / Kronos based, this folder) and
    ReBOX. The board driver (boards/stv.c) and the frontends see only this header, never the Yabause headers.

    Video: the core always runs VDP1 / VDP2 emulation; each frame's picture is the software renderer's (vidsoft.c,
    stvc_picture) or, on the Vita with the GPU renderer (vita/src/stv, ReST-V's GXM renderer), a GPU output picture:
    that contract is stv_gpu.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef STV_RBX_H
#define STV_RBX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// the set's ROM regions as the ReBOX core loaded them (MAME stv.cpp regions, src/core/sega/gen/stv.inc)
typedef struct {
	const char *set;
	const uint8_t *bios;      // "bios": the SH-2's bytes in order (0x80000)
	uint32_t bios_size;
	uint8_t *cart;            // "cart": the SH-2's bytes in order (0x3000000), used in place (decrypted in place)
	uint32_t cart_size;
	const uint8_t *nv;        // "eeprom" (NULL: none)
	uint32_t nv_size;
	const uint8_t *rax;       // "rax": batmanfr's sound board (NULL: none)
	uint32_t rax_size;
} stvc_roms;

// audio: the SCSP's samples (44100 Hz stereo, signed, may pass 16 bits), on the emulation thread at the end of
// stvc_run_frame (on the Vita the sound thread makes them a frame behind)
typedef void (*stvc_audio_fn)(const int32_t *l, const int32_t *r, unsigned n);

int stvc_supported(const char *set);          // a set of ReST-V's table (stv.c / stv_games.h)
int stvc_buttons(const char *set);            // buttons per player (3, 4 or 6)
int stvc_init(const stvc_roms *roms, stvc_audio_fn audio, int dynarec, char *err, int errlen);   // 0 = ok
void stvc_exit(void);
void stvc_reset(void);
// one frame; inputs as pressed bits: players STV_IN_* (stvio.h: B1 01, B2 02, B3 04, B4 08, DOWN 10, UP 20, RIGHT 40,
// LEFT 80, B5 100, B6 200), system STV_SYS_* (COIN1 01, COIN2 02, TEST 04, SERVICE 08, START1 10, START2 20)
void stvc_run_frame(uint16_t p1, uint16_t p2, uint8_t sys);
// the performance line (switch stv_prof): on, and the driver's wait for the render thread added to it (us)
int stvc_prof_on(void);
int stvc_ahead_on(void);
int stvc_yss_due(void);    // a ReST-V state (stv_loadyss "frame path") is to be loaded before this frame
void stvc_yss_load(void);   // a GPU frame's render may overlap the next frame (off: the data folder's stv_noahead)
void stvc_prof_wait(unsigned us);
// the soft renderer's last picture: w x h pixels, 0x00BBGGRR (R in the low byte); NULL before the first frame
const uint32_t *stvc_picture(int *w, int *h);
unsigned stvc_frames_drawn(void);

// the EEPROM (93C46, 128 bytes) for the NVRAM file
int stvc_eeprom(uint8_t *out128);             // 0 = copied
void stvc_eeprom_set(const uint8_t *in128);   // after stvc_init (a saved NVRAM)

// save states: the core's own format in memory (malloc'd; free it), and back
int stvc_state_save(void **buf, size_t *len);
int stvc_state_load(const void *buf, size_t len);

// the main SH-2's view of memory (cheats)
uint8_t stvc_read8(uint32_t a);
void stvc_write8(uint32_t a, uint8_t v);

// the GPU renderer's frame handoff (stv_gpu.h): the frame just run is posted to the render thread as render sequence k
// (called before rbx_video_frame_done); stvc_frame_gpu(k): that frame is a GPU picture (the CPU side draws nothing)
void stvc_frame_posted(uint64_t k);
int stvc_frame_gpu(uint64_t k);

#ifdef __cplusplus
}
#endif

#endif
