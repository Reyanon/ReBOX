/*  ReBOX: the PS1 SPU (pcsx_rearmed's dfsound plugin, plugins/dfsound) on the core for the boards that have one
    (Namco System 10, ADR-415). System 12 and System 11 keep the silent stubs (their sound is the C352).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_PSX_SPU_H
#define RBX_PSX_SPU_H

#include <stdint.h>

#define PSX_SPU_RATE 44100

// the SPU in place of the stubs (SPUinit, SPUopen, the IRQ and update callbacks, the core's SPU_* pointers), before
// psxReset. interp: dfsound's interpolation (0 none, 1 simple, 2 gaussian, 3 cubic). -1: out of memory
int psx_spu_start(int interp);
// the SPU's output volume after psx_spu_start (1024 = 1.0; System 10: 768, MAME's 0.75 route)
void psx_spu_volume(int v);
// back to the stubs (after psxShutdown)
void psx_spu_stop(void);
// the stereo pairs the SPU fed at the VBLANKs since the last call (the buffer is the SPU's until the next frame)
int psx_spu_take(const int16_t **pcm);
// profile (set psx_spu_prof before psx_spu_start): the time in the SPU's functions, the SPUasync calls
extern int psx_spu_prof;
extern uint64_t psx_spu_prof_ns;
extern uint32_t psx_spu_prof_n;
// save states: the SPU's freeze block (registers, its 512 KB RAM, the channels)
uint32_t psx_spu_state_size(void);
void psx_spu_state_save(void *dst);
void psx_spu_state_load(const void *src);

#endif
