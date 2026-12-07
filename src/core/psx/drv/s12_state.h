/* ReBOX: from ReSys12 src/s12/s12_state.h; the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */
// ReSys12: save states for System 12 (main CPU/GPU/IO from pcsx_rearmed + board, H8, C352).
// Serialized to memory; the frontend writes/reads the file (fast sceIo on the Vita).
// Call only between frames, with the sound thread idle and no batch in flight (the GPU thread is synced here).
#ifndef S12_STATE_H
#define S12_STATE_H

#include <stddef.h>
#include <stdint.h>

// malloc'd buffer with the state of the running set; NULL on failure
uint8_t *s12_state_save(size_t *size);
// ReBOX (ADR-541): a buffer of this game's state size for a load (its contents are not used: the load fills it),
// without writing a whole state when the size is known (the first time: as s12_state_save)
uint8_t *s12_state_buffer(size_t *size);
// 0 on success; on failure (wrong set / version / size) the machine is left untouched
int s12_state_load(const uint8_t *buf, size_t size);
// ReBOX: another board on the same core (System 11): its blocks after the PS1 part, in order, and the set name written
// in the header (key: what identifies the running game, for the state size cache). Set at each init (statics are
// cleared between games)
typedef struct {
	uint32_t (*size)(void);
	void (*save)(void *dst);
	void (*load)(const void *src);
} S12StateBlock;
void s12_state_board(const char *set, const void *key, const S12StateBlock *blocks, int n);

#endif
