/*  Yamaha YMF292-F SCSP (32 slots, the effect DSP, timers, MIDI). Ported from MAME src/devices/sound/scsp.cpp and
    scspdsp.cpp (BSD-3-Clause, copyright-holders: ElSemi, R. Belmont).
    The time is counted in cycles of the board's 68000 (clock / 2: 256 to a sample).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SCSP_H
#define RBX_SCSP_H

#include <stdint.h>

#define SCSP_SAMPLE_CYCLES 256

typedef struct {
	uint16_t *ram;                          // 512 KB sound RAM as host words
	void (*irq)(int level, int state);      // the 68000's level (0: none) raised or dropped
	void (*midi_out)(uint8_t data);         // a byte leaves the MIDI output (its transmission begins)
	int64_t (*now)(void);                   // the 68000's cycle count
	void (*timer_changed)(void);            // a timer was set: ymf292_next_timer has changed
} scsp_config;

int ymf292_init(const scsp_config *cfg);      // -1: out of memory
void ymf292_exit(void);
uint16_t ymf292_read(uint32_t offset);        // byte offset, even
void ymf292_write(uint32_t offset, uint16_t data, uint16_t mask);
void ymf292_midi_in(uint8_t data);
int64_t ymf292_next_timer(void);              // cycle at which the next timer runs out (INT64_MAX: none)
void ymf292_run_timers(int64_t now);
int ymf292_jit_pending(void);    // (one is waiting for ymf292_jit_install)
void ymf292_jit_install(void);   // on the emulation thread, no render under way: a translated effect program in place
int ymf292_needs_render(uint32_t offset, int write);
void ymf292_render(int16_t *lr, int n);       // n stereo samples
int ymf292_monitor(int n);                    // the monitor (0x408) n samples on, the render left for later; 0: render
int ymf292_state(void *ctx, int load);

#endif
