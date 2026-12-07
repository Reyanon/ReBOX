/*  Idle rounds of a 68000 / 68EC020 skipped (hashes unchanged). Written for ReBOX's Incredible Technologies 32-bit
    board, whose games' task scheduler goes round its sleeping tasks (and a task that only yields) between interrupts.
    A round is recorded once, an instruction at a time from a pc where a slice started, with the board's RAM pages
    taken out of the page table so that every access goes through the recorder: the words it touches (as they were),
    the device reads it makes (only those the board calls pure: no side effects, a value only the CPU or the next frame
    changes) and the writes the board calls pure (a watchdog). The round is idle when the CPU gets back to that pc with
    the same registers, status register and words, but for counters: a word only an addq / subq #k,<mem> touches,
    the flags it sets overwritten by the next instruction, not wrapping. Nothing but an interrupt changes what such a
    round reads, so the CPU goes round it until the next interrupt: a later slice that finds the CPU at that pc with
    the same registers and words (device reads read again) skips as many whole rounds as fit before the board's next
    event (the caller's ext: where it may raise an interrupt or end the frame; the CPU's state is seen nowhere in
    between), advances the counters, and runs the rest with Musashi, ending where running every round ends.
    A failed recording at a pc no round starts from waits a number of slices before the next (at most 1023: busy code
    is not recorded slice after slice, an idle loop right after it is found within a few frames); a pc keeps at most
    3 rounds (other pcs' rounds are not pushed out). RBX_IDLE_V1=1: the first policy (16383 slices, any round evicted).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_M68K_IDLE_H
#define RBX_M68K_IDLE_H

#include <stdint.h>

typedef struct m68k_idle m68k_idle_t;

// pure(a, size, write): 1 when a device access (not a mapped page) may be in an idle round
m68k_idle_t *m68k_idle_new(int (*pure)(uint32_t a, int size, int write));
void m68k_idle_free(m68k_idle_t *s);
void m68k_idle_const(m68k_idle_t *s, uint32_t lo, uint32_t hi);   // a range nothing writes (ROM): left mapped
void m68k_idle_clear(m68k_idle_t *s);   // forget the rounds (reset, a state load, a new memory map)
// m68k_execute(budget) for the selected CPU (m68k_bus_cur); when it finds an idle round it may run on up to ext()
// cycles (>= budget) from the slice's start, ext asked then. Returns the cycles run as m68k_execute does
int m68k_idle_execute(m68k_idle_t *s, int budget, int (*ext)(void));
// statistics: the cycles skipped, the recordings made and failed
void m68k_idle_stats(const m68k_idle_t *s, long long *skipped, long long *ran, unsigned *nrec, unsigned *nfail);

#endif
