/*  The Crazy Climber sample player: 8 KB of 4-bit samples, a start and a loop address from the AY-3-8910's ports, a
    rate and a volume latch, played through a 4-bit DAC (MAME src/mame/shared/cclimber_a.cpp, BSD-3-Clause,
    copyright-holders: Nicola Salmoria, hap). Used by the Crazy Climber boards and the Galaxian-based Crazy Kong bootlegs.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_CCLIMBER_SND_H
#define RBX_CCLIMBER_SND_H

#include <stdint.h>

typedef struct {
	uint8_t rate, trig, vol, start, loop;
	uint32_t addr, cnt;   // (the address and the clock count to the next tick)
	uint8_t dac;
} cc_snd_t;

static inline void cc_snd_start_w(cc_snd_t *c, uint8_t v) { c->start = v; }   // (AY port A)
static inline void cc_snd_loop_w(cc_snd_t *c, uint8_t v) { c->loop = v; }     // (AY port B)
static inline void cc_snd_rate_w(cc_snd_t *c, uint8_t v) { c->rate = v; }
static inline void cc_snd_volume_w(cc_snd_t *c, uint8_t v) { c->vol = v & 0x1f; }

static inline void cc_snd_trigger(cc_snd_t *c, int state)   // (start playing on the rising edge)
{
	if (state && !c->trig)
		c->addr = (uint32_t)c->start * 64;
	c->trig = state != 0;
}

static inline void cc_snd_tick(cc_snd_t *c, const uint8_t *rom)   // (sample_tick; rom NULL: none)
{
	const uint8_t data = rom ? rom[(c->addr >> 1) & 0x1fff] : 0x70;
	c->dac = (c->addr & 1) ? (data & 0x0f) : (data >> 4);
	if (c->trig)
		c->addr++;
	if (data == 0x70)   // (the end marker: from the loop point)
		c->addr = (uint32_t)c->loop * 64;
}

// n clocks of the sample clock (the board's clock / its divider): a tick every 256 - rate
static inline void cc_snd_run(cc_snd_t *c, const uint8_t *rom, uint32_t n)
{
	for (; n > 0; n--)
		if (++c->cnt >= (uint32_t)(256 - c->rate)) {
			c->cnt = 0;
			cc_snd_tick(c, rom);
		}
}

// the output: the DAC (4 bits at 0.5) through the volume (0-31)
static inline int32_t cc_snd_out(const cc_snd_t *c) { return (int32_t)c->dac * (int32_t)c->vol * (32767 / 2 / 15 / 31); }

#endif
