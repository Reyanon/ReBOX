/*  The Donkey Kong / Radar Scope / Donkey Kong Jr. sound boards' analog part: the discrete netlists of MAME 0.289
    src/mame/nintendo/dkong_a.cpp (BSD-3-Clause, copyright-holders: Couriersud) written out in C with the discrete nodes
    they use (src/devices/sound/disc_wav.hxx, disc_flt.hxx, disc_mth.hxx, disc_dev.hxx, disc_inp.hxx; BSD-3-Clause,
    copyright-holders: K.Wilkins, Derrick Renaud, Couriersud): the DAC's decay and Sallen-Key filter, the effects
    (Donkey Kong: walk, jump, stomp; Radar Scope: its five sounds; Jr.: walk, jump, climb, fall) and the amplifier's
    filters. One step per 48 kHz sample, as MAME's discrete device at its default sample rate.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_DKONG_SND_H
#define RBX_DKONG_SND_H

#include <stddef.h>
#include <stdint.h>

enum { DKS_DKONG, DKS_RADARSCP, DKS_DKONGJR };
// the inputs, as the latch bit is written (DISCRETE_INPUT_NOT / _LOGIC applied inside)
enum { DKS_S0, DKS_S1, DKS_S2, DKS_S6, DKS_S7, DKS_S9, DKS_DISCH, DKS_NIN };

#define DKS_RATE 48000

typedef struct {
	// ---- state (saved) ----
	double in[DKS_NIN];           // the input nodes' outputs
	double dac;
	double st[128];               // the nodes' state (capacitors, oscillators, filters, outputs)
	uint32_t lfsr;
	int32_t ist[24];              // the nodes' integer state (flip-flops, counters)
	// ---- configuration ----
	int type;
	double vr2;                   // the DAC volume adjuster (0 .. 1)
} dksnd_t;

#define DKSND_STATE_SIZE offsetof(dksnd_t, type)

void dksnd_init(dksnd_t *s, int type, double vr2);
void dksnd_reset(dksnd_t *s);
void dksnd_input(dksnd_t *s, int input, int bit);
static inline void dksnd_dac(dksnd_t *s, uint8_t v) { s->dac = v; }
// one sample at DKS_RATE: the netlist's output with its gain and the route's, 16-bit range
int32_t dksnd_step(dksnd_t *s);

#endif
