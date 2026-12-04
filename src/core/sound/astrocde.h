/*  Astrocade custom 'IO' chip sound generator, ported to C from MAME src/devices/sound/astrocde.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles, Frank Palazzolo). One output sample per clock (the chip's clock is
    the Z80's on the Bally Astrocade boards); the driver handles the chip's I/O side (SI / SO strobes, pots).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ASTROCDE_SND_H
#define RBX_ASTROCDE_SND_H
#include <stdint.h>

typedef struct {
	uint8_t reg[8];
	uint8_t master_count, noise_clock, a_count, a_state, b_count, b_state, c_count, c_state;
	uint16_t vibrato_clock, noise_state;
} astrocade_snd_t;

void astrocade_snd_reset(astrocade_snd_t *c);
// a register write (MAME astrocade_io_device::write: offset with the port's upper address byte); the caller brings
// the chip up to the write's time first
void astrocade_snd_write(astrocade_snd_t *c, uint16_t offset, uint8_t data);
// runs n clocks; the sum of the output levels (0 .. 60 a clock: MAME's sample is level / 60)
uint32_t astrocade_snd_run(astrocade_snd_t *c, uint32_t n);

#endif
