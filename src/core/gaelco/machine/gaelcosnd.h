/*  Gaelco CG-1V / GAE1 sound (7 stereo PCM channels read from the graphics ROMs). Ported from MAME
    src/devices/sound/gaelco.cpp (BSD-3-Clause, copyright-holders: Manuel Abadia).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_GAELCOSND_H
#define RBX_GAELCOSND_H

#include <stdint.h>

#define GAELCOSND_CH 7

typedef struct {
	// state (saved)
	uint16_t regs[0x38];
	uint8_t active[GAELCOSND_CH], loop[GAELCOSND_CH], chunk[GAELCOSND_CH];
	// configuration
	const uint8_t *rom;
	uint32_t rom_size;
	uint32_t banks[4];
} gaelcosnd_t;

void gaelcosnd_init(gaelcosnd_t *s, const uint8_t *rom, uint32_t size, const uint32_t banks[4]);
void gaelcosnd_reset(gaelcosnd_t *s);
uint16_t gaelcosnd_r(gaelcosnd_t *s, int offset);
void gaelcosnd_w(gaelcosnd_t *s, int offset, uint16_t data, uint16_t mask);
void gaelcosnd_sample(gaelcosnd_t *s, int32_t *l, int32_t *r);   // one output sample (clock / 128)

#endif
