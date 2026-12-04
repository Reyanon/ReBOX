/*  Astrocade custom 'IO' chip sound generator, ported to C from MAME src/devices/sound/astrocde.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles, Frank Palazzolo; based on original work by Frank Palazzolo).

    Register 0: master oscillator frequency; 1-3: tone A, B, C frequency; 4: vibrato speed (D7-D6) and depth (D5-D0);
    5: noise AM enable (D5), mux source (D4: 0 vibrato, 1 noise), tone C volume (D3-D0); 6: tone B (D7-D4) and A
    (D3-D0) volume; 7: noise volume.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "astrocde.h"
#include <string.h>

static uint8_t s_bitswap[256];
static int s_init;

void astrocade_snd_reset(astrocade_snd_t *c)
{
	if (!s_init) {   // (the noise's bit reversal, bitswap<8>(i, 0,1,2,3,4,5,6,7))
		for (int i = 0; i < 256; i++) {
			uint8_t r = 0;
			for (int b = 0; b < 8; b++)
				r |= (uint8_t)(((i >> b) & 1) << (7 - b));
			s_bitswap[i] = r;
		}
		s_init = 1;
	}
	memset(c, 0, sizeof(*c));
}

void astrocade_snd_write(astrocade_snd_t *c, uint16_t offset, uint8_t data)
{
	if (offset & 8)
		offset = (uint16_t)((offset >> 8) & 7);
	else
		offset &= 7;
	c->reg[offset & 7] = data;
}

uint32_t astrocade_snd_run(astrocade_snd_t *c, uint32_t n)
{
	uint8_t master_count = c->master_count, noise_clock = c->noise_clock;
	uint16_t noise_state = c->noise_state;
	uint32_t sum = 0;
	while (n) {
		// the clocks until the next master oscillator reset or the next noise boundary
		uint32_t todo = 256u - master_count;
		if (todo > 64u - noise_clock)
			todo = 64u - noise_clock;
		if (todo > n)
			todo = n;
		uint32_t cur = 0;
		if (c->a_state)
			cur += c->reg[6] & 0x0f;
		if (c->b_state)
			cur += c->reg[6] >> 4;
		if (c->c_state)
			cur += c->reg[5] & 0x0f;
		if ((c->reg[5] & 0x20) && (noise_state & 0x4000))   // (the noise, by the top bit of the LFSR)
			cur += c->reg[7] >> 4;
		sum += cur * todo;
		n -= todo;
		// the noise: a 2-bit counter clocks a 4-bit counter which clocks the 15-bit LFSR
		noise_clock = (uint8_t)(noise_clock + todo);
		if (noise_clock >= 64) {
			noise_state = (uint16_t)((noise_state << 1) | (~((noise_state >> 14) ^ (noise_state >> 13)) & 1));
			noise_clock -= 64;
			c->vibrato_clock++;   // (the 13-bit vibrato clock: the same clock)
		}
		// the master oscillator: an 8-bit up counter
		master_count = (uint8_t)(master_count + todo);
		if (master_count == 0) {
			master_count = (uint8_t)~c->reg[0];   // (negative logic)
			if ((c->reg[5] & 0x10) == 0) {        // mux 0: the vibrato
				if (!((c->vibrato_clock >> (c->reg[4] >> 6)) & 0x0200))
					master_count = (uint8_t)(master_count + (c->reg[4] & 0x3f));
			} else                                // mux 1: the noise
				master_count = (uint8_t)(master_count + (s_bitswap[(noise_state >> 7) & 0xff] & c->reg[7]));
			if (++c->a_count == 0) {
				c->a_state ^= 1;
				c->a_count = (uint8_t)~c->reg[1];
			}
			if (++c->b_count == 0) {
				c->b_state ^= 1;
				c->b_count = (uint8_t)~c->reg[2];
			}
			if (++c->c_count == 0) {
				c->c_state ^= 1;
				c->c_count = (uint8_t)~c->reg[3];
			}
		}
	}
	c->master_count = master_count;
	c->noise_clock = noise_clock;
	c->noise_state = noise_state;
	return sum;
}
