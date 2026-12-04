/*  Nichibutsu NB1412M2 (data decrypter + timer). Ported from MAME src/mame/nichibutsu/nb1412m2.cpp (LGPL-2.1+,
    copyright-holders: Angelo Salese; used here under the GPL as the LGPL allows).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "nb1412m2.h"

#include <string.h>

void nb1412m2_reset(nb1412m2_t *s)
{
	memset(s, 0, sizeof(*s));
	s->command = 0xff;
	s->const90 = 0x18;     // (fixes the coin sample if inserted at the first title screen)
	s->timer_rate = 2;     // dac_timer_w(0xd0)
}

static uint8_t rom_at(const uint8_t *rom, uint32_t size, uint32_t a) { return rom && size ? rom[a % size] : 0; }

// the register space (nb1412m2_map); unmapped registers read 0
uint8_t nb1412m2_data_r(nb1412m2_t *s, const uint8_t *rom, uint32_t rom_size)
{
	switch (s->command) {
	case 0x37: {   // rom_decrypt_r: the adjust entry and the value needed always sum to 0x143
		const uint8_t prot_adj = (uint8_t)(0x43 - rom_at(rom, rom_size, s->adj_address));
		return (uint8_t)(rom_at(rom, rom_size, s->rom_address & 0x1fff) - prot_adj);
	}
	case 0x41: return s->timer_reg ? 1 : 0;
	case 0x90: return s->const90;
	case 0x92: return s->r92;
	case 0x94: return s->r94;
	case 0xa0: case 0xa1: case 0xa2: case 0xa3: return s->ra[s->command - 0xa0];
	default: return 0;
	}
}

void nb1412m2_data_w(nb1412m2_t *s, uint8_t data)
{
	switch (s->command) {
	case 0x32: s->rom_op = data; break;   // (2: DAC playback, not connected here)
	case 0x33: s->rom_address = (uint16_t)((s->rom_address & 0x00ff) | data << 8); break;
	case 0x34: s->rom_address = (uint16_t)((s->rom_address & 0xff00) | data); break;
	case 0x35: s->adj_address = (uint16_t)((s->adj_address & 0x00ff) | data << 8); break;
	case 0x36: s->adj_address = (uint16_t)((s->adj_address & 0xff00) | data); break;
	case 0x40:   // timer_w: a one-shot at clock / (256 * 35) * rate
		s->timer_on = 1;
		s->timer_left = (uint32_t)(256 * 35 / s->timer_rate);
		break;
	case 0x41: s->timer_reg = 0; s->timer_on = 0; break;   // timer_ack_w
	case 0x18: s->timer_rate = (uint8_t)(((data & 0x30) >> 4) + 1); break;   // dac_timer_w
	case 0x51: s->dac_start_address = (uint16_t)((s->dac_start_address & 0x00ff) | data << 8); break;
	case 0x52: s->dac_start_address = (uint16_t)((s->dac_start_address & 0xff00) | data); break;
	case 0x90: s->const90 = data; break;
	case 0x92: s->r92 = data; break;
	case 0x94: s->r94 = data; break;
	case 0xa0: case 0xa1: case 0xa2: case 0xa3: s->ra[s->command - 0xa0] = data; break;
	default: break;
	}
}

void nb1412m2_advance(nb1412m2_t *s, uint32_t clocks)
{
	if (!s->timer_on)
		return;
	if (clocks >= s->timer_left) {
		s->timer_on = 0;
		s->timer_reg = 1;
	} else
		s->timer_left -= clocks;
}
