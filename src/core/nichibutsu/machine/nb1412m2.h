/*  Nichibutsu NB1412M2 (data decrypter + timer). Ported from MAME src/mame/nichibutsu/nb1412m2.cpp (LGPL-2.1+,
    copyright-holders: Angelo Salese; used here under the GPL as the LGPL allows).
    The protection reads of Soldier Girl Amazon / Kid no Hore Hore (terracre.c) and Ufo Robo Dangar (galivan.c), and
    Mighty Guy's sounds (cop01.c: the timer and the DAC playback, nb1412m2_dac_advance; the other boards leave its DAC
    unconnected and do not call it).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_NB1412M2_H
#define RBX_NB1412M2_H

#include <stdint.h>

typedef struct {
	uint8_t command, rom_op, const90, timer_rate, timer_reg, timer_on;
	uint8_t r92, r94, ra[4];
	uint16_t rom_address, adj_address, dac_start_address;
	uint32_t timer_left;   // the main timer: chip clocks to its tick
	uint8_t dac_playback, dac_out;
	uint16_t dac_current;
	uint32_t dac_period, dac_left;   // the DAC timer (from the playback's start): chip clocks a sample, to the next
} nb1412m2_t;

void nb1412m2_reset(nb1412m2_t *s);
uint8_t nb1412m2_data_r(nb1412m2_t *s, const uint8_t *rom, uint32_t rom_size);
void nb1412m2_data_w(nb1412m2_t *s, uint8_t data);
static inline void nb1412m2_command_w(nb1412m2_t *s, uint8_t data) { s->command = data; }
void nb1412m2_advance(nb1412m2_t *s, uint32_t clocks);   // time in chip clocks (the timer)
// the DAC playback over that many chip clocks (update_dac); the last value written stays in s->dac_out
void nb1412m2_dac_advance(nb1412m2_t *s, const uint8_t *rom, uint32_t rom_size, uint32_t clocks);

#endif
