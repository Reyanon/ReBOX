/*  Namco System 11 board on the ReSys12 PS1 core (ADR-412): the main CPU's bus (ROM8 / ROM8(64) bank switching, the
    shared RAM, the AT28C16, the keycus protection, Point Blank 2's gun board), the C76 sound CPU (Mitsubishi M37702,
    src/core/cpu/m37710) with its C352 (the System 12 batches, s12_sound.c: the same 88.2 kHz chip).
    From MAME 0.289 src/mame/namco/namcos11.cpp (BSD-3-Clause, copyright-holders: smf, Ryan Holtz, R. Belmont) and
    src/mame/namco/ns11prot.cpp (BSD-3-Clause, copyright-holders: smf).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_NAMCO_S11_H
#define RBX_NAMCO_S11_H

#include <stdint.h>
#include "s12_sound.h"
#include "s12_bus.h"

// the main CPU's memory map (MAME namcos11_state address maps)
enum { S11_MAP_PLAIN, S11_MAP_ROM8, S11_MAP_ROM8_64, S11_MAP_PTBLANK2UA };
// the keycus (MAME ns11prot.cpp devices)
enum { S11_KEY_C406, S11_KEY_C409, S11_KEY_C410, S11_KEY_C411, S11_KEY_C430, S11_KEY_C431, S11_KEY_C432, S11_KEY_C442,
       S11_KEY_C443 };

typedef struct {
	const char *set;
	int map, keycus;
	const uint8_t *main;   uint32_t main_size;     // "maincpu:rom" (the program flash at 0x1fc00000)
	const uint8_t *bank;   uint32_t bank_size;     // "bankedroms" (NULL: none)
	const uint8_t *c76;    uint32_t c76_size;      // "c76" (the sound program, 0x80000)
	const uint8_t *c352;   uint32_t c352_size;     // "c352"
	const uint8_t *bios;                           // "mcu" (the C76's internal ROM, 16 KB)
	int port[4];           // the C76's ports at 0x1000 / 2 / 4 / 6: PLAYER4, SWITCH, PLAYER1, PLAYER2 (-1: none)
	int adc[8];            // ADC0..ADC7 (-1: none)
} S11Config;

// the EEPROM, the guns (the driver): in the board
extern uint8_t *s11_eeprom;    // 0x800 bytes
extern int *s11_eeprom_dirty;
// P1 X, P1 Y, P2 X, P2 Y as the gun board reads them (Point Blank 2)
void s11_set_gun(int i, uint16_t v);

// the board for a set (before psxInit): -1 out of memory
int s11_attach(const S11Config *cfg);
void s11_detach(void);
extern const psx_board_t s11_board;
// the frame's end for the sound: the C76 caught up, the frame's C352 batch (s12_sound.h)
S12SoundBatch *s11_sound_frame(const S12SoundBatch *prev);

#endif
