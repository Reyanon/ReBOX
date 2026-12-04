/*  Nichibutsu NB1414M4 "text MCU" simulation. Ported from MAME src/mame/nichibutsu/nb1414m4.cpp (LGPL-2.1+,
    copyright-holders: Angelo Salese; used here under the GPL as the LGPL allows).
    Used by armedf.c (Terra Force, Kozure Ookami, Crazy Climber 2, Legion) and galivan.c (Ninja Emaki, Youma Ninpou Chou).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_NB1414M4_H
#define RBX_NB1414M4_H

#include <stdint.h>

typedef struct {
	uint16_t prev_cmd;      // m_previous_0200_command
	uint32_t prev_frame;    // m_previous_0200_command_frame
	uint8_t in_game;        // m_in_game
} nb1414m4_t;

void nb1414m4_reset(nb1414m4_t *s);
// exec: the command (vram[0] << 8 | vram[1]) on the text RAM (vmask: its size - 1), with the chip's ROM; frame: the
// screen's frame number; the latched fg scroll goes to scrollx / scrolly
void nb1414m4_exec(nb1414m4_t *s, uint16_t cmd, uint8_t *vram, uint32_t vmask, const uint8_t *rom, uint32_t rom_size,
                   uint32_t frame, uint16_t *scrollx, uint16_t *scrolly);

#endif
