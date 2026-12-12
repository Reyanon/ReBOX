/*  Sega 315-5124 (Master System VDP), mode 4. Ported from MAME src/devices/video/315_5124.cpp (BSD-3-Clause,
    copyright-holders: Sverre Andreas Lindvik, Wilbert Pol, Charles MacDonald, Enik Land).
    The TMS9918 modes 0-3 draw the backdrop only (the System E games use mode 4).
    The board drives the line timing: smsvdp_line_start at hpos 2 of each of the 262 lines, the interrupt points,
    smsvdp_draw at hpos 63; its VRAM is the board's (16 KB, smsvdp_t.vram).
    With smsvdp_t.md set: the 315-5313's mode 4 (its own line timing, the 315-5246's tile and sprite addressing, no
    sprite zoom, the sprite collision found at the line's start), as MAME's sega315_5313_mode4_device.
    With smsvdp_t.a5246 set: the 315-5246's table addressing (no masks) and its sprite zoom on 8 sprites.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SMS_VDP_H
#define RBX_SMS_VDP_H

#include <stddef.h>
#include <stdint.h>

#define SMSVDP_WIDTH 342
#define SMSVDP_LINES 262
#define SMSVDP_ACTIVE_START 43        // (NTSC 192: 3 + 13 + 27 lines)
#define SMSVDP_VINT_HPOS 24
#define SMSVDP_HINT_HPOS 26
#define SMSVDP_DRAW_HPOS 63

typedef struct {
	uint8_t *vram;                     // (not saved: the board's bank)
	// the 315-5313's mode 4 (sega315_5313_mode4_device: a Mega Drive VDP in SMS mode): set by the board, kept by
	// smsvdp_reset; its control word latch is not saved here (the board saves it)
	uint8_t md, md_latch;
	uint8_t a5246;                     // (set by the board: the 315-5246's addressing and sprite zoom, not saved)
	// ---- state (saved: from reg) ----
	uint8_t reg[16];
	uint8_t cram[32];
	uint8_t status, pending_status, buffer, addrmode, pending_ctrl, line_counter, reg8copy, reg9copy;
	uint16_t addr;
	uint8_t pending_hint, hint_occurred, n_int, display_disabled, vdp_mode;
	uint8_t sprite_count, sprite_height, zoom;
	int16_t sprite_x[8];
	uint16_t sprite_tile[8];
	uint8_t sprite_line[8];
	int32_t pending_sprcol_x;
	int32_t hpos;                      // the board's position in the line (for the flags, vcount)
	int32_t vpos;
} smsvdp_t;
#define SMSVDP_STATE_OFFSET offsetof(smsvdp_t, reg)
#define SMSVDP_STATE_SIZE (sizeof(smsvdp_t) - offsetof(smsvdp_t, reg))

void smsvdp_reset(smsvdp_t *v);
uint8_t smsvdp_data_r(smsvdp_t *v);
void smsvdp_data_w(smsvdp_t *v, uint8_t d);
uint8_t smsvdp_ctrl_r(smsvdp_t *v);
void smsvdp_ctrl_w(smsvdp_t *v, uint8_t d);
uint8_t smsvdp_vcount(smsvdp_t *v);
void smsvdp_line_start(smsvdp_t *v, int vpos);   // process_line_timer (hpos 2)
void smsvdp_vint(smsvdp_t *v);                   // trigger_vint (hpos 24)
void smsvdp_hint(smsvdp_t *v);                   // trigger_hint (hpos 26)
void smsvdp_line_end(smsvdp_t *v);               // eol_flag_check
// draw_scanline (hpos 63) of the current vpos: col[256] = SMS colours (6 bit), y1[256] (MAME m_y1_bitmap); 0 = not shown
int smsvdp_draw(smsvdp_t *v, uint8_t *col, uint8_t *y1);
static inline int smsvdp_int(const smsvdp_t *v) { return v->n_int == 0; }

#endif
