/*  Nintendo RP2C0x PPU (the VS. System's RP2C04 / RC2C05 RGB PPUs and the Vs. SMB bootleg's clone). Ported from
    MAME src/devices/video/ppu2c0x.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria, Brad Oliver, Ernesto Corvi):
    MAME's scanline renderer (a line drawn as the next one starts, its scroll registers as they are then), the
    2C05's register swap and status value, the clone's sprite buffer and limits. The pixels are MAME's pen numbers
    (the colour with the emphasis bits: 0 .. 511; the clone: 0 .. 127).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_PPU2C0X_H
#define RBX_PPU2C0X_H

#include <stddef.h>
#include <stdint.h>

#define PPU_W 256
#define PPU_H 240

typedef struct ppu2c0x_s ppu2c0x_t;
struct ppu2c0x_s {
	// ---- configuration (not saved) ----
	uint8_t *chr[8];              // the pattern tables in 1 KB pages (the board's banks)
	int chr_ram;                  // the pattern tables are RAM (writes go to chr[])
	uint8_t *nt;                  // the name tables (the board's RAM), nt_mask: 0xfff (4 KB) or 0x7ff
	int nt_mask;
	int security;                 // RC2C05: the status value (and $2000 / $2001 swapped); 0 = none
	int clone;                    // the Vs. SMB bootleg's PPU clone
	int lines, vblank_first;      // scanlines a frame, the first of the vblank
	uint16_t *bitmap;             // 256 x 240 pens (the board's)
	int rline;                    // (the line being drawn)
	// optional (PlayChoice-10): the name tables as four 1 KB pages (ntp[0] set: used instead of nt), the CHR pages
	// written as RAM (bit n: chr[n]), MAME's latch callback (the PPU's pattern fetches and $2007 accesses) and its
	// scanline callback (at each scanline's end, before it is drawn)
	uint8_t *ntp[4];
	uint8_t chr_wmask;
	void (*latch)(void *ctx, uint32_t a);
	void (*scanline_cb)(void *ctx, int scanline, int vblank, int blanked);
	void *cb_ctx;
	// ---- state (saved: from regs) ----
	uint8_t regs[8];
	int32_t scanline;
	int32_t refresh_data, refresh_latch;
	uint8_t x_fine, toggle, data_latch, buffered_data, back_color, tile_page_hi, sprite_page_hi, pad;
	int32_t add;
	uint32_t videomem_addr;
	uint8_t palette_ram[32];
	uint8_t spriteram[256];
	uint8_t spritebuf[256];       // (clone)
	int32_t nmi_due;              // the NMI after the vblank starts (CPU clocks left, -1 = none)
};
#define PPU_STATE_OFFSET offsetof(ppu2c0x_t, regs)
#define PPU_STATE_SIZE (sizeof(ppu2c0x_t) - offsetof(ppu2c0x_t, regs))

void ppu_reset(ppu2c0x_t *p);
uint8_t ppu_read(ppu2c0x_t *p, int offset);
void ppu_write(ppu2c0x_t *p, int offset, uint8_t data);
// scanline_tick: the end of the current scanline (drawn when render), then the next; returns 1 when the NMI is to follow (the
// board pulses it 4 CPU clocks later)
int ppu_scanline_tick(ppu2c0x_t *p, int render);
// update_scanline of that line (the render half of ppu_scanline_tick, for a board that draws elsewhere: the board
// calls ppu_scanline_tick(p, 0) after queuing it, with the line number from before)
void ppu_render_line(ppu2c0x_t *p, int scanline);
uint8_t ppu_readbyte(ppu2c0x_t *p, uint32_t a);

#endif
