/*  Hitachi HD63484 ACRTC (Advanced CRT Controller). Ported from MAME 0.289 src/devices/video/hd63484.cpp / hd63484.h
    (BSD-3-Clause, copyright-holders: Angelo Salese, Sandro Ronco).
    The drawing commands run at once when their last parameter comes (as MAME's); the frame memory is the board's
    (512 KB: 0x40000 words of the 20-bit word space, the rest unmapped). The screen's geometry (MAME
    recompute_parameters / screen configure) is kept here for the board's timing and drawing.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_HD63484_H
#define RBX_HD63484_H

#include <stddef.h>
#include <stdint.h>

#define HD63484_VRAM_WORDS 0x40000

typedef struct {
	uint8_t ar;
	uint8_t vreg[0x100];
	uint8_t sr;
	uint8_t fifo[16];
	int32_t fifo_ptr;
	uint8_t fifo_r[16];
	int32_t fifo_r_ptr;
	uint16_t cr;
	uint16_t pr[0x100];
	int32_t param_ptr;
	uint32_t rwp[4];
	uint8_t rwp_dn;
	uint32_t org_dpa;
	uint8_t org_dn, org_dpd;
	uint16_t cl0, cl1, ccmp, mask;
	int16_t cpx, cpy;
	uint16_t mwr[4];
	uint8_t mwr_chr[4];
	uint32_t sar[4];
	uint8_t sda[4];
	uint16_t pram[0x10];
	uint8_t dn;
	uint16_t ccr, omr, edg, dcr;
	uint16_t hc, hds, hdw, hws, hww;
	uint16_t sp[3];
	uint8_t hsw;
	uint16_t vc, vws, vww, vds;
	uint8_t vsw;
	uint16_t ppy, pzcy, ppx, pzcx, psx, pex, pzx, psy, pzy, pey;
	uint16_t xmin, ymin, xmax, ymax;
	// the screen as configured (MAME screen().configure): the whole size and the visible area
	int32_t scr_w, scr_h, vis_x0, vis_x1, vis_y0, vis_y1;
	uint8_t state_end;

	// not state: set by the board
	uint16_t *vram;            // HD63484_VRAM_WORDS words
	int external_skew;
	int (*vpos)(void);         // the raster line (RCR)
} hd63484_t;

#define HD63484_STATE_SIZE ((uint32_t)offsetof(hd63484_t, state_end))

// the screen of the board's machine config (size, its visible area all of it): kept until the chip configures it
void hd63484_init(hd63484_t *c, uint16_t *vram, int width, int height);
void hd63484_reset(hd63484_t *c);
uint16_t hd63484_read16(hd63484_t *c, int offset);
void hd63484_write16(hd63484_t *c, int offset, uint16_t data);
uint8_t hd63484_read8(hd63484_t *c, int offset);
void hd63484_write8(hd63484_t *c, int offset, uint8_t data);
int hd63484_bpp(const hd63484_t *c);

// update_screen in two halves: the words each visible line shows (cut to the visible area; the window's words in
// theirs, 0 where no layer is shown), at most max_words a line, written to words[(y - vis_y0) * stride + k]. Returns
// the words of a line (each gives 16 / bpp pixels from vis_x0, the low bits first); lines with no screen are flagged 0
// in shown[] (MAME leaves the bitmap as it was)
int hd63484_capture(const hd63484_t *c, uint16_t *words, int stride, uint8_t *shown);

#endif
