/*  The PC Engine video chips: the HuC6270 VDC and the HuC6260 VCE (huc6270.c). Ported from MAME
    src/devices/video/huc6270.cpp and huc6260.cpp (BSD-3-Clause, copyright-holders: Wilbert Pol).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_HUC6270_H
#define RBX_HUC6270_H

#include <stdint.h>

#define PCE_MASTER 21477272
#define PCE_WPF 1365                     // master clocks a line
#define PCE_LPF 263                      // lines a frame
#define PCE_FRAME_MHZ 59826              // set_raw(21.477 MHz, 1365, 64, 1152, 263, 18, 260)
#define PCE_VIS_X0 64
#define PCE_VIS_W 272                    // (1088 master clocks at 4 per pixel: the 5.37 MHz dot clock)
#define PCE_VIS_Y0 18
#define PCE_VIS_H 242
#define PCE_HSYNC_START (PCE_WPF - 237)

// the VRAM's size in words (0x10000 battlera, 0x8000 the PC Engine), the VDC's IRQ line
int pce_video_init(uint32_t vram_words, void (*irq)(int state));
void pce_video_exit(void);
void pce_video_reset(void);   // (huc6270 / huc6260 device_reset; the VRAM and the bitmap cleared)
uint8_t pce_vdc_read(int offset);
void pce_vdc_write(int offset, uint8_t data);
uint8_t pce_vce_read(int offset);
void pce_vce_write(int offset, uint8_t data);
// the VCE's master clocks up to h_end (exclusive; PCE_WPF = the line's end) of the current line
void pce_vce_run(int h_end);
uint16_t *pce_vce_palette(void);                   // (the 512 colours: battlera maps them at 1E1000; reads)
void pce_vce_palette_w(int i, uint16_t v);         // (colour i written straight: battlera's 1E1000)
int pce_vdc_irq_line(void);
void pce_video_copy(uint16_t (*dst)[PCE_VIS_W]);   // the bitmap (9-bit pens | the greyscale bit 0x200)
void pce_video_palette(uint32_t *pal);             // 1024 RGB pens for the bitmap's values
int pce_video_state(void *ctx);                    // the VRAM, the chips, the bitmap
// counts since the last call (a driver's profile): background tile rows fetched, sprite rows added, lines with sprites,
// pixels one at a time (next_pixel), VDC port writes, VRAM words moved by the VRAM DMA
enum { PCE_ST_TILES, PCE_ST_SPRITES, PCE_ST_SPR_LINES, PCE_ST_SLOW_PX, PCE_ST_VDC_W, PCE_ST_DMA, PCE_ST_N };
void pce_video_stats(uint32_t *st);   // (PCE_ST_N values, then cleared)
#endif
