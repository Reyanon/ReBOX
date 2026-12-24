// The Sega Model 2 GPU renderer (sceGxm on vita2d's context): draws what src/core/sega/video/model2_gpu.h hands over.
// Its own small backend: the ST-V renderer's (vita/src/stv/) stays as it is and is not started for these boards.
// This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_M2GPU_H
#define RBX_M2GPU_H

int rbx_m2gpu_game(const char *board);   // 1: a board it draws
int rbx_m2gpu_on(void);                  // it draws the running game
int rbx_m2gpu_start(void);               // after the core's init; 0: on, negative: the CPU draws
void rbx_m2gpu_end(void);                // the render thread stopped, before the video and the core go

#endif
