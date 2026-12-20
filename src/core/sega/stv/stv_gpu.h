/*  The ST-V core's side of the GPU renderer contract (vita/src/stv/rbx_stv_gpu.h section 2): the frame
    handoff between the core, the Vita GPU renderer and the frontend. Implemented in stv_rbx.c; C, no Vita types.
    The renderer itself reaches the core through ReST-V's own interface kept as it is (rstv_capture.h, rstv_vdp1rec.h,
    vidsoft.c's rstv_* capture additions, the VRAM write stamps, VIDSoft's function pointers).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef STV_GPU_H
#define STV_GPU_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// renderer -> core, at VBlank-in on the emulation thread: the frame ending now is the GPU's, output picture `slot`
void rbx_stv_gpu_frame(int slot, int w, int h);
// frontend -> core: render sequence k is a GPU picture (its slot, *w / *h) or -1 (the core drew it into the CPU
// texture). Any thread; the last 16 frames are kept
int rbx_stv_frame_slot(uint64_t k, int *w, int *h);
// frontend -> core: the GPU renderer is there (1) or not (0: software, the PC harness)
void rbx_stv_set_gpu(int on);
// core -> renderer hooks (NULL members skipped)
typedef struct rbx_stv_renderer {
	void (*state_loaded)(void);   // after a state load
	void (*reset)(void);          // after a board reset
} rbx_stv_renderer;
void rbx_stv_set_renderer(const rbx_stv_renderer *r);

#ifdef __cplusplus
}
#endif

#endif
