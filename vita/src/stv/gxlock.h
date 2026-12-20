// One GXM context (vita2d's) for vita2d and the ST-V GPU renderer.
// This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_STV_GXLOCK_H
#define RBX_STV_GXLOCK_H

// GXM allows one scene at a time on a context and its calls are not thread-safe. vita2d's scenes (start_drawing ..
// end_drawing, on the emulation or the present thread) and the renderer's offscreen scenes (its prep worker or the
// emulation thread) take this lock. Recursive (the same thread may take it again). The vita2d side is taken by the
// linker wraps in gxlock.c (-Wl,--wrap=vita2d_start_drawing ...), so main.c / present.c / menu.c stay as they are.
void rbx_gxm_lock(void);
void rbx_gxm_unlock(void);
// diag: the time vita2d's scenes waited for the renderer (us, cumulative)
unsigned rbx_gxm_wait_us(void);

#endif
