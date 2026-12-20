// One GXM context (vita2d's) for vita2d and the ST-V GPU renderer: a recursive lock, taken around vita2d's
// scenes and GPU waits through linker wraps (vita/CMakeLists.txt, only with RBX_STV_GPU).
// This file is part of ReBOX. GPL-2.0-or-later.
#include "stv/gxlock.h"

#include <psp2/kernel/threadmgr.h>
#include <vita2d.h>

static volatile int s_lock;          // 0 free, 1 held
static volatile SceUID s_owner = -1;
static int s_depth;                  // (only the owner reads or writes it)
static volatile unsigned s_wait_us;

void rbx_gxm_lock(void)
{
	const SceUID me = sceKernelGetThreadId();
	if (s_owner == me) {
		s_depth++;
		return;
	}
	int n = 0;
	while (__sync_lock_test_and_set(&s_lock, 1)) {
		// (a short spin, then asleep: the holder may be a lower thread on this core)
		if (++n > 64) {
			sceKernelDelayThread(20);
			s_wait_us += 20;
		}
	}
	s_owner = me;
	s_depth = 1;
}

void rbx_gxm_unlock(void)
{
	if (--s_depth > 0)
		return;
	s_owner = -1;
	__sync_lock_release(&s_lock);
}

unsigned rbx_gxm_wait_us(void) { return s_wait_us; }

// ---- vita2d wraps (-Wl,--wrap=...) ----
// the scene: the lock from vita2d_start_drawing to vita2d_end_drawing (the same thread calls both)
void __real_vita2d_start_drawing(void);
void __real_vita2d_start_drawing_advanced(vita2d_texture *target, unsigned int flags);
void __real_vita2d_end_drawing(void);
void __real_vita2d_wait_rendering_done(void);
int __real_vita2d_common_dialog_update(void);

void __wrap_vita2d_start_drawing(void)
{
	rbx_gxm_lock();
	__real_vita2d_start_drawing();
}

void __wrap_vita2d_start_drawing_advanced(vita2d_texture *target, unsigned int flags)
{
	rbx_gxm_lock();
	__real_vita2d_start_drawing_advanced(target, flags);
}

void __wrap_vita2d_end_drawing(void)
{
	__real_vita2d_end_drawing();
	rbx_gxm_unlock();
}

// sceGxmFinish on the shared context
void __wrap_vita2d_wait_rendering_done(void)
{
	rbx_gxm_lock();
	__real_vita2d_wait_rendering_done();
	rbx_gxm_unlock();
}

int __wrap_vita2d_common_dialog_update(void)
{
	rbx_gxm_lock();
	const int r = __real_vita2d_common_dialog_update();
	rbx_gxm_unlock();
	return r;
}
