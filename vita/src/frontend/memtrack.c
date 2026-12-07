/*  Leak finder for the Vita (cmake -DRBX_MEMTRACK=ON, a log build): malloc / calloc / realloc / memalign / free
    wrapped (-Wl,--wrap), every block remembers its caller and the game it was made in. rbx_memtrack_begin() starts a
    game, rbx_memtrack_report() logs that game's blocks still alive, by caller (addr2line -e build-vita-mt/ReBOX).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifdef RBX_MEMTRACK
#include <stdint.h>
#include <stddef.h>
#include <psp2/kernel/threadmgr.h>
#include "platform/log.h"

void *__real_malloc(size_t);
void *__real_calloc(size_t, size_t);
void *__real_realloc(void *, size_t);
void *__real_memalign(size_t, size_t);
void __real_free(void *);

#define SLOTS (1u << 18)
typedef struct { void *p; uint32_t n; void *caller; int gen; } blk;
static blk s_tab[SLOTS];
static int s_gen;
// (a kernel mutex, not a spin: a thread spinning above the holder's priority on its core never lets it go)
static SceUID s_mtx = -1;
static volatile int s_mtx_init;
static void lock(void)
{
	if (s_mtx < 0) {
		if (!__atomic_exchange_n(&s_mtx_init, 1, __ATOMIC_ACQUIRE))
			s_mtx = sceKernelCreateMutex("rbx_memtrack", 0, 0, NULL);
		else
			while (s_mtx < 0)
				sceKernelDelayThread(100);
	}
	sceKernelLockMutex(s_mtx, 1, NULL);
}
static void unlock(void) { sceKernelUnlockMutex(s_mtx, 1); }
static uint32_t hsh(void *p) { return (uint32_t)(((uintptr_t)p >> 3) * 2654435761u) & (SLOTS - 1); }

static void add(void *p, size_t n, void *caller)
{
	if (!p)
		return;
	lock();
	for (uint32_t h = hsh(p), k = 0; k < SLOTS; k++, h = (h + 1) & (SLOTS - 1))
		if (!s_tab[h].p || s_tab[h].p == (void *)1) {
			s_tab[h] = (blk){ p, (uint32_t)n, caller, s_gen };
			break;
		}
	unlock();
}
static void del(void *p)
{
	if (!p)
		return;
	lock();
	for (uint32_t h = hsh(p), k = 0; k < SLOTS && s_tab[h].p; k++, h = (h + 1) & (SLOTS - 1))
		if (s_tab[h].p == p) {   // (a tombstone the probe goes on past, or empty when the chain ends here)
			s_tab[h].p = s_tab[(h + 1) & (SLOTS - 1)].p ? (void *)1 : NULL;
			break;
		}
	unlock();
}

void *__wrap_malloc(size_t n) { void *p = __real_malloc(n); add(p, n, __builtin_return_address(0)); return p; }
void *__wrap_calloc(size_t a, size_t b) { void *p = __real_calloc(a, b); add(p, a * b, __builtin_return_address(0)); return p; }
void *__wrap_memalign(size_t a, size_t n) { void *p = __real_memalign(a, n); add(p, n, __builtin_return_address(0)); return p; }
void *__wrap_realloc(void *o, size_t n)
{
	void *p = __real_realloc(o, n);
	if (p || !n) {
		del(o);
		add(p, n, __builtin_return_address(0));
	}
	return p;
}
void __wrap_free(void *p) { del(p); __real_free(p); }

void rbx_memtrack_begin(void)
{
	lock();
	s_gen++;
	unlock();
}

// this game's blocks still alive, summed by caller (the largest first, 24 at most)
void rbx_memtrack_report(const char *tag)
{
	enum { NC = 64 };
	static void *cal[NC];
	static uint32_t bytes[NC], cnt[NC];
	int nc = 0;
	uint32_t total = 0, blocks = 0;
	lock();
	const int gen = s_gen;
	for (uint32_t h = 0; h < SLOTS; h++) {
		const blk *b = &s_tab[h];
		if ((uintptr_t)b->p <= 1 || b->gen != gen)
			continue;
		total += b->n;
		blocks++;
		int i = 0;
		while (i < nc && cal[i] != b->caller)
			i++;
		if (i == nc) {
			if (nc == NC)
				continue;
			cal[nc] = b->caller;
			bytes[nc] = cnt[nc] = 0;
			nc++;
		}
		bytes[i] += b->n;
		cnt[i]++;
	}
	unlock();
	RBX_LOG("memtrack %s: %u bytes in %u blocks left", tag, (unsigned)total, (unsigned)blocks);
	RBX_LOG("memtrack here %p", (void *)rbx_memtrack_report);   // (the load address: addr2line needs the ELF's)
	for (int r = 0; r < 24 && r < nc; r++) {
		int m = r;
		for (int i = r + 1; i < nc; i++)
			if (bytes[i] > bytes[m])
				m = i;
		void *tc = cal[r]; cal[r] = cal[m]; cal[m] = tc;
		uint32_t tb = bytes[r]; bytes[r] = bytes[m]; bytes[m] = tb;
		uint32_t tn = cnt[r]; cnt[r] = cnt[m]; cnt[m] = tn;
		RBX_LOG("memtrack   %p: %u bytes, %u blocks", cal[r], (unsigned)bytes[r], (unsigned)cnt[r]);
	}
}
#endif
