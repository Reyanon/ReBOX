/*  ReSys12: executable memory for the R3000A dynamic recompiler (pcsx_rearmed new_dynarec) (see rs12_jit.h).
    GPL-2.0-or-later.
    This file is part of ReBOX. GPL-2.0-or-later.
    (ReBOX, ADR-404: the code memory is the frontend's executable block, taken whole through rbx_jit_alloc by the
    System 12 driver before psxInit (rs12_jit_take); ReSys12 reserved its own VM block ahead of the heap instead.
    The recompiler's far-call paths (ADR-047 of ReSys12) let the block sit anywhere.) */
#include "rs12_jit.h"

#include <stdint.h>
#include <string.h>

#include "rbx.h"

static uint8_t *s_base;   // (the core's static data comes back zeroed for every game, core.c fresh_core: taken again)

// the whole frontend block for this game (the translation cache, then the H8 code at its end); 0 = none (interpret)
int rs12_jit_take(void)
{
	if (!s_base)
		s_base = (uint8_t *)rbx_jit_alloc(RS12_JIT_RESERVE_SIZE);
	return s_base != NULL;
}

void *rs12_jit_code_region(size_t *size)
{
	if (size)
		*size = s_base ? RS12_JIT_RESERVE_SIZE : 0;
	return s_base;
}

void *rs12_jit_h8_region(size_t *size)
{
	if (!s_base) {
		if (size)
			*size = 0;
		return NULL;
	}
	if (size)
		*size = RS12_JIT_H8_SIZE;
	return s_base + RS12_JIT_RESERVE_SIZE - RS12_JIT_H8_SIZE;
}

#ifdef __vita__
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/threadmgr.h>

static SceUID s_uid = -1;

static SceUID block_uid(void)
{
	if (s_uid < 0 && s_base)
		s_uid = sceKernelFindMemBlockByAddr(s_base, 0);
	return s_uid;
}

int rs12_jit_code_uid(void) { return block_uid(); }

// pcsx_rearmed new_dynarec on Vita takes its translation cache block from the RetroArch bootstrap's getVMBlock();
// hand it the block taken by rs12_jit_take. The recompiler expects zeroed memory (its trampoline table at the end is
// searched for NULL slots; VM blocks are not cleared by the kernel, which aborted with "table full").
int getVMBlock(void)
{
	const SceUID uid = block_uid();
	if (uid >= 0) {
		sceKernelOpenVMDomain();
		memset(s_base, 0, RS12_JIT_RESERVE_SIZE);
		sceKernelSyncVMDomain(uid, s_base, RS12_JIT_RESERVE_SIZE);
	}
	return uid;
}

int rs12_jit_keep_open = 1;
void rs12_jit_code_write_begin(void) { sceKernelOpenVMDomain(); }
void rs12_jit_code_write_end(void *p, size_t len)
{
	if (len)
		sceKernelSyncVMDomain(block_uid(), p, len);
}
void rs12_jit_code_sync(void *p, size_t len)
{
	if (len)
		sceKernelSyncVMDomain(block_uid(), p, len);
}
void rs12_jit_shutdown(void) {}
void *rs12_jit_code_alloc(size_t size) { (void)size; return NULL; }
int rs12_jit_code_reserve(size_t size) { (void)size; return 0; }

#else
int rs12_jit_keep_open = 1;   // code memory is always writable here
int rs12_jit_code_uid(void) { return -1; }
int rs12_jit_code_reserve(size_t size) { (void)size; return 0; }
void *rs12_jit_code_alloc(size_t size) { (void)size; return NULL; }
void rs12_jit_code_write_begin(void) {}
void rs12_jit_code_write_end(void *p, size_t len) { __builtin___clear_cache((char *)p, (char *)p + len); }
void rs12_jit_code_sync(void *p, size_t len) { __builtin___clear_cache((char *)p, (char *)p + len); }
void rs12_jit_shutdown(void) {}
#endif
