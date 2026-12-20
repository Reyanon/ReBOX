/*  Stand-in for the Yabause core.h types while the ST-V core is not in the tree: only the integer types the
    contract headers (rstv_capture.h, rstv_vdp1rec.h) use, as Yabause's core.h defines them with HAVE_STDINT_H.
    With the core present (src/core/sega/stv/), vita/CMakeLists.txt puts the core's folder on the include path instead
    of this one. This file is part of ReBOX. GPL-2.0-or-later. */
#ifndef CORE_H
#define CORE_H
#include <stdint.h>
typedef uint8_t u8;
typedef int8_t s8;
typedef uint16_t u16;
typedef int16_t s16;
typedef uint32_t u32;
typedef int32_t s32;
typedef uint64_t u64;
typedef int64_t s64;
typedef uintptr_t pointer;
#endif
