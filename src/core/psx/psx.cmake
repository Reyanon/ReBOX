# The PS1 core shared by the PS1-based boards (ADR-401, ADR-461): pcsx_rearmed c8816799 with the ReSys12 changes
# (src/core/psx), the shared driver frame (psx/drv: psxdrv, the C352 batches, the states) and the modules' PS1 boards
# (RBX_PSX_BOARD_SOURCES / RBX_PSX_BOARD_INC, appended by namco.cmake, sony.cmake ...). Included by core.cmake after
# the modules. The core keeps its own defines and include paths, given to these sources only.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_PSX_DIR ${RBX_CORE_DIR}/psx)
set(RBX_S12_SOURCES
  ${RBX_PSX_DIR}/libpcsxcore/r3000a.c
  ${RBX_PSX_DIR}/libpcsxcore/psxmem.c
  ${RBX_PSX_DIR}/libpcsxcore/psxinterpreter.c
  ${RBX_PSX_DIR}/libpcsxcore/psxhw.c
  ${RBX_PSX_DIR}/libpcsxcore/psxdma.c
  ${RBX_PSX_DIR}/libpcsxcore/psxcounters.c
  ${RBX_PSX_DIR}/libpcsxcore/psxevents.c
  ${RBX_PSX_DIR}/libpcsxcore/gte.c
  ${RBX_PSX_DIR}/libpcsxcore/gte_nf.c
  ${RBX_PSX_DIR}/libpcsxcore/gte_divider.c
  ${RBX_PSX_DIR}/libpcsxcore/mdec.c
  ${RBX_PSX_DIR}/libpcsxcore/gpu.c
  ${RBX_PSX_DIR}/plugins/gpulib/gpu.c
  ${RBX_PSX_DIR}/plugins/gpulib/vout_pl.c
  ${RBX_PSX_DIR}/plugins/gpulib/prim.c
  ${RBX_PSX_DIR}/plugins/gpu_neon/psx_gpu_if.c
  ${RBX_PSX_DIR}/shim/rs12_psx_glue.c
  ${RBX_PSX_DIR}/shim/rs12_gpu_bind.c
  ${RBX_PSX_DIR}/shim/rs12_jit.c
  ${RBX_PSX_DIR}/drv/s12_sound.c
  ${RBX_PSX_DIR}/drv/s12_state.c
  ${RBX_PSX_DIR}/drv/s12_c352.c
  ${RBX_PSX_DIR}/drv/psxdrv.c
  # the PS1 SPU (System 10, ZN: pcsx_rearmed's dfsound; spu.c includes its reverb.c, adsr.c, xa.c, ADR-415)
  ${RBX_PSX_DIR}/plugins/dfsound/spu.c
  ${RBX_PSX_DIR}/plugins/dfsound/registers.c
  ${RBX_PSX_DIR}/plugins/dfsound/dma.c
  ${RBX_PSX_DIR}/plugins/dfsound/freeze.c
  ${RBX_PSX_DIR}/shim/rs12_spu.c
)
set(RBX_S12_DEFS RBX_PSX P_HAVE_MMAP=0 P_HAVE_POSIX_MEMALIGN=0 DISABLE_MEM_LUTS=0 GPU_NEON TEXTURE_CACHE_4BPP TEXTURE_CACHE_8BPP NDEBUG)
set(RBX_S12_INC "${RBX_PSX_DIR}/libpcsxcore;${RBX_PSX_DIR}/include;${RBX_PSX_DIR}/shim;${RBX_PSX_DIR}/drv")
list(APPEND RBX_S12_INC ${RBX_PSX_BOARD_INC})
list(APPEND RBX_S12_SOURCES ${RBX_PSX_BOARD_SOURCES})
# ARM hosts (the Vita, the qemu-arm harness): the ari64 recompiler, the NEON GTE and the NEON rasterizer, as ReSys12
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^arm" OR CMAKE_C_COMPILER MATCHES "arm-vita-eabi")
  enable_language(ASM)
  set(RBX_S12_ASM
    ${RBX_PSX_DIR}/plugins/gpu_neon/psx_gpu/psx_gpu_arm_neon.S
    ${RBX_PSX_DIR}/libpcsxcore/gte_arm.S
    ${RBX_PSX_DIR}/libpcsxcore/gte_nf_arm.S
    ${RBX_PSX_DIR}/libpcsxcore/gte_neon.S
    ${RBX_PSX_DIR}/libpcsxcore/gte_nf_neon.S
    ${RBX_PSX_DIR}/libpcsxcore/new_dynarec/linkage_arm.S
    ${RBX_PSX_DIR}/plugins/dfsound/arm_utils.S
  )
  list(APPEND RBX_S12_SOURCES
    ${RBX_PSX_DIR}/libpcsxcore/new_dynarec/new_dynarec.c
    ${RBX_PSX_DIR}/libpcsxcore/new_dynarec/pcsxmem.c
    ${RBX_PSX_DIR}/libpcsxcore/new_dynarec/emu_if.c
    ${RBX_PSX_DIR}/libpcsxcore/new_dynarec/idle_skip.c
  )
  list(APPEND RBX_S12_DEFS HAVE_NEON_ASM)
  set(RBX_S12_OPTS -marm -fno-optimize-sibling-calls -w)
  if(CMAKE_C_COMPILER MATCHES "arm-vita-eabi")
    # the Vita: the GPU on its own thread and the compiler thread (vita/src/frontend/psx_threads.c)
    list(APPEND RBX_S12_SOURCES ${RBX_PSX_DIR}/plugins/gpulib/gpu_async.c)
    list(APPEND RBX_S12_DEFS VITA USE_ASYNC_GPU NDRC_THREAD)
    # (pcsx_rearmed's Vita shims: sys/mman.h ..., as -Ifrontend/vita in its Makefile.libretro)
    list(APPEND RBX_S12_INC ${RBX_PSX_DIR}/frontend/vita)
  endif()
  # (the assembler gets no C flags: the Vita CPU and its NEON unit named here)
  set_source_files_properties(${RBX_S12_ASM} PROPERTIES COMPILE_DEFINITIONS "${RBX_S12_DEFS}" INCLUDE_DIRECTORIES "${RBX_S12_INC}"
    COMPILE_OPTIONS "-marm;-mcpu=cortex-a9;-mfpu=neon;-mfloat-abi=hard")
  list(APPEND RBX_CORE_SOURCES ${RBX_S12_ASM})
else()
  list(APPEND RBX_S12_DEFS DRC_DISABLE)
  set(RBX_S12_OPTS -w)
endif()
set_source_files_properties(${RBX_S12_SOURCES} PROPERTIES COMPILE_DEFINITIONS "${RBX_S12_DEFS}"
  COMPILE_OPTIONS "${RBX_S12_OPTS}" INCLUDE_DIRECTORIES "${RBX_S12_INC}")
# gpu_neon with the hand-written NEON renderer (psx_gpu_arm_neon.S), as ReSys12
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^arm" OR CMAKE_C_COMPILER MATCHES "arm-vita-eabi")
  set_property(SOURCE ${RBX_PSX_DIR}/plugins/gpu_neon/psx_gpu_if.c APPEND PROPERTY COMPILE_DEFINITIONS NEON_BUILD)
endif()
list(APPEND RBX_CORE_SOURCES ${RBX_S12_SOURCES})
