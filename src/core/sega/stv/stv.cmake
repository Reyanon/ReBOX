# Sega ST-V core: the user's ReST-V emulator core (Yabause / YabaSanshiro + Kronos ST-V, GPL-2.0-or-later),
# kept as it is in src/core/sega/stv with its own defines and include path, given to these sources only. Every global
# symbol that would clash with the rest of the ReBOX core is renamed by stv_rename.h (forced include).
# Included by sega.cmake. This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_STV_DIR ${RBX_SEGA_DIR}/stv)
set(RBX_STV_SOURCES
  bios.c cheat.c coffelf.c cs0.c cs1.c cs2.c cdbase.c debug.c error.c junzip.c memory.c movie.c netlink.c
  peripheral.c profile.c scspdsp.c scu.c scsp.c sh2cache.c sh2core.c sh2d.c sh2iasm.c sh2int.c smpc.c m68kcore.c m68kd.c
  m68kmusashi.c snddummy.c vidshared.c vidsoft.c yabause.c osdcore.c japmodem.c titan/titan.c vdp1.cpp vdp2.cpp stv.c
  stvio.c eeprom.c musashi/m68kcpu.c musashi/m68kops.c musashi/m68kopac.c musashi/m68kopdm.c musashi/m68kopnz.c
  thr-restv.c soft_glue.c Counter.cpp sega5881.c sega5838.c rstv_slave.c rstv_zip.c rstv_dspjit.c rstv_scujit.c
  rstv_rax.cpp stv_rbx.c
)
set(RBX_STV_DEFS HAVE_CONFIG_H=1 HAVE_MUSASHI=1 HAVE_STDINT_H=1 HAVE_C99_VARIADIC_MACROS=1 HAVE_BUILTIN_BSWAP16=1
  HAVE_BUILTIN_BSWAP32=1 HAVE_FLOORF=1 HAVE_LROUND=1 NO_CLI=1 RSTV=1 VERSION="ReST-V" stricmp=strcasecmp RBX_STV=1)
# the 68000 and SCSP: on their own thread on the Vita as in ReST-V there (ASYNC_SCSP), inline in the harness
# (RSTV_SYNC_SCSP: one run, one result). RBX_STV_ASYNC_SND=ON gives a harness the Vita's way (thread tests)
option(RBX_STV_ASYNC_SND "ST-V sound on its own thread outside the Vita (tests)" OFF)
if(NOT CMAKE_C_COMPILER MATCHES "arm-vita-eabi" AND NOT RBX_STV_ASYNC_SND)
  list(APPEND RBX_STV_DEFS RSTV_SYNC_SCSP=1)
endif()
set(RBX_STV_INC "${RBX_STV_DIR};${RBX_STV_DIR}/musashi")
# (-fpermissive for C as ReST-V: Yabause C relies on implicit declarations, an error in GCC 14)
set(RBX_STV_OPTS -w -include ${RBX_STV_DIR}/stv_rename.h $<$<COMPILE_LANGUAGE:C>:-fpermissive>)
# the SH-2 recompiler (devmiyax) on 32-bit ARM hosts (the Vita, the qemu-arm harness)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^arm" OR CMAKE_C_COMPILER MATCHES "arm-vita-eabi")
  enable_language(ASM)
  list(APPEND RBX_STV_SOURCES rstv_jit.c sh2_dynarec_devmiyax/DynarecSh2.cpp sh2_dynarec_devmiyax/DynarecSh2CInterface.cpp)
  list(APPEND RBX_STV_DEFS DYNAREC_DEVMIYAX=1 RSTV_DYNAREC=1)
  if(NOT CMAKE_C_COMPILER MATCHES "arm-vita-eabi")   # (the qemu-arm harness: the recompiler's interpreter cross-check)
    list(APPEND RBX_STV_DEFS RSTV_IOREPLAY=1)
  endif()
  set(RBX_STV_ASM ${RBX_STV_DIR}/sh2_dynarec_devmiyax/dynalib_arm.s ${RBX_STV_DIR}/sh2_dynarec_devmiyax/rstv_memfast_arm.s)
  set_source_files_properties(${RBX_STV_ASM} PROPERTIES COMPILE_DEFINITIONS "${RBX_STV_DEFS}" INCLUDE_DIRECTORIES "${RBX_STV_INC}"
    COMPILE_OPTIONS "-mcpu=cortex-a9;-mfpu=neon;-mfloat-abi=hard")
  list(APPEND RBX_CORE_SOURCES ${RBX_STV_ASM})
endif()
list(TRANSFORM RBX_STV_SOURCES PREPEND ${RBX_STV_DIR}/)
set_source_files_properties(${RBX_STV_SOURCES} PROPERTIES COMPILE_DEFINITIONS "${RBX_STV_DEFS}"
  COMPILE_OPTIONS "${RBX_STV_OPTS}" INCLUDE_DIRECTORIES "${RBX_STV_INC}")
list(APPEND RBX_CORE_SOURCES ${RBX_STV_SOURCES})
