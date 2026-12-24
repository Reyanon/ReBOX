# The Sega module (src/core/sega: rbx_mod_sega). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_SEGA_DIR ${RBX_CORE_DIR}/sega)
list(APPEND RBX_CORE_SOURCES
  ${RBX_SEGA_DIR}/sega_module.c
  ${RBX_SEGA_DIR}/boards/segas16a.c
  ${RBX_SEGA_DIR}/boards/segas16b.c
  ${RBX_SEGA_DIR}/boards/segas18.c
  ${RBX_SEGA_DIR}/boards/segaxbd.c
  ${RBX_SEGA_DIR}/boards/segaybd.c
  ${RBX_SEGA_DIR}/boards/segaorun.c
  ${RBX_SEGA_DIR}/boards/segahang.c
  ${RBX_SEGA_DIR}/boards/segas24.c
  ${RBX_SEGA_DIR}/boards/segas32.c
  ${RBX_SEGA_DIR}/boards/system1.c
  ${RBX_SEGA_DIR}/boards/segac2.c
  ${RBX_SEGA_DIR}/boards/stv.c
  ${RBX_SEGA_DIR}/boards/mdboot.c
  ${RBX_SEGA_DIR}/boards/segae.c
  ${RBX_SEGA_DIR}/boards/vicdual.c
  ${RBX_SEGA_DIR}/boards/zaxxon.c
  ${RBX_SEGA_DIR}/boards/segag80v.c
  ${RBX_SEGA_DIR}/boards/segag80r.c
  ${RBX_SEGA_DIR}/boards/dotrikun.c
  ${RBX_SEGA_DIR}/boards/bankp.c
  ${RBX_SEGA_DIR}/boards/appoooh.c
  ${RBX_SEGA_DIR}/boards/suprloco.c
  ${RBX_SEGA_DIR}/boards/angelkds.c
  ${RBX_SEGA_DIR}/boards/blockade.c
  ${RBX_SEGA_DIR}/boards/deniam.c
  ${RBX_SEGA_DIR}/boards/turbo.c
  ${RBX_SEGA_DIR}/boards/model2.c
  ${RBX_SEGA_DIR}/video/s315_5313.c
  ${RBX_SEGA_DIR}/video/c2_vdp.c
  ${RBX_SEGA_DIR}/video/sms_vdp.c
  ${RBX_SEGA_DIR}/video/model2_v.c
  ${RBX_CORE_DIR}/cpu/i960/i960.c
  ${RBX_CORE_DIR}/cpu/mb86233/mb86233.c
  ${RBX_CORE_DIR}/sound/scsp.c
  ${RBX_SEGA_DIR}/machine/fd1094.c
  ${RBX_SEGA_DIR}/machine/fd1089.c
  ${RBX_SEGA_DIR}/machine/segaic16m.c
  ${RBX_SEGA_DIR}/machine/segapcm.c
  ${RBX_SEGA_DIR}/machine/segausb.c
  ${RBX_SEGA_DIR}/machine/segaspeech.c
)
# (Model 2: its CPUs' and rasterizer's floats must be IEEE's: NaNs, rounding)
set_source_files_properties(${RBX_SEGA_DIR}/video/model2_v.c ${RBX_CORE_DIR}/cpu/i960/i960.c
  ${RBX_CORE_DIR}/cpu/mb86233/mb86233.c PROPERTIES COMPILE_OPTIONS "-fno-fast-math;-ffp-contract=off")
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_SEGA)
include(${RBX_SEGA_DIR}/stv/stv.cmake)   # (the ST-V core)
