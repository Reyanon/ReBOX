# The Nichibutsu module (src/core/nichibutsu: rbx_mod_nichibutsu). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_NICHIBUTSU_DIR ${RBX_CORE_DIR}/nichibutsu)
list(APPEND RBX_CORE_SOURCES
  ${RBX_NICHIBUTSU_DIR}/nichibutsu_module.c
  ${RBX_NICHIBUTSU_DIR}/boards/armedf.c
  ${RBX_NICHIBUTSU_DIR}/boards/cclimber.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_NICHIBUTSU)
