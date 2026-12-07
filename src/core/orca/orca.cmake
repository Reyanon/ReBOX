# The Orca module (src/core/orca: rbx_mod_orca, Orca's boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_ORCA_DIR ${RBX_CORE_DIR}/orca)
list(APPEND RBX_CORE_SOURCES
  ${RBX_ORCA_DIR}/orca_module.c
  ${RBX_ORCA_DIR}/boards/marineb.c
  ${RBX_ORCA_DIR}/boards/kyugo.c
  ${RBX_ORCA_DIR}/boards/zodiack.c
  ${RBX_ORCA_DIR}/boards/vastar.c
  ${RBX_ORCA_DIR}/boards/espial.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_ORCA)
