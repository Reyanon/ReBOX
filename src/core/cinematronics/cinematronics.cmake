# The Cinematronics module (src/core/cinematronics: rbx_mod_cinematronics). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_CINE_DIR ${RBX_CORE_DIR}/cinematronics)
list(APPEND RBX_CORE_SOURCES
  ${RBX_CINE_DIR}/cinematronics_module.c
  ${RBX_CINE_DIR}/boards/jack.c
  ${RBX_CINE_DIR}/boards/leland.c
  ${RBX_CINE_DIR}/boards/cinemat.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_CINEMATRONICS)
