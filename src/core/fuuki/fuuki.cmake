# The Fuuki module (src/core/fuuki: rbx_mod_fuuki, the FG-2 and FG-3 boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_FUUKI_DIR ${RBX_CORE_DIR}/fuuki)
list(APPEND RBX_CORE_SOURCES
  ${RBX_FUUKI_DIR}/fuuki_module.c
  ${RBX_FUUKI_DIR}/boards/fuukifg2.c
  ${RBX_FUUKI_DIR}/boards/fuukifg3.c
  ${RBX_FUUKI_DIR}/video/fuukispr.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_FUUKI)
