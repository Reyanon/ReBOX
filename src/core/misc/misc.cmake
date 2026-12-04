# The Misc module (src/core/misc: rbx_mod_misc, single boards of small makers). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_MISC_DIR ${RBX_CORE_DIR}/misc)
list(APPEND RBX_CORE_SOURCES
  ${RBX_MISC_DIR}/misc_module.c
  ${RBX_MISC_DIR}/boards/epos.c
  ${RBX_MISC_DIR}/boards/phoenix.c
  ${RBX_MISC_DIR}/boards/phoenix_a.c
  ${RBX_MISC_DIR}/boards/bagman.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_MISC)
