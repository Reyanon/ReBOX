# The UPL module (src/core/upl: rbx_mod_upl, UPL's boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_UPL_DIR ${RBX_CORE_DIR}/upl)
list(APPEND RBX_CORE_SOURCES
  ${RBX_UPL_DIR}/upl_module.c
  ${RBX_UPL_DIR}/boards/ninjakd2.c
  ${RBX_UPL_DIR}/boards/nova2001.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_UPL)
