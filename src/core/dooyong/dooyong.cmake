# The Dooyong module (src/core/dooyong: rbx_mod_dooyong, the Dooyong boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_DOOYONG_DIR ${RBX_CORE_DIR}/dooyong)
list(APPEND RBX_CORE_SOURCES
  ${RBX_DOOYONG_DIR}/dooyong_module.c
  ${RBX_DOOYONG_DIR}/boards/dooyong.c
  ${RBX_DOOYONG_DIR}/boards/gundealr.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_DOOYONG)
