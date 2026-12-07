# The Universal module (src/core/universal: rbx_mod_universal, Universal's boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_UNIVERSAL_DIR ${RBX_CORE_DIR}/universal)
list(APPEND RBX_CORE_SOURCES
  ${RBX_UNIVERSAL_DIR}/universal_module.c
  ${RBX_UNIVERSAL_DIR}/boards/docastle.c
  ${RBX_UNIVERSAL_DIR}/boards/mrdo.c
  ${RBX_UNIVERSAL_DIR}/boards/ladybug.c
  ${RBX_UNIVERSAL_DIR}/boards/cosmic.c
  ${RBX_UNIVERSAL_DIR}/boards/zerohour.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_UNIVERSAL)
