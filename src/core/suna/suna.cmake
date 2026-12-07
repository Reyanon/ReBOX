# The SunA module (src/core/suna: rbx_mod_suna). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_SUNA_DIR ${RBX_CORE_DIR}/suna)
list(APPEND RBX_CORE_SOURCES
  ${RBX_SUNA_DIR}/suna_module.c
  ${RBX_SUNA_DIR}/boards/suna8.c
  ${RBX_SUNA_DIR}/boards/suna16.c
  ${RBX_SUNA_DIR}/boards/goindol.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_SUNA)
