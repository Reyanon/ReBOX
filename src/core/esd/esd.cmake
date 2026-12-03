# The ESD module (src/core/esd: rbx_mod_esd, ESD's 16-bit boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_ESD_DIR ${RBX_CORE_DIR}/esd)
list(APPEND RBX_CORE_SOURCES
  ${RBX_ESD_DIR}/esd_module.c
  ${RBX_ESD_DIR}/boards/esd16.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_ESD)
