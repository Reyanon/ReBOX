# The Sony module (src/core/sony: rbx_mod_sony, the ZN-1 / ZN-2 boards, ADR-465). Included by core.cmake.
# The boards run on the shared PS1 core: their sources get its defines and include paths (psx/psx.cmake).
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_SONY_DIR ${RBX_CORE_DIR}/sony)
list(APPEND RBX_CORE_SOURCES
  ${RBX_SONY_DIR}/sony_module.c
)
list(APPEND RBX_PSX_BOARD_SOURCES
  ${RBX_SONY_DIR}/machine/znsec.c
  ${RBX_SONY_DIR}/boards/zn.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_SONY)
