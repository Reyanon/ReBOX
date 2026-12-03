# The Playmark module (src/core/playmark: rbx_mod_playmark). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_PLAYMARK_DIR ${RBX_CORE_DIR}/playmark)
list(APPEND RBX_CORE_SOURCES
  ${RBX_PLAYMARK_DIR}/playmark_module.c
  ${RBX_PLAYMARK_DIR}/boards/playmark.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_PLAYMARK)
