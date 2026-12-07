# The Exidy module (src/core/exidy: rbx_mod_exidy, Exidy's boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_EXIDY_DIR ${RBX_CORE_DIR}/exidy)
list(APPEND RBX_CORE_SOURCES
  ${RBX_EXIDY_DIR}/exidy_module.c
  ${RBX_EXIDY_DIR}/boards/exidy.c
  ${RBX_EXIDY_DIR}/boards/exidy440.c
  ${RBX_EXIDY_DIR}/boards/circus.c
  ${RBX_EXIDY_DIR}/boards/starfire.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_EXIDY)
