# The Kaneko module (src/core/kaneko: rbx_mod_kaneko, the Kaneko 16-bit boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_KANEKO_DIR ${RBX_CORE_DIR}/kaneko)
list(APPEND RBX_CORE_SOURCES
  ${RBX_KANEKO_DIR}/kaneko_module.c
  ${RBX_KANEKO_DIR}/boards/kaneko16.c
  ${RBX_KANEKO_DIR}/boards/expro02.c
  ${RBX_KANEKO_DIR}/boards/airbustr.c
  ${RBX_KANEKO_DIR}/boards/suprnova.c
  ${RBX_KANEKO_DIR}/boards/galpanic.c
  ${RBX_KANEKO_DIR}/boards/sandscrp.c
  ${RBX_KANEKO_DIR}/boards/djboy.c
  ${RBX_KANEKO_DIR}/boards/jchan.c
  ${RBX_KANEKO_DIR}/machine/kaneko_calc1.c
  ${RBX_KANEKO_DIR}/video/kan_pand.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_KANEKO)
