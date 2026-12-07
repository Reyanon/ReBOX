# The SNK module (src/core/snk: rbx_mod_snk, the Neo Geo). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_SNK_DIR ${RBX_CORE_DIR}/snk)
list(APPEND RBX_CORE_SOURCES
  ${RBX_SNK_DIR}/snk_module.c
  ${RBX_SNK_DIR}/boards/neogeo.c
  ${RBX_SNK_DIR}/boards/snk68.c
  ${RBX_SNK_DIR}/boards/prehisle.c
  ${RBX_SNK_DIR}/boards/alpha68k.c
  ${RBX_SNK_DIR}/boards/alpha68k_n.c
  ${RBX_SNK_DIR}/boards/snk.c
  ${RBX_SNK_DIR}/boards/snk6502.c
  ${RBX_SNK_DIR}/boards/snk6502_a.c
  ${RBX_SNK_DIR}/boards/bbusters.c
  ${RBX_SNK_DIR}/boards/mainsnk.c
  ${RBX_SNK_DIR}/boards/munchmo.c
  ${RBX_SNK_DIR}/boards/lasso.c
  ${RBX_SNK_DIR}/boards/equites.c
  ${RBX_SNK_DIR}/boards/champbas.c
  ${RBX_SNK_DIR}/machine/alpha8201.c
  ${RBX_SNK_DIR}/machine/neoprot.c
  ${RBX_SNK_DIR}/machine/neoboot.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_SNK)
