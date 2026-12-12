# The Gaelco module (src/core/gaelco: rbx_mod_gaelco, the Gaelco 68000 boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_GAELCO_DIR ${RBX_CORE_DIR}/gaelco)
list(APPEND RBX_CORE_SOURCES
  ${RBX_GAELCO_DIR}/gaelco_module.c
  ${RBX_GAELCO_DIR}/boards/gaelco.c
  ${RBX_GAELCO_DIR}/machine/gaelcrpt.c
  ${RBX_GAELCO_DIR}/boards/gaelco2.c
  ${RBX_GAELCO_DIR}/machine/gaelcosnd.c
  ${RBX_GAELCO_DIR}/boards/gaelcods.c
  ${RBX_GAELCO_DIR}/boards/splash.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_GAELCO)
