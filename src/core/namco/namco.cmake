# The Namco module (src/core/namco: rbx_mod_namco, the Namco boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_NAMCO_DIR ${RBX_CORE_DIR}/namco)
list(APPEND RBX_CORE_SOURCES
  ${RBX_NAMCO_DIR}/namco_module.c
  ${RBX_NAMCO_DIR}/boards/namcos1.c
  ${RBX_NAMCO_DIR}/boards/namcos2.c
  ${RBX_NAMCO_DIR}/boards/namcos86.c
  ${RBX_NAMCO_DIR}/boards/baraduke.c
  ${RBX_NAMCO_DIR}/boards/skykid.c
  ${RBX_NAMCO_DIR}/boards/pacland.c
  ${RBX_NAMCO_DIR}/boards/mappy.c
  ${RBX_NAMCO_DIR}/boards/pacman.c
  ${RBX_NAMCO_DIR}/boards/rallyx.c
  ${RBX_NAMCO_DIR}/boards/galaga.c
  ${RBX_NAMCO_DIR}/boards/polepos.c
  ${RBX_NAMCO_DIR}/boards/toypop.c
  ${RBX_NAMCO_DIR}/boards/gaplus.c
  ${RBX_NAMCO_DIR}/boards/warpwarp.c
  ${RBX_NAMCO_DIR}/boards/tankbatt.c
  ${RBX_NAMCO_DIR}/boards/galaxian.c
  ${RBX_NAMCO_DIR}/boards/fastfred.c
  ${RBX_NAMCO_DIR}/boards/galaxian_a.c
  ${RBX_NAMCO_DIR}/boards/namcona1.c
  ${RBX_NAMCO_DIR}/boards/namconb1.c
  ${RBX_NAMCO_DIR}/machine/namcoio.c
  ${RBX_NAMCO_DIR}/video/c355spr.c
  ${RBX_NAMCO_DIR}/video/c169roz.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_NAMCO)

# ---- Namco System 12, 11, 10 on the ReSys12 PS1 core (ADR-401, ADR-404, ADR-412, ADR-415): the boards; the PS1 core
# (src/core/psx, pcsx_rearmed c8816799 with the ReSys12 changes) and the shared driver frame (psx/drv) are built by
# psx/psx.cmake with the PS1 defines and include paths, given to these sources too (ADR-464).
list(APPEND RBX_PSX_BOARD_SOURCES
  ${RBX_CORE_DIR}/cpu/h8/h8.c
  ${RBX_CORE_DIR}/cpu/h8/h8_periph.c
  ${RBX_NAMCO_DIR}/machine/s12.c
  ${RBX_NAMCO_DIR}/machine/s12_sub.c
  ${RBX_NAMCO_DIR}/machine/s12_jvs.c
  ${RBX_NAMCO_DIR}/machine/s12_hle.c
  ${RBX_NAMCO_DIR}/machine/s11.c
  ${RBX_NAMCO_DIR}/boards/namcos12.c
  ${RBX_NAMCO_DIR}/boards/namcos11.c
  ${RBX_NAMCO_DIR}/machine/s10.c
  ${RBX_NAMCO_DIR}/machine/ns10crypt.c
  ${RBX_NAMCO_DIR}/boards/namcos10.c
)
list(APPEND RBX_PSX_BOARD_INC ${RBX_NAMCO_DIR}/machine ${RBX_CORE_DIR}/cpu/h8)
