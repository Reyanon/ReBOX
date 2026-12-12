# The Nintendo module (src/core/nintendo: rbx_mod_nintendo). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_NINTENDO_DIR ${RBX_CORE_DIR}/nintendo)
list(APPEND RBX_CORE_SOURCES
  ${RBX_NINTENDO_DIR}/nintendo_module.c
  ${RBX_NINTENDO_DIR}/boards/vsnes.c
  ${RBX_NINTENDO_DIR}/boards/punchout.c
  ${RBX_NINTENDO_DIR}/boards/dkong.c
  ${RBX_NINTENDO_DIR}/boards/popeye.c
  ${RBX_NINTENDO_DIR}/boards/n8080.c
  ${RBX_NINTENDO_DIR}/boards/spacefb.c
  ${RBX_NINTENDO_DIR}/boards/playch10.c
  ${RBX_NINTENDO_DIR}/sound/dkong_snd.c
  ${RBX_NINTENDO_DIR}/video/ppu2c0x.c
  ${RBX_NINTENDO_DIR}/sound/nes_apu.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_NINTENDO)
