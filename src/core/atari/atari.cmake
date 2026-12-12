# The Atari module (src/core/atari: rbx_mod_atari, the Atari Games 68000 boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_ATARI_DIR ${RBX_CORE_DIR}/atari)
list(APPEND RBX_CORE_SOURCES
  ${RBX_ATARI_DIR}/atari_module.c
  ${RBX_ATARI_DIR}/boards/gauntlet.c
  ${RBX_ATARI_DIR}/boards/atarisy1.c
  ${RBX_ATARI_DIR}/boards/atarisy2.c
  ${RBX_ATARI_DIR}/boards/klax.c
  ${RBX_ATARI_DIR}/boards/rampart.c
  ${RBX_ATARI_DIR}/boards/xybots.c
  ${RBX_ATARI_DIR}/boards/blstroid.c
  ${RBX_ATARI_DIR}/boards/eprom.c
  ${RBX_ATARI_DIR}/boards/skullxbo.c
  ${RBX_ATARI_DIR}/boards/toobin.c
  ${RBX_ATARI_DIR}/boards/cyberbal.c
  ${RBX_ATARI_DIR}/boards/atetris.c
  ${RBX_ATARI_DIR}/boards/centiped.c
  ${RBX_ATARI_DIR}/boards/missile.c
  ${RBX_ATARI_DIR}/boards/ccastles.c
  ${RBX_ATARI_DIR}/boards/foodf.c
  ${RBX_ATARI_DIR}/boards/cloak.c
  ${RBX_ATARI_DIR}/boards/vindictr.c
  ${RBX_ATARI_DIR}/boards/atarig1.c
  ${RBX_ATARI_DIR}/boards/atarig42.c
  ${RBX_ATARI_DIR}/boards/atarigx2.c
  ${RBX_ATARI_DIR}/video/atarimo.c
  ${RBX_ATARI_DIR}/video/atarirle.c
  ${RBX_ATARI_DIR}/machine/slapstic.c
  ${RBX_ATARI_DIR}/boards/badlands.c
  ${RBX_ATARI_DIR}/machine/atarijsa.c
  ${RBX_ATARI_DIR}/machine/asic65.c
  ${RBX_ATARI_DIR}/machine/atarixga.c
  ${RBX_ATARI_DIR}/boards/atarivad.c
  ${RBX_ATARI_DIR}/boards/arcadecl.c
  ${RBX_ATARI_DIR}/video/avgdvg.c
  ${RBX_ATARI_DIR}/boards/asteroid.c
  ${RBX_ATARI_DIR}/boards/asteroid_snd.c
  ${RBX_ATARI_DIR}/boards/bwidow.c
  ${RBX_ATARI_DIR}/boards/tempest.c
  ${RBX_ATARI_DIR}/boards/bzone.c
  ${RBX_ATARI_DIR}/boards/bzone_snd.c
  ${RBX_ATARI_DIR}/boards/starwars.c
  ${RBX_ATARI_DIR}/boards/mhavoc.c
  ${RBX_ATARI_DIR}/machine/mathbox.c
  ${RBX_ATARI_DIR}/boards/avalnche.c
  ${RBX_ATARI_DIR}/boards/sprint2.c
  ${RBX_ATARI_DIR}/boards/atarifb.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_ATARI)
