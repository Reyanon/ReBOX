# The Misc module (src/core/misc: rbx_mod_misc, single boards of small makers). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_MISC_DIR ${RBX_CORE_DIR}/misc)
list(APPEND RBX_CORE_SOURCES
  ${RBX_MISC_DIR}/misc_module.c
  ${RBX_MISC_DIR}/boards/epos.c
  ${RBX_MISC_DIR}/boards/phoenix.c
  ${RBX_MISC_DIR}/boards/phoenix_a.c
  ${RBX_MISC_DIR}/boards/bagman.c
  ${RBX_MISC_DIR}/boards/ambush.c
  ${RBX_MISC_DIR}/boards/astinvad.c
  ${RBX_MISC_DIR}/boards/crgolf.c
  ${RBX_MISC_DIR}/boards/kangaroo.c
  ${RBX_MISC_DIR}/boards/funkybee.c
  ${RBX_MISC_DIR}/boards/arabian.c
  ${RBX_MISC_DIR}/boards/k3.c
  ${RBX_MISC_DIR}/boards/gumbo.c
  ${RBX_MISC_DIR}/boards/uapce.c
  ${RBX_MISC_DIR}/boards/stlforce.c
  ${RBX_MISC_DIR}/boards/crospang.c
  ${RBX_MISC_DIR}/boards/route16.c
  ${RBX_MISC_DIR}/boards/freekick.c
  ${RBX_MISC_DIR}/boards/gcpinbal.c
  ${RBX_MISC_DIR}/boards/shangkid.c
  ${RBX_MISC_DIR}/boards/shanghai.c
  ${RBX_MISC_DIR}/boards/shangha3.c
  ${RBX_MISC_DIR}/boards/markham.c
  ${RBX_MISC_DIR}/boards/flower.c
  ${RBX_MISC_DIR}/boards/mermaid.c
  ${RBX_MISC_DIR}/boards/gotya.c
  ${RBX_MISC_DIR}/boards/spiders.c
  ${RBX_MISC_DIR}/boards/vamphalf.c
  ${RBX_MISC_DIR}/boards/limenko.c
  ${RBX_MISC_DIR}/boards/gottlieb.c
  ${RBX_MISC_DIR}/boards/ddenlovr.c
  ${RBX_MISC_DIR}/boards/itech8.c
  ${RBX_MISC_DIR}/boards/itech32.c
  ${RBX_MISC_DIR}/boards/cvs.c
  ${RBX_MISC_DIR}/boards/unico.c
  ${RBX_MISC_DIR}/boards/dreamwld.c
  ${RBX_MISC_DIR}/boards/tickee.c
  ${RBX_MISC_DIR}/boards/lethalj.c
  ${RBX_MISC_DIR}/boards/tugboat.c
  ${RBX_MISC_DIR}/boards/naughtyb.c
  ${RBX_MISC_DIR}/boards/lazercmd.c
  ${RBX_MISC_DIR}/boards/meadows.c
  ${RBX_MISC_DIR}/boards/realbrk.c
  ${RBX_MISC_DIR}/boards/fantland.c
  ${RBX_MISC_DIR}/boards/fitfight.c
  ${RBX_MISC_DIR}/boards/killcom.c
  ${RBX_MISC_DIR}/boards/thief.c
  ${RBX_MISC_DIR}/boards/oneshot.c
  ${RBX_MISC_DIR}/boards/gotcha.c
  ${RBX_MISC_DIR}/boards/cedar_magnet.c
  ${RBX_MISC_DIR}/video/hd63484.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_MISC)
