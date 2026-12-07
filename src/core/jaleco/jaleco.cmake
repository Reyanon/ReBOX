# The Jaleco module (src/core/jaleco: rbx_mod_jaleco, Mega System 1, Mega System 32). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_JALECO_DIR ${RBX_CORE_DIR}/jaleco)
list(APPEND RBX_CORE_SOURCES
  ${RBX_JALECO_DIR}/jaleco_module.c
  ${RBX_JALECO_DIR}/boards/megasys1.c
  ${RBX_JALECO_DIR}/boards/cischeat.c
  ${RBX_JALECO_DIR}/boards/cischeat_snd.c
  ${RBX_JALECO_DIR}/boards/scudhamm.c
  ${RBX_JALECO_DIR}/boards/armchamp.c
  ${RBX_JALECO_DIR}/video/ms1_tmap.c
  ${RBX_JALECO_DIR}/video/jaleco_zoomspr.c
  ${RBX_JALECO_DIR}/machine/ms1_gatearray.c
  ${RBX_JALECO_DIR}/boards/ms32.c
  ${RBX_JALECO_DIR}/boards/tetrisp2.c
  ${RBX_JALECO_DIR}/boards/aeroboto.c
  ${RBX_JALECO_DIR}/boards/exerion.c
  ${RBX_JALECO_DIR}/boards/homerun.c
  ${RBX_JALECO_DIR}/boards/argus.c
  ${RBX_JALECO_DIR}/boards/psychic5.c
  ${RBX_JALECO_DIR}/boards/ginganin.c
  ${RBX_JALECO_DIR}/boards/momoko.c
  ${RBX_JALECO_DIR}/boards/bigstrkb.c
  ${RBX_JALECO_DIR}/boards/citycon.c
  ${RBX_JALECO_DIR}/boards/fcombat.c
  ${RBX_JALECO_DIR}/boards/blueprnt.c
  ${RBX_JALECO_DIR}/boards/skyfox.c
  ${RBX_JALECO_DIR}/boards/dday.c
  ${RBX_JALECO_DIR}/boards/pturn.c
  ${RBX_JALECO_DIR}/boards/bestleag.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_JALECO)
