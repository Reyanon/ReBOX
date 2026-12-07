# The Yun Sung module (src/core/yunsung: rbx_mod_yunsung, Yun Sung's boards). Included by core.cmake.
# This file is part of ReBOX. GPL-2.0-or-later.
set(RBX_YUNSUNG_DIR ${RBX_CORE_DIR}/yunsung)
list(APPEND RBX_CORE_SOURCES
  ${RBX_YUNSUNG_DIR}/yunsung_module.c
  ${RBX_YUNSUNG_DIR}/boards/yunsun16.c
  ${RBX_YUNSUNG_DIR}/boards/nmg5.c
  ${RBX_YUNSUNG_DIR}/boards/paradise.c
  ${RBX_YUNSUNG_DIR}/boards/yunsung8.c
)
list(APPEND RBX_CORE_MODULE_DEFS RBX_MOD_YUNSUNG)
