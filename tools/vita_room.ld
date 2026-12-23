/* Vita link only: the code segment ends on a 64 KB boundary, so that vita-elf-create always has room after it for the
   SCE module data (when the code ended within ~3.7 KB below the boundary: "segment 1 overlaps"; __sce_headroom did not
   move the data segment there). Up to 64 KB of padding. This file is part of ReBOX. GPL-2.0-or-later. */
SECTIONS
{
  .rbx_room :
  {
    BYTE(0)
    . = ALIGN(0x10000);
  }
}
INSERT AFTER .ARM.exidx;
