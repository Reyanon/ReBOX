/* The core library's writable static data in two ranges of its own, so that rbx_init can put back the state of the
   first game before every later one (core.c fresh_core: every game from a fresh core). Added to the default link
   script (INSERT). This file is part of ReBOX. GPL-2.0-or-later. */
SECTIONS
{
  .rbx_data : ALIGN(64)
  {
    __rbx_data_start = .;
    /* (not .data.rel.ro: read-only after the loader's relocations, PC builds) */
    *librbx_core.a:*(.data .data.rel .data.rel.local .gnu.linkonce.d.*)
    . = ALIGN(64);
    __rbx_data_end = .;
  }
}
INSERT AFTER .data;
SECTIONS
{
  .rbx_bss (NOLOAD) : ALIGN(64)
  {
    __rbx_bss_start = .;
    *librbx_core.a:*(.bss .bss.* COMMON)
    . = ALIGN(64);
    __rbx_bss_end = .;
    /* (Vita: a symbol exactly at the end of the last segment is not relocated by vita-elf-create, it stayed at
       its link address while the segment loaded 0xF0000 higher, and the top 960 KB of the range were never cleared
       between games. A little room after it keeps the end inside the segment) */
    . = . + 64;
  }
}
INSERT AFTER .bss;
