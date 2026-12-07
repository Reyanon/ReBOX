/* ReBOX: from pcsx_rearmed c8816799 as changed by ReSys12 (src/psx/libpcsxcore/new_dynarec/pcsxmem.h); the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */

extern u32 zero_mem[0x1000/4];

int new_dyna_pcsx_mem_init(void);   // (ReBOX: -1 = its tables not mapped)
void new_dyna_pcsx_mem_reset(void);
void new_dyna_pcsx_mem_load_state(void);
void new_dyna_pcsx_mem_isolate(int enable);
void new_dyna_pcsx_mem_shutdown(void);
// ReSys12: map (mem != NULL) or route to the System 12 board handlers (mem == NULL) a read window at physical phys
void new_dyna_pcsx_mem_map_read(u32 phys, u32 size, void *mem);

int pcsxmem_is_handler_dynamic(unsigned int addr);
