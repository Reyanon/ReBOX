/*  Neo Geo bootleg cartridges' encryptions (MAME src/devices/bus/neogeo/prot_misc.cpp, prot_cthd.cpp,
    prot_kof2k3bl.cpp, sbp.cpp, boot_kof10th.cpp; BSD-3-Clause, copyright-holders: S. Smith, David Haywood,
    Fabio Priuli). The 68000 ROMs are in MAME's layout on a little-endian host (host-order words).
    This file is part of ReBOX. GPL-2.0-or-later.
    The functions return 0, or -1 when a region is too small or there is no memory.
*/
#ifndef RBX_NEOBOOT_H
#define RBX_NEOBOOT_H

#include <stdint.h>

// the general ones
int neo_boot_cx_decrypt(uint8_t *spr, uint32_t size);
int neo_boot_sx_decrypt(uint8_t *fix, uint32_t size, int value);

// prot_misc.cpp
int neo_kof97oro_px_decode(uint8_t *rom, uint32_t size);
int neo_kf10thep_px_decrypt(uint8_t *rom, uint32_t size);
int neo_kf2k5uni_px_decrypt(uint8_t *rom, uint32_t size);
int neo_kf2k5uni_sx_decrypt(uint8_t *fix, uint32_t size);
int neo_kf2k5uni_mx_decrypt(uint8_t *audio, uint32_t size);
int neo_kof2k4se_decrypt_68k(uint8_t *rom, uint32_t size);
int neo_lans2004_vx_decrypt(uint8_t *ym, uint32_t size);
int neo_lans2004_decrypt_68k(uint8_t *rom, uint32_t size);
int neo_samsho5b_px_decrypt(uint8_t *rom, uint32_t size);
int neo_samsho5b_vx_decrypt(uint8_t *ym, uint32_t size);
int neo_mslug5b_vx_decrypt(uint8_t *ym, uint32_t size);
int neo_mslug5b_cx_decrypt(uint8_t *spr, uint32_t size);
int neo_kog_px_decrypt(uint8_t *rom, uint32_t size);
int neo_svcboot_px_decrypt(uint8_t *rom, uint32_t size);
int neo_svcboot_cx_decrypt(uint8_t *spr, uint32_t size);
int neo_svcplus_px_decrypt(uint8_t *rom, uint32_t size);
int neo_svcplus_px_hack(uint8_t *rom, uint32_t size);
int neo_svcplusa_px_decrypt(uint8_t *rom, uint32_t size);
int neo_svcsplus_px_decrypt(uint8_t *rom, uint32_t size);
int neo_svcsplus_px_hack(uint8_t *rom, uint32_t size);
int neo_kof2002b_gfx_decrypt(uint8_t *src, uint32_t size);
int neo_kf2k2mp_decrypt(uint8_t *rom, uint32_t size);
int neo_kf2k2mp2_px_decrypt(uint8_t *rom, uint32_t size);
int neo_kof10th_decrypt(uint8_t *rom, uint32_t size);

// prot_kof2k3bl.cpp
int neo_kf2k3pl_px_decrypt(uint8_t *rom, uint32_t size);
int neo_kf2k3upl_px_decrypt(uint8_t *rom, uint32_t size);
// the cartridge RAM (0x1000 words at 0x2fe000) written: 1 when the bank changed (to *bank_base); plus: kof2003p_w
int neo_kf2k3bl_w(uint16_t *ram, int offset, uint16_t data, uint16_t mask, int plus, uint16_t *overlay,
                  uint32_t *bank_base);

// prot_cthd.cpp
int neo_cthd2003_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size, uint8_t *fix,
                         uint32_t fix_size);
int neo_ct2k3sp_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size, uint8_t *fix,
                        uint32_t fix_size);
int neo_ct2k3sa_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size);
int neo_cthd2003_patch(uint8_t *rom, uint32_t size);   // (and ct2k3sa: the same patches)
uint32_t neo_cthd2003_bank_base(uint16_t sel);
int neo_matrimbl_decrypt(uint8_t *spr, uint32_t spr_size, uint8_t *audio, uint32_t audio_size);

// sbp.cpp
int neo_sbp_patch(uint8_t *rom, uint32_t size);
uint16_t neo_sbp_lowrom(const uint8_t *rom, uint32_t a);   // the protection's view of 0x000200 .. 0x001fff

#endif
