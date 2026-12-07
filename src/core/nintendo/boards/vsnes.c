/*  Nintendo VS. UniSystem / DualSystem. Ported from MAME src/mame/nintendo/vsnes.cpp (BSD-3-Clause, copyright-holders:
    Ernesto Corvi, Brad Oliver), with the RP2A03 (src/devices/cpu/m6502/rp2a03.cpp, BSD-3-Clause, Olivier Galibert:
    a 6502 without decimal mode, cpu/m6502 nodecimal) and its APU (sound/nes_apu.c), the RP2C04 / RC2C05 PPUs
    (video/ppu2c0x.c) and the light gun's photodiode (src/devices/bus/nes_ctrl/zapper_sensor.cpp, BSD-3-Clause, kmg).
    UniSystem: an RP2A03 at 1.79 MHz with an RP2C04 (RC2C05 on Jajamaru, Mighty Bomb Jack, Gumshoe, Top Gun), the
    cartridge mappers MAME uses (CHR banking in $4016, Konami VRC1, MMC1, UNROM, Namco 108 and its protection chips,
    Sunsoft-3). DualSystem: two of everything, their shared 2 KB RAM, each CPU's IRQ from the other's $4016 bit 1, the
    watchdog on the sub CPU's $4017 reads; the two screens side by side. The Vs. SMB bootleg: a 6502 at 2 MHz with
    the PPU clone and a Z80 playing two SN76489s.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../cpu/z80/z80.h"
#include "../sound/nes_apu.h"
#include "../../sound/sn76496.h"
#include "../video/ppu2c0x.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NTSC_XTAL 21477272u
#define CPU_CLOCK 1789773        // (NTSC_APU_CLOCK: XTAL / 12)
#define FRAME_MHZ 60099          // XTAL / 4 / 341 / 262
#define LINES 262
#define BL_CLOCK 2000000         // the bootleg's 6502 and Z80
#define BL_FRAME_MHZ 56690
#define BL_LINES 280
#define APU_DIV 8                // (APU samples averaged: 55.9 kHz)
#define WD_CYCLES 2326705        // the DualSystem's watchdog, 1.3 s

enum { K_UNI, K_DUAL, K_SMBBL };
enum { I_NONE, I_NORMAL, I_GUN, I_KONAMI, I_GSHOE, I_DRMARIO, I_VRAM, I_108, I_RBIBB, I_SUPXEVS, I_TKO, I_FDF, I_PLATOON,
       I_BNGLNGBY, I_DUAL };

// ---- configuration ----
static int s_kind, s_init, s_has_gun, s_banked, s_nsides;
static uint8_t *s_prg, *s_sub, *s_gfx[2];
static uint32_t s_prg_size, s_sub_size, s_gfx_size[2], s_prg_chunks, s_chr_chunks;
static int s_port_in[4], s_port_coins[2], s_port_dsw[2];
static uint32_t s_cover_in[4], s_cover_coins[2], s_cover_dsw[2];
static uint32_t s_pens[512], s_pens2[512];
static int s_npens;
static m6502_t s_cpu[2];
static z80 s_z80;
static nesapu_t s_apu[2];
static sn76496_t s_sn[2];
static ppu2c0x_t s_ppu[2];
static int32_t *s_mix[2];
static int s_mix_cap;

// ---- state ----
static struct {
	uint8_t ram[2][0x800];
	uint8_t nvram[0x800];
	uint8_t nt[2][0x1000];
	uint8_t chr_ram[0x2000];
	uint8_t zram[0x800];
	uint16_t fb[2][PPU_W * PPU_H];
	uint8_t prg_bank[4];          // the four 8 KB PRG banks (entries)
	uint8_t chr_bank[2][8];       // the 1 KB CHR banks (UniSystem), or the 8 KB bank of each side (DualSystem)
	uint8_t coin[2];
	uint32_t input_latch[4];
	uint8_t input_strobe[2];
	uint8_t mmc1_shiftreg, mmc1_shiftcount, mmc1_prg16k, mmc1_switchlow, mmc1_chr4k, reg108, prot_index, ret;
	uint8_t irq_from[2];          // (DualSystem: each CPU's IRQ line from the other side's $4016 bit 1)
	uint8_t apu_irq[2];
	int32_t wd;                   // (DualSystem watchdog: clocks left)
	int32_t gunx, guny;
	// the bootleg
	uint8_t bl_offset, bl_data, z80_nmi, halt;
	int32_t z80_irq;
	int32_t bl_latched;
	uint64_t cpu_frac, z80_frac, sn_frac;
	int32_t first;
	uint32_t frame;
	uint8_t state_end;
} *t;

static struct {
	uint16_t fb[2][PPU_W * PPU_H];
	int32_t gunx, guny;
} *s_snap;

static int s_side;   // (the side running)
static int s_line;
// the PPUs' visible lines drawn on the rbx_aux2 worker: queued at the PPU's tick with the line number (a visible
// line's tick only counts the line), drawn in order from the PPU as it is then; the worker may be lines behind. The
// emulation waits for it before touching a PPU (its registers, DMA, the CHR banks), a tick past the visible lines (the
// status, the scroll reload), the gun's look at the screen, the vblank's copy, the save state
static int s_rq[2][256];
static volatile unsigned s_rq_head[2], s_rq_tail[2];   // (head: the emulation's, tail: the drawer's)
static int s_rpending;
static void render_job(void)
{
	for (int s = 0; s < 2; s++) {
		unsigned tl = __atomic_load_n(&s_rq_tail[s], __ATOMIC_ACQUIRE);
		const unsigned hd = __atomic_load_n(&s_rq_head[s], __ATOMIC_ACQUIRE);
		while (tl != hd) {
			ppu_render_line(&s_ppu[s], s_rq[s][tl & 255]);
			tl++;
			__atomic_store_n(&s_rq_tail[s], tl, __ATOMIC_RELEASE);
		}
	}
}
static void rq_clear(void)
{
	s_rq_head[0] = s_rq_head[1] = s_rq_tail[0] = s_rq_tail[1] = 0;
}
static void ppu_sync(void)
{
	if (s_rpending) {
		rbx_aux2_sync();
		s_rpending = 0;
	}
}
static int64_t s_lstart[2];   // (each CPU's clock at the line's start)

// ---- inputs ----
static uint32_t prd(int port, uint32_t cover) { return port >= 0 ? rbx_port_read(port) & cover : 0; }

static int detect_light(void)   // nes_zapper_sensor_device::detect_light on the first screen
{
	enum { RADIUS = 5, BRIGHT = 0xc0, SUSTAIN = 22 };
	ppu_sync();
	const int x = t->gunx, y = t->guny;
	const int vpos = s_line, hpos = (int)((s_cpu[0].cycles - s_lstart[0]) * 3);
	int sum = 0, scanned = 0;
	for (int i = x - RADIUS; i <= x + RADIUS; i++)
		for (int j = y - RADIUS; j <= y + RADIUS; j++)
			if ((x - i) * (x - i) + (y - j) * (y - j) <= RADIUS * RADIUS) {
				if (j <= vpos && j > vpos - SUSTAIN && (j != vpos || i <= hpos) && i >= 0 && i < PPU_W && j >= 0 && j < PPU_H) {
					const uint32_t c = s_pens[t->fb[0][j * PPU_W + i] & 511];
					sum += (int)(((c >> 16) & 0xff) + ((c >> 8) & 0xff) + (c & 0xff));
				}
				scanned++;
			}
	return sum >= BRIGHT * scanned;
}

static void in0_w(int side, uint8_t data)
{
	if (t->input_strobe[side] & ~data & 1) {
		const int p1 = 2 * side, p2 = p1 + 1;
		t->input_latch[p1] = prd(s_port_in[p1], s_cover_in[p1]);
		t->input_latch[p2] = prd(s_port_in[p2], s_cover_in[p2]);
		if (s_has_gun && detect_light())
			t->input_latch[p1] |= 0x40;
	}
	t->input_strobe[side] = data;
}
static uint8_t in0_r(int side)
{
	const int p1 = 2 * side;
	if (t->input_strobe[side] & 1) {
		t->input_latch[p1] = prd(s_port_in[p1], s_cover_in[p1]);
		if (s_has_gun && detect_light())
			t->input_latch[p1] |= 0x40;
	}
	uint8_t ret = (uint8_t)(t->input_latch[p1] & 1);
	t->input_latch[p1] >>= 1;
	ret |= (uint8_t)prd(s_port_coins[side], s_cover_coins[side]);
	ret |= (uint8_t)((prd(s_port_dsw[side], s_cover_dsw[side]) & 3) << 3);
	ret |= (uint8_t)(side << 7);
	return ret;
}
static uint8_t in1_r(int side)
{
	if (s_kind == K_DUAL && side == 1)
		t->wd = WD_CYCLES;   // (watchdog_reset)
	const int p2 = 2 * side + 1;
	if (t->input_strobe[side] & 1)
		t->input_latch[p2] = prd(s_port_in[p2], s_cover_in[p2]);
	uint8_t ret = (uint8_t)(t->input_latch[p2] & 1);
	t->input_latch[p2] >>= 1;
	ret |= (uint8_t)(prd(s_port_dsw[side], s_cover_dsw[side]) & ~3u);
	return ret;
}

// ---- banking ----
static void map_prg(void)
{
	for (int i = 0; i < 4; i++) {
		const uint32_t base = (uint32_t)t->prg_bank[i] * 0x2000u;
		for (int p = 0; p < 0x20; p++)
			s_cpu[0].rpage[0x80 + i * 0x20 + p] = base + 0x2000 <= s_prg_size ? s_prg + base + (uint32_t)p * 256 : NULL;
	}
}
static void prg32(int bank)
{
	bank = (bank << 2) & (int)(s_prg_chunks - 1);
	for (int i = 0; i < 4; i++)
		t->prg_bank[i] = (uint8_t)(bank + i);
	map_prg();
}
static void prg16(int slot, int bank)
{
	bank = (bank << 1) & (int)(s_prg_chunks - 1);
	slot = (slot & 1) << 1;
	for (int i = 0; i < 2; i++)
		t->prg_bank[slot + i] = (uint8_t)(bank + i);
	map_prg();
}
static void prg8(int slot, int bank)
{
	t->prg_bank[slot & 3] = (uint8_t)(bank & (int)(s_prg_chunks - 1));
	map_prg();
}
static void map_chr(void)
{
	ppu_sync();
	if (s_kind == K_UNI) {
		for (int i = 0; i < 8; i++)
			s_ppu[0].chr[i] = s_gfx[0] ? s_gfx[0] + (uint32_t)t->chr_bank[0][i] * 0x400 : t->chr_ram + i * 0x400;
	} else if (s_kind == K_DUAL) {
		for (int s = 0; s < 2; s++)
			for (int i = 0; i < 8; i++) {
				const uint32_t off = (uint32_t)t->chr_bank[s][0] * 0x2000 + (uint32_t)i * 0x400;
				s_ppu[s].chr[i] = off + 0x400 <= s_gfx_size[s] ? s_gfx[s] + off : NULL;
			}
	} else
		for (int i = 0; i < 8; i++)
			s_ppu[0].chr[i] = s_gfx[0] + (uint32_t)t->chr_bank[0][0] * 0x2000 + (uint32_t)i * 0x400;
}
static void vrom_bank(int start, int count, int vrom_start)   // v_set_videorom_bank
{
	vrom_start &= (int)(s_chr_chunks - 1);
	for (int i = 0; i < count; i++)
		t->chr_bank[0][i + start] = (uint8_t)(vrom_start + i);
	map_chr();
}

// ---- the mappers ----
static void vsnormal_w(uint8_t data)
{
	vrom_bank(0, 8, (data & 4) ? 8 : 0);
	in0_w(0, data);
}
static void konami_w(uint16_t a, uint8_t data)
{
	const int reg = (a >> 12) & 7;
	switch (reg) {
	case 0: case 2: case 4: prg8(reg >> 1, data); break;
	case 6: vrom_bank(0, 4, data * 4); break;
	case 7: vrom_bank(4, 4, data * 4); break;
	}
}
static void drmario_w(uint16_t a, uint8_t data)
{
	if (data & 0x80) {
		t->mmc1_shiftcount = 0;
		t->mmc1_prg16k = 1;
		t->mmc1_switchlow = 1;
		return;
	}
	t->mmc1_shiftreg = (uint8_t)((t->mmc1_shiftreg >> 1) | (data & 1) << 4);
	t->mmc1_shiftcount = (uint8_t)((t->mmc1_shiftcount + 1) % 5);
	if (t->mmc1_shiftcount)
		return;
	switch ((a >> 13) & 3) {
	case 0:
		t->mmc1_chr4k = (t->mmc1_shiftreg & 0x10) != 0;
		t->mmc1_prg16k = (t->mmc1_shiftreg & 0x08) != 0;
		t->mmc1_switchlow = t->mmc1_shiftreg & 0x04;
		break;
	case 1:
		if (t->mmc1_chr4k)
			vrom_bank(0, 4, t->mmc1_shiftreg * 4);
		else
			vrom_bank(0, 8, (t->mmc1_shiftreg & ~1) * 4);
		break;
	case 2:
		if (t->mmc1_chr4k)
			vrom_bank(4, 4, t->mmc1_shiftreg * 4);
		break;
	case 3:
		if (t->mmc1_prg16k)
			prg16(!t->mmc1_switchlow, t->mmc1_shiftreg);
		else
			prg32(t->mmc1_shiftreg >> 1);
		break;
	}
}
static void vs108_w(uint16_t a, uint8_t data)
{
	switch ((a - 0x8000) & 0x6001) {
	case 0x0000: t->reg108 = data & 7; break;
	case 0x0001:
		switch (t->reg108) {
		case 0: case 1: vrom_bank(t->reg108 * 2, 2, data); break;
		case 2: case 3: case 4: case 5: vrom_bank(t->reg108 + 2, 1, data); break;
		case 6: case 7: prg8(t->reg108 - 6, data); break;
		}
		break;
	}
}
static void sunsoft3_w(uint16_t a, uint8_t data)
{
	const int off = a - 0x8000;
	switch (off & 0x7800) {
	case 0x0800: case 0x1800: case 0x2800: case 0x3800: vrom_bank((off >> 11) & 6, 2, data * 2); break;
	case 0x7800: prg16(0, data); break;
	}
}
static uint8_t prot_seq(int offset, const uint8_t *data)   // rbibb / tkoboxng '127' / '128'
{
	if (offset == 0) {
		t->prot_index = 0;
		return 0;
	}
	return data[(t->prot_index++) & 0x1f];
}
static const uint8_t s_rbibb_prot[32] = {
	0xff, 0xfd, 0xf5, 0xf4, 0xb4, 0xb4, 0xa6, 0x2e, 0x2f, 0x6f, 0x6f, 0x7d, 0xd5, 0xd4, 0x94, 0x94,
	0x86, 0x2e, 0x2f, 0x6f, 0x6b, 0x79, 0xd1, 0xd0, 0x92, 0x92, 0x8d, 0x65, 0x64, 0x34, 0xb0, 0xa2 };
static const uint8_t s_tko_prot[32] = {
	0xff, 0xbf, 0xb7, 0x97, 0x97, 0x17, 0x57, 0x4f, 0x6f, 0x6b, 0xeb, 0xa9, 0xb1, 0x90, 0x94, 0x14,
	0x56, 0x4e, 0x6f, 0x6b, 0xeb, 0xa9, 0xb1, 0x90, 0xd4, 0x5c, 0x3e, 0x26, 0x87, 0x83, 0x13, 0x00 };

// ---- the CPUs' buses ----
static int64_t now(int side) { return s_cpu[side].cycles; }

static void apu_irq_cb(void *ctx, int state)
{
	const int side = (int)(intptr_t)ctx;
	t->apu_irq[side] = (uint8_t)state;
	m6502_set_irq(&s_cpu[side], t->apu_irq[side] || t->irq_from[side]);
}
static void set_irq_from(int side, int state)
{
	t->irq_from[side] = (uint8_t)state;
	m6502_set_irq(&s_cpu[side], t->apu_irq[side] || t->irq_from[side]);
}

static uint8_t bus_read(void *ctx, uint16_t a)
{
	const int side = (int)(intptr_t)ctx;
	if (a < 0x2000) {
		if (s_init == I_BNGLNGBY && side == 0 && a == 0x0231)
			return t->ret;
		return t->ram[side][a & 0x7ff];
	}
	if (a < 0x4000) {
		ppu_sync();
		return ppu_read(&s_ppu[side], a & 7);
	}
	if (a < 0x4020) {
		if (a == 0x4015)
			return nesapu_status_r(&s_apu[side], now(side));
		if (a == 0x4016) return in0_r(side);
		if (a == 0x4017) return in1_r(side);
		return 0;
	}
	if (a < 0x6000) {
		if (side == 0) {
			if (s_init == I_RBIBB && (a == 0x5600 || a == 0x5601 || a == 0x5e00 || a == 0x5e01))
				return prot_seq(a & 1, s_rbibb_prot);
			if (s_init == I_TKO && (a == 0x5e00 || a == 0x5e01))
				return prot_seq(a & 1, s_tko_prot);
			if (s_init == I_SUPXEVS) {
				if (a == 0x54ff) { t->prot_index ^= 1; return 0x05; }
				if (a == 0x5678) return t->prot_index ? 0x01 : 0x00;
				if (a == 0x578f) return t->prot_index ? 0x89 : 0xd1;
				if (a == 0x5567) return t->prot_index ? 0x37 : 0x3e;
			}
		}
		return t->coin[0];   // vsnes_coin_counter_r (one m_coin for both sides)
	}
	if (a < 0x8000)
		return t->nvram[a & 0x7ff];
	// (unmapped ROM pages)
	if (side == 1)
		return a < s_sub_size ? s_sub[a] : 0;
	return 0;
}

static void sprite_dma(int side, uint8_t page)
{
	ppu_sync();
	const uint16_t base = (uint16_t)(page << 8);
	for (int i = 0; i < 0x100; i++) {
		const uint16_t a = (uint16_t)(base + i);
		const uint8_t *pg = s_cpu[side].rpage[a >> 8];
		const uint8_t v = pg ? pg[a & 0xff] : bus_read((void *)(intptr_t)side, a);
		ppu_write(&s_ppu[side], 4, v);
	}
	s_cpu[side].cycles += 513;
}

static void bus_write(void *ctx, uint16_t a, uint8_t v)
{
	const int side = (int)(intptr_t)ctx;
	if (a < 0x2000) {
		if (s_init == I_BNGLNGBY && side == 0 && a == 0x0231) {   // set_bnglngby_irq_w
			t->ret = v;
			set_irq_from(0, (v & 2) != 0);
			return;
		}
		t->ram[side][a & 0x7ff] = v;
		return;
	}
	if (a < 0x4000) {
		ppu_sync();
		ppu_write(&s_ppu[side], a & 7, v);
		return;
	}
	if (a < 0x4020) {
		if (a <= 0x4013 || a == 0x4015 || a == 0x4017)
			nesapu_write(&s_apu[side], now(side), a & 0x1f, v);
		else if (a == 0x4014)
			sprite_dma(side, v);
		else if (a == 0x4016) {
			if (s_kind == K_DUAL) {   // vsdual_vrom_banking_w
				t->chr_bank[side][0] = (v >> 2) & 1;
				map_chr();
				set_irq_from(side ^ 1, !(v & 2));
				in0_w(side, v);
			} else if (s_init == I_GSHOE) {   // vsgshoe_gun_in0_w
				t->prg_bank[0] = (v >> 2) & 1;
				map_prg();
				vsnormal_w(v);
			} else if (s_init == I_NORMAL || s_init == I_GUN || s_init == I_BNGLNGBY)
				vsnormal_w(v);
			else
				in0_w(side, v);
		}
		return;
	}
	if (a < 0x6000) {
		t->coin[0] = v;
		return;
	}
	if (a < 0x8000) {
		t->nvram[a & 0x7ff] = v;
		return;
	}
	if (side == 0)
		switch (s_init) {
		case I_KONAMI: konami_w(a, v); break;
		case I_DRMARIO: drmario_w(a, v); break;
		case I_VRAM: prg16(0, v); break;
		case I_108: case I_RBIBB: case I_SUPXEVS: case I_TKO: case I_FDF: vs108_w(a, v); break;
		case I_PLATOON: sunsoft3_w(a, v); break;
		default: break;
		}
}

static uint8_t apu_mem_read(void *ctx, uint16_t a)
{
	const int side = (int)(intptr_t)ctx;
	const uint8_t *pg = s_cpu[side].rpage[a >> 8];
	return pg ? pg[a & 0xff] : bus_read(ctx, a);
}

// ---- the bootleg ----
static uint8_t bl_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x1000) return t->ram[0][a & 0x7ff];
	if (a >= 0x2000 && a < 0x4000) {
		if ((a & 7) == 7) {   // smbbl_ppu_data_r: the CPU reads the upper CHR bank
			t->chr_bank[0][0] = 1;
			map_chr();
			const uint8_t d = ppu_read(&s_ppu[0], 7);
			t->chr_bank[0][0] = 0;
			map_chr();
			return d;
		}
		return ppu_read(&s_ppu[0], a & 7);
	}
	if (a == 0x4016) return in0_r(0);
	if (a == 0x4017) return in1_r(0);
	if (a >= 0x6000 && a < 0x7000) return t->nvram[a & 0x7ff];
	if (a >= 0x8000) return s_prg[a];
	return 0;
}
static void bl_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x1000) t->ram[0][a & 0x7ff] = v;
	else if (a >= 0x2000 && a < 0x4000) ppu_write(&s_ppu[0], a & 7, v);
	else if (a >= 0x4000 && a < 0x4010) {   // smbbl_6502_sn_w
		t->bl_offset = a & 0xf;
		t->bl_data = v;
		t->z80_nmi = 1;
		t->halt = 1;
		z80_gen_nmi(&s_z80);
	} else if (a == 0x4016) in0_w(0, v);
	else if (a == 0x4020) t->coin[0] = v;
	else if (a >= 0x6000 && a < 0x7000) t->nvram[a & 0x7ff] = v;
}
static uint8_t blz_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_sub_size ? s_sub[a] : 0;
	if (a < 0x4000) return t->zram[a & 0x7ff];
	if (a < 0x6000) {   // smbbl_z80_data_r
		t->bl_latched = s_ppu[0].scanline;
		t->z80_irq = 0;
		return t->bl_data;
	}
	if (!(a & 1)) {   // smbbl_z80_address_r
		t->z80_nmi = 0;
		t->halt = 0;
	}
	return (uint8_t)(0xf0 | t->bl_offset);
}
static void blz_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x4000) t->zram[a & 0x7ff] = v;
	else if (a >= 0x6000 && !(a & 4)) {
		if (a & 1) sn76496_write(&s_sn[0], v);
		if (a & 2) sn76496_write(&s_sn[1], v);
	}
}
static uint8_t blz_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void blz_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- video ----
static void draw_cross(int side, int cx, int cy)
{
	const int w = s_nsides * PPU_W;
	for (int d = -6; d <= 6; d++) {
		const int x = side * PPU_W + cx + d, y = cy + d * 0;
		if (x >= 0 && x < w && cy >= 0 && cy < PPU_H)
			rbx_video.bitmap[cy * rbx_video.pitch + x] = (uint16_t)s_npens;
		const int yy = cy + d;
		if (yy >= 0 && yy < PPU_H && cx >= 0 && cx < PPU_W)
			rbx_video.bitmap[yy * rbx_video.pitch + side * PPU_W + cx] = (uint16_t)s_npens;
		(void)y;
	}
}

static void vs_render(void)
{
	uint32_t *pal = rbx_video.palette;
	memcpy(pal, s_pens, sizeof(uint32_t) * 512);
	if (s_nsides > 1)
		memcpy(pal + 512, s_pens2, sizeof(uint32_t) * 512);
	pal[s_npens] = 0xffffff;
	for (int s = 0; s < s_nsides; s++)
		for (int y = 0; y < PPU_H; y++) {
			uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch + s * PPU_W;
			const uint16_t *src = s_snap->fb[s] + y * PPU_W;
			const uint16_t add = (uint16_t)(s * 512);
			for (int x = 0; x < PPU_W; x++)
				d[x] = (uint16_t)(src[x] + add);
		}
	if (s_has_gun)
		draw_cross(0, s_snap->gunx, s_snap->guny);
}

static void vblank_capture(void)
{
	ppu_sync();
	rbx_video_wait_idle();
	memcpy(s_snap->fb, t->fb, sizeof(t->fb));
	s_snap->gunx = t->gunx;
	s_snap->guny = t->guny;
	rbx_video_frame_done();
}

// ---- init ----
static void rgb_pens(uint32_t *pens, const uint8_t *pal)   // ppu2c0x_rgb_device::init_palette_tables
{
	for (int e = 0; e < 8; e++)
		for (int c = 0; c < 64; c++) {
			const int r = (e & 1) ? 7 : pal[c * 3], g = (e & 2) ? 7 : pal[c * 3 + 1], b = (e & 4) ? 7 : pal[c * 3 + 2];
			const uint32_t R = (uint32_t)((r << 5) | (r << 2) | (r >> 1)), G = (uint32_t)((g << 5) | (g << 2) | (g >> 1)),
			               B = (uint32_t)((b << 5) | (b << 2) | (b >> 1));
			pens[e * 64 + c] = R << 16 | G << 8 | B;
		}
}

static void cpu_setup(int side)
{
	m6502_t *c = &s_cpu[side];
	m6502_init(c, M6502_NMOS);
	c->nodecimal = s_kind != K_SMBBL;
	c->ctx = (void *)(intptr_t)side;
	if (s_kind == K_SMBBL) {
		c->read = bl_read;
		c->write = bl_write;
		for (int p = 0x80; p < 0x100; p++)
			c->rpage[p] = s_prg + p * 256;
		for (int p = 0; p < 0x10; p++) {
			c->rpage[p] = t->ram[0] + (p & 7) * 256;
			c->wpage[p] = t->ram[0] + (p & 7) * 256;
		}
		return;
	}
	c->read = bus_read;
	c->write = bus_write;
	for (int p = 0; p < 0x20; p++) {
		if (!(s_init == I_BNGLNGBY && side == 0 && p == 0x02)) {
			c->rpage[p] = t->ram[side] + (p & 7) * 256;
			c->wpage[p] = t->ram[side] + (p & 7) * 256;
		}
	}
	for (int p = 0x60; p < 0x80; p++)
		c->rpage[p] = c->wpage[p] = t->nvram + (p & 7) * 256;
	if (side == 1) {
		for (int p = 0x80; p < 0x100; p++)
			c->rpage[p] = (uint32_t)p * 256 + 256 <= s_sub_size ? s_sub + p * 256 : NULL;
	} else if (!s_banked) {
		for (int p = 0x80; p < 0x100; p++)   // (map 0x8000-0xffff to the "prg" region, mirrored)
			c->rpage[p] = s_prg + (((uint32_t)p - 0x80) * 256) % s_prg_size;
	}
}

static void vs_soft_reset(void)   // (machine reset: the CPUs, APUs, input latches; RAM and the PPUs kept)
{
	memset(t->input_latch, 0, sizeof(t->input_latch));
	memset(t->input_strobe, 0, sizeof(t->input_strobe));
	for (int s = 0; s < s_nsides; s++) {
		m6502_reset(&s_cpu[s]);
		if (s_kind != K_SMBBL)
			nesapu_reset(&s_apu[s], s_cpu[s].cycles);
	}
	if (s_kind == K_SMBBL) {
		z80_init(&s_z80);
		s_z80.read_byte = blz_read;
		s_z80.write_byte = blz_write;
		s_z80.port_in = blz_in;
		s_z80.port_out = blz_out;
		s_z80.int_data = 0xff;
	}
	t->wd = WD_CYCLES;
}

static void vs_reset(void)
{
	ppu_sync();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->first = 1;
	t->gunx = 0x80;
	t->guny = 0x80;
	for (int s = 0; s < s_nsides; s++) {
		cpu_setup(s);
		ppu_reset(&s_ppu[s]);
		if (s_kind != K_SMBBL) {
			const int div = APU_DIV;
			nesapu_init(&s_apu[s], div, 16384);   // (0.50 of the APU's 0 .. 1)
			s_apu[s].mem_read = apu_mem_read;
			s_apu[s].irq = apu_irq_cb;
			s_apu[s].ctx = (void *)(intptr_t)s;
		}
	}
	// the banks (the inits)
	if (s_banked) {
		for (int i = 0; i < 4; i++)
			t->prg_bank[i] = (uint8_t)(s_prg_chunks - 4 + (uint32_t)i);
		map_prg();
	}
	if (s_kind == K_UNI && s_gfx[0])
		vrom_bank(0, 8, 0);
	map_chr();
	if (s_kind == K_SMBBL) {
		sn76496_reset(&s_sn[0]);
		sn76496_reset(&s_sn[1]);
	}
	vs_soft_reset();
}

static void vs_exit(void);

static int vs_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	s_kind = !strcmp(mach, "vsdual") ? K_DUAL : !strcmp(mach, "vs_smbbl") ? K_SMBBL : K_UNI;
	s_nsides = s_kind == K_DUAL ? 2 : 1;
	static const char *const inits[] = { "", "vsnormal", "vsgun", "vskonami", "vsgshoe", "drmario", "vsvram", "vs108", "rbibb",
	                                     "supxevs", "tkoboxng", "vsfdf", "platoon", "bnglngby", "vsdual" };
	s_init = I_NONE;
	for (int i = 0; i < (int)(sizeof(inits) / sizeof(inits[0])); i++)
		if (!strcmp(init, inits[i]))
			s_init = i;
	s_has_gun = s_init == I_GUN || s_init == I_GSHOE || s_init == I_FDF;
	s_banked = s_init == I_KONAMI || s_init == I_GSHOE || s_init == I_DRMARIO || s_init == I_VRAM || s_init == I_108 ||
	           s_init == I_RBIBB || s_init == I_SUPXEVS || s_init == I_TKO || s_init == I_FDF || s_init == I_PLATOON;
	s_prg = rbx_region_opt(s_kind == K_SMBBL ? "maincpu" : "prg", &s_prg_size);
	s_sub = rbx_region_opt("sub", &s_sub_size);
	s_gfx[0] = rbx_region_opt("gfx1", &s_gfx_size[0]);
	s_gfx[1] = rbx_region_opt("gfx2", &s_gfx_size[1]);
	if (!s_prg || (s_kind != K_UNI && !s_sub) || (s_kind == K_DUAL && (!s_gfx[0] || !s_gfx[1])) || (s_kind == K_SMBBL && !s_gfx[0])) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_prg_chunks = s_prg_size / 0x2000;
	s_chr_chunks = s_gfx[0] ? s_gfx_size[0] / 0x400 : 8;
	// the PPUs
	int security = 0;
	if (!strcmp(mach, "jajamaru")) security = 0x1b;
	else if (!strcmp(mach, "mightybj")) security = 0x3d;
	else if (!strcmp(mach, "vsgshoe")) security = 0x1c;
	else if (!strcmp(mach, "topgun")) security = 0x1b;
	for (int s = 0; s < 2; s++) {
		ppu2c0x_t *p = &s_ppu[s];
		memset(p, 0, sizeof(*p));
		p->security = security;
		p->clone = s_kind == K_SMBBL;
		p->lines = p->clone ? BL_LINES : LINES;
		p->vblank_first = p->clone ? 240 : 241;
		p->nt = t->nt[s];
		p->nt_mask = p->clone ? 0x7ff : 0xfff;
		p->chr_ram = s_kind == K_UNI && !s_gfx[0];
		p->bitmap = t->fb[s];
	}
	// the palettes
	if (s_kind == K_SMBBL) {
		uint32_t hs, ls;
		const uint8_t *hi = rbx_region_opt("ppu1:palette:nib_high", &hs), *lo = rbx_region_opt("ppu1:palette:nib_low", &ls);
		if (!hi || !lo || hs < 0x100 || ls < 0x100) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		for (int n = 0; n < 128; n++) {   // ppu2c04_clone_device::init_palette_tables
			const uint8_t c = (uint8_t)(((hi[n | 0x80] & 0x0f) << 4) | (lo[n | 0x80] & 0x0f));
			const int r = (c & 1) << 2 | ((c >> 1) & 1) << 1 | ((c >> 2) & 1);
			const int gg = ((c >> 3) & 1) << 2 | ((c >> 4) & 1) << 1 | ((c >> 5) & 1);
			const int b = ((c >> 6) & 1) << 1 | ((c >> 7) & 1);
			s_pens[n] = (uint32_t)((r << 5) | (r << 2) | (r >> 1)) << 16 | (uint32_t)((gg << 5) | (gg << 2) | (gg >> 1)) << 8 |
			            (uint32_t)(b * 0x55);
		}
		for (int n = 128; n < 512; n++)
			s_pens[n] = 0;
	} else {
		for (int s = 0; s < s_nsides; s++) {
			uint32_t ps;
			const uint8_t *pal = rbx_region_opt(s ? "ppu2:palette" : "ppu1:palette", &ps);
			if (!pal || ps < 0xc0) {
				rbx_fail("%s: ROM regions missing", g->set);
				return -1;
			}
			rgb_pens(s ? s_pens2 : s_pens, pal);
		}
	}
	s_npens = s_nsides * 512;
	s_snap = calloc(1, sizeof(*s_snap));
	const uint32_t rate = s_kind == K_SMBBL ? 62500 : nesapu_rate(CPU_CLOCK, APU_DIV);
	s_mix_cap = (int)(rate / 50) + 512;
	for (int s = 0; s < 2; s++)
		s_mix[s] = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	const int aud = s_kind == K_DUAL ? rbx_audio_setup_stereo(rate) : rbx_audio_setup(rate);
	if (!s_snap || !s_mix[0] || !s_mix[1] || aud || rbx_video_setup(s_nsides * PPU_W, PPU_H, s_npens + 1)) {
		rbx_fail("%s: out of memory", g->set);
		vs_exit();
		return -1;
	}
	if (s_kind == K_SMBBL) {
		sn76496_init(&s_sn[0], BL_CLOCK, SN76489_CONFIG, 128, 16, 0);
		sn76496_init(&s_sn[1], BL_CLOCK * 2, SN76489_CONFIG, 128, 32, 0);
	}
	// the ports
	static const char *const in_names[4] = { "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 4; i++)
		s_port_in[i] = rbx_port_find(in_names[i]);
	s_port_coins[0] = rbx_port_find("COINS1");
	s_port_coins[1] = rbx_port_find("COINS2");
	s_port_dsw[0] = rbx_port_find("DSW0");
	s_port_dsw[1] = rbx_port_find("DSW1");
	{
		const char *names[10] = { "IN0", "IN1", "IN2", "IN3", "COINS1", "COINS2", "DSW0", "DSW1", NULL, NULL };
		uint32_t *covers[8] = { &s_cover_in[0], &s_cover_in[1], &s_cover_in[2], &s_cover_in[3], &s_cover_coins[0], &s_cover_coins[1],
		                        &s_cover_dsw[0], &s_cover_dsw[1] };
		for (int i = 0; i < 8; i++) {
			*covers[i] = 0;
			for (int k = 0; g->ports[k].tag; k++)
				if (!strcmp(g->ports[k].tag, names[i]))
					for (int f = g->ports[k].first; f < g->ports[k].first + g->ports[k].count; f++)
						*covers[i] |= g->fields[f].mask;
		}
	}
	rq_clear();
	s_rpending = 0;
	if (s_kind != K_SMBBL) {
		rbx_aux2_set_job(render_job);
		rbx_aux2_set_spin(100);
	}
	vs_reset();
	return 0;
}

static void vs_exit(void)
{
	rbx_aux2_set_job(NULL);
	s_rpending = 0;
	rq_clear();
	rbx_video_wait_idle();
	for (int s = 0; s < 2; s++) {
		free(s_mix[s]);
		s_mix[s] = NULL;
	}
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

// ---- the frame ----
static void run_side(int side, int64_t target)
{
	ppu2c0x_t *p = &s_ppu[side];
	if (p->nmi_due >= 0) {   // (nmi_tick: 4 CPU clocks after the vblank starts)
		const int64_t at = s_lstart[side] + p->nmi_due;
		if (at <= target) {
			m6502_run_until(&s_cpu[side], at);
			m6502_set_nmi(&s_cpu[side], 1);
			m6502_set_nmi(&s_cpu[side], 0);
			p->nmi_due = -1;
		}
	}
	m6502_run_until(&s_cpu[side], target);
}

static void guns(void)
{
	if (!s_has_gun)
		return;
	int x, y;   // (the frontend's aim, else the moves)
	if (!rbx_gun_abs(1, RBX_IPT_LIGHTGUN_X, &x))
		x = t->gunx + rbx_analog_dpad(1, RBX_IPT_LIGHTGUN_X, 4);
	if (!rbx_gun_abs(1, RBX_IPT_LIGHTGUN_Y, &y))
		y = t->guny + rbx_analog_dpad(1, RBX_IPT_LIGHTGUN_Y, 4);
	t->gunx = x < 0 ? 0 : x > 255 ? 255 : x;
	t->guny = y < 0 ? 0 : y > 239 ? 239 : y;
}

static void vs_frame_bl(void)
{
	rbx_audio.frame_mhz = BL_FRAME_MHZ;
	static int32_t a[256], b[256];
	for (int line = 0; line < BL_LINES; line++) {
		if (!t->first) {
			ppu2c0x_t *p = &s_ppu[0];
			if (!(t->bl_latched & 0x40))   // smbbl_scanline_cb
				t->z80_irq = ((p->scanline + 1) >> 6) & 1;
			if (ppu_scanline_tick(p, 1))
				p->nmi_due = 4;
		}
		t->first = 0;
		s_line = line;
		if (line == 240)
			vblank_capture();
		const int cyc = rbx_line_cycles(&t->cpu_frac, BL_CLOCK, BL_FRAME_MHZ, BL_LINES);
		s_lstart[0] = s_cpu[0].cycles;
		const int64_t end = s_lstart[0] + cyc;
		for (int k = 1; k <= 4; k++) {   // (the 6502 and the Z80 in steps: the sound handshake halts the 6502)
			const int64_t to = s_lstart[0] + (int64_t)cyc * k / 4;
			s_cpu[0].halted = t->halt;
			run_side(0, to);
			if (s_cpu[0].cycles < to)
				s_cpu[0].cycles = to;
			z80_run(&s_z80, s_z80.cyc + (unsigned long)(cyc * k / 4 - cyc * (k - 1) / 4), &t->z80_irq, 0);
		}
		(void)end;
		const uint32_t sc = (uint32_t)rbx_line_cycles(&t->sn_frac, BL_CLOCK, BL_FRAME_MHZ, BL_LINES);
		memset(a, 0, 64 * sizeof(int32_t));
		memset(b, 0, 64 * sizeof(int32_t));
		const int n = sn76496_render(&s_sn[0], sc, a, 64);
		const int m = sn76496_render(&s_sn[1], sc * 2, b, 64);
		for (int i = 0; i < n; i++)
			rbx_audio_put(a[i] + (m > 0 ? b[i * m / n] : 0));
	}
	s_cpu[0].halted = 0;
	t->frame++;
}

static void vs_frame(void)
{
	guns();
	if (s_kind == K_SMBBL) {
		vs_frame_bl();
		return;
	}
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int s = 0; s < s_nsides; s++) {
		s_apu[s].out = s_mix[s];
		s_apu[s].out_cap = s_mix_cap;
		s_apu[s].out_n = 0;
	}
	for (int line = 0; line < LINES; line++) {
		for (int s = 0; s < s_nsides; s++)
			if (s_ppu[s].scanline >= PPU_H - 1)   // (a tick past the visible lines: the status, the scroll)
				ppu_sync();
		if (!t->first) {
			for (int s = 0; s < s_nsides; s++) {
				const int sl = s_ppu[s].scanline;
				if (sl < PPU_H) {   // (the line drawn on the worker; the tick's other half here)
					s_rq[s][s_rq_head[s] & 255] = sl;
					__atomic_store_n(&s_rq_head[s], s_rq_head[s] + 1, __ATOMIC_RELEASE);
					s_rpending = 1;
				}
				if (ppu_scanline_tick(&s_ppu[s], 0))
					s_ppu[s].nmi_due = 4;
			}
			if (s_rpending)
				rbx_aux2_kick();
		}
		t->first = 0;
		s_line = line;
		if (line == 240)
			vblank_capture();
		const int cyc = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		for (int s = 0; s < s_nsides; s++)
			s_lstart[s] = s_cpu[s].cycles;
		if (s_nsides == 1)
			run_side(0, s_lstart[0] + cyc);
		else {   // (perfect quantum: both CPUs in steps of a few clocks)
			for (int k = 1; k <= 16; k++) {
				const int64_t d = (int64_t)cyc * k / 16;
				s_side = 0;
				run_side(0, s_lstart[0] + d);
				s_side = 1;
				run_side(1, s_lstart[1] + d);
			}
			t->wd -= cyc;
			if (t->wd <= 0)
				vs_soft_reset();
		}
		for (int s = 0; s < s_nsides; s++)
			nesapu_run(&s_apu[s], s_cpu[s].cycles);
	}
	ppu_sync();
	const int n = s_apu[0].out_n;
	if (s_nsides == 1)
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[0][i]);
	else
		for (int i = 0; i < n; i++)
			rbx_audio_put_stereo(s_mix[0][i], i < s_apu[1].out_n ? s_mix[1][i] : 0);
	t->frame++;
}

static int vs_state(void *ctx, int load)
{
	ppu_sync();
	int rc = rbx_state_io(ctx, "vs", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	for (int s = 0; s < s_nsides; s++) {
		char tag[32];
		snprintf(tag, sizeof(tag), "vs_cpu%d", s);
		rc |= rbx_state_io(ctx, tag, &s_cpu[s], M6502_STATE_SIZE);
		snprintf(tag, sizeof(tag), "vs_ppu%d", s);
		rc |= rbx_state_io(ctx, tag, (uint8_t *)&s_ppu[s] + PPU_STATE_OFFSET, (uint32_t)PPU_STATE_SIZE);
		if (s_kind != K_SMBBL) {
			snprintf(tag, sizeof(tag), "vs_apu%d", s);
			nesapu_state_floats(&s_apu[s], 1);
			rc |= rbx_state_io(ctx, tag, (uint8_t *)&s_apu[s] + NESAPU_STATE_OFFSET, (uint32_t)NESAPU_STATE_SIZE);
			nesapu_state_floats(&s_apu[s], 0);
		}
	}
	if (s_kind == K_SMBBL) {
		z80 c = s_z80;
		rc |= rbx_state_io(ctx, "vs_z80", &c, sizeof(c));
		if (!rc && load) {
			c.read_byte = blz_read;
			c.write_byte = blz_write;
			c.port_in = blz_in;
			c.port_out = blz_out;
			c.userdata = NULL;
			c.read_map = NULL;
			c.op_rom = NULL;
			s_z80 = c;
		}
		rc |= rbx_state_io(ctx, "vs_sn0", &s_sn[0], (uint32_t)sn76496_state_size());
		rc |= rbx_state_io(ctx, "vs_sn1", &s_sn[1], (uint32_t)sn76496_state_size());
	}
	if (!rc && load) {
		if (s_banked)
			map_prg();
		map_chr();
	}
	return rc ? -1 : 0;
}

static int vs_save(void *ctx) { return vs_state(ctx, 0); }
static int vs_load(void *ctx) { return vs_state(ctx, 1); }
static int vs_supported(const char *machine)
{
	static const char *const ok[] = { "vsnes", "jajamaru", "mightybj", "topgun", "vsgshoe", "vsdual", "vs_smbbl" };
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_vsnes = { "Nintendo VS. System", vs_init, vs_exit, vs_reset, vs_frame, vs_save, vs_load, vs_supported,
                                   vs_render, NULL };
