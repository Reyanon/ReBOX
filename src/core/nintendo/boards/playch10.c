/*  Nintendo PlayChoice-10. Ported from MAME src/mame/nintendo/playch10.cpp (BSD-3-Clause, copyright-holders: Ernesto
    Corvi, Brad Oliver), with the RP5H01 security counter (src/mame/nintendo/rp5h01.cpp, BSD-3-Clause, Nicola Salmoria),
    the RP2A03G (src/devices/cpu/m6502/rp2a03.cpp, BSD-3-Clause, Olivier Galibert: a 6502 without decimal mode, and
    its NES_APU: sound/nes_apu.c with the noise's short mode), the RP2C03B PPU (video/ppu2c0x.c) and the light gun's
    photodiode (src/devices/bus/nes_ctrl/zapper_sensor.cpp, BSD-3-Clause, kmg).
    The BIOS: a Z80 at 4 MHz with its RAM, the instruction screen's tilemap and the two LS259 latches (the cartridge
    CPU's reset and halt, the controller mask, the display mask, the sound mute, the NMI / watchdog at the top screen's
    vblank). The cartridge: the RP2A03G at 1.79 MHz and the PPU, the boards' mappers as MAME has them (A: CHR banks,
    B: UNROM, C: CHR banks, D / F / K: MMC1, E: MMC2 with its PPU latch, G / H: MMC3 with the scanline IRQ, i: AOROM).
    One screen is shown: the game's (the bottom monitor), the BIOS's (the top monitor) while the game is masked.
    The cartridge CPU's reset and halt from the Z80 take effect at the Z80's time on the cartridge CPU's clock.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cheat_cpu.h"
#include "../../cpu/m6502/m6502.h"
#include "../../cpu/z80/z80.h"
#include "../sound/nes_apu.h"
#include "../video/ppu2c0x.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 1789773        // NTSC_APU_CLOCK
#define Z80_CLOCK 4000000
#define FRAME_MHZ 60000          // the screens' 60 Hz
#define LINES 262
#define APU_DIV 8

enum { B_STD, B_A, B_B, B_C, B_D, B_D2, B_E, B_F, B_F2, B_G, B_H, B_I, B_K };
enum { M_VERT, M_HORZ, M_LOW, M_HIGH, M_4SCREEN };

// ---- configuration ----
static int s_board, s_gun, s_banked, s_wram, s_has_vram, s_has_cartnt, s_init_mirroring;
static uint8_t *s_bios, *s_prg, *s_vrom, *s_rp5;
static uint32_t s_prg_size, s_vrom_size, s_prg_chunks;
static uint8_t *s_chars;           // the BIOS characters: 1024 x 8 x 8 pixels (0..7)
static uint32_t s_pens[512 + 256 + 2];
static int s_trace, s_trace_a[4];   // (RBX_PC10_TRACE=a,b,c,d: those cartridge RAM bytes at each vblank)
static int s_bottom, s_dump_at, s_watch = -1;               // (RBX_PC10_BOTTOM: the bottom monitor only, black while masked: MAME's)
static int s_port_bios, s_port_sw1, s_port_sw2, s_port_p[2], s_port_trig;
static m6502_t s_cpu;
static z80 s_z80;
static nesapu_t s_apu;
static ppu2c0x_t s_ppu;
static int32_t *s_mix;
static int s_mix_cap;
static const uint8_t *s_zmap[256];

// ---- state ----
static struct {
	uint8_t zram[0x800], ram8w[0x800], vram[0x800];
	uint8_t cram[0x800], wram[0x2000], chr_ram[0x2000], nt_ram[0x800], cart_nt[0x800];
	uint16_t fb[PPU_W * PPU_H];
	uint8_t q[2];                   // the LS259s' outputs
	uint8_t up8w, nmi_enable, dog_di, sdcs, dispmask, int_detect, cntrl_mask, mute, cart_reset, cart_halt, cart_sel;
	uint8_t input_latch[2];
	uint8_t mirroring;              // (the init's, set again at the machine reset)
	uint8_t nt_sel[4];              // the name table pages (entry 0 / 1 of the main or the cartridge's RAM)
	uint8_t prg_bank[4];
	uint8_t chr_ram_page[8];        // 1: the page is in the CHR RAM
	uint32_t chr_off[8];
	uint8_t mmc1_shiftreg, mmc1_shiftcount, mmc1_prg16k, mmc1_chr4k, mmc1_switchlow;
	int32_t mmc2_bank[4], mmc2_latch[2];
	int32_t gboard_banks[2], gboard_command, irq_count;
	uint8_t irq_count_latch, irq_enable, map_irq, apu_irq;
	int32_t rp_counter, rp_mode;
	uint8_t rp_enabled, rp_old_reset, rp_old_clock, pad;
	int32_t gunx, guny;
	uint64_t cpu_frac, z_frac;
	int64_t zline_end;
	int32_t first;
	uint32_t frame;
	uint8_t state_end;
} *t;

static struct {
	uint16_t fb[PPU_W * PPU_H];
	uint8_t vram[0x800];
	uint8_t top, sdcs;
	int32_t gunx, guny;
} *s_snap;

// the Z80's latch writes that reach the cartridge CPU, on its clock (applied as it runs to them)
typedef struct { int64_t t; uint8_t what, v; } pc10_ev;
enum { EV_RESET, EV_HALT, EV_CNTRL };
static pc10_ev s_ev[64];
static int s_nev;
static int64_t s_lstart, s_lcyc;     // the cartridge CPU's line: its start, its clocks
static int64_t s_zlstart, s_zlcyc;   // the Z80's
static int s_line;

// ---- the RP5H01 ----
static void rp_reset(void)
{
	t->rp_counter = 0;
	t->rp_mode = 0x3f;
	t->rp_enabled = 0;
	t->rp_old_reset = 0;
	t->rp_old_clock = 0;
}
static void rp_enable_w(int state) { t->rp_enabled = state ? 0 : 1; }
static void rp_reset_w(int state)
{
	if (!t->rp_enabled)
		return;
	if (!t->rp_old_reset && state)
		t->rp_counter = 0;
	t->rp_old_reset = (uint8_t)state;
}
static void rp_clock_w(int state)
{
	if (!t->rp_enabled)
		return;
	if (t->rp_old_clock && !state)
		t->rp_counter++;
	t->rp_old_clock = (uint8_t)state;
}
static void rp_test_w(int state)
{
	if (t->rp_enabled)
		t->rp_mode = state ? 0x7f : 0x3f;
}
static int rp_counter_r(void) { return t->rp_enabled ? (t->rp_counter >> 5) & 1 : 1; }
static int rp_data_r(void)
{
	if (!t->rp_enabled)
		return 1;
	static const uint8_t blank[16] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0xff, 0xff, 0x00, 0x00 };
	const uint8_t *d = s_rp5 ? s_rp5 : blank;
	return (d[(t->rp_counter & t->rp_mode) >> 3] >> (7 - (t->rp_counter & 7))) & 1;
}

// ---- the cartridge's banks ----
static void map_prg(void)
{
	if (!s_banked)
		return;
	for (int i = 0; i < 4; i++) {
		const uint8_t *b = s_prg + (uint32_t)t->prg_bank[i] * 0x2000u;
		for (int p = 0; p < 0x20; p++)
			s_cpu.rpage[0x80 + i * 0x20 + p] = b + p * 256;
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
	s_ppu.chr_wmask = 0;
	for (int i = 0; i < 8; i++) {
		if (t->chr_ram_page[i]) {
			s_ppu.chr[i] = t->chr_ram + t->chr_off[i];
			s_ppu.chr_wmask |= (uint8_t)(1 << i);
		} else
			s_ppu.chr[i] = s_vrom ? s_vrom + t->chr_off[i] : NULL;
	}
}
static void videorom_bank(int first, int count, int bank, int size)   // pc10_set_videorom_bank
{
	if (!s_vrom)
		return;
	const int len = (int)(s_vrom_size / 0x400) / size - 1;
	bank &= len;
	for (int i = 0; i < count; i++) {
		t->chr_ram_page[i + first] = 0;
		t->chr_off[i + first] = (uint32_t)(i * 0x400 + bank * size * 0x400);
	}
	map_chr();
}
static void videoram_bank(int first, int count, int bank, int size)   // pc10_set_videoram_bank
{
	for (int i = 0; i < count; i++) {
		t->chr_ram_page[i + first] = 1;
		t->chr_off[i + first] = (uint32_t)((i * 0x400 + bank * size * 0x400) & 0x1fff);
	}
	map_chr();
}

static void map_nt(void)
{
	for (int i = 0; i < 4; i++)
		s_ppu.ntp[i] = (s_has_cartnt && i >= 2 ? t->cart_nt : t->nt_ram) + t->nt_sel[i] * 0x400;
}
static void set_mirroring(int m)   // pc10_set_mirroring
{
	const int bit = m == M_HORZ || m == M_HIGH;
	for (int i = 0; i < 4; i++)
		t->nt_sel[i] = (uint8_t)((m == M_LOW || m == M_HIGH) ? bit : (i >> bit) & 1);
	map_nt();
}

// ---- the mappers ----
static void mmc1_w(uint16_t offset, uint8_t data)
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
	const int r = t->mmc1_shiftreg;
	switch ((offset >> 13) & 3) {
	case 0: {
		static const uint8_t mirr[4] = { M_LOW, M_HIGH, M_VERT, M_HORZ };
		set_mirroring(mirr[r & 3]);
		t->mmc1_chr4k = r & 0x10;
		t->mmc1_prg16k = r & 0x08;
		t->mmc1_switchlow = r & 0x04;
		break;
	}
	case 1:
		if (s_has_vram) {
			if (t->mmc1_chr4k) videoram_bank(0, 4, r, 4);
			else videoram_bank(0, 8, r & ~1, 4);
		} else {
			if (t->mmc1_chr4k) videorom_bank(0, 4, r, 4);
			else videorom_bank(0, 8, r & ~1, 4);
		}
		break;
	case 2:
		if (t->mmc1_chr4k) {
			if (s_has_vram) videoram_bank(4, 4, r, 4);
			else videorom_bank(4, 4, r, 4);
		}
		break;
	case 3:
		if (t->mmc1_prg16k)
			prg16(!t->mmc1_switchlow, r);
		else
			prg32(r >> 1);
		break;
	}
}

static void mapper9_latch(void *ctx, uint32_t offset)
{
	(void)ctx;
	if ((offset & 0x1ff0) == 0x0fd0 && t->mmc2_latch[0] != 0xfd) {
		t->mmc2_latch[0] = 0xfd;
		videorom_bank(0, 4, t->mmc2_bank[0], 4);
	} else if ((offset & 0x1ff0) == 0x0fe0 && t->mmc2_latch[0] != 0xfe) {
		t->mmc2_latch[0] = 0xfe;
		videorom_bank(0, 4, t->mmc2_bank[1], 4);
	} else if ((offset & 0x1ff0) == 0x1fd0 && t->mmc2_latch[1] != 0xfd) {
		t->mmc2_latch[1] = 0xfd;
		videorom_bank(4, 4, t->mmc2_bank[2], 4);
	} else if ((offset & 0x1ff0) == 0x1fe0 && t->mmc2_latch[1] != 0xfe) {
		t->mmc2_latch[1] = 0xfe;
		videorom_bank(4, 4, t->mmc2_bank[3], 4);
	}
}
static void eboard_w(uint16_t offset, uint8_t data)
{
	switch (offset & 0x7000) {
	case 0x2000: prg8(0, data); break;
	case 0x3000:
		t->mmc2_bank[0] = data;
		if (t->mmc2_latch[0] == 0xfd) videorom_bank(0, 4, data, 4);
		break;
	case 0x4000:
		t->mmc2_bank[1] = data;
		if (t->mmc2_latch[0] == 0xfe) videorom_bank(0, 4, data, 4);
		break;
	case 0x5000:
		t->mmc2_bank[2] = data;
		if (t->mmc2_latch[1] == 0xfd) videorom_bank(4, 4, data, 4);
		break;
	case 0x6000:
		t->mmc2_bank[3] = data;
		if (t->mmc2_latch[1] == 0xfe) videorom_bank(4, 4, data, 4);
		break;
	case 0x7000: set_mirroring(data & 1 ? M_HORZ : M_VERT); break;
	}
}

static void cart_irq(void) { m6502_set_irq(&s_cpu, t->apu_irq || t->map_irq); }

static void gboard_scanline_cb(void *ctx, int scanline, int vblank, int blanked)
{
	(void)ctx;
	(void)vblank;
	if (scanline < 239) {
		const int prior = t->irq_count;
		if (t->irq_count)
			t->irq_count--;
		else
			t->irq_count = t->irq_count_latch;
		if (t->irq_enable && !blanked && !t->irq_count && prior) {
			t->map_irq = 1;
			cart_irq();
		}
	}
}
static void gboard_w(uint16_t offset, uint8_t data)
{
	switch (offset & 0x6001) {
	case 0x0000: {
		t->gboard_command = data;
		const int flip = ((t->gboard_command >> 6) & 1) << 1;
		prg8(0 ^ flip, t->gboard_banks[0]);
		prg8(2 ^ flip, (int)s_prg_chunks - 2);
		break;
	}
	case 0x0001: {
		const int cmd = t->gboard_command & 7;
		int page = (t->gboard_command & 0x80) >> 5;
		switch (cmd) {
		case 0: case 1:
			data &= 0xfe;
			page ^= cmd << 1;
			videorom_bank(page, 2, data, 1);
			break;
		case 2: case 3: case 4: case 5:
			page ^= cmd + 2;
			videorom_bank(page, 1, data, 1);
			break;
		case 6: {
			t->gboard_banks[0] = data;
			const int flip = ((t->gboard_command >> 6) & 1) << 1;
			prg8(0 ^ flip, t->gboard_banks[0]);
			prg8(2 ^ flip, (int)s_prg_chunks - 2);
			break;
		}
		case 7:
			t->gboard_banks[1] = data;
			prg8(1, t->gboard_banks[1]);
			break;
		}
		break;
	}
	case 0x2000:
		if (t->mirroring != M_4SCREEN)
			set_mirroring((data & 1) ? M_HORZ : M_VERT);
		break;
	case 0x4000: t->irq_count_latch = data; break;
	case 0x4001: t->irq_count = 0; break;
	case 0x6000:
		t->irq_enable = 0;
		t->map_irq = 0;
		cart_irq();
		break;
	case 0x6001: t->irq_enable = 1; break;
	}
}
static void hboard_w(uint16_t offset, uint8_t data)
{
	if ((offset & 0x6001) == 0x0001) {
		const int cmd = t->gboard_command & 7;
		int page = (t->gboard_command & 0x80) >> 5;
		switch (cmd) {
		case 0: case 1:
			data &= 0xfe;
			page ^= cmd << 1;
			if (data & 0x40) videoram_bank(page, 2, data, 1);
			else videorom_bank(page, 2, data, 1);
			return;
		case 2: case 3: case 4: case 5:
			page ^= cmd + 2;
			if (data & 0x40) videoram_bank(page, 1, data, 1);
			else videorom_bank(page, 1, data, 1);
			return;
		}
	}
	gboard_w(offset, data);
}

// ---- inputs ----
static uint32_t prd(int port) { return port >= 0 ? rbx_port_read(port) : 0; }

static int detect_light(void)   // nes_zapper_sensor_device::detect_light on the bottom screen
{
	enum { RADIUS = 5, BRIGHT = 0xc0, SUSTAIN = 22 };
	const int x = t->gunx, y = t->guny;
	const int vpos = s_line, hpos = s_lcyc ? (int)((s_cpu.cycles - s_lstart) * PPU_W / s_lcyc) : 0;
	int sum = 0, scanned = 0;
	for (int i = x - RADIUS; i <= x + RADIUS; i++)
		for (int j = y - RADIUS; j <= y + RADIUS; j++)
			if ((x - i) * (x - i) + (y - j) * (y - j) <= RADIUS * RADIUS) {
				if (j <= vpos && j > vpos - SUSTAIN && (j != vpos || i <= hpos) && i >= 0 && i < PPU_W && j >= 0 && j < PPU_H) {
					const uint32_t c = s_pens[t->fb[j * PPU_W + i] & 511];
					sum += (int)(((c >> 16) & 0xff) + ((c >> 8) & 0xff) + (c & 0xff));
				}
				scanned++;
			}
	return sum >= BRIGHT * scanned;
}

static void in0_w(uint8_t data)
{
	if (data & 1)
		return;
	for (int i = 0; i < 2; i++)
		t->input_latch[i] = (uint8_t)prd(s_port_p[i]);
	if (t->cntrl_mask)
		t->input_latch[0] &= (uint8_t)~0x0c;
}
static uint8_t in0_r(void)
{
	uint8_t ret = t->input_latch[0] & 1;
	t->input_latch[0] >>= 1;
	return ret | 0x40;
}
static uint8_t in1_r(void)
{
	uint8_t ret = t->input_latch[1] & 1;
	t->input_latch[1] >>= 1;
	if (s_gun) {
		if (!detect_light())
			ret |= 0x08;
		if (!t->cntrl_mask)
			ret |= (uint8_t)((prd(s_port_trig) & 1) << 4);
	}
	return ret | 0x40;
}

// ---- the cartridge CPU's bus ----
static uint8_t cart_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a < 0x2000)
		return t->cram[a & 0x7ff];
	if (a < 0x4000)
		return ppu_read(&s_ppu, a & 7);
	if (a == 0x4015)
		return nesapu_status_r(&s_apu, s_cpu.cycles);
	if (a == 0x4016)
		return in0_r();
	if (a == 0x4017)
		return in1_r();
	if (a >= 0x6000 && a < 0x8000 && s_wram)
		return t->wram[a & 0x1fff];
	if (a >= 0x8000)
		return s_prg[(a - 0x8000) % s_prg_size];
	return 0;
}

static void sprite_dma(uint8_t page)
{
	const uint16_t base = (uint16_t)(page << 8);
	for (int i = 0; i < 0x100; i++) {
		const uint16_t a = (uint16_t)(base + i);
		const uint8_t *pg = s_cpu.rpage[a >> 8];
		ppu_write(&s_ppu, 4, pg ? pg[a & 0xff] : cart_read(NULL, a));
	}
	s_cpu.cycles += 513;
}

static void cart_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x2000) {
		t->cram[a & 0x7ff] = v;
		return;
	}
	if (a < 0x4000) {
		if (s_watch >= 0 && (a & 7) == 7 && (s_ppu.videomem_addr & 0x3fff) == (uint32_t)s_watch)
			fprintf(stderr, "pc10 watch f%u line %d pc %04x v %02x\n", t->frame + 1, s_line, s_cpu.pc, v);
		ppu_write(&s_ppu, a & 7, v);
		return;
	}
	if (a < 0x4020) {
		if (a <= 0x4013 || a == 0x4015 || a == 0x4017)
			nesapu_write(&s_apu, s_cpu.cycles, a & 0x1f, v);
		else if (a == 0x4014)
			sprite_dma(v);
		else if (a == 0x4016)
			in0_w(v);
		return;
	}
	if (a < 0x8000) {
		if (a >= 0x6000 && s_wram)
			t->wram[a & 0x1fff] = v;
		else if (a == 0x6000 && s_board == B_C)
			videorom_bank(0, 8, (v >> 1) & 1, 8);
		return;
	}
	const uint16_t off = (uint16_t)(a - 0x8000);
	switch (s_board) {
	case B_A: if (a < 0x9000) videorom_bank(0, 8, v & 3, 8); break;
	case B_B: prg16(0, v); break;
	case B_D: case B_D2: case B_F: case B_F2: case B_K: mmc1_w(off, v); break;
	case B_E: eboard_w(off, v); break;
	case B_G: gboard_w(off, v); break;
	case B_H: hboard_w(off, v); break;
	case B_I:
		prg32(v);
		set_mirroring((v >> 4) & 1 ? M_HIGH : M_LOW);
		break;
	default: break;
	}
}

static uint8_t apu_mem_read(void *ctx, uint16_t a)
{
	const uint8_t *pg = s_cpu.rpage[a >> 8];
	return pg ? pg[a & 0xff] : cart_read(ctx, a);
}
static void apu_irq_cb(void *ctx, int state)
{
	(void)ctx;
	t->apu_irq = (uint8_t)state;
	cart_irq();
}

// ---- the BIOS (Z80) ----
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000 || (a >= 0xc000 && a < 0xe000))
		return s_bios[a];
	if (a >= 0x8000 && a < 0x8800)
		return t->zram[a & 0x7ff];
	if (a >= 0x8800 && a < 0x9000)
		return t->ram8w[t->up8w ? (a & 0x7ff) : (a & 0x3ff)];
	if (a >= 0x9000 && a < 0x9800)
		return t->vram[a & 0x7ff];
	if (a >= 0xe000) {   // pc10_prot_r
		uint8_t d = 0xe7;
		if (t->cart_sel == 0) {
			d |= (uint8_t)((~rp_counter_r() << 4) & 0x10);
			d |= (uint8_t)((rp_data_r() << 3) & 0x08);
		}
		return d;
	}
	return 0;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		t->zram[a & 0x7ff] = v;
	else if (a >= 0x8800 && a < 0x9000)
		t->ram8w[t->up8w ? (a & 0x7ff) : (a & 0x3ff)] = v;
	else if (a >= 0x9000 && a < 0x9800) {
		if (t->sdcs)
			t->vram[a & 0x7ff] = v;
	} else if (a >= 0xe000 && t->cart_sel == 0) {   // pc10_prot_w
		rp_test_w(v & 0x10);
		rp_clock_w(v & 0x08);
		rp_reset_w(~v & 0x01);
	}
}

static void z_event(int what, int v)
{
	int64_t d = (int64_t)s_z80.cyc - s_zlstart;
	if (d < 0) d = 0;
	if (d > s_zlcyc) d = s_zlcyc;
	if (s_nev < (int)(sizeof(s_ev) / sizeof(s_ev[0])))
		s_ev[s_nev++] = (pc10_ev){ s_lstart + (s_zlcyc ? d * s_lcyc / s_zlcyc : 0), (uint8_t)what, (uint8_t)v };
}

static void latch_out(int which, int bit, int v)
{
	if (which == 0)
		switch (bit) {
		case 0: t->sdcs = !v; break;
		case 1: z_event(EV_CNTRL, !v); break;
		case 2: t->dispmask = !v; break;
		case 3: t->mute = !v; break;
		case 4: z_event(EV_RESET, !v); break;   // GAMERES (inverted to the RESET line)
		case 5: z_event(EV_HALT, !v); break;    // GAMESTOP
		}
	else
		switch (bit) {
		case 0: t->nmi_enable = (uint8_t)v; break;
		case 1: t->dog_di = (uint8_t)v; break;
		case 7: t->up8w = (uint8_t)v; break;
		}
}
static void latch_w(int which, int bit, int v)   // ls259 write_d0
{
	if (((t->q[which] >> bit) & 1) == v)
		return;
	t->q[which] = (uint8_t)((t->q[which] & ~(1 << bit)) | (v << bit));
	latch_out(which, bit, v);
	if (which == 1)
		t->cart_sel = (t->q[1] >> 3) & 0x0f;
}

static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0: {
		// (the BIOS's Channel Select and Enter: the controller's Select and Start while the game is masked; its Reset
		// button not used)
		uint32_t v = prd(s_port_bios) & ~0x0fu;
		if (t->dispmask) {
			const uint32_t p1 = prd(s_port_p[0]);
			v |= (p1 & 0x04) ? 0x01 : 0;
			v |= (p1 & 0x08) ? 0x02 : 0;
		}
		return (uint8_t)(v | (t->int_detect ? 0 : 0x08));
	}
	case 1: return (uint8_t)prd(s_port_sw1);
	case 2: return (uint8_t)prd(s_port_sw2);
	case 3: t->int_detect = 0; return 0;
	}
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p < 0x10)
		latch_w(p >> 3, p & 7, v & 1);
}

static void z_reset(void)
{
	s_z80.pc = 0;
	s_z80.i = 0;
	s_z80.r = 0;
	s_z80.interrupt_mode = 0;
	s_z80.iff1 = s_z80.iff2 = 0;
	s_z80.iff_delay = 0;
	s_z80.halted = 0;
	s_z80.int_pending = s_z80.nmi_pending = 0;
}

static void z_setup(void)
{
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.userdata = NULL;
	s_z80.op_rom = NULL;
	s_z80.read_map = s_zmap;
}

// ---- video ----
static void draw_cross(int cx, int cy)
{
	for (int d = -6; d <= 6; d++) {
		const int x = cx + d, y = cy + d;
		if (x >= 0 && x < PPU_W && cy >= 0 && cy < PPU_H)
			rbx_video.bitmap[cy * rbx_video.pitch + x] = 768;
		if (y >= 0 && y < PPU_H && cx >= 0 && cx < PPU_W)
			rbx_video.bitmap[y * rbx_video.pitch + cx] = 768;
	}
}

static void pc10_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	if (!s_snap->top) {
		if (s_bottom && s_snap->sdcs > 1) {   // (the bottom monitor masked: black, as MAME's)
			for (int y = 0; y < PPU_H; y++)
				for (int x = 0; x < PPU_W; x++)
					rbx_video.bitmap[y * rbx_video.pitch + x] = 512 + 256 + 1;
			return;
		}
		for (int y = 0; y < PPU_H; y++)
			memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->fb + y * PPU_W, PPU_W * sizeof(uint16_t));
		if (s_gun && !s_bottom)
			draw_cross(s_snap->gunx, s_snap->guny);
		return;
	}
	for (int y = 0; y < PPU_H; y++) {   // the BIOS's tilemap (black while the BIOS writes it)
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		if (s_snap->sdcs) {
			for (int x = 0; x < PPU_W; x++)
				d[x] = 512;
			continue;
		}
		for (int tx = 0; tx < 32; tx++) {
			const int offs = ((y >> 3) * 32 + tx) * 2;
			const int code = s_snap->vram[offs] + ((s_snap->vram[offs + 1] & 7) << 8);
			const int color = (s_snap->vram[offs + 1] >> 3) & 0x1f;
			const uint8_t *px = s_chars + code * 64 + (y & 7) * 8;
			for (int i = 0; i < 8; i++)
				d[tx * 8 + i] = (uint16_t)(512 + color * 8 + px[i]);
		}
	}
}

static void vblank_capture(void)
{
	if (s_dump_at && t->frame + 1 == (uint32_t)s_dump_at) {   // (RBX_PC10_PPUDUMP=frame: the PPU's space to out/pc10/ppu_h.bin)
		FILE *fp = fopen("out/pc10/ppu_h.bin", "wb");
		if (fp) {
			for (uint32_t a = 0; a < 0x4000; a++)
				fputc(ppu_readbyte(&s_ppu, a), fp);
			fwrite(t->cram, 1, 0x800, fp);
			fclose(fp);
		}
	}
	if (s_trace) {
		uint32_t h = 0;
		for (int i = 0; i < 0x800; i++)
			h = h * 31 + t->cram[i];
		fprintf(stderr, "pc10 f%u ram %02x %02x %02x %02x %08x reset %d halt %d z80 pc %04x\n", t->frame + 1, t->cram[s_trace_a[0]],
		        t->cram[s_trace_a[1]], t->cram[s_trace_a[2]], t->cram[s_trace_a[3]], h, t->cart_reset, t->cart_halt, s_z80.pc);
	}
	rbx_video_wait_idle();
	s_snap->top = t->dispmask && !s_bottom;
	s_snap->sdcs = (uint8_t)(t->sdcs | (s_bottom && t->dispmask ? 2 : 0));
	if (s_snap->top)
		memcpy(s_snap->vram, t->vram, sizeof(t->vram));
	else
		memcpy(s_snap->fb, t->fb, sizeof(t->fb));
	s_snap->gunx = t->gunx;
	s_snap->guny = t->guny;
	rbx_video_frame_done();
}

// ---- init ----
static void cpu_setup(void)
{
	m6502_t *c = &s_cpu;
	m6502_init(c, M6502_NMOS);
	c->nodecimal = 1;
	c->read = cart_read;
	c->write = cart_write;
	for (int p = 0; p < 0x20; p++) {
		c->rpage[p] = t->cram + (p & 7) * 256;
		c->wpage[p] = t->cram + (p & 7) * 256;
	}
	if (s_wram)
		for (int p = 0x60; p < 0x80; p++)
			c->rpage[p] = c->wpage[p] = t->wram + (p - 0x60) * 256;
	if (!s_banked)
		for (int p = 0x80; p < 0x100; p++)
			c->rpage[p] = s_prg + (((uint32_t)p - 0x80) * 256) % s_prg_size;
}

static void pc10_reset(void)
{
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->first = 1;
	t->gunx = 0x80;
	t->guny = 0x80;
	s_nev = 0;
	// the Z80 first: the cheats' main CPU ("maincpu"); the cartridge CPU by its tag
	z80_init(&s_z80);
	z_setup();
	cpu_setup();
	rbx_cheat_alias("cart", &s_cpu);
	ppu_reset(&s_ppu);
	nesapu_init(&s_apu, APU_DIV, 16384);   // (0.50 of the APU's 0 .. 1)
	s_apu.short_noise = 1;
	s_apu.mem_read = apu_mem_read;
	s_apu.irq = apu_irq_cb;
	s_apu.ctx = NULL;
	// the driver's init
	t->mirroring = (uint8_t)s_init_mirroring;
	if (s_banked)
		for (int i = 0; i < 4; i++)
			t->prg_bank[i] = (uint8_t)(s_prg_chunks - 4 + (uint32_t)i);
	map_prg();
	if (s_board == B_G || s_board == B_H) {
		t->gboard_banks[0] = 0x1e;
		t->gboard_banks[1] = 0x1f;
	}
	// machine_start: the CHR pages
	if (s_has_vram)
		videoram_bank(0, 8, 0, 8);
	else
		videorom_bank(0, 8, 0, 8);
	map_chr();
	// the LS259s' reset: every output cleared (from MAME's arbitrary 0xff)
	t->q[0] = t->q[1] = 0xff;
	for (int w = 0; w < 2; w++)
		for (int b = 0; b < 8; b++)
			latch_w(w, b, 0);
	for (int i = 0; i < s_nev; i++)   // (at the power on: the cartridge CPU held in reset, halted, its inputs masked)
		switch (s_ev[i].what) {
		case EV_RESET: t->cart_reset = s_ev[i].v; break;
		case EV_HALT: t->cart_halt = s_ev[i].v; break;
		case EV_CNTRL: t->cntrl_mask = s_ev[i].v; break;
		}
	s_nev = 0;
	// machine_reset
	t->mmc2_latch[0] = t->mmc2_latch[1] = 0xfe;
	rp_reset();
	rp_enable_w(1);
	rp_enable_w(0);
	rp_reset_w(0);
	rp_reset_w(1);
	set_mirroring(t->mirroring);
	m6502_reset(&s_cpu);
	nesapu_reset(&s_apu, s_cpu.cycles);
}

static void pc10_exit(void);

static int pc10_init(const rbx_game *g)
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
	static const char *const boards[] = { "playch10", "playch10_a", "playch10_b", "playch10_c", "playch10_d", "playch10_d2", "playch10_e",
	                                      "playch10_f", "playch10_f2", "playch10_g", "playch10_h", "playch10_i", "playch10_k" };
	s_board = -1;
	for (int i = 0; i < (int)(sizeof(boards) / sizeof(boards[0])); i++)
		if (!strcmp(mach, boards[i]))
			s_board = i;
	if (s_board < 0) {
		rbx_fail("%s: unknown board", g->set);
		return -1;
	}
	s_gun = !strcmp(init, "pc_gun");
	s_banked = s_board == B_B || s_board == B_D || s_board == B_D2 || s_board == B_E || s_board == B_F || s_board == B_F2 ||
	           s_board == B_G || s_board == B_H || s_board == B_I || s_board == B_K;
	s_wram = s_board == B_D2 || s_board == B_E || s_board == B_F2 || s_board == B_G || s_board == B_K;
	s_has_vram = s_board == B_B || s_board == B_D || s_board == B_D2 || s_board == B_H || s_board == B_I || s_board == B_K;
	s_has_cartnt = !strcmp(init, "pcgboard_type2");
	s_init_mirroring = !strcmp(init, "pc_hrz") ? M_HORZ : s_board == B_I ? M_LOW : s_has_cartnt ? M_4SCREEN : M_VERT;
	uint32_t bs, gs, ps, pls;
	s_bios = rbx_region_opt("maincpu", &bs);
	const uint8_t *gfx1 = rbx_region_opt("gfx1", &gs);
	const uint8_t *proms = rbx_region_opt("proms", &ps);
	const uint8_t *pal = rbx_region_opt("ppu:palette", &pls);
	s_prg = rbx_region_opt("prg", &s_prg_size);
	s_vrom = rbx_region_opt("gfx2", &s_vrom_size);
	uint32_t rs;
	s_rp5 = rbx_region_opt("rp5h01", &rs);
	if (s_rp5 && rs < 16)
		s_rp5 = NULL;
	if (!s_bios || bs < 0x10000 || !gfx1 || gs < 0x6000 || !proms || ps < 0x300 || !pal || pls < 0xc0 || !s_prg || s_prg_size < 0x4000 ||
	    (s_banked && s_prg_size < 0x8000) || (!s_vrom && !s_has_vram)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_prg_chunks = s_prg_size / 0x2000;
	// the pens: the PPU's 512 (ppu2c0x_rgb_device::init_palette_tables), the BIOS's 256, the crosshair
	for (int e = 0; e < 8; e++)
		for (int c = 0; c < 64; c++) {
			const int r = (e & 1) ? 7 : pal[c * 3], gg = (e & 2) ? 7 : pal[c * 3 + 1], b = (e & 4) ? 7 : pal[c * 3 + 2];
			s_pens[e * 64 + c] = (uint32_t)((r << 5) | (r << 2) | (r >> 1)) << 16 | (uint32_t)((gg << 5) | (gg << 2) | (gg >> 1)) << 8 |
			                     (uint32_t)((b << 5) | (b << 2) | (b >> 1));
		}
	for (int i = 0; i < 256; i++) {   // playch10_palette
		static const uint8_t coeff[4] = { 0x0e, 0x1f, 0x43, 0x8f };
		int r = 0, gg = 0, b = 0;
		for (int j = 0; j < 4; j++) {
			r += coeff[j] * ((proms[i] >> j) & 1);
			gg += coeff[j] * ((proms[i + 256] >> j) & 1);
			b += coeff[j] * ((proms[i + 512] >> j) & 1);
		}
		s_pens[512 + i] = (uint32_t)r << 16 | (uint32_t)gg << 8 | (uint32_t)b;
	}
	s_pens[768] = 0xffffff;
	s_pens[769] = 0;
	s_bottom = getenv("RBX_PC10_BOTTOM") != NULL;
	s_trace = getenv("RBX_PC10_TRACE") != NULL;
	s_dump_at = getenv("RBX_PC10_PPUDUMP") ? atoi(getenv("RBX_PC10_PPUDUMP")) : 0;
	s_watch = getenv("RBX_PC10_WATCH") ? (int)strtol(getenv("RBX_PC10_WATCH"), NULL, 16) : -1;
	if (s_trace && sscanf(getenv("RBX_PC10_TRACE"), "%x,%x,%x,%x", &s_trace_a[0], &s_trace_a[1], &s_trace_a[2], &s_trace_a[3]) != 4)
		s_trace = 0;
	for (int i = 0; i < 4; i++)
		s_trace_a[i] &= 0x7ff;
	// the BIOS characters (bios_charlayout: 3 planes 0x2000 apart)
	s_chars = malloc(1024 * 64);
	s_snap = calloc(1, sizeof(*s_snap));
	const uint32_t rate = nesapu_rate(CPU_CLOCK, APU_DIV);
	s_mix_cap = (int)(rate / 50) + 512;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_chars || !s_snap || !s_mix || rbx_audio_setup(rate) || rbx_video_setup(PPU_W, PPU_H, 770)) {
		rbx_fail("%s: out of memory", g->set);
		pc10_exit();
		return -1;
	}
	for (int c = 0; c < 1024; c++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const int o = c * 8 + y, bit = 7 - x;
				s_chars[c * 64 + y * 8 + x] = (uint8_t)(((gfx1[o] >> bit) & 1) << 2 | ((gfx1[0x2000 + o] >> bit) & 1) << 1 |
				                                        ((gfx1[0x4000 + o] >> bit) & 1));
			}
	// the Z80's read map: its ROM and plain RAM
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x40; p++)
		s_zmap[p] = s_bios + p * 256;
	for (int p = 0xc0; p < 0xe0; p++)
		s_zmap[p] = s_bios + p * 256;
	for (int p = 0x80; p < 0x88; p++)
		s_zmap[p] = t->zram + (p - 0x80) * 256;
	for (int p = 0x90; p < 0x98; p++)
		s_zmap[p] = t->vram + (p - 0x90) * 256;
	// the PPU
	memset(&s_ppu, 0, sizeof(s_ppu));
	s_ppu.lines = LINES;
	s_ppu.vblank_first = 241;
	s_ppu.nt = t->nt_ram;
	s_ppu.nt_mask = 0x7ff;
	s_ppu.bitmap = t->fb;
	s_ppu.latch = s_board == B_E ? mapper9_latch : NULL;
	s_ppu.scanline_cb = (s_board == B_G || s_board == B_H) ? gboard_scanline_cb : NULL;
	// the ports
	s_port_bios = rbx_port_find("BIOS");
	s_port_sw1 = rbx_port_find("SW1");
	s_port_sw2 = rbx_port_find("SW2");
	s_port_p[0] = rbx_port_find("P1");
	s_port_p[1] = rbx_port_find("P2");
	s_port_trig = rbx_port_find("TRIGGER");
	pc10_reset();
	return 0;
}

static void pc10_exit(void)
{
	rbx_video_wait_idle();
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_chars);
	s_chars = NULL;
	free(t);
	t = NULL;
}

// ---- the frame ----
static void cart_apply(const pc10_ev *e)
{
	switch (e->what) {
	case EV_RESET:
		if (t->cart_reset && !e->v) {   // (the line cleared: the CPU and its APU reset)
			m6502_reset(&s_cpu);
			nesapu_reset(&s_apu, s_cpu.cycles);
		}
		t->cart_reset = e->v;
		break;
	case EV_HALT: t->cart_halt = e->v; break;
	case EV_CNTRL: t->cntrl_mask = e->v; break;
	}
}

static void cart_run(int64_t target)
{
	if (s_ppu.nmi_due >= 0) {   // (nmi_tick: 4 CPU clocks after the vblank starts)
		const int64_t at = s_lstart + s_ppu.nmi_due;
		if (at <= target) {
			if (!t->cart_reset && !t->cart_halt)
				m6502_run_until(&s_cpu, at);
			else if (s_cpu.cycles < at)
				s_cpu.cycles = at;
			m6502_set_nmi(&s_cpu, 1);
			m6502_set_nmi(&s_cpu, 0);
			t->int_detect = 1;
			s_ppu.nmi_due = -1;
		}
	}
	if (!t->cart_reset && !t->cart_halt)
		m6502_run_until(&s_cpu, target);
	else if (s_cpu.cycles < target)
		s_cpu.cycles = target;
}

static void guns(void)
{
	if (!s_gun)
		return;
	int x, y;
	if (!rbx_gun_abs(1, RBX_IPT_LIGHTGUN_X, &x))
		x = t->gunx + rbx_analog_dpad(1, RBX_IPT_LIGHTGUN_X, 4);
	if (!rbx_gun_abs(1, RBX_IPT_LIGHTGUN_Y, &y))
		y = t->guny + rbx_analog_dpad(1, RBX_IPT_LIGHTGUN_Y, 4);
	t->gunx = x < 0 ? 0 : x > 255 ? 255 : x;
	t->guny = y < 0 ? 0 : y > 239 ? 239 : y;
}

static void pc10_frame(void)
{
	guns();
	rbx_audio.frame_mhz = FRAME_MHZ;
	s_apu.out = s_mix;
	s_apu.out_cap = s_mix_cap;
	s_apu.out_n = 0;
	for (int line = 0; line < LINES; line++) {
		if (line == 240)   // (the screens' update at the vblank comes before the PPU's tick of the same time: as MAME)
			vblank_capture();
		if (!t->first && ppu_scanline_tick(&s_ppu, 1))
			s_ppu.nmi_due = 4;
		t->first = 0;
		s_line = line;
		s_lcyc = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		s_zlcyc = rbx_line_cycles(&t->z_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		s_lstart = s_cpu.cycles;
		s_zlstart = t->zline_end;
		t->zline_end += s_zlcyc;
		if (line == 240) {   // the top screen's vblank: the BIOS's NMI, else its watchdog
			if (!t->dog_di && !t->nmi_enable)
				z_reset();
			else if (t->nmi_enable)
				z80_gen_nmi(&s_z80);
		}
		// the Z80's line first (its latch writes to the cartridge CPU timed), then the cartridge CPU's
		s_nev = 0;
		int irq = 0;
		z80_run(&s_z80, (unsigned long)t->zline_end, &irq, 0);
		for (int i = 0; i < s_nev; i++) {
			cart_run(s_ev[i].t);
			cart_apply(&s_ev[i]);
		}
		s_nev = 0;
		cart_run(s_lstart + s_lcyc);
		nesapu_run(&s_apu, s_cpu.cycles);
	}
	const int n = s_apu.out_n;
	for (int i = 0; i < n; i++)
		rbx_audio_put(t->mute ? 0 : s_mix[i]);
	t->frame++;
}

static int pc10_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "pc10", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= rbx_state_io(ctx, "pc10_cpu", &s_cpu, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "pc10_ppu", (uint8_t *)&s_ppu + PPU_STATE_OFFSET, (uint32_t)PPU_STATE_SIZE);
	nesapu_state_floats(&s_apu, 1);
	rc |= rbx_state_io(ctx, "pc10_apu", (uint8_t *)&s_apu + NESAPU_STATE_OFFSET, (uint32_t)NESAPU_STATE_SIZE);
	nesapu_state_floats(&s_apu, 0);
	z80 c = s_z80;
	rc |= rbx_state_io(ctx, "pc10_z80", &c, sizeof(c));
	if (!rc && load) {
		s_z80 = c;
		z_setup();
		map_prg();
		map_chr();
		map_nt();
	}
	return rc ? -1 : 0;
}

static int pc10_save(void *ctx) { return pc10_state(ctx, 0); }
static int pc10_load(void *ctx) { return pc10_state(ctx, 1); }
static int pc10_supported(const char *machine) { return !strncmp(machine, "playch10", 8); }

const rbx_driver rbx_drv_playch10 = { "Nintendo PlayChoice-10", pc10_init, pc10_exit, pc10_reset, pc10_frame, pc10_save, pc10_load,
                                      pc10_supported, pc10_render, NULL };
