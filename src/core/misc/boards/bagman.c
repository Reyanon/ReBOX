/*  Valadon Automation Bagman hardware (Bagman, Le Bagnard, Super Bagman, Pickin', Botanic, Squash). Ported from MAME
    0.289 src/mame/valadon/bagman.cpp, bagman_v.cpp, bagman.h (BSD-3-Clause, copyright-holders: Nicola Salmoria),
    bagman_m.cpp (the PAL16R6 protection; GPL-2.0+, copyright-holders: Jarek Burczynski), the LS259 latches from
    src/devices/machine/74259.cpp (BSD-3-Clause, copyright-holders: AJR) and compute_resistor_weights from
    src/emu/video/resnet.cpp (BSD-3-Clause, copyright-holders: Couriersud).
    A Z80 at 3.072 MHz (IRQ at vblank while enabled, held until the mask clears it), a 32x32 map of 8x8 tiles (two
    character sets), 8 sprites of 16x16, 64 colours from two PROMs; an AY-3-8910 reading the joysticks on its ports
    (Pickin' / Botanic / Squash: two, selected by the main latch). Bagman and Super Bagman: a TMS5110A speaking from two
    ROMs through the PROM-driven interface (sound/tms5110.c), its control lines on a second LS259.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/tms5110.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_H 224               // (VBEND 16 to VBSTART 240)
#define VBEND 16
#define VBSTART 240
#define LINES 264
#define LINE_CYC 192            // (3.072 MHz / (6.144 MHz / 384))
#define FPS_MHZ 60606           // (6.144 MHz / 384 / 264)
#define TMS_CLOCK 640000
#define ROMCLK 320000

enum { M_BAGMAN, M_SBAGMAN, M_SBAGMANI, M_PICKIN, M_BOTANIC };
static int s_mach, s_pickin_map, s_has_tms, s_has_gfx2, s_squaitsa, s_hack_bagmans3, s_hack_botanic2;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_chr1, s_chr2, s_spr;
static uint32_t s_pens[64];
static int s_port_p1, s_port_p2, s_port_dsw;
static z80 s_z80;
static ay8910_t s_ay[2];
static tms5110_t s_tms;
static tmsprom_t s_tmsprom;
static uint32_t s_ay_rate;
static int32_t s_mix[2048];
static int16_t s_tbuf[512];
static int s_mix_n, s_tms_n;

static struct bag_state {
	uint8_t ram[0x800], vram[0x400], cram[0x400];
	uint8_t mainlatch, tmslatch, irq_mask, video_enable, flipx, flipy;
	uint8_t columnvalue[32], outvalue[8];
	uint8_t res[2], old_val[2], dial[2];
	int irq;
	uint64_t afrac, tfrac;
	uint32_t ticks;
	uint64_t mclk;
	int16_t tms_last;
	uint8_t state_end;
} b;

static struct { uint8_t vram[0x400], cram[0x400], flipx, flipy, video_enable; } *s_snap;

// ---- the PAL16R6 (bagman_m.cpp): fuse map of 64 rows x 32 columns, 1 = blown ----
static const uint8_t fusemap[64 * 32] = {
1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,1,1,1,1,0,1,1,1,1,0,1,1,0,1,1,1,1,0,1,1,0,1,1,1,0,1,1,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
1,1,0,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,0,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,0,1,1,1,1,1,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,1,1,
1,1,0,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,1,1,1,1,0,1,1,1,1,
1,1,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,0,1,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,1,1,1,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
};

static uint8_t pal_or(const uint8_t *andmap, int from, int to)
{
	uint8_t val = 0;
	for (int row = from; row < to; row++)
		val |= andmap[row];
	return val;
}

static void update_pal(void)
{
	uint8_t andmap[64], val;
	for (int row = 0; row < 64; row++) {   // (all rows' ANDs)
		val = 1;
		for (int column = 0; column < 32; column++)
			if (fusemap[row * 32 + column] == 0)
				val &= b.columnvalue[column];
		andmap[row] = val;
	}
	val = pal_or(andmap, 1, 8);   // (I/O pin 19)
	if (andmap[0] == 1) {
		b.columnvalue[2] = (uint8_t)(1 - val);
		b.columnvalue[3] = val;
		b.outvalue[0] = (uint8_t)(1 - val);
	} else {   // (an input: no output)
		b.columnvalue[2] = 0;
		b.columnvalue[3] = 1;
	}
	for (int o = 1; o <= 6; o++) {   // (O pins 18 to 13: D1 to D6)
		val = pal_or(andmap, o * 8, o * 8 + 8);
		b.columnvalue[o * 4 + 2] = (uint8_t)(1 - val);
		b.columnvalue[o * 4 + 3] = val;
		b.outvalue[o] = (uint8_t)(1 - val);
	}
	val = pal_or(andmap, 57, 64);   // (I/O pin 12)
	if (andmap[56] == 1) {
		b.columnvalue[30] = (uint8_t)(1 - val);
		b.columnvalue[31] = val;
		b.outvalue[7] = (uint8_t)(1 - val);
	} else {
		b.columnvalue[30] = 0;
		b.columnvalue[31] = 1;
	}
}

static void pal16r6_w(int offset, uint8_t data)
{
	const int line = offset * 4;
	b.columnvalue[line] = data & 1;
	b.columnvalue[line + 1] = (uint8_t)(1 - (data & 1));
}

static uint8_t pal16r6_r(void)
{
	update_pal();
	return (uint8_t)(b.outvalue[6] + (b.outvalue[5] << 1) + (b.outvalue[4] << 2) + (b.outvalue[3] << 3) +
	                 (b.outvalue[2] << 4) + (b.outvalue[1] << 5));
}

// ---- the LS259s ----
static void tmslatch_out(int bit, int state)
{
	const uint8_t q = b.tmslatch;
	switch (bit) {
	case 0: case 1: case 2:   // (tmsprom_bit_w)
		tmsprom_bit_w(&s_tmsprom, (uint8_t)(7 - (((q & 1) << 2) | (((q >> 1) & 1) << 1) | ((q >> 2) & 1))));
		break;
	case 3: tmsprom_enable_w(&s_tmsprom, state); break;
	case 4: tmsprom_rom_csq_w(&s_tmsprom, 0, state); break;
	case 5:   // (MAME's hack: the master reset would select both ROMs)
		if (state || ((q >> 4) & 1))
			tmsprom_rom_csq_w(&s_tmsprom, 1, state);
		break;
	default: break;
	}
}

static void mainlatch_out(int bit, int state)
{
	switch (bit) {
	case 0:
		b.irq_mask = (uint8_t)state;
		if (!state)
			b.irq = 0;
		break;
	case 1: b.flipx = (uint8_t)state; break;
	case 2: b.flipy = (uint8_t)state; break;
	case 3:
		if (s_mach != M_BAGMAN)   // (no video enable on the earlier board)
			b.video_enable = (uint8_t)state;
		break;
	default: break;
	}
}

static void latch_write(uint8_t *q, int bit, int d, void (*out)(int, int))
{
	if (((*q >> bit) & 1) == d)
		return;
	*q = (uint8_t)((*q & ~(1 << bit)) | (d << bit));
	out(bit, d);
}

static void latch_clear(uint8_t *q, void (*out)(int, int))   // (device_reset: clear_outputs(0))
{
	const uint8_t changed = *q;
	*q = 0;
	for (int bit = 0; bit < 8; bit++)
		if ((changed >> bit) & 1)
			out(bit, 0);
}

// ---- inputs (the AY's ports) ----
static uint8_t dial_r(int n)   // (squaitsa_state::dial_input_r)
{
	const uint8_t dial_val = b.dial[n];
	if (b.res[n] != 0x03)
		b.res[n] = 0x03;
	else if (dial_val > b.old_val[n])
		b.res[n] = 0x02;
	else if (dial_val < b.old_val[n])
		b.res[n] = 0x01;
	else
		b.res[n] = 0x03;
	b.old_val[n] = dial_val;
	return b.res[n];
}
static uint8_t ay_pa(void *u)
{
	(void)u;
	if (s_squaitsa)
		rbx_port_custom(s_port_p1, 0x60, (uint32_t)dial_r(0) << 5);
	return (uint8_t)rbx_port_read(s_port_p1);
}
static uint8_t ay_pb(void *u)
{
	(void)u;
	if (s_squaitsa)
		rbx_port_custom(s_port_p2, 0x60, (uint32_t)dial_r(1) << 5);
	return (uint8_t)rbx_port_read(s_port_p2);
}
static uint8_t ay_ff(void *u) { (void)u; return 0xff; }

// ---- memory ----
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (s_pickin_map) {
		if (a >= 0x7000 && a < 0x7800) return b.ram[a & 0x7ff];
		if (a >= 0x8800 && a < 0x8c00) return b.vram[a & 0x3ff];
		if (a >= 0x9800 && a < 0x9c00) return b.cram[a & 0x3ff];
		if (a == 0xa800) return (uint8_t)rbx_port_read(s_port_dsw);
		return 0;
	}
	if (a < 0x6800) return b.ram[a & 0x7ff];
	if (a >= 0x9000 && a < 0x9400) return b.vram[a & 0x3ff];
	if (a >= 0x9800 && a < 0x9c00) return b.cram[a & 0x3ff];
	if (a == 0xa000) return s_hack_botanic2 ? 0x0b : pal16r6_r();
	if (a == 0xb000) return (uint8_t)rbx_port_read(s_port_dsw);
	if (a == 0xed01 && s_hack_bagmans3) return 0x01;
	if (a >= 0xc000) return a < s_rom_size ? s_rom[a] : 0;
	return 0;
}

static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_pickin_map) {
		if (a >= 0x7000 && a < 0x7800) b.ram[a & 0x7ff] = v;
		else if (a >= 0x8800 && a < 0x8c00) b.vram[a & 0x3ff] = v;
		else if (a >= 0x9800 && a < 0x9c00) b.cram[a & 0x3ff] = v;
		else if (a >= 0xa000 && a < 0xa008) latch_write(&b.mainlatch, a & 7, v & 1, mainlatch_out);
		return;
	}
	if (a >= 0x6000 && a < 0x6800) b.ram[a & 0x7ff] = v;
	else if (a >= 0x9000 && a < 0x9400) b.vram[a & 0x3ff] = v;
	else if (a >= 0x9800 && a < 0x9c00) b.cram[a & 0x3ff] = v;
	else if (a >= 0xa000 && a < 0xa008) latch_write(&b.mainlatch, a & 7, v & 1, mainlatch_out);
	else if (a >= 0xa800 && a < 0xa808) {   // (ls259_w: the PAL simulation, the TMS5110's state machine)
		pal16r6_w(a & 7, v);
		if (s_has_tms)
			latch_write(&b.tmslatch, a & 7, v & 1, tmslatch_out);
	}
}

static uint8_t io_r(z80 *z, uint8_t p)
{
	(void)z;
	if (p != 0x0c)
		return 0;
	if (!s_pickin_map)
		return ay8910_data_r(&s_ay[0]);
	uint8_t d = 0xff;   // (aysnd_r: the chips the latch's Q5 / Q6 select)
	if (!((b.mainlatch >> 5) & 1)) d &= ay8910_data_r(&s_ay[0]);
	if (!((b.mainlatch >> 6) & 1)) d &= ay8910_data_r(&s_ay[1]);
	return d;
}

static void io_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p != 0x08 && p != 0x09)
		return;
	if (!s_pickin_map) {
		ay8910_write(&s_ay[0], p & 1, v);
		return;
	}
	if (!((b.mainlatch >> 5) & 1)) ay8910_write(&s_ay[0], p & 1, v);
	if (!((b.mainlatch >> 6) & 1)) ay8910_write(&s_ay[1], p & 1, v);
}

// ---- video ----
static void put16(uint16_t *bm, int pitch, const uint8_t *src, int w, int color, int fx, int fy, int sx, int sy, int trans)
{
	for (int y = 0; y < w; y++) {
		const int dy = sy + y - VBEND;
		if (dy < 0 || dy >= VIS_H) continue;
		const uint8_t *row = src + (fy ? w - 1 - y : y) * w;
		for (int x = 0; x < w; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx >= VIS_W) continue;
			const uint8_t p = row[fx ? w - 1 - x : x];
			if (trans && !p) continue;
			bm[dy * pitch + dx] = (uint16_t)((color * 4 + p) & 63);
		}
	}
}

static void bag_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		memset(bm + y * pitch, 0, VIS_W * 2);
	if (!s_snap->video_enable)
		return;
	const uint8_t *vr = s_snap->vram, *cr = s_snap->cram;
	const int fx = s_snap->flipx, fy = s_snap->flipy;
	for (int t = 0; t < 0x400; t++) {   // (the tilemap, flipped about 255 per axis)
		const uint8_t attr = cr[t];
		const rbx_gfx *g = (s_has_gfx2 && (attr & 0x10)) ? &s_chr2 : &s_chr1;
		const uint32_t code = (vr[t] + 8u * (attr & 0x20)) % g->count;
		int sx = (t & 31) * 8, sy = (t >> 5) * 8;
		if (fx) sx = 248 - sx;
		if (fy) sy = 248 - sy;
		put16(bm, pitch, g->pix + (size_t)code * 64, 8, attr & 0x0f, fx, fy, sx, sy, 0);
	}
	const int flip = fx;   // (flip_screen(): the X flip)
	for (int offs = 0x20 - 4; offs >= 0; offs -= 4) {
		int sx = cr[offs + 3], sy = 256 - cr[offs + 2] - 16;
		int flx = (cr[offs] >> 6) & 1, fly = (cr[offs] >> 7) & 1;
		if (flip) {
			sx = 256 - sx - 15;
			sy = 255 - sy - 15;
			flx = !flx;
			fly = !fly;
		}
		if (cr[offs + 2] && cr[offs + 3]) {
			const uint32_t code = ((cr[offs] & 0x3fu) + 2u * (cr[offs + 1] & 0x20)) % s_spr.count;
			put16(bm, pitch, s_spr.pix + (size_t)code * 256, 16, cr[offs + 1] & 0x1f, flx, fly, sx, sy, 1);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	s_snap->flipx = b.flipx;
	s_snap->flipy = b.flipy;
	s_snap->video_enable = b.video_enable;
	rbx_video_frame_done();
}

// ---- frame ----
static void tms_line(int ticks)
{
	for (int i = 0; i < ticks; i++) {   // (the PROM clock; a sample every 40 ticks, MAME's stream brought up to date)
		tmsprom_romclk(&s_tmsprom);
		if ((b.ticks++ % (ROMCLK / (TMS_CLOCK / 80))) == 0 && s_tms_n < 512)
			tms5110_process(&s_tms, &s_tbuf[s_tms_n++], 1);
	}
}

static void bag_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	if (s_squaitsa) {
		for (int n = 0; n < 2; n++)
			b.dial[n] = (uint8_t)(b.dial[n] + rbx_analog_dpad(n + 1, RBX_IPT_DIAL, 5));
	}
	// a frame from vblank start to the next (MAME's screen starts at vblank: its first is a whole frame after power on)
	for (int line = 0; line < LINES; line++) {
		b.mclk += LINE_CYC;   // (the line's end in Z80 clocks: the overshoot carried)
		if ((long)(s_z80.cyc - (unsigned long)b.mclk) < 0)
			z80_run(&s_z80, (unsigned long)b.mclk, &b.irq, 0);
		const uint32_t c = (uint32_t)rbx_line_cycles(&b.afrac, s_mach >= M_PICKIN ? 1500000 : 1536000, FPS_MHZ, LINES);
		int32_t t1[64];
		const int n0 = ay8910_render(&s_ay[0], c, s_mix + s_mix_n, 2048 - s_mix_n);
		if (s_mach >= M_PICKIN) {
			memset(t1, 0, sizeof(t1));
			const int n1 = ay8910_render(&s_ay[1], c, t1, n0 < 64 ? n0 : 64);
			for (int i = 0; i < n1; i++)
				s_mix[s_mix_n + i] += t1[i];
		}
		s_mix_n += n0;
		if (s_has_tms)
			tms_line(rbx_line_cycles(&b.tfrac, ROMCLK, FPS_MHZ, LINES));
	}
	vblank_capture();
	if (b.irq_mask)
		b.irq = 1;   // (ASSERT_LINE: until the mask clears it)
	for (int i = 0; i < s_mix_n; i++) {
		int32_t v = s_mix[i];
		if (s_has_tms && s_tms_n) {   // (the speech at 8 kHz, linearly interpolated)
			const int64_t pos = (int64_t)(i + 1) * s_tms_n * 256 / s_mix_n - 256;
			const int k = (int)(pos >> 8), f = (int)(pos & 255);
			const int s0 = k < 0 ? b.tms_last : s_tbuf[k], s1 = s_tbuf[k + 1 < s_tms_n ? k + 1 : s_tms_n - 1];
			v += s0 + (((s1 - s0) * f) >> 8);
		}
		rbx_audio_put(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
	}
	if (s_tms_n)
		b.tms_last = s_tbuf[s_tms_n - 1];
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	s_tms_n = 0;
}

static void bag_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct bag_state, state_end));
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = io_r;
	s_z80.port_out = io_w;
	s_z80.int_data = 0xff;
	for (int i = 0; i < 2; i++)
		ay8910_reset(&s_ay[i]);
	b.video_enable = 1;   // (machine_start)
	if (s_has_tms) {
		const uint8_t *prom = s_tmsprom.prom, *rom = s_tmsprom.rom;
		tms5110_init(&s_tms);
		tmsprom_init(&s_tmsprom, &s_tms, prom, rom, 0x1000);
		s_tmsprom.pdc_bit = 1;
		s_tmsprom.ctl1_bit = 8;   // (virtual bit 8: constant 0, bit 9: constant 1)
		s_tmsprom.ctl2_bit = 2;
		s_tmsprom.ctl4_bit = 8;
		s_tmsprom.ctl8_bit = 2;
		s_tmsprom.reset_bit = 6;
		s_tmsprom.stop_bit = 7;
	}
	// the latches' reset: every output from its arbitrary 1 to 0
	b.mainlatch = 0xff;
	latch_clear(&b.mainlatch, mainlatch_out);
	if (s_has_tms) {
		b.tmslatch = 0xff;
		latch_clear(&b.tmslatch, tmslatch_out);
	}
	for (int i = 0; i < 8; i++)   // (machine_reset: the PAL's inputs high)
		pal16r6_w(i, 1);
	update_pal();
	memset(s_mix, 0, sizeof(s_mix));
	s_mix_n = s_tms_n = 0;
}

static int bag_supported(const char *m)
{
	return !strncmp(m, "bagman", 6) || !strcmp(m, "sbagman") || !strcmp(m, "sbagmani") || !strcmp(m, "pickin") ||
	       !strcmp(m, "botanic");
}

static void bag_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr1);
	rbx_gfx_free(&s_chr2);
	rbx_gfx_free(&s_spr);
	free(s_snap);
	s_snap = NULL;
}

// compute_resistor_weights(0, 255, -1.0, ...) for the three networks; scaled so the largest sum is 255
static void weights(const int *r, int n, int pulldown, double *w)
{
	for (int k = 0; k < n; k++) {
		double r0 = 1.0 / pulldown, r1 = 1.0 / 1e12;
		for (int j = 0; j < n; j++) {
			if (j == k)
				r1 += 1.0 / r[j];
			else
				r0 += 1.0 / r[j];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		double v = 255 * r0 / (r1 + r0);
		w[k] = v < 0 ? 0 : v > 255 ? 255 : v;
	}
}

static void make_palette(const uint8_t *prom)
{
	static const int rrg[3] = { 1000, 470, 220 }, rb[2] = { 470, 220 };
	double wr[3], wg[3], wb[2];
	weights(rrg, 3, 470, wr);
	weights(rrg, 3, 470, wg);
	weights(rb, 2, 470, wb);
	double max = 0, sums[3] = { wr[0] + wr[1] + wr[2], wg[0] + wg[1] + wg[2], wb[0] + wb[1] };
	int j = 0;
	for (int i = 0; i < 3; i++)
		if (max < sums[i]) { max = sums[i]; j = i; }
	const double scale = 255.0 / sums[j];
	for (int i = 0; i < 3; i++) { wr[i] *= scale; wg[i] *= scale; }
	for (int i = 0; i < 2; i++) wb[i] *= scale;
	for (int i = 0; i < 64; i++) {
		const uint8_t p = prom[i];
		const int r = (int)(wr[0] * (p & 1) + wr[1] * ((p >> 1) & 1) + wr[2] * ((p >> 2) & 1) + 0.5);
		const int g = (int)(wg[0] * ((p >> 3) & 1) + wg[1] * ((p >> 4) & 1) + wg[2] * ((p >> 5) & 1) + 0.5);
		const int bl = (int)(wb[0] * ((p >> 6) & 1) + wb[1] * ((p >> 7) & 1) + 0.5);
		s_pens[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
}

static int decode_chars(rbx_gfx *g, const uint8_t *rom)
{
	static const uint32_t planes[2] = { 0, 512 * 8 * 8 };
	static const uint32_t xo[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
	static const uint32_t yo[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	const rbx_gfx_layout l = { 8, 8, 2, planes, xo, yo, 64 };
	return rbx_gfx_decode(g, &l, rom, 0x1000);
}

static int decode_sprites(rbx_gfx *g, const uint8_t *rom)
{
	static const uint32_t planes[2] = { 0, 128 * 16 * 16 };
	static const uint32_t xo[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 };
	static const uint32_t yo[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
	const rbx_gfx_layout l = { 16, 16, 2, planes, xo, yo, 256 };
	return rbx_gfx_decode(g, &l, rom, 0x1000);
}

static int bag_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_mach = !strncmp(m, "bagman", 6) ? M_BAGMAN : !strcmp(m, "sbagman") ? M_SBAGMAN : !strcmp(m, "sbagmani") ? M_SBAGMANI :
	         !strcmp(m, "pickin") ? M_PICKIN : M_BOTANIC;
	s_pickin_map = s_mach >= M_PICKIN;
	s_hack_bagmans3 = strstr(m, ":bagmans3") != NULL;
	s_hack_botanic2 = strstr(m, ":botanic2") != NULL;
	uint32_t g1s = 0, g2s = 0, ps = 0, cs = 0, ts = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *g2 = rbx_region("gfx2", &g2s), *prom = rbx_region("proms", &ps);
	const uint8_t *ctrl = rbx_region("5110ctrl", &cs), *trom = rbx_region("tmsprom", &ts);
	s_has_gfx2 = s_mach != M_PICKIN && g2 && g2s >= 0x2000;
	s_has_tms = (s_mach == M_BAGMAN || s_mach == M_SBAGMAN) && ctrl && cs >= 0x20 && trom && ts >= 0x2000;
	if (!s_rom || !g1 || g1s < 0x2000 || !prom || ps < 0x40 || (s_mach != M_PICKIN && !s_has_gfx2)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	make_palette(prom);
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw = rbx_port_find("DSW");
	s_squaitsa = rbx_port_find("DIAL_P1") >= 0;
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || decode_chars(&s_chr1, g1) || decode_sprites(&s_spr, g1) || (s_has_gfx2 && decode_chars(&s_chr2, g2))) {
		rbx_fail("%s: out of memory", g->set);
		bag_exit();
		return -1;
	}
	const uint32_t ayclk = s_mach >= M_PICKIN ? 1500000 : 1536000;
	for (int i = 0; i < 2; i++)   // (0.40 each)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, ayclk, AY8910_LEGACY_OUTPUT, 102, 4, 0);
	s_ay[0].port_a_read = ay_pa;
	s_ay[0].port_b_read = ay_pb;
	if (s_mach == M_PICKIN) {   // (needed to avoid spurious credits)
		s_ay[1].port_a_read = ay_ff;
		s_ay[1].port_b_read = ay_ff;
	}
	s_ay_rate = ay8910_rate(&s_ay[0]);
	if (s_has_tms) {
		s_tmsprom.prom = ctrl;
		s_tmsprom.rom = trom;
	}
	if (rbx_audio_setup(s_ay_rate) || rbx_video_setup(VIS_W, VIS_H, 64)) {
		rbx_fail("%s: out of memory", g->set);
		bag_exit();
		return -1;
	}
	bag_reset();
	return 0;
}

static int bag_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "bagman", &b, (uint32_t)offsetof(struct bag_state, state_end));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		const z80 keep = s_z80;
		z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
		z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
		s_z80 = z;
	}
	rc |= rbx_state_io(ctx, "ay0", &s_ay[0], ay8910_state_size());
	if (s_mach >= M_PICKIN)
		rc |= rbx_state_io(ctx, "ay1", &s_ay[1], ay8910_state_size());
	if (s_has_tms) {
		rc |= rbx_state_io(ctx, "tms5110", &s_tms, TMS5110_STATE_SIZE);
		rc |= rbx_state_io(ctx, "tmsprom", &s_tmsprom, TMSPROM_STATE_SIZE);
	}
	return rc ? -1 : 0;
}
static int bag_save(void *ctx) { return bag_state(ctx, 0); }
static int bag_load(void *ctx) { return bag_state(ctx, 1); }

const rbx_driver rbx_drv_bagman = { "Valadon Bagman", bag_init, bag_exit, bag_reset, bag_frame, bag_save, bag_load,
                                    bag_supported, bag_render, NULL };
