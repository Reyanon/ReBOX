/*  Hitachi HMCS40 family 4-bit MCU, ported from MAME 0.289 src/devices/cpu/hmcs40/hmcs40.cpp and hmcs40op.cpp
    (BSD-3-Clause, copyright-holders: hap).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "hmcs40.h"

#include <string.h>

#define S (c->st)

static uint8_t ram_addr(const hmcs40_t *c, uint8_t a)
{
	a &= c->datamask;
	if (c->family == HMCS40_FAMILY_43) {   // (data_80x4: 0x40-0x4f mirrored over 0x40-0x7f)
		if (a >= 0x40)
			a = 0x40 | (a & 0x0f);
	} else if (c->family != HMCS40_FAMILY_46 && c->family != HMCS40_FAMILY_47) {   // (data_160x4)
		if (a >= 0x80)
			a = (a & 0xc0) | (a & 0x0f);
	}
	return a;
}

static uint8_t ram_r(hmcs40_t *c) { return S.ram[ram_addr(c, (uint8_t)(S.x << 4 | S.y))] & 0xf; }
static void ram_w(hmcs40_t *c, uint8_t d) { S.ram[ram_addr(c, (uint8_t)(S.x << 4 | S.y))] = d & 0xf; }

static uint16_t prg_r(const hmcs40_t *c, uint32_t a)
{
	a &= c->prgmask;
	return a < c->rom_words ? (uint16_t)(c->rom[a * 2] | c->rom[a * 2 + 1] << 8) : 0;
}

static void pop_stack(hmcs40_t *c)
{
	S.pc = S.stack[0] & c->pcmask;
	for (int i = 0; i < c->stack_levels - 1; i++)
		S.stack[i] = S.stack[i + 1];
}

static void push_stack(hmcs40_t *c)
{
	for (int i = c->stack_levels - 1; i >= 1; i--)
		S.stack[i] = S.stack[i - 1];
	S.stack[0] = S.pc;
}

// ---- i/o ----
static void write_r_raw(hmcs40_t *c, int index, uint8_t data)
{
	index &= 7;
	data &= 0xf;
	S.r[index] = data;
	if (c->write_r)
		c->write_r(c->user, index, data);
}

static uint8_t read_r(hmcs40_t *c, int index)
{
	index &= 7;
	const uint8_t inp = c->read_r ? c->read_r(c->user, index) : (uint8_t)(c->polarity & 0xf);
	return (uint8_t)((c->polarity ? (inp & S.r[index]) : (inp | S.r[index])) & 0xf);
}

static void write_r(hmcs40_t *c, int index, uint8_t data)
{
	index &= 7;
	switch (c->family) {
	case HMCS40_FAMILY_43: if (index != 0 && index < 4) write_r_raw(c, index, data); break;
	case HMCS40_FAMILY_44: if (index < 6) write_r_raw(c, index, data); break;
	case HMCS40_FAMILY_45: if (index != 7) write_r_raw(c, index, data); break;
	case HMCS40_FAMILY_46: if (index != 6) write_r_raw(c, index, data); break;
	default: write_r_raw(c, index, data); break;
	}
}

static int read_d(hmcs40_t *c, int index)
{
	index &= 0xf;
	const uint16_t inp = c->read_d ? c->read_d(c->user) : c->polarity;
	return c->polarity ? ((inp & S.d) >> index) & 1 : ((inp | S.d) >> index) & 1;
}

static void write_d(hmcs40_t *c, int index, int state)
{
	index &= 0xf;
	const uint16_t mask = (uint16_t)(1 << index);
	S.d = (uint16_t)((S.d & ~mask) | (state ? mask : 0));
	if (c->write_d)
		c->write_d(c->user, S.d);
}

static void reset_io(hmcs40_t *c)
{
	S.d = c->polarity;
	if (c->write_d)
		c->write_d(c->user, c->polarity);
	for (int i = 0; i < 8; i++)
		write_r_raw(c, i, (uint8_t)c->polarity);
}

// ---- timer ----
static void clock_timer(hmcs40_t *c)
{
	S.tc = (S.tc + 1) & 0xf;
	if (S.tc == 0 && !S.tf) {
		S.irt = 1;
		S.tf = 1;
	}
}

static void cycle(hmcs40_t *c)
{
	S.icount--;
	S.prescaler = (S.prescaler + 1) & 0x3f;
	if (S.prescaler == 0 && !S.cf)
		clock_timer(c);
}

static void take_interrupt(hmcs40_t *c)
{
	push_stack(c);
	S.ie = 0;
	S.pc = (uint16_t)(0x3f | (S.iri ? 0x40 : 0));
	if (S.iri)
		S.iri = 0;
	else
		S.irt = 0;
	S.prev_pc = S.pc;
	cycle(c);
}

void hmcs40_set_input(hmcs40_t *c, int line, int state)
{
	state = state ? 1 : 0;
	if (line == HMCS40_INPUT_HLT && state != S.halt) {
		S.halt = (uint8_t)state;
		return;
	}
	if (line != 0 && line != 1)
		return;
	if (state && !S.intl[line]) {
		if (!S.iflag[line]) {
			S.eint_line = (int8_t)line;
			S.iri = 1;
			S.iflag[line] = 1;
		}
		if (S.cf && line == 1)
			clock_timer(c);
	}
	S.intl[line] = (uint8_t)state;
}

static void increment_pc(hmcs40_t *c)
{
	// (the lower 6 bits are a LFSR, as the TI TMS1000's)
	const uint8_t mask = 0x3f;
	const uint8_t low = S.pc & mask;
	int fb = (low << 1 & 0x20) == (low & 0x20);
	if (low == (mask >> 1))
		fb = 1;
	else if (low == mask)
		fb = 0;
	S.pc = (uint16_t)((S.pc & ~mask) | ((S.pc << 1 | fb) & mask));
}

void hmcs40_init(hmcs40_t *c, int family, int cmos, const uint8_t *rom, uint32_t rom_bytes)
{
	memset(c, 0, sizeof(*c));
	c->family = family;
	c->polarity = cmos ? 0xffff : 0;
	int pcwidth, prgwidth, datawidth;
	switch (family) {
	case HMCS40_FAMILY_43: c->stack_levels = 3; pcwidth = 10; prgwidth = 11; datawidth = 7; break;
	case HMCS40_FAMILY_46:
	case HMCS40_FAMILY_47: c->stack_levels = 4; pcwidth = 12; prgwidth = 12; datawidth = 8; break;
	default: c->stack_levels = 4; pcwidth = 11; prgwidth = 12; datawidth = 8; break;
	}
	c->pcmask = (uint16_t)((1 << pcwidth) - 1);
	c->prgmask = (uint16_t)((1 << prgwidth) - 1);
	c->datamask = (uint8_t)((1 << datawidth) - 1);
	c->rom = rom;
	c->rom_words = rom_bytes / 2;
	S.s = 1;
}

void hmcs40_reset(hmcs40_t *c)
{
	S.pc = c->pcmask;
	S.prev_op = S.op = 0;
	S.cf = 0;
	S.ie = 0;
	S.iri = S.irt = 0;
	S.iflag[0] = S.iflag[1] = S.tf = 1;
	reset_io(c);
	if (c->family == HMCS40_FAMILY_46 || c->family == HMCS40_FAMILY_47)
		S.r[7] |= 1;
}

static void op_xsp(hmcs40_t *c)
{
	if (S.op & 1) {
		const uint8_t t = S.x;
		S.x = S.spx;
		S.spx = t;
	}
	if (S.op & 2) {
		const uint8_t t = S.y;
		S.y = S.spy;
		S.spy = t;
	}
}
static void op_iy(hmcs40_t *c)
{
	S.y = (S.y + 1) & 0xf;
	S.s = S.y != 0;
}
static void op_dy(hmcs40_t *c)
{
	S.y = (S.y - 1) & 0xf;
	S.s = S.y != 0xf;
}
static void op_rtn(hmcs40_t *c) { pop_stack(c); }

static void op_p(hmcs40_t *c)
{
	cycle(c);
	const uint16_t address = (uint16_t)(S.a | S.b << 4 | S.c << 8 | (S.op & 7) << 9 | (S.pc & ~0x3f));
	uint16_t data = prg_r(c, address);
	if (data & 0x100) {   // B3 B2 B1 B0 A0 A1 A2 A3
		S.a = (uint8_t)((data & 1) << 3 | (data & 2) << 1 | (data & 4) >> 1 | (data & 8) >> 3);
		S.b = (data >> 4) & 0xf;
	}
	if (data & 0x200) {   // R20 R21 R22 R23 R30 R31 R32 R33
		uint8_t v = 0;
		for (int i = 0; i < 8; i++)
			v |= (uint8_t)(((data >> i) & 1) << (7 - i));
		write_r(c, 2, v & 0xf);
		write_r(c, 3, v >> 4 & 0xf);
	}
}

static void step(hmcs40_t *c)
{
	if ((S.prev_op & 0x7e0) == 0x340)   // (LPU is handled one cycle later)
		S.pc = (uint16_t)(((S.pc_upper << 6) | (S.pc & 0x3f)) & c->pcmask);
	S.prev_op = S.op;
	S.prev_pc = S.pc;
	if (S.ie && (S.iri || S.irt) && !S.block_int)
		take_interrupt(c);
	S.block_int = 0;

	S.op = prg_r(c, S.pc) & 0x3ff;
	const uint16_t op = S.op;
	S.i = (uint8_t)((op & 1) << 3 | (op & 2) << 1 | (op & 4) >> 1 | (op & 8) >> 3);   // (reversed bit order)
	increment_pc(c);
	cycle(c);

	switch (op & 0x3f0) {
	case 0x1c0: case 0x1d0: case 0x1e0: case 0x1f0:   // BR
		if (S.s)
			S.pc = (uint16_t)((S.pc & ~0x3f) | (op & 0x3f));
		else
			S.s = 1;
		return;
	case 0x3c0: case 0x3d0: case 0x3e0: case 0x3f0:   // CAL
		if (S.s) {
			S.block_int = 1;
			push_stack(c);
			S.pc = op & 0x3f;
		} else
			S.s = 1;
		return;
	case 0x340: case 0x350:   // LPU
		if (S.s) {
			S.block_int = 1;
			S.pc_upper = op & 0x1f;
			if (c->family == HMCS40_FAMILY_46 || c->family == HMCS40_FAMILY_47)
				S.pc_upper |= (uint8_t)(~S.r[7] << 5 & 0x20);
		} else
			S.op |= 0x400;
		return;
	case 0x010: ram_w(c, S.i); op_iy(c); return;   // LMIIY
	case 0x070: S.a = S.i; return;                  // LAI
	case 0x080:                                      // AI
		S.a += S.i;
		S.s = (S.a >> 4) & 1;
		S.a &= 0xf;
		return;
	case 0x0f0: {                                    // XAMR
		uint8_t address = op & 0xf;
		if (c->family == HMCS40_FAMILY_43)
			address |= (address < 4) ? (uint8_t)(address << 4) : 0x40;
		else
			address |= 0xf0;
		address = ram_addr(c, address);
		const uint8_t old = S.a;
		S.a = S.ram[address] & 0xf;
		S.ram[address] = old & 0xf;
		return;
	}
	case 0x140: S.x = S.i; return;                  // LXI
	case 0x150: S.y = S.i; return;                  // LYI
	case 0x160: S.b = S.i; return;                  // LBI
	case 0x170: S.tc = S.i; S.prescaler = 0; return;   // LTI
	case 0x210: S.s = S.i != ram_r(c); return;      // MNEI
	case 0x270: S.s = S.a <= S.i; return;           // ALEI
	case 0x280: S.s = S.y != S.i; return;           // YNEI
	}
	switch (op & 0x3fc) {
	case 0x0c0: case 0x0c4: S.a = read_r(c, op & 7); return;   // LAR
	case 0x0e0: case 0x0e4: S.b = read_r(c, op & 7); return;   // LBR
	case 0x2c0: case 0x2c4: write_r(c, op & 7, S.a); return;   // LRA
	case 0x2e0: case 0x2e4: write_r(c, op & 7, S.b); return;   // LRB
	case 0x360: case 0x364:                                     // TBR
		S.pc = (uint16_t)((S.a | S.b << 4 | S.c << 8 | (op & 7) << 9 | (S.pc & ~0x3f)) & c->pcmask);
		return;
	case 0x368: case 0x36c: op_p(c); return;
	case 0x000: op_xsp(c); return;
	case 0x004: ram_w(c, (uint8_t)(ram_r(c) | (1 << (op & 3)))); return;    // SEM
	case 0x008: S.a = ram_r(c); op_xsp(c); return;                          // LAM
	case 0x020: S.b = ram_r(c); op_xsp(c); return;                          // LBM
	case 0x0d0: write_d(c, op & 3, 1); return;                              // SEDD
	case 0x200: S.s = (ram_r(c) >> (op & 3)) & 1; return;                   // TM
	case 0x204: ram_w(c, (uint8_t)(ram_r(c) & ~(1 << (op & 3)))); return;   // REM
	case 0x208: {                                                           // XMA
		const uint8_t old = S.a;
		S.a = ram_r(c);
		ram_w(c, old);
		op_xsp(c);
		return;
	}
	case 0x220: {                                                           // XMB
		const uint8_t old = S.b;
		S.b = ram_r(c);
		ram_w(c, old);
		op_xsp(c);
		return;
	}
	case 0x2d0: write_d(c, op & 3, 0); return;                              // REDD
	}
	switch (op) {
	case 0x024: S.s = S.b <= ram_r(c); return;   // BLEM
	case 0x030:                                    // AMC
		S.a = (uint8_t)(S.a + ram_r(c) + S.c);
		S.c = (S.a >> 4) & 1;
		S.s = S.c;
		S.a &= 0xf;
		return;
	case 0x034:                                    // AM
		S.a = (uint8_t)(S.a + ram_r(c));
		S.s = (S.a >> 4) & 1;
		S.a &= 0xf;
		return;
	case 0x03c: S.tc = S.a; S.prescaler = 0; return;   // LTA
	case 0x040: S.x = S.a; return;                     // LXA
	case 0x045:                                        // DAS
		if (!S.c || S.a > 9) {
			S.a = (S.a + 10) & 0xf;
			S.c = 0;
		}
		return;
	case 0x046:                                        // DAA
		if (S.c || S.a > 9) {
			S.a = (S.a + 6) & 0xf;
			S.c = 1;
		}
		return;
	case 0x04c: S.c = 0; return;                       // REC
	case 0x04f: S.c = 1; return;                       // SEC
	case 0x050: S.y = S.a; return;                     // LYA
	case 0x054: op_iy(c); return;
	case 0x058:                                        // AYY
		S.y += S.a;
		S.s = (S.y >> 4) & 1;
		S.y &= 0xf;
		return;
	case 0x060: S.b = S.a; return;                     // LBA
	case 0x064:                                        // IB
		S.b = (S.b + 1) & 0xf;
		S.s = S.b != 0;
		return;
	case 0x090: write_d(c, S.y, 1); return;            // SED
	case 0x094: S.s = (uint8_t)read_d(c, S.y); return; // TD
	case 0x0a0: S.iflag[1] = 1; return;                // SEIF1
	case 0x0a1: S.cf = 1; return;                      // SECF
	case 0x0a2: S.iflag[0] = 1; return;                // SEIF0
	case 0x0a4: S.ie = 1; return;                      // SEIE
	case 0x0a5: S.tf = 1; return;                      // SETF
	case 0x110: case 0x111: ram_w(c, S.a); op_iy(c); op_xsp(c); return;   // LMAIY
	case 0x114: case 0x115: ram_w(c, S.a); op_dy(c); op_xsp(c); return;   // LMADY
	case 0x118: S.a = S.y; return;                     // LAY
	case 0x120: S.a |= S.b; return;                    // OR
	case 0x124: S.s = S.a != ram_r(c); return;         // ANEM
	case 0x1a0: S.s = S.iflag[1]; return;              // TIF1
	case 0x1a1: S.s = S.intl[1]; return;               // TI1
	case 0x1a2: S.s = S.iflag[0]; return;              // TIF0
	case 0x1a3: S.s = S.intl[0]; return;               // TI0
	case 0x1a5: S.s = S.tf; return;                    // TTF
	case 0x224: {                                      // ROTR
		const uint8_t cc = S.a & 1;
		S.a = (uint8_t)(S.a >> 1 | S.c << 3);
		S.c = cc;
		return;
	}
	case 0x225:                                        // ROTL
		S.a = (uint8_t)(S.a << 1 | S.c);
		S.c = (S.a >> 4) & 1;
		S.a &= 0xf;
		return;
	case 0x230:                                        // SMC
		S.a = (uint8_t)(ram_r(c) - S.a - (S.c ^ 1));
		S.c = (uint8_t)((~S.a >> 4) & 1);
		S.s = S.c;
		S.a &= 0xf;
		return;
	case 0x234: S.s = S.a <= ram_r(c); return;         // ALEM
	case 0x23c: S.a = S.tc; return;                    // LAT
	case 0x240: S.a = S.spx; return;                   // LASPX
	case 0x244: S.a = (uint8_t)(0 - S.a) & 0xf; return;   // NEGA
	case 0x24f: S.s = S.c; return;                     // TC
	case 0x250: S.a = S.spy; return;                   // LASPY
	case 0x254: op_dy(c); return;
	case 0x258:                                        // SYY
		S.y = (uint8_t)(S.y - S.a);
		S.s = (uint8_t)((~S.y >> 4) & 1);
		S.y &= 0xf;
		return;
	case 0x260: S.a = S.b; return;                     // LAB
	case 0x267:                                        // DB
		S.b = (S.b - 1) & 0xf;
		S.s = S.b != 0xf;
		return;
	case 0x290: write_d(c, S.y, 0); return;            // RED
	case 0x2a0: S.iflag[1] = 0; return;                // REIF1
	case 0x2a1: S.cf = 0; return;                      // RECF
	case 0x2a2: S.iflag[0] = 0; return;                // REIF0
	case 0x2a4: S.ie = 0; return;                      // REIE
	case 0x2a5: S.tf = 0; return;                      // RETF
	case 0x320: S.b ^= 0xf; return;                    // COMB
	case 0x324: S.s = S.b != ram_r(c); return;         // BNEM
	case 0x3a4: S.ie = 1; op_rtn(c); return;           // RTNI
	case 0x3a7: op_rtn(c); return;                     // RTN
	}
}

int hmcs40_execute(hmcs40_t *c, int cycles)
{
	if (S.halt) {   // (the internal clock stops: the time passes, MAME's icount = 0)
		S.icount = 0;
		return cycles;
	}
	// (MAME's icount: an overrun of the last call is taken off this one)
	const int start = S.icount + cycles;
	S.icount = start;
	while (S.icount > 0)
		step(c);
	return start - S.icount;
}
