/*  Zilog Z8002. Ported from MAME 0.289 src/devices/cpu/z8000/z8000.cpp, z8000cpu.h (BSD-3-Clause,
    copyright-holders: Juergen Buchmueller, Ernesto Corvi); the opcodes (z8000ops.inc, z8000tbl.inc, z8000dab.inc)
    are MAME's z8000ops.hxx, z8000tbl.hxx and z8000dab.h turned into C by tools/conv_z8000.py.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "z8000.h"

#include <stdlib.h>
#include <string.h>

static z8002 *Z;   // the running CPU

// ---- the class members as the opcode sources name them ----
#define m_regs (Z->regs)
#define m_op (Z->op)
#define m_ppc (Z->ppc)
#define m_pc (Z->pc)
#define m_psapseg (Z->psapseg)
#define m_psapoff (Z->psapoff)
#define m_fcw (Z->fcw)
#define m_refresh (Z->refresh)
#define m_nspseg (Z->nspseg)
#define m_nspoff (Z->nspoff)
#define m_irq_req (Z->irq_req)
#define m_irq_vec (Z->irq_vec)
#define m_op_valid (Z->op_valid)
#define m_irq_state (Z->irq_state)
#define m_nmi_state (Z->nmi_state)
#define m_mi (Z->mi)
#define m_halt (Z->halt)
#define m_icount (Z->icount)
#define m_vector_mult 1
// (one bus for program, data and stack)
#define m_data 0
#define m_stack 0
#define m_program 0
#define m_ns_out(x) ((void)0)
#define m_mo_out(x) ((void)0)
#define logerror(...) ((void)0)
#define LOG(...) ((void)0)
#define printf(...) ((void)0)
#define CLEAR_LINE 0
#define ASSERT_LINE 1
#define get_segmented_mode() 0

#define Z8000_EPU 0x80
#define Z8000_TRAP 0x40
#define Z8000_NMI 0x20
#define Z8000_SEGTRAP 0x10
#define Z8000_NVI 0x08
#define Z8000_VI 0x04
#define Z8000_SYSCALL 0x02
#define Z8000_RESET 0x01

// ---- z8000cpu.h (little-endian host) ----
#define RB(n) m_regs.B[((((n) & 7) << 1) | (((n) & 8) >> 3)) ^ 7]
#define RW(n) m_regs.W[(n) ^ 3]
#define RL(n) m_regs.L[((n) >> 1) ^ 1]
#define RQ(n) m_regs.Q[(n) >> 2]

#define SP (get_segmented_mode() ? 14 : 15)

#define RST (PSA_ADDR() + 0)
#define EPU (PSA_ADDR() + m_vector_mult * 0x0004)
#define TRAP (PSA_ADDR() + m_vector_mult * 0x0008)
#define SYSCALL (PSA_ADDR() + m_vector_mult * 0x000c)
#define SEGTRAP (PSA_ADDR() + m_vector_mult * 0x0010)
#define NMI (PSA_ADDR() + m_vector_mult * 0x0014)
#define NVI (PSA_ADDR() + m_vector_mult * 0x0018)
#define VI (PSA_ADDR() + m_vector_mult * 0x001c)
#define VEC00 (PSA_ADDR() + m_vector_mult * 0x001e)

#define F_SEG 0x8000
#define F_S_N 0x4000
#define F_EPU 0x2000
#define F_VIE 0x1000
#define F_NVIE 0x0800
#define F_10 0x0400
#define F_9 0x0200
#define F_8 0x0100
#define F_C 0x0080
#define F_Z 0x0040
#define F_S 0x0020
#define F_PV 0x0010
#define F_DA 0x0008
#define F_H 0x0004
#define F_1 0x0002
#define F_0 0x0001

#define OP0 0
#define OP1 1
#define OP2 2

#define NIB0 12
#define NIB1 8
#define NIB2 4
#define NIB3 0

#define S08 0x80
#define S16 0x8000
#define S32 0x80000000

#define GET_C ((m_fcw >> 7) & 1)
#define GET_Z ((m_fcw >> 6) & 1)
#define GET_S ((m_fcw >> 5) & 1)
#define GET_PV ((m_fcw >> 4) & 1)
#define GET_DA ((m_fcw >> 3) & 1)
#define GET_H ((m_fcw >> 2) & 1)

#define CLR_C m_fcw &= ~F_C
#define CLR_Z m_fcw &= ~F_Z
#define CLR_S m_fcw &= ~F_S
#define CLR_P m_fcw &= ~F_PV
#define CLR_V m_fcw &= ~F_PV
#define CLR_DA m_fcw &= ~F_DA
#define CLR_H m_fcw &= ~F_H

#define CLR_CZS m_fcw &= ~(F_C | F_Z | F_S)
#define CLR_CZSP m_fcw &= ~(F_C | F_Z | F_S | F_PV)
#define CLR_CZSV m_fcw &= ~(F_C | F_Z | F_S | F_PV)
#define CLR_CZSVH m_fcw &= ~(F_C | F_Z | F_S | F_PV | F_H)
#define CLR_ZS m_fcw &= ~(F_Z | F_S)
#define CLR_ZSV m_fcw &= ~(F_Z | F_S | F_PV)
#define CLR_ZSP m_fcw &= ~(F_Z | F_S | F_PV)

#define SET_C m_fcw |= F_C
#define SET_Z m_fcw |= F_Z
#define SET_S m_fcw |= F_S
#define SET_P m_fcw |= F_PV
#define SET_V m_fcw |= F_PV
#define SET_DA m_fcw |= F_DA
#define SET_H m_fcw |= F_H

#define SET_SC m_fcw |= F_C | F_S

#define CC0 (0)
#define CC1 (GET_PV ^ GET_S)
#define CC2 (GET_Z | (GET_PV ^ GET_S))
#define CC3 (GET_Z | GET_C)
#define CC4 GET_PV
#define CC5 GET_S
#define CC6 GET_Z
#define CC7 GET_C

#define CC8 (1)
#define CC9 !(GET_PV ^ GET_S)
#define CCA !(GET_Z | (GET_PV ^ GET_S))
#define CCB !(GET_Z | GET_C)
#define CCC !GET_PV
#define CCD !GET_S
#define CCE !GET_Z
#define CCF !GET_C

#define GET_BIT(o) uint16_t bit = 1 << (get_operand(o) & 15)
#define GET_CCC(o, s) uint8_t cc = (get_operand(o) >> (s)) & 15

#define GET_DST(o, s) uint8_t dst = (get_operand(o) >> (s)) & 15
#define GET_SRC(o, s) uint8_t src = (get_operand(o) >> (s)) & 15
#define GET_IDX(o, s) uint8_t idx = (get_operand(o) >> (s)) & 15
#define GET_CNT(o, s) int8_t cnt = (get_operand(o) >> (s)) & 15
#define GET_IMM4(o, s) uint8_t imm4 = (get_operand(o) >> (s)) & 15

#define GET_I4M1(o, s) uint8_t i4p1 = ((get_operand(o) >> (s)) & 15) + 1
#define GET_IMM1(o, s) uint8_t imm1 = (get_operand(o) >> (s)) & 2
#define GET_IMM2(o, s) uint8_t imm2 = (get_operand(o) >> (s)) & 3
#define GET_IMM3(o, s) uint8_t imm3 = (get_operand(o) >> (s)) & 7

#define GET_IMM8(o) uint8_t imm8 = (uint8_t)get_operand(o)

#define GET_IMM16(o) uint16_t imm16 = get_operand(o)
#define GET_IDX16(o) uint32_t idx16 = get_operand(o)
#define GET_IMM32 uint32_t imm32 = get_operand(1); imm32 = (imm32 << 16) + get_operand(2)
#define GET_DSP7 uint8_t dsp7 = get_operand(0) & 127
#define GET_DSP8 int8_t dsp8 = (int8_t)get_operand(0)
#define GET_DSP16 uint16_t tmp16 = get_operand(1); uint32_t dsp16 = addr_add(m_pc, (int16_t)tmp16)
#define GET_ADDR(o) uint32_t addr = (uint32_t)get_addr_operand(o)
#define GET_ADDR_RAW(o) uint32_t addr = (uint32_t)get_raw_addr_operand(o)

// ---- z8000.cpp: the bus ----
static uint32_t addr_add(uint32_t addr, uint32_t addend) { return (addr & 0xffff0000) | ((addr + addend) & 0xffff); }
static uint32_t addr_sub(uint32_t addr, uint32_t subtrahend) { return (addr & 0xffff0000) | ((addr - subtrahend) & 0xffff); }

#include "z8000dab.inc"

static inline uint16_t rd_word(uint32_t a)
{
	a &= 0xfffe;
	return Z->read_word(Z->user, a);
}

static inline uint16_t fetch_word(uint32_t a)
{
	a &= 0xfffe;
	if (a < Z->op_rom_end)
		return Z->op_rom[a >> 1];
	return Z->read_word(Z->user, a);
}

static uint16_t RDOP(void)
{
	const uint16_t res = fetch_word(m_pc);
	m_pc += 2;
	return res;
}

static uint32_t get_operand(int opnum)
{
	if (!(m_op_valid & (1 << opnum))) {
		m_op[opnum] = fetch_word(m_pc);
		m_pc += 2;
		m_op_valid |= (uint16_t)(1 << opnum);
	}
	return m_op[opnum];
}

static uint32_t get_addr_operand(int opnum)
{
	if (!(m_op_valid & (1 << opnum))) {
		m_op[opnum] = fetch_word(m_pc);
		m_pc += 2;
		m_op_valid |= (uint16_t)(1 << opnum);
	}
	return m_op[opnum];
}

static uint32_t get_raw_addr_operand(int opnum) { return get_addr_operand(opnum); }

static uint8_t RDMEM_B(int space, uint32_t addr)
{
	(void)space;
	const uint16_t w = rd_word(addr);
	return (uint8_t)((addr & 1) ? w : w >> 8);
}

static uint16_t RDMEM_W(int space, uint32_t addr)
{
	(void)space;
	return rd_word(addr);
}

static uint32_t RDMEM_L(int space, uint32_t addr)
{
	(void)space;
	addr &= ~1u;
	const uint32_t result = (uint32_t)rd_word(addr) << 16;
	return result + rd_word(addr_add(addr, 2));
}

static void WRMEM_B(int space, uint32_t addr, uint8_t value)
{
	(void)space;
	const uint16_t value16 = (uint16_t)(value | (value << 8));
	Z->write_word(Z->user, addr & 0xfffe, value16, (addr & 1) ? 0x00ff : 0xff00);
}

static void WRMEM_W(int space, uint32_t addr, uint16_t value)
{
	(void)space;
	Z->write_word(Z->user, addr & 0xfffe, value, 0xffff);
}

static void WRMEM_L(int space, uint32_t addr, uint32_t value)
{
	(void)space;
	addr &= ~1u;
	Z->write_word(Z->user, addr & 0xfffe, (uint16_t)(value >> 16), 0xffff);
	Z->write_word(Z->user, addr_add(addr, 2) & 0xfffe, (uint16_t)value, 0xffff);
}

static uint16_t port_rd(int mode, uint16_t a) { return Z->read_port ? Z->read_port(Z->user, mode, a) : 0xffff; }

static uint8_t RDPORT_B(int mode, uint16_t addr)
{
	const uint16_t w = port_rd(mode, (uint16_t)(addr & ~1));
	return (uint8_t)((addr & 1) ? w : w >> 8);
}

static uint16_t RDPORT_W(int mode, uint16_t addr)
{
	const uint16_t w = port_rd(mode, (uint16_t)(addr & ~1));
	return (addr & 1) ? (uint16_t)((w >> 8) | (w << 8)) : w;
}

static void WRPORT_B(int mode, uint16_t addr, uint8_t value)
{
	if (Z->write_port)
		Z->write_port(Z->user, mode, (uint16_t)(addr & ~1), (uint16_t)(value | (value << 8)), (addr & 1) ? 0x00ff : 0xff00);
}

static void WRPORT_W(int mode, uint16_t addr, uint16_t value)
{
	if (Z->write_port)
		Z->write_port(Z->user, mode, (uint16_t)(addr & ~1),
		              (addr & 1) ? (uint16_t)((value >> 8) | (value << 8)) : value, 0xffff);
}

static void cycles(int n) { m_icount -= n; }

static uint8_t z8000_zsp[256];   // zero, sign and parity flags for logical byte operations

static uint32_t adjust_addr_for_nonseg_mode(uint32_t addr) { return addr; }
static uint32_t PSA_ADDR(void) { return m_psapoff; }
static uint32_t F_SEG_Z8001(void) { return 0; }
static void PUSHW(uint8_t dst, uint16_t value);
static void CHANGE_FCW(uint16_t fcw);
static void PUSH_PC(void) { PUSHW(SP, (uint16_t)m_pc); }
static uint32_t GET_PC(uint32_t VEC) { return RDMEM_W(m_data, VEC + 2); }
static uint32_t get_reset_pc(void) { return RDMEM_W(m_program, 4); }
static uint16_t GET_FCW(uint32_t VEC) { return RDMEM_W(m_data, VEC); }
static uint32_t read_irq_vector(void) { return RDMEM_W(m_data, VEC00 + 2 * (m_irq_vec & 0xff)); }

#include "z8000ops.inc"

typedef struct {
	int beg, end, step;
	int size, cycles;
	void (*opcode)(void);
} z8000_init;

#include "z8000tbl.inc"

static uint16_t *s_exec;       // (the opcode word's entry in s_table)
static uint8_t s_zsp_built;

void z8002_tables(void)
{
	if (s_zsp_built)
		return;
	if (!s_exec)
		s_exec = (uint16_t *)malloc(0x10000 * sizeof(uint16_t));
	if (!s_exec)
		return;
	for (int i = 0; i < 256; i++)
		z8000_zsp[i] = (uint8_t)(((i == 0) ? F_Z : 0) | ((i & 128) ? F_S : 0) |
		                         ((((i >> 7) ^ (i >> 6) ^ (i >> 5) ^ (i >> 4) ^ (i >> 3) ^ (i >> 2) ^ (i >> 1) ^ i) & 1) ? 0 : F_PV));
	for (const z8000_init *opc = s_table; opc->size; opc++)
		for (uint32_t val = (uint32_t)opc->beg; val <= (uint32_t)opc->end; val += (uint32_t)opc->step)
			s_exec[val] = (uint16_t)(opc - s_table);
	s_zsp_built = 1;
}

static void Interrupt(void)
{
	const uint16_t fcw = m_fcw;
	if (m_irq_req & Z8000_RESET) {
		m_pc = get_reset_pc();
		m_irq_req &= Z8000_NVI | Z8000_VI;
		CHANGE_FCW(RDMEM_W(m_program, 2));
	} else if (m_irq_req & Z8000_EPU) {
		CHANGE_FCW((uint16_t)(fcw | F_S_N | F_SEG_Z8001()));
		PUSH_PC();
		PUSHW(SP, fcw);
		PUSHW(SP, m_op[0]);
		m_pc = GET_PC(EPU);
		m_irq_req &= ~Z8000_EPU;
		CHANGE_FCW(GET_FCW(EPU));
	} else if (m_irq_req & Z8000_TRAP) {
		CHANGE_FCW((uint16_t)(fcw | F_S_N | F_SEG_Z8001()));
		PUSH_PC();
		PUSHW(SP, fcw);
		PUSHW(SP, m_op[0]);
		m_pc = GET_PC(TRAP);
		m_irq_req &= ~Z8000_TRAP;
		CHANGE_FCW(GET_FCW(TRAP));
	} else if (m_irq_req & Z8000_SYSCALL) {
		CHANGE_FCW((uint16_t)(fcw | F_S_N | F_SEG_Z8001()));
		PUSH_PC();
		PUSHW(SP, fcw);
		PUSHW(SP, m_op[0]);
		m_pc = GET_PC(SYSCALL);
		m_irq_req &= ~Z8000_SYSCALL;
		CHANGE_FCW(GET_FCW(SYSCALL));
	} else if (m_irq_req & Z8000_NMI) {
		m_irq_vec = 0xffff;   // (no acknowledge callback)
		m_halt = 0;
		CHANGE_FCW((uint16_t)(fcw | F_S_N | F_SEG_Z8001()));
		PUSH_PC();
		PUSHW(SP, fcw);
		PUSHW(SP, m_irq_vec);
		m_pc = GET_PC(NMI);
		m_irq_req &= ~Z8000_NMI;
		CHANGE_FCW(GET_FCW(NMI));
	} else if (m_irq_req & Z8000_SEGTRAP) {
		m_irq_vec = 0xffff;
		CHANGE_FCW((uint16_t)(fcw | F_S_N | F_SEG_Z8001()));
		PUSH_PC();
		PUSHW(SP, fcw);
		PUSHW(SP, m_irq_vec);
		m_pc = GET_PC(SEGTRAP);
		m_irq_req &= ~Z8000_SEGTRAP;
		CHANGE_FCW(GET_FCW(SEGTRAP));
	} else if ((m_irq_req & Z8000_VI) && (m_fcw & F_VIE)) {
		m_irq_vec = 0xffff;
		m_halt = 0;
		CHANGE_FCW((uint16_t)(fcw | F_S_N | F_SEG_Z8001()));
		PUSH_PC();
		PUSHW(SP, fcw);
		PUSHW(SP, m_irq_vec);
		m_pc = read_irq_vector();
		m_irq_req &= ~Z8000_VI;
		CHANGE_FCW(GET_FCW(VI));
	} else if ((m_irq_req & Z8000_NVI) && (m_fcw & F_NVIE)) {
		m_irq_vec = 0xffff;
		m_halt = 0;
		CHANGE_FCW((uint16_t)(fcw | F_S_N | F_SEG_Z8001()));
		PUSH_PC();
		PUSHW(SP, fcw);
		PUSHW(SP, m_irq_vec);
		m_pc = GET_PC(NVI);
		m_irq_req &= ~Z8000_NVI;
		CHANGE_FCW(GET_FCW(NVI));
	}
}

void z8002_init(z8002 *c)
{
	z8002_tables();
	memset((uint8_t *)c + Z8002_STATE_OFFSET, 0, Z8002_STATE_SIZE);
}

void z8002_reset(z8002 *c)
{
	c->irq_req |= Z8000_RESET;
	c->refresh &= 0x7fff;
	c->halt = 0;
}

int z8002_execute(z8002 *c, int budget)
{
	z8002 *const saved = Z;
	Z = c;
	c->icount = budget;
	do {
		if (c->irq_req)
			Interrupt();
		c->ppc = c->pc;
		if (c->halt)
			c->icount = 0;
		else {
			c->op[0] = RDOP();
			c->op_valid = 1;
			const z8000_init *e = &s_table[s_exec[c->op[0]]];
			c->icount -= e->cycles;
			e->opcode();
			c->op_valid = 0;
		}
	} while (c->icount > 0);
	const int used = budget - c->icount;
	c->total += (uint64_t)used;
	Z = saved;
	return used;
}

void z8002_set_input(z8002 *c, int line, int state)
{
	if (line == Z8002_NMI_LINE) {
		if (c->nmi_state == state)
			return;
		c->nmi_state = state;
		if (state)
			c->irq_req |= Z8000_NMI;
	} else if (line < 3) {
		c->irq_state[line] = state;
		if (line == Z8002_NVI_LINE) {
			if (!state) {
				if (!(c->fcw & F_NVIE))
					c->irq_req &= ~Z8000_NVI;
			} else if (c->fcw & F_NVIE)
				c->irq_req |= Z8000_NVI;
		} else if (line == Z8002_VI_LINE) {
			if (!state) {
				if (!(c->fcw & F_VIE))
					c->irq_req &= ~Z8000_VI;
			} else if (c->fcw & F_VIE)
				c->irq_req |= Z8000_VI;
		} else {
			if (!state)
				c->irq_req &= ~Z8000_SEGTRAP;
			else
				c->irq_req |= Z8000_SEGTRAP;
		}
	}
}
