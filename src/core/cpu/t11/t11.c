/*  DEC T-11, ported to C99 from MAME src/devices/cpu/t11/t11.cpp (BSD-3-Clause, copyright-holders: Aaron Giles);
    the opcodes are t11ops.inc (tools/conv_t11.py from t11ops.hxx, t11table.hxx).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "t11.h"
#include "../../cheat_cpu.h"

#include <stdbool.h>
#include <string.h>

// the T-11's instruction set (MAME c_insn_set of t11_device)
enum { IS_LEIS = 1 << 0, IS_EIS = 1 << 1, IS_MFPT = 1 << 2, IS_MXPS = 1 << 3, IS_T11 = 1 << 4, IS_VM1 = 1 << 5,
       IS_VM2 = 1 << 6 };
#define c_insn_set (IS_LEIS | IS_MFPT | IS_MXPS | IS_T11)

enum { T11_RESERVED = 000, T11_TIMEOUT = 004, T11_ILLINST = 010, T11_BPT = 014, T11_IOT = 020, T11_PWRFAIL = 024,
       T11_EMT = 030, T11_TRAP = 034, VM1_EVNT = 0100, VM1_IRQ3 = 0270, VM1_HALT = 0160002, VM2_HALT = 0170 };
enum { VM1_STACK = 0177674, VM1_SEL1 = 0177716, SEL1_HALT = 010, MCIR_ILL = -2, MCIR_SET = -1, MCIR_WAIT = 0,
       MCIR_NONE = 1, MCIR_HALT = 2, MCIR_IRQ = 3 };

#define BIT(x, n) (((x) >> (n)) & 1)

// the members as MAME names them
#define m_reg c->reg
#define m_psw c->psw
#define m_icount c->icount
#define m_wait_state c->wait_state
#define m_check_irqs c->check_irqs
#define m_trace_trap c->trace_trap
#define m_initial_pc c->initial_pc
#define m_mcir c->mcir
#define m_vsel c->vsel
#define m_out_reset_func(s) do { if ((s) && c->reset_out) c->reset_out(c->ctx); } while (0)
#define ASSERT_LINE 1
#define CLEAR_LINE 0

#define REGD(x) m_reg[x].d
#define REGW(x) m_reg[x].w.l
#define REGB(x) m_reg[x].b.l
#define SP      REGW(6)
#define PC      REGW(7)
#define SPD     REGD(6)
#define PCD     REGD(7)
#define PSW     m_psw.b.l

static inline void t11_tap(t11_t *c, int addr)
{
	if (c->tap && (c->tap_all || ((unsigned)addr >= c->tap_lo && (unsigned)addr <= c->tap_hi)))
		c->tap(c->ctx, (uint16_t)(addr & 0xfffe));
}
static inline int t11_rbyte(t11_t *c, int addr)
{
	addr &= 0xffff;
	t11_tap(c, addr);
	const uint8_t *p = c->rpage[addr >> 8];
	return p ? p[addr & 0xff] : c->read8(c->ctx, (uint16_t)addr);
}
static inline void t11_wbyte(t11_t *c, int addr, int data)
{
	addr &= 0xffff;
	t11_tap(c, addr);
	uint8_t *p = c->wpage[addr >> 8];
	if (p)
		p[addr & 0xff] = (uint8_t)data;
	else
		c->write8(c->ctx, (uint16_t)addr, (uint8_t)data);
}
static inline int t11_rword(t11_t *c, int addr)
{
	addr &= 0xfffe;
	t11_tap(c, addr);
	const uint8_t *p = c->rpage[addr >> 8];
	if (p) {
		uint16_t v;
		memcpy(&v, p + (addr & 0xff), 2);
		return v;
	}
	return c->read16(c->ctx, (uint16_t)addr);
}
static inline void t11_wword(t11_t *c, int addr, int data)
{
	addr &= 0xfffe;
	t11_tap(c, addr);
	uint8_t *p = c->wpage[addr >> 8];
	if (p) {
		const uint16_t v = (uint16_t)data;
		memcpy(p + (addr & 0xff), &v, 2);
	} else
		c->write16(c->ctx, (uint16_t)addr, (uint16_t)data);
}
static inline int t11_ropcode(t11_t *c)
{
	const int v = t11_rword(c, PC & 0xfffe);
	PC += 2;
	return v;
}
static inline void t11_push(t11_t *c, int val)
{
	SP -= 2;
	t11_wword(c, SPD, val);
}
static inline int t11_pop(t11_t *c)
{
	const int r = t11_rword(c, SPD);
	SP += 2;
	return r;
}
#define ROPCODE() t11_ropcode(c)
#define RBYTE(a) t11_rbyte(c, (a))
#define WBYTE(a, d) t11_wbyte(c, (a), (d))
#define RWORD(a) t11_rword(c, (a))
#define WWORD(a, d) t11_wword(c, (a), (d))
#define PUSH(v) t11_push(c, (v))
#define POP() t11_pop(c)

#define CFLAG 1
#define VFLAG 2
#define ZFLAG 4
#define NFLAG 8
#define GET_C (PSW & CFLAG)
#define GET_V (PSW & VFLAG)
#define GET_Z (PSW & ZFLAG)
#define GET_N (PSW & NFLAG)
#define GET_T (PSW & (1 << 4))
#define GET_I (PSW & (1 << 7))
#define CLR_C (PSW &= ~CFLAG)
#define CLR_V (PSW &= ~VFLAG)
#define CLR_Z (PSW &= ~ZFLAG)
#define CLR_N (PSW &= ~NFLAG)
#define SET_C (PSW |= CFLAG)
#define SET_V (PSW |= VFLAG)
#define SET_Z (PSW |= ZFLAG)
#define SET_N (PSW |= NFLAG)

static const struct { uint8_t priority, vector; } irq_table[16] = {
	{ 0 << 5, 0000 }, { 4 << 5, 0070 }, { 4 << 5, 0064 }, { 4 << 5, 0060 },
	{ 5 << 5, 0134 }, { 5 << 5, 0130 }, { 5 << 5, 0124 }, { 5 << 5, 0120 },
	{ 6 << 5, 0114 }, { 6 << 5, 0110 }, { 6 << 5, 0104 }, { 6 << 5, 0100 },
	{ 7 << 5, 0154 }, { 7 << 5, 0150 }, { 7 << 5, 0144 }, { 7 << 5, 0140 }
};

static void take_interrupt(t11_t *c, uint8_t vector)
{
	const uint16_t new_pc = (uint16_t)RWORD(vector);
	const uint16_t new_psw = (uint16_t)RWORD(vector + 2);
	PUSH(PSW);
	PUSH(PC);
	PCD = new_pc;
	PSW = (uint8_t)new_psw;
	m_icount -= 114;
	m_wait_state = 0;
}

static void check_irqs(t11_t *c)
{
	if (c->ext_halt) {
		c->ext_halt = 0;
		PUSH(PSW);
		PUSH(PC);
		PCD = m_initial_pc + 4u;
		PSW = 0340;
		m_icount -= 114;
		m_wait_state = 0;
		return;
	}
	if (c->bus_error) {
		c->bus_error = 0;
		take_interrupt(c, T11_TIMEOUT);
		return;
	}
	if (c->power_fail) {
		c->power_fail = 0;
		take_interrupt(c, T11_PWRFAIL);
		return;
	}
	const int i = c->cp_state & 15;
	if (irq_table[i].priority > (PSW & 0340)) {
		// T11 encodes the interrupt level on DAL<12:8> (bitswap<4>(~cp, 0, 1, 2, 3))
		const unsigned n = ~c->cp_state & 15u;
		uint8_t iaddr = (uint8_t)(((n & 1) << 3) | ((n & 2) << 1) | ((n & 4) >> 1) | ((n & 8) >> 3));
		if (!c->vec_active)
			iaddr |= 16;
		const uint8_t vector = c->iack ? c->iack(c->ctx, iaddr) : 0;
		if (iaddr & 16)
			take_interrupt(c, irq_table[i].vector);
		else
			take_interrupt(c, vector & ~3);
	}
}

#include "t11ops.inc"

// (the cheats' access to this CPU's program space: cheat_cpu.h; not through the tap, which the board's devices watch)
static uint8_t cheat_rd(void *v, uint32_t a)
{
	t11_t *c = (t11_t *)v;
	const uint8_t *p = c->rpage[(a >> 8) & 0xff];
	return p ? p[a & 0xff] : c->read8(c->ctx, (uint16_t)a);
}
static void cheat_wr(void *v, uint32_t a, uint8_t d)
{
	t11_t *c = (t11_t *)v;
	uint8_t *p = c->wpage[(a >> 8) & 0xff];
	if (p)
		p[a & 0xff] = d;
	else
		c->write8(c->ctx, (uint16_t)a, d);
}

void t11_init(t11_t *c, uint16_t mode)
{
	rbx_cheat_offer("t11", cheat_rd, cheat_wr, c, 0, 1);
	static const uint16_t initial_pc[8] = { 0xc000, 0x8000, 0x4000, 0x2000, 0x1000, 0x0000, 0xf600, 0xf400 };
	memset(c, 0, T11_STATE_SIZE);
	c->initial_pc = initial_pc[mode >> 13];
	c->mcir = MCIR_NONE;
}

void t11_reset(t11_t *c)
{
	SP = 0376;
	PC = m_initial_pc;
	PSW = 0340;
	c->wait_state = 0;
	c->power_fail = c->bus_error = c->ext_halt = c->trace_trap = c->check_irqs = 0;
}

void t11_set_line(t11_t *c, int line, int state)
{
	switch (line) {
	case T11_CP0: case T11_CP1: case T11_CP2: case T11_CP3:
		if (!state)
			c->cp_state &= (uint8_t)~(1u << line);
		else
			c->cp_state |= (uint8_t)(1u << line);
		break;
	case T11_VEC: c->vec_active = state != 0; break;
	case T11_PF:
		if (state && !c->pf_active)
			c->power_fail = 1;
		c->pf_active = state != 0;
		break;
	case T11_BUSERR:
		if (state && !c->berr_active)
			c->bus_error = 1;
		c->berr_active = state != 0;
		break;
	case T11_HLT:
		if (state && !c->hlt_active)
			c->ext_halt = 1;
		c->hlt_active = state != 0;
		break;
	}
}

int t11_execute(t11_t *c, int cycles)
{
	c->stop = 0;
	m_icount = cycles;
	check_irqs(c);
	if (m_wait_state) {
		m_icount = 0;
	} else {
		while (m_icount > 0) {
			c->ppc = m_reg[7];
			const uint16_t op = (uint16_t)ROPCODE();
			t11_optable[op >> 3](c, op);
			if (m_check_irqs || m_trace_trap || GET_T) {
				m_check_irqs = 0;
				check_irqs(c);
			}
			if (c->stop)
				break;
		}
	}
	c->stop = 0;
	const int used = cycles - m_icount;
	c->cycles += used;
	return used;
}
