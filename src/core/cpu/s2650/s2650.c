/*  Signetics 2650 CPU, ported to C from MAME 0.289 src/devices/cpu/s2650/s2650.cpp (BSD-3-Clause,
    copyright-holders: Juergen Buchmueller). "Portable Signetics 2650 cpu emulation", version 1.2.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "s2650.h"
#include "../../cheat_cpu.h"

#include <string.h>

// condition code of a byte: 0 zero, 0x40 positive, 0x80 negative
static uint8_t s_ccc[256];
static int s_ccc_done;

#define PMSK 0x1fff   // page offset
#define PLEN 0x2000
#define PAGE 0x6000
#define AMSK 0x7fff

// PSL
#define C_   0x01
#define COM  0x02
#define OVF  0x04
#define WC   0x08
#define RS   0x10
#define IDC  0x20
#define CC   0xc0
// PSU
#define SP    0x07
#define PSU34 0x18
#define II    0x20
#define FO    0x40
#define SI    0x80

#define R0 c->reg[0]

static inline uint8_t RDMEM(s2650_t *c, uint16_t a)
{
	a &= AMSK;
	const uint8_t *p = c->rpage[a >> 8];
	return p ? p[a & 0xff] : c->read(c->ctx, a);
}

static inline void set_psu(s2650_t *c, uint8_t v)
{
	const uint8_t old = c->psu;
	c->psu = v;
	if (((v ^ old) & FO) && c->flag)
		c->flag(c->ctx, (v & FO) ? 1 : 0);
}

static inline uint8_t get_psu(s2650_t *c)
{
	if (c->sense) {
		if (c->sense(c->ctx))
			c->psu |= SI;
		else
			c->psu &= (uint8_t)~SI;
	}
	return c->psu;
}

static inline uint8_t get_sp(const s2650_t *c) { return c->psu & SP; }
static inline void set_sp(s2650_t *c, uint8_t sp) { c->psu = (uint8_t)((c->psu & ~SP) | (sp & SP)); }

static inline uint8_t ARG(s2650_t *c)
{
	const uint8_t v = RDMEM(c, (uint16_t)(c->page + c->iar));
	c->iar = (c->iar + 1) & PMSK;
	return v;
}

// util::sext(v, 7): the low 7 bits sign-extended (bit 7 is the indirect flag)
static inline int sext7(int v) { v &= 0x7f; return (v & 0x40) ? v - 0x80 : v; }

static int check_irq_line(s2650_t *c)
{
	int cycles = 0;
	if (c->irq_state && !(c->psu & II)) {
		if (c->halt) {
			c->halt = 0;
			c->iar = (c->iar + 1) & PMSK;
		}
		const int vector = c->intack ? c->intack(c->ctx) : 0;
		cycles += 9;   // (ZBSR)
		c->ea = (uint16_t)(sext7(vector) & PMSK);
		if (vector & 0x80) {
			int addr = c->ea;
			cycles += 6;
			c->ea = (uint16_t)(RDMEM(c, (uint16_t)addr) << 8);
			if (!(++addr & PMSK)) addr -= PLEN;
			c->ea = (uint16_t)((c->ea + RDMEM(c, (uint16_t)addr)) & AMSK);
		}
		set_sp(c, (uint8_t)(get_sp(c) + 1));
		set_psu(c, c->psu | II);
		c->ras[get_sp(c)] = (uint16_t)(c->page + c->iar);
		c->page = c->ea & PAGE;
		c->iar = c->ea & PMSK;
	}
	return cycles;
}

#define SET_CC(v) (c->psl = (uint8_t)((c->psl & ~CC) | s_ccc[(v) & 0xff]))

// indirect address at addr (page wrap within the 8 KB page)
static inline uint16_t indirect(s2650_t *c, int addr)
{
	c->cycles += 6;
	uint16_t ea = (uint16_t)(RDMEM(c, (uint16_t)addr) << 8);
	if ((++addr & PMSK) == 0) addr -= PLEN;
	return (uint16_t)((ea + RDMEM(c, (uint16_t)addr)) & AMSK);
}

static inline void REL_EA(s2650_t *c, uint16_t page)
{
	const uint8_t hr = ARG(c);
	c->ea = (uint16_t)(page + ((c->iar + sext7(hr)) & PMSK));
	if (hr & 0x80)
		c->ea = indirect(c, c->ea);
}

static inline void REL_ZERO(s2650_t *c)
{
	const uint8_t hr = ARG(c);
	c->ea = (uint16_t)(sext7(hr) & PMSK);
	if (hr & 0x80)
		c->ea = indirect(c, c->ea);
}

static inline void ABS_EA(s2650_t *c)
{
	const uint8_t hr = ARG(c);
	const uint8_t dr = ARG(c);
	c->ea = (uint16_t)(c->page + (((hr << 8) + dr) & PMSK));
	if (hr & 0x80)
		c->ea = indirect(c, c->ea);
	switch (hr & 0x60) {
	case 0x00: break;
	case 0x20:   // auto increment indexed
		c->reg[c->r] += 1;
		c->ea = (uint16_t)((c->ea & PAGE) + ((c->ea + c->reg[c->r]) & PMSK));
		c->r = 0;
		break;
	case 0x40:   // auto decrement indexed
		c->reg[c->r] -= 1;
		c->ea = (uint16_t)((c->ea & PAGE) + ((c->ea + c->reg[c->r]) & PMSK));
		c->r = 0;
		break;
	case 0x60:   // indexed
		c->ea = (uint16_t)((c->ea & PAGE) + ((c->ea + c->reg[c->r]) & PMSK));
		c->r = 0;
		break;
	}
}

static inline void BRA_EA(s2650_t *c)
{
	const uint8_t hr = ARG(c);
	const uint8_t dr = ARG(c);
	c->ea = (uint16_t)(((hr << 8) + dr) & AMSK);
	if (hr & 0x80)
		c->ea = indirect(c, c->ea);
}

static inline void SWAP_REGS(s2650_t *c)
{
	uint8_t t;
	t = c->reg[1]; c->reg[1] = c->reg[4]; c->reg[4] = t;
	t = c->reg[2]; c->reg[2] = c->reg[5]; c->reg[5] = t;
	t = c->reg[3]; c->reg[3] = c->reg[6]; c->reg[6] = t;
}

static inline void jump_ea(s2650_t *c)
{
	c->page = c->ea & PAGE;
	c->iar = c->ea & PMSK;
}

static inline void push_ret(s2650_t *c)
{
	set_sp(c, (uint8_t)(get_sp(c) + 1));
	c->ras[get_sp(c)] = (uint16_t)(c->page + c->iar);
}

static inline void M_BRR(s2650_t *c, int cond)
{
	if (cond) {
		REL_EA(c, c->page);
		jump_ea(c);
	} else
		c->iar = (c->iar + 1) & PMSK;
}

static inline void M_BRA(s2650_t *c, int cond)
{
	if (cond) {
		BRA_EA(c);
		jump_ea(c);
	} else
		c->iar = (c->iar + 2) & PMSK;
}

static inline void M_BSR(s2650_t *c, int cond)
{
	if (cond) {
		REL_EA(c, c->page);
		push_ret(c);
		jump_ea(c);
	} else
		c->iar = (c->iar + 1) & PMSK;
}

static inline void M_BSA(s2650_t *c, int cond)
{
	if (cond) {
		BRA_EA(c);
		push_ret(c);
		jump_ea(c);
	} else
		c->iar = (c->iar + 2) & PMSK;
}

static inline void M_RET(s2650_t *c, int cond)
{
	if (cond) {
		c->cycles += 6;
		c->ea = c->ras[get_sp(c)];
		set_sp(c, (uint8_t)(get_sp(c) - 1));
		jump_ea(c);
	}
}

static inline void M_RETE(s2650_t *c, int cond)
{
	if (cond) {
		c->ea = c->ras[get_sp(c)];
		set_sp(c, (uint8_t)(get_sp(c) - 1));
		jump_ea(c);
		set_psu(c, (uint8_t)(c->psu & ~II));
		c->cycles += check_irq_line(c);
	}
}

static inline void M_ADD(s2650_t *c, uint8_t *dest, uint8_t source)
{
	const uint8_t before = *dest;
	const uint16_t res = (uint16_t)(*dest + source + ((c->psl >> 3) & c->psl & C_));
	c->psl &= (uint8_t)~(C_ | OVF | IDC);
	if (res & 0x100) c->psl |= C_;
	*dest = (uint8_t)res;
	if ((*dest ^ before ^ source) & 0x10) c->psl |= IDC;
	if ((before ^ *dest) & (source ^ *dest) & 0x80) c->psl |= OVF;
	SET_CC(*dest);
}

static inline void M_SUB(s2650_t *c, uint8_t *dest, uint8_t source)
{
	const uint8_t before = *dest;
	const uint16_t res = (uint16_t)(*dest - source - ((c->psl >> 3) & (c->psl ^ C_) & C_));
	c->psl &= (uint8_t)~(C_ | OVF | IDC);
	if ((res & 0x100) == 0) c->psl |= C_;
	*dest = (uint8_t)res;
	if (~(*dest ^ before ^ source) & 0x10) c->psl |= IDC;
	if ((before ^ source) & (before ^ *dest) & 0x80) c->psl |= OVF;
	SET_CC(*dest);
}

static inline void M_COM(s2650_t *c, uint8_t reg, uint8_t val)
{
	int16_t res;
	c->psl &= (uint8_t)~CC;
	if (c->psl & COM) res = (int16_t)((uint8_t)reg - (uint8_t)val);
	else res = (int16_t)((int8_t)reg - (int8_t)val);
	if (res < 0) c->psl |= 0x80;
	else if (res > 0) c->psl |= 0x40;
}

static inline void M_DAR(s2650_t *c, uint8_t *dest)
{
	if ((c->psl & C_) == 0) *dest += 0xa0;
	if ((c->psl & IDC) == 0) *dest = (uint8_t)((*dest & 0xf0) | ((*dest + 0x0a) & 0x0f));
}

static inline void M_RRL(s2650_t *c, uint8_t *dest)
{
	const uint8_t before = *dest;
	if (c->psl & WC) {
		const uint8_t cy = c->psl & C_;
		c->psl &= (uint8_t)~(C_ + IDC);
		*dest = (uint8_t)((before << 1) | cy);
		c->psl |= (uint8_t)((before >> 7) + (*dest & IDC));
	} else
		*dest = (uint8_t)((before << 1) | (before >> 7));
	SET_CC(*dest);
	c->psl = (uint8_t)((c->psl & ~OVF) | (((*dest ^ before) >> 5) & OVF));
}

static inline void M_RRR(s2650_t *c, uint8_t *dest)
{
	const uint8_t before = *dest;
	if (c->psl & WC) {
		const uint8_t cy = c->psl & C_;
		c->psl &= (uint8_t)~(C_ + IDC);
		*dest = (uint8_t)((before >> 1) | (cy << 7));
		c->psl |= (uint8_t)((before & C_) + (*dest & IDC));
	} else
		*dest = (uint8_t)((before >> 1) | (before << 7));
	SET_CC(*dest);
	c->psl = (uint8_t)((c->psl & ~OVF) | (((*dest ^ before) >> 5) & OVF));
}

static inline void M_TMI(s2650_t *c, uint8_t value)
{
	const uint8_t tmi = ARG(c);
	c->psl &= (uint8_t)~CC;
	if ((value & tmi) != tmi)
		c->psl |= 0x80;
}

static uint8_t no_data_r(void *ctx, int port) { (void)ctx; (void)port; return 0; }
static void no_data_w(void *ctx, int port, uint8_t v) { (void)ctx; (void)port; (void)v; }
static uint8_t no_io_r(void *ctx, uint8_t port) { (void)ctx; (void)port; return 0; }
static void no_io_w(void *ctx, uint8_t port, uint8_t v) { (void)ctx; (void)port; (void)v; }

// (the cheats' access to this CPU's program space: cheat_cpu.h)
static uint8_t cheat_rd(void *c, uint32_t a) { return RDMEM((s2650_t *)c, (uint16_t)a); }
static void cheat_wr(void *c, uint32_t a, uint8_t v) { s2650_t *s = (s2650_t *)c; s->write(s->ctx, (uint16_t)(a & AMSK), v); }

void s2650_init(s2650_t *c)
{
	rbx_cheat_offer("s2650", cheat_rd, cheat_wr, c, 0, 1);
	if (!s_ccc_done) {
		for (int i = 0; i < 256; i++)
			s_ccc[i] = (uint8_t)(i == 0 ? 0x00 : i < 0x80 ? 0x40 : 0x80);
		s_ccc_done = 1;
	}
	memset(c, 0, sizeof(*c));
	c->data_r = no_data_r;
	c->data_w = no_data_w;
	c->io_r = no_io_r;
	c->io_w = no_io_w;
}

void s2650_reset(s2650_t *c)
{
	c->ppc = 0;
	c->page = 0;
	c->iar = 0;
	c->ea = 0;
	c->r = 0;
	c->halt = 0;
	c->ir = 0;
	c->irq_state = 0;
	memset(c->reg, 0, sizeof(c->reg));
	memset(c->ras, 0, sizeof(c->ras));
	c->psl = COM | WC;
	c->psu = 0xff;   // (force the FO write)
	set_psu(c, 0);
}

void s2650_set_irq(s2650_t *c, int state) { c->irq_state = state ? 1 : 0; }
int s2650_get_flag(const s2650_t *c) { return (c->psu & FO) ? 1 : 0; }

void s2650_run(s2650_t *c, int64_t target)
{
	if (c->cycles >= target)   // (MAME runs a CPU only when it has clocks to run)
		return;
	c->target = target;
	c->cycles += check_irq_line(c);
	do {
		c->ppc = (uint16_t)(c->page + c->iar);
		c->ir = ARG(c);
		c->r = c->ir & 3;
		uint8_t *rr = &c->reg[c->r];
		switch (c->ir) {
		case 0x00: case 0x01: case 0x02: case 0x03:   // LODZ
			c->cycles += 6; R0 = *rr; SET_CC(R0); break;
		case 0x04: case 0x05: case 0x06: case 0x07:   // LODI
			c->cycles += 6; *rr = ARG(c); SET_CC(*rr); break;
		case 0x08: case 0x09: case 0x0a: case 0x0b:   // LODR
			c->cycles += 9; REL_EA(c, c->page); *rr = RDMEM(c, c->ea); SET_CC(*rr); break;
		case 0x0c: case 0x0d: case 0x0e: case 0x0f: {   // LODA (the indexed modes load R0)
			c->cycles += 12; ABS_EA(c); const uint8_t v = RDMEM(c, c->ea); c->reg[c->r] = v; SET_CC(v); break;
		}
		case 0x12:   // SPSU
			c->cycles += 6; R0 = (uint8_t)(get_psu(c) & ~PSU34); SET_CC(R0); break;
		case 0x13:   // SPSL
			c->cycles += 6; R0 = c->psl; SET_CC(R0); break;
		case 0x14: case 0x15: case 0x16:   // RETC
			c->cycles += 9; M_RET(c, (c->psl >> 6) == c->r); break;
		case 0x17:
			c->cycles += 9; M_RET(c, 1); break;
		case 0x18: case 0x19: case 0x1a:   // BCTR
			c->cycles += 9; M_BRR(c, (c->psl >> 6) == c->r); break;
		case 0x1b:
			c->cycles += 9; M_BRR(c, 1); break;
		case 0x1c: case 0x1d: case 0x1e:   // BCTA
			c->cycles += 9; M_BRA(c, (c->psl >> 6) == c->r); break;
		case 0x1f:
			c->cycles += 9; M_BRA(c, 1); break;
		case 0x20: case 0x21: case 0x22: case 0x23:   // EORZ
			c->cycles += 6; R0 ^= *rr; SET_CC(R0); break;
		case 0x24: case 0x25: case 0x26: case 0x27:   // EORI
			c->cycles += 6; *rr ^= ARG(c); SET_CC(*rr); break;
		case 0x28: case 0x29: case 0x2a: case 0x2b:   // EORR
			c->cycles += 9; REL_EA(c, c->page); *rr ^= RDMEM(c, c->ea); SET_CC(*rr); break;
		case 0x2c: case 0x2d: case 0x2e: case 0x2f: {   // EORA
			c->cycles += 12; ABS_EA(c); const uint8_t v = RDMEM(c, c->ea); c->reg[c->r] ^= v; SET_CC(c->reg[c->r]); break;
		}
		case 0x30: case 0x31: case 0x32: case 0x33:   // REDC
			c->cycles += 6; *rr = c->data_r(c->ctx, 0); SET_CC(*rr); break;
		case 0x34: case 0x35: case 0x36:   // RETE
			c->cycles += 9; M_RETE(c, (c->psl >> 6) == c->r); break;
		case 0x37:
			c->cycles += 9; M_RETE(c, 1); break;
		case 0x38: case 0x39: case 0x3a:   // BSTR
			c->cycles += 9; M_BSR(c, (c->psl >> 6) == c->r); break;
		case 0x3b:
			c->cycles += 9; M_BSR(c, 1); break;
		case 0x3c: case 0x3d: case 0x3e:   // BSTA
			c->cycles += 9; M_BSA(c, (c->psl >> 6) == c->r); break;
		case 0x3f:
			c->cycles += 9; M_BSA(c, 1); break;
		case 0x40:   // HALT
			c->cycles += 6;
			c->iar = (c->iar - 1) & PMSK;
			c->halt = 1;
			if (c->cycles < c->target)
				c->cycles = c->target;
			break;
		case 0x41: case 0x42: case 0x43:   // ANDZ
			c->cycles += 6; R0 &= *rr; SET_CC(R0); break;
		case 0x44: case 0x45: case 0x46: case 0x47:   // ANDI
			c->cycles += 6; *rr &= ARG(c); SET_CC(*rr); break;
		case 0x48: case 0x49: case 0x4a: case 0x4b:   // ANDR
			c->cycles += 9; REL_EA(c, c->page); *rr &= RDMEM(c, c->ea); SET_CC(*rr); break;
		case 0x4c: case 0x4d: case 0x4e: case 0x4f: {   // ANDA
			c->cycles += 12; ABS_EA(c); const uint8_t v = RDMEM(c, c->ea); c->reg[c->r] &= v; SET_CC(c->reg[c->r]); break;
		}
		case 0x50: case 0x51: case 0x52: case 0x53:   // RRR
			c->cycles += 6; M_RRR(c, rr); break;
		case 0x54: case 0x55: case 0x56: case 0x57:   // REDE
			c->cycles += 9; { const uint8_t p = ARG(c); *rr = c->io_r(c->ctx, p); } SET_CC(*rr); break;
		case 0x58: case 0x59: case 0x5a: case 0x5b:   // BRNR
			c->cycles += 9; M_BRR(c, *rr != 0); break;
		case 0x5c: case 0x5d: case 0x5e: case 0x5f:   // BRNA
			c->cycles += 9; M_BRA(c, *rr != 0); break;
		case 0x60: case 0x61: case 0x62: case 0x63:   // IORZ
			c->cycles += 6; R0 |= *rr; SET_CC(R0); break;
		case 0x64: case 0x65: case 0x66: case 0x67:   // IORI
			c->cycles += 6; *rr |= ARG(c); SET_CC(*rr); break;
		case 0x68: case 0x69: case 0x6a: case 0x6b:   // IORR
			c->cycles += 9; REL_EA(c, c->page); *rr |= RDMEM(c, c->ea); SET_CC(*rr); break;
		case 0x6c: case 0x6d: case 0x6e: case 0x6f: {   // IORA
			c->cycles += 12; ABS_EA(c); const uint8_t v = RDMEM(c, c->ea); c->reg[c->r] |= v; SET_CC(c->reg[c->r]); break;
		}
		case 0x70: case 0x71: case 0x72: case 0x73:   // REDD
			c->cycles += 6; *rr = c->data_r(c->ctx, 1); SET_CC(*rr); break;
		case 0x74: {   // CPSU
			c->cycles += 9;
			const uint8_t cpsu = (uint8_t)(ARG(c) & ~SI);
			set_psu(c, (uint8_t)(c->psu & ~cpsu));
			c->cycles += check_irq_line(c);
			break;
		}
		case 0x75: {   // CPSL
			c->cycles += 9;
			const uint8_t cpsl = ARG(c);
			if ((cpsl & RS) && (c->psl & RS))
				SWAP_REGS(c);
			c->psl = (uint8_t)(c->psl & ~cpsl);
			break;
		}
		case 0x76: {   // PPSU
			c->cycles += 9;
			const uint8_t ppsu = (uint8_t)((ARG(c) & ~PSU34) & ~SI);
			set_psu(c, (uint8_t)(c->psu | ppsu));
			break;
		}
		case 0x77: {   // PPSL
			c->cycles += 9;
			const uint8_t ppsl = ARG(c);
			if ((ppsl & RS) && !(c->psl & RS))
				SWAP_REGS(c);
			c->psl = (uint8_t)(c->psl | ppsl);
			break;
		}
		case 0x78: case 0x79: case 0x7a: case 0x7b:   // BSNR
			c->cycles += 9; M_BSR(c, *rr != 0); break;
		case 0x7c: case 0x7d: case 0x7e: case 0x7f:   // BSNA
			c->cycles += 9; M_BSA(c, *rr != 0); break;
		case 0x80: case 0x81: case 0x82: case 0x83:   // ADDZ
			c->cycles += 6; M_ADD(c, &R0, *rr); break;
		case 0x84: case 0x85: case 0x86: case 0x87:   // ADDI
			c->cycles += 6; M_ADD(c, rr, ARG(c)); break;
		case 0x88: case 0x89: case 0x8a: case 0x8b:   // ADDR
			c->cycles += 9; REL_EA(c, c->page); M_ADD(c, rr, RDMEM(c, c->ea)); break;
		case 0x8c: case 0x8d: case 0x8e: case 0x8f: {   // ADDA
			c->cycles += 12; ABS_EA(c); const uint8_t v = RDMEM(c, c->ea); M_ADD(c, &c->reg[c->r], v); break;
		}
		case 0x92:   // LPSU
			c->cycles += 6;
			set_psu(c, (uint8_t)((R0 & ~PSU34 & ~SI) | (c->psu & SI)));
			break;
		case 0x93:   // LPSL
			c->cycles += 6;
			if ((c->psl ^ R0) & RS)
				SWAP_REGS(c);
			c->psl = R0;
			break;
		case 0x94: case 0x95: case 0x96: case 0x97:   // DAR
			c->cycles += 9; M_DAR(c, rr); break;
		case 0x98: case 0x99: case 0x9a:   // BCFR
			c->cycles += 9; M_BRR(c, (c->psl >> 6) != c->r); break;
		case 0x9b:   // ZBRR
			c->cycles += 9; REL_ZERO(c); jump_ea(c); break;
		case 0x9c: case 0x9d: case 0x9e:   // BCFA
			c->cycles += 9; M_BRA(c, (c->psl >> 6) != c->r); break;
		case 0x9f:   // BXA
			c->cycles += 9;
			BRA_EA(c);
			c->ea = (uint16_t)((c->ea + c->reg[3]) & AMSK);
			jump_ea(c);
			break;
		case 0xa0: case 0xa1: case 0xa2: case 0xa3:   // SUBZ
			c->cycles += 6; M_SUB(c, &R0, *rr); break;
		case 0xa4: case 0xa5: case 0xa6: case 0xa7:   // SUBI
			c->cycles += 6; M_SUB(c, rr, ARG(c)); break;
		case 0xa8: case 0xa9: case 0xaa: case 0xab:   // SUBR
			c->cycles += 9; REL_EA(c, c->page); M_SUB(c, rr, RDMEM(c, c->ea)); break;
		case 0xac: case 0xad: case 0xae: case 0xaf: {   // SUBA
			c->cycles += 12; ABS_EA(c); const uint8_t v = RDMEM(c, c->ea); M_SUB(c, &c->reg[c->r], v); break;
		}
		case 0xb0: case 0xb1: case 0xb2: case 0xb3:   // WRTC
			c->cycles += 6; c->data_w(c->ctx, 0, *rr); break;
		case 0xb4: {   // TPSU
			c->cycles += 9;
			const uint8_t tpsu = ARG(c);
			const uint8_t rpsu = get_psu(c);
			c->psl &= (uint8_t)~CC;
			if ((rpsu & tpsu) != tpsu)
				c->psl |= 0x80;
			break;
		}
		case 0xb5: {   // TPSL
			c->cycles += 9;
			const uint8_t tpsl = ARG(c);
			if ((c->psl & tpsl) != tpsl)
				c->psl = (uint8_t)((c->psl & ~CC) | 0x80);
			else
				c->psl &= (uint8_t)~CC;
			break;
		}
		case 0xb8: case 0xb9: case 0xba:   // BSFR
			c->cycles += 9; M_BSR(c, (c->psl >> 6) != c->r); break;
		case 0xbb:   // ZBSR
			c->cycles += 9; REL_ZERO(c); push_ret(c); jump_ea(c); break;
		case 0xbc: case 0xbd: case 0xbe:   // BSFA
			c->cycles += 9; M_BSA(c, (c->psl >> 6) != c->r); break;
		case 0xbf:   // BSXA
			c->cycles += 9;
			BRA_EA(c);
			c->ea = (uint16_t)((c->ea + c->reg[3]) & AMSK);
			push_ret(c);
			jump_ea(c);
			break;
		case 0xc0:   // NOP
			c->cycles += 6; break;
		case 0xc1: case 0xc2: case 0xc3:   // STRZ
			c->cycles += 6; *rr = R0; SET_CC(*rr); break;
		case 0xc8: case 0xc9: case 0xca: case 0xcb:   // STRR
			c->cycles += 9; REL_EA(c, c->page); c->write(c->ctx, c->ea & AMSK, *rr); break;
		case 0xcc: case 0xcd: case 0xce: case 0xcf:   // STRA
			c->cycles += 12; ABS_EA(c); c->write(c->ctx, c->ea & AMSK, c->reg[c->r]); break;
		case 0xd0: case 0xd1: case 0xd2: case 0xd3:   // RRL
			c->cycles += 6; M_RRL(c, rr); break;
		case 0xd4: case 0xd5: case 0xd6: case 0xd7:   // WRTE
			c->cycles += 9; { const uint8_t p = ARG(c); c->io_w(c->ctx, p, *rr); } break;
		case 0xd8: case 0xd9: case 0xda: case 0xdb:   // BIRR
			c->cycles += 9; M_BRR(c, ++*rr != 0); break;
		case 0xdc: case 0xdd: case 0xde: case 0xdf:   // BIRA
			c->cycles += 9; M_BRA(c, ++*rr != 0); break;
		case 0xe0: case 0xe1: case 0xe2: case 0xe3:   // COMZ
			c->cycles += 6; M_COM(c, R0, *rr); break;
		case 0xe4: case 0xe5: case 0xe6: case 0xe7:   // COMI
			c->cycles += 6; M_COM(c, *rr, ARG(c)); break;
		case 0xe8: case 0xe9: case 0xea: case 0xeb:   // COMR
			c->cycles += 9; REL_EA(c, c->page); M_COM(c, *rr, RDMEM(c, c->ea)); break;
		case 0xec: case 0xed: case 0xee: case 0xef: {   // COMA
			c->cycles += 12; ABS_EA(c); const uint8_t v = RDMEM(c, c->ea); M_COM(c, c->reg[c->r], v); break;
		}
		case 0xf0: case 0xf1: case 0xf2: case 0xf3:   // WRTD
			c->cycles += 6; c->data_w(c->ctx, 1, *rr); break;
		case 0xf4: case 0xf5: case 0xf6: case 0xf7:   // TMI
			c->cycles += 9; M_TMI(c, *rr); break;
		case 0xf8: case 0xf9: case 0xfa: case 0xfb:   // BDRR
			c->cycles += 9; M_BRR(c, --*rr != 0); break;
		case 0xfc: case 0xfd: case 0xfe: case 0xff:   // BDRA
			c->cycles += 9; M_BRA(c, --*rr != 0); break;
		default:   // illegal
			c->cycles += 6; break;
		}
	} while (c->cycles < c->target);
}
