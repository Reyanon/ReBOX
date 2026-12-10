/*  Intel 8086 / 8088 interpreter. Ported from MAME 0.289 src/devices/cpu/i86 (i86.cpp, i86.h, i86inline.h;
    BSD-3-Clause, copyright-holders: Carl). See i86.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "i86.h"
#include "../../cheat_cpu.h"

#include <string.h>
#ifdef I186_PCSTAT
#include <stdio.h>
#endif

#if defined(__GNUC__)
#define I86_INLINE inline __attribute__((always_inline))
#else
#define I86_INLINE inline
#endif

#define NMI_INT_VECTOR 2
#define INT_IRQ 0x01
#define NMI_IRQ 0x02

enum { ES = 0, CS, SS, DS };
enum { AX = 0, CX, DX, BX, SP, BP, SI, DI };
enum { AL = 0, AH, CL, CH, DL, DH, BL, BH, SPL, SPH, BPL, BPH, SIL, SIH, DIL, DIH };

// the instruction timing names (MAME i8086_common_cpu_device's enum, in its order)
enum {
	EXCEPTION, IRET, INT3, INT_IMM, INTO_NT, INTO_T, OVERRIDE, FLAG_OPS, LAHF, SAHF, AAA, AAS, AAM, AAD, DAA, DAS, CBW, CWD,
	HLT, LOAD_PTR, LEA, NOP, WAIT, XLAT,
	JMP_SHORT, JMP_NEAR, JMP_FAR, JMP_R16, JMP_M16, JMP_M32, CALL_NEAR, CALL_FAR, CALL_R16, CALL_M16, CALL_M32,
	RET_NEAR, RET_FAR, RET_NEAR_IMM, RET_FAR_IMM, JCC_NT, JCC_T, JCXZ_NT, JCXZ_T, LOOP_NT, LOOP_T, LOOPE_NT, LOOPE_T,
	IN_IMM8, IN_IMM16, IN_DX8, IN_DX16, OUT_IMM8, OUT_IMM16, OUT_DX8, OUT_DX16,
	MOV_RR8, MOV_RM8, MOV_MR8, MOV_RI8, MOV_MI8, MOV_RR16, MOV_RM16, MOV_MR16, MOV_RI16, MOV_MI16,
	MOV_AM8, MOV_AM16, MOV_MA8, MOV_MA16, MOV_SR, MOV_SM, MOV_RS, MOV_MS, XCHG_RR8, XCHG_RM8, XCHG_RR16, XCHG_RM16,
	XCHG_AR16, PUSH_R16, PUSH_M16, PUSH_SEG, PUSHF, POP_R16, POP_M16, POP_SEG, POPF,
	ALU_RR8, ALU_RM8, ALU_MR8, ALU_RI8, ALU_MI8, ALU_MI8_RO, ALU_RR16, ALU_RM16, ALU_MR16, ALU_RI16, ALU_MI16, ALU_MI16_RO,
	ALU_R16I8, ALU_M16I8, ALU_M16I8_RO, MUL_R8, MUL_R16, MUL_M8, MUL_M16, IMUL_R8, IMUL_R16, IMUL_M8, IMUL_M16,
	DIV_R8, DIV_R16, DIV_M8, DIV_M16, IDIV_R8, IDIV_R16, IDIV_M8, IDIV_M16, INCDEC_R8, INCDEC_R16, INCDEC_M8, INCDEC_M16,
	NEGNOT_R8, NEGNOT_R16, NEGNOT_M8, NEGNOT_M16, ROT_REG_1, ROT_REG_BASE, ROT_REG_BIT, ROT_M8_1, ROT_M8_BASE, ROT_M8_BIT,
	ROT_M16_1, ROT_M16_BASE, ROT_M16_BIT, CMPS8, REP_CMPS8_BASE, REP_CMPS8_COUNT, CMPS16, REP_CMPS16_BASE,
	REP_CMPS16_COUNT, SCAS8, REP_SCAS8_BASE, REP_SCAS8_COUNT, SCAS16, REP_SCAS16_BASE, REP_SCAS16_COUNT, LODS8,
	REP_LODS8_BASE, REP_LODS8_COUNT, LODS16, REP_LODS16_BASE, REP_LODS16_COUNT, STOS8, REP_STOS8_BASE, REP_STOS8_COUNT,
	STOS16, REP_STOS16_BASE, REP_STOS16_COUNT, MOVS8, REP_MOVS8_BASE, REP_MOVS8_COUNT, MOVS16, REP_MOVS16_BASE,
	REP_MOVS16_COUNT,
	// (80186)
	INS8, REP_INS8_BASE, REP_INS8_COUNT, INS16, REP_INS16_BASE, REP_INS16_COUNT, OUTS8, REP_OUTS8_BASE, REP_OUTS8_COUNT,
	OUTS16, REP_OUTS16_BASE, REP_OUTS16_COUNT, PUSH_IMM, PUSHA, POPA, IMUL_RRI8, IMUL_RMI8, IMUL_RRI16, IMUL_RMI16,
	ENTER0, ENTER1, ENTER_BASE, ENTER_COUNT, LEAVE, BOUND
};

#ifdef I86_186
// (i186.c builds this file a second time as the 80186: MAME i186.cpp's m_i80186_timing, from the Intel datasheet; the
// effective address times are within the instruction times, the EA table is zeros)
static const uint8_t s_timing[] = {
	45, 28,                 // exception, IRET
	0, 2, 4, 3,             // INTs
	2,                      // segment overrides
	2, 2, 3,                // flag operations
	8, 7, 19, 15,           // arithmetic adjusts
	4, 4,                   // decimal adjusts
	2, 4,                   // sign extension
	2, 18, 6, 2, 6, 11,     // misc
	14, 14, 14,             // direct JMPs
	11, 17, 26,             // indirect JMPs
	15, 23,                 // direct CALLs
	13, 19, 38,             // indirect CALLs
	16, 22, 18, 25,         // returns
	4, 13, 5, 15,           // conditional JMPs
	6, 16, 6, 16,           // loops
	10, 10, 8, 8,           // port reads
	9, 9, 7, 7,             // port writes
	2, 9, 12,               // move, 8-bit
	3, 12,                  // move, 8-bit immediate
	2, 9, 12,               // move, 16-bit
	4, 13,                  // move, 16-bit immediate
	8, 8, 9, 9,             // move, AL/AX memory
	2, 11, 2, 11,           // move, segment registers
	4, 17,                  // exchange, 8-bit
	4, 17, 3,               // exchange, 16-bit
	10, 16, 9, 9,           // pushes
	10, 20, 8, 8,           // pops
	3, 10, 10,              // ALU ops, 8-bit
	4, 16, 10,              // ALU ops, 8-bit immediate
	3, 10, 10,              // ALU ops, 16-bit
	4, 16, 10,              // ALU ops, 16-bit immediate
	4, 16, 10,              // ALU ops, 16-bit w/8-bit immediate
	26, 35, 32, 41,         // MUL
	25, 34, 31, 40,         // IMUL
	29, 38, 35, 44,         // DIV
	44, 53, 50, 59,         // IDIV
	3, 3, 15, 15,           // INC/DEC
	3, 3, 10, 10,           // NEG/NOT
	2, 5, 1,                // reg shift/rotate
	15, 17, 1,              // m8 shift/rotate
	15, 17, 1,              // m16 shift/rotate
	22, 5, 22,              // CMPS 8-bit
	22, 5, 22,              // CMPS 16-bit
	15, 5, 15,              // SCAS 8-bit
	15, 5, 15,              // SCAS 16-bit
	12, 6, 11,              // LODS 8-bit
	12, 6, 11,              // LODS 16-bit
	10, 6, 9,               // STOS 8-bit
	10, 6, 9,               // STOS 16-bit
	14, 8, 8,               // MOVS 8-bit
	14, 8, 8,               // MOVS 16-bit
	14, 8, 8,               // (80186) INS 8-bit
	14, 8, 8,               // (80186) INS 16-bit
	14, 8, 8,               // (80186) OUTS 8-bit
	14, 8, 8,               // (80186) OUTS 16-bit
	14, 68, 83,             // (80186) PUSH immediate, PUSHA/POPA
	22, 29,                 // (80186) IMUL immediate 8-bit
	25, 32,                 // (80186) IMUL immediate 16-bit
	15, 25, 4, 16, 8,       // (80186) ENTER/LEAVE
	33,                     // (80186) BOUND
};
static const uint8_t s_ea_timing[0xc8];
#else
static const uint8_t s_timing[] = {
	51, 32,                 // exception, IRET
	2, 0, 4, 2,             // INTs
	2,                      // segment overrides
	2, 4, 4,                // flag operations
	4, 4, 83, 60,           // arithmetic adjusts
	4, 4,                   // decimal adjusts
	2, 5,                   // sign extension
	2, 24, 2, 2, 3, 11,     // misc
	15, 15, 15,             // direct JMPs
	11, 18, 24,             // indirect JMPs
	19, 28,                 // direct CALLs
	16, 21, 37,             // indirect CALLs
	20, 32, 24, 31,         // returns
	4, 16, 6, 18,           // conditional JMPs
	5, 17, 6, 18,           // loops
	10, 14, 8, 12,          // port reads
	10, 14, 8, 12,          // port writes
	2, 8, 9,                // move, 8-bit
	4, 10,                  // move, 8-bit immediate
	2, 8, 9,                // move, 16-bit
	4, 10,                  // move, 16-bit immediate
	10, 10, 10, 10,         // move, AL/AX memory
	2, 8, 2, 9,             // move, segment registers
	4, 17,                  // exchange, 8-bit
	4, 17, 3,               // exchange, 16-bit
	15, 24, 14, 14,         // pushes
	12, 25, 12, 12,         // pops
	3, 9, 16,               // ALU ops, 8-bit
	4, 17, 10,              // ALU ops, 8-bit immediate
	3, 9, 16,               // ALU ops, 16-bit
	4, 17, 10,              // ALU ops, 16-bit immediate
	4, 17, 10,              // ALU ops, 16-bit w/8-bit immediate
	70, 118, 76, 128,       // MUL
	80, 128, 86, 138,       // IMUL
	80, 144, 86, 154,       // DIV
	101, 165, 107, 175,     // IDIV
	3, 2, 15, 15,           // INC/DEC
	3, 3, 16, 16,           // NEG/NOT
	2, 8, 4,                // reg shift/rotate
	15, 20, 4,              // m8 shift/rotate
	15, 20, 4,              // m16 shift/rotate
	22, 9, 21,              // CMPS 8-bit
	22, 9, 21,              // CMPS 16-bit
	15, 9, 14,              // SCAS 8-bit
	15, 9, 14,              // SCAS 16-bit
	12, 9, 11,              // LODS 8-bit
	12, 9, 11,              // LODS 16-bit
	11, 9, 10,              // STOS 8-bit
	11, 9, 10,              // STOS 16-bit
	18, 9, 17,              // MOVS 8-bit
	18, 9, 17,              // MOVS 16-bit
};

static const uint8_t s_ea_timing[0xc8] = {
	 7,  8,  8,  7,  5,  5,  6,  5,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	11, 12, 12, 11,  9,  9,  9,  9,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	11, 12, 11, 11,  9,  9,  9,  9,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  0,  0,  0,
};
#endif

static uint8_t s_parity[256];
static uint8_t s_reg_b[256], s_reg_w[256], s_rm_b[256], s_rm_w[256];
static int s_tables;

static void make_tables(void)
{
	static const uint8_t reg_name[8] = { AL, CL, DL, BL, AH, CH, DH, BH };
	for (int i = 0; i < 256; i++) {
		int c = 0;
		for (int j = i; j > 0; j >>= 1)
			c += j & 1;
		s_parity[i] = !(c & 1);
		s_reg_b[i] = reg_name[(i & 0x38) >> 3];
		s_reg_w[i] = (uint8_t)((i & 0x38) >> 3);
		s_rm_w[i] = (uint8_t)(i & 7);
		s_rm_b[i] = reg_name[i & 7];
	}
	s_tables = 1;
}

#define CF (c->CarryVal != 0)
#define SF (c->SignVal < 0)
#define ZF (c->ZeroVal == 0)
#define PF s_parity[(uint8_t)c->ParityVal]
#define AF (c->AuxVal != 0)
#define OF (c->OverVal != 0)

#define R8 c->regs.b
#define R16 c->regs.w

// ---- bus ----
#ifdef I86_186
// the 80186: a 16-bit bus (word handlers with a byte mask), the internal registers (i186.c) at the relocation register's
// place in I/O space (or memory space with bit 12)
#define P186 ((i186_t *)c)
static uint16_t i186_internal_r(i186_t *p, int offset, uint16_t mem_mask);
static void i186_internal_w(i186_t *p, int offset, uint16_t data);
static int i186_inta(i186_t *p);
static void i186_drq_callback(i186_t *p, int which);
static inline int mem_internal(const i86_t *c, uint32_t a)
{
	return (P186->reloc & 0x1000) && ((a >> 8) & 0xfff) == (P186->reloc & 0xfffu);
}
static inline int io_internal(const i86_t *c, uint16_t port)
{
	return !(P186->reloc & 0x1000) && (port >> 8) == (P186->reloc & 0xffu);
}
static inline uint16_t swap16(uint16_t v) { return (uint16_t)(v << 8 | v >> 8); }
// (the idle loop replay: a write that changes memory, an output, a handler's write)
#define SPIN_DIRTY() (P186->spin.dirty = 1)
// the program space without the internal registers (MAME m_program, the DMA's)
static I86_INLINE uint8_t raw_rd8(i86_t *c, uint32_t a)
{
	a &= 0xfffff;
	const uint8_t *p = c->rpage[a >> I86_PAGE_SHIFT];
	if (p)
		return p[a & ((1u << I86_PAGE_SHIFT) - 1)];
	return (uint8_t)(P186->read16(c->ctx, a & ~1u, (a & 1) ? 0xff00 : 0x00ff) >> ((a & 1) * 8));
}
static I86_INLINE void raw_wr8(i86_t *c, uint32_t a, uint8_t v)
{
	a &= 0xfffff;
	uint8_t *p = c->wpage[a >> I86_PAGE_SHIFT];
	if (p) {
		p += a & ((1u << I86_PAGE_SHIFT) - 1);
		if (*p != v)
			SPIN_DIRTY();
		*p = v;
	} else {
		SPIN_DIRTY();
		P186->write16(c->ctx, a & ~1u, (uint16_t)(v << ((a & 1) * 8)), (a & 1) ? 0xff00 : 0x00ff);
	}
}
static inline uint16_t raw_rd16(i86_t *c, uint32_t a)
{
	a &= 0xfffff;
	if (a & 1) {
		const uint8_t lo = raw_rd8(c, a);
		return (uint16_t)(lo | raw_rd8(c, a + 1) << 8);
	}
	const uint8_t *p = c->rpage[a >> I86_PAGE_SHIFT];
	if (p) {
		p += a & ((1u << I86_PAGE_SHIFT) - 1);
		return (uint16_t)(p[0] | p[1] << 8);
	}
	return P186->read16(c->ctx, a, 0xffff);
}
static inline void raw_wr16(i86_t *c, uint32_t a, uint16_t v)
{
	a &= 0xfffff;
	if (a & 1) {
		raw_wr8(c, a, (uint8_t)v);
		raw_wr8(c, a + 1, (uint8_t)(v >> 8));
		return;
	}
	uint8_t *p = c->wpage[a >> I86_PAGE_SHIFT];
	if (p) {
		p += a & ((1u << I86_PAGE_SHIFT) - 1);
		if ((p[0] | p[1] << 8) != v)
			SPIN_DIRTY();
		p[0] = (uint8_t)v;
		p[1] = (uint8_t)(v >> 8);
	} else {
		SPIN_DIRTY();
		P186->write16(c->ctx, a, v, 0xffff);
	}
}
static I86_INLINE uint8_t rd8(i86_t *c, uint32_t a)
{
	if (mem_internal(c, a)) {
		const uint16_t r = i186_internal_r(P186, (int)((a >> 1) & 0x7f), (a & 1) ? 0xff00 : 0x00ff);
		return (uint8_t)((a & 1) ? r >> 8 : r);
	}
	return raw_rd8(c, a);
}
static I86_INLINE void wr8(i86_t *c, uint32_t a, uint8_t v)
{
	if (mem_internal(c, a))
		i186_internal_w(P186, (int)((a >> 1) & 0x7f), (a & 1) ? (uint16_t)(v << 8) : v);
	else
		raw_wr8(c, a, v);
}
static uint16_t rd16_slow(i86_t *c, uint32_t a)
{
	if (mem_internal(c, a)) {   // (unaligned reads of the internal bus are swapped rather than split)
		const uint16_t r = i186_internal_r(P186, (int)((a >> 1) & 0x7f), 0xffff);
		return (a & 1) ? swap16(r) : r;
	}
	return raw_rd16(c, a);
}
static void wr16_slow(i86_t *c, uint32_t a, uint16_t v)
{
	if (mem_internal(c, a))
		i186_internal_w(P186, (int)((a >> 1) & 0x7f), (a & 1) ? swap16(v) : v);
	else
		raw_wr16(c, a, v);
}
// (a word within a page read or written directly, at either alignment: as raw_rd16 / raw_wr16 do; the internal
// registers in the memory space, a handler's page or a word across pages by the full path)
static I86_INLINE uint16_t rd16(i86_t *c, uint32_t a)
{
	a &= 0xfffff;
	const uint8_t *p = c->rpage[a >> I86_PAGE_SHIFT];
	if (p && (a & 0xfff) != 0xfff && !mem_internal(c, a)) {
		p += a & 0xfff;
		return (uint16_t)(p[0] | p[1] << 8);
	}
	return rd16_slow(c, a);
}
static I86_INLINE void wr16(i86_t *c, uint32_t a, uint16_t v)
{
	a &= 0xfffff;
	uint8_t *p = c->wpage[a >> I86_PAGE_SHIFT];
	if (p && (a & 0xfff) != 0xfff && !mem_internal(c, a)) {
		p += a & 0xfff;
		if ((p[0] | p[1] << 8) != v)
			SPIN_DIRTY();
		p[0] = (uint8_t)v;
		p[1] = (uint8_t)(v >> 8);
		return;
	}
	wr16_slow(c, a, v);
}
static inline uint8_t raw_in8(i86_t *c, uint16_t p)
{
	return (uint8_t)(P186->in16(c->ctx, (uint16_t)(p & ~1u), (p & 1) ? 0xff00 : 0x00ff) >> ((p & 1) * 8));
}
static inline void raw_out8(i86_t *c, uint16_t p, uint8_t v)
{
	SPIN_DIRTY();
	P186->out16(c->ctx, (uint16_t)(p & ~1u), (uint16_t)(v << ((p & 1) * 8)), (p & 1) ? 0xff00 : 0x00ff);
}
static inline uint16_t raw_in16(i86_t *c, uint16_t p)
{
	if (p & 1) {
		const uint8_t lo = raw_in8(c, p);
		return (uint16_t)(lo | raw_in8(c, (uint16_t)(p + 1)) << 8);
	}
	return P186->in16(c->ctx, p, 0xffff);
}
static inline void raw_out16(i86_t *c, uint16_t p, uint16_t v)
{
	if (p & 1) {
		raw_out8(c, p, (uint8_t)v);
		raw_out8(c, (uint16_t)(p + 1), (uint8_t)(v >> 8));
	} else {
		SPIN_DIRTY();
		P186->out16(c->ctx, p, v, 0xffff);
	}
}
static inline uint8_t port_rd8(i86_t *c, uint16_t p)
{
	if (io_internal(c, p)) {
		const uint16_t r = i186_internal_r(P186, (p >> 1) & 0x7f, (p & 1) ? 0xff00 : 0x00ff);
		return (uint8_t)((p & 1) ? r >> 8 : r);
	}
	return raw_in8(c, p);
}
static inline void port_wr8(i86_t *c, uint16_t p, uint8_t v)
{
	if (io_internal(c, p))
		i186_internal_w(P186, (p >> 1) & 0x7f, (p & 1) ? (uint16_t)(v << 8) : v);
	else
		raw_out8(c, p, v);
}
static inline uint16_t port_rd16(i86_t *c, uint16_t p)
{
	if (io_internal(c, p)) {
		const uint16_t r = i186_internal_r(P186, (p >> 1) & 0x7f, 0xffff);
		return (p & 1) ? swap16(r) : r;
	}
	return raw_in16(c, p);
}
static inline void port_wr16(i86_t *c, uint16_t p, uint16_t v)
{
	if (io_internal(c, p))
		i186_internal_w(P186, (p >> 1) & 0x7f, (p & 1) ? swap16(v) : v);
	else
		raw_out16(c, p, v);
}
#else
static I86_INLINE uint8_t rd8(i86_t *c, uint32_t a)
{
	a &= 0xfffff;
	const uint8_t *p = c->rpage[a >> I86_PAGE_SHIFT];
	return p ? p[a & ((1u << I86_PAGE_SHIFT) - 1)] : c->read(c->ctx, a);
}
static I86_INLINE void wr8(i86_t *c, uint32_t a, uint8_t v)
{
	a &= 0xfffff;
	uint8_t *p = c->wpage[a >> I86_PAGE_SHIFT];
	if (p)
		p[a & ((1u << I86_PAGE_SHIFT) - 1)] = v;
	else
		c->write(c->ctx, a, v);
}
// (the 8088's word accesses: two byte cycles, low byte first; both bytes in one direct page at once)
static uint16_t rd16_slow(i86_t *c, uint32_t a) { const uint8_t lo = rd8(c, a); return (uint16_t)(lo | rd8(c, a + 1) << 8); }
static void wr16_slow(i86_t *c, uint32_t a, uint16_t v) { wr8(c, a, (uint8_t)v); wr8(c, a + 1, (uint8_t)(v >> 8)); }
static I86_INLINE uint16_t rd16(i86_t *c, uint32_t a)
{
	a &= 0xfffff;
	const uint8_t *p = c->rpage[a >> I86_PAGE_SHIFT];
	if (p && (a & 0xfff) != 0xfff) {
		p += a & 0xfff;
		return (uint16_t)(p[0] | p[1] << 8);
	}
	return rd16_slow(c, a);
}
static I86_INLINE void wr16(i86_t *c, uint32_t a, uint16_t v)
{
	a &= 0xfffff;
	uint8_t *p = c->wpage[a >> I86_PAGE_SHIFT];
	if (p && (a & 0xfff) != 0xfff) {
		p += a & 0xfff;
		p[0] = (uint8_t)v;
		p[1] = (uint8_t)(v >> 8);
		return;
	}
	wr16_slow(c, a, v);
}
static inline uint8_t port_rd8(i86_t *c, uint16_t p) { return c->in ? c->in(c->ctx, p) : 0xff; }
static inline void port_wr8(i86_t *c, uint16_t p, uint8_t v) { if (c->out) c->out(c->ctx, p, v); }
static inline uint16_t port_rd16(i86_t *c, uint16_t p)
{
	const uint8_t lo = port_rd8(c, p);
	return (uint16_t)(lo | port_rd8(c, (uint16_t)(p + 1)) << 8);
}
static inline void port_wr16(i86_t *c, uint16_t p, uint16_t v) { port_wr8(c, p, (uint8_t)v); port_wr8(c, (uint16_t)(p + 1), (uint8_t)(v >> 8)); }
#endif

static I86_INLINE uint8_t fetch(i86_t *c)
{
#ifdef I86_186
	const uint8_t v = raw_rd8(c, ((uint32_t)c->sregs[CS] << 4) + c->ip);   // (the opcode space: no internal registers)
#else
	const uint8_t v = rd8(c, ((uint32_t)c->sregs[CS] << 4) + c->ip);
#endif
	c->ip++;
	return v;
}
static I86_INLINE uint16_t fetch_word(i86_t *c)
{
	uint16_t v = fetch(c);
	v |= (uint16_t)(fetch(c) << 8);
	return v;
}

#define CLK(op) (c->icount -= s_timing[op])
#define CLKM(r, m) (c->icount -= (c->modrm >= 0xc0) ? s_timing[r] : s_timing[m])

static inline uint32_t calc_addr(i86_t *c, int seg, uint16_t offset, int override)
{
	if (c->seg_prefix && (seg == DS || seg == SS) && override)
		return ((uint32_t)c->sregs[c->prefix_seg] << 4) + offset;
	return ((uint32_t)c->sregs[seg] << 4) + offset;
}

static uint32_t get_ea(i86_t *c)
{
	const uint8_t modrm = c->modrm & 0xc7;
	int seg = DS;
	switch (modrm) {
	case 0x00: c->eo = (uint16_t)(R16[BX] + R16[SI]); break;
	case 0x01: c->eo = (uint16_t)(R16[BX] + R16[DI]); break;
	case 0x02: c->eo = (uint16_t)(R16[BP] + R16[SI]); seg = SS; break;
	case 0x03: c->eo = (uint16_t)(R16[BP] + R16[DI]); seg = SS; break;
	case 0x04: c->eo = R16[SI]; break;
	case 0x05: c->eo = R16[DI]; break;
	case 0x06: c->eo = fetch_word(c); break;
	case 0x07: c->eo = R16[BX]; break;
	case 0x40: c->eo = (uint16_t)(R16[BX] + R16[SI] + (int8_t)fetch(c)); break;
	case 0x41: c->eo = (uint16_t)(R16[BX] + R16[DI] + (int8_t)fetch(c)); break;
	case 0x42: c->eo = (uint16_t)(R16[BP] + R16[SI] + (int8_t)fetch(c)); seg = SS; break;
	case 0x43: c->eo = (uint16_t)(R16[BP] + R16[DI] + (int8_t)fetch(c)); seg = SS; break;
	case 0x44: c->eo = (uint16_t)(R16[SI] + (int8_t)fetch(c)); break;
	case 0x45: c->eo = (uint16_t)(R16[DI] + (int8_t)fetch(c)); break;
	case 0x46: c->eo = (uint16_t)(R16[BP] + (int8_t)fetch(c)); seg = SS; break;
	case 0x47: c->eo = (uint16_t)(R16[BX] + (int8_t)fetch(c)); break;
	case 0x80: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[BX] + R16[SI] + (int16_t)e); break; }
	case 0x81: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[BX] + R16[DI] + (int16_t)e); break; }
	case 0x82: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[BP] + R16[SI] + (int16_t)e); seg = SS; break; }
	case 0x83: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[BP] + R16[DI] + (int16_t)e); seg = SS; break; }
	case 0x84: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[SI] + (int16_t)e); break; }
	case 0x85: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[DI] + (int16_t)e); break; }
	case 0x86: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[BP] + (int16_t)e); seg = SS; break; }
	case 0x87: { const uint16_t e = fetch_word(c); c->eo = (uint16_t)(R16[BX] + (int16_t)e); break; }
	}
	c->ea = calc_addr(c, seg, c->eo, 1);
	c->icount -= s_ea_timing[modrm];
	return c->ea;
}

static inline void PutbackRMByte(i86_t *c, uint8_t d)
{
	if (c->modrm >= 0xc0) R8[s_rm_b[c->modrm]] = d;
	else wr8(c, c->ea, d);
}
static inline void PutbackRMWord(i86_t *c, uint16_t d)
{
	if (c->modrm >= 0xc0) R16[s_rm_w[c->modrm]] = d;
	else wr16(c, c->ea, d);
}
static inline void PutImmRMWord(i86_t *c)
{
	if (c->modrm >= 0xc0)
		R16[s_rm_w[c->modrm]] = fetch_word(c);
	else {
		const uint32_t a = get_ea(c);
		wr16(c, a, fetch_word(c));
	}
}
static inline void PutRMWord(i86_t *c, uint16_t v)
{
	if (c->modrm >= 0xc0) R16[s_rm_w[c->modrm]] = v;
	else wr16(c, get_ea(c), v);
}
static inline void PutRMByte(i86_t *c, uint8_t v)
{
	if (c->modrm >= 0xc0) R8[s_rm_b[c->modrm]] = v;
	else wr8(c, get_ea(c), v);
}
static inline void PutImmRMByte(i86_t *c)
{
	if (c->modrm >= 0xc0)
		R8[s_rm_b[c->modrm]] = fetch(c);
	else {
		const uint32_t a = get_ea(c);
		wr8(c, a, fetch(c));
	}
}
static inline uint8_t RegByte(i86_t *c) { return R8[s_reg_b[c->modrm]]; }
static inline uint16_t RegWord(i86_t *c) { return R16[s_reg_w[c->modrm]]; }
static inline void SetRegByte(i86_t *c, uint8_t d) { R8[s_reg_b[c->modrm]] = d; }
static inline void SetRegWord(i86_t *c, uint16_t d) { R16[s_reg_w[c->modrm]] = d; }
static inline uint16_t GetRMWord(i86_t *c) { return c->modrm >= 0xc0 ? R16[s_rm_w[c->modrm]] : rd16(c, get_ea(c)); }
static inline uint16_t GetnextRMWord(i86_t *c) { return rd16(c, (c->ea - c->eo) + ((c->eo + 2) & 0xffff)); }
static inline uint8_t GetRMByte(i86_t *c) { return c->modrm >= 0xc0 ? R8[s_rm_b[c->modrm]] : rd8(c, get_ea(c)); }
static inline void PutMemB(i86_t *c, int seg, uint16_t o, uint8_t d) { wr8(c, calc_addr(c, seg, o, 1), d); }
static inline void PutMemW(i86_t *c, int seg, uint16_t o, uint16_t d) { wr16(c, calc_addr(c, seg, o, 1), d); }
static inline uint8_t GetMemB(i86_t *c, int seg, uint16_t o) { return rd8(c, calc_addr(c, seg, o, 1)); }
static inline uint16_t GetMemW(i86_t *c, int seg, uint16_t o) { return rd16(c, calc_addr(c, seg, o, 1)); }

static inline void DEF_br8(i86_t *c) { c->modrm = fetch(c); c->src = RegByte(c); c->dst = GetRMByte(c); }
static inline void DEF_wr16(i86_t *c) { c->modrm = fetch(c); c->src = RegWord(c); c->dst = GetRMWord(c); }
static inline void DEF_r8b(i86_t *c) { c->modrm = fetch(c); c->dst = RegByte(c); c->src = GetRMByte(c); }
static inline void DEF_r16w(i86_t *c) { c->modrm = fetch(c); c->dst = RegWord(c); c->src = GetRMWord(c); }
static inline void DEF_ald8(i86_t *c) { c->src = fetch(c); c->dst = R8[AL]; }
static inline void DEF_axd16(i86_t *c) { c->src = fetch_word(c); c->dst = R16[AX]; }

// ---- flags ----
static inline void set_CFB(i86_t *c, uint32_t x) { c->CarryVal = x & 0x100; }
static inline void set_CFW(i86_t *c, uint32_t x) { c->CarryVal = x & 0x10000; }
static inline void set_AF(i86_t *c, uint32_t x, uint32_t y, uint32_t z) { c->AuxVal = (x ^ (y ^ z)) & 0x10; }
static inline void set_ZF(i86_t *c, uint32_t x) { c->ZeroVal = x; }
static inline void set_SZPF_Byte(i86_t *c, uint32_t x) { c->SignVal = (int8_t)x; c->ZeroVal = c->ParityVal = (uint32_t)(int32_t)(int8_t)x; }
static inline void set_SZPF_Word(i86_t *c, uint32_t x) { c->SignVal = (int16_t)x; c->ZeroVal = c->ParityVal = (uint32_t)(int32_t)(int16_t)x; }
static inline void set_OFW_Add(i86_t *c, uint32_t x, uint32_t y, uint32_t z) { c->OverVal = (x ^ y) & (x ^ z) & 0x8000; }
static inline void set_OFB_Add(i86_t *c, uint32_t x, uint32_t y, uint32_t z) { c->OverVal = (x ^ y) & (x ^ z) & 0x80; }
static inline void set_OFW_Sub(i86_t *c, uint32_t x, uint32_t y, uint32_t z) { c->OverVal = (z ^ y) & (z ^ x) & 0x8000; }
static inline void set_OFB_Sub(i86_t *c, uint32_t x, uint32_t y, uint32_t z) { c->OverVal = (z ^ y) & (z ^ x) & 0x80; }

static inline uint16_t CompressFlags(const i86_t *c)
{
	return (uint16_t)((CF ? 1 : 0) | (1 << 1) | (PF ? 4 : 0) | (AF ? 0x10 : 0) | (ZF ? 0x40 : 0) | (SF ? 0x80 : 0)
		| (c->TF << 8) | (c->IF << 9) | (c->DF << 10) | (OF << 11) | (c->IOPL << 12) | (c->NT << 14) | (c->MF << 15));
}
static inline void ExpandFlags(i86_t *c, uint16_t f)
{
	c->CarryVal = f & 1;
	c->ParityVal = !(f & 4);
	c->AuxVal = f & 16;
	c->ZeroVal = !(f & 64);
	c->SignVal = (f & 128) ? -1 : 0;
	c->TF = (f & 256) == 256;
	c->IF = (f & 512) == 512;
	c->DF = (f & 1024) == 1024;
	c->OverVal = f & 2048;
	c->IOPL = (f >> 12) & 3;
	c->NT = (f & 0x4000) == 0x4000;
	c->MF = (f & 0x8000) == 0x8000;
}

// ---- stack ----
static inline void PUSH(i86_t *c, uint16_t d)
{
	wr16(c, calc_addr(c, SS, (uint16_t)(R16[SP] - 2), 0), d);
	R16[SP] -= 2;
}
static inline uint16_t POP(i86_t *c)
{
	const uint16_t d = rd16(c, calc_addr(c, SS, R16[SP], 0));
	R16[SP] += 2;
	return d;
}

// ---- string ops ----
static inline void i_movsb(i86_t *c)
{
	const uint8_t t = GetMemB(c, DS, R16[SI]);
	PutMemB(c, ES, R16[DI], t);
	R16[DI] += -2 * c->DF + 1;
	R16[SI] += -2 * c->DF + 1;
	CLK(MOVS8);
}
static inline void i_movsw(i86_t *c)
{
	const uint16_t t = GetMemW(c, DS, R16[SI]);
	PutMemW(c, ES, R16[DI], t);
	R16[DI] += -4 * c->DF + 2;
	R16[SI] += -4 * c->DF + 2;
	CLK(MOVS16);
}
static inline uint32_t SUBB(i86_t *c, uint8_t b);
static inline uint32_t SUBX(i86_t *c, uint8_t b);
static inline void i_cmpsb(i86_t *c)
{
	c->src = GetMemB(c, ES, R16[DI]);
	c->dst = GetMemB(c, DS, R16[SI]);
	set_CFB(c, SUBB(c, 0));
	R16[DI] += -2 * c->DF + 1;
	R16[SI] += -2 * c->DF + 1;
	CLK(CMPS8);
}
static inline void i_cmpsw(i86_t *c)
{
	c->src = GetMemW(c, ES, R16[DI]);
	c->dst = GetMemW(c, DS, R16[SI]);
	set_CFW(c, SUBX(c, 0));
	R16[DI] += -4 * c->DF + 2;
	R16[SI] += -4 * c->DF + 2;
	CLK(CMPS16);
}
static inline void i_stosb(i86_t *c) { PutMemB(c, ES, R16[DI], R8[AL]); R16[DI] += -2 * c->DF + 1; CLK(STOS8); }
static inline void i_stosw(i86_t *c) { PutMemW(c, ES, R16[DI], R16[AX]); R16[DI] += -4 * c->DF + 2; CLK(STOS16); }
static inline void i_lodsb(i86_t *c) { R8[AL] = GetMemB(c, DS, R16[SI]); R16[SI] += -2 * c->DF + 1; CLK(LODS8); }
static inline void i_lodsw(i86_t *c) { R16[AX] = GetMemW(c, DS, R16[SI]); R16[SI] += -4 * c->DF + 2; CLK(LODS16); }
static inline void i_scasb(i86_t *c)
{
	c->src = GetMemB(c, ES, R16[DI]);
	c->dst = R8[AL];
	set_CFB(c, SUBB(c, 0));
	R16[DI] += -2 * c->DF + 1;
	CLK(SCAS8);
}
static inline void i_scasw(i86_t *c)
{
	c->src = GetMemW(c, ES, R16[DI]);
	c->dst = R16[AX];
	set_CFW(c, SUBX(c, 0));
	R16[DI] += -4 * c->DF + 2;
	CLK(SCAS16);
}
static inline void i_popf(i86_t *c)
{
	const uint32_t t = POP(c);
	ExpandFlags(c, (uint16_t)(t | 0xf000));
	CLK(POPF);
	if (c->TF)
		c->fire_trap = 1;
}

// ---- ALU ----
static inline uint32_t ADDB(i86_t *c, uint8_t cy)
{
	const uint32_t res = c->dst + c->src + cy;
	set_OFB_Add(c, res, c->src, c->dst);
	set_AF(c, res, c->src, c->dst);
	set_SZPF_Byte(c, res);
	c->dst = res & 0xff;
	return res;
}
static inline uint32_t ADDX(i86_t *c, uint8_t cy)
{
	const uint32_t res = c->dst + c->src + cy;
	set_OFW_Add(c, res, c->src, c->dst);
	set_AF(c, res, c->src, c->dst);
	set_SZPF_Word(c, res);
	c->dst = res & 0xffff;
	return res;
}
static inline uint32_t SUBB(i86_t *c, uint8_t b)
{
	const uint32_t res = c->dst - c->src - b;
	set_OFB_Sub(c, res, c->src, c->dst);
	set_AF(c, res, c->src, c->dst);
	set_SZPF_Byte(c, res);
	c->dst = res & 0xff;
	return res;
}
static inline uint32_t SUBX(i86_t *c, uint8_t b)
{
	const uint32_t res = c->dst - c->src - b;
	set_OFW_Sub(c, res, c->src, c->dst);
	set_AF(c, res, c->src, c->dst);
	set_SZPF_Word(c, res);
	c->dst = res & 0xffff;
	return res;
}
static inline void ORB(i86_t *c) { c->dst |= c->src; c->CarryVal = c->OverVal = c->AuxVal = 0; set_SZPF_Byte(c, c->dst); }
static inline void ORW(i86_t *c) { c->dst |= c->src; c->CarryVal = c->OverVal = c->AuxVal = 0; set_SZPF_Word(c, c->dst); }
static inline void ANDB(i86_t *c) { c->dst &= c->src; c->CarryVal = c->OverVal = c->AuxVal = 0; set_SZPF_Byte(c, c->dst); }
static inline void ANDX(i86_t *c) { c->dst &= c->src; c->CarryVal = c->OverVal = c->AuxVal = 0; set_SZPF_Word(c, c->dst); }
static inline void XORB(i86_t *c) { c->dst ^= c->src; c->CarryVal = c->OverVal = c->AuxVal = 0; set_SZPF_Byte(c, c->dst); }
static inline void XORW(i86_t *c) { c->dst ^= c->src; c->CarryVal = c->OverVal = c->AuxVal = 0; set_SZPF_Word(c, c->dst); }

static inline void ROL_BYTE(i86_t *c) { c->CarryVal = c->dst & 0x80; c->dst = (c->dst << 1) | (CF ? 1 : 0); }
static inline void ROL_WORD(i86_t *c) { c->CarryVal = c->dst & 0x8000; c->dst = (c->dst << 1) | (CF ? 1 : 0); }
static inline void ROR_BYTE(i86_t *c) { c->CarryVal = c->dst & 0x1; c->dst = (c->dst >> 1) | (CF ? 0x80 : 0x00); }
static inline void ROR_WORD(i86_t *c) { c->CarryVal = c->dst & 0x1; c->dst = (c->dst >> 1) + (CF ? 0x8000 : 0x0000); }
static inline void ROLC_BYTE(i86_t *c) { c->dst = (c->dst << 1) | (CF ? 1 : 0); set_CFB(c, c->dst); }
static inline void ROLC_WORD(i86_t *c) { c->dst = (c->dst << 1) | (CF ? 1 : 0); set_CFW(c, c->dst); }
static inline void RORC_BYTE(i86_t *c) { c->dst |= (CF ? 0x100 : 0x00); c->CarryVal = c->dst & 0x01; c->dst >>= 1; }
static inline void RORC_WORD(i86_t *c) { c->dst |= (CF ? 0x10000 : 0); c->CarryVal = c->dst & 0x01; c->dst >>= 1; }
static inline void SHL_BYTE(i86_t *c, uint8_t n)
{
	while (n--)
		c->dst <<= 1;
	set_CFB(c, c->dst);
	set_SZPF_Byte(c, c->dst);
	PutbackRMByte(c, (uint8_t)c->dst);
}
static inline void SHL_WORD(i86_t *c, uint8_t n)
{
	while (n--)
		c->dst <<= 1;
	set_CFW(c, c->dst);
	set_SZPF_Word(c, c->dst);
	PutbackRMWord(c, (uint16_t)c->dst);
}
static inline void SHR_BYTE(i86_t *c, uint8_t n)
{
	while (n--) {
		c->CarryVal = c->dst & 0x01;
		c->dst >>= 1;
	}
	set_SZPF_Byte(c, c->dst);
	PutbackRMByte(c, (uint8_t)c->dst);
}
static inline void SHR_WORD(i86_t *c, uint8_t n)
{
	while (n--) {
		c->CarryVal = c->dst & 0x01;
		c->dst >>= 1;
	}
	set_SZPF_Word(c, c->dst);
	PutbackRMWord(c, (uint16_t)c->dst);
}
static inline void SHRA_BYTE(i86_t *c, uint8_t n)
{
	while (n--) {
		c->CarryVal = c->dst & 0x01;
		c->dst = (uint32_t)(((int8_t)c->dst) >> 1);
	}
	set_SZPF_Byte(c, c->dst);
	PutbackRMByte(c, (uint8_t)c->dst);
}
static inline void SHRA_WORD(i86_t *c, uint8_t n)
{
	while (n--) {
		c->CarryVal = c->dst & 0x01;
		c->dst = (uint32_t)(((int16_t)c->dst) >> 1);
	}
	set_SZPF_Word(c, c->dst);
	PutbackRMWord(c, (uint16_t)c->dst);
}
static inline void XchgAXReg(i86_t *c, int reg) { const uint16_t t = R16[reg]; R16[reg] = R16[AX]; R16[AX] = t; }
static inline void IncWordReg(i86_t *c, int reg)
{
	const uint32_t t = R16[reg], t1 = t + 1;
	c->OverVal = (t == 0x7fff);
	set_AF(c, t1, t, 1);
	set_SZPF_Word(c, t1);
	R16[reg] = (uint16_t)t1;
}
static inline void DecWordReg(i86_t *c, int reg)
{
	const uint32_t t = R16[reg], t1 = t - 1;
	c->OverVal = (t == 0x8000);
	set_AF(c, t1, t, 1);
	set_SZPF_Word(c, t1);
	R16[reg] = (uint16_t)t1;
}
static inline void JMP(i86_t *c, int cond)
{
	const int rel = (int)(int8_t)fetch(c);
	if (cond) {
		c->ip = (uint16_t)(c->ip + rel);
		CLK(JCC_T);
	} else
		CLK(JCC_NT);
}
static inline void ADJ4(i86_t *c, int8_t p1, int8_t p2)
{
	if (AF || ((R8[AL] & 0xf) > 9)) {
		const uint16_t t = (uint16_t)(R8[AL] + p1);
		R8[AL] = (uint8_t)t;
		c->AuxVal = 1;
		c->CarryVal |= t & 0x100;
	}
	if (CF || (R8[AL] > 0x9f)) {
		R8[AL] = (uint8_t)(R8[AL] + p2);
		c->CarryVal = 1;
	}
	set_SZPF_Byte(c, R8[AL]);
}
static inline void ADJB(i86_t *c, int8_t p1, int8_t p2)
{
	if (AF || ((R8[AL] & 0xf) > 9)) {
		R8[AL] = (uint8_t)(R8[AL] + p1);
		R8[AH] = (uint8_t)(R8[AH] + p2);
		c->AuxVal = 1;
		c->CarryVal = 1;
	} else {
		c->AuxVal = 0;
		c->CarryVal = 0;
	}
	R8[AL] &= 0x0f;
}

static void interrupt(i86_t *c, int int_num)
{
#ifdef I86_186
	SPIN_DIRTY();   // (the acknowledge changes the interrupt controller)
#endif
	PUSH(c, CompressFlags(c));
	c->TF = c->IF = 0;
	if (int_num == -1)
#ifdef I86_186
		int_num = i186_inta(P186);
#else
		int_num = c->irq_ack ? c->irq_ack(c->ctx) : 0xff;
#endif
	const uint16_t dest_off = rd16(c, (uint32_t)int_num * 4 + 0);
	const uint16_t dest_seg = rd16(c, (uint32_t)int_num * 4 + 2);
	PUSH(c, c->sregs[CS]);
	PUSH(c, c->ip);
	c->prev_ip = c->ip = dest_off;
	c->sregs[CS] = dest_seg;
}

static inline uint8_t repx_op(i86_t *c)
{
	uint8_t next = fetch(c);
	int seg = -1;
	switch (next) {
	case 0x26: seg = ES; break;
	case 0x2e: seg = CS; break;
	case 0x36: seg = SS; break;
	case 0x3e: seg = DS; break;
	}
	if (seg >= 0) {
		c->seg_prefix = 1;
		c->seg_prefix_next = 1;
		c->prefix_seg = (uint32_t)seg;
		next = fetch(c);
		CLK(OVERRIDE);
	}
	return next;
}

#define ALU8(op) \
	case op + 0: DEF_br8(c); BODY8; PutbackRMByte(c, (uint8_t)c->dst); CLKM(ALU_RR8, ALU_MR8); break; \
	case op + 1: DEF_wr16(c); BODY16; PutbackRMWord(c, (uint16_t)c->dst); CLKM(ALU_RR16, ALU_MR16); break; \
	case op + 2: DEF_r8b(c); BODY8; SetRegByte(c, (uint8_t)c->dst); CLKM(ALU_RR8, ALU_RM8); break; \
	case op + 3: DEF_r16w(c); BODY16; SetRegWord(c, (uint16_t)c->dst); CLKM(ALU_RR16, ALU_RM16); break; \
	case op + 4: DEF_ald8(c); BODY8; R8[AL] = (uint8_t)c->dst; CLK(ALU_RI8); break; \
	case op + 5: DEF_axd16(c); BODY16; R16[AX] = (uint16_t)c->dst; CLK(ALU_RI16); break;

static I86_INLINE int common_op(i86_t *c, uint8_t op)
{
	switch (op) {
#define BODY8 set_CFB(c, ADDB(c, 0))
#define BODY16 set_CFW(c, ADDX(c, 0))
	ALU8(0x00)
#undef BODY8
#undef BODY16
	case 0x06: PUSH(c, c->sregs[ES]); CLK(PUSH_SEG); break;
	case 0x07: c->sregs[ES] = POP(c); CLK(POP_SEG); break;
#define BODY8 ORB(c)
#define BODY16 ORW(c)
	ALU8(0x08)
#undef BODY8
#undef BODY16
	case 0x0e: PUSH(c, c->sregs[CS]); CLK(PUSH_SEG); break;
	// adc / sbb: the memory forms write the result before the carry is set (MAME's order)
	case 0x10: { DEF_br8(c); const uint32_t t = ADDB(c, CF ? 1 : 0); PutbackRMByte(c, (uint8_t)c->dst); set_CFB(c, t); CLKM(ALU_RR8, ALU_MR8); break; }
	case 0x11: { DEF_wr16(c); const uint32_t t = ADDX(c, CF ? 1 : 0); PutbackRMWord(c, (uint16_t)c->dst); set_CFW(c, t); CLKM(ALU_RR16, ALU_MR16); break; }
	case 0x12: DEF_r8b(c); set_CFB(c, ADDB(c, CF ? 1 : 0)); SetRegByte(c, (uint8_t)c->dst); CLKM(ALU_RR8, ALU_RM8); break;
	case 0x13: DEF_r16w(c); set_CFW(c, ADDX(c, CF ? 1 : 0)); SetRegWord(c, (uint16_t)c->dst); CLKM(ALU_RR16, ALU_RM16); break;
	case 0x14: DEF_ald8(c); set_CFB(c, ADDB(c, CF ? 1 : 0)); R8[AL] = (uint8_t)c->dst; CLK(ALU_RI8); break;
	case 0x15: DEF_axd16(c); set_CFW(c, ADDX(c, CF ? 1 : 0)); R16[AX] = (uint16_t)c->dst; CLK(ALU_RI16); break;
	case 0x16: PUSH(c, c->sregs[SS]); CLK(PUSH_SEG); break;
	case 0x17: c->sregs[SS] = POP(c); CLK(POP_SEG); c->no_interrupt = 1; break;
	case 0x18: { DEF_br8(c); const uint32_t t = SUBB(c, CF ? 1 : 0); PutbackRMByte(c, (uint8_t)c->dst); set_CFB(c, t); CLKM(ALU_RR8, ALU_MR8); break; }
	case 0x19: { DEF_wr16(c); const uint32_t t = SUBX(c, CF ? 1 : 0); PutbackRMWord(c, (uint16_t)c->dst); set_CFW(c, t); CLKM(ALU_RR16, ALU_MR16); break; }
	case 0x1a: DEF_r8b(c); set_CFB(c, SUBB(c, CF ? 1 : 0)); SetRegByte(c, (uint8_t)c->dst); CLKM(ALU_RR8, ALU_RM8); break;
	case 0x1b: DEF_r16w(c); set_CFW(c, SUBX(c, CF ? 1 : 0)); SetRegWord(c, (uint16_t)c->dst); CLKM(ALU_RR16, ALU_RM16); break;
	case 0x1c: DEF_ald8(c); set_CFB(c, SUBB(c, CF ? 1 : 0)); R8[AL] = (uint8_t)c->dst; CLK(ALU_RI8); break;
	case 0x1d: DEF_axd16(c); set_CFW(c, SUBX(c, CF ? 1 : 0)); R16[AX] = (uint16_t)c->dst; CLK(ALU_RI16); break;
	case 0x1e: PUSH(c, c->sregs[DS]); CLK(PUSH_SEG); break;
	case 0x1f: c->sregs[DS] = POP(c); CLK(POP_SEG); break;
#define BODY8 ANDB(c)
#define BODY16 ANDX(c)
	ALU8(0x20)
#undef BODY8
#undef BODY16
	case 0x26: c->seg_prefix_next = 1; c->prefix_seg = ES; CLK(OVERRIDE); break;
	case 0x27: ADJ4(c, 6, 0x60); CLK(DAA); break;
#define BODY8 set_CFB(c, SUBB(c, 0))
#define BODY16 set_CFW(c, SUBX(c, 0))
	ALU8(0x28)
#undef BODY8
#undef BODY16
	case 0x2e: c->seg_prefix_next = 1; c->prefix_seg = CS; CLK(OVERRIDE); break;
	case 0x2f: ADJ4(c, -6, -0x60); CLK(DAS); break;
	// xor: MAME times "xor r/m16, r16" as ALU_RR16 / ALU_RM16
	case 0x30: DEF_br8(c); XORB(c); PutbackRMByte(c, (uint8_t)c->dst); CLKM(ALU_RR8, ALU_MR8); break;
	case 0x31: DEF_wr16(c); XORW(c); PutbackRMWord(c, (uint16_t)c->dst); CLKM(ALU_RR16, ALU_RM16); break;
	case 0x32: DEF_r8b(c); XORB(c); SetRegByte(c, (uint8_t)c->dst); CLKM(ALU_RR8, ALU_RM8); break;
	case 0x33: DEF_r16w(c); XORW(c); SetRegWord(c, (uint16_t)c->dst); CLKM(ALU_RR16, ALU_RM16); break;
	case 0x34: DEF_ald8(c); XORB(c); R8[AL] = (uint8_t)c->dst; CLK(ALU_RI8); break;
	case 0x35: DEF_axd16(c); XORW(c); R16[AX] = (uint16_t)c->dst; CLK(ALU_RI16); break;
	case 0x36: c->seg_prefix_next = 1; c->prefix_seg = SS; CLK(OVERRIDE); break;
	case 0x37: ADJB(c, 6, (R8[AL] > 0xf9) ? 2 : 1); CLK(AAA); break;
	case 0x38: DEF_br8(c); set_CFB(c, SUBB(c, 0)); CLKM(ALU_RR8, ALU_RM8); break;
	case 0x39: DEF_wr16(c); set_CFW(c, SUBX(c, 0)); CLKM(ALU_RR16, ALU_RM16); break;
	case 0x3a: DEF_r8b(c); set_CFB(c, SUBB(c, 0)); CLKM(ALU_RR8, ALU_RM8); break;
	case 0x3b: DEF_r16w(c); set_CFW(c, SUBX(c, 0)); CLKM(ALU_RR16, ALU_RM16); break;
	case 0x3c: DEF_ald8(c); set_CFB(c, SUBB(c, 0)); CLK(ALU_RI8); break;
	case 0x3d: DEF_axd16(c); set_CFW(c, SUBX(c, 0)); CLK(ALU_RI16); break;
	case 0x3e: c->seg_prefix_next = 1; c->prefix_seg = DS; CLK(OVERRIDE); break;
	case 0x3f: ADJB(c, -6, (R8[AL] < 6) ? -2 : -1); CLK(AAS); break;

	case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x46: case 0x47:
		IncWordReg(c, op & 7); CLK(INCDEC_R16); break;
	case 0x48: case 0x49: case 0x4a: case 0x4b: case 0x4c: case 0x4d: case 0x4e: case 0x4f:
		DecWordReg(c, op & 7); CLK(INCDEC_R16); break;
	case 0x54: PUSH(c, (uint16_t)(R16[SP] - 2)); CLK(PUSH_R16); break;
	case 0x50: case 0x51: case 0x52: case 0x53: case 0x55: case 0x56: case 0x57:
		PUSH(c, R16[op & 7]); CLK(PUSH_R16); break;
	case 0x58: case 0x59: case 0x5a: case 0x5b: case 0x5c: case 0x5d: case 0x5e: case 0x5f:
		{ const uint16_t v = POP(c); R16[op & 7] = v; CLK(POP_R16); break; }

	// (0x60 - 0x6f are aliases of 0x70 - 0x7f on the 8086)
	case 0x60: case 0x70: JMP(c, OF); break;
	case 0x61: case 0x71: JMP(c, !OF); break;
	case 0x62: case 0x72: JMP(c, CF); break;
	case 0x63: case 0x73: JMP(c, !CF); break;
	case 0x64: case 0x74: JMP(c, ZF); break;
	case 0x65: case 0x75: JMP(c, !ZF); break;
	case 0x66: case 0x76: JMP(c, CF || ZF); break;
	case 0x67: case 0x77: JMP(c, !(CF || ZF)); break;
	case 0x68: case 0x78: JMP(c, SF); break;
	case 0x69: case 0x79: JMP(c, !SF); break;
	case 0x6a: case 0x7a: JMP(c, PF); break;
	case 0x6b: case 0x7b: JMP(c, !PF); break;
	case 0x6c: case 0x7c: JMP(c, (SF != OF) && (!ZF)); break;
	case 0x6d: case 0x7d: JMP(c, SF == OF); break;
	case 0x6e: case 0x7e: JMP(c, (ZF) || (SF != OF)); break;
	case 0x6f: case 0x7f: JMP(c, (SF == OF) && (!ZF)); break;

	case 0x80: case 0x82: {
		uint32_t t;
		c->modrm = fetch(c);
		c->dst = GetRMByte(c);
		c->src = op == 0x80 ? fetch(c) : (uint32_t)(int32_t)(int8_t)fetch(c);
		if (c->modrm >= 0xc0) CLK(ALU_RI8);
		else if ((c->modrm & 0x38) == 0x38) CLK(ALU_MI8_RO);
		else CLK(ALU_MI8);
		switch (c->modrm & 0x38) {
		case 0x00: set_CFB(c, ADDB(c, 0)); PutbackRMByte(c, (uint8_t)c->dst); break;
		case 0x08: ORB(c); PutbackRMByte(c, (uint8_t)c->dst); break;
		case 0x10: t = ADDB(c, CF ? 1 : 0); PutbackRMByte(c, (uint8_t)c->dst); set_CFB(c, t); break;
		case 0x18: t = SUBB(c, CF ? 1 : 0); PutbackRMByte(c, (uint8_t)c->dst); set_CFB(c, t); break;
		case 0x20: ANDB(c); PutbackRMByte(c, (uint8_t)c->dst); break;
		case 0x28: set_CFB(c, SUBB(c, 0)); PutbackRMByte(c, (uint8_t)c->dst); break;
		case 0x30: XORB(c); PutbackRMByte(c, (uint8_t)c->dst); break;
		case 0x38: set_CFB(c, SUBB(c, 0)); break;
		}
		break;
	}
	case 0x81: case 0x83: {
		uint32_t t;
		c->modrm = fetch(c);
		c->dst = GetRMWord(c);
		if (op == 0x81) {
			c->src = fetch_word(c);
			if (c->modrm >= 0xc0) CLK(ALU_RI16);
			else if ((c->modrm & 0x38) == 0x38) CLK(ALU_MI16_RO);
			else CLK(ALU_MI16);
		} else {
			c->src = (uint16_t)(int16_t)(int8_t)fetch(c);
			if (c->modrm >= 0xc0) CLK(ALU_R16I8);
			else if ((c->modrm & 0x38) == 0x38) CLK(ALU_M16I8_RO);
			else CLK(ALU_M16I8);
		}
		switch (c->modrm & 0x38) {
		case 0x00: set_CFW(c, ADDX(c, 0)); PutbackRMWord(c, (uint16_t)c->dst); break;
		case 0x08: ORW(c); PutbackRMWord(c, (uint16_t)c->dst); break;
		case 0x10: t = ADDX(c, CF ? 1 : 0); PutbackRMWord(c, (uint16_t)c->dst); set_CFW(c, t); break;
		case 0x18: t = SUBX(c, CF ? 1 : 0); PutbackRMWord(c, (uint16_t)c->dst); set_CFW(c, t); break;
		case 0x20: ANDX(c); PutbackRMWord(c, (uint16_t)c->dst); break;
		case 0x28: set_CFW(c, SUBX(c, 0)); PutbackRMWord(c, (uint16_t)c->dst); break;
		case 0x30: XORW(c); PutbackRMWord(c, (uint16_t)c->dst); break;
		case 0x38: set_CFW(c, SUBX(c, 0)); break;
		}
		break;
	}
	case 0x84: DEF_br8(c); ANDB(c); CLKM(ALU_RR8, ALU_RM8); break;
	case 0x85: DEF_wr16(c); ANDX(c); CLKM(ALU_RR16, ALU_RM16); break;
	case 0x86: DEF_br8(c); SetRegByte(c, (uint8_t)c->dst); PutbackRMByte(c, (uint8_t)c->src); CLKM(XCHG_RR8, XCHG_RM8); break;
	case 0x87: DEF_wr16(c); SetRegWord(c, (uint16_t)c->dst); PutbackRMWord(c, (uint16_t)c->src); CLKM(XCHG_RR16, XCHG_RM16); break;
	case 0x88: c->modrm = fetch(c); c->src = RegByte(c); PutRMByte(c, (uint8_t)c->src); CLKM(MOV_RR8, MOV_MR8); break;
	case 0x89: c->modrm = fetch(c); c->src = RegWord(c); PutRMWord(c, (uint16_t)c->src); CLKM(MOV_RR16, MOV_MR16); break;
	case 0x8a: c->modrm = fetch(c); c->src = GetRMByte(c); SetRegByte(c, (uint8_t)c->src); CLKM(MOV_RR8, MOV_RM8); break;
	case 0x8b: c->modrm = fetch(c); c->src = GetRMWord(c); SetRegWord(c, (uint16_t)c->src); CLKM(MOV_RR16, MOV_RM16); break;
	case 0x8c: c->modrm = fetch(c); PutRMWord(c, c->sregs[(c->modrm & 0x18) >> 3]); CLKM(MOV_RS, MOV_MS); break;
	case 0x8d: c->modrm = fetch(c); get_ea(c); SetRegWord(c, c->eo); CLK(LEA); break;
	case 0x8e:
		c->modrm = fetch(c);
		c->src = GetRMWord(c);
		c->sregs[(c->modrm & 0x18) >> 3] = (uint16_t)c->src;
		CLKM(MOV_SR, MOV_SM);
		c->no_interrupt = 1;
		break;
	case 0x8f: { c->modrm = fetch(c); const uint16_t v = POP(c); PutRMWord(c, v); CLKM(POP_R16, POP_M16); break; }
	case 0x90: CLK(NOP); break;
	case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97:
		XchgAXReg(c, op & 7); CLK(XCHG_AR16); break;
	case 0x98: R8[AH] = (R8[AL] & 0x80) ? 0xff : 0; CLK(CBW); break;
	case 0x99: R16[DX] = (R8[AH] & 0x80) ? 0xffff : 0; CLK(CWD); break;
	case 0x9a: {
		const uint16_t t = fetch_word(c), t2 = fetch_word(c);
		PUSH(c, c->sregs[CS]);
		PUSH(c, c->ip);
		c->ip = t;
		c->sregs[CS] = t2;
		CLK(CALL_FAR);
		break;
	}
	case 0x9b:
		if (c->test_state == 0) {
			c->icount = 0;
			c->ip--;
		} else
			CLK(WAIT);
		break;
	case 0x9c: PUSH(c, CompressFlags(c)); CLK(PUSHF); break;
	case 0x9d: i_popf(c); break;
	case 0x9e: ExpandFlags(c, (uint16_t)((CompressFlags(c) & 0xff00) | (R8[AH] & 0xd5))); CLK(SAHF); break;
	case 0x9f: R8[AH] = (uint8_t)CompressFlags(c); CLK(LAHF); break;
	case 0xa0: { const uint16_t a = fetch_word(c); R8[AL] = GetMemB(c, DS, a); CLK(MOV_AM8); break; }
	case 0xa1: { const uint16_t a = fetch_word(c); R16[AX] = GetMemW(c, DS, a); CLK(MOV_AM16); break; }
	case 0xa2: { const uint16_t a = fetch_word(c); PutMemB(c, DS, a, R8[AL]); CLK(MOV_MA8); break; }
	case 0xa3: { const uint16_t a = fetch_word(c); PutMemW(c, DS, a, R16[AX]); CLK(MOV_MA16); break; }
	case 0xa4: i_movsb(c); break;
	case 0xa5: i_movsw(c); break;
	case 0xa6: i_cmpsb(c); break;
	case 0xa7: i_cmpsw(c); break;
	case 0xa8: DEF_ald8(c); ANDB(c); CLK(ALU_RI8); break;
	case 0xa9: DEF_axd16(c); ANDX(c); CLK(ALU_RI16); break;
	case 0xaa: i_stosb(c); break;
	case 0xab: i_stosw(c); break;
	case 0xac: i_lodsb(c); break;
	case 0xad: i_lodsw(c); break;
	case 0xae: i_scasb(c); break;
	case 0xaf: i_scasw(c); break;
	case 0xb0: R8[AL] = fetch(c); CLK(MOV_RI8); break;
	case 0xb1: R8[CL] = fetch(c); CLK(MOV_RI8); break;
	case 0xb2: R8[DL] = fetch(c); CLK(MOV_RI8); break;
	case 0xb3: R8[BL] = fetch(c); CLK(MOV_RI8); break;
	case 0xb4: R8[AH] = fetch(c); CLK(MOV_RI8); break;
	case 0xb5: R8[CH] = fetch(c); CLK(MOV_RI8); break;
	case 0xb6: R8[DH] = fetch(c); CLK(MOV_RI8); break;
	case 0xb7: R8[BH] = fetch(c); CLK(MOV_RI8); break;
	case 0xb8: case 0xb9: case 0xba: case 0xbb: case 0xbc: case 0xbd: case 0xbe: case 0xbf:
		R8[(op & 7) * 2] = fetch(c);
		R8[(op & 7) * 2 + 1] = fetch(c);
		CLK(MOV_RI16);
		break;
	case 0xc0: case 0xc2: {   // (0xc0 is 0xc2 on the 8086)
		const uint16_t n = fetch_word(c);
		c->ip = POP(c);
		R16[SP] += n;
		CLK(RET_NEAR_IMM);
		break;
	}
	case 0xc1: case 0xc3: c->ip = POP(c); CLK(RET_NEAR); break;
	case 0xc4: c->modrm = fetch(c); SetRegWord(c, GetRMWord(c)); c->sregs[ES] = GetnextRMWord(c); CLK(LOAD_PTR); break;
	case 0xc5: c->modrm = fetch(c); SetRegWord(c, GetRMWord(c)); c->sregs[DS] = GetnextRMWord(c); CLK(LOAD_PTR); break;
	case 0xc6: c->modrm = fetch(c); PutImmRMByte(c); CLKM(MOV_RI8, MOV_MI8); break;
	case 0xc7: c->modrm = fetch(c); PutImmRMWord(c); CLKM(MOV_RI16, MOV_MI16); break;
	case 0xc8: case 0xca: {
		const uint16_t n = fetch_word(c);
		c->ip = POP(c);
		c->sregs[CS] = POP(c);
		R16[SP] += n;
		CLK(RET_FAR_IMM);
		break;
	}
	case 0xc9: case 0xcb: c->ip = POP(c); c->sregs[CS] = POP(c); CLK(RET_FAR); break;
	case 0xcc: interrupt(c, 3); CLK(INT3); break;
	case 0xcd: interrupt(c, fetch(c)); CLK(INT_IMM); break;
	case 0xce:
		if (OF) {
			interrupt(c, 4);
			CLK(INTO_T);
		} else
			CLK(INTO_NT);
		break;
	case 0xcf: c->ip = POP(c); c->sregs[CS] = POP(c); i_popf(c); CLK(IRET); break;
	case 0xd0:
		c->modrm = fetch(c);
		c->src = GetRMByte(c);
		c->dst = c->src;
		CLKM(ROT_REG_1, ROT_M8_1);
		switch (c->modrm & 0x38) {
		case 0x00: ROL_BYTE(c); PutbackRMByte(c, (uint8_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x80; break;
		case 0x08: ROR_BYTE(c); PutbackRMByte(c, (uint8_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x80; break;
		case 0x10: ROLC_BYTE(c); PutbackRMByte(c, (uint8_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x80; break;
		case 0x18: RORC_BYTE(c); PutbackRMByte(c, (uint8_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x80; break;
		case 0x30:
		case 0x20: SHL_BYTE(c, 1); c->OverVal = (c->src ^ c->dst) & 0x80; break;
		case 0x28: SHR_BYTE(c, 1); c->OverVal = (c->src ^ c->dst) & 0x80; break;
		case 0x38: SHRA_BYTE(c, 1); c->OverVal = 0; break;
		}
		break;
	case 0xd1:
		c->modrm = fetch(c);
		c->src = GetRMWord(c);
		c->dst = c->src;
		CLKM(ROT_REG_1, ROT_M8_1);
		switch (c->modrm & 0x38) {
		case 0x00: ROL_WORD(c); PutbackRMWord(c, (uint16_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x8000; break;
		case 0x08: ROR_WORD(c); PutbackRMWord(c, (uint16_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x8000; break;
		case 0x10: ROLC_WORD(c); PutbackRMWord(c, (uint16_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x8000; break;
		case 0x18: RORC_WORD(c); PutbackRMWord(c, (uint16_t)c->dst); c->OverVal = (c->src ^ c->dst) & 0x8000; break;
		case 0x30:
		case 0x20: SHL_WORD(c, 1); c->OverVal = (c->src ^ c->dst) & 0x8000; break;
		case 0x28: SHR_WORD(c, 1); c->OverVal = (c->src ^ c->dst) & 0x8000; break;
		case 0x38: SHRA_WORD(c, 1); c->OverVal = 0; break;
		}
		break;
	case 0xd4: {
		const uint8_t base = fetch(c);
		if (!base) {
			interrupt(c, 0);
			break;
		}
		R8[AH] = R8[AL] / base;
		R8[AL] %= base;
		set_SZPF_Word(c, R16[AX]);
		CLK(AAM);
		break;
	}
	case 0xd5: {
		const uint8_t base = fetch(c);
		R8[AL] = (uint8_t)(R8[AH] * base + R8[AL]);
		R8[AH] = 0;
		set_SZPF_Byte(c, R8[AL]);
		CLK(AAD);
		break;
	}
	case 0xd6: R8[AL] = CF ? 0xff : 0; CLK(ALU_RR8); break;
	case 0xd7: R8[AL] = GetMemB(c, DS, (uint16_t)(R16[BX] + R8[AL])); CLK(XLAT); break;
	case 0xe0: {
		const int8_t disp = (int8_t)fetch(c);
		R16[CX]--;
		if (!ZF && R16[CX]) {
			c->ip = (uint16_t)(c->ip + disp);
			CLK(LOOP_T);
		} else
			CLK(LOOP_NT);
		break;
	}
	case 0xe1: {
		const int8_t disp = (int8_t)fetch(c);
		R16[CX]--;
		if (ZF && R16[CX]) {
			c->ip = (uint16_t)(c->ip + disp);
			CLK(LOOPE_T);
		} else
			CLK(LOOPE_NT);
		break;
	}
	case 0xe2: {
		const int8_t disp = (int8_t)fetch(c);
		R16[CX]--;
		if (R16[CX]) {
			c->ip = (uint16_t)(c->ip + disp);
			CLK(LOOP_T);
		} else
			CLK(LOOP_NT);
		break;
	}
	case 0xe3: {
		const int8_t disp = (int8_t)fetch(c);
		if (R16[CX] == 0) {
			c->ip = (uint16_t)(c->ip + disp);
			CLK(JCXZ_T);
		} else
			CLK(JCXZ_NT);
		break;
	}
	case 0xe4: { const uint8_t p = fetch(c); R8[AL] = port_rd8(c, p); c->lock = 0; CLK(IN_IMM8); break; }
	case 0xe5: { const uint8_t p = fetch(c); R16[AX] = port_rd16(c, p); CLK(IN_IMM16); break; }
	case 0xe6: { const uint8_t p = fetch(c); port_wr8(c, p, R8[AL]); CLK(OUT_IMM8); break; }
	case 0xe7: { const uint8_t p = fetch(c); port_wr16(c, p, R16[AX]); CLK(OUT_IMM16); break; }
	case 0xe8: {
		const int16_t t = (int16_t)fetch_word(c);
		PUSH(c, c->ip);
		c->ip = (uint16_t)(c->ip + t);
		CLK(CALL_NEAR);
		break;
	}
	case 0xe9: { const int16_t o = (int16_t)fetch_word(c); c->ip = (uint16_t)(c->ip + o); CLK(JMP_NEAR); break; }
	case 0xea: {
		const uint16_t t = fetch_word(c), t1 = fetch_word(c);
		c->sregs[CS] = t1;
		c->ip = t;
		CLK(JMP_FAR);
		break;
	}
	case 0xeb: {
		const int t = (int)(int8_t)fetch(c);
		CLK(JMP_SHORT);
		if (t == -2 && c->no_interrupt == 0 && c->pending_irq == 0 && c->icount > 0)
			c->icount %= 12;   // (MAME's cycle skip of "jmp $")
		c->ip = (uint16_t)(c->ip + t);
		break;
	}
	case 0xec: R8[AL] = port_rd8(c, R16[DX]); CLK(IN_DX8); break;
	case 0xed: R16[AX] = port_rd16(c, R16[DX]); CLK(IN_DX16); break;
	case 0xee: port_wr8(c, R16[DX], R8[AL]); CLK(OUT_DX8); break;
	case 0xef: port_wr16(c, R16[DX], R16[AX]); CLK(OUT_DX16); break;
	case 0xf0: case 0xf1:
		c->lock = 1;
		c->no_interrupt = 1;
		CLK(NOP);
		break;
	case 0xf2: case 0xf3: {
		const int repe = op == 0xf3;
		int invalid = 0;
		const uint8_t next = repx_op(c);
		uint16_t n = R16[CX];
		CLK(OVERRIDE);
		switch (next) {
		case 0xa4: if (n) do { i_movsb(c); n--; } while (n > 0 && c->icount > 0); break;
		case 0xa5: if (n) do { i_movsw(c); n--; } while (n > 0 && c->icount > 0); break;
		case 0xa6: if (n) do { i_cmpsb(c); n--; } while (n > 0 && (repe ? ZF : !ZF) && c->icount > 0); break;
		case 0xa7: if (n) do { i_cmpsw(c); n--; } while (n > 0 && (repe ? ZF : !ZF) && c->icount > 0); break;
		case 0xaa: if (n) do { i_stosb(c); n--; } while (n > 0 && c->icount > 0); break;
		case 0xab: if (n) do { i_stosw(c); n--; } while (n > 0 && c->icount > 0); break;
		case 0xac: if (n) do { i_lodsb(c); n--; } while (n > 0 && c->icount > 0); break;
		case 0xad: if (n) do { i_lodsw(c); n--; } while (n > 0 && c->icount > 0); break;
		case 0xae: if (n) do { i_scasb(c); n--; } while (n > 0 && (repe ? ZF : !ZF) && c->icount > 0); break;
		case 0xaf: if (n) do { i_scasw(c); n--; } while (n > 0 && (repe ? ZF : !ZF) && c->icount > 0); break;
		default:
			// (no string op: the next byte runs as an instruction of its own; MAME takes the OVERRIDE clocks
			// only for the string ops)
			c->icount += s_timing[OVERRIDE];
			c->ip--;
			invalid = 1;
			break;
		}
		if (!invalid) {
			R16[CX] = n;
			c->seg_prefix = 0;
			c->seg_prefix_next = 0;
			if (n && !((repe ? !ZF : ZF) && ((next & 6) == 6)))
				c->ip = c->prev_ip;
		}
		break;
	}
	case 0xf4: c->icount = 0; c->halt = 1; break;
	case 0xf5: c->CarryVal = !c->CarryVal; CLK(FLAG_OPS); break;
	case 0xf6: {
		uint32_t t = GetRMByte((c->modrm = fetch(c), c));
		switch (c->modrm & 0x38) {
		case 0x00: case 0x08:
			t &= fetch(c);
			c->CarryVal = c->OverVal = 0;
			set_SZPF_Byte(c, t);
			CLKM(ALU_RI8, ALU_MI8_RO);
			break;
		case 0x10: PutbackRMByte(c, (uint8_t)~t); CLKM(NEGNOT_R8, NEGNOT_M8); break;
		case 0x18:
			c->dst = 0;
			c->src = t;
			set_CFB(c, SUBB(c, 0));
			PutbackRMByte(c, (uint8_t)c->dst);
			CLKM(NEGNOT_R8, NEGNOT_M8);
			break;
		case 0x20: {
			const uint32_t r = R8[AL] * t;
			R16[AX] = (uint16_t)r;
			c->CarryVal = c->OverVal = (R8[AH] != 0) ? 1 : 0;
			set_ZF(c, R16[AX]);
			CLKM(MUL_R8, MUL_M8);
			break;
		}
		case 0x28: {
			const int32_t r = (int16_t)((int8_t)R8[AL]) * (int16_t)((int8_t)t);
			R16[AX] = (uint16_t)r;
			c->CarryVal = c->OverVal = (R8[AH] != 0) ? 1 : 0;
			set_ZF(c, R16[AX]);
			CLKM(IMUL_R8, IMUL_M8);
			break;
		}
		case 0x30:
			if (t) {
				uint32_t r = R16[AX];
				const uint32_t r2 = r % t;
				r /= t;
				if (r > 0xff)
					interrupt(c, 0);
				else {
					R8[AL] = (uint8_t)r;
					R8[AH] = (uint8_t)r2;
					set_ZF(c, R8[AL]);
				}
			} else
				interrupt(c, 0);
			CLKM(DIV_R8, DIV_M8);
			break;
		case 0x38:
			if (t) {
				int32_t r = (int16_t)R16[AX];
				const int32_t r2 = r % (int16_t)((int8_t)t);
				r /= (int16_t)((int8_t)t);
				const int32_t lower = c->MF ? -0x7f : -0x80;
				if (r > 0x7f || r < lower)
					interrupt(c, 0);
				else {
					R8[AL] = (uint8_t)r;
					R8[AH] = (uint8_t)r2;
					set_ZF(c, R8[AL]);
				}
			} else
				interrupt(c, 0);
			CLKM(IDIV_R8, IDIV_M8);
			break;
		}
		break;
	}
	case 0xf7: {
		uint32_t t = GetRMWord((c->modrm = fetch(c), c));
		switch (c->modrm & 0x38) {
		case 0x00: case 0x08:
			t &= fetch_word(c);
			c->CarryVal = c->OverVal = 0;
			set_SZPF_Word(c, t);
			CLKM(ALU_RI16, ALU_MI16_RO);
			break;
		case 0x10: PutbackRMWord(c, (uint16_t)~t); CLKM(NEGNOT_R16, NEGNOT_M16); break;
		case 0x18:
			c->dst = 0;
			c->src = t;
			set_CFW(c, SUBX(c, 0));
			PutbackRMWord(c, (uint16_t)c->dst);
			CLKM(NEGNOT_R16, NEGNOT_M16);
			break;
		case 0x20: {
			const uint32_t r = R16[AX] * t;
			R16[AX] = r & 0xffff;
			R16[DX] = (uint16_t)(r >> 16);
			c->CarryVal = c->OverVal = (R16[DX] != 0) ? 1 : 0;
			set_ZF(c, R16[AX] | R16[DX]);
			CLKM(MUL_R16, MUL_M16);
			break;
		}
		case 0x28: {
			const int32_t r = (int32_t)((int16_t)R16[AX]) * (int32_t)((int16_t)t);
			R16[AX] = (uint16_t)(r & 0xffff);
			R16[DX] = (uint16_t)(r >> 16);
			c->CarryVal = c->OverVal = (R16[DX] != 0) ? 1 : 0;
			set_ZF(c, R16[AX] | R16[DX]);
			CLKM(IMUL_R16, IMUL_M16);
			break;
		}
		case 0x30:
			if (t) {
				uint32_t r = ((uint32_t)R16[DX] << 16) | R16[AX];
				const uint32_t r2 = r % t;
				r /= t;
				if (r > 0xffff)
					interrupt(c, 0);
				else {
					R16[AX] = (uint16_t)r;
					R16[DX] = (uint16_t)r2;
					set_ZF(c, R16[AX]);
				}
			} else
				interrupt(c, 0);
			CLKM(DIV_R16, DIV_M16);
			break;
		case 0x38:
			if (t) {
				int32_t r = (int32_t)(((uint32_t)R16[DX] << 16) + R16[AX]);
				int32_t r2;
				const int32_t dv = (int16_t)t;
				if (r == INT32_MIN && dv == -1) {   // (the host would trap: the quotient overflows anyway)
					interrupt(c, 0);
					CLKM(IDIV_R16, IDIV_M16);
					break;
				}
				r2 = r % dv;
				r /= dv;
				const int32_t lower = c->MF ? -0x7fff : -0x8000;
				if (r > 0x7fff || r < lower)
					interrupt(c, 0);
				else {
					R16[AX] = (uint16_t)r;
					R16[DX] = (uint16_t)r2;
					set_ZF(c, R16[AX]);
				}
			} else
				interrupt(c, 0);
			CLKM(IDIV_R16, IDIV_M16);
			break;
		}
		break;
	}
	case 0xf8: c->CarryVal = 0; CLK(FLAG_OPS); break;
	case 0xf9: c->CarryVal = 1; CLK(FLAG_OPS); break;
	case 0xfa: c->IF = 0; CLK(FLAG_OPS); break;
	case 0xfb: c->IF = 1; c->no_interrupt = 1; CLK(FLAG_OPS); break;
	case 0xfc: c->DF = 0; CLK(FLAG_OPS); break;
	case 0xfd: c->DF = 1; CLK(FLAG_OPS); break;
	case 0xfe: {
		const uint32_t t = GetRMByte((c->modrm = fetch(c), c));
		uint32_t t1;
		switch (c->modrm & 0x38) {
		case 0x00:
			t1 = t + 1;
			c->OverVal = (t == 0x7f);
			set_AF(c, t1, t, 1);
			set_SZPF_Byte(c, t1);
			PutbackRMByte(c, (uint8_t)t1);
			CLKM(INCDEC_R8, INCDEC_M8);
			break;
		case 0x08:
			t1 = t - 1;
			c->OverVal = (t == 0x80);
			set_AF(c, t1, t, 1);
			set_SZPF_Byte(c, t1);
			PutbackRMByte(c, (uint8_t)t1);
			CLKM(INCDEC_R8, INCDEC_M8);
			break;
		}
		break;
	}
	case 0xff: {
		const uint32_t t = GetRMWord((c->modrm = fetch(c), c));
		uint32_t t1;
		switch (c->modrm & 0x38) {
		case 0x00:
			t1 = t + 1;
			c->OverVal = (t == 0x7fff);
			set_AF(c, t1, t, 1);
			set_SZPF_Word(c, t1);
			PutbackRMWord(c, (uint16_t)t1);
			CLKM(INCDEC_R16, INCDEC_M16);
			break;
		case 0x08:
			t1 = t - 1;
			c->OverVal = (t == 0x8000);
			set_AF(c, t1, t, 1);
			set_SZPF_Word(c, t1);
			PutbackRMWord(c, (uint16_t)t1);
			CLKM(INCDEC_R16, INCDEC_M16);
			break;
		case 0x10: PUSH(c, c->ip); c->ip = (uint16_t)t; CLKM(CALL_R16, CALL_M16); break;
		case 0x18:
			t1 = c->sregs[CS];
			c->sregs[CS] = GetnextRMWord(c);
			PUSH(c, (uint16_t)t1);
			PUSH(c, c->ip);
			c->ip = (uint16_t)t;
			CLK(CALL_M32);
			break;
		case 0x20: c->ip = (uint16_t)t; CLKM(JMP_R16, JMP_M16); break;
		case 0x28: c->ip = (uint16_t)t; c->sregs[CS] = GetnextRMWord(c); CLK(JMP_M32); break;
		case 0x30: PUSH(c, (uint16_t)t); CLKM(PUSH_R16, PUSH_M16); break;
		default: c->icount -= 10; break;
		}
		break;
	}
	default:
		return 0;
	}
	return 1;
}

#ifdef I86_186
// ---- the 80186's instructions (MAME i80186_cpu_device::execute_run) ----
static inline void i_insb(i86_t *c)
{
	const uint32_t ea = calc_addr(c, ES, R16[DI], 1);
	const uint8_t d = port_rd8(c, R16[DX]);
	wr8(c, ea, d);
	R16[DI] += -2 * c->DF + 1;
	CLK(IN_IMM8);
}
static inline void i_insw(i86_t *c)
{
	const uint32_t ea = calc_addr(c, ES, R16[DI], 1);
	const uint16_t d = port_rd16(c, R16[DX]);
	wr16(c, ea, d);
	R16[DI] += -4 * c->DF + 2;
	CLK(IN_IMM16);
}
static inline void i_outsb(i86_t *c)
{
	port_wr8(c, R16[DX], GetMemB(c, DS, R16[SI]));
	R16[SI] += -2 * c->DF + 1;
	CLK(OUT_IMM8);
}
static inline void i_outsw(i86_t *c)
{
	port_wr16(c, R16[DX], GetMemW(c, DS, R16[SI]));
	R16[SI] += -4 * c->DF + 2;
	CLK(OUT_IMM16);
}
// (an OUT of AL: the internal bus takes AH and AL)
static inline void port_wr8_al(i86_t *c, uint16_t p)
{
	if (io_internal(c, p))
		i186_internal_w(P186, (p >> 1) & 0x7f, (p & 1) ? swap16(R16[AX]) : R16[AX]);
	else
		raw_out8(c, p, R8[AL]);
}
static void rotshift8(i86_t *c, uint8_t n)
{
	if (!n)
		return;
	switch (c->modrm & 0x38) {
	case 0x00: do { ROL_BYTE(c); n--; } while (n > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
	case 0x08: do { ROR_BYTE(c); n--; } while (n > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
	case 0x10: do { ROLC_BYTE(c); n--; } while (n > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
	case 0x18: do { RORC_BYTE(c); n--; } while (n > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
	case 0x30:
	case 0x20: SHL_BYTE(c, n); break;
	case 0x28: SHR_BYTE(c, n); break;
	case 0x38: SHRA_BYTE(c, n); break;
	}
}
static void rotshift16(i86_t *c, uint8_t n)
{
	if (!n)
		return;
	switch (c->modrm & 0x38) {
	case 0x00: do { ROL_WORD(c); n--; } while (n > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
	case 0x08: do { ROR_WORD(c); n--; } while (n > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
	case 0x10: do { ROLC_WORD(c); n--; } while (n > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
	case 0x18: do { RORC_WORD(c); n--; } while (n > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
	case 0x30:
	case 0x20: SHL_WORD(c, n); break;
	case 0x28: SHR_WORD(c, n); break;
	case 0x38: SHRA_WORD(c, n); break;
	}
}

// the idle loop replay (i186.h): at the hinted step start or while recording; returns 1 when the slice's cycles were
// run from the record (the loop ends)
#define SPIN_SZ ((size_t)offsetof(i86_t, total))
// (I186_SPIN_KEY: the inputs kept out of the generation, the board's status key and the DRQ lines, as recorded)
static inline int spin_inputs(const i186_t *p)
{
	return !(p->spin.opt & I186_SPIN_KEY) ||
	       (p->spin.key == p->spin.rec_key && (p->dma[0].drq_state | p->dma[1].drq_state << 1) == p->spin.rec_drq);
}
// I186_SPIN_PAT: the Leland sound programs' status loops, recorded from the status read at L+7 / L+10:
//  form 1:  L: sti / nop / cli / mov cx,[mm] / mov bx,[status] / and bx,cx / jmp cs:[tbl+bx]        (tbl[0] = L)
//  form 2:  L: sti / nop / cli / mov cx,[mm] / mov dx,port / in ax,dx / mov bx,ax / mov cx,[mm] / and bx,cx /
//              jmp cs:[tbl+bx]
// An iteration reads only [mm], the status and its read-only code and table; it writes bx (form 2: ax), the flags
// (and) and the prefix segment (cs:) before reading them, everything else it reads stays as it was. So a recorded
// iteration is replayed in any state that equals the recording's outside those fields, while [mm] holds its value,
// the status gives the same turn (form 1: no bit of [mm] set; form 2: the same value), no DMA can start and no
// interrupt is pending (part of the state). Written fields not yet written in a partial first iteration keep theirs.
#define SPF_BX ((size_t)offsetof(i86_t, regs) + 2 * BX)
#define SPF_AX ((size_t)offsetof(i86_t, regs) + 2 * AX)
#define SPF_FL ((size_t)offsetof(i86_t, SignVal))
#define SPF_FL_N ((size_t)(offsetof(i86_t, ParityVal) + sizeof(uint32_t) - offsetof(i86_t, SignVal)))
#define SPF_PS ((size_t)offsetof(i86_t, prefix_seg))
_Static_assert(offsetof(i86_t, ParityVal) - offsetof(i86_t, SignVal) == 20, "the lazy flags: six words in a row");
static int rom8(const i86_t *c, uint32_t a, uint8_t *v)
{
	a &= 0xfffff;
	if (!c->rpage[a >> I86_PAGE_SHIFT] || c->wpage[a >> I86_PAGE_SHIFT])
		return 0;
	*v = c->rpage[a >> I86_PAGE_SHIFT][a & ((1u << I86_PAGE_SHIFT) - 1)];
	return 1;
}
static int rom_match(const i86_t *c, uint32_t a, const int16_t *b, int n, uint8_t *out)
{
	for (int i = 0; i < n; i++) {
		if (!rom8(c, a + (uint32_t)i, &out[i]))
			return 0;
		if (b[i] >= 0 && out[i] != b[i])
			return 0;
	}
	return 1;
}
static int spin_pattern(i86_t *c, i186_t *p)
{
	static const int16_t f1[] = { 0x8b, 0x1e, -1, -1, 0x23, 0xd9, 0x2e, 0xff, 0xa7, -1, -1 };
	static const int16_t f2[] = { 0xed, 0x8b, 0xd8, 0x8b, 0x0e, -1, -1, 0x23, 0xd9, 0x2e, 0xff, 0xa7, -1, -1 };
	static const int16_t f3[] = { 0xed, 0x8b, 0xd8, 0xe8, -1, -1, 0x8b, 0x0e, -1, -1, 0x23, 0xd9, 0x2e, 0xff, 0xa7, -1, -1 };
	static const int16_t hd[] = { 0xfb, 0x90, 0xfa, 0x8b, 0x0e, -1, -1, 0xba, -1, -1 };
	const uint32_t cs = (uint32_t)c->sregs[CS] << 4, ds = (uint32_t)c->sregs[DS] << 4;
	uint8_t b[17], h[10], t[2];
	int form, back;
	uint16_t tbl, mm;
	if (p->spin.n == 8 && rom_match(c, cs + c->ip, f1, 11, b)) {
		form = 1, back = 7, tbl = (uint16_t)(b[9] | b[10] << 8);
		const uint32_t s = (ds + (uint16_t)(b[2] | b[3] << 8)) & 0xfffff;
		if (c->rpage[s >> I86_PAGE_SHIFT] || c->rpage[((s + 1) & 0xfffff) >> I86_PAGE_SHIFT])
			return 0;   // (the status: a handler's word)
	} else if (p->spin.n == 11 && rom_match(c, cs + c->ip, f2, 14, b))
		form = 2, back = 10, tbl = (uint16_t)(b[12] | b[13] << 8);
	else if (p->spin.n == 17 && (p->spin.opt & I186_SPIN_CALL) && rom_match(c, cs + c->ip, f3, 17, b)) {
		// (form 3: the call's routine, push ax / test bx,imm / jz to pop ax / ret, taken with the recorded status)
		static const int16_t sub[] = { 0x50, 0xf7, 0xc3, -1, -1, 0x74, -1 }, back2[] = { 0x58, 0xc3 };
		uint8_t s[7], s2[2];
		const uint16_t r = (uint16_t)(c->ip + 6 + (uint16_t)(b[4] | b[5] << 8));
		if (!rom_match(c, cs + r, sub, 7, s) || (p->spin.key & (uint32_t)(s[3] | s[4] << 8)) ||
		    !rom_match(c, cs + (uint16_t)(r + 7 + (int8_t)s[6]), back2, 2, s2))
			return 0;
		const uint32_t sp = (((uint32_t)c->sregs[SS] << 4) + (uint16_t)(c->regs.w[SP] - 4)) & 0xfffff;
		if ((sp & 0xfff) > 0xffc || !c->wpage[sp >> I86_PAGE_SHIFT] || mem_internal(c, sp))
			return 0;   // (the stack: a RAM page)
		form = 3, back = 10, tbl = (uint16_t)(b[15] | b[16] << 8);
		b[5] = b[8], b[6] = b[9];   // (its mm, as form 2's)
	} else
		return 0;
	if (!rom8(c, cs + tbl, &t[0]) || !rom8(c, cs + (uint16_t)(tbl + 1), &t[1]) ||
	    (uint16_t)((t[0] | t[1] << 8) + back) != c->ip)
		return 0;
	const uint16_t L = (uint16_t)(t[0] | t[1] << 8);
	if (!rom_match(c, cs + L, hd, form == 1 ? 7 : 10, h))
		return 0;
	mm = (uint16_t)(h[5] | h[6] << 8);
	if (form >= 2 && (b[5] != h[5] || b[6] != h[6]))
		return 0;
	const uint32_t a = (ds + mm) & 0xfffff;
	if ((a & 0xfff) == 0xfff || !c->rpage[a >> I86_PAGE_SHIFT] || mem_internal(c, a))
		return 0;
	p->spin.mm = mm;
	p->spin.rec_mm = (uint16_t)(c->rpage[a >> I86_PAGE_SHIFT][a & 0xfff] | c->rpage[a >> I86_PAGE_SHIFT][(a & 0xfff) + 1] << 8);
	p->spin.pcL = (uint32_t)c->sregs[CS] << 16 | L;
	return form;
}
static int spin_pat_inputs(const i86_t *c, const i186_t *p)
{
	if ((p->dma[0].drq_state && (p->dma[0].control & 0x0002)) || (p->dma[1].drq_state && (p->dma[1].control & 0x0002)))
		return 0;
	const uint32_t a = (((uint32_t)c->sregs[DS] << 4) + p->spin.mm) & 0xfffff;
	const uint8_t *pg = c->rpage[a >> I86_PAGE_SHIFT];
	if ((a & 0xfff) == 0xfff || !pg || (uint16_t)(pg[a & 0xfff] | pg[(a & 0xfff) + 1] << 8) != p->spin.rec_mm)
		return 0;
	return p->spin.pat == 1 ? !(p->spin.key & p->spin.rec_mm) : p->spin.key == p->spin.rec_key;
}
// the fields an iteration does not compare: off, size, the step that writes them (-1: neither read nor written, kept)
typedef struct { uint8_t off, n; int8_t w; } spin_field_t;
#define SPF_R(r) ((uint8_t)(offsetof(i86_t, regs) + 2 * (r)))
#define SPF_S(r) ((uint8_t)(offsetof(i86_t, sregs) + 2 * (r)))
// form 3 (I186_SPIN_LOOP, asylum):  L: sti / nop / cli / mov cx,[mm] / mov dx,port / in ax,dx / mov bx,ax / call r /
//   mov cx,[mm] / and bx,cx / jmp cs:[tbl+bx], r: push ax / test bx,imm / jz q ... q: pop ax / ret. As form 2, and it
//   reads SP and SS (compared) and writes the stack below SP: the return address and AX, written again after a replay
static const spin_field_t s_spf[3][8] = {
	{ { SPF_R(AX), 2, -1 }, { SPF_R(DX), 2, -1 }, { SPF_R(BX), 2, 0 }, { SPF_R(SP), 8, -1 }, { SPF_S(ES), 2, -1 },
	  { SPF_S(SS), 2, -1 }, { SPF_FL, SPF_FL_N, 1 }, { SPF_PS, 4, 2 } },
	{ { SPF_R(AX), 2, 0 }, { SPF_R(BX), 2, 1 }, { SPF_R(SP), 8, -1 }, { SPF_S(ES), 2, -1 }, { SPF_S(SS), 2, -1 },
	  { SPF_FL, SPF_FL_N, 3 }, { SPF_PS, 4, 4 }, { 0, 0, -1 } },
	{ { SPF_R(AX), 2, 0 }, { SPF_R(BX), 2, 1 }, { SPF_R(BP), 6, -1 }, { SPF_S(ES), 2, -1 }, { SPF_FL, SPF_FL_N, 4 },
	  { SPF_PS, 4, 10 }, { 0, 0, -1 }, { 0, 0, -1 } },
};
_Static_assert(SP == BX + 1 && DI == SP + 3, "the registers' order");
// the same as byte masks over the state, 8 bytes a word (made once): the bytes compared, the bytes kept after a replay
// to step j (with whole iterations: [0])
#define SPIN_W (SPIN_SZ / 8)
_Static_assert(SPIN_SZ % 8 == 0, "the state in words");
static uint64_t s_spm_cmp[3][SPIN_W], s_spm_keep[3][34][SPIN_W];
// (I186_SPIN_LOOP at L: the bytes compared, the bytes taken from the record)
static uint64_t s_spm_lcmp[3][SPIN_W], s_spm_lwr[3][SPIN_W];
static int s_spm_made;
static void spm_set(uint64_t *m, size_t off, size_t n, int on)
{
	for (size_t i = off; i < off + n; i++) {
		const uint64_t b = (uint64_t)0xff << (8 * (i & 7));   // (little-endian words: byte i at bits 8 (i & 7))
		m[i >> 3] = on ? m[i >> 3] | b : m[i >> 3] & ~b;
	}
}
#define SPF_CX ((size_t)offsetof(i86_t, regs) + 2 * CX)
#define SPF_DX ((size_t)offsetof(i86_t, regs) + 2 * DX)
static void spm_make(void)
{
	for (int f = 0; f < 3; f++) {
		memset(s_spm_cmp[f], 0xff, sizeof(s_spm_cmp[f]));
		memset(s_spm_keep[f], 0, sizeof(s_spm_keep[f]));
		for (const spin_field_t *x = s_spf[f]; x < s_spf[f] + 8; x++) {
			spm_set(s_spm_cmp[f], x->off, x->n, 0);
			for (int j = 0; j < 34; j++)   // (j 0: whole iterations; else a partial one to step j)
				if (x->w < 0 || (j && j <= x->w))
					spm_set(s_spm_keep[f][j], x->off, x->n, 1);
		}
		// at L: not compared, the fields written up to the status read or later, and those never read; written: CX
		// (form 2: DX), IF, no_interrupt and the step fields
		memset(s_spm_lcmp[f], 0xff, sizeof(s_spm_lcmp[f]));
		memset(s_spm_lwr[f], 0, sizeof(s_spm_lwr[f]));
		spm_set(s_spm_lcmp[f], SPF_R(AX), 16, 0);
		spm_set(s_spm_lcmp[f], SPF_S(ES), 2, 0);
		spm_set(s_spm_lcmp[f], SPF_S(SS), 2, 0);
		spm_set(s_spm_lcmp[f], SPF_FL, SPF_FL_N, 0);
		spm_set(s_spm_lcmp[f], SPF_PS, 4, 0);
		spm_set(s_spm_lcmp[f], offsetof(i86_t, prev_ip), 2, 0);
		spm_set(s_spm_lcmp[f], offsetof(i86_t, IF), 1, 0);
		spm_set(s_spm_lcmp[f], offsetof(i86_t, no_interrupt), 1, 0);
		spm_set(s_spm_lcmp[f], offsetof(i86_t, seg_prefix), 1, 0);
		spm_set(s_spm_lwr[f], SPF_CX, 2, 1);
		if (f >= 1)
			spm_set(s_spm_lwr[f], SPF_DX, 2, 1);
		spm_set(s_spm_lwr[f], offsetof(i86_t, ip), 2, 1);
		spm_set(s_spm_lwr[f], offsetof(i86_t, prev_ip), 2, 1);
		spm_set(s_spm_lwr[f], offsetof(i86_t, IF), 1, 1);
		spm_set(s_spm_lwr[f], offsetof(i86_t, no_interrupt), 1, 1);
		spm_set(s_spm_lwr[f], offsetof(i86_t, seg_prefix), 1, 1);
	}
	s_spm_made = 1;
}
static inline uint64_t spm_ld(const void *p, int w)
{
	uint64_t v;
	memcpy(&v, (const uint8_t *)p + 8 * w, 8);
	return v;
}
// (the state and a record equal on the bytes of m)
static inline int spm_eq(const void *a, const void *b, const uint64_t *m)
{
	uint64_t d = 0;
	for (int w = 0; w < SPIN_W; w++)
		d |= (spm_ld(a, w) ^ spm_ld(b, w)) & m[w];
	return !d;
}
// (c from the record r, but the bytes of keep from c)
static inline void spm_blend(void *c, const void *r, const uint64_t *keep)
{
	for (int w = 0; w < SPIN_W; w++) {
		const uint64_t v = (spm_ld(r, w) & ~keep[w]) | (spm_ld(c, w) & keep[w]);
		memcpy((uint8_t *)c + 8 * w, &v, 8);
	}
}
static int spin_masked_eq(const i86_t *c, const uint8_t *st0, int form)
{
	return spm_eq(c, st0, s_spm_cmp[form - 1]);
}
// (after a replay to step j: the fields kept as they were, and with no whole iteration the ones not written yet)
static void spin_masked_apply(i86_t *c, const uint8_t *stj, int form, int j, int whole)
{
	spm_blend(c, stj, s_spm_keep[form - 1][whole ? 0 : j]);
}
#ifdef I186_PCSTAT
unsigned long long i186_spinstat[16];
#define SST(i) (i186_spinstat[i]++)
#else
#define SST(i) ((void)0)
#endif
// I186_SPIN_LOOP: at the loop head L of a recorded form 1 / 2 loop (step kL), its steps up to the status read (sti /
// nop / cli / mov cx,[mm], form 2: mov dx,port) from the record. With no interrupt pending they write only CX (DX),
// IF, no_interrupt and the step fields (ip, prev_ip, seg_prefix), as the record's last step has them while [mm] holds
// its recorded value; the registers the loop writes later and those it never touches keep theirs, the rest must be the
// record's. Returns 1 when applied (c then at the status read, or out of cycles)
static int spin_loop_head(i86_t *c, i186_t *p)
{
	const int k = p->spin.kL, n = p->spin.n;
	if (k <= 0 || k >= n || p->dma_latency != p->spin.lat[k] || c->pending_irq || !spin_pat_inputs(c, p))
		return 0;
	const int32_t *ic = p->spin.icount;
	if (c->icount - (ic[k] - ic[n - 1]) <= 0)   // (the last of those steps would not start)
		return 0;
	const int f = p->spin.pat - 1;
	if (!spm_eq(c, p->spin.st[k], s_spm_lcmp[f]))
		return 0;
	for (int w = 0; w < SPIN_W; w++) {   // (the written fields from the record's state at the status read)
		const uint64_t m = s_spm_lwr[f][w];
		if (m) {
			const uint64_t v = (spm_ld(c, w) & ~m) | (spm_ld(p->spin.st[n], w) & m);
			memcpy((uint8_t *)c + 8 * w, &v, 8);
		}
	}
	c->icount -= ic[k] - ic[n];
	p->dma_latency = p->spin.lat[n];
	SST(0);
	return 1;
}
static int spin_step(i86_t *c)
{
	i186_t *const p = P186;
	if (p->spin.rec < 0 && p->spin.pat && p->spin.n > 0 && (p->spin.opt & I186_SPIN_LOOP) && !c->seg_prefix_next &&
	    ((uint32_t)c->sregs[CS] << 16 | c->ip) == p->spin.pcL && spin_loop_head(c, p) && c->icount <= 0)
		return 1;
	const int at = !c->seg_prefix_next && ((uint32_t)c->sregs[CS] << 16 | c->ip) == p->spin.pc;
	if (p->spin.rec >= 0) {
		const int r = p->spin.rec + 1;
		if (p->spin.dirty || p->spin.gen != p->spin.rec_gen || r > 32 || !spin_inputs(p)) {
			SST(p->spin.dirty ? 1 : p->spin.gen != p->spin.rec_gen ? 2 : r > 32 ? 3 : 4);
			p->spin.rec = -1;
			p->spin.n = 0;
			return 0;
		}
		memcpy(p->spin.st[r], c, SPIN_SZ);
		p->spin.icount[r] = c->icount;
		p->spin.lat[r] = p->dma_latency;
		p->spin.rec = r;
		if (!at || p->dma_latency != p->spin.lat[0] || memcmp(c, p->spin.st[0], SPIN_SZ) ||
		    p->spin.icount[0] <= c->icount) {
			if (!at || !(p->spin.opt & I186_SPIN_RESTART))
				return 0;
			SST(5);
			goto record;   // (back at the start in another state: an iteration from this one)
		}
		SST(6);
		p->spin.n = r;   // (back where it began: the iteration recorded)
		p->spin.rec = -1;
		p->spin.good = p->spin.pc;
		p->spin.pat = (p->spin.opt & I186_SPIN_PAT) ? spin_pattern(c, p) : 0;
		p->spin.patfail = 0;
		if (p->spin.pat && !s_spm_made)
			spm_make();
		p->spin.kL = 0;   // (I186_SPIN_LOOP: the step at L)
		for (int j = 1; p->spin.pat && j < p->spin.n; j++) {
			const uint8_t *s = p->spin.st[j];
			uint16_t cs, ip;
			memcpy(&cs, s + offsetof(i86_t, sregs) + 2 * CS, 2);
			memcpy(&ip, s + offsetof(i86_t, ip), 2);
			if (!s[offsetof(i86_t, seg_prefix_next)] && ((uint32_t)cs << 16 | ip) == p->spin.pcL) {
				p->spin.kL = j;
				break;
			}
		}
	}
	if (!at)
		return 0;
	p->spin.miss = 0;
	if (p->spin.n > 0 && p->dma_latency == p->spin.lat[0]) {
		int masked = 0;
		int ok = !p->spin.dirty && p->spin.gen == p->spin.rec_gen && spin_inputs(p) && !memcmp(c, p->spin.st[0], SPIN_SZ);
		if (!ok && p->spin.pat) {
			ok = spin_pat_inputs(c, p);
			if (ok && memcmp(c, p->spin.st[0], SPIN_SZ)) {
				masked = 1;
				ok = spin_masked_eq(c, p->spin.st[0], p->spin.pat);
			}
			SST(ok ? 14 : 15);
		}
		if (ok) {
			// whole iterations while the next one still starts with cycles left, then the steps up to the first that
			// would start with none
			SST(7);
			p->spin.patfail = 0;
			const int32_t *ic = p->spin.icount;
			const int per = ic[0] - ic[p->spin.n];
			int left = c->icount;
			const int whole = (left - 1) / per;
			left -= whole * per;
			int j = 1;
			while (left - (ic[0] - ic[j]) > 0)
				j++;
			if (masked)
				spin_masked_apply(c, p->spin.st[j], p->spin.pat, j, whole);
			else
				memcpy(c, p->spin.st[j], SPIN_SZ);
			if (p->spin.pat == 3 && (whole || j > 2)) {   // (form 3's pushes, as the call (step 2) and push ax (step 3))
				const uint8_t *s2 = p->spin.st[2], *s3 = p->spin.st[3];
				uint16_t ss, sp, ip, ax;
				memcpy(&ss, s2 + offsetof(i86_t, sregs) + 2 * SS, 2);
				memcpy(&sp, s2 + SPF_R(SP), 2);
				memcpy(&ip, s2 + offsetof(i86_t, ip), 2);
				memcpy(&ax, s3 + SPF_R(AX), 2);
				wr16(c, ((uint32_t)ss << 4) + (uint16_t)(sp - 2), (uint16_t)(ip + 3));
				if (whole || j > 3)
					wr16(c, ((uint32_t)ss << 4) + (uint16_t)(sp - 4), ax);
			}
			p->dma_latency = p->spin.lat[j];
			c->icount = left - (ic[0] - ic[j]);
			return 1;
		}
		if (p->spin.pat && ++p->spin.patfail < 256)
			return 0;   // (the recorded loop kept for when its inputs come back: the interpreter runs this turn)
	}
	SST(p->spin.n == 0 ? 8 : p->spin.dirty ? 9 : p->spin.gen != p->spin.rec_gen ? 10 : !spin_inputs(p) ? 11 :
	    p->dma_latency != p->spin.lat[0] ? 12 : 13);
record:
	p->spin.pat = 0;
	p->spin.n = 0;   // (recording from here)
	p->spin.dirty = 0;
	p->spin.rec = 0;
	p->spin.rec_gen = p->spin.gen;
	p->spin.rec_key = p->spin.key;
	p->spin.rec_drq = (uint8_t)(p->dma[0].drq_state | p->dma[1].drq_state << 1);
	memcpy(p->spin.st[0], c, SPIN_SZ);
	p->spin.icount[0] = c->icount;
	p->spin.lat[0] = p->dma_latency;
	return 0;
}

#ifdef I186_PCSTAT
void i186_pcstat(uint32_t pc, int icount);   // (pc ~0: an execute call starts)
#endif
int i86_execute(i86_t *c, int n)
{
	i186_t *const p = P186;
#ifdef I186_PCSTAT
	i186_pcstat(~0u, n);
#endif
	c->icount = n;
	c->stolen = 0;
	p->spin.rec = -1;
	while (c->icount > 0) {
		if (p->spin.rec >= 0 || (((uint32_t)c->sregs[CS] << 16 | c->ip) == p->spin.pc || ((uint32_t)c->sregs[CS] << 16 | c->ip) == p->spin.pcL)) {
			if (spin_step(c))
				break;
		}
		if ((p->dma[0].drq_state | p->dma[1].drq_state) &&
		    ((p->dma[0].drq_state && (p->dma[0].control & 0x0002)) || (p->dma[1].drq_state && (p->dma[1].control & 0x0002)))) {
			// (a real 80186 has some latency after the DMA registers are written before a transfer fires)
			if (!p->dma_latency) {
				int channel = p->last_dma ? 0 : 1;
				p->last_dma = !p->last_dma;
				if (!(p->dma[1].drq_state && (p->dma[1].control & 0x0002)))
					channel = 0;
				else if (!(p->dma[0].drq_state && (p->dma[0].control & 0x0002)))
					channel = 1;
				else if ((p->dma[0].control & 0x0020) && !(p->dma[1].control & 0x0020))
					channel = 0;
				else if ((p->dma[1].control & 0x0020) && !(p->dma[0].control & 0x0020))
					channel = 1;
				c->icount--;
				i186_drq_callback(p, channel);
				continue;
			}
		}
		if (p->dma_latency > 0)
			p->dma_latency--;
		if (c->seg_prefix_next) {
			c->seg_prefix = 1;
			c->seg_prefix_next = 0;
		} else {
			c->prev_ip = c->ip;
			c->seg_prefix = 0;
			// (none of the four below set: nothing to do, one test)
			if (__builtin_expect((c->pending_irq | c->no_interrupt | c->halt | c->fire_trap) != 0, 0)) {
			if (c->pending_irq && c->no_interrupt == 0) {
				if (c->pending_irq & NMI_IRQ) {
					interrupt(c, NMI_INT_VECTOR);
					c->pending_irq &= ~NMI_IRQ;
					c->halt = 0;
				} else if (c->IF) {
					interrupt(c, -1);
					c->halt = 0;
				}
			}
			if (c->halt) {
				c->icount = 0;
				break;
			}
			if (c->no_interrupt)
				c->no_interrupt--;
			if (c->fire_trap) {
				if (c->fire_trap >= 2) {
					interrupt(c, 1);
					c->fire_trap = 0;
				} else
					c->fire_trap++;
			}
			}
		}
#ifdef I186_PCSTAT   // (testing: the board counts the cycles at each instruction's address)
		i186_pcstat((uint32_t)c->sregs[CS] << 16 | c->ip, c->icount);
#endif
		const uint8_t op = fetch(c);
		switch (op) {
		case 0x60: {   // pusha
			const uint16_t tmp = R16[SP];
			PUSH(c, R16[AX]);
			PUSH(c, R16[CX]);
			PUSH(c, R16[DX]);
			PUSH(c, R16[BX]);
			PUSH(c, tmp);
			PUSH(c, R16[BP]);
			PUSH(c, R16[SI]);
			PUSH(c, R16[DI]);
			CLK(PUSHA);
			break;
		}
		case 0x61:   // popa
			R16[DI] = POP(c);
			R16[SI] = POP(c);
			R16[BP] = POP(c);
			POP(c);
			R16[BX] = POP(c);
			R16[DX] = POP(c);
			R16[CX] = POP(c);
			R16[AX] = POP(c);
			CLK(POPA);
			break;
		case 0x62: {   // bound
			c->modrm = fetch(c);
			const int16_t low = (int16_t)GetRMWord(c);
			const int16_t high = (int16_t)GetnextRMWord(c);
			const int16_t idx = (int16_t)RegWord(c);
			if (idx < low || idx > high)
				interrupt(c, 5);
			CLK(BOUND);
			break;
		}
		case 0x68: PUSH(c, fetch_word(c)); CLK(PUSH_IMM); break;
		case 0x69: {   // imul r16, r/m16, d16
			DEF_r16w(c);
			const uint32_t tmp = fetch_word(c);
			c->dst = (uint32_t)((int32_t)((int16_t)c->src) * (int32_t)((int16_t)tmp));
			c->CarryVal = c->OverVal = (((int32_t)c->dst) >> 15 != 0) && (((int32_t)c->dst) >> 15 != -1);
			SetRegWord(c, (uint16_t)c->dst);
			CLKM(IMUL_RRI16, IMUL_RMI16);
			break;
		}
		case 0x6a: PUSH(c, (uint16_t)((int16_t)((int8_t)fetch(c)))); CLK(PUSH_IMM); break;
		case 0x6b: {   // imul r16, r/m16, d8
			DEF_r16w(c);
			const uint32_t src2 = (uint16_t)(int8_t)fetch(c);
			c->dst = (uint32_t)((int32_t)((int16_t)c->src) * (int32_t)((int16_t)src2));
			c->CarryVal = c->OverVal = (((int32_t)c->dst) >> 15 != 0) && (((int32_t)c->dst) >> 15 != -1);
			SetRegWord(c, (uint16_t)c->dst);
			CLKM(IMUL_RRI8, IMUL_RMI8);
			break;
		}
		case 0x6c: i_insb(c); break;
		case 0x6d: i_insw(c); break;
		case 0x6e: i_outsb(c); break;
		case 0x6f: i_outsw(c); break;
		case 0x8e:   // mov sreg, r/m16 (CS: #UD)
			c->modrm = fetch(c);
			c->src = GetRMWord(c);
			CLKM(MOV_SR, MOV_SM);
			switch (c->modrm & 0x38) {
			case 0x00: c->sregs[ES] = (uint16_t)c->src; break;
			case 0x10: c->sregs[SS] = (uint16_t)c->src; c->no_interrupt = 1; break;
			case 0x18: c->sregs[DS] = (uint16_t)c->src; break;
			default: interrupt(c, 6); break;
			}
			break;
		case 0xc0: {   // rotate / shift r/m8 by d8
			c->modrm = fetch(c);
			c->src = GetRMByte(c);
			c->dst = c->src;
			const uint8_t k = fetch(c) & 0x1f;
			CLKM(ROT_REG_BASE, ROT_M8_BASE);
			c->icount -= s_timing[ROT_REG_BIT] * k;
			rotshift8(c, k);
			break;
		}
		case 0xc1: {   // rotate / shift r/m16 by d8
			c->modrm = fetch(c);
			c->src = GetRMWord(c);
			c->dst = c->src;
			const uint8_t k = fetch(c) & 0x1f;
			CLKM(ROT_REG_BASE, ROT_M16_BASE);
			c->icount -= s_timing[ROT_REG_BIT] * k;
			rotshift16(c, k);
			break;
		}
		case 0xc8: {   // enter
			uint16_t nb = fetch(c);
			nb |= (uint16_t)(fetch(c) << 8);
			const uint32_t level = fetch(c);
			CLK(!level ? ENTER0 : (level == 1) ? ENTER1 : ENTER_BASE);
			if (level > 1)
				c->icount -= (int)level * s_timing[ENTER_COUNT];
			PUSH(c, R16[BP]);
			R16[BP] = R16[SP];
			R16[SP] -= nb;
			for (uint32_t i = 1; i < level; i++)
				PUSH(c, GetMemW(c, SS, (uint16_t)(R16[BP] - i * 2)));
			if (level)
				PUSH(c, R16[BP]);
			break;
		}
		case 0xc9:   // leave
			R16[SP] = R16[BP];
			R16[BP] = POP(c);
			CLK(LEAVE);
			break;
		case 0xd2: {   // rotate / shift r/m8 by cl (count & 0x1f)
			c->modrm = fetch(c);
			c->src = GetRMByte(c);
			c->dst = c->src;
			const uint8_t k = R8[CL] & 0x1f;
			CLKM(ROT_REG_BASE, ROT_M16_BASE);
			c->icount -= s_timing[ROT_REG_BIT] * k;
			rotshift8(c, k);
			break;
		}
		case 0xd3: {   // rotate / shift r/m16 by cl
			c->modrm = fetch(c);
			c->src = GetRMWord(c);
			c->dst = c->src;
			const uint8_t k = R8[CL] & 0x1f;
			CLKM(ROT_REG_BASE, ROT_M16_BASE);
			c->icount -= s_timing[ROT_REG_BIT] * k;
			rotshift16(c, k);
			break;
		}
		case 0xd8: case 0xd9: case 0xda: case 0xdb: case 0xdc: case 0xdd: case 0xde: case 0xdf:   // esc
			if (p->reloc & 0x8000) {
				c->ip = c->prev_ip;
				interrupt(c, 7);
				break;
			}
			c->modrm = fetch(c);
			GetRMByte(c);
			CLK(NOP);
			if (c->modrm == 0xe0 && op == 0xdf)
				R16[AX] = 0xffff;   // (no FPU: the 80187's FSTSW AX)
			break;
		case 0xe6: port_wr8_al(c, fetch(c)); CLK(OUT_IMM8); break;
		case 0xee: port_wr8_al(c, R16[DX]); CLK(OUT_DX8); break;
		case 0xf2: case 0xf3: {
			int pass = 0;
			const uint8_t next = repx_op(c);
			uint16_t k = R16[CX];
			switch (next) {
			case 0x6c: CLK(OVERRIDE); if (k) do { i_insb(c); k--; } while (k > 0 && c->icount > 0); break;
			case 0x6d: CLK(OVERRIDE); if (k) do { i_insw(c); k--; } while (k > 0 && c->icount > 0); break;
			case 0x6e: CLK(OVERRIDE); if (k) do { i_outsb(c); k--; } while (k > 0 && c->icount > 0); break;
			case 0x6f: CLK(OVERRIDE); if (k) do { i_outsw(c); k--; } while (k > 0 && c->icount > 0); break;
			default:   // (decrement IP and pass on)
				c->ip = (uint16_t)(c->ip - (1 + (c->seg_prefix_next ? 1 : 0)));
				pass = 1;
				break;
			}
			if (!pass) {
				R16[CX] = k;
				c->seg_prefix = 0;
				c->seg_prefix_next = 0;
				if (k)
					c->ip = c->prev_ip;
				break;
			}
			goto common;   // (one call of common_op: it is inlined)
		}
		default:
		common:
			if (!common_op(c, op)) {
				c->icount -= 10;   // (UD fault timing?)
				interrupt(c, 6);   // (the 80186 has #UD)
			}
			break;
		}
	}
	const int ran = n - c->stolen - c->icount;
	c->total += ran;
	return ran;
}
#else
int i86_execute(i86_t *c, int n)
{
	c->icount = n;
	c->stolen = 0;
	while (c->icount > 0) {
		if (c->seg_prefix_next) {
			c->seg_prefix = 1;
			c->seg_prefix_next = 0;
		} else {
			c->prev_ip = c->ip;
			c->seg_prefix = 0;
			if (c->pending_irq && c->no_interrupt == 0) {
				if (c->pending_irq & NMI_IRQ) {
					interrupt(c, NMI_INT_VECTOR);
					c->pending_irq &= ~NMI_IRQ;
					c->halt = 0;
				} else if (c->IF) {
					interrupt(c, -1);
					c->halt = 0;
				}
			}
			if (c->halt) {
				c->icount = 0;
				break;
			}
			if (c->fire_trap) {
				if (c->fire_trap >= 2 && c->no_interrupt == 0) {
					c->fire_trap = 0;
					interrupt(c, 1);
				} else
					c->fire_trap++;
			}
			if (c->no_interrupt)
				c->no_interrupt--;
		}
		const uint8_t op = fetch(c);
		switch (op) {
		case 0x0f:   // pop cs
			c->sregs[CS] = POP(c);
			CLK(POP_SEG);
			break;
		case 0xd2: case 0xd3: {   // rotate / shift by cl
			uint8_t n8;
			c->modrm = fetch(c);
			if (op == 0xd2) {
				c->src = GetRMByte(c);
				c->dst = c->src;
				n8 = R8[CL];
				CLKM(ROT_REG_BASE, ROT_M8_BASE);
			} else {
				c->src = GetRMWord(c);
				c->dst = c->src;
				n8 = R8[CL];
				CLKM(ROT_REG_BASE, ROT_M16_BASE);
			}
			c->icount -= s_timing[ROT_REG_BIT] * n8;
			if (n8) {
				if (op == 0xd2) {
					switch (c->modrm & 0x38) {
					case 0x00: do { ROL_BYTE(c); n8--; } while (n8 > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
					case 0x08: do { ROR_BYTE(c); n8--; } while (n8 > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
					case 0x10: do { ROLC_BYTE(c); n8--; } while (n8 > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
					case 0x18: do { RORC_BYTE(c); n8--; } while (n8 > 0); PutbackRMByte(c, (uint8_t)c->dst); break;
					case 0x30:
					case 0x20: SHL_BYTE(c, n8); break;
					case 0x28: SHR_BYTE(c, n8); break;
					case 0x38: SHRA_BYTE(c, n8); break;
					}
				} else {
					switch (c->modrm & 0x38) {
					case 0x00: do { ROL_WORD(c); n8--; } while (n8 > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
					case 0x08: do { ROR_WORD(c); n8--; } while (n8 > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
					case 0x10: do { ROLC_WORD(c); n8--; } while (n8 > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
					case 0x18: do { RORC_WORD(c); n8--; } while (n8 > 0); PutbackRMWord(c, (uint16_t)c->dst); break;
					case 0x30:
					case 0x20: SHL_WORD(c, n8); break;
					case 0x28: SHR_WORD(c, n8); break;
					case 0x38: SHRA_WORD(c, n8); break;
					}
				}
			}
			break;
		}
		case 0xd8: case 0xd9: case 0xda: case 0xdb: case 0xdc: case 0xdd: case 0xde: case 0xdf:   // esc
			c->modrm = fetch(c);
			if (c->modrm < 0xc0)
				get_ea(c);
			CLK(NOP);
			break;
		default:
			if (!common_op(c, op))
				c->icount -= 10;
			break;
		}
	}
	const int ran = n - c->stolen - c->icount;
	c->total += ran;
	return ran;
}
#endif

void i86_abort(i86_t *c)
{
	c->stolen += c->icount;
	c->icount = 0;
}

#ifndef I86_186
// (the cheats' access to this CPU's program space: cheat_cpu.h; the 80186 build is only a sound CPU here)
static uint8_t cheat_rd(void *c, uint32_t a) { return rd8((i86_t *)c, a); }
static void cheat_wr(void *c, uint32_t a, uint8_t v) { wr8((i86_t *)c, a, v); }
#endif

void i86_init(i86_t *c)
{
	if (!s_tables)
		make_tables();
	memset(c, 0, sizeof(*c));
#ifndef I86_186
	rbx_cheat_offer("i86", cheat_rd, cheat_wr, c, 0, 1);
#endif
	c->test_state = 1;
}

void i86_reset(i86_t *c)
{
	c->ZeroVal = 1;
	c->ParityVal = 1;
	c->sregs[ES] = 0;
	c->sregs[CS] = 0xffff;
	c->sregs[SS] = 0;
	c->sregs[DS] = 0;
	c->ip = 0;
	c->prev_ip = 0;
	c->SignVal = 0;
	c->AuxVal = c->OverVal = c->CarryVal = 0;
	c->TF = c->IF = c->DF = 0;
	c->IOPL = 3;
	c->NT = 1;
	c->MF = 1;
	c->int_vector = 0;
	c->pending_irq &= INT_IRQ;
	c->no_interrupt = 0;
	c->fire_trap = 0;
	c->prefix_seg = 0;
	c->seg_prefix = c->seg_prefix_next = 0;
	c->ea = 0;
	c->eo = 0;
	c->modrm = 0;
	c->dst = c->src = 0;
	c->halt = 0;
	c->lock = 0;
}

void i86_set_nmi(i86_t *c, int state)
{
	// (an NMI edge at the very moment the reset is let go is not taken)
	if (!c->nmi_state && state && c->total)
		c->pending_irq |= NMI_IRQ;
	c->nmi_state = (uint32_t)state;
}

void i86_set_irq(i86_t *c, int state)
{
	if (state)
		c->pending_irq |= INT_IRQ;
	else
		c->pending_irq &= ~INT_IRQ;
}

void i86_set_test(i86_t *c, int state) { c->test_state = (uint8_t)state; }
