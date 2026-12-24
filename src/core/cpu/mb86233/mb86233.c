/*  Fujitsu MB86233 / MB86234 (Sega's TGP) interpreter. Ported from MAME src/devices/cpu/mb86233/mb86233.cpp
    (BSD-3-Clause, copyright-holders: Olivier Galibert): floating point mode only, no interrupts, as there. In the event
    of two writes to one register in an instruction, transfers take precedence over integer operations and floating point
    operations over transfers.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "mb86233.h"
#include "../../rbx.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

mb86233_state mb86233;
mb86233_board mb86233_io;
#define C mb86233

enum {
	F_ZRC = 0x00000001, F_ZRD = 0x00000002, F_SGD = 0x00000008, F_CPD = 0x00000020, F_OVD = 0x00000080,
	F_DVZD = 0x00000800, F_ZX0 = 0x08000000, F_ZX1 = 0x10000000, F_ZX2 = 0x20000000, F_ZC0 = 0x40000000
};
#define F_ZC1 0x80000000u

static void unk(const char *fmt, ...)
{
	static int s_n;
	if (s_n++ < 20)
		rbx_log("mb86233: %x: %s", C.ppc, fmt);
}
static inline float u2f(uint32_t v) { float f; memcpy(&f, &v, 4); return f; }
static inline uint32_t f2u(float f) { uint32_t v; memcpy(&v, &f, 4); return v; }
// (x86's conversion of a value out of range, which MAME gives: ARM's saturates)
static inline int32_t ftoi(float f) { return f >= -2147483648.0f && f < 2147483648.0f ? (int32_t)f : INT32_MIN; }
static inline uint32_t prog_r(uint32_t a) { return C.program[a & 0xfff]; }
static inline uint32_t data_r(uint32_t a) { return a < 0x400 && (a & 0x300) != 0x100 ? C.data[a] : 0; }
static inline void data_w(uint32_t a, uint32_t v)
{
	if (a < 0x400 && (a & 0x300) != 0x100)
		C.data[a] = v;
}

void mb86233_reset(void)
{
	memset(&C, 0, offsetof(mb86233_state, data));
	C.st = F_ZRC | F_ZRD | F_ZX0 | F_ZX1 | F_ZX2 | F_ZC0 | F_ZC1;
	C.r = C.rpc = C.c0 = C.c1 = 1;
	C.vsmr = 7;
	C.m = 1;
	C.stall = 0;
}

static inline uint32_t set_exp(uint32_t val, uint32_t exp)
{
	return (val & 0x807fffff) | ((exp & 0xff) << 23);
}

static inline uint32_t set_mant(uint32_t val, uint32_t mant)
{
	return (val & 0x7f800000) | ((mant & 0x00800000) << 8) | (mant & 0x007fffff);
}

static inline uint32_t get_exp(uint32_t val)
{
	return (val >> 23) & 0xff;
}

static inline uint32_t get_mant(uint32_t val)
{
	return val & 0x80000000 ? val | 0x7f800000 : val & 0x807fffff;
}

static inline void pcs_push(void)
{
	for(unsigned int i=3; i; i--)
		C.pcs[i] = C.pcs[i-1];
	C.pcs[0] = C.pc;
}

static inline void pcs_pop(void)
{
	C.pc = C.pcs[0];
	for(unsigned int i=0; i != 3; i++)
		C.pcs[i] = C.pcs[i+1];
}

static inline void stset_set_sz_int(uint32_t val)
{
	C.alu_stset = val ? (val & 0x80000000 ? F_SGD : 0) : F_ZRD;
}

static inline void stset_set_sz_fp(uint32_t val)
{
	C.alu_stset = (val & 0x7fffffff) ? (val & 0x80000000 ? F_SGD : 0) : F_ZRD;
}

static inline void alu_pre(uint32_t alu)
{
	switch(alu) {
	case 0x00: break; // no alu

	case 0x01: {
		// andd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d & C.a;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x02: {
		// orad
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d | C.a;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x03: {
		// eord
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d ^ C.a;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x04: {
		// notd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = ~C.d;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x05: {
		// fcpd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		uint32_t r = f2u(u2f(C.d) - u2f(C.a));
		stset_set_sz_fp(r);
		break;
	}

	case 0x06: {
		// fadd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.d) + u2f(C.a));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x07: {
		// fsbd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.d) - u2f(C.a));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x08: {
		// fml
		C.alu_stmask = 0;
		C.alu_r1 = f2u(u2f(C.a) * u2f(C.b));
		C.alu_stset = 0;
		break;
	}

	case 0x09: {
		// fmsd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.d) + u2f(C.p));
		C.alu_r2 = f2u(u2f(C.a) * u2f(C.b));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x0a: {
		// fmrd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.d) - u2f(C.p));
		C.alu_r2 = f2u(u2f(C.a) * u2f(C.b));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x0b: {
		// fabd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d & 0x7fffffff;
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x0c: {
		// fsmd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.d) + u2f(C.p));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x0d: {
		// fspd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.p;
		C.alu_r2 = f2u(u2f(C.a) * u2f(C.b));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x0e: {
		// cxfd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u((float)(int32_t)C.d);
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x0f: {
		// cfxd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		switch((C.m >> 1) & 3) {
		case 0: C.alu_r1 = (uint32_t)ftoi(roundf(u2f(C.d))); break;
		case 1: C.alu_r1 = (uint32_t)ftoi(ceilf(u2f(C.d))); break;
		case 2: C.alu_r1 = (uint32_t)ftoi(floorf(u2f(C.d))); break;
		case 3: C.alu_r1 = (uint32_t)ftoi(u2f(C.d)); break;
		}
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x10: {
		// fdvd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.d) / u2f(C.a));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x11: {
		// fned
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d ? C.d ^ 0x80000000 : 0;
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x13: {
		// d = b + a
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.b) + u2f(C.a));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x14: {
		// d = b - a
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = f2u(u2f(C.b) - u2f(C.a));
		stset_set_sz_fp(C.alu_r1);
		break;
	}

	case 0x16: {
		// lsrd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d >> C.sft;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x17: {
		// lsld
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d << C.sft;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x18: {
		// asrd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = (int32_t)C.d >> C.sft;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x19: {
		// asld
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = (int32_t)C.d << C.sft;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x1a: {
		// addd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d + C.a;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	case 0x1b: {
		// subd
		C.alu_stmask = F_ZRD|F_SGD|F_CPD|F_OVD|F_DVZD;
		C.alu_r1 = C.d - C.a;
		stset_set_sz_int(C.alu_r1);
		break;
	}

	default:
		unk("unhandled alu pre %02x\n", alu);
		break;
	}
}

static inline void alu_update_st(void)
{
	C.st = (C.st & ~C.alu_stmask) | C.alu_stset;
}

static inline void alu_post_1(uint32_t alu)
{
	// integer alu post ops
	switch(alu) {
	case 0x01: case 0x02: case 0x03: case 0x04:
	case 0x0e: case 0x0f: case 0x16: case 0x17:
	case 0x18: case 0x19: case 0x1a: case 0x1b:
		// d update
		C.d = C.alu_r1;
		alu_update_st();
		break;

	default:
		break;
	}
}

static inline void alu_post_2(uint32_t alu)
{
	// floating point alu post ops
	// assume each one takes 2 cycles
	switch (alu) {
	case 0x05:
		// flags only
		alu_update_st();
		C.icount--;
		break;

	case 0x06: case 0x07: case 0x0b: case 0x0c:
	case 0x10: case 0x11: case 0x13: case 0x14:
		// d update
		C.d = C.alu_r1;
		alu_update_st();
		C.icount--;
		break;

	case 0x08:
		// p update
		C.p = C.alu_r1;
		C.icount--;
		break;

	case 0x09: case 0x0a: case 0x0d:
		// d, p update
		C.d = C.alu_r1;
		C.p = C.alu_r2;
		alu_update_st();
		C.icount--;
		break;

	default:
		break;
	}
}

static inline uint16_t ea_pre_0(uint32_t r)
{
	switch(r & 0x180) {
	case 0x000: return r & 0x7f;
	case 0x080: case 0x100: return (r & 0x7f) + C.b0 + C.x0;
	case 0x180: {
		switch(r & 0x60) {
		case 0x00: return C.b0 + C.x0;
		case 0x20: return C.x0;
		case 0x40: return C.b0 + (C.x0 & C.vsmr);
		case 0x60: return C.x0 & C.vsmr;
		}
	}
	}
	return 0;
}

static inline void ea_post_0(uint32_t r)
{
	if(!(r & 0x100))
		return;
	if(!(r & 0x080))
		C.x0 += C.i0;
	else
		C.x0 += (uint32_t)((int32_t)(r << 27) >> 27);
}

static inline uint16_t ea_pre_1(uint32_t r)
{
	switch(r & 0x180) {
	case 0x000: return r & 0x7f;
	case 0x080: case 0x100: return (r & 0x7f) + C.b1 + C.x1;
	case 0x180: {
		switch(r & 0x60) {
		case 0x00: return C.b1 + C.x1;
		case 0x20: return C.x1;
		case 0x40: return C.b1 + (C.x1 & C.vsmr);
		case 0x60: return C.x1 & C.vsmr;
		}
	}
	}
	return 0;
}

static inline void ea_post_1(uint32_t r)
{
	if(!(r & 0x100))
		return;
	if(!(r & 0x080))
		C.x1 += C.i1;
	else
		C.x1 += (uint32_t)((int32_t)(r << 27) >> 27);
}

static inline uint32_t read_reg(uint32_t r)
{
	r &= 0x3f;
	if(r >= 0x20 && r < 0x30)
		return mb86233_io.rf_r(r & 0x1f);
	switch(r) {
	case 0x00: return C.b0;
	case 0x01: return C.b1;
	case 0x02: return C.x0;
	case 0x03: return C.x1;

	case 0x0c: return C.c0;
	case 0x0d: return C.c1;

	case 0x10: return C.a;
	case 0x11: return get_exp(C.a);
	case 0x12: return get_mant(C.a);
	case 0x13: return C.b;
	case 0x14: return get_exp(C.b);
	case 0x15: return get_mant(C.b);
	case 0x19: return C.d;
		/* c */
	case 0x1a: return get_exp(C.d);
	case 0x1b: return get_mant(C.d);
	case 0x1c: return C.p;
	case 0x1d: return get_exp(C.p);
	case 0x1e: return get_mant(C.p);
	case 0x1f: return C.sft;

	case 0x34: return C.rpc;

	default:
		unk("unimplemented read_reg(%02x) (%x)\n", r, C.ppc);
		return 0;
	}
}

static inline void write_reg(uint32_t r, uint32_t v)
{
	r &= 0x3f;
	if(r >= 0x20 && r < 0x30) {
		mb86233_io.rf_w(r & 0x1f, v);
		return;
	}
	switch(r) {
	case 0x00: C.b0 = v; break;
	case 0x01: C.b1 = v; break;
	case 0x02: C.x0 = v; break;
	case 0x03: C.x1 = v; break;

	case 0x05: C.i0 = v; break;
	case 0x06: C.i1 = v; break;

	case 0x08: C.sp = v; break;

	case 0x0a: C.vsm = v & 7; C.vsmr = (8 << C.vsm) - 1; break;

	case 0x0c:
		C.c0 = v;
		if(C.c0 == 1)
			C.st |= F_ZC0;
		else
			C.st &= ~F_ZC0;
		break;

	case 0x0d:
		C.c1 = v;
		if(C.c1 == 1)
			C.st |= F_ZC1;
		else
			C.st &= ~F_ZC1;
		break;

	case 0x0f: break;

	case 0x10: C.a = v; break;
	case 0x11: C.a = set_exp(C.a, v); break;
	case 0x12: C.a = set_mant(C.a, v); break;
	case 0x13: C.b = v; break;
	case 0x14: C.b = set_exp(C.b, v); break;
	case 0x15: C.b = set_mant(C.b, v); break;
		/* c */
	case 0x19: C.d = v; break;
	case 0x1a: C.d = set_exp(C.d, v); break;
	case 0x1b: C.d = set_mant(C.d, v); break;
	case 0x1c: C.p = v; break;
	case 0x1d: C.p = set_exp(C.p, v); break;
	case 0x1e: C.p = set_mant(C.p, v); break;
	case 0x1f: C.sft = v; break;

	case 0x34: C.rpc = v; break;
	case 0x3c: C.mask = v; break;

	default:
		unk("unimplemented write_reg(%02x, %08x) (%x)\n", r, v, C.ppc);
		break;
	}
}

static inline void write_mem_internal_1(uint32_t r, uint32_t v, int bank)
{
	uint16_t ea = ea_pre_1(r);
	if(bank)
		ea += 0x200;
	data_w(ea, v);
	ea_post_1(r);
}

static inline void write_mem_io_1(uint32_t r, uint32_t v)
{
	uint16_t ea = ea_pre_1(r);
	mb86233_io.io_w(ea, v);
	ea_post_1(r);
}

#if defined(__arm__)
#include "mb86233_jit.h"
void mb86233_program_changed(void) { s_tj_dirty = 1; }
void mb86233_exit(void) { tj_exit(); }
#else
static inline int tj_run(void) { return 0; }
void mb86233_program_changed(void) {}
void mb86233_exit(void) {}
#endif

int mb86233_run(int cycles)
{
	C.icount = C.given = cycles;
	while(C.icount > 0) {
		if (tj_run())
			continue;
		C.ppc = C.pc;
		uint32_t opcode = prog_r(C.pc++);

		switch((opcode >> 26) & 0x3f) {
		case 0x00: {
			// lab
			uint32_t r1 = opcode & 0x1ff;
			uint32_t r2 = (opcode >> 9) & 0x1ff;
			uint32_t alu = (opcode >> 21) & 0x1f;
			uint32_t op = (opcode >> 18) & 0x7;

			alu_pre(alu);

			switch(op) {
			case 0: case 1: {
				// lab mem, mem (e)

				uint32_t ea1 = ea_pre_0(r1);
				uint32_t v1 = data_r(ea1);
				if(C.stall) goto do_stall;

				uint32_t ea2 = ea_pre_1(r2);
				uint32_t v2 = mb86233_io.io_r(ea2);
				if(C.stall) goto do_stall;

				ea_post_0(r1);
				ea_post_1(r2);

				C.a = v1;
				C.b = v2;
				break;
			}

			case 3: {
				// lab mem, mem + 0x200

				uint32_t ea1 = ea_pre_0(r1);
				uint32_t v1 = data_r(ea1);
				if(C.stall) goto do_stall;

				uint32_t ea2 = ea_pre_1(r2) + 0x200;
				uint32_t v2 = data_r(ea2);
				if(C.stall) goto do_stall;

				ea_post_0(r1);
				ea_post_1(r2);

				C.a = v1;
				C.b = v2;
				break;
			}

			case 4: {
				// lab mem + 0x200, mem

				uint32_t ea1 = ea_pre_0(r1) + 0x200;
				uint32_t v1 = data_r(ea1);
				if(C.stall) goto do_stall;

				uint32_t ea2 = ea_pre_1(r2);
				uint32_t v2 = data_r(ea2);
				if(C.stall) goto do_stall;

				ea_post_0(r1);
				ea_post_1(r2);

				C.a = v1;
				C.b = v2;
				break;
			}

			default:
				unk("unhandled lab subop %x\n", op);
								break;

			}

			alu_post_1(alu);
			alu_post_2(alu);
			break;
		}


		case 0x07: {
			// ld / mov
			uint32_t r1 = opcode & 0x1ff;
			uint32_t r2 = (opcode >> 9) & 0x1ff;
			uint32_t alu = (opcode >> 21) & 0x1f;
			uint32_t op = (opcode >> 18) & 0x7;

			alu_pre(alu);

			switch(op) {
			case 0: {
				// mov mem, mem (e)
				uint32_t ea = ea_pre_0(r1);
				uint32_t v = data_r(ea);
				if(C.stall) goto do_stall;
				ea_post_0(r1);
				alu_post_1(alu);
				write_mem_io_1(r2, v);
				break;
			}

			case 1: {
				// mov mem, mem (e)
				uint32_t ea = ea_pre_0(r1);
				uint32_t v = data_r(ea);
				if(C.stall) goto do_stall;
				ea_post_0(r1);
				alu_post_1(alu);
				write_mem_io_1(r2, v);
				break;
			}

			case 2: {
				// mov mem (e), mem
				uint32_t ea = ea_pre_0(r1);
				uint32_t v = mb86233_io.io_r(ea);
				if(C.stall) goto do_stall;
				ea_post_0(r1);
				alu_post_1(alu);
				write_mem_internal_1(r2, v, 0);
				break;
			}

			case 3: {
				// mov mem, mem + 0x200
				uint32_t ea = ea_pre_0(r1);
				uint32_t v = data_r(ea);
				if(C.stall) goto do_stall;
				ea_post_0(r1);
				alu_post_1(alu);
				write_mem_internal_1(r2, v, 1);
				break;
			}

			case 4: {
				// mov mem + 0x200, mem
				uint32_t ea = ea_pre_0(r1) + 0x200;
				uint32_t v = data_r(ea);
				if(C.stall) goto do_stall;
				ea_post_0(r1);
				alu_post_1(alu);
				write_mem_internal_1(r2, v, 0);
				break;
			}

			case 5: {
				// mov mem (o), mem
				uint32_t ea = ea_pre_0(r1);
				uint32_t v = prog_r(ea);
				if(C.stall) goto do_stall;
				ea_post_0(r1);
				alu_post_1(alu);
				write_mem_internal_1(r2, v, 0);
				break;
			}

			case 7: {
				switch(r2 >> 6) {
				case 0: {
					// mov reg, mem
					uint32_t v = read_reg(r2);
					if(C.stall) goto do_stall;
					alu_post_1(alu);
					write_mem_internal_1(r1, v, 0);
					break;
				}

				case 1: {
					// mov reg, mem (e)
					uint32_t v = read_reg(r2);
					if(C.stall) goto do_stall;
					alu_post_1(alu);
					write_mem_io_1(r1, v);
					break;
				}

				case 2: {
					// mov mem + 0x200, reg
					uint32_t ea = ea_pre_1(r1) + 0x200;
					uint32_t v = data_r(ea);
					if(C.stall) goto do_stall;
					ea_post_1(r1);
					alu_post_1(alu);
					write_reg(r2, v);
					break;
				}

				case 3: {
					// mov mem, reg
					uint32_t ea = ea_pre_1(r1);
					uint32_t v = data_r(ea);
					if(C.stall) goto do_stall;
					ea_post_1(r1);
					alu_post_1(alu);
					write_reg(r2, v);
					break;
				}

				case 4: {
					// mov mem (e), reg
					uint32_t ea = ea_pre_1(r1);
					uint32_t v = mb86233_io.io_r(ea);
					if(C.stall) goto do_stall;
					ea_post_1(r1);
					alu_post_1(alu);
					write_reg(r2, v);
					break;
				}

				case 5: {
					// mov mem (o), reg
					uint32_t ea = ea_pre_0(r1);
					uint32_t v = prog_r(ea);
					if(C.stall) goto do_stall;
					ea_post_0(r1);
					alu_post_1(alu);
					write_reg(r2, v);
					break;
				}

				case 6: {
					// mov reg, reg
					uint32_t v = read_reg(r1);
					if(C.stall) goto do_stall;
					alu_post_1(alu);
					write_reg(r2, v);
					break;
				}

				default:
					alu_post_1(alu);
					unk("unhandled ld/mov subop 7/%x (%x)\n", r2 >> 6, C.ppc);
					break;
				}
				break;
			}

			default:
				alu_post_1(alu);
				unk("unhandled ld/mov subop %x (%x)\n", op, C.ppc);
				break;
			}

			// For floating point ops, registers are updated after transfer
			alu_post_2(alu);
			break;
		}

		case 0x0d: {
			// stm/clm
			uint32_t sub2 = (opcode >> 17) & 7;

			// Theorically has restricted alu too

			switch(sub2) {
			case 5:
				// stmh
				// bit 0 = floating point
				// bit 1-2 = rounding mode
				C.m = opcode;
				break;

			default:
				unk("unimplemented opcode 0d/%x (%x)\n", sub2, C.ppc);
				break;
			}
			break;
		}

		case 0x0e: {
			// lipl / lia / lib / lid
			switch((opcode >> 24) & 0x3) {
			case 0:
				C.p = (C.p & 0xff000000) | (opcode & 0xffffff);
				break;
			case 1:
				C.a = (uint32_t)((int32_t)(opcode << 8) >> 8);
				break;
			case 2:
				C.b = (uint32_t)((int32_t)(opcode << 8) >> 8);
				break;
			case 3:
				C.d = (uint32_t)((int32_t)(opcode << 8) >> 8);
				break;
			}
			break;
		}

		case 0x0f: {
			// rep/clr0/clr1/set
			uint32_t alu = (opcode >> 20) & 0x1f;
			uint32_t sub2 = (opcode >> 17) & 7;

			alu_pre(alu);

			switch(sub2) {
			case 0:
				// clr0
				if(opcode & 0x0004) C.a = 0;
				if(opcode & 0x0008) C.b = 0;
				if(opcode & 0x0010) C.d = 0;
				break;

			case 1:
				// clr1 - flags mapping unknown
				break;

			case 2: {
				// rep
				uint8_t r = opcode & 0x8000 ? read_reg(opcode) : opcode;
				if(C.stall) goto do_stall;
				C.r = r;
				goto rep_start;
			}

			case 3:
				// set - flags mapping unknown
				// 0800 = enable interrupt flag
				break;

			default:
				unk("unimplemented opcode 0f/%x (%x)\n", sub2, C.ppc);
				break;
			}

			alu_post_1(alu);
			break;
		}

		case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16: case 0x17:
		case 0x18: case 0x19: case 0x1a: case 0x1b: case 0x1c: case 0x1d: case 0x1e: case 0x1f: {
			// ldi
			write_reg(opcode >> 24, (uint32_t)((int32_t)(opcode << 8) >> 8));
			break;
		}

		case 0x2f: case 0x3f: {
			// Conditional branch of every kind
			uint32_t cond = ( opcode >> 20 ) & 0x1f;
			uint32_t subtype = ( opcode >> 17 ) & 7;
			uint32_t data = opcode & 0xffff;
			int invert = (opcode & 0x40000000) != 0;

			int cond_passed = 0;

			switch(cond) {
			case 0x00: // zrd - d zero
				cond_passed = C.st & F_ZRD;
				break;

			case 0x01: // ged - d >= 0
				cond_passed = !(C.st & F_SGD);
				break;

			case 0x02: // led - d <= 0
				cond_passed = C.st & (F_ZRD | F_SGD);
				break;

			case 0x0a: // gpio0
				cond_passed = C.gpio0;
				break;

			case 0x0b: // gpio1
				cond_passed = C.gpio1;
				break;

			case 0x0c: // gpio2
				cond_passed = C.gpio2;
				break;

			case 0x10: // zc0 - c0 == 1
				cond_passed = !(C.st & F_ZC0);
				break;

			case 0x11: // zc1 - c1 == 1
				cond_passed = !(C.st & F_ZC1);
				break;

			case 0x12: // gpio3
				cond_passed = C.gpio3;
				break;

			case 0x16: // alw - always
				cond_passed = 1;
				break;

			default:
				unk("unimplemented condition %x (%x)\n", cond, C.ppc);
				break;
			}
			if(invert)
				cond_passed = !cond_passed;

			if(cond_passed) {
				switch(subtype) {
				case 0: // brif #adr
					C.pc = data;
					break;

				case 1: // brul
					if(opcode & 0x4000) {
						// brul reg
						uint32_t v = read_reg(opcode);
						if(C.stall) goto do_stall;
						C.pc = v;
					} else {
						// brul adr
						uint32_t ea = ea_pre_0(opcode);
						uint32_t v = data_r(ea);
						if(C.stall) goto do_stall;
						ea_post_0(opcode);
						C.pc = v;
					}
					break;

				case 2: // bsif #adr
					pcs_push();
					C.pc = data;
					break;

				case 3: // bsul
					if(opcode & 0x4000) {
						// bsul reg
						uint32_t v = read_reg(opcode);
						if(C.stall) goto do_stall;
						pcs_push();
						C.pc = v;
					} else {
						// bsul adr
						uint32_t ea = ea_pre_0(opcode);
						uint32_t v = data_r(ea);
						if(C.stall) goto do_stall;
						ea_post_0(opcode);
						pcs_push();
						C.pc = v;
					}
					break;

				case 5: // rtif #adr
					pcs_pop();
					break;

				case 6: { // ldif adr, rn
					uint32_t ea = ea_pre_0(opcode);
					uint32_t v = data_r(ea);
					if(C.stall) goto do_stall;
					ea_post_0(opcode);
					write_reg(opcode >> 9, v);
					break;
				}

				default:
					unk("unimplemented branch subtype %x (%x)\n", subtype, C.ppc);
					break;
				}
			}

			if(subtype < 2)
				switch(cond) {
				case 0x10:
					if(C.c0 != 1) {
						C.c0 --;
						if(C.c0 == 1)
							C.st |= F_ZC0;
					}
					break;

				case 0x11:
					if(C.c1 != 1) {
						C.c1 --;
						if(C.c1 == 1)
							C.st |= F_ZC1;
					}
				break;
				}

			break;
		}

		default:
			unk("unimplemented opcode type %02x (%x)\n", (opcode >> 26) & 0x3f, C.ppc);
			break;
		}

		if(C.r != 1) {
			C.pc = C.ppc;
			C.r --;
		}

	rep_start:
		if(0) {
		do_stall:
			C.pc = C.ppc;
			C.stall = 0;
			mb86233_end_slice();
			break;
		}
		C.icount--;
	}
	const int used = C.given - C.icount;
	C.icount = C.given = 0;
	return used;
}
