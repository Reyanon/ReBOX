/*  The MB86233 / MB86234's program as ARM code (a part of mb86233.c, not a header of its own). Written for ReBOX.
    The same results as the interpreter's at every instruction: each one counts its cycles and may be the slice's last.
    - a, b, d, p live in s16-s19, x0, x1, b0, b1 in r6-r9, the cycles left in r5; r4 the state, r10 the block table,
      r11 the data RAM. s20, s21 hold an operation's results until the transfer beside it is done
    - the flags of an operation are left in d until something needs them (st in memory is brought up to date then)
    - a block goes on through a branch not taken; blocks jump to each other through the table (s_slot, by pc; its second
      half: the instruction at pc repeated by a rep). An entry without code leads back to mb86233_run, which translates
      it, or runs the instruction itself when the translator does not know it
    - the program is RAM of the main CPU's: any write to it drops all the code (mb86233_program_changed)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../armjit.h"

#define TJ_CODE (2048 * 1024)   // (Virtua Fighter 2 uses about 1 MB of it)
#define TJ_STAGE 6144            // words of a block at most
#define TJ_MAXINS 40
#define TJ_MAXSTUB 128
static aj_code s_tj;
static uint32_t *s_tj_w;         // the staging buffer
static void **s_slot;            // [0x2000]
static uint8_t *s_noj;           // [0x2000] 1: the interpreter's
static void *s_tj_exit;          // r0 = the pc: back to mb86233_run
static void (*s_tj_enter)(void *code, mb86233_state *st, void **slot, uint32_t *data);
static int32_t s_tj_stalled;
static int s_tj_dirty = 1, s_tj_off = -1;

enum { SA = 16, SB, SD, SP_, ST1, ST2 };
enum { RC = 4, RI, RX0, RX1, RB0, RB1, RS, RD_ };
#define OFF(f) ((int)offsetof(mb86233_state, f))
#define FL_NONE 0
#define FL_FP 1    // st's flags are those of the float in d
#define FL_INT 2

typedef struct { unsigned at; uint16_t pc; uint8_t fl, kind; } tj_stub;   // kind 0: out of cycles, 1: stalled
static struct {
	aj_buf b;
	int fl;                      // the flags still in d
	tj_stub stub[TJ_MAXSTUB];
	unsigned nstub;
} J;

static uint32_t vn(int s) { return (uint32_t)(s >> 1) << 16 | (uint32_t)(s & 1) << 7; }
static uint32_t vd(int s) { return (uint32_t)(s >> 1) << 12 | (uint32_t)(s & 1) << 22; }
static uint32_t vm(int s) { return (uint32_t)(s >> 1) | (uint32_t)(s & 1) << 5; }
static void v3(uint32_t op, int d, int n, int m) { aj_put(&J.b, op | vd(d) | vn(n) | vm(m)); }
static void vmovs(int d, int m) { aj_put(&J.b, 0xeeb00a40u | vd(d) | vm(m)); }
static void s2r(int r, int s) { aj_put(&J.b, 0xee100a10u | vn(s) | (uint32_t)r << 12); }
static void r2s(int s, int r) { aj_put(&J.b, 0xee000a10u | vn(s) | (uint32_t)r << 12); }
static void vldr(int s, int rn, int words) { aj_put(&J.b, 0xed900a00u | vd(s) | (uint32_t)rn << 16 | (uint32_t)words); }
static void op2(int opc, int rd, int rn, int rm, int type, int sh) { aj_dpr(&J.b, AJ_AL, opc, 0, rd, rn, rm, type, sh); }
static void op2i(int opc, int rd, int rn, uint32_t v) { aj_dpi(&J.b, AJ_AL, opc, 0, rd, rn, v); }
static void cmpi(int rn, uint32_t v) { aj_dpi(&J.b, AJ_AL, AJ_CMP, 1, 0, rn, v); }
static void uxth(int rd, int rm) { aj_put(&J.b, 0xe6ff0070u | (uint32_t)rd << 12 | (uint32_t)rm); }
static void ldrb(int rt, int off) { aj_put(&J.b, 0xe5d00000u | (uint32_t)RC << 16 | (uint32_t)rt << 12 | (uint32_t)off); }
static void strb(int rt, int off) { aj_put(&J.b, 0xe5c00000u | (uint32_t)RC << 16 | (uint32_t)rt << 12 | (uint32_t)off); }

// st brought up to date (r0, r1, r2 used); from the value in r0
static void flags_from_r0(int kind)
{
	aj_ldr(&J.b, 2, RC, OFF(st));
	op2i(AJ_BIC, 2, 2, F_ZRD | F_SGD);
	if (kind == FL_FP)
		aj_dpr(&J.b, AJ_AL, AJ_MOV, 1, 1, 0, 0, 0, 1);   // movs r1, r0, lsl #1
	else
		cmpi(0, 0);
	aj_dpi(&J.b, AJ_EQ, AJ_ORR, 0, 2, 2, F_ZRD);
	aj_dpr(&J.b, AJ_NE, AJ_MOV, 0, 1, 0, 0, 1, 31);
	aj_dpr(&J.b, AJ_NE, AJ_ORR, 0, 2, 2, 1, 0, 3);
	aj_str(&J.b, 2, RC, OFF(st));
}
static void flags_sync(void)
{
	if (J.fl == FL_NONE)
		return;
	s2r(0, SD);
	flags_from_r0(J.fl);
	J.fl = FL_NONE;
}

static void stub_at(int cond, unsigned pc, int kind)
{
	if (J.nstub == TJ_MAXSTUB) {
		J.b.fail = 1;
		return;
	}
	tj_stub *s = &J.stub[J.nstub++];
	s->at = aj_bcc(&J.b, cond);
	s->pc = (uint16_t)pc;
	s->fl = (uint8_t)J.fl;
	s->kind = (uint8_t)kind;
}
static void jump_code(void *code)   // (to a place that does not move)
{
	aj_mov32(&J.b, 12, (uint32_t)(uintptr_t)code);
	aj_put(&J.b, 0xe12fff1cu);
}
// to the block at a known pc, the cycles counted (the flags already in st)
static void go(unsigned pc, int rep)
{
	const unsigned k = (pc & 0xffff) + (rep ? 0x1000 : 0);
	aj_mov32(&J.b, 0, pc & 0xffff);
	cmpi(RI, 0);
	if ((pc & 0xffff) > 0xfff) {
		jump_code(s_tj_exit);
		return;
	}
	op2i(AJ_ADD, 12, RS, (k * 4) & 0x7000);
	aj_ldr(&J.b, 12, 12, (int)((k * 4) & 0xfff));
	const unsigned b = aj_bcc(&J.b, AJ_LE);
	aj_put(&J.b, 0xe12fff1cu);
	aj_patch(&J.b, b, J.b.n);
	jump_code(s_tj_exit);
}
// to the pc in r0
static void go_r0(void)
{
	cmpi(0, 0x1000);
	const unsigned a = aj_bcc(&J.b, 2);   // hs
	cmpi(RI, 0);
	const unsigned b = aj_bcc(&J.b, AJ_LE);
	aj_ldr_rs(&J.b, 12, RS, 0, 2);
	aj_put(&J.b, 0xe12fff1cu);
	aj_patch(&J.b, a, J.b.n);
	aj_patch(&J.b, b, J.b.n);
	jump_code(s_tj_exit);
}

// ---- addresses: the index if known, else -1 and it is in r0 ----
static int ea_pre(uint32_t r, int x, int b)
{
	const uint32_t m = r & 0x180;
	if (!m)
		return (int)(r & 0x7f);
	if (m != 0x180) {
		op2(AJ_ADD, 0, b, x, 0, 0);
		if (r & 0x7f)
			op2i(AJ_ADD, 0, 0, r & 0x7f);
	} else {
		int src = x;
		if (r & 0x40) {
			aj_ldrh(&J.b, 0, RC, OFF(vsmr));
			op2(AJ_AND, 0, x, 0, 0, 0);
			src = 0;
		}
		if (!(r & 0x20))
			op2(AJ_ADD, 0, b, src, 0, 0);
		else if (src != 0)
			op2(AJ_MOV, 0, 0, src, 0, 0);
	}
	uxth(0, 0);
	return -1;
}
static void ea_post(uint32_t r, int x, int off_i)
{
	if (!(r & 0x100))
		return;
	if (!(r & 0x080)) {
		aj_ldrh(&J.b, 1, RC, off_i);
		op2(AJ_ADD, x, x, 1, 0, 0);
	} else {
		const int d = (int32_t)(r << 27) >> 27;
		if (!d)
			return;
		op2i(d > 0 ? AJ_ADD : AJ_SUB, x, x, (uint32_t)(d > 0 ? d : -d));
	}
	uxth(x, x);
}
// the data word at an address (+ bank) into r0 (sreg < 0) or a float register; the unmapped ones read the empty bank
static void data_read(int ea, int bank, int sreg)
{
	if (ea >= 0) {
		ea += bank;
		if (sreg < 0)
			aj_ldr(&J.b, 0, RD_, ea * 4);
		else if (ea * 4 < 1024)
			vldr(sreg, RD_, ea);
		else {
			op2i(AJ_ADD, 0, RD_, (uint32_t)(ea * 4) & 0xc00);
			vldr(sreg, 0, ea & 0xff);
		}
		return;
	}
	if (bank)
		op2i(AJ_ADD, 0, 0, (uint32_t)bank);
	cmpi(0, 0x400);
	aj_dpi(&J.b, 2, AJ_MOV, 0, 0, 0, 0x100);   // hs
	if (sreg < 0)
		aj_ldr_rs(&J.b, 0, RD_, 0, 2);
	else {
		op2(AJ_ADD, 0, RD_, 0, 0, 2);
		vldr(sreg, 0, 0);
	}
}
// r3 to the data word at x1's address (r0 used)
static void data_write(uint32_t r, int bank)
{
	const int ea = ea_pre(r, RX1, RB1);
	if (ea >= 0)
		aj_str(&J.b, 3, RD_, (ea + bank) * 4);
	else {
		if (bank) {
			op2i(AJ_ADD, 0, 0, (uint32_t)bank);
			uxth(0, 0);
		}
		op2(AJ_MOV, 1, 0, 0, 1, 8);
		cmpi(1, 1);
		aj_dpi(&J.b, AJ_NE, AJ_CMP, 1, 0, 1, 4);
		aj_put(&J.b, 0x37800100u | (uint32_t)RD_ << 16 | 3u << 12);   // strlo r3, [data, r0, lsl #2]
	}
	ea_post(r, RX1, OFF(i1));
}
static void put_arg0(int ea)
{
	if (ea >= 0)
		aj_mov32(&J.b, 0, (uint32_t)ea);
}
static void io_read(int ea)   // -> r0
{
	put_arg0(ea);
	aj_call(&J.b, (const void *)mb86233_io.io_r);
}
// r3 to the outside word at x1's address
static void io_write(uint32_t r)
{
	const int ea = ea_pre(r, RX1, RB1);
	put_arg0(ea);
	op2(AJ_MOV, 1, 0, 3, 0, 0);
	aj_call(&J.b, (const void *)mb86233_io.io_w);
	ea_post(r, RX1, OFF(i1));
}

// ---- the registers ----
static uint32_t tj_rf_r(uint32_t n, int icount)
{
	C.icount = icount;
	const uint32_t v = mb86233_io.rf_r(n);
	s_tj_stalled = C.stall;
	if (C.stall) {
		C.stall = 0;
		mb86233_end_slice();
	}
	return v;
}
static void tj_rf_w(uint32_t n, uint32_t v, int icount)
{
	C.icount = icount;
	mb86233_io.rf_w(n, v);
}
static int reg_known(uint32_t r, int write)
{
	r &= 0x3f;
	if (r >= 0x20 && r < 0x30)
		return 1;
	if (write)
		return r <= 0x03 || r == 0x05 || r == 0x06 || r == 0x08 || r == 0x0a || r == 0x0c || r == 0x0d || r == 0x0f ||
		       (r >= 0x10 && r <= 0x15) || (r >= 0x19 && r <= 0x1f) || r == 0x34 || r == 0x3c;
	return r <= 0x03 || r == 0x0c || r == 0x0d || (r >= 0x10 && r <= 0x15) || (r >= 0x19 && r <= 0x1f) || r == 0x34;
}
static int reg_calls(uint32_t r) { r &= 0x3f; return r >= 0x20 && r < 0x30; }
static const int8_t s_fpreg[16] = { SA, SA, SA, SB, SB, SB, 0, 0, 0, SD, SD, SD, SP_, SP_, SP_, 0 };
static void reg_read(uint32_t r, unsigned pc)   // -> r3 (a stall leaves here, nothing changed)
{
	r &= 0x3f;
	if (reg_calls(r)) {
		aj_mov32(&J.b, 0, r & 0x1f);
		op2(AJ_MOV, 1, 0, RI, 0, 0);
		aj_call(&J.b, (const void *)tj_rf_r);
		op2(AJ_MOV, 3, 0, 0, 0, 0);
		aj_mov32(&J.b, 1, (uint32_t)(uintptr_t)&s_tj_stalled);
		aj_ldr(&J.b, 1, 1, 0);
		aj_ldr(&J.b, RI, RC, OFF(icount));
		cmpi(1, 0);
		stub_at(AJ_NE, pc, 1);
		return;
	}
	if (r <= 3) {
		static const uint8_t reg[4] = { RB0, RB1, RX0, RX1 };
		op2(AJ_MOV, 3, 0, reg[r], 0, 0);
	} else if (r == 0x0c || r == 0x0d)
		ldrb(3, r == 0x0c ? OFF(c0) : OFF(c1));
	else if (r == 0x1f)
		ldrb(3, OFF(sft));
	else if (r == 0x34)
		ldrb(3, OFF(rpc));
	else {
		const int s = s_fpreg[r & 15];
		const int part = r >= 0x19 ? (int)((r - 0x19) % 3) : (int)((r - 0x10) % 3);
		s2r(3, s);
		if (part == 1)
			aj_ubfx(&J.b, 3, 3, 23, 8);
		else if (part == 2) {   // the mantissa, the sign carried down
			cmpi(3, 0);
			aj_dpi(&J.b, 4, AJ_ORR, 0, 3, 3, 0x7f000000);   // mi
			aj_dpi(&J.b, 4, AJ_ORR, 0, 3, 3, 0x00800000);
			aj_dpi(&J.b, 5, AJ_BIC, 0, 3, 3, 0x7f000000);   // pl
			aj_dpi(&J.b, 5, AJ_BIC, 0, 3, 3, 0x00800000);
		}
	}
}
static void zc_bit(int reg, uint32_t bit)   // st's bit: the counter in reg is 1
{
	aj_ldr(&J.b, 1, RC, OFF(st));
	cmpi(reg, 1);
	aj_dpi(&J.b, AJ_EQ, AJ_ORR, 0, 1, 1, bit);
	aj_dpi(&J.b, AJ_NE, AJ_BIC, 0, 1, 1, bit);
	aj_str(&J.b, 1, RC, OFF(st));
}
static void reg_write(uint32_t r)   // r3 ->
{
	r &= 0x3f;
	if (reg_calls(r)) {
		aj_mov32(&J.b, 0, r & 0x1f);
		op2(AJ_MOV, 1, 0, 3, 0, 0);
		op2(AJ_MOV, 2, 0, RI, 0, 0);
		aj_call(&J.b, (const void *)tj_rf_w);
		aj_ldr(&J.b, RI, RC, OFF(icount));
		return;
	}
	switch (r) {
	case 0x00: uxth(RB0, 3); return;
	case 0x01: uxth(RB1, 3); return;
	case 0x02: uxth(RX0, 3); return;
	case 0x03: uxth(RX1, 3); return;
	case 0x05: aj_strh(&J.b, 3, RC, OFF(i0)); return;
	case 0x06: aj_strh(&J.b, 3, RC, OFF(i1)); return;
	case 0x08: aj_strh(&J.b, 3, RC, OFF(sp)); return;
	case 0x0a:
		op2i(AJ_AND, 0, 3, 7);
		strb(0, OFF(vsm));
		aj_mov32(&J.b, 1, 8);
		aj_put(&J.b, 0xe1a00010u | 1u << 12 | 0u << 8 | 1u);   // lsl r1, r1, r0
		op2i(AJ_SUB, 1, 1, 1);
		aj_strh(&J.b, 1, RC, OFF(vsmr));
		return;
	case 0x0c: case 0x0d:
		op2i(AJ_AND, 0, 3, 0xff);
		strb(0, r == 0x0c ? OFF(c0) : OFF(c1));
		zc_bit(0, r == 0x0c ? F_ZC0 : F_ZC1);
		return;
	case 0x0f: return;
	case 0x1f: strb(3, OFF(sft)); return;
	case 0x34: strb(3, OFF(rpc)); return;
	case 0x3c: aj_strh(&J.b, 3, RC, OFF(mask)); return;
	}
	const int s = s_fpreg[r & 15];
	const int part = r >= 0x19 ? (int)((r - 0x19) % 3) : (int)((r - 0x10) % 3);
	if (s == SD)
		flags_sync();
	if (part) {
		s2r(0, s);
		if (part == 1)
			aj_put(&J.b, 0xe7c00010u | 30u << 16 | 0u << 12 | 23u << 7 | 3u);   // bfi r0, r3, #23, #8
		else {   // the mantissa: bit 23 of the value is the sign
			op2(AJ_MOV, 1, 0, 3, 1, 23);
			aj_put(&J.b, 0xe7c00010u | 31u << 16 | 0u << 12 | 31u << 7 | 1u);   // bfi r0, r1, #31, #1
			aj_put(&J.b, 0xe7c00010u | 22u << 16 | 0u << 12 | 0u << 7 | 3u);    // bfi r0, r3, #0, #23
		}
		r2s(s, 0);
	} else
		r2s(s, 3);
}

// ---- the operation beside a transfer ----
static int alu_known(uint32_t alu) { return alu <= 0x11 || alu == 0x13 || alu == 0x14 || (alu >= 0x16 && alu <= 0x1b); }
static int alu_int(uint32_t alu) { return (alu >= 0x01 && alu <= 0x04) || alu == 0x0e || alu == 0x0f || alu >= 0x16; }
static int alu_cost(uint32_t alu) { return alu && !alu_int(alu) ? 2 : 1; }
static uint32_t tj_cfxd(uint32_t d, uint32_t m)   // (as the interpreter's)
{
	const float f = u2f(d);
	switch ((m >> 1) & 3) {
	case 0: return (uint32_t)ftoi(roundf(f));
	case 1: return (uint32_t)ftoi(ceilf(f));
	case 2: return (uint32_t)ftoi(floorf(f));
	}
	return (uint32_t)ftoi(f);
}
// the results into rd (d's) and rp (p's)
static void alu_do(uint32_t alu, int rd, int rp)
{
	switch (alu) {
	case 0x00: return;
	case 0x05: case 0x07: v3(0xee300a40u, rd, SD, SA); return;
	case 0x06: v3(0xee300a00u, rd, SD, SA); return;
	case 0x08: v3(0xee200a00u, rp, SA, SB); return;
	case 0x09: v3(0xee300a00u, rd, SD, SP_); v3(0xee200a00u, rp, SA, SB); return;
	case 0x0a: v3(0xee300a40u, rd, SD, SP_); v3(0xee200a00u, rp, SA, SB); return;
	case 0x0b: aj_put(&J.b, 0xeeb00ac0u | vd(rd) | vm(SD)); return;
	case 0x0c: v3(0xee300a00u, rd, SD, SP_); return;
	case 0x0d: vmovs(rd, SP_); v3(0xee200a00u, rp, SA, SB); return;
	case 0x10: v3(0xee800a00u, rd, SD, SA); return;
	case 0x0e: aj_put(&J.b, 0xeeb80ac0u | vd(rd) | vm(SD)); return;   // vcvt.f32.s32
	case 0x13: v3(0xee300a00u, rd, SB, SA); return;
	case 0x14: v3(0xee300a40u, rd, SB, SA); return;
	}
	s2r(0, SD);
	if (alu == 0x0f) {
		aj_put(&J.b, 0xe1d000b0u | (uint32_t)RC << 16 | 1u << 12 | ((uint32_t)OFF(m) & 0xf0) << 4 | ((uint32_t)OFF(m) & 0xf));   // ldrh r1
		aj_call(&J.b, (const void *)tj_cfxd);
	} else if (alu == 0x11) {
		cmpi(0, 0);
		aj_dpi(&J.b, AJ_NE, AJ_EOR, 0, 0, 0, 0x80000000u);
	} else if (alu == 0x04)
		aj_put(&J.b, 0xe1e00000u);   // mvn r0, r0
	else if (alu >= 0x16 && alu <= 0x19) {
		static const uint32_t sh[4] = { 0xe1a00130u, 0xe1a00110u, 0xe1a00150u, 0xe1a00110u };   // r0 by r1
		ldrb(1, OFF(sft));
		op2i(AJ_AND, 1, 1, 31);
		aj_put(&J.b, sh[alu - 0x16]);
	} else {
		static const uint8_t opc[4] = { 0, AJ_AND, AJ_ORR, AJ_EOR };
		s2r(1, SA);
		op2(alu == 0x1a ? AJ_ADD : alu == 0x1b ? AJ_SUB : opc[alu], 0, 0, 1, 0, 0);
	}
	r2s(rd, 0);
}
static void alu_flags(uint32_t alu)   // (d holds the result now)
{
	if (alu && alu != 0x08)
		J.fl = alu_int(alu) ? FL_INT : FL_FP;
}
typedef struct { uint32_t alu; int early; } tj_alu;
// touches: the transfer reads or writes d or p, or may stall: the results wait in s20, s21
static tj_alu alu_begin(uint32_t alu, int touches)
{
	const tj_alu a = { alu, !touches && alu != 0x05 };
	if (a.early) {
		alu_do(alu, SD, SP_);
		alu_flags(alu);
	} else
		alu_do(alu, ST1, ST2);
	return a;
}
static void alu_mid(tj_alu a)   // an integer operation's result: before the transfer's write (r3 kept)
{
	if (a.early || !alu_int(a.alu))
		return;
	vmovs(SD, ST1);
	J.fl = FL_INT;
}
static void alu_end(tj_alu a)
{
	if (a.early || !a.alu || alu_int(a.alu))
		return;
	if (a.alu == 0x05) {
		s2r(0, ST1);
		flags_from_r0(FL_FP);
		J.fl = FL_NONE;
		return;
	}
	if (a.alu != 0x08) {
		vmovs(SD, ST1);
		alu_flags(a.alu);
	}
	if (a.alu == 0x08 || a.alu == 0x09 || a.alu == 0x0a || a.alu == 0x0d)
		vmovs(SP_, ST2);
}

static void end_ins(unsigned next, int cost)   // the cycles, and out when they are gone
{
	aj_dpi(&J.b, AJ_AL, AJ_SUB, 1, RI, RI, (uint32_t)cost);
	stub_at(AJ_LE, next, 0);
}

// one instruction but for its cycles: 0 unknown, 1 done, 2 the block ends with it (all done); *cost its cycles
static int translate(unsigned pc, uint32_t op, int *cost)
{
	const uint32_t r1 = op & 0x1ff, r2 = (op >> 9) & 0x1ff, sub = (op >> 18) & 7;
	uint32_t alu = (op >> 21) & 0x1f;
	*cost = 1;
	switch (op >> 26) {
	case 0x00: {   // lab
		if (!alu_known(alu) || sub == 2 || sub > 4)
			return 0;
		const tj_alu a = alu_begin(alu, 0);
		*cost = alu_cost(alu);
		int ea = ea_pre(r1, RX0, RB0);
		data_read(ea, sub == 4 ? 0x200 : 0, ST1 + 2);   // (s22: b's address may be a call away)
		ea = ea_pre(r2, RX1, RB1);
		if (sub < 2) {
			io_read(ea);
			r2s(SB, 0);
		} else
			data_read(ea, sub == 3 ? 0x200 : 0, SB);
		ea_post(r1, RX0, OFF(i0));
		ea_post(r2, RX1, OFF(i1));
		vmovs(SA, ST1 + 2);
		alu_mid(a);
		alu_end(a);
		return 1;
	}
	case 0x07: {   // ld / mov
		if (!alu_known(alu) || sub == 6)
			return 0;
		*cost = alu_cost(alu);
		if (sub < 6) {
			const tj_alu a = alu_begin(alu, 0);
			const int ea = ea_pre(r1, RX0, RB0);
			if (sub == 2)
				io_read(ea);
			else if (sub == 5) {
				if (ea >= 0)
					aj_mov32(&J.b, 0, (uint32_t)ea);
				aj_ubfx(&J.b, 0, 0, 0, 12);
				op2i(AJ_ADD, 1, RC, (uint32_t)OFF(program) & 0xff00);
				if (OFF(program) & 0xff)
					op2i(AJ_ADD, 1, 1, (uint32_t)OFF(program) & 0xff);
				aj_ldr_rs(&J.b, 0, 1, 0, 2);
			} else
				data_read(ea, sub == 4 ? 0x200 : 0, -1);
			op2(AJ_MOV, 3, 0, 0, 0, 0);
			ea_post(r1, RX0, OFF(i0));
			alu_mid(a);
			if (sub < 2)
				io_write(r2);
			else
				data_write(r2, sub == 3 ? 0x200 : 0);
			alu_end(a);
			return 1;
		}
		const uint32_t k = r2 >> 6;
		if (k > 6 || (k < 2 && !reg_known(r2, 0)) || (k >= 2 && !reg_known(r2, 1)) || (k == 6 && !reg_known(r1, 0)))
			return 0;
		const tj_alu a = alu_begin(alu, 1);
		if (k < 2) {
			reg_read(r2, pc);
			alu_mid(a);
			if (k)
				io_write(r1);
			else
				data_write(r1, 0);
		} else {
			if (k == 6)
				reg_read(r1, pc);
			else if (k == 5) {
				const int ea = ea_pre(r1, RX0, RB0);
				if (ea >= 0)
					aj_mov32(&J.b, 0, (uint32_t)ea);
				aj_ubfx(&J.b, 0, 0, 0, 12);
				op2i(AJ_ADD, 1, RC, (uint32_t)OFF(program) & 0xff00);
				if (OFF(program) & 0xff)
					op2i(AJ_ADD, 1, 1, (uint32_t)OFF(program) & 0xff);
				aj_ldr_rs(&J.b, 0, 1, 0, 2);
				op2(AJ_MOV, 3, 0, 0, 0, 0);
				ea_post(r1, RX0, OFF(i0));
			} else {
				const int ea = ea_pre(r1, RX1, RB1);
				if (k == 4)
					io_read(ea);
				else
					data_read(ea, k == 2 ? 0x200 : 0, -1);
				op2(AJ_MOV, 3, 0, 0, 0, 0);
				ea_post(r1, RX1, OFF(i1));
			}
			alu_mid(a);
			reg_write(r2);
		}
		alu_end(a);
		return 1;
	}
	case 0x0d:
		if (((op >> 17) & 7) != 5)
			return 0;
		aj_mov32(&J.b, 0, op & 0xffff);
		aj_strh(&J.b, 0, RC, OFF(m));
		return 1;
	case 0x0e: {
		const uint32_t v = (uint32_t)((int32_t)(op << 8) >> 8);
		switch ((op >> 24) & 3) {
		case 0:
			s2r(0, SP_);
			op2i(AJ_AND, 0, 0, 0xff000000u);
			aj_mov32(&J.b, 1, op & 0xffffff);
			op2(AJ_ORR, 0, 0, 1, 0, 0);
			r2s(SP_, 0);
			return 1;
		case 1: aj_mov32(&J.b, 0, v); r2s(SA, 0); return 1;
		case 2: aj_mov32(&J.b, 0, v); r2s(SB, 0); return 1;
		default:
			flags_sync();
			aj_mov32(&J.b, 0, v);
			r2s(SD, 0);
			return 1;
		}
	}
	case 0x0f: {
		const uint32_t s2 = (op >> 17) & 7;
		alu = (op >> 20) & 0x1f;
		if (s2 == 2) {   // rep: the count, then the instruction after it that many times (the operation comes to nothing)
			if (op & 0x8000) {
				if (!reg_known(op, 0))
					return 0;
				reg_read(op, pc);
			} else
				aj_mov32(&J.b, 3, op & 0xff);
			strb(3, OFF(r));
			flags_sync();
			op2i(AJ_SUB, RI, RI, 1);
			go(pc + 1, 1);
			return 2;
		}
		if (s2 > 3 || !alu_known(alu) || (alu && !alu_int(alu)))
			return 0;
		const tj_alu a = alu_begin(alu, 1);
		if (s2 == 0 && (op & 0x1c)) {
			if (op & 0x10)
				flags_sync();
			aj_mov32(&J.b, 0, 0);
			if (op & 4) r2s(SA, 0);
			if (op & 8) r2s(SB, 0);
			if (op & 0x10) r2s(SD, 0);
		}
		alu_mid(a);
		return 1;
	}
	case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16: case 0x17:
	case 0x18: case 0x19: case 0x1a: case 0x1b: case 0x1c: case 0x1d: case 0x1e: case 0x1f:
		if (!reg_known(op >> 24, 1))
			return 0;
		aj_mov32(&J.b, 3, (uint32_t)((int32_t)(op << 8) >> 8));
		reg_write(op >> 24);
		return 1;
	case 0x2f: case 0x3f: {
		const uint32_t cond = (op >> 20) & 0x1f, st = (op >> 17) & 7;
		int inv = (op & 0x40000000) != 0, always = 0;
		uint32_t bit = 0;
		int gp = -1;
		switch (cond) {
		case 0x00: bit = F_ZRD; break;
		case 0x01: bit = F_SGD; inv = !inv; break;
		case 0x02: bit = F_ZRD | F_SGD; break;
		case 0x0a: gp = OFF(gpio0); break;
		case 0x0b: gp = OFF(gpio1); break;
		case 0x0c: gp = OFF(gpio2); break;
		case 0x10: bit = F_ZC0; inv = !inv; break;
		case 0x11: bit = F_ZC1; inv = !inv; break;
		case 0x12: gp = OFF(gpio3); break;
		case 0x16: always = 1; break;
		default: return 0;
		}
		if ((always && inv) || st == 4 || st == 7 || ((st == 1 || st == 3) && (op & 0x4000) && !reg_known(op, 0)) ||
		    (st == 6 && !reg_known(op >> 9, 1)))
			return 0;
		const int count = st < 2 && (cond == 0x10 || cond == 0x11);
		if (count && (st == 1))
			return 0;
		flags_sync();
		unsigned over = 0;
		if (!always) {
			if (gp >= 0)
				ldrb(0, gp);
			else {
				aj_ldr(&J.b, 0, RC, OFF(st));
				op2i(AJ_AND, 0, 0, bit);
			}
			if (count) {   // the counter goes down either way (after the test)
				const int off = cond == 0x10 ? OFF(c0) : OFF(c1);
				ldrb(2, off);
				cmpi(2, 1);
				aj_dpi(&J.b, AJ_NE, AJ_SUB, 0, 2, 2, 1);
				aj_put(&J.b, 0x15c00000u | (uint32_t)RC << 16 | 2u << 12 | (uint32_t)off);   // strbne
				aj_dpi(&J.b, AJ_NE, AJ_AND, 0, 2, 2, 0xff);
				zc_bit(2, bit);   // (st's bit follows the counter always: reset and every write set it so)
			}
			cmpi(0, 0);
			over = aj_bcc(&J.b, inv ? AJ_NE : AJ_EQ);
		}
		if (st == 6) {
			const int ea = ea_pre(op, RX0, RB0);
			data_read(ea, 0, -1);
			op2(AJ_MOV, 3, 0, 0, 0, 0);
			ea_post(op, RX0, OFF(i0));
			reg_write(op >> 9);
			if (!always)
				aj_patch(&J.b, over, J.b.n);
			return 1;
		}
		int known = st == 0 || st == 2;
		if (st == 1 || st == 3) {
			if (op & 0x4000)
				reg_read(op, pc);
			else {
				const int ea = ea_pre(op, RX0, RB0);
				data_read(ea, 0, -1);
				op2(AJ_MOV, 3, 0, 0, 0, 0);
				ea_post(op, RX0, OFF(i0));
			}
		}
		if (st == 2 || st == 3) {   // the return address on the stack of four
			aj_ldr(&J.b, 1, RC, OFF(pcs));
			aj_ldr(&J.b, 2, RC, OFF(pcs) + 4);
			aj_mov32(&J.b, 0, (pc + 1) & 0xffff);
			op2(AJ_MOV, 2, 0, 2, 0, 16);
			op2(AJ_ORR, 2, 2, 1, 1, 16);
			op2(AJ_ORR, 1, 0, 1, 0, 16);
			aj_str(&J.b, 1, RC, OFF(pcs));
			aj_str(&J.b, 2, RC, OFF(pcs) + 4);
		}
		op2i(AJ_SUB, RI, RI, 1);
		if (known)
			go(op & 0xffff, 0);
		else if (st == 5) {
			aj_ldr(&J.b, 1, RC, OFF(pcs));
			aj_ldr(&J.b, 2, RC, OFF(pcs) + 4);
			uxth(0, 1);
			op2(AJ_MOV, 1, 0, 1, 1, 16);
			op2(AJ_ORR, 1, 1, 2, 0, 16);
			op2(AJ_MOV, 3, 0, 2, 1, 16);
			op2(AJ_ORR, 2, 3, 3, 0, 16);
			aj_str(&J.b, 1, RC, OFF(pcs));
			aj_str(&J.b, 2, RC, OFF(pcs) + 4);
			go_r0();
		} else {
			uxth(0, 3);
			go_r0();
		}
		if (always)
			return 2;
		aj_patch(&J.b, over, J.b.n);
		return 1;
	}
	}
	return 0;
}

static void stubs(void)
{
	for (unsigned i = 0; i < J.nstub; i++) {
		const tj_stub *s = &J.stub[i];
		aj_patch(&J.b, s->at, J.b.n);
		J.fl = s->fl;
		flags_sync();
		aj_mov32(&J.b, 0, s->pc);
		jump_code(s_tj_exit);
	}
}

static void tj_begin(void)
{
	J.b = (aj_buf){ s_tj_w, 0, TJ_STAGE, 0, 0 };
	J.nstub = 0;
	J.fl = FL_NONE;
}
static void tj_flush(void)
{
	s_tj.used = 0;
	// in: r0 the code, r1 the state, r2 the table, r3 the data RAM
	tj_begin();
	aj_push_r4_r11_lr(&J.b);
	aj_put(&J.b, 0xed2d8b08u);   // vpush {d8-d11}
	op2(AJ_MOV, RC, 0, 1, 0, 0);
	op2(AJ_MOV, RS, 0, 2, 0, 0);
	op2(AJ_MOV, RD_, 0, 3, 0, 0);
	op2i(AJ_ADD, 12, RC, (uint32_t)OFF(a));
	aj_put(&J.b, 0xec9c8a04u);   // vldmia r12, {s16-s19}
	aj_ldr(&J.b, RI, RC, OFF(icount));
	aj_ldrh(&J.b, RX0, RC, OFF(x0));
	aj_ldrh(&J.b, RX1, RC, OFF(x1));
	aj_ldrh(&J.b, RB0, RC, OFF(b0));
	aj_ldrh(&J.b, RB1, RC, OFF(b1));
	op2(AJ_MOV, 12, 0, 0, 0, 0);
	aj_put(&J.b, 0xe12fff1cu);
	const unsigned out = J.b.n;
	aj_strh(&J.b, 0, RC, OFF(pc));
	op2i(AJ_ADD, 12, RC, (uint32_t)OFF(a));
	aj_put(&J.b, 0xec8c8a04u);
	aj_str(&J.b, RI, RC, OFF(icount));
	aj_strh(&J.b, RX0, RC, OFF(x0));
	aj_strh(&J.b, RX1, RC, OFF(x1));
	aj_strh(&J.b, RB0, RC, OFF(b0));
	aj_strh(&J.b, RB1, RC, OFF(b1));
	aj_put(&J.b, 0xecbd8b08u);   // vpop {d8-d11}
	aj_pop_r4_r11_pc(&J.b);
	uint32_t *p = (uint32_t *)aj_code_put(&s_tj, &J.b);
	if (!p) {
		s_tj_off = 1;
		return;
	}
	s_tj_enter = (void (*)(void *, mb86233_state *, void **, uint32_t *))(void *)p;
	s_tj_exit = p + out;
	for (int i = 0; i < 0x2000; i++)
		s_slot[i] = s_tj_exit;
	memset(s_noj, 0, 0x2000);
	s_tj_dirty = 0;
}

static void compile(unsigned pc, int rep)
{
	const unsigned k = pc + (rep ? 0x1000 : 0);
	int cost;
	tj_begin();
	if (rep) {   // the one instruction, round and round
		const uint32_t op = C.program[pc];
		const uint32_t t = op >> 26;
		if (t == 0x2f || t == 0x3f || (t == 0x0f && ((op >> 17) & 7) == 2)) {
			s_noj[k] = 1;
			return;
		}
		const unsigned top = J.b.n;
		if (translate(pc, op, &cost) != 1 || J.b.fail) {
			s_noj[k] = 1;
			return;
		}
		flags_sync();   // (the round starts with st up to date)
		ldrb(0, OFF(r));
		op2i(AJ_SUB, 1, 0, 1);
		cmpi(0, 1);
		aj_put(&J.b, 0x15c00000u | (uint32_t)RC << 16 | 1u << 12 | (uint32_t)OFF(r));   // strbne r1, [r]
		const unsigned last = aj_bcc(&J.b, AJ_EQ);
		aj_dpi(&J.b, AJ_AL, AJ_SUB, 1, RI, RI, (uint32_t)cost);
		aj_patch(&J.b, aj_bcc(&J.b, AJ_GT), top);
		aj_mov32(&J.b, 0, pc);
		jump_code(s_tj_exit);
		aj_patch(&J.b, last, J.b.n);
		op2i(AJ_SUB, RI, RI, (uint32_t)cost);
		go(pc + 1, 0);
	} else {
		unsigned p = pc, n = 0;
		for (;;) {
			if (p > 0xfff || n == TJ_MAXINS || (n && s_slot[p] != s_tj_exit)) {   // (on into a block there is)
				flags_sync();
				go(p, 0);
				break;
			}
			const unsigned at = J.b.n, ns = J.nstub;
			const int fl = J.fl;
			const int r = translate(p, C.program[p], &cost);
			if (J.b.fail || !r) {
				if (!n) {
					s_noj[k] = 1;
					return;
				}
				J.b.n = at;
				J.b.fail = 0;
				J.nstub = ns;
				J.fl = fl;
				flags_sync();
				go(p, 0);
				break;
			}
			if (r == 2)
				break;
			end_ins(p + 1, cost);
			p++;
			n++;
		}
	}
	stubs();
	void *code = J.b.fail ? NULL : aj_code_put(&s_tj, &J.b);
	if (code)
		s_slot[k] = code;
	else if (J.b.fail)
		s_noj[k] = 1;
	else
		s_tj_dirty = 1;   // (full: all of it again)
}

// as far as the code goes from here: 0 the instruction at pc is the interpreter's
static int tj_run(void)
{
	if (s_tj_off) {
		if (s_tj_off < 0) {
			s_tj_off = 1;
			s_slot = (void **)malloc(0x2000 * sizeof(*s_slot));
			s_noj = (uint8_t *)malloc(0x2000);
			s_tj_w = (uint32_t *)malloc(TJ_STAGE * 4);
			if (s_slot && s_noj && s_tj_w && !getenv("RBX_NOTGPJIT") && aj_code_init(&s_tj, TJ_CODE))
				s_tj_off = 0;
			s_tj_dirty = 1;
		}
		if (s_tj_off)
			return 0;
	}
	if (s_tj_dirty)
		tj_flush();
	if (C.pc > 0xfff || s_tj_off)
		return 0;
	const unsigned k = C.pc + (C.r != 1 ? 0x1000 : 0);
	if (s_slot[k] == s_tj_exit) {
		if (s_noj[k])
			return 0;
		compile(C.pc, C.r != 1);
		if (s_tj_dirty)
			return 1;
		if (s_slot[k] == s_tj_exit)
			return 0;
	}
	s_tj_enter(s_slot[k], &C, s_slot, C.data);
	return 1;
}
static void tj_exit(void)
{
	free(s_slot);
	free(s_noj);
	free(s_tj_w);
	s_slot = NULL;
	s_noj = NULL;
	s_tj_w = NULL;
	s_tj_off = -1;
	s_tj.base = NULL;   // (the frontend's block is handed out again to the next game)
	s_tj.none = 0;
}
#undef OFF
