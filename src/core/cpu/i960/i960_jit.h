/*  The i960's program as ARM code (a part of i960.c, not a header of its own). Written for ReBOX.
    The same results as the interpreter's at every instruction: each one counts its cycles and may be the slice's last.
    - the registers live in memory (r9 the state), written at once; r4-r7 are copies of those used last in the block, so
      leaving a block needs only the pc. r10 the cycles left, r11 / r8 the bus's pages for reading / writing
    - an access to a page of host memory is done here; a handled one, and any instruction not known here, is the
      interpreter's execute_op, as are calls and returns
    - blocks go on through a branch not taken and jump to each other through a table by pc (s_ij_slot)
    - only the program below IJ_LIMIT is translated, which must be host pages that nothing writes, and the one at
      0x500000-0x5fffff, whose stores are watched (trap_store in i960.c); who changes them all the same (a cheat, a
      loaded state) calls i960_program_changed
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../armjit.h"

#define IJ_LIMIT 0x200000u
#define IJ_SLOTS (0x300000u / 4)
#define IJ_RAM_FLUSHES 200       // (a program that keeps changing itself is the interpreter's)
#define IJ_CODE (6u * 1024 * 1024)
#define IJ_STAGE 8192
#define IJ_MAXINS 64
#define IJ_WARM 8                // a block is translated when entered that often (the interpreter does it in about a
                                 // fourteenth of the time its translation takes) ...
#define IJ_HOT 64                // ... or this often, once the frame's translations took IJ_FRAME_US
#define IJ_FRAME_US 3000
#define IJ_MAXSTUB 256
static aj_code s_ij;
static uint32_t *s_ij_w;
static void **s_ij_slot;         // [IJ_SLOTS]
static uint32_t *s_ij_exit, *s_ij_leave, *s_ij_dyn, *s_ij_none, *s_ij_op4, *s_ij_op8, *s_ij_jump, *s_ij_st, *s_ij_ld;   // r0 = the pc / the state is complete / jump to r0 / no block
static void (*s_ij_enter)(void *code, i960_state *st, i960_bus_t *bus);
static int s_ij_off = -1, s_ij_ramoff;
static unsigned s_ij_ram, s_ij_ramflush;   // blocks of RAM now, and how often they were thrown away
static inline int ij_ok(uint32_t pc) { return (pc < IJ_LIMIT || ((pc >> 20) == 5 && !s_ij_ramoff)) && !(pc & 3); }
static inline void **ij_slot(uint32_t pc) { return &s_ij_slot[(pc < IJ_LIMIT ? pc : pc - 0x300000) >> 2]; }
static uint8_t *s_ij_seen;       // [0x10000] by pc: times entered without a translation
static int s_ij_cold;            // the interpreter is in a block not translated yet

#define IOFF(f) ((int)offsetof(i960_state, f))
#define IREG(g) (IOFF(r) + (int)(g) * 4)
enum { IC_HI = 8, IC_LS = 9, IC_HS = 2, IC_LO = 3, IC_MI = 4 };
enum { RWR = 8, RST = 9, RIC = 10, RBUS = 11, RL = 14 };

// kind 0: out of cycles, pc the next one; 1: the interpreter does the instruction, then back;
// 2, 3: a store, a load of words: ij_store, ij_load (the address in ra)
typedef struct { unsigned at, back; uint32_t pc, next, op, what; uint8_t kind, ra, reload[4], rg[4], nreload; } ij_stub;
static struct {
	aj_buf b;
	int8_t held[4];              // r4 + i: the register it is a copy of, -1: none
	unsigned turn;
	uint32_t start;
	ij_stub stub[IJ_MAXSTUB];
	unsigned nstub;
} I;

static void iop(int opc, int rd, int rn, int rm) { aj_dpr(&I.b, AJ_AL, opc, 0, rd, rn, rm, 0, 0); }
static void iopi(int cond, int opc, int rd, int rn, uint32_t v) { aj_dpi(&I.b, cond, opc, 0, rd, rn, v); }
static void icmpi(int rn, uint32_t v) { aj_dpi(&I.b, AJ_AL, AJ_CMP, 1, 0, rn, v); }
static void itsti(int rn, uint32_t v) { aj_dpi(&I.b, AJ_AL, AJ_TST, 1, 0, rn, v); }
static void iuxth(int rd, int rm) { aj_put(&I.b, 0xe6ff0070u | (uint32_t)rd << 12 | (uint32_t)rm); }
// a branch to code already placed (one that does not move)
static void ijump(int cond, const uint32_t *to)
{
	const uint32_t *at = s_ij.base + s_ij.used + I.b.n;
	aj_put(&I.b, (uint32_t)cond << 28 | 0x0a000000u | ((uint32_t)(to - at - 2) & 0x00ffffffu));
}

// ---- the registers ----
static void drop_all(void) { memset(I.held, -1, sizeof(I.held)); }
static int held(int g)
{
	for (int i = 0; i < 4; i++)
		if (I.held[i] == g)
			return 4 + i;
	return -1;
}
static uint32_t s_ij_busy;       // the copies the instruction uses (not to be given away)
static int take_copy(int g)
{
	int a = held(g);
	if (a < 0) {
		for (int i = 0; i < 4 && a < 0; i++)
			if (I.held[i] < 0 && !(s_ij_busy >> i & 1))
				a = 4 + i;
		while (a < 0) {
			const int i = (int)(I.turn++ & 3);
			if (!(s_ij_busy >> i & 1))
				a = 4 + i;
		}
	}
	s_ij_busy |= 1u << (a - 4);
	return a;
}
static int reg_in(int g)         // its value in a register
{
	int a = held(g);
	if (a >= 0) {
		s_ij_busy |= 1u << (a - 4);
		return a;
	}
	a = take_copy(g);
	I.held[a - 4] = (int8_t)g;
	aj_ldr(&I.b, a, RST, IREG(g));
	return a;
}
static int reg_out(int g) { return take_copy(g); }   // where to put it (after the operands were taken) ...
static void reg_done(int g, int a)                   // ... and it is there
{
	I.held[a - 4] = (int8_t)g;
	aj_str(&I.b, a, RST, IREG(g));
}
static int src1(uint32_t op, uint32_t *lit)   // -1: the literal
{
	if (op & 0x800) {
		*lit = op & 0x1f;
		return -1;
	}
	return reg_in(op & 0x1f);
}
static int src2(uint32_t op, uint32_t *lit)
{
	if (op & 0x1000) {
		*lit = (op >> 14) & 0x1f;
		return -1;
	}
	return reg_in((op >> 14) & 0x1f);
}
static int in_reg(int a, uint32_t lit, int tmp)
{
	if (a >= 0)
		return a;
	aj_movw(&I.b, AJ_AL, tmp, lit);
	return tmp;
}

// ---- leaving ----
static ij_stub *new_stub(int cond, int kind)
{
	static ij_stub s_none;
	if (I.nstub == IJ_MAXSTUB) {
		I.b.fail = 1;
		return &s_none;
	}
	ij_stub *s = &I.stub[I.nstub++];
	memset(s, 0, sizeof(*s));
	s->at = aj_bcc(&I.b, cond);
	s->kind = (uint8_t)kind;
	return s;
}
static void out_of_cycles(uint32_t next) { new_stub(AJ_LE, 0)->pc = next; }
static void count(int cycles, uint32_t next)
{
	aj_dpi(&I.b, AJ_AL, AJ_SUB, 1, RIC, RIC, (uint32_t)cycles);
	out_of_cycles(next);
}
// to a pc known now, the cycles taken off
static void igo(uint32_t pc)
{
	icmpi(RIC, 0);
	out_of_cycles(pc);
	if (pc == I.start) {
		aj_patch(&I.b, aj_bcc(&I.b, AJ_AL), 0);
		return;
	}
	if (!ij_ok(pc)) {
		aj_mov32(&I.b, 0, pc);
		ijump(AJ_AL, s_ij_exit);
		return;
	}
	aj_mov32(&I.b, 12, (uint32_t)(uintptr_t)ij_slot(pc));
	aj_ldr(&I.b, 15, 12, 0);     // (r12: where, for s_ij_none)
}

// the interpreter's instruction: the cycles left, or 0: leave (all of the state is in memory)
static int ij_op(uint32_t op, uint32_t pc, int ic, uint32_t next)
{
	i960.icount = ic;
	i960.PIP = pc;
	i960.IP = pc + 4;
	i960.stalled = 0;
	execute_op(op);
	return i960.icount > 0 && i960.IP == next && !s_ij_dirty ? i960.icount : 0;
}
// a store: what = the first register | how many << 5 | the size << 8 | 8 bytes long << 11 | the cycles << 12
static int ij_store(uint32_t a, uint32_t what, uint32_t pc, int ic)
{
	const int size = (int)(what >> 8 & 7);
	const uint32_t next = pc + (what & 0x800 ? 8 : 4);
	const int n = (int)(what >> 5 & 7), g = (int)(what & 31);
	int done = 0;
	if (!(a & (uint32_t)(size - 1)) && (a >> 20) == 5 && (a & 0xffff) + (uint32_t)(size * n) <= 0x10000)
		done = trap_store(a, &i960.r[g], size * n);
	if (done && s_ij_dirty) {    // (the code we came from may be the one that changed)
		i960.icount = ic - (int)(what >> 12);
		i960.PIP = pc;
		i960.IP = next;
		return 0;
	}
	if (!done && !(a & (uint32_t)(size - 1)))
		done = i960_bus->store && i960_bus->store(a, size, n, &i960.r[g]);
	if (done) {
		ic -= (int)(what >> 12);
		if (ic > 0)
			return ic;
		i960.icount = ic;
		i960.PIP = pc;
		i960.IP = next;
		return 0;
	}
	if (size != 4)
		return ij_op(fetch(pc), pc, ic, next);
	i960.icount = ic - (int)(what >> 12);
	i960.PIP = pc;
	i960.IP = next;
	i960.stalled = 0;
	for (int i = 0; i < n; i++) {   // (as the interpreter's st, stl, stt, stq)
		wr32(a, i960.r[g + i]);
		if (i960.stalled) {
			if (n > 1)
				burst_stall_save(a, (uint32_t)g, i, n, 1);
			return 0;
		}
		if (i < n - 1 && is_burst(a))
			a += 4;
	}
	return i960.icount > 0 && i960.IP == next && !s_ij_dirty ? i960.icount : 0;
}
// a load of words, likewise
static int ij_load(uint32_t a, uint32_t what, uint32_t pc, int ic)
{
	const uint32_t next = pc + (what & 0x800 ? 8 : 4);
	const int n = (int)(what >> 5 & 7), g = (int)(what & 31);
	i960.icount = ic - (int)(what >> 12);
	i960.PIP = pc;
	i960.IP = next;
	i960.stalled = 0;
	for (int i = 0; i < n; i++) {
		const uint32_t v = rd32(a);
		if (i960.stalled) {
			if (n > 1)
				burst_stall_save(a, (uint32_t)g, i, n, 0);
			return 0;
		}
		i960.r[g + i] = v;
		if (i < n - 1 && is_burst(a))
			a += 4;
	}
	return i960.icount > 0 && i960.IP == next ? i960.icount : 0;
}
static int ij_jump(uint32_t op, uint32_t pc, int ic)
{
	i960.icount = ic;
	i960.PIP = pc;
	i960.IP = pc + 4;
	i960.stalled = 0;
	execute_op(op);
	return i960.icount > 0 && !s_ij_dirty ? i960.icount : 0;
}
static void call_op(uint32_t op, uint32_t pc, uint32_t next)
{
	aj_mov32(&I.b, 0, op);
	aj_mov32(&I.b, 1, pc);
	if (next) {
		ijump(AJ_AL, next == pc + 4 ? s_ij_op4 : s_ij_op8);
		I.b.w[I.b.n - 1] |= 1u << 24;   // bl
	} else
		ijump(AJ_AL, s_ij_jump);        // (goes on at the pc it leaves)
}

// ---- addresses ----
static int ins_len(uint32_t op)
{
	const uint32_t t = op >> 24;
	if (t < 0x80 || !(op & 0x1000))
		return 4;
	const uint32_t m = (op >> 10) & 0xf;
	return m == 5 || m >= 0xc ? 8 : 4;
}
// 1: known now (*c); 0: in *a (r0, or a copy not to be written); -1: the interpreter's
static int ea(uint32_t op, uint32_t pc, uint32_t *c, int *a)
{
	const int base = (op >> 14) & 0x1f, index = op & 0x1f, scale = (op >> 7) & 7;
	*a = 0;
	if (!(op & 0x1000)) {
		const uint32_t off = op & 0x1fff;
		if (!(op & 0x2000)) {
			*c = off;
			return 1;
		}
		const int r = reg_in(base);
		if (!off)
			*a = r;
		else {                   // (two parts of 8 bits, else through a register)
			uint32_t e;
			if (aj_imm_enc(off, &e))
				iopi(AJ_AL, AJ_ADD, 0, r, off);
			else if (off < 0x1000 || !(off & 0x100) || (off & 0x1f00) < 0x1000) {
				iopi(AJ_AL, AJ_ADD, 0, r, off & 0x1f00);
				iopi(AJ_AL, AJ_ADD, 0, 0, off & 0xff);
			} else {
				aj_movw(&I.b, AJ_AL, 0, off);
				iop(AJ_ADD, 0, r, 0);
			}
		}
		return 0;
	}
	const uint32_t w = ins_len(op) == 8 ? fetch(pc + 4) : 0;
	switch ((op >> 10) & 0xf) {
	case 0x4:
		*a = reg_in(base);
		return 0;
	case 0x5:
		*c = w + pc + 8;
		return 1;
	case 0x7: {
		const int b = reg_in(base), i = reg_in(index);
		aj_dpr(&I.b, AJ_AL, AJ_ADD, 0, 0, b, i, 0, scale);
		return 0;
	}
	case 0xc:
		*c = w;
		return 1;
	case 0xd: {
		const int b = reg_in(base);
		aj_mov32(&I.b, 0, w);
		iop(AJ_ADD, 0, b, 0);
		return 0;
	}
	case 0xe: {
		const int i = reg_in(index);
		aj_mov32(&I.b, 0, w);
		aj_dpr(&I.b, AJ_AL, AJ_ADD, 0, 0, 0, i, 0, scale);
		return 0;
	}
	case 0xf: {
		const int b = reg_in(base), i = reg_in(index);
		aj_mov32(&I.b, 0, w);
		iop(AJ_ADD, 0, b, 0);
		aj_dpr(&I.b, AJ_AL, AJ_ADD, 0, 0, 0, i, 0, scale);
		return 0;
	}
	}
	return -1;
}

// ---- loads and stores: 0 = the interpreter's ----
static int mem_op(uint32_t op, uint32_t pc)
{
	const uint32_t next = pc + (uint32_t)ins_len(op);
	int size, n = 1, sign = 0, store, cost;
	switch (op >> 24) {
	case 0x80: size = 1; store = 0; cost = 4; break;
	case 0x82: case 0xc2: size = 1; store = 1; cost = 2; break;
	case 0x88: size = 2; store = 0; cost = 4; break;
	case 0x8a: case 0xca: size = 2; store = 1; cost = 2; break;
	case 0x90: size = 4; store = 0; cost = 4; break;
	case 0x92: size = 4; store = 1; cost = 2; break;
	case 0x98: size = 4; n = 2; store = 0; cost = 5; break;
	case 0x9a: size = 4; n = 2; store = 1; cost = 3; break;
	case 0xa0: size = 4; n = 3; store = 0; cost = 6; break;
	case 0xa2: size = 4; n = 3; store = 1; cost = 4; break;
	case 0xb0: size = 4; n = 4; store = 0; cost = 7; break;
	case 0xb2: size = 4; n = 4; store = 1; cost = 5; break;
	case 0xc0: size = 1; sign = 1; store = 0; cost = 4; break;
	case 0xc8: size = 2; sign = 1; store = 0; cost = 4; break;
	default: return 0;
	}
	const int g = (op >> 19) & (n == 1 ? 0x1f : n == 2 ? 0x1e : 0x1c);
	uint32_t c = 0;
	int a;
	const int k = ea(op, pc, &c, &a);
	if (k < 0)
		return 0;
	ij_stub *slow = NULL;
	const uint32_t list = (1u << n) - 1;   // r0 ...
	int base, off = -1;          // host memory: [base, r2], or base alone (off 1)
	if (k) {
		uint8_t *p = store ? i960_bus->wr[c >> 16] : i960_bus->rd[c >> 16];
		if (!p || (c & (uint32_t)(size - 1)) || (c & 0xffff) + (uint32_t)(size * n) > 0x10000)
			return 0;
		aj_mov32(&I.b, 12, (uint32_t)(uintptr_t)(p + (c & 0xffff)));
		base = 12;
		off = 1;
	} else {
		aj_dpr(&I.b, AJ_AL, AJ_MOV, 0, 1, 0, a, 1, 16);
		aj_ldr_rs(&I.b, 1, store ? RWR : RBUS, 1, 2);
		iuxth(2, a);
		if (size > 1) {
			itsti(a, (uint32_t)size - 1);
			iopi(AJ_NE, AJ_MOV, 1, 0, 0);
		}
		if (n > 1) {
			iopi(AJ_AL, AJ_ADD, 3, 2, (uint32_t)n * 4 - 4);
			icmpi(3, 0x10000);
			iopi(IC_HS, AJ_MOV, 1, 0, 0);
		}
		icmpi(1, 0);
		slow = new_stub(AJ_EQ, store ? 2 : size == 4 ? 3 : 1);
		slow->ra = (uint8_t)a;
		if (store || size == 4)
			slow->what = (uint32_t)g | (uint32_t)n << 5 | (uint32_t)size << 8 | (next - pc == 8 ? 0x800u : 0) | (uint32_t)cost << 12;
		slow->pc = pc;
		slow->next = next;
		slow->op = op;
		base = 1;
		if (n > 1) {
			iop(AJ_ADD, 12, 1, 2);
			base = 12;
			off = 1;
		}
	}
	if (n > 1) {
		iopi(AJ_AL, AJ_ADD, RL, RST, (uint32_t)IREG(g));
		aj_put(&I.b, 0xe8900000u | (uint32_t)(store ? RL : 12) << 16 | list);   // ldmia
		aj_put(&I.b, 0xe8800000u | (uint32_t)(store ? 12 : RL) << 16 | list);   // stmia
		if (!store)
			for (int i = 0; i < n; i++) {
				const int h = held(g + i);
				if (h >= 0) {
					iop(AJ_MOV, h, 0, i);
					if (slow) {
						slow->rg[slow->nreload] = (uint8_t)(g + i);
						slow->reload[slow->nreload++] = (uint8_t)h;
					}
				}
			}
	} else {
		int d;
		if (store)
			d = held(g) >= 0 ? reg_in(g) : -1;
		else
			d = reg_out(g);
		if (d < 0) {             // (not worth a copy; the stub's way back must find the same ones)
			aj_ldr(&I.b, 3, RST, IREG(g));
			d = 3;
		}
		const uint32_t rn = (uint32_t)base << 16, rt = (uint32_t)d << 12;
		if (off == 1) {
			const uint32_t i = size == 4 ? 0xe5800000u : size == 1 && !sign ? 0xe5c00000u : 0;
			if (i)
				aj_put(&I.b, i | (store ? 0 : 1u << 20) | rn | rt);
			else                 // strh, ldrh, ldrsb, ldrsh
				aj_put(&I.b, 0xe1c00000u | (store ? 0xb0u : 1u << 20 | (!sign ? 0xb0u : size == 1 ? 0xd0u : 0xf0u)) | rn | rt);
		} else {
			const uint32_t i = size == 4 ? 0xe7800000u : size == 1 && !sign ? 0xe7c00000u : 0;
			if (i)
				aj_put(&I.b, i | (store ? 0 : 1u << 20) | rn | rt | 2);
			else
				aj_put(&I.b, 0xe1800000u | (store ? 0xb0u : 1u << 20 | (!sign ? 0xb0u : size == 1 ? 0xd0u : 0xf0u)) | rn | rt | 2);
		}
		if (!store) {
			reg_done(g, d);
			if (slow) {
				slow->rg[0] = (uint8_t)g;
				slow->reload[slow->nreload++] = (uint8_t)d;
			}
		}
	}
	count(cost, next);
	if (slow)
		slow->back = I.b.n;
	return 1;
}

// ---- the condition codes ----
// after a cmp: AC's, the flags kept (r1 used)
static void set_cc(int lt, int gt)
{
	aj_ldr(&I.b, 1, RST, IOFF(AC));
	iopi(AJ_AL, AJ_BIC, 1, 1, 7);
	iopi(lt, AJ_ORR, 1, 1, 4);
	iopi(AJ_EQ, AJ_ORR, 1, 1, 2);
	iopi(gt, AJ_ORR, 1, 1, 1);
	aj_str(&I.b, 1, RST, IOFF(AC));
}
static const uint8_t k_cs[8] = { 0, AJ_GT, AJ_EQ, AJ_GE, AJ_LT, AJ_NE, AJ_LE, AJ_AL };
static const uint8_t k_cu[8] = { 0, IC_HI, AJ_EQ, IC_HS, IC_LO, AJ_NE, IC_LS, AJ_AL };
static void compare(int s, int a1, uint32_t l1, int a2, uint32_t l2)
{
	const int r = in_reg(a1, l1, 0);
	if (a2 < 0)
		icmpi(r, l2);
	else
		aj_cmp(&I.b, r, a2);
	set_cc(s ? AJ_LT : IC_LO, s ? AJ_GT : IC_HI);
}
// taken when cond (the cycles already off, the ARM flags good): then on with the next instruction
static void branch(int cond, uint32_t to, uint32_t next)
{
	if (cond != AJ_AL) {
		const unsigned over = aj_bcc(&I.b, cond ^ 1);
		igo(to);
		aj_patch(&I.b, over, I.b.n);
		icmpi(RIC, 0);
		out_of_cycles(next);
	} else
		igo(to);
}

// ---- floats (the operands in registers, not the four 80-bit ones) ----
static int fp_op(uint32_t op, uint32_t pc)
{
	const uint32_t t = op >> 24, f = (op >> 7) & 0xf;
	const int g1 = op & 0x1f, g2 = (op >> 14) & 0x1f, gd = (op >> 19) & 0x1f;
	int cost;
	if (op & 0x800)
		return 0;
	if (t == 0x78 && !(op & 0x3000)) {
		uint32_t i;
		switch (f) {
		case 0xb: i = 0xee800a00u; cost = 35; break;   // vdiv
		case 0xc: i = 0xee200a00u; cost = 18; break;   // vmul
		case 0xd: i = 0xee300a40u; cost = 10; break;   // vsub
		case 0xf: i = 0xee300a00u; cost = 10; break;   // vadd
		default: return 0;
		}
		const int a = reg_in(g1), b = reg_in(g2);
		aj_put(&I.b, 0xee000a10u | (uint32_t)a << 12);             // vmov s0, a
		aj_put(&I.b, 0xee000a90u | (uint32_t)b << 12);             // vmov s1, b
		aj_put(&I.b, i | 0x80u);                                   // s0 = s1 op s0
		const int d = reg_out(gd);
		aj_put(&I.b, 0xee100a10u | (uint32_t)d << 12);
		reg_done(gd, d);
	} else if (t == 0x68 && f == 5 && !(op & 0x1000)) {            // cmpr
		cost = 10;
		const int a = reg_in(g1), b = reg_in(g2);
		aj_put(&I.b, 0xee000a10u | (uint32_t)a << 12);
		aj_put(&I.b, 0xee000a90u | (uint32_t)b << 12);
		aj_put(&I.b, 0xeeb40a60u);                                 // vcmp s0, s1
		aj_put(&I.b, 0xeef1fa10u);                                 // vmrs
		set_cc(IC_MI, AJ_GT);
	} else if (t == 0x67 && f == 4 && !(op & 0x2000)) {            // cvtir
		cost = 30;
		const int a = reg_in(g1);
		aj_put(&I.b, 0xee000a10u | (uint32_t)a << 12);
		aj_put(&I.b, 0xeeb80ac0u);                                 // vcvt.f32.s32 s0, s0
		const int d = reg_out(gd);
		aj_put(&I.b, 0xee100a10u | (uint32_t)d << 12);
		reg_done(gd, d);
	} else if (t == 0x6c && f == 2 && !(op & 0x2000)) {            // cvtzri
		cost = 43;
		const int a = reg_in(g1);
		aj_put(&I.b, 0xee000a10u | (uint32_t)a << 12);
		aj_put(&I.b, 0xeebd0ac0u);                                 // vcvt.s32.f32 s0, s0
		const int d = reg_out(gd);
		aj_put(&I.b, 0xee100a10u | (uint32_t)d << 12);
		reg_done(gd, d);
	} else if (t == 0x6c && f == 9 && !(op & 0x2000)) {            // movr (through a double, as there)
		cost = 5;
		const int a = reg_in(g1);
		aj_put(&I.b, 0xee000a10u | (uint32_t)a << 12);
		aj_put(&I.b, 0xeeb71ac0u);                                 // vcvt.f64.f32 d1, s0
		aj_put(&I.b, 0xeeb70bc1u);                                 // vcvt.f32.f64 s0, d1
		const int d = reg_out(gd);
		aj_put(&I.b, 0xee100a10u | (uint32_t)d << 12);
		reg_done(gd, d);
	} else
		return 0;
	count(cost, pc + 4);
	return 1;
}

// ---- integers ----
static int int_op(uint32_t op, uint32_t pc)
{
	const uint32_t t = op >> 24, f = (op >> 7) & 0xf;
	const int gd = (op >> 19) & 0x1f;
	uint32_t l1 = 0, l2 = 0;
	int cost = 1;
	if (t >= 0x5d && t <= 0x5f) {   // movl, movt, movq
		const int n = (int)t - 0x5b, s = op & 0x1f, d = (op >> 19) & (n == 2 ? 0x1e : 0x1c);
		if (f != 0xc || (!(op & 0x800) && s + n > 32))
			return 0;
		iopi(AJ_AL, AJ_ADD, RL, RST, (uint32_t)IREG(d));
		if (op & 0x800)
			for (int i = 0; i < n; i++)
				aj_movw(&I.b, AJ_AL, i, (uint32_t)s);
		else {
			iopi(AJ_AL, AJ_ADD, 12, RST, (uint32_t)IREG(s));
			aj_put(&I.b, 0xe89c0000u | ((1u << n) - 1));
		}
		aj_put(&I.b, 0xe88e0000u | ((1u << n) - 1));
		for (int i = 0; i < n; i++) {
			const int h = held(d + i);
			if (h >= 0)
				iop(AJ_MOV, h, 0, i);
		}
		count(n == 2 ? 2 : n == 3 ? 3 : 4, pc + 4);
		return 1;
	}
	const int cmp_only = t == 0x5a && (f < 2 || f == 0xe);
	if (!cmp_only && (op & 0x2000))
		return 0;
	if (t == 0x5c) {             // mov
		if (f != 0xc)
			return 0;
		const int a = src1(op, &l1), d = reg_out(gd);
		if (a < 0)
			aj_movw(&I.b, AJ_AL, d, l1);
		else if (a != d)
			iop(AJ_MOV, d, 0, a);
		reg_done(gd, d);
		count(2, pc + 4);
		return 1;
	}
	if (t == 0x70 || t == 0x74) {   // mulo, muli
		if (f != 1)
			return 0;
		const int a = in_reg(src1(op, &l1), l1, 0), b = in_reg(src2(op, &l2), l2, 1), d = reg_out(gd);
		aj_put(&I.b, 0xe0000090u | (uint32_t)d << 16 | (uint32_t)a << 8 | (uint32_t)b);
		reg_done(gd, d);
		count(18, pc + 4);
		return 1;
	}
	if (t == 0x5a) {
		if (f >= 2 && !(f >= 4 && f <= 7) && f != 0xe)
			return 0;
		const int a = src1(op, &l1), b = src2(op, &l2);
		if (f == 0xe) {          // chkbit
			if (a >= 0) {
				iopi(AJ_AL, AJ_AND, 0, a, 31);
				aj_movw(&I.b, AJ_AL, 1, 1);
				aj_put(&I.b, 0xe1100010u | (uint32_t)in_reg(b, l2, 2) << 16 | 0u << 8 | 1u);   // tst b, r1, lsl r0
			} else
				itsti(in_reg(b, l2, 2), 1u << l1);
			aj_ldr(&I.b, 1, RST, IOFF(AC));
			iopi(AJ_AL, AJ_BIC, 1, 1, 7);
			iopi(AJ_NE, AJ_ORR, 1, 1, 2);
			aj_str(&I.b, 1, RST, IOFF(AC));
			count(2, pc + 4);
			return 1;
		}
		compare(f & 1, a, l1, b, l2);
		if (f >= 4) {            // and the second one a step on
			const int r = in_reg(b, l2, 2), d = reg_out(gd);
			iopi(AJ_AL, f >= 6 ? AJ_SUB : AJ_ADD, d, r, 1);
			reg_done(gd, d);
			cost = 2;
		}
		count(cost, pc + 4);
		return 1;
	}
	if (t == 0x59) {
		const int a = src1(op, &l1);
		const int shift = f == 8 || f == 0xb || f == 0xc || f == 0xe, type = f == 8 ? 1 : f == 0xb ? 2 : 0;
		if (f > 3 && !shift && f != 0xd)
			return 0;
		if (f == 0xd && a >= 0)
			return 0;
		int b = src2(op, &l2);
		if (f < 2 && b < 0) {
			b = in_reg(b, l2, 1);
		} else if (f >= 2 && f <= 3 && b < 0 && a >= 0) {   // literal - register
			const int d = reg_out(gd);
			iopi(AJ_AL, AJ_RSB, d, a, l2);
			reg_done(gd, d);
			count(1, pc + 4);
			return 1;
		} else
			b = in_reg(b, l2, 1);
		const int d = reg_out(gd);
		if (f < 4) {
			const int o = f < 2 ? AJ_ADD : AJ_SUB;
			if (a < 0)
				iopi(AJ_AL, o, d, b, l1);
			else
				iop(o, d, b, a);
		} else if (f == 0xd)     // rotate left
			aj_dpr(&I.b, AJ_AL, AJ_MOV, 0, d, 0, b, l1 ? 3 : 0, l1 ? 32 - (int)l1 : 0);
		else if (a < 0)
			aj_dpr(&I.b, AJ_AL, AJ_MOV, 0, d, 0, b, l1 ? type : 0, (int)l1);
		else {
			icmpi(a, 32);
			if (type == 2)       // (a count too large: the sign)
				aj_dpr(&I.b, IC_HS, AJ_MOV, 0, 2, 0, b, 2, 31);
			else
				iopi(IC_HS, AJ_MOV, 2, 0, 0);
			aj_put(&I.b, (uint32_t)IC_LO << 28 | 0x01a00010u | 2u << 12 | (uint32_t)a << 8 | (uint32_t)type << 5 | (uint32_t)b);
			iop(AJ_MOV, d, 0, 2);
		}
		reg_done(gd, d);
		count(1, pc + 4);
		return 1;
	}
	if (t != 0x58 || f == 5 || f == 0xf)
		return 0;
	const int a = src1(op, &l1);
	if (f == 0 || f == 3 || f == 0xc) {   // notbit, setbit, clrbit
		const int o = f == 0 ? AJ_EOR : f == 3 ? AJ_ORR : AJ_BIC, b = in_reg(src2(op, &l2), l2, 2);
		if (a >= 0) {
			iopi(AJ_AL, AJ_AND, 0, a, 31);
			aj_movw(&I.b, AJ_AL, 1, 1);
		}
		const int d = reg_out(gd);
		if (a < 0)
			iopi(AJ_AL, o, d, b, 1u << l1);
		else
			aj_put(&I.b, 0xe0000010u | (uint32_t)o << 21 | (uint32_t)b << 16 | (uint32_t)d << 12 | 0u << 8 | 1u);   // r1 lsl r0
		reg_done(gd, d);
		count(2, pc + 4);
		return 1;
	}
	const uint32_t MVN = 15;
	if (f == 0xa) {              // not
		const int r = in_reg(a, l1, 0), d = reg_out(gd);
		iop((int)MVN, d, 0, r);
		reg_done(gd, d);
		count(1, pc + 4);
		return 1;
	}
	const int b = in_reg(src2(op, &l2), l2, 2);
	const int r = a < 0 && (f == 1 || f == 2 || f == 6 || f == 7) ? -1 : in_reg(a, l1, 0);
	const int d = reg_out(gd);
	switch (f) {
	case 0x1: case 0x2: case 0x6: case 0x7: {   // and, andnot, xor, or
		const int o = f == 1 ? AJ_AND : f == 2 ? AJ_BIC : f == 6 ? AJ_EOR : AJ_ORR;
		if (r < 0)
			iopi(AJ_AL, o, d, b, l1);
		else
			iop(o, d, b, r);
		break;
	}
	case 0x4: iop(AJ_BIC, d, r, b); break;                                   // notand
	case 0x8: iop(AJ_ORR, d, b, r); iop((int)MVN, d, 0, d); break;           // nor
	case 0x9: iop(AJ_EOR, d, b, r); iop((int)MVN, d, 0, d); break;           // xnor
	case 0xb: iop((int)MVN, 3, 0, r); iop(AJ_ORR, d, b, 3); break;           // ornot
	case 0xd: iop((int)MVN, 3, 0, b); iop(AJ_ORR, d, r, 3); break;           // notor
	case 0xe: iop(AJ_AND, d, b, r); iop((int)MVN, d, 0, d); cost = 2; break; // nand
	}
	reg_done(gd, d);
	count(cost, pc + 4);
	return 1;
}

// one instruction: 1 = done, 2 = done and the block ends there, 0 = the interpreter's
static int itranslate(uint32_t pc, uint32_t op)
{
	const uint32_t t = op >> 24;
	if (t >= 0x80) {
		if (t == 0x8c) {         // lda
			const int g = (op >> 19) & 0x1f;
			uint32_t c = 0;
			int a;
			const int k = ea(op, pc, &c, &a);
			if (k < 0)
				return 0;
			const int d = reg_out(g);
			if (k)
				aj_mov32(&I.b, d, c);
			else if (d != a)
				iop(AJ_MOV, d, 0, a);
			reg_done(g, d);
			count(1, pc + (uint32_t)ins_len(op));
			return 1;
		}
		if (t == 0x84 || t == 0x85) {   // bx, balx
			uint32_t c = 0;
			int a;
			const int k = ea(op, pc, &c, &a);
			if (k < 0)
				return 0;
			if (k)
				aj_mov32(&I.b, 0, c);
			else if (a)
				iop(AJ_MOV, 0, 0, a);
			if (t == 0x85) {
				aj_mov32(&I.b, 1, pc + (uint32_t)ins_len(op));
				aj_str(&I.b, 1, RST, IREG((op >> 19) & 0x1f));
			}
			iopi(AJ_AL, AJ_SUB, RIC, RIC, t == 0x84 ? 3 : 5);
			ijump(AJ_AL, s_ij_dyn);
			return 2;
		}
		if (t == 0x86) {
			call_op(op, pc, 0);
			return 2;
		}
		return mem_op(op, pc);
	}
	if (t == 0x09 || t == 0x0a) {   // call, ret
		call_op(op, pc, 0);
		return 2;
	}
	const uint32_t to = pc + 4 + get_disp(op);
	if (t == 0x08 || t == 0x0b) {   // b, bal
		iopi(AJ_AL, AJ_SUB, RIC, RIC, t == 0x08 ? 1 : 5);
		if (t == 0x0b) {
			aj_mov32(&I.b, 1, pc + 4);
			aj_str(&I.b, 1, RST, IREG(0x1e));
		}
		igo(to);
		return 2;
	}
	if (t >= 0x10 && t <= 0x17) {
		iopi(AJ_AL, AJ_SUB, RIC, RIC, 1);
		aj_ldr(&I.b, 1, RST, IOFF(AC));
		itsti(1, t == 0x10 ? 7 : t & 7);
		branch(t == 0x10 ? AJ_EQ : AJ_NE, t == 0x10 ? to : to & ~3u, pc + 4);
		return 1;
	}
	if (t >= 0x20 && t <= 0x27) {   // test
		const int g = (op >> 19) & 0x1f, d = reg_out(g);
		aj_ldr(&I.b, 1, RST, IOFF(AC));
		itsti(1, t == 0x20 ? 7 : t & 7);
		iopi(AJ_AL, AJ_MOV, d, 0, 0);
		iopi(t == 0x20 ? AJ_EQ : AJ_NE, AJ_MOV, d, 0, 1);
		reg_done(g, d);
		count(1, pc + 4);
		return 1;
	}
	if ((t >= 0x30 && t <= 0x37) || (t >= 0x39 && t <= 0x3e)) {   // compare (or a bit) and branch
		const uint32_t to2 = pc + 4 + get_disp_s(op);
		if ((t == 0x3a && pc - (to2 & ~3u) - 8 <= 12) || op == TIMER_LOOP_OP)   // (a wait, perhaps: idle_loop, timer_loop)
			goto jump_op;
		const int a = op & 0x2000 ? -1 : reg_in((op >> 19) & 0x1f), b = reg_in((op >> 14) & 0x1f);
		const uint32_t l = (op >> 19) & 0x1f;
		iopi(AJ_AL, AJ_SUB, RIC, RIC, 4);
		if (t == 0x30 || t == 0x37) {
			if (a >= 0) {
				iopi(AJ_AL, AJ_AND, 0, a, 31);
				aj_movw(&I.b, AJ_AL, 1, 1);
				aj_put(&I.b, 0xe1100010u | (uint32_t)b << 16 | 0u << 8 | 1u);
			} else
				itsti(b, 1u << l);
			const int cond = t == 0x30 ? AJ_EQ : AJ_NE;
			aj_ldr(&I.b, 1, RST, IOFF(AC));
			iopi(AJ_AL, AJ_BIC, 1, 1, 7);
			iopi(cond, AJ_ORR, 1, 1, 2);
			aj_str(&I.b, 1, RST, IOFF(AC));
			branch(cond, to2, pc + 4);
		} else {
			const int s = t >= 0x38;
			compare(s, a, l, b, 0);
			branch((s ? k_cs : k_cu)[t & 7], to2 & ~3u, pc + 4);
		}
		return 1;
	jump_op:
		call_op(op, pc, 0);
		return 2;
	}
	if (t == 0x67 || t == 0x68 || t == 0x6c || t == 0x78)
		return fp_op(op, pc);
	return int_op(op, pc);
}

// ---- blocks ----
static void istubs(void)
{
	for (unsigned i = 0; i < I.nstub; i++) {
		const ij_stub *s = &I.stub[i];
		aj_patch(&I.b, s->at, I.b.n);
		if (!s->kind) {
			aj_mov32(&I.b, 0, s->pc);
			ijump(AJ_AL, s_ij_exit);
			continue;
		}
		if (s->kind >= 2) {
			if (s->ra)
				iop(AJ_MOV, 0, 0, s->ra);
			aj_mov32(&I.b, 1, s->what);
			aj_mov32(&I.b, 2, s->pc);
			ijump(AJ_AL, s->kind == 2 ? s_ij_st : s_ij_ld);
			I.b.w[I.b.n - 1] |= 1u << 24;   // bl
		} else
			call_op(s->op, s->pc, s->next);
		for (int k = 0; k < s->nreload; k++)
			aj_ldr(&I.b, s->reload[k], RST, IREG(s->rg[k]));
		aj_patch(&I.b, aj_bcc(&I.b, AJ_AL), s->back);
	}
}

// the stores to a page of RAM watched from now on: 1, it was not (the code with its address built in must go)
static int ij_trap(uint32_t a)
{
	if ((a >> 20) != 5 || s_trap[a >> 16 & 15] || !i960_bus->wr[a >> 16])
		return 0;
	s_trap[a >> 16 & 15] = i960_bus->wr[a >> 16];
	i960_bus->wr[a >> 16] = NULL;
	return 1;
}
static void ij_untrap(void)
{
	for (uint32_t i = 0; i < 16; i++) {
		if (s_trap[i] && i960_bus)
			i960_bus->wr[0x50 + i] = s_trap[i];
		s_trap[i] = NULL;
	}
}

static void icompile(uint32_t pc)
{
	memset(&I.b, 0, sizeof(I.b));
	I.b.w = s_ij_w;
	I.b.cap = IJ_STAGE;
	I.nstub = 0;
	I.start = pc;
	drop_all();
	uint32_t p = pc;
	for (unsigned n = 0;; n++) {
		if (n == IJ_MAXINS || !ij_ok(p) || (n && *ij_slot(p) != (void *)s_ij_none) || I.nstub > IJ_MAXSTUB - 8 || I.b.n > IJ_STAGE / 2) {
			igo(p);
			break;
		}
		const uint32_t op = fetch(p);
		const unsigned at = I.b.n, ns = I.nstub;
		s_ij_busy = 0;
		const int r = itranslate(p, op);
		if (I.b.fail)
			break;
		if (r == 2)
			break;
		const uint32_t next = p + (uint32_t)ins_len(op);
		if (!r) {
			I.b.n = at;
			I.nstub = ns;
			call_op(op, p, next);
			drop_all();
		}
		p = next;
	}
	istubs();
	void *code = I.b.fail ? NULL : aj_code_put(&s_ij, &I.b);
	if (code) {
		*ij_slot(pc) = code;
		if (pc >= IJ_LIMIT) {
			s_ij_ram++;
			for (uint32_t w = (pc & 0xfffff) >> 2; w < ((p & 0xfffff) + 8) >> 2 && w < 0x100000 / 4; w++)   // (the last one's too)
				s_trap_word[w >> 5] |= 1u << (w & 31);
		}
	} else if (I.b.fail) {
		rbx_log("i960: block at %x not translated", (unsigned)pc);
		s_ij_off = 1;
	} else
		s_ij_dirty = 1;          // (full: all of it again)
}

static void ij_flush(void)
{
	if (s_ij_ram) {
		if (++s_ij_ramflush == IJ_RAM_FLUSHES) {
			rbx_log("i960: the program in RAM keeps changing, not translated any more");
			s_ij_ramoff = 1;
			ij_untrap();
		}
		s_ij_ram = 0;
		memset(s_trap_word, 0, sizeof(s_trap_word));
	}
	s_ij.used = 0;
	memset(&I.b, 0, sizeof(I.b));
	I.b.w = s_ij_w;
	I.b.cap = IJ_STAGE;
	aj_push_r4_r11_lr(&I.b);
	iop(AJ_MOV, RST, 0, 1);
	iop(AJ_MOV, RBUS, 0, 2);
	iopi(AJ_AL, AJ_ADD, RWR, 2, (uint32_t)offsetof(i960_bus_t, wr));
	aj_ldr(&I.b, RIC, RST, IOFF(icount));
	aj_put(&I.b, 0xe12fff10u);       // bx r0
	const unsigned dyn = I.b.n;      // the pc in r0, the cycles taken off
	icmpi(RIC, 0);
	const unsigned d0 = aj_bcc(&I.b, AJ_LE);
	itsti(0, 3);
	const unsigned d2 = aj_bcc(&I.b, AJ_NE);
	iop(AJ_MOV, 1, 0, 0);
	icmpi(0, IJ_LIMIT);
	const unsigned rom = aj_bcc(&I.b, IC_LO);
	iopi(AJ_AL, AJ_SUB, 1, 1, 0x300000);
	iopi(AJ_AL, AJ_SUB, 2, 1, IJ_LIMIT);
	icmpi(2, s_ij_ramoff ? 0 : 0x100000);
	const unsigned d1 = aj_bcc(&I.b, IC_HS);
	aj_patch(&I.b, rom, I.b.n);
	aj_mov32(&I.b, 12, (uint32_t)(uintptr_t)s_ij_slot);
	iop(AJ_ADD, 12, 12, 1);
	aj_ldr(&I.b, 15, 12, 0);
	const unsigned none = I.b.n;     // r12: the slot of the pc
	aj_mov32(&I.b, 0, (uint32_t)(uintptr_t)s_ij_slot);
	iop(AJ_SUB, 0, 12, 0);
	icmpi(0, IJ_LIMIT);
	iopi(IC_HS, AJ_ADD, 0, 0, 0x300000);
	const unsigned out = I.b.n;
	aj_patch(&I.b, d0, out);
	aj_patch(&I.b, d1, out);
	aj_patch(&I.b, d2, out);
	aj_str(&I.b, 0, RST, IOFF(IP));
	aj_str(&I.b, RIC, RST, IOFF(icount));
	const unsigned leave = I.b.n;
	aj_pop_r4_r11_pc(&I.b);
	const unsigned jump = I.b.n;     // op, pc in r0, r1: the interpreter's, then on at the pc it leaves
	iop(AJ_MOV, 2, 0, RIC);
	aj_call(&I.b, (const void *)ij_jump);
	iop(AJ_MOV, RIC, 0, 0);
	icmpi(0, 0);
	aj_patch(&I.b, aj_bcc(&I.b, AJ_EQ), leave);
	aj_ldr(&I.b, 0, RST, IOFF(IP));
	aj_patch(&I.b, aj_bcc(&I.b, AJ_AL), dyn);
	const unsigned op8 = I.b.n;      // called with op, pc: back when the next instruction follows
	iopi(AJ_AL, AJ_ADD, 3, 1, 8);
	const unsigned o8 = aj_bcc(&I.b, AJ_AL);
	const unsigned op4 = I.b.n;
	iopi(AJ_AL, AJ_ADD, 3, 1, 4);
	aj_patch(&I.b, o8, I.b.n);
	aj_put(&I.b, 0xe92d5000u);       // push {r12, lr}
	iop(AJ_MOV, 2, 0, RIC);
	aj_call(&I.b, (const void *)ij_op);
	aj_put(&I.b, 0xe8bd5000u);       // pop {r12, lr}
	icmpi(0, 0);
	aj_patch(&I.b, aj_bcc(&I.b, AJ_EQ), leave);
	iop(AJ_MOV, RIC, 0, 0);
	aj_put(&I.b, 0xe12fff1eu);       // bx lr
	unsigned mem[2];                 // (called) a store, a load: ij_store's / ij_load's first three in r0-r2
	for (int i = 0; i < 2; i++) {
		mem[i] = I.b.n;
		aj_put(&I.b, 0xe92d5000u);
		iop(AJ_MOV, 3, 0, RIC);
		aj_call(&I.b, i ? (const void *)ij_load : (const void *)ij_store);
		aj_put(&I.b, 0xe8bd5000u);
		icmpi(0, 0);
		aj_patch(&I.b, aj_bcc(&I.b, AJ_EQ), leave);
		iop(AJ_MOV, RIC, 0, 0);
		aj_put(&I.b, 0xe12fff1eu);
	}
	uint32_t *p = (uint32_t *)aj_code_put(&s_ij, &I.b);
	if (!p) {
		s_ij_off = 1;
		return;
	}
	s_ij_enter = (void (*)(void *, i960_state *, i960_bus_t *))(void *)p;
	s_ij_dyn = p + dyn;
	s_ij_none = p + none;
	s_ij_exit = p + out;
	s_ij_leave = p + leave;
	s_ij_jump = p + jump;
	s_ij_op4 = p + op4;
	s_ij_st = p + mem[0];
	s_ij_ld = p + mem[1];
	s_ij_op8 = p + op8;
	for (uint32_t i = 0; i < IJ_SLOTS; i++)
		s_ij_slot[i] = s_ij_none;
	s_ij_dirty = 0;
}

// as far as the code goes from here; 0: the instruction at IP is the interpreter's
static int ij_run(void)
{
	if (s_ij_off) {
		if (s_ij_off < 0) {
			s_ij_off = 1;
			s_ij_slot = (void **)malloc(IJ_SLOTS * sizeof(*s_ij_slot));
			s_ij_w = (uint32_t *)malloc(IJ_STAGE * 4);
			s_ij_seen = (uint8_t *)calloc(0x10000, 1);
			if (s_ij_slot && s_ij_w && s_ij_seen && !getenv("RBX_NOI960JIT") && aj_code_init(&s_ij, IJ_CODE))
				s_ij_off = 0;
			s_ij_dirty = 1;
		}
		if (s_ij_off)
			return 0;
	}
	const uint32_t pc = i960.IP;
	if (!ij_ok(pc))
		return 0;
	if (s_ij_dirty)
		ij_flush();
	if (s_ij_off)
		return 0;
	if (*ij_slot(pc) == (void *)s_ij_none) {
		if (s_ij_cold && (pc - i960.PIP == 4 || pc - i960.PIP == 8))
			return 0;
		uint8_t *seen = &s_ij_seen[pc >> 2 & 0xffff];
		*seen += *seen < 255;
		if (*seen < IJ_WARM || (i960_jit_us > IJ_FRAME_US && *seen < IJ_HOT)) {
			s_ij_cold = 1;
			return 0;
		}
		const uint64_t t = rbx_clock_us();
		if (pc >= IJ_LIMIT && ij_trap(pc) + ij_trap(pc + IJ_MAXINS * 8)) {
			ij_flush();
			if (s_ij_off || !ij_ok(pc))
				return 0;
		}
		icompile(pc);
		i960_jit_us += (unsigned)(rbx_clock_us() - t);
		i960_jit_n++;
		if (s_ij_dirty || s_ij_off)
			return 0;
	}
	s_ij_cold = 0;
	s_ij_enter(*ij_slot(pc), &i960, i960_bus);
	return 1;
}
static void ij_exit(void)
{
	ij_untrap();
	memset(s_trap_word, 0, sizeof(s_trap_word));
	s_ij_ram = s_ij_ramflush = 0;
	s_ij_ramoff = 0;
	free(s_ij_slot);
	free(s_ij_w);
	free(s_ij_seen);
	s_ij_seen = NULL;
	s_ij_cold = 0;
	s_ij_slot = NULL;
	s_ij_w = NULL;
	s_ij_off = -1;
	s_ij_dirty = 1;
	s_ij.base = NULL;            // (the frontend's block is handed out again to the next game)
	s_ij.none = 0;
}
#undef IOFF
#undef IREG
