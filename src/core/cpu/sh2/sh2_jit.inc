/*  SH-2 JIT (ADR-375): guest SH-2 code translated to host ARM code (included by sh2.c; ARM hosts with executable
    memory from the frontend, rbx_jit_alloc). The instruction semantics and the cycle counts are the interpreter's
    (sh2.c: MAME 0.289 src/devices/cpu/sh sh.cpp, sh2.cpp, BSD-3-Clause, copyright-holders: David Haywood, Juergen
    Buchmueller, R. Belmont): every instruction done in the interpreter's order, its accesses through the page tables
    directly, else through the interpreter's slow paths (cpu_slow_*) with c->pc and c->icount as its SYNC leaves them.
    The design is the SH-3 JIT's (sh3_jit.inc, ADR-043: block table, hooked code pages, the run loop with the
    interpreter's JX exits); its code is not shared, as the SH-3's timing (MAME's DRC update points, the cache model)
    is not the SH-2 interpreter's (one cycle an instruction plus its extras, the slice's end tested after each).
    This file is part of ReBOX. GPL-2.0-or-later.

    A block is the guest code from a pc up to an unconditional delayed transfer (and its slot), an instruction left to
    the interpreter (RTE, TRAPA, SLEEP, LDC SR, LDC.L SR, an illegal one, a BT / BF / BRA to one of the driver's idle
    loops, a transfer whose slot is one of these, a transfer or in the next page), the end of its 4 KB page or
    S2J_MAX_INSNS instructions. A conditional branch not taken goes on in the block, a taken one leaves it (a BT/S /
    BF/S after its slot). A block runs only when the cycles left are more than the most it can take (maxcost, tested at
    its start: else the interpreter runs the slice's rest), so the interpreter's end-of-slice test after each
    instruction never fires inside it and is done at its exits. An access's slow path (a C call that may change
    icount, raise an interrupt test, end the slice or write over translated code) leaves the block after that
    instruction unless the cycles left still cover the block's rest and nothing is to be tested (the host Z flag from
    the slow path: beq to the exit). Exits to a known pc are chained (a branch patched to the next block's start, its
    maxcost test there).
    Code in host memory that the CPU can write (RAM) is translated too: its page loses its write table entry (the
    writes, the DMA's and the idle hook's included, come to s2j_write through the slow paths) and a write over a
    translated 4-byte granule throws all blocks away. Pages with no read entry (the callbacks) are left to the
    interpreter, as is the fetch-only area above 0x40000000 (op_hi, CPS3's cache RAM) and everything while a fetch trace
    is on. The fetch-only area op_lo (CPS3's decrypted flash) is translated from its words, as the interpreter fetches
    them. sh2_map throws the blocks away only when code or a folded literal came from a page of its range
    (s_jdep); the blocks read data through the page table as it is when they run. A CPU with idle_dyn (CPS3's idle
    rounds learnt as it runs) keeps its blocks when idle_pc changes: a backward BT / BF taken or BRA tests its target
    against idle_pc and, when it is one, leaves before the transfer for the interpreter to take it (its idle call).
    Host registers in a block: r4 = c, r5 = icount (the block's entry value; the cycles counted off at the exits),
    r6 = c->rd, r7 = c->wr; the guest registers stay in the state, the block's 4 most used ones (SR too) also in
    r8-r11, written through (RBX_SH2_JITRC=0: none). Exits to a pc known only at run time look it up in the block
    table in the shared code (s_jc_dlook), the run loop only on a miss. */

#undef N
#undef M
#undef RN
#undef RM

#include "../../rbx.h"
#include <stdlib.h>
#include <stdio.h>

#define S2J_TAB_BITS 12      // (sets of the block table, 4 ways each)
#define S2J_HOT_BITS 12
#define S2J_HOT_N 4          // (visits of a pc before its block is made)
#define S2J_MAX_INSNS 48
#define S2J_BUF 16384        // (staging words of one block)
#define S2J_MAXP 512         // (hooked pages)
#define S2J_MAXD 512         // (cold stubs of one block)

#define S2J_NONE ((const uint32_t *)(uintptr_t)1)   // (a table entry: the pc left to the interpreter)

typedef uint32_t (*s2j_enter_fn)(sh2_t *c, const uint32_t *blk);

static uint32_t *s_jc;                  // executable (NULL: none yet)
static int s_jc_none;
static unsigned s_jc_size, s_jc_used, s_jc_srw;   // words (the first s_jc_srw: the shared routines)
static unsigned s_jc_exit;              // (the shared exit's word)
static unsigned s_jc_dlook;             // (the shared lookup of the block at r0 = c->pc: s2j_find's table, no visit count)
static struct s2j_ent { uint32_t pc; const uint32_t *fn; } (*s_jtab)[4];
static uint8_t *s_jnext;
static struct s2j_hot { uint32_t pc, n; } *s_jhot;
static uint32_t *s_jb;                  // (the staging buffer)
static unsigned s_jn;
static int s_jfail;
static int s_jon = -1;                  // (-1: RBX_SH2_NOJIT not read yet)
static int s_jstat;                     // RBX_SH2_JITSTAT=1: counts at the release
static sh2_t *s_jcpu;                   // (the CPU the blocks are made for)
static uint32_t s_jidle[4];             // (its idle_pc the blocks were made with)
static volatile uint32_t s_jflushed;    // (set by a flush: the running block leaves after its instruction)
static uint32_t *s_jslot;               // (a chain slot to patch with a branch to the block at c->pc)
static uint32_t s_jnpg, s_jpg[S2J_MAXP];
static uint8_t *s_jhost[S2J_MAXP];
static uint8_t (*s_jbits)[128];         // (the hooked pages' translated 4-byte granules)
static uint8_t *s_jdep;                 // (by page, a bit each: code or a literal read from it at translation, sh2_map
                                        // of it throws the blocks away)
static uint64_t s_jn_blk, s_jn_none, s_jn_flush, s_jn_wflush, s_jn_full, s_jn_runs, s_jn_bail, s_jn_interp, s_jn_irq, s_jn_idle;

#define OFS(f) ((int)offsetof(sh2_t, f))
#define OREG(n) (OFS(r) + 4 * (int)(n))
#define OPN(op) (((op) >> 8) & 15)
#define OPM(op) (((op) >> 4) & 15)

enum { C_EQ = 0, C_NE = 1, C_CS = 2, C_CC = 3, C_HI = 8, C_LS = 9, C_GE = 10, C_LT = 11, C_GT = 12, C_LE = 13, C_AL = 14 };
enum { D_AND = 0, D_EOR = 1, D_SUB = 2, D_RSB = 3, D_ADD = 4, D_TST = 8, D_CMP = 10, D_CMN = 11, D_ORR = 12, D_MOV = 13,
       D_BIC = 14, D_MVN = 15 };
enum { SH_LSL = 0, SH_LSR = 1, SH_ASR = 2, SH_ROR = 3 };

/***************************************************************************
    emission
***************************************************************************/

static inline void E(uint32_t w)
{
	if (s_jn < S2J_BUF)
		s_jb[s_jn++] = w;
	else
		s_jfail = 1;
}

static int enc_imm(uint32_t v, uint32_t *e)
{
	for (uint32_t r = 0; r < 16; r++) {
		const uint32_t x = r ? (v << (2 * r)) | (v >> (32 - 2 * r)) : v;
		if (x < 256) {
			*e = r << 8 | x;
			return 1;
		}
	}
	return 0;
}
static void e_dpi(int cond, int opc, int s, int rd, int rn, uint32_t v)
{
	uint32_t e;
	if (!enc_imm(v, &e)) {
		s_jfail = 1;
		return;
	}
	E((uint32_t)cond << 28 | 0x02000000u | (uint32_t)opc << 21 | (uint32_t)s << 20 | (uint32_t)rn << 16 | (uint32_t)rd << 12 | e);
}
static void e_dpr(int cond, int opc, int s, int rd, int rn, int rm, int type, int sh)
{
	E((uint32_t)cond << 28 | (uint32_t)opc << 21 | (uint32_t)s << 20 | (uint32_t)rn << 16 | (uint32_t)rd << 12 |
	  (uint32_t)(sh & 31) << 7 | (uint32_t)type << 5 | (uint32_t)rm);
}
static void e_mov(int rd, int rm) { e_dpr(C_AL, D_MOV, 0, rd, 0, rm, 0, 0); }
static void e_imm(int rd, uint32_t v)
{
	uint32_t e;
	if (enc_imm(v, &e))
		E(0xe3a00000u | (uint32_t)rd << 12 | e);
	else if (enc_imm(~v, &e))
		E(0xe3e00000u | (uint32_t)rd << 12 | e);
	else {
		E(0xe3000000u | (v >> 12 & 0xf) << 16 | (uint32_t)rd << 12 | (v & 0xfff));   // movw
		if (v >> 16)
			E(0xe3400000u | (v >> 28 & 0xf) << 16 | (uint32_t)rd << 12 | (v >> 16 & 0xfff));   // movt
	}
}
// rd = rn + v (rn != 12 when v needs r12)
static void e_addi(int rd, int rn, int32_t v)
{
	uint32_t e;
	if (v == 0) {
		if (rd != rn)
			e_mov(rd, rn);
	} else if (enc_imm((uint32_t)v, &e))
		E(0xe2800000u | (uint32_t)rn << 16 | (uint32_t)rd << 12 | e);
	else if (enc_imm(0u - (uint32_t)v, &e))
		E(0xe2400000u | (uint32_t)rn << 16 | (uint32_t)rd << 12 | e);
	else {
		e_imm(12, (uint32_t)v);
		e_dpr(C_AL, D_ADD, 0, rd, rn, 12, 0, 0);
	}
}
static void e_ldst(int load, int rt, int rn, int off)
{
	if (off < -4095 || off > 4095) {
		s_jfail = 1;
		return;
	}
	E(0xe5000000u | (off >= 0 ? 1u << 23 : 0) | (uint32_t)load << 20 | (uint32_t)rn << 16 | (uint32_t)rt << 12 |
	  (uint32_t)(off >= 0 ? off : -off));
}
#define e_ldr(rt, rn, off) e_ldst(1, rt, rn, off)
#define e_str(rt, rn, off) e_ldst(0, rt, rn, off)
// guest registers: R0-R15, 16 = SR. A block's most used ones are also in host registers r8-r11 (s_jcr: the host
// register, 0 = none), written through: the state always has their values, the host copies are loaded at the block's
// start and again after a C call that may change them
static int s_jcr[17];
static int s_jrc;   // RBX_SH2_JITRC=0: no register copies (testing)
static int goff(unsigned n) { return n == 16 ? OFS(sr) : OREG(n); }
static void e_ldg(int h, unsigned n)
{
	if (s_jcr[n]) {
		if (s_jcr[n] != h)
			e_mov(h, s_jcr[n]);
	} else
		e_ldr(h, 4, goff(n));
}
static void e_stg(int h, unsigned n)
{
	e_str(h, 4, goff(n));
	if (s_jcr[n] && s_jcr[n] != h)
		e_mov(s_jcr[n], h);
}
// a guest register to read: its host copy, else loaded into tmp
static int g_rd(unsigned n, int tmp)
{
	if (s_jcr[n])
		return s_jcr[n];
	e_ldr(tmp, 4, goff(n));
	return tmp;
}
// the register to compute a guest register's new value in (its host copy, else tmp), then g_wr to store it
static int g_dst(unsigned n, int tmp) { return s_jcr[n] ? s_jcr[n] : tmp; }
static void g_wr(int h, unsigned n) { e_stg(h, n); }
// the host copies loaded again (after a C call that may have changed the state)
static void e_reload(void)
{
	for (unsigned n = 0; n < 17; n++)
		if (s_jcr[n])
			e_ldr(s_jcr[n], 4, goff(n));
}
static void e_ubfx(int rd, int rn, int lsb, int width)
{
	E(0xe7e00050u | (uint32_t)(width - 1) << 16 | (uint32_t)rd << 12 | (uint32_t)lsb << 7 | (uint32_t)rn);
}
static void e_ext(uint32_t base, int rd, int rm) { E(base | (uint32_t)rd << 12 | (uint32_t)rm); }
#define X_SXTB 0xe6af0070u
#define X_SXTH 0xe6bf0070u
#define X_UXTB 0xe6ef0070u
#define X_UXTH 0xe6ff0070u
static unsigned e_bcc(int cond)
{
	E((uint32_t)cond << 28 | 0x0a000000u);
	return s_jn - 1;
}
static void j_patch(unsigned at, unsigned to)
{
	if (at < s_jn)
		s_jb[at] = (s_jb[at] & 0xff000000u) | ((uint32_t)((int)to - (int)at - 2) & 0x00ffffffu);
}
// a branch to a word of the code memory (the shared routines)
static void e_babs(int cond, unsigned word)
{
	const int off = (int)word - (int)(s_jc_used + s_jn) - 2;
	E((uint32_t)cond << 28 | 0x0a000000u | ((uint32_t)off & 0x00ffffffu));
}
static void e_call(const void *f)
{
	e_imm(12, (uint32_t)(uintptr_t)f);
	E(0xe12fff3cu);   // blx r12
}
// the T bit as the host condition cc says (flags kept)
static void e_sett(int cc)
{
	const int s = g_rd(16, 1), d = g_dst(16, 1);
	e_dpi(C_AL, D_BIC, 0, d, s, 1);
	e_dpi(cc, D_ORR, 0, d, d, 1);
	g_wr(d, 16);
}
// the T bit = r2 (0 or 1)
static void e_sett_r2(void)
{
	const int s = g_rd(16, 1), d = g_dst(16, 1);
	e_dpi(C_AL, D_BIC, 0, d, s, 1);
	e_dpr(C_AL, D_ORR, 0, d, d, 2, 0, 0);
	g_wr(d, 16);
}

/***************************************************************************
    slow paths and helpers (called from the blocks)
***************************************************************************/

// the block goes on after an instruction with a C call: no interrupt to test, no flush, the cycles still cover its rest
static inline uint32_t s2j_go(const sh2_t *c, int32_t rem)
{
	return !c->test_irq && !s_jflushed && c->icount > rem;
}
static uint64_t s2j_r8(sh2_t *c, uint32_t a, int32_t rem)
{
	const uint32_t v = (uint32_t)(int32_t)(int8_t)cpu_slow_r8(c, a);
	return v | (uint64_t)s2j_go(c, rem) << 32;
}
static uint64_t s2j_r16(sh2_t *c, uint32_t a, int32_t rem)
{
	const uint32_t v = (uint32_t)(int32_t)(int16_t)cpu_slow_r16(c, a);
	return v | (uint64_t)s2j_go(c, rem) << 32;
}
static uint64_t s2j_r32(sh2_t *c, uint32_t a, int32_t rem)
{
	const uint32_t v = cpu_slow_r32(c, a);
	return v | (uint64_t)s2j_go(c, rem) << 32;
}
static uint32_t s2j_w8(sh2_t *c, uint32_t a, uint32_t v, int32_t rem) { cpu_slow_w8(c, a, v); return s2j_go(c, rem); }
static uint32_t s2j_w16(sh2_t *c, uint32_t a, uint32_t v, int32_t rem) { cpu_slow_w16(c, a, v); return s2j_go(c, rem); }
static uint32_t s2j_w32(sh2_t *c, uint32_t a, uint32_t v, int32_t rem) { cpu_slow_w32(c, a, v); return s2j_go(c, rem); }

#define JSETT(cond) do { if (cond) c->sr |= SH_T; else c->sr &= ~SH_T; } while (0)

// the instructions with accesses done by C (the interpreter's handlers): the go flag back
static uint32_t s2j_tas(sh2_t *c, uint32_t op, int32_t rem)
{
	const uint32_t ea = c->r[OPN(op)];
	const uint32_t t = RB(c, ea);
	JSETT(t == 0);
	WB(c, ea, t | 0x80);
	c->icount -= 3;
	return s2j_go(c, rem);
}
static uint32_t s2j_tstb(sh2_t *c, uint32_t op, int32_t rem)
{
	const uint32_t v = RB(c, c->gbr + c->r[0]);
	JSETT(((op & 0xff) & v) == 0);
	c->icount -= 2;
	return s2j_go(c, rem);
}
static uint32_t s2j_andb(sh2_t *c, uint32_t op, int32_t rem)
{
	const uint32_t ea = c->gbr + c->r[0];
	const uint32_t v = RB(c, ea);
	WB(c, ea, (op & 0xff) & v);
	c->icount -= 2;
	return s2j_go(c, rem);
}
static uint32_t s2j_xorb(sh2_t *c, uint32_t op, int32_t rem)
{
	const uint32_t ea = c->gbr + c->r[0];
	const uint32_t v = RB(c, ea);
	WB(c, ea, v ^ (op & 0xff));
	c->icount -= 2;
	return s2j_go(c, rem);
}
static uint32_t s2j_orb(sh2_t *c, uint32_t op, int32_t rem)
{
	const uint32_t ea = c->gbr + c->r[0];
	const uint32_t v = RB(c, ea);
	WB(c, ea, v | (op & 0xff));
	return s2j_go(c, rem);
}
static uint32_t s2j_macl(sh2_t *c, uint32_t op, int32_t rem) { op_mac_l(c, OPM(op), OPN(op)); return s2j_go(c, rem); }
static uint32_t s2j_macw(sh2_t *c, uint32_t op, int32_t rem) { op_mac_w(c, OPM(op), OPN(op)); return s2j_go(c, rem); }

// the ALU instructions done by C (no access, no cycle of their own)
static void s2j_addc(sh2_t *c, uint32_t op)
{
	const uint32_t n = OPN(op), m = OPM(op);
	const uint32_t tmp1 = c->r[n] + c->r[m], tmp0 = c->r[n];
	c->r[n] = tmp1 + (c->sr & SH_T);
	JSETT(tmp0 > tmp1);
	if (tmp1 > c->r[n]) c->sr |= SH_T;
}
static void s2j_subc(sh2_t *c, uint32_t op)
{
	const uint32_t n = OPN(op), m = OPM(op);
	const uint32_t tmp1 = c->r[n] - c->r[m], tmp0 = c->r[n];
	c->r[n] = tmp1 - (c->sr & SH_T);
	JSETT(tmp0 < tmp1);
	if (tmp1 < c->r[n]) c->sr |= SH_T;
}
static void s2j_subv(sh2_t *c, uint32_t op)
{
	const uint32_t n = OPN(op), m = OPM(op);
	const int32_t dest = (c->r[n] >> 31) & 1;
	const int32_t src = ((c->r[m] >> 31) & 1) + dest;
	c->r[n] -= c->r[m];
	const int32_t ans = ((c->r[n] >> 31) & 1) + dest;
	JSETT(src == 1 && ans == 1);
}
static void s2j_addv(sh2_t *c, uint32_t op)
{
	const uint32_t n = OPN(op), m = OPM(op);
	const int32_t dest = (c->r[n] >> 31) & 1;
	const int32_t src = ((c->r[m] >> 31) & 1) + dest;
	c->r[n] += c->r[m];
	const int32_t ans = ((c->r[n] >> 31) & 1) + dest;
	if (src != 1) JSETT(ans == 1); else c->sr &= ~SH_T;
}
static void s2j_negc(sh2_t *c, uint32_t op)
{
	const uint32_t t = c->r[OPM(op)];
	c->r[OPN(op)] = 0u - t - (c->sr & SH_T);
	JSETT(t || (c->sr & SH_T));
}
static void s2j_cmpstr(sh2_t *c, uint32_t op)
{
	const uint32_t t = c->r[OPN(op)] ^ c->r[OPM(op)];
	if ((t >> 24) && ((t >> 16) & 0xff) && ((t >> 8) & 0xff) && (t & 0xff))
		c->sr &= ~SH_T;
	else
		c->sr |= SH_T;
}
static void s2j_div1(sh2_t *c, uint32_t op) { op_div1(c, OPM(op), OPN(op)); }

/***************************************************************************
    tables, hooked pages, flush
***************************************************************************/

static void s2j_tables_clear(void)
{
	if (s_jtab) {
		memset(s_jtab, 0, sizeof(*s_jtab) << S2J_TAB_BITS);
		memset(s_jnext, 0, 1u << S2J_TAB_BITS);
	}
	if (s_jhot)
		memset(s_jhot, 0, sizeof(*s_jhot) << S2J_HOT_BITS);
	s_jc_used = s_jc_srw;
	s_jslot = NULL;
}

// the hooks dropped (put_back: the CPU's write entries restored), all blocks gone
static void s2j_drop(int put_back)
{
	for (uint32_t k = 0; k < s_jnpg; k++) {
		if (put_back && s_jcpu)
			s_jcpu->wr[s_jpg[k]] = s_jhost[k];
		if (s_s2j_hook)
			s_s2j_hook[s_jpg[k]] = 0;
	}
	if (s_jbits && s_jnpg)
		memset(s_jbits, 0, (size_t)s_jnpg * sizeof(*s_jbits));
	if (s_jdep)
		memset(s_jdep, 0, SH2_PAGES / 8);
	s_jnpg = 0;
	s2j_tables_clear();
	s_jflushed = 1;
	s_jn_flush++;
	sh2_jit_nflush++;
}

static void s2j_invalidate(sh2_t *c)
{
	if (s_jcpu == c)
		s2j_drop(1);
}

// sh2_map of [start, end]: the blocks thrown away when one of its pages gave code or a literal to them (other pages:
// the blocks read their data through the page table as it is at run time)
static void s2j_map_change(sh2_t *c, uint32_t start, uint32_t end)
{
	if (s_jcpu != c)
		return;
	if (!s_jdep) {
		s2j_drop(1);
		return;
	}
	for (uint32_t pg = PAGE(start); pg <= PAGE(end); pg++)
		if ((s_jdep[pg >> 3] >> (pg & 7)) & 1) {
			s2j_drop(1);
			return;
		}
}
static inline void s2j_dep(uint32_t a) { const uint32_t pg = PAGE(a); s_jdep[pg >> 3] |= (uint8_t)(1u << (pg & 7)); }

static void s2j_forget(sh2_t *c)
{
	if (s_jcpu == c) {
		s2j_drop(0);
		s_jcpu = NULL;
	}
}

static uint8_t *s2j_hooked_host(const sh2_t *c, uint32_t pg)
{
	if (s_jcpu != c || !s_s2j_hook || !s_s2j_hook[pg])
		return NULL;
	return s_jhost[s_s2j_hook[pg] - 1];
}

// a write to a page with translated code (a masked): over a translated granule, the blocks go
static void s2j_write(sh2_t *c, uint32_t a, uint32_t v, int size)
{
	const uint32_t pg = PAGE(a), k = s_s2j_hook[pg] - 1u, g = (a & 0xfff) >> 2;
	uint8_t *p = s_jhost[k];
	if ((s_jbits[k][g >> 3] >> (g & 7)) & 1) {
		s_jn_wflush++;
		s2j_invalidate(c);
	}
	if (size == 4)
		*(uint32_t *)(p + (a & 0xffc)) = v;
	else if (size == 2)
		*(uint16_t *)(p + ((a & 0xffe) ^ 2)) = (uint16_t)v;
	else
		p[(a & 0xfff) ^ 3] = (uint8_t)v;
}

// the page of masked address a hooked (its writes through s2j_write), granule of a marked; 0: no room
static int s2j_hook(sh2_t *c, uint32_t a)
{
	const uint32_t pg = PAGE(a), g = (a & 0xfff) >> 2;
	uint32_t k;
	if (s_s2j_hook[pg])
		k = s_s2j_hook[pg] - 1u;
	else {
		if (!c->wr[pg])
			return 1;   // (not writable through the tables: nothing to hook)
		if (s_jnpg >= S2J_MAXP)
			return 0;
		k = s_jnpg++;
		s_jpg[k] = pg;
		s_jhost[k] = c->wr[pg];
		c->wr[pg] = NULL;
		s_s2j_hook[pg] = (uint16_t)(k + 1);
	}
	s_jbits[k][g >> 3] |= (uint8_t)(1u << (g & 7));
	return 1;
}

/***************************************************************************
    the translator
***************************************************************************/

// cycles of an instruction (the interpreter's: one plus its extras), as it goes on in the block / at most
static int s2j_cost(int h)
{
	switch (h) {
	case H_BSRF: case H_BRAF: case H_RTS: case H_JSR: case H_BRA: case H_BSR:
	case H_MULL: case H_DMULU: case H_DMULS: case H_STCM_SR: case H_STCM_GBR: case H_STCM_VBR:
		return 2;
	case H_LDCM_GBR: case H_LDCM_VBR: case H_ORI:
		return 3;
	case H_TAS: case H_TSTB: case H_ANDB: case H_XORB: case H_MACL: case H_MACW: case H_ORB:
		return 1;   // (the extras counted off by the helper itself)
	default:
		return 1;
	}
}
static int s2j_maxcost(int h)
{
	switch (h) {
	case H_BT: case H_BF: return 3;
	case H_BTS: case H_BFS: return 2;
	case H_TAS: return 4;
	case H_TSTB: case H_ANDB: case H_XORB: case H_MACL: case H_MACW: return 3;
	default: return s2j_cost(h);
	}
}
static int s2j_untranslated(int h)
{
	return h == H_ILLEGAL || h == H_SLEEP || h == H_RTE || h == H_TRAPA || h == H_LDC_SR || h == H_LDCM_SR;
}
static int s2j_is_branch(int h)
{
	return h == H_BT || h == H_BF || h == H_BTS || h == H_BFS || h == H_BRA || h == H_BSR || h == H_JMP || h == H_JSR ||
	       h == H_RTS || h == H_BRAF || h == H_BSRF || h == H_RTE || h == H_TRAPA;
}
static int s2j_pcrel(int h) { return h == H_MOVA || h == H_MOVW_I || h == H_MOVL_I; }
static int s2j_is_idle(const sh2_t *c, uint32_t t)
{
	return t == c->idle_pc[0] || t == c->idle_pc[1] || t == c->idle_pc[2] || t == c->idle_pc[3];
}

// the cold code made after the block's hot code
enum { K_SLOWR, K_SLOWW, K_EXITK, K_TAKEN, K_TAKENS, K_BAIL, K_IDLE };
typedef struct {
	uint8_t kind, size, pcdyn, idle;
	uint16_t j1, j2, back;
	uint32_t pcv, target, op, a, slotop;
	int32_t pend, rem, cyc;
} s2j_def;
static s2j_def s_jdef[S2J_MAXD];
static unsigned s_jnd;
static s2j_def *s2j_defer(int kind)
{
	if (s_jnd >= S2J_MAXD) {
		s_jfail = 1;
		static s2j_def dummy;
		return &dummy;
	}
	s2j_def *d = &s_jdef[s_jnd++];
	memset(d, 0, sizeof(*d));
	d->kind = (uint8_t)kind;
	return d;
}

// the instruction being made: its pc as the interpreter has it (pcv, or the state's when pcdyn: a dynamic delayed
// transfer's slot), the cycles before it in this path (pend), the most the block's rest can take (rem), a slot (no exit)
static uint32_t s_jpcv;
static int s_jpcdyn, s_jslotm;
static int32_t s_jpend, s_jrem;
static uint32_t s_ja;   // (its address)

// an access: address in r0 (a store's value in r1), a load's value in r0 sign-extended after; the slow path in the
// cold code (flags: Z set when the block is to leave after this instruction)
static void e_access(int store, int size)
{
	e_dpi(C_AL, D_TST, 1, 0, 0, 0xd0000000u);    // tst r0, #0xd0000000 (CPU_FAST)
	const unsigned j1 = e_bcc(C_NE);
	e_ubfx(2, 0, 12, 15);
	E(0xe7900102u | (uint32_t)(store ? 7 : 6) << 16 | 2u << 12);   // ldr r2, [r6|r7, r2, lsl #2]
	e_dpi(C_AL, D_CMP, 1, 0, 2, 0);              // cmp r2, #0
	const unsigned j2 = e_bcc(C_EQ);
	if (size == 4) {
		e_ubfx(3, 0, 2, 10);
		E((store ? 0xe7821103u : 0xe7920103u));  // str r1, [r2, r3, lsl #2] / ldr r0, [r2, r3, lsl #2]
	} else if (size == 2) {
		e_dpi(C_AL, D_EOR, 0, 3, 0, 2);
		e_ubfx(3, 3, 0, 12);
		e_dpi(C_AL, D_BIC, 0, 3, 3, 1);
		E(store ? 0xe18210b3u : 0xe19200f3u);    // strh r1, [r2, r3] / ldrsh r0, [r2, r3]
	} else {
		e_ubfx(3, 0, 0, 12);
		e_dpi(C_AL, D_EOR, 0, 3, 3, 3);
		E(store ? 0xe7c21003u : 0xe19200d3u);    // strb r1, [r2, r3] / ldrsb r0, [r2, r3]
	}
	s2j_def *d = s2j_defer(store ? K_SLOWW : K_SLOWR);
	d->size = (uint8_t)size;
	d->j1 = (uint16_t)j1;
	d->j2 = (uint16_t)j2;
	d->back = (uint16_t)s_jn;
	d->pcv = s_jpcv;
	d->pcdyn = (uint8_t)s_jpcdyn;
	d->pend = s_jpend;
	d->rem = s_jrem;
}

// after an instruction with a slow path: leave when it said so, at the next pc (a slot's: the transfer's target, not
// chained, so that the run loop sees what the slow path left)
static void e_after(int cost)
{
	s2j_def *d = s2j_defer(K_EXITK);
	d->j1 = (uint16_t)e_bcc(C_EQ);
	d->target = s_jslotm ? s_jpcv : s_ja + 2;
	d->pcdyn = (uint8_t)(s_jslotm && s_jpcdyn);
	d->cyc = s_jpend + cost;
}

// a helper with accesses: (c, op, rem) -> go, with c->pc and c->icount synced
static void e_memhelper(const void *f, uint32_t op, int cost)
{
	if (!s_jpcdyn) {
		e_imm(12, s_jpcv);
		e_str(12, 4, OFS(pc));
	}
	e_addi(12, 5, -s_jpend);
	e_str(12, 4, OFS(icount));
	e_mov(0, 4);
	e_imm(1, op);
	e_imm(2, (uint32_t)s_jrem);
	e_call(f);
	e_reload();
	e_ldr(5, 4, OFS(icount));
	e_addi(5, 5, s_jpend);
	e_dpi(C_AL, D_CMP, 1, 0, 0, 0);   // cmp r0, #0 (go)
	e_after(cost);
}
static void e_alu_helper(void (*f)(sh2_t *, uint32_t), uint32_t op)
{
	e_mov(0, 4);
	e_imm(1, op);
	e_call((const void *)f);
	e_reload();
}

// a literal (MOV.W / MOV.L @(disp,PC)) known at translation: its page read-only host memory (no write entry, not hooked)
static int s2j_lit(sh2_t *c, uint32_t la, int size, uint32_t *v)
{
	if (!CPU_FAST(la))
		return 0;
	const uint32_t pg = PAGE(la);
	const uint8_t *p = c->rd[pg];
	if (!p || c->wr[pg] || s_s2j_hook[pg])
		return 0;
	s2j_dep(la);
	if (size == 4)
		*v = *(const uint32_t *)(p + (la & 0xffc));
	else
		*v = (uint32_t)(int32_t)(int16_t)*(const uint16_t *)(p + ((la & 0xffe) ^ 2));
	return 1;
}

// one instruction other than a transfer: returns the cycles it adds to pend; P = the pc as the interpreter has it
static int s2j_insn(sh2_t *c, uint32_t op, int h)
{
	const unsigned n = OPN(op), m = OPM(op);
	const uint32_t P = s_jpcv;
	const int cost = s2j_cost(h);
	switch (h) {
	// ---- moves, ALU
	case H_MOV: g_wr(g_rd(m, 0), n); break;
	case H_MOVI: { const int d = g_dst(n, 0); e_imm(d, (uint32_t)(int32_t)(int8_t)op); g_wr(d, n); break; }
	case H_ADD: case H_SUB: case H_AND: case H_OR: case H_XOR: {
		const int opc = h == H_ADD ? D_ADD : h == H_SUB ? D_SUB : h == H_AND ? D_AND : h == H_OR ? D_ORR : D_EOR;
		const int a = g_rd(n, 0), b = g_rd(m, 1), d = g_dst(n, 0);
		e_dpr(C_AL, opc, 0, d, a, b, 0, 0);
		g_wr(d, n);
		break;
	}
	case H_ADDI: { const int a = g_rd(n, 0), d = g_dst(n, 0); e_addi(d, a, (int8_t)op); g_wr(d, n); break; }
	case H_ANDI: case H_XORI: case H_ORI: {
		const int a = g_rd(0, 0), d = g_dst(0, 0);
		e_dpi(C_AL, h == H_ANDI ? D_AND : h == H_XORI ? D_EOR : D_ORR, 0, d, a, op & 0xff);
		g_wr(d, 0);
		break;
	}
	case H_TST: { const int a = g_rd(n, 0), b = g_rd(m, 2); e_dpr(C_AL, D_TST, 1, 0, a, b, 0, 0); e_sett(C_EQ); break; }
	case H_TSTI: e_dpi(C_AL, D_TST, 1, 0, g_rd(0, 0), op & 0xff); e_sett(C_EQ); break;
	case H_CMPEQ: case H_CMPHS: case H_CMPGE: case H_CMPHI: case H_CMPGT: {
		const int a = g_rd(n, 0), b = g_rd(m, 2);
		e_dpr(C_AL, D_CMP, 1, 0, a, b, 0, 0);
		e_sett(h == H_CMPEQ ? C_EQ : h == H_CMPHS ? C_CS : h == H_CMPGE ? C_GE : h == H_CMPHI ? C_HI : C_GT);
		break;
	}
	case H_CMPIM: {
		const int32_t v = (int8_t)op;
		const int a = g_rd(0, 0);
		if (v >= 0) e_dpi(C_AL, D_CMP, 1, 0, a, (uint32_t)v);
		else e_dpi(C_AL, D_CMN, 1, 0, a, (uint32_t)-v);
		e_sett(C_EQ);
		break;
	}
	case H_CMPPZ: case H_CMPPL:
		e_dpi(C_AL, D_CMP, 1, 0, g_rd(n, 0), 0);
		e_sett(h == H_CMPPZ ? C_GE : C_GT);
		break;
	case H_DT: {
		const int a = g_rd(n, 0), d = g_dst(n, 0);
		e_dpi(C_AL, D_SUB, 1, d, a, 1);
		g_wr(d, n);
		e_sett(C_EQ);
		break;
	}
	case H_NOT: case H_NEG: case H_EXTUB: case H_EXTUW: case H_EXTSB: case H_EXTSW: case H_SWAPW: {
		const int s = g_rd(m, 1), d = g_dst(n, 0);
		if (h == H_NOT) e_dpr(C_AL, D_MVN, 0, d, 0, s, 0, 0);
		else if (h == H_NEG) e_dpi(C_AL, D_RSB, 0, d, s, 0);
		else if (h == H_SWAPW) e_dpr(C_AL, D_MOV, 0, d, 0, s, SH_ROR, 16);
		else e_ext(h == H_EXTUB ? X_UXTB : h == H_EXTUW ? X_UXTH : h == H_EXTSB ? X_SXTB : X_SXTH, d, s);
		g_wr(d, n);
		break;
	}
	case H_SWAPB:   // (v & 0xffff0000) | (v & 0xff) << 8 | (v >> 8 & 0xff)
		e_ldg(1, m);
		e_ubfx(2, 1, 8, 8);
		e_ext(X_UXTB, 0, 1);
		e_dpr(C_AL, D_ORR, 0, 0, 2, 0, SH_LSL, 8);
		e_dpr(C_AL, D_MOV, 0, 3, 0, 1, SH_LSR, 16);
		e_dpr(C_AL, D_ORR, 0, 0, 0, 3, SH_LSL, 16);
		e_stg(0, n);
		break;
	case H_XTRCT:
		e_ldg(0, n);
		e_ldg(1, m);
		e_dpr(C_AL, D_MOV, 0, 0, 0, 0, SH_LSR, 16);
		e_dpr(C_AL, D_ORR, 0, 0, 0, 1, SH_LSL, 16);
		e_stg(0, n);
		break;
	case H_SHLL2: case H_SHLL8: case H_SHLL16: case H_SHLR2: case H_SHLR8: case H_SHLR16: {
		const int sh = (h == H_SHLL2 || h == H_SHLR2) ? 2 : (h == H_SHLL8 || h == H_SHLR8) ? 8 : 16;
		const int a = g_rd(n, 0), d = g_dst(n, 0);
		e_dpr(C_AL, D_MOV, 0, d, 0, a, (h == H_SHLL2 || h == H_SHLL8 || h == H_SHLL16) ? SH_LSL : SH_LSR, sh);
		g_wr(d, n);
		break;
	}
	case H_SHLL: case H_ROTL: {
		const int a = g_rd(n, 0), d = g_dst(n, 0);
		e_dpr(C_AL, D_MOV, 0, 2, 0, a, SH_LSR, 31);
		e_dpr(C_AL, D_MOV, 0, d, 0, a, h == H_SHLL ? SH_LSL : SH_ROR, h == H_SHLL ? 1 : 31);
		g_wr(d, n);
		e_sett_r2();
		break;
	}
	case H_SHLR: case H_SHAR: case H_ROTR: {
		const int a = g_rd(n, 0), d = g_dst(n, 0);
		e_dpi(C_AL, D_AND, 0, 2, a, 1);
		e_dpr(C_AL, D_MOV, 0, d, 0, a, h == H_SHLR ? SH_LSR : h == H_SHAR ? SH_ASR : SH_ROR, 1);
		g_wr(d, n);
		e_sett_r2();
		break;
	}
	case H_ROTCL:   // t = Rn >> 31; Rn = Rn << 1 | T; T = t
		e_ldg(0, n);
		e_ldg(1, 16);
		e_dpr(C_AL, D_MOV, 0, 2, 0, 0, SH_LSR, 31);
		e_dpi(C_AL, D_AND, 0, 3, 1, 1);
		e_dpr(C_AL, D_ORR, 0, 0, 3, 0, SH_LSL, 1);
		e_stg(0, n);
		e_dpi(C_AL, D_BIC, 0, 1, 1, 1);
		e_dpr(C_AL, D_ORR, 0, 1, 1, 2, 0, 0);
		e_stg(1, 16);
		break;
	case H_ROTCR:   // t = T << 31; T = Rn & 1; Rn = Rn >> 1 | t
		e_ldg(0, n);
		e_ldg(1, 16);
		e_dpi(C_AL, D_AND, 0, 2, 0, 1);
		e_dpi(C_AL, D_AND, 0, 3, 1, 1);
		e_dpr(C_AL, D_MOV, 0, 0, 0, 0, SH_LSR, 1);
		e_dpr(C_AL, D_ORR, 0, 0, 0, 3, SH_LSL, 31);
		e_stg(0, n);
		e_dpi(C_AL, D_BIC, 0, 1, 1, 1);
		e_dpr(C_AL, D_ORR, 0, 1, 1, 2, 0, 0);
		e_stg(1, 16);
		break;
	case H_CLRT: case H_SETT:
		e_ldg(1, 16);
		e_dpi(C_AL, h == H_CLRT ? D_BIC : D_ORR, 0, 1, 1, 1);
		e_stg(1, 16);
		break;
	case H_MOVT: e_ldg(1, 16); e_dpi(C_AL, D_AND, 0, 0, 1, 1); e_stg(0, n); break;
	case H_DIV0U:
		e_ldg(1, 16);
		e_dpi(C_AL, D_BIC, 0, 1, 1, 0x300);
		e_dpi(C_AL, D_BIC, 0, 1, 1, 1);
		e_stg(1, 16);
		break;
	case H_DIV0S:   // Q = Rn bit 31, M = Rm bit 31, T = (Rm ^ Rn) bit 31
		e_ldg(0, n);
		e_ldg(1, m);
		e_ldg(2, 16);
		e_dpi(C_AL, D_BIC, 0, 2, 2, 0x300);
		e_dpi(C_AL, D_BIC, 0, 2, 2, 1);
		e_dpr(C_AL, D_MOV, 0, 3, 0, 0, SH_LSR, 31);
		e_dpr(C_AL, D_ORR, 0, 2, 2, 3, SH_LSL, 8);
		e_dpr(C_AL, D_MOV, 0, 3, 0, 1, SH_LSR, 31);
		e_dpr(C_AL, D_ORR, 0, 2, 2, 3, SH_LSL, 9);
		e_dpr(C_AL, D_EOR, 0, 3, 0, 1, 0, 0);
		e_dpr(C_AL, D_ORR, 0, 2, 2, 3, SH_LSR, 31);
		e_stg(2, 16);
		break;
	case H_STC_SR: e_ldg(0, 16); e_stg(0, n); break;
	case H_STC_GBR: e_ldr(0, 4, OFS(gbr)); e_stg(0, n); break;
	case H_STC_VBR: e_ldr(0, 4, OFS(vbr)); e_stg(0, n); break;
	case H_STS_MACH: e_ldr(0, 4, OFS(mach)); e_stg(0, n); break;
	case H_STS_MACL: e_ldr(0, 4, OFS(macl)); e_stg(0, n); break;
	case H_STS_PR: e_ldr(0, 4, OFS(pr)); e_stg(0, n); break;
	case H_LDS_MACH: e_ldg(0, n); e_str(0, 4, OFS(mach)); break;
	case H_LDS_MACL: e_ldg(0, n); e_str(0, 4, OFS(macl)); break;
	case H_LDS_PR: e_ldg(0, n); e_str(0, 4, OFS(pr)); break;
	case H_LDC_GBR: e_ldg(0, n); e_str(0, 4, OFS(gbr)); break;
	case H_LDC_VBR: e_ldg(0, n); e_str(0, 4, OFS(vbr)); break;
	case H_CLRMAC: e_imm(0, 0); e_str(0, 4, OFS(mach)); e_str(0, 4, OFS(macl)); break;
	case H_NOP: break;
	case H_MULL: e_ldg(0, n); e_ldg(1, m); E(0xe0000190u); e_str(0, 4, OFS(macl)); break;   // mul r0, r0, r1
	case H_MULU: case H_MULS:
		e_ldg(0, n);
		e_ldg(1, m);
		e_ext(h == H_MULU ? X_UXTH : X_SXTH, 0, 0);
		e_ext(h == H_MULU ? X_UXTH : X_SXTH, 1, 1);
		E(0xe0000190u);
		e_str(0, 4, OFS(macl));
		break;
	case H_DMULU: case H_DMULS:
		e_ldg(0, n);
		e_ldg(1, m);
		E((h == H_DMULU ? 0xe0832190u : 0xe0c32190u));   // umull / smull r2, r3, r0, r1
		e_str(3, 4, OFS(mach));
		e_str(2, 4, OFS(macl));
		break;
	case H_ADDC: e_alu_helper(s2j_addc, op); break;
	case H_SUBC: e_alu_helper(s2j_subc, op); break;
	case H_ADDV: e_alu_helper(s2j_addv, op); break;
	case H_SUBV: e_alu_helper(s2j_subv, op); break;
	case H_NEGC: e_alu_helper(s2j_negc, op); break;
	case H_CMPSTR: e_alu_helper(s2j_cmpstr, op); break;
	case H_DIV1: e_alu_helper(s2j_div1, op); break;
	case H_MOVA: e_imm(0, ((P + 2) & ~3u) + (op & 0xff) * 4); e_stg(0, 0); break;

	// ---- stores
	case H_MOVB_S: case H_MOVW_S: case H_MOVL_S:
		e_ldg(0, n);
		e_ldg(1, m);
		e_access(1, h == H_MOVB_S ? 1 : h == H_MOVW_S ? 2 : 4);
		e_after(cost);
		break;
	case H_MOVB_M: case H_MOVW_M: case H_MOVL_M: {
		const int sz = h == H_MOVB_M ? 1 : h == H_MOVW_M ? 2 : 4;
		e_ldg(1, m);
		e_ldg(0, n);
		e_dpi(C_AL, D_SUB, 0, 0, 0, (uint32_t)sz);
		e_stg(0, n);
		e_access(1, sz);
		e_after(cost);
		break;
	}
	case H_MOVB_S0: case H_MOVW_S0: case H_MOVL_S0:
		{ const int b_ = g_rd(n, 0); e_dpr(C_AL, D_ADD, 0, 0, b_, g_rd(0, 2), 0, 0); }
		e_ldg(1, m);
		e_access(1, h == H_MOVB_S0 ? 1 : h == H_MOVW_S0 ? 2 : 4);
		e_after(cost);
		break;
	case H_MOVL_S4:
		e_addi(0, g_rd(n, 0), (int32_t)(op & 15) * 4);
		e_ldg(1, m);
		e_access(1, 4);
		e_after(cost);
		break;
	case H_MOVB_S4R0: case H_MOVW_S4R0:
		e_addi(0, g_rd(m, 0), (int32_t)(op & 15) * (h == H_MOVB_S4R0 ? 1 : 2));
		e_ldg(1, 0);
		e_access(1, h == H_MOVB_S4R0 ? 1 : 2);
		e_after(cost);
		break;
	case H_MOVB_SG: case H_MOVW_SG: case H_MOVL_SG: {
		const int sz = h == H_MOVB_SG ? 1 : h == H_MOVW_SG ? 2 : 4;
		e_ldr(0, 4, OFS(gbr));
		e_addi(0, 0, (int32_t)(op & 0xff) * sz);
		e_ldg(1, 0);
		e_access(1, sz);
		e_after(cost);
		break;
	}
	case H_STSM_MACH: case H_STSM_MACL: case H_STSM_PR: case H_STCM_SR: case H_STCM_GBR: case H_STCM_VBR: {
		const int f = h == H_STSM_MACH ? OFS(mach) : h == H_STSM_MACL ? OFS(macl) : h == H_STSM_PR ? OFS(pr) :
		              h == H_STCM_SR ? OFS(sr) : h == H_STCM_GBR ? OFS(gbr) : OFS(vbr);
		e_ldg(0, n);
		e_dpi(C_AL, D_SUB, 0, 0, 0, 4);
		e_stg(0, n);
		if (h == H_STCM_SR) e_ldg(1, 16); else e_ldr(1, 4, f);
		e_access(1, 4);
		e_after(cost);
		break;
	}

	// ---- loads
	case H_MOVB_L: case H_MOVW_L: case H_MOVL_L:
		e_ldg(0, m);
		e_access(0, h == H_MOVB_L ? 1 : h == H_MOVW_L ? 2 : 4);
		e_stg(0, n);
		e_after(cost);
		break;
	case H_MOVB_P: case H_MOVW_P: case H_MOVL_P: {
		const int sz = h == H_MOVB_P ? 1 : h == H_MOVW_P ? 2 : 4;
		e_ldg(0, m);
		e_access(0, sz);
		e_stg(0, n);
		if (n != m) {
			e_ldg(1, m);
			e_dpi(C_AL, D_ADD, 0, 1, 1, (uint32_t)sz);
			e_stg(1, m);
		}
		e_after(cost);
		break;
	}
	case H_MOVB_L0: case H_MOVW_L0: case H_MOVL_L0:
		{ const int b_ = g_rd(m, 0); e_dpr(C_AL, D_ADD, 0, 0, b_, g_rd(0, 2), 0, 0); }
		e_access(0, h == H_MOVB_L0 ? 1 : h == H_MOVW_L0 ? 2 : 4);
		e_stg(0, n);
		e_after(cost);
		break;
	case H_MOVL_L4:
		e_addi(0, g_rd(m, 0), (int32_t)(op & 15) * 4);
		e_access(0, 4);
		e_stg(0, n);
		e_after(cost);
		break;
	case H_MOVB_L4R0: case H_MOVW_L4R0:
		e_addi(0, g_rd(m, 0), (int32_t)(op & 15) * (h == H_MOVB_L4R0 ? 1 : 2));
		e_access(0, h == H_MOVB_L4R0 ? 1 : 2);
		e_stg(0, 0);
		e_after(cost);
		break;
	case H_MOVB_LG: case H_MOVW_LG: case H_MOVL_LG: {
		const int sz = h == H_MOVB_LG ? 1 : h == H_MOVW_LG ? 2 : 4;
		e_ldr(0, 4, OFS(gbr));
		e_addi(0, 0, (int32_t)(op & 0xff) * sz);
		e_access(0, sz);
		e_stg(0, 0);
		e_after(cost);
		break;
	}
	case H_MOVW_I: case H_MOVL_I: {
		const int sz = h == H_MOVW_I ? 2 : 4;
		const uint32_t la = sz == 2 ? P + (op & 0xff) * 2 + 2 : ((P + 2) & ~3u) + (op & 0xff) * 4;
		uint32_t v;
		if (s2j_lit(c, la, sz, &v)) {
			e_imm(0, v);
			e_stg(0, n);
		} else {
			e_imm(0, la);
			e_access(0, sz);
			e_stg(0, n);
			e_after(cost);
		}
		break;
	}
	case H_LDSM_MACH: case H_LDSM_MACL: case H_LDSM_PR: case H_LDCM_GBR: case H_LDCM_VBR: {
		const int f = h == H_LDSM_MACH ? OFS(mach) : h == H_LDSM_MACL ? OFS(macl) : h == H_LDSM_PR ? OFS(pr) :
		              h == H_LDCM_GBR ? OFS(gbr) : OFS(vbr);
		e_ldg(0, n);
		e_access(0, 4);
		e_str(0, 4, f);
		e_ldg(1, n);
		e_dpi(C_AL, D_ADD, 0, 1, 1, 4);
		e_stg(1, n);
		e_after(cost);
		break;
	}

	// ---- done by C with their accesses
	case H_TAS: e_memhelper((const void *)s2j_tas, op, cost); break;
	case H_TSTB: e_memhelper((const void *)s2j_tstb, op, cost); break;
	case H_ANDB: e_memhelper((const void *)s2j_andb, op, cost); break;
	case H_XORB: e_memhelper((const void *)s2j_xorb, op, cost); break;
	case H_ORB: e_memhelper((const void *)s2j_orb, op, cost); break;
	case H_MACL: e_memhelper((const void *)s2j_macl, op, cost); break;
	case H_MACW: e_memhelper((const void *)s2j_macw, op, cost); break;
	default:
		s_jfail = 1;
		break;
	}
	return cost;
}

// an exit to a known pc, chainable: a branch to the next word (patched later to the block there), then the exit
// with c->pc = t and the branch's address for the run loop. The cycles already counted off (r5)
static void e_chain_exit(uint32_t t)
{
	const unsigned slot = s_jn;
	E(0xeaffffffu);   // b (the next word)
	e_imm(0, t);
	e_str(0, 4, OFS(pc));
	e_imm(1, (uint32_t)(uintptr_t)(s_jc + s_jc_used + slot));
	e_imm(0, 0);
	e_babs(C_AL, s_jc_exit);
}
// an exit to the pc in the state: the block there found by the shared lookup (else the run loop)
static void e_dyn_exit(void)
{
	e_ldr(0, 4, OFS(pc));
	e_babs(C_AL, s_jc_dlook);
}

// idle_dyn: Z set when t is one of the driver's idle_pc now (r0-r3, r12)
static void e_idle_test(uint32_t t)
{
	e_addi(12, 4, OFS(idle_pc));
	E(0xe89c000fu);                              // ldm r12, {r0-r3}
	e_imm(12, t);
	e_dpr(C_AL, D_CMP, 1, 0, 12, 0, 0, 0);
	e_dpr(C_NE, D_CMP, 1, 0, 12, 1, 0, 0);
	e_dpr(C_NE, D_CMP, 1, 0, 12, 2, 0, 0);
	e_dpr(C_NE, D_CMP, 1, 0, 12, 3, 0, 0);
}
// the exit before the transfer at ia (pend: the cycles before it) for the interpreter to take it (the run loop: 2)
static void e_idle_exit(uint32_t ia, int32_t pend)
{
	e_addi(5, 5, -pend);
	e_imm(0, ia);
	e_str(0, 4, OFS(pc));
	e_imm(0, 2);
	e_imm(1, 0);
	e_babs(C_AL, s_jc_exit);
}

// a slot instruction (pc = the transfer's target t, or the state's: dyn)
static void e_slot(sh2_t *c, uint32_t op, uint32_t sa, uint32_t t, int dyn, int32_t pend)
{
	const uint32_t pcv0 = s_jpcv, a0 = s_ja;
	const int dyn0 = s_jpcdyn, sl0 = s_jslotm;
	const int32_t pend0 = s_jpend, rem0 = s_jrem;
	s_jpcv = t;
	s_jpcdyn = dyn;
	s_jslotm = 1;
	s_jpend = pend;
	s_jrem = 0;
	s_ja = sa;
	s2j_insn(c, op, decode(op));   // (its cycles counted by the caller: s2j_cost)
	s_jpcv = pcv0;
	s_ja = a0;
	s_jpcdyn = dyn0;
	s_jslotm = sl0;
	s_jpend = pend0;
	s_jrem = rem0;
}

typedef struct { uint32_t op, a, sop; int h; } s2j_ins;

// the guest registers an instruction uses (about: for the choice of the host copies only)
static void s2j_uses(uint32_t op, int h, int *cnt)
{
	const unsigned n = OPN(op), m = OPM(op), lo = op & 15;
	switch (op >> 12) {
	case 0x0:
		cnt[n]++;
		if (lo >= 4 && lo != 8 && lo != 9 && lo != 10 && lo != 11) cnt[m]++;
		if (lo == 4 || lo == 5 || lo == 6 || lo == 12 || lo == 13 || lo == 14) cnt[0]++;
		break;
	case 0x1: case 0x2: case 0x3: case 0x5: case 0x6: cnt[n]++; cnt[m]++; break;
	case 0x4: case 0x7: case 0x9: case 0xd: case 0xe: cnt[n]++; break;
	case 0x8: cnt[0]++; if (h != H_BT && h != H_BF && h != H_BTS && h != H_BFS && h != H_CMPIM) cnt[m]++; break;
	case 0xc: cnt[0]++; break;
	default: break;
	}
	switch (h) {
	case H_CMPEQ: case H_CMPHS: case H_CMPGE: case H_CMPHI: case H_CMPGT: case H_CMPPZ: case H_CMPPL: case H_CMPIM:
	case H_TST: case H_TSTI: case H_DT: case H_SHLL: case H_SHLR: case H_SHAR: case H_ROTL: case H_ROTR: case H_ROTCL:
	case H_ROTCR: case H_BT: case H_BF: case H_BTS: case H_BFS: case H_CLRT: case H_SETT: case H_MOVT: case H_DIV0U:
	case H_DIV0S:
		cnt[16]++;
		break;
	default:
		break;
	}
}

#define S2J_SEXT12(x) ((uint32_t)(((int32_t)((uint32_t)(x) << 20)) >> 20))

// the block at pc: its entry, S2J_NONE (left to the interpreter), NULL (no room: the caller flushes and asks again)
static const uint32_t *s2j_compile(sh2_t *c, uint32_t pc)
{
	static s2j_ins ins[S2J_MAX_INSNS + 2];
	if ((pc & 1) || pc >= 0x40000000)
		return S2J_NONE;
	const uint32_t a0 = pc & SH2_AM;
	if (a0 >= 0x08000000)
		return S2J_NONE;
	s2j_dep(a0);
	// (the instructions where the interpreter fetches them: a fetch-only area's (CPS3's decrypted flash) before the page
	// table; its content changes come with an sh2_map of its pages)
	const int oplo = c->op_lo && a0 - c->op_lo_base < c->op_lo_size;
	const uint8_t *hp = oplo ? c->op_lo + ((a0 - c->op_lo_base) & ~0xfffu) : c->rd[PAGE(a0)];
	if (!hp)
		return S2J_NONE;

	// ---- the instructions
	unsigned ni = 0;
	int end = 0;   // 0: on to the next pc (fall), 1: the last is a delayed transfer (its slot after it)
	uint32_t a = pc;
	while (ni < S2J_MAX_INSNS) {
		if ((a >> SH2_PAGE_SHIFT) != (pc >> SH2_PAGE_SHIFT))
			break;
		const uint32_t op = *(const uint16_t *)(hp + ((a & 0xffe) ^ 2));
		const int h = decode(op);
		if (s2j_untranslated(h))
			break;
		if (h == H_BT || h == H_BF) {
			if (s2j_is_idle(c, a + 4 + (uint32_t)(int32_t)(int8_t)op * 2))
				break;
		} else if (h == H_BTS || h == H_BFS || h == H_BRA || h == H_BSR || h == H_JMP || h == H_JSR || h == H_RTS ||
		           h == H_BRAF || h == H_BSRF) {
			if (h == H_BRA && s2j_is_idle(c, a + 4 + S2J_SEXT12(op & 0xfff) * 2))
				break;
			const uint32_t sa = a + 2;
			if ((sa >> SH2_PAGE_SHIFT) != (pc >> SH2_PAGE_SHIFT))
				break;
			const uint32_t sop = *(const uint16_t *)(hp + ((sa & 0xffe) ^ 2));
			const int sh = decode(sop);
			const int dyn = h == H_JMP || h == H_JSR || h == H_RTS || h == H_BRAF || h == H_BSRF;
			if (s2j_untranslated(sh) || s2j_is_branch(sh) || (dyn && s2j_pcrel(sh)))
				break;
			ins[ni].op = op; ins[ni].a = a; ins[ni].h = h; ins[ni].sop = sop; ni++;
			if (h == H_BTS || h == H_BFS) {   // (not taken: on, the slot next as a plain instruction)
				a += 2;
				continue;
			}
			ins[ni].op = sop; ins[ni].a = sa; ins[ni].h = sh; ins[ni].sop = 0; ni++;
			end = 1;
			break;
		}
		ins[ni].op = op; ins[ni].a = a; ins[ni].h = h; ins[ni].sop = 0; ni++;
		a += 2;
	}
	(void)end;
	if (!ni)
		return S2J_NONE;
	const uint32_t next = a;   // (fall: the pc after the last)

	// ---- the cycles: maxcost and the rest's from each instruction
	int32_t rem[S2J_MAX_INSNS + 3];
	rem[ni] = 0;
	for (int k = (int)ni - 1; k >= 0; k--)
		rem[k] = rem[k + 1] + s2j_maxcost(ins[k].h);
	const int32_t maxcost = rem[0];

	// ---- the code
	s_jn = 0;
	s_jfail = 0;
	s_jnd = 0;
	memset(s_jcr, 0, sizeof(s_jcr));
	if (maxcost < 256)
		e_dpi(C_AL, D_CMP, 1, 0, 5, (uint32_t)maxcost);
	else {
		e_imm(12, (uint32_t)maxcost);
		e_dpr(C_AL, D_CMP, 1, 0, 5, 12, 0, 0);   // cmp r5, r12
	}
	s2j_def *bail = s2j_defer(K_BAIL);
	bail->j1 = (uint16_t)e_bcc(C_LE);
	bail->target = pc;
	if (s_jrc) {   // (the host copies: the 4 guest registers used most, twice or more)
		int cnt[17] = { 0 };
		for (unsigned k = 0; k < ni; k++)
			s2j_uses(ins[k].op, ins[k].h, cnt);
		for (int hr = 8; hr <= 11; hr++) {
			int best = -1;
			for (int g = 0; g < 17; g++)
				if (!s_jcr[g] && cnt[g] >= 2 && (best < 0 || cnt[g] > cnt[best]))
					best = g;
			if (best < 0)
				break;
			s_jcr[best] = hr;
		}
		e_reload();
	}

	int32_t pend = 0;
	int ended = 0;
	for (unsigned k = 0; k < ni && !ended; k++) {
		const uint32_t op = ins[k].op, ia = ins[k].a;
		const int h = ins[k].h;
		s_ja = ia;
		s_jpcv = ia + 2;
		s_jpcdyn = 0;
		s_jslotm = 0;
		s_jpend = pend;
		s_jrem = rem[k];
		switch (h) {
		case H_BT: case H_BF: {
			const uint32_t t = ia + 4 + (uint32_t)(int32_t)(int8_t)op * 2;
			e_dpi(C_AL, D_TST, 1, 0, g_rd(16, 1), 1);
			s2j_def *d = s2j_defer(K_TAKEN);
			d->j1 = (uint16_t)e_bcc(h == H_BT ? C_NE : C_EQ);
			d->target = t;
			d->cyc = pend + 3;
			d->idle = (uint8_t)(c->idle_dyn && t <= ia);
			d->a = ia;
			pend += 1;
			break;
		}
		case H_BTS: case H_BFS: {
			const uint32_t t = ia + 4 + (uint32_t)(int32_t)(int8_t)op * 2;
			e_dpi(C_AL, D_TST, 1, 0, g_rd(16, 1), 1);
			s2j_def *d = s2j_defer(K_TAKENS);
			d->j1 = (uint16_t)e_bcc(h == H_BTS ? C_NE : C_EQ);
			d->target = t;
			d->pend = pend + 2;
			d->slotop = ins[k].sop;
			d->a = ia + 2;
			pend += 1;
			break;
		}
		case H_BRA: case H_BSR: case H_JMP: case H_JSR: case H_RTS: case H_BRAF: case H_BSRF: {
			const uint32_t sop = ins[k + 1].op, sa = ins[k + 1].a;
			const int dyn = !(h == H_BRA || h == H_BSR);
			uint32_t t = 0;
			if (h == H_BRA || h == H_BSR)
				t = ia + 4 + S2J_SEXT12(op & 0xfff) * 2;
			if (h == H_BRA && c->idle_dyn && t <= ia) {   // (an idle loop now: the interpreter takes the BRA)
				s2j_def *d = s2j_defer(K_IDLE);
				e_idle_test(t);
				d->j1 = (uint16_t)e_bcc(C_EQ);
				d->a = ia;
				d->cyc = pend;
			}
			if (h == H_BSR || h == H_JSR || h == H_BSRF) {
				e_imm(0, ia + 4);
				e_str(0, 4, OFS(pr));
			}
			if (h == H_JMP || h == H_JSR) e_ldg(0, OPN(op));
			else if (h == H_RTS) e_ldr(0, 4, OFS(pr));
			else if (h == H_BRAF || h == H_BSRF) { e_ldg(0, OPN(op)); e_addi(0, 0, (int32_t)(ia + 4)); }
			if (dyn)
				e_str(0, 4, OFS(pc));
			pend += s2j_cost(h);
			e_slot(c, sop, sa, t, dyn, pend);
			pend += s2j_cost(ins[k + 1].h);
			e_addi(5, 5, -pend);
			if (dyn)
				e_dyn_exit();
			else
				e_chain_exit(t);
			ended = 1;
			break;
		}
		default:
			pend += s2j_insn(c, op, h);
			break;
		}
	}
	if (!ended) {
		e_addi(5, 5, -pend);
		e_chain_exit(next);
	}

	// ---- the cold code
	for (unsigned i = 0; i < s_jnd && !s_jfail; i++) {
		s2j_def d = s_jdef[i];
		switch (d.kind) {
		case K_BAIL:
			j_patch(d.j1, s_jn);
			e_imm(0, d.target);
			e_str(0, 4, OFS(pc));
			e_imm(0, 1);
			e_imm(1, 0);
			e_babs(C_AL, s_jc_exit);
			break;
		case K_SLOWR: case K_SLOWW: {
			j_patch(d.j1, s_jn);
			j_patch(d.j2, s_jn);
			if (!d.pcdyn) {
				e_imm(12, d.pcv);
				e_str(12, 4, OFS(pc));
			}
			e_addi(12, 5, -d.pend);
			e_str(12, 4, OFS(icount));
			if (d.kind == K_SLOWW) {
				e_mov(2, 1);
				e_mov(1, 0);
				e_mov(0, 4);
				e_imm(3, (uint32_t)d.rem);
				e_call(d.size == 1 ? (const void *)s2j_w8 : d.size == 2 ? (const void *)s2j_w16 : (const void *)s2j_w32);
				e_mov(1, 0);
			} else {
				e_mov(1, 0);
				e_mov(0, 4);
				e_imm(2, (uint32_t)d.rem);
				e_call(d.size == 1 ? (const void *)s2j_r8 : d.size == 2 ? (const void *)s2j_r16 : (const void *)s2j_r32);
			}
			e_ldr(5, 4, OFS(icount));
			e_addi(5, 5, d.pend);
			e_dpi(C_AL, D_CMP, 1, 0, 1, 0);   // cmp r1, #0 (go)
			const unsigned b = s_jn;
			E(0xea000000u);
			j_patch(b, d.back);
			break;
		}
		case K_EXITK:
			j_patch(d.j1, s_jn);
			e_addi(5, 5, -d.cyc);
			if (!d.pcdyn) {   // (a dynamic transfer's slot: its target already in c->pc)
				e_imm(0, d.target);
				e_str(0, 4, OFS(pc));
			}
			e_imm(0, 0);
			e_imm(1, 0);
			e_babs(C_AL, s_jc_exit);
			break;
		case K_TAKEN:
			j_patch(d.j1, s_jn);
			if (d.idle) {   // (the target an idle loop now: the interpreter takes the branch, its idle call)
				e_idle_test(d.target);
				const unsigned j = e_bcc(C_NE);
				e_idle_exit(d.a, d.cyc - 3);
				j_patch(j, s_jn);
			}
			e_addi(5, 5, -d.cyc);
			e_chain_exit(d.target);
			break;
		case K_IDLE:
			j_patch(d.j1, s_jn);
			e_idle_exit(d.a, d.cyc);
			break;
		case K_TAKENS: {
			j_patch(d.j1, s_jn);
			e_slot(c, d.slotop, d.a, d.target, 0, d.pend);
			e_addi(5, 5, -(d.pend + s2j_cost(decode(d.slotop))));
			e_chain_exit(d.target);
			break;
		}
		}
	}
	if (s_jfail)
		return S2J_NONE;
	if (s_jn > s_jc_size - s_jc_used)
		return NULL;

	// ---- hooks (code in writable host memory), then the code in place
	for (unsigned k = 0; k < ni; k++)
		if (!s2j_hook(c, ins[k].a & 0x07ffffff) || (ins[k].sop && !s2j_hook(c, (ins[k].a + 2) & 0x07ffffff)))
			return NULL;
	uint32_t *dst = s_jc + s_jc_used;
	rbx_jit_write_begin();
	memcpy(dst, s_jb, s_jn * 4);
	rbx_jit_write_end(dst, s_jn * 4);
	s_jc_used += s_jn;
	s_jn_blk++;
	sh2_jit_nblk++;
	return dst;
}

/***************************************************************************
    the run loop
***************************************************************************/

static unsigned s2j_tab_idx(uint32_t pc) { return ((pc >> 1) ^ (pc >> 13)) & ((1u << S2J_TAB_BITS) - 1); }

static const uint32_t *s2j_find(sh2_t *c, uint32_t pc)
{
	const unsigned i = s2j_tab_idx(pc);
	for (int w = 0; w < 4; w++)
		if (s_jtab[i][w].fn && s_jtab[i][w].pc == pc)
			return s_jtab[i][w].fn == S2J_NONE ? NULL : s_jtab[i][w].fn;
	struct s2j_hot *ho = &s_jhot[((pc >> 1) ^ (pc >> 15)) & ((1u << S2J_HOT_BITS) - 1)];
	if (ho->pc != pc) {
		ho->pc = pc;
		ho->n = 1;
		return NULL;
	}
	if (++ho->n < S2J_HOT_N)
		return NULL;
	const uint64_t t0 = sh2_jit_timing ? rbx_clock_us() : 0;
	const uint32_t *f = s2j_compile(c, pc);
	if (!f) {   // (no room: everything again)
		s_jn_full++;
		s2j_drop(1);
		f = s2j_compile(c, pc);
		if (!f)
			f = S2J_NONE;
	}
	if (sh2_jit_timing)
		sh2_jit_us += rbx_clock_us() - t0;
	if (f == S2J_NONE)
		s_jn_none++;
	const unsigned w = s_jnext[i]++ & 3;
	s_jtab[i][w].pc = pc;
	s_jtab[i][w].fn = f;
	return f == S2J_NONE ? NULL : f;
}

static void s2j_chain(const uint32_t *f)
{
	uint32_t *slot = s_jslot;
	s_jslot = NULL;
	if (slot < s_jc + s_jc_srw || slot >= s_jc + s_jc_used)
		return;
	rbx_jit_write_begin();
	*slot = 0xea000000u | ((uint32_t)(f - slot - 2) & 0x00ffffffu);
	rbx_jit_write_end(slot, 4);
}

static void s2j_release(void)
{
	if (s_jstat && (s_jn_blk || s_jn_runs))
		rbx_log("sh2 jit: %llu blocks (%llu none), %llu runs, %llu bails, %llu interp, %llu irq exits, %llu idle exits, "
		        "%llu flushes (%llu by writes, %llu full), %u KB of code used",
		        (unsigned long long)s_jn_blk, (unsigned long long)s_jn_none, (unsigned long long)s_jn_runs,
		        (unsigned long long)s_jn_bail, (unsigned long long)s_jn_interp, (unsigned long long)s_jn_irq,
		        (unsigned long long)s_jn_idle,
		        (unsigned long long)s_jn_flush, (unsigned long long)s_jn_wflush, (unsigned long long)s_jn_full,
		        s_jc_used / 256);
	if (s_jc && getenv("RBX_SH2_JITDUMP")) {   // (testing: the code memory as it is, for objdump -b binary -m arm)
		FILE *f = fopen(getenv("RBX_SH2_JITDUMP"), "wb");
		if (f) {
			fwrite(s_jc, 4, s_jc_used, f);
			fclose(f);
		}
	}
	s2j_drop(0);   // (the CPU may be gone: its write entries not touched)
	s_jcpu = NULL;
	free(s_jtab); s_jtab = NULL;
	free(s_jnext); s_jnext = NULL;
	free(s_jhot); s_jhot = NULL;
	free(s_jb); s_jb = NULL;
	free(s_jbits); s_jbits = NULL;
	free(s_s2j_hook); s_s2j_hook = NULL;
	free(s_jdep); s_jdep = NULL;
	s_jn_blk = s_jn_none = s_jn_flush = s_jn_wflush = s_jn_full = s_jn_runs = s_jn_bail = s_jn_interp = s_jn_irq = s_jn_idle = 0;
}

// the shared routines at the code memory's start: enter (r0 = c, r1 = the block) and exit (r0 = the reason)
static int s2j_code_init(void)
{
	if (s_jc && s_jtab)
		return 1;
	if (s_jc_none)
		return 0;
	for (unsigned sz = 8u << 20; sz >= (1u << 20) && !s_jc; sz -= 1u << 20) {   // (8 MB down to 1: the SH-3's share)
		s_jc = (uint32_t *)rbx_jit_alloc(sz);
		s_jc_size = sz / 4;
	}
	s_jtab = calloc(1u << S2J_TAB_BITS, sizeof(*s_jtab));
	s_jnext = calloc(1u << S2J_TAB_BITS, 1);
	s_jhot = calloc(1u << S2J_HOT_BITS, sizeof(*s_jhot));
	s_jb = calloc(S2J_BUF, 4);
	s_jbits = calloc(S2J_MAXP, sizeof(*s_jbits));
	s_s2j_hook = calloc(SH2_PAGES, sizeof(*s_s2j_hook));
	s_jdep = calloc(SH2_PAGES / 8, 1);
	if (!s_jc || !s_jtab || !s_jnext || !s_jhot || !s_jb || !s_jbits || !s_s2j_hook || !s_jdep) {
		s_jc_none = 1;
		s_jc = NULL;
		s2j_release();
		return 0;
	}
	s_jc_used = 0;
	s_jn = 0;
	s_jfail = 0;
	// enter
	E(0xe92d5ff0u);                     // push {r4-r12, lr}
	e_mov(4, 0);
	e_ldr(5, 4, OFS(icount));
	e_imm(6, (uint32_t)OFS(rd));
	e_dpr(C_AL, D_ADD, 0, 6, 4, 6, 0, 0);
	e_dpi(C_AL, D_ADD, 0, 7, 6, SH2_PAGES * 4);
	E(0xe12fff11u);                     // bx r1
	// exit
	s_jc_exit = s_jn;
	e_str(5, 4, OFS(icount));
	e_imm(12, (uint32_t)(uintptr_t)&s_jslot);
	e_str(1, 12, 0);
	E(0xe8bd9ff0u);                     // pop {r4-r12, pc}
	// lookup: r0 = pc; its set ((pc >> 1 ^ pc >> 13) & mask, 4 ways of {pc, fn}); a block's start tests its cycles
	s_jc_dlook = s_jn;
	e_dpr(C_AL, D_EOR, 0, 1, 0, 0, SH_LSR, 12);   // r1 = pc ^ pc >> 12
	e_ubfx(1, 1, 1, S2J_TAB_BITS);
	e_imm(2, (uint32_t)(uintptr_t)s_jtab);
	e_dpr(C_AL, D_ADD, 0, 2, 2, 1, SH_LSL, 5);
	unsigned hit[4];
	for (int w = 0; w < 4; w++) {
		e_ldr(3, 2, 8 * w);
		e_dpr(C_AL, D_CMP, 1, 0, 3, 0, 0, 0);
		hit[w] = e_bcc(C_EQ);
	}
	const unsigned miss = s_jn;
	e_imm(0, 0);
	e_imm(1, 0);
	e_babs(C_AL, s_jc_exit);
	for (int w = 0; w < 4; w++) {
		j_patch(hit[w], s_jn);
		e_ldr(3, 2, 8 * w + 4);
		e_dpi(C_AL, D_CMP, 1, 0, 3, 1);          // (NULL or S2J_NONE: the run loop)
		j_patch(e_bcc(C_LS), miss);
		E(0xe12fff13u);                          // bx r3
	}
	if (s_jfail) {
		s_jc_none = 1;
		s_jc = NULL;
		s2j_release();
		return 0;
	}
	rbx_jit_write_begin();
	memcpy(s_jc, s_jb, s_jn * 4);
	rbx_jit_write_end(s_jc, s_jn * 4);
	s_jc_srw = s_jc_used = (s_jn + 15) & ~15u;
	rbx_log("sh2 jit: %u KB of code memory at %p", s_jc_size / 256, (void *)s_jc);
	return 1;
}

static int s2j_enabled(sh2_t *c)
{
	if (s_jon < 0) {
		s_jrc = getenv("RBX_SH2_JITRC") ? atoi(getenv("RBX_SH2_JITRC")) : 1;
		s_jon = getenv("RBX_SH2_NOJIT") == NULL;
		s_jstat = getenv("RBX_SH2_JITSTAT") != NULL;
	}
	return s_jon && s2j_code_init();
}

// the run loop with the blocks: a block where the pc has one (the cycles left above its most), else the interpreter
// up to its next taken transfer, or to the slice's end when a block's cycles are not left
static void s2j_run(sh2_t *c)
{
	if (s_jcpu != c) {
		if (s_jcpu)
			s2j_drop(1);
		s_jcpu = c;
		memcpy(s_jidle, c->idle_pc, sizeof(s_jidle));
	}
	if (!c->idle_dyn && memcmp(s_jidle, c->idle_pc, sizeof(s_jidle))) {   // (the blocks end before the idle loops' branches)
		s2j_drop(1);
		memcpy(s_jidle, c->idle_pc, sizeof(s_jidle));
	}
	// (the interpreter's entry: an interrupt raised between slices is taken before the first instruction)
	if (c->test_irq && !c->delay) {
		check_pending_irq(c);
		c->test_irq = 0;
	}
	s_jslot = NULL;
	const s2j_enter_fn enter = (s2j_enter_fn)(uintptr_t)s_jc;
	for (;;) {
		if (!c->delay && !c->test_irq && !c->fetch_trace) {   // (a fetch trace: the interpreter while it is on)
			const uint32_t *f = s2j_find(c, c->pc);
			if (f) {
				if (s_jslot)
					s2j_chain(f);
				s_jflushed = 0;
				s_jn_runs++;
				const uint32_t r = enter(c, f);
				if (r == 2) {   // (a transfer to an idle loop of idle_dyn: the interpreter takes it)
					s_jslot = NULL;
					s_jn_idle++;
					if (!run(c, 1))
						return;
					continue;
				}
				if (r) {   // (the cycles left do not cover the block: the interpreter to the slice's end)
					s_jslot = NULL;
					s_jn_bail++;
					if (c->icount > 0)
						run(c, 0);
					return;
				}
				if (c->test_irq) {   // (the interpreter's irq_check, before the last instruction's cycle)
					s_jslot = NULL;
					s_jn_irq++;
					c->icount++;
					if (!run(c, 2))
						return;
					continue;
				}
				if (c->icount <= 0)
					return;
				continue;
			}
		}
		s_jslot = NULL;
		s_jn_interp++;
		if (!run(c, 1))
			return;
	}
}
