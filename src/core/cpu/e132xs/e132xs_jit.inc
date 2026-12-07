/*  Hyperstone E1 JIT (the Eolith games, 12-01: the device ran their code at ~60 ARM cycles an E1 instruction):
    blocks of guest code translated to ARM (cpu/armjit.h), included by e132xs.c. ARM hosts with executable memory from
    the frontend (rbx_jit_alloc); elsewhere, or with E1_NOJIT=1, the interpreter as it is.
    This file is part of ReBOX. GPL-2.0-or-later.

    A block is the code from a pc up to an instruction that leaves the straight line (a branch, a delayed branch with
    its delay slot, a call, a trap, a frame, a return, the software instructions), the end of its 64 KB page, or
    EJ_MAXI instructions. Each instruction is the interpreter's step (exec_op with OP and PC set, the ILC / P update,
    the trace test: ej_h, one C function per opcode byte), and between two of them the run loop's tests as code: the
    block leaves (to the run loop) when the pc is not the next instruction's (a branch taken, an exception), when the
    cycles ran out, or when the run loop's interrupt test would do something (power down, an interrupt block, a
    pending interrupt): the run loop then does exactly what it would have done there.
    Its host words are kept with it: it runs only while the page still holds them at its pc (code in RAM: the Eolith
    games copy theirs there) and the page is the same host memory. */

#if defined(__arm__) && !defined(E132XS_PCPROF)
#define E1_JIT 1
#include <stdio.h>
#include "../armjit.h"

#define EJ_MAXI 32               // (instructions in a block)
#define EJ_MAXB 192              // (host bytes of its words, a multiple of 4)
#define EJ_BLOCKS 32768
#define EJ_TAB 65536
#define EJ_CODE_BYTES (14u << 20)   // (of the frontend's 16 MB: the Eolith boards have no other JIT)
#define EJ_WORDS (512u << 10)   // (the blocks' kept host words, uint32_t)
#define EJ_BUFW 8192             // (words: one block's code being made)

typedef struct ej_blk {
	struct ej_blk *next;
	uint32_t pc, fp;
	const uint8_t *base;          // the page's host memory
	uint32_t ofs;                 // the first host word's offset in it
	uint16_t nb, n;               // host bytes kept, instructions
	uint16_t nnat;                // (E1_JITSTAT) its native instructions
	uint8_t nh, hop[EJ_MAXI];     // (E1_JITSTAT) its interpreter's steps' opcodes
	uint32_t need;                // (cc1) cycles its first native instructions take: it runs only with more left
	void (*code)(void);
	uint32_t *words;              // (in s_ej_words)
	const uint32_t *pgen;         // its page's write count (c->pgw, the loops' and the maps') ...
	uint32_t gen;                 // ... when its words were last found the same: no test while it has not moved
	const uint32_t *lgen;         // its 4 KB line's (c->lgw, single writes), the same way
	uint32_t lg;
	const uint32_t *body;         // (its code after the prologue: a block chained to it jumps there)
} ej_blk;

static e132xs_t *s_ej_c;          // (the CPU the blocks are made for: one at a time)
static aj_code s_ejc;
static ej_blk *s_ej_pool, **s_ej_tab;
static uint32_t *s_ej_words;
static unsigned s_ej_nwords;
static uint32_t *s_ej_pgw;        // (c->pgw: 64K page write counts)
static uint32_t *s_ej_lgw;        // (c->lgw: 256K line write counts, 1 MB: E132XS_LINE)
#define EJ_SLOTS (256u << 10)
static ej_blk **s_ej_slots;       // the chain slots (an exit's next block, NULL: not linked yet)
static unsigned s_ej_nslots;
static ej_blk **volatile s_ej_link;   // (set by a block leaving at an exit not linked yet: its slot)
static uint8_t *s_ej_sgen;            // (a bit per slot: a generic block's)
static uint64_t s_ej_chains;
static uint32_t *s_ej_buf;
static unsigned s_ej_npool;
static int s_ej_on = -1;          // (-1: not set up)
static int s_ej_stat;
static int s_ej_nonative;         // (E1_JITDBG=1: every instruction the interpreter's step)
static int s_ej_nogen;            // (E1_JITNOGEN=1: every block for its FP alone, as before)
static uint64_t s_ej_runs, s_ej_made, s_ej_flushes, s_ej_remade, s_ej_ins, s_ej_nat, s_ej_fails;
static uint64_t s_ej_hop[256];
static uint64_t s_ej_why[4], s_ej_why0[4];   // (E1_JITSTAT: the interpreter's steps by reason; ej_run's 0 by reason)
// (E1_JITSTAT: the interpreter's steps in blocks by address: [0] the inline steps, [1] the slow paths (ej_cstep))
#define EJ_PAH (1u << 16)
typedef struct { uint32_t a, op; uint64_t n[3]; } ej_pa_t;   // (n[2]: the run loop's steps)
static ej_pa_t *s_ej_pa;
static uint32_t *s_ej_hpa;        // (EJ_MAXI per pool block: its steps' addresses)
static void ej_pa_count(uint32_t a, uint32_t op, int slow)
{
	if (!s_ej_pa)
		return;
	unsigned h = ((a >> 1) * 2654435761u) >> 16;
	for (unsigned t = 0; t < EJ_PAH; t++, h = (h + 1) & (EJ_PAH - 1)) {
		ej_pa_t *e = &s_ej_pa[h];
		if (!e->n[0] && !e->n[1] && !e->n[2] && !e->a) {
			e->a = a;
			e->op = op;
		}
		if (e->a == a) {
			e->n[slow]++;
			return;
		}
	}
}

// the sampled profile's marks (RBX_PA_CPU..): a block running, ej_run's lookup and test of the words, a block made
enum { EJ_PA_BLOCK = RBX_PA_CPU, EJ_PA_ENTRY, EJ_PA_MAKE, EJ_PA_STEP, EJ_PA_INTERP, EJ_PA_EAT, EJ_PA_RUNLOOP, EJ_PA_EXEC };
// ---- the interpreter's step, one function per opcode byte ----
#define EJ_STEP(hi) \
	static void ej_h_##hi(void) \
	{ \
		e132xs_t *const c = s_ej_c; \
		rbx_prof_set(EJ_PA_STEP); \
		if (!exec_op(c, 0x##hi)) \
			SR = (SR & 0xffe7ffffu) | (uint32_t)c->instruction_length | P_MASK; \
		if (UNLIKELY(SR & T_MASK) && GET_P && !c->delay_slot) { \
			c->delay_slot_taken = 0; \
			execute_exception(c, TRAPNO_TRACE_EXCEPTION); \
		} \
		rbx_prof_set(EJ_PA_BLOCK); \
	}
#define EJ_STEP16(x) EJ_STEP(x##0) EJ_STEP(x##1) EJ_STEP(x##2) EJ_STEP(x##3) EJ_STEP(x##4) EJ_STEP(x##5) EJ_STEP(x##6) \
	EJ_STEP(x##7) EJ_STEP(x##8) EJ_STEP(x##9) EJ_STEP(x##a) EJ_STEP(x##b) EJ_STEP(x##c) EJ_STEP(x##d) EJ_STEP(x##e) EJ_STEP(x##f)
#define G 1
#define L 0
EJ_STEP16(0) EJ_STEP16(1) EJ_STEP16(2) EJ_STEP16(3) EJ_STEP16(4) EJ_STEP16(5) EJ_STEP16(6) EJ_STEP16(7)
EJ_STEP16(8) EJ_STEP16(9) EJ_STEP16(a) EJ_STEP16(b) EJ_STEP16(c) EJ_STEP16(d) EJ_STEP16(e) EJ_STEP16(f)
#undef G
#undef L
#define EJ_T16(x) ej_h_##x##0, ej_h_##x##1, ej_h_##x##2, ej_h_##x##3, ej_h_##x##4, ej_h_##x##5, ej_h_##x##6, ej_h_##x##7, \
	ej_h_##x##8, ej_h_##x##9, ej_h_##x##a, ej_h_##x##b, ej_h_##x##c, ej_h_##x##d, ej_h_##x##e, ej_h_##x##f
static void (*const s_ej_h[256])(void) = { EJ_T16(0), EJ_T16(1), EJ_T16(2), EJ_T16(3), EJ_T16(4), EJ_T16(5), EJ_T16(6),
	EJ_T16(7), EJ_T16(8), EJ_T16(9), EJ_T16(a), EJ_T16(b), EJ_T16(c), EJ_T16(d), EJ_T16(e), EJ_T16(f) };

// the instruction's length in halfwords from its words (the decoders': decode_const / decode_immediate_s / decode_dis /
// decode_pcrel, XM, CALL, EXTEND)
static unsigned ej_len(uint32_t op, uint32_t w1)
{
	const uint32_t hi = op >> 8;
	if ((hi >= 0x10 && hi <= 0x1f) || (hi >= 0x90 && hi <= 0x9f) || hi == 0xee || hi == 0xef)
		return (w1 & 0x8000) ? 3 : 2;
	if (hi >= 0x60 && hi <= 0x7f && (hi & 1)) {
		const uint32_t n = op & 0x0f;
		return n == 1 ? 3 : (n == 2 || n == 3) ? 2 : 1;
	}
	if (hi == 0xce)
		return 2;
	if ((hi >= 0xe0 && hi <= 0xec) || (hi >= 0xf0 && hi <= 0xfc))   // (not FRAME 0xed: one word)
		return (op & 0x80) ? 2 : 1;
	return 1;
}
// 1: the block ends after it (2: after the instruction that follows, its delay slot)
static int ej_ends(uint32_t op)
{
	const uint32_t hi = op >> 8;
	if (hi >= 0xe0 && hi <= 0xec)
		return hi == 0xec || hi <= 0xeb ? 2 : 1;   // (DBcc, DBR: the delay slot too)
	if (hi >= 0xed || (hi >= 0xc0 && hi <= 0xcf) || hi <= 0x07)
		return 1;   // (frame, call, branches, traps; the software instructions, DO; CHK, MOVD / RET)
	return 0;
}

static void ej_flush(void)
{
	if (s_ej_stat && s_ej_npool) {   // (the blocks' pcs: how many have more than one block, for other frame pointers)
		unsigned same = 0, ins = 0;
		for (unsigned i = 0; i < s_ej_npool; i++) {
			for (unsigned j = 0; j < i; j++)
				if (s_ej_pool[j].pc == s_ej_pool[i].pc) {
					same++;
					break;
				}
			ins += s_ej_pool[i].n;
		}
		rbx_log("e1 jit flush: %u blocks at a pc made before (other FP), %u instructions in all", same, ins);
	}
	if (s_ej_stat && s_ej_npool)   // (what filled up: code words, blocks, kept words, slots)
		rbx_log("e1 jit flush: code %u/%u words, %u/%u blocks, %u/%u kept words, %u/%u slots", s_ejc.used, s_ejc.words,
		        s_ej_npool, (unsigned)EJ_BLOCKS, s_ej_nwords, (unsigned)EJ_WORDS, s_ej_nslots, (unsigned)EJ_SLOTS);
	if (s_ej_tab)
		memset(s_ej_tab, 0, EJ_TAB * sizeof(*s_ej_tab));
	s_ej_npool = 0;
	s_ej_nwords = 0;
	s_ej_nslots = 0;
	s_ejc.used = 0;
	s_ej_flushes++;
}
static void ej_stat_print(void)
{
	rbx_log("e1 jit: %llu block runs (%llu instructions, %llu native), %llu blocks made, %llu remade, %llu failed, %llu flushes, %llu links",
	        (unsigned long long)s_ej_runs, (unsigned long long)s_ej_ins, (unsigned long long)s_ej_nat,
	        (unsigned long long)s_ej_made, (unsigned long long)s_ej_remade, (unsigned long long)s_ej_fails,
	        (unsigned long long)s_ej_flushes, (unsigned long long)s_ej_chains);
	{   // (the interpreter's steps in blocks, by opcode byte: the most)
		char line[256];
		int o = 0;
		for (int t = 0; t < 12; t++) {
			int best = 0;
			for (int i = 1; i < 256; i++)
				if (s_ej_hop[i] > s_ej_hop[best])
					best = i;
			if (!s_ej_hop[best])
				break;
			o += snprintf(line + o, sizeof(line) - (size_t)o, " %02x:%llu", best, (unsigned long long)s_ej_hop[best]);
			s_ej_hop[best] = 0;
		}
		rbx_log("e1 jit: steps in blocks by opcode:%s", line);
	}
	rbx_log("e1 jit: interpreter steps: intblock %llu, interrupt %llu, no block run %llu (no block %llu, cycles %llu, trace %llu)",
	        (unsigned long long)s_ej_why[0], (unsigned long long)s_ej_why[1], (unsigned long long)s_ej_why[2],
	        (unsigned long long)s_ej_why0[0], (unsigned long long)s_ej_why0[1], (unsigned long long)s_ej_why0[2]);
	if (s_ej_pa) {   // (the steps in blocks by address, the most: inline / slow path)
		uint64_t tot[3] = { 0, 0, 0 };
		for (unsigned i = 0; i < EJ_PAH; i++)
			tot[0] += s_ej_pa[i].n[0], tot[1] += s_ej_pa[i].n[1], tot[2] += s_ej_pa[i].n[2];
		rbx_log("e1 jit: steps by address (inline %llu, slow paths %llu, run loop %llu):", (unsigned long long)tot[0],
		        (unsigned long long)tot[1], (unsigned long long)tot[2]);
		for (int t = 0; t < 40; t++) {
			unsigned best = 0;
			for (unsigned i = 1; i < EJ_PAH; i++)
				if (s_ej_pa[i].n[0] + s_ej_pa[i].n[1] + s_ej_pa[i].n[2] > s_ej_pa[best].n[0] + s_ej_pa[best].n[1] + s_ej_pa[best].n[2])
					best = i;
			ej_pa_t *e = &s_ej_pa[best];
			if (!e->n[0] && !e->n[1] && !e->n[2])
				break;
			rbx_log("e1 jit:   %08x %04x %llu %llu %llu", e->a, e->op, (unsigned long long)e->n[0], (unsigned long long)e->n[1],
			        (unsigned long long)e->n[2]);
			e->n[0] = e->n[1] = e->n[2] = 0;
			e->a = 1;
		}
	}
}
static void ej_ft_init(void);
static const char *const s_ej_pa_names[15] = { "e1 jit blocks", "e1 jit entry", "e1 jit make", "e1 jit steps",
                                              "e1 interpreter", "e1 eat", "e1 run loop", "e1 execute", "e1 loop_fast",
                                              "e1 loop_fast2", "e1 loop_fast3", "e1 loop_rows", "e1 loop_blend",
                                              "e1 loop_rect/dcopy", "e1 lib loops" };
static void ej_setup(e132xs_t *c)
{
	if (s_ej_on < 0) {
		s_ej_on = 0;
		if (getenv("E1_NOJIT"))
			return;
		s_ej_stat = getenv("E1_JITSTAT") != NULL;
		s_ej_nonative = getenv("E1_JITDBG") != NULL;
		if (s_ej_stat && !s_ej_pa) {
			s_ej_pa = (ej_pa_t *)calloc(EJ_PAH, sizeof(ej_pa_t));
			s_ej_hpa = (uint32_t *)calloc((size_t)EJ_BLOCKS * EJ_MAXI, 4);
			if (!s_ej_hpa) {
				free(s_ej_pa);
				s_ej_pa = NULL;
			}
		}
		ej_ft_init();
		if (!s_ej_pool)
			s_ej_pool = (ej_blk *)calloc(EJ_BLOCKS, sizeof(ej_blk));
		if (!s_ej_tab)
			s_ej_tab = (ej_blk **)calloc(EJ_TAB, sizeof(*s_ej_tab));
		if (!s_ej_buf)
			s_ej_buf = (uint32_t *)malloc(EJ_BUFW * 4);
		if (!s_ej_words)
			s_ej_words = (uint32_t *)malloc(EJ_WORDS * 4);
		if (!s_ej_pgw)
			s_ej_pgw = (uint32_t *)calloc(E132XS_PAGES, 4);
		if (!s_ej_lgw)
			s_ej_lgw = (uint32_t *)calloc(1u << 18, 4);
		if (!s_ej_slots)
			s_ej_slots = (ej_blk **)malloc(EJ_SLOTS * sizeof(*s_ej_slots));
		if (!s_ej_sgen)
			s_ej_sgen = (uint8_t *)calloc(EJ_SLOTS / 8, 1);
		s_ej_nogen = getenv("E1_JITNOGEN") != NULL;
		if (!s_ej_pool || !s_ej_tab || !s_ej_buf || !s_ej_words || !s_ej_pgw || !s_ej_lgw || !s_ej_slots || !s_ej_sgen ||
		    !aj_code_init(&s_ejc, EJ_CODE_BYTES))
			return;
		s_ej_on = 1;
		rbx_prof_name(EJ_PA_BLOCK, s_ej_pa_names, 15);
		if (s_ej_stat)
			atexit(ej_stat_print);
	}
	if (s_ej_on && s_ej_c != c) {
		if (s_ej_c)
			s_ej_c->pgw = s_ej_c->lgw = NULL;
		s_ej_c = c;
		c->pgw = s_ej_pgw;
		c->lgw = s_ej_lgw;
		ej_flush();
	}
}

#define EJ_OFS(f) ((int)offsetof(e132xs_t, f))
// 1 when the run loop's interrupt test would do something at the next instruction (a line asserted but masked or
// locked out, a timer interrupt inhibited: nothing)
static int ej_loud(void)
{
	const e132xs_t *const c = s_ej_c;
	return c->powerdown || c->intblock || irq_would_fire(c);
}
// the run loop's tests before the next instruction (at pc): leave unless the pc is it, cycles are left and the
// interrupt test would do nothing
static void ej_between(aj_buf *b, uint32_t pc, unsigned need, unsigned *ex, unsigned *nex)
{
	aj_ldr(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
	aj_mov32(b, AJ_R2, pc);
	aj_cmp(b, AJ_R1, AJ_R2);
	aj_ct_exit(b, AJ_NE, ex, nex);
	aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R11, T_MASK);
	aj_ct_exit(b, AJ_NE, ex, nex);
	aj_ldr(b, AJ_R1, AJ_R4, EJ_OFS(icount));
	if (need) {   // (more than the native instructions to come take: the run loop's test before each of them)
		aj_ldr(b, AJ_R2, AJ_R4, EJ_OFS(clck_scale));
		aj_mov32(b, AJ_R3, need);
		aj_put(b, 0xe1510213u);   // cmp r1, r3, lsl r2
	} else
		aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R1, 0);
	aj_ct_exit(b, AJ_LE, ex, nex);
	aj_ldr(b, AJ_R1, AJ_R4, EJ_OFS(powerdown));
	aj_ldr(b, AJ_R2, AJ_R4, EJ_OFS(intblock));
	aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R1, AJ_R1, AJ_R2, 0, 0);
	aj_ldr(b, AJ_R2, AJ_R4, EJ_OFS(timer_int_pending));
	aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R1, AJ_R1, AJ_R2, 0, 0);
	aj_ldr(b, AJ_R2, AJ_R4, EJ_OFS(g[ISR_REGISTER]));
	aj_dpi(b, AJ_AL, AJ_AND, 0, AJ_R2, AJ_R2, 0x7f);
	aj_dpr(b, AJ_AL, AJ_ORR, 1, AJ_R1, AJ_R1, AJ_R2, 0, 0);
	const unsigned quiet = aj_bcc(b, AJ_EQ);
	aj_call(b, (const void *)ej_loud);
	aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R0, 0);
	aj_ct_exit(b, AJ_NE, ex, nex);
	aj_patch(b, quiet, b->n);
}

// ---- native instructions ----
// SR lives in r11 inside a block: written back before C runs (an interpreter's step, ej_cstep, the block's end),
// read again after it
static void ej_sr_put(aj_buf *b) { aj_str(b, AJ_R11, AJ_R4, EJ_OFS(g[1])); }
static void ej_sr_get(aj_buf *b) { aj_ldr(b, AJ_R11, AJ_R4, EJ_OFS(g[1])); }

// the flags from the ARM's NZCV (bits 31-28, as an index: N 8, Z 4, C 2, V 1) as E1 bits (C 1, Z 2, N 4, V 8):
// [0] add, [16] subtract (C a borrow), [32] compare (C a borrow, N signed less), [48] Z N, [64] C Z N, [80] Z
enum { EJF_ADD = 0, EJF_SUB = 16, EJF_CMP = 32, EJF_ZN = 48, EJF_CZN = 64, EJF_Z = 80 };
static uint8_t s_ej_ft[96];
static void ej_ft_init(void)
{
	for (int i = 0; i < 16; i++) {
		const int n = i >> 3 & 1, z = i >> 2 & 1, cy = i >> 1 & 1, v = i & 1;
		s_ej_ft[EJF_ADD + i] = (uint8_t)(cy | z << 1 | n << 2 | v << 3);
		s_ej_ft[EJF_SUB + i] = (uint8_t)((!cy) | z << 1 | n << 2 | v << 3);
		s_ej_ft[EJF_CMP + i] = (uint8_t)((!cy) | z << 1 | (n ^ v) << 2 | v << 3);
		s_ej_ft[EJF_ZN + i] = (uint8_t)(z << 1 | n << 2);
		s_ej_ft[EJF_CZN + i] = (uint8_t)(cy | z << 1 | n << 2);
		s_ej_ft[EJF_Z + i] = (uint8_t)(z << 1);
	}
}
static void ej_mrs(aj_buf *b, int rd) { aj_put(b, 0xe10f0000u | (uint32_t)rd << 12); }
static void ej_ldrb_r(aj_buf *b, int rt, int rn, int rm) { aj_put(b, 0xe7d00000u | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (uint32_t)rm); }
static void ej_mul(aj_buf *b, int rd, int rm, int rs) { aj_put(b, 0xe0000090u | (uint32_t)rd << 16 | (uint32_t)rs << 8 | (uint32_t)rm); }
static void ej_mla(aj_buf *b, int rd, int rm, int rs, int rn) { aj_put(b, 0xe0200090u | (uint32_t)rd << 16 | (uint32_t)rn << 12 | (uint32_t)rs << 8 | (uint32_t)rm); }
// an operation with a constant (in r12 when ARM cannot encode it)
static void ej_dpk(aj_buf *b, int opc, int s, int rd, int rn, uint32_t v)
{
	uint32_t enc;
	if (aj_imm_enc(v, &enc))
		aj_dpi(b, AJ_AL, opc, s, rd, rn, v);
	else {
		aj_mov32(b, AJ_R12, v);
		aj_dpr(b, AJ_AL, opc, s, rd, rn, AJ_R12, 0, 0);
	}
}
// (while making a block) the flags (C Z N V) read after the instruction being made before they are written again (a
// branch, an interpreter's step, the block's end), and whether H is known clear (a MOV / MOVI made it so since the last
// step of the interpreter)
static uint32_t s_ej_live;
static int s_ej_hclr;
// SR = (SR & ~clear) | the flags of the ARM's last flag setting (table t): unless none of them is read later (and H,
// when cleared, known clear already)
static void ej_flags(aj_buf *b, int t, uint32_t clear)
{
	const int hneed = (clear & H_MASK) && !s_ej_hclr;
	if (clear & H_MASK)
		s_ej_hclr = 1;
	if (!(clear & s_ej_live & 0xf)) {
		if (hneed) {
			aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R11, AJ_R11, H_MASK);
		}
		return;
	}
	if (!hneed)
		clear &= ~H_MASK;
	ej_mrs(b, AJ_R3);
	aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R3, 0, AJ_R3, 1, 28);
	if (t)
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R3, AJ_R3, (uint32_t)t);
	ej_ldrb_r(b, AJ_R3, AJ_R5, AJ_R3);
	aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R11, AJ_R11, clear);
	aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R11, AJ_R11, AJ_R3, 0, 0);
}

typedef struct {
	uint32_t a, op, w1, w2;
	unsigned len;     // halfwords
	int native;       // 1: ARM code (ej_native), 0: the interpreter's step
	unsigned cyc;     // (native: its cycles in cc1 counted by the block; MUL counts its own)
	unsigned ncyc;    // (native: the most it takes, for the cycles tests)
} ej_ins;

// A block is made for one frame pointer (its locals at fixed places in l[]), or, when FP & 63 is at most EJ_GENMAX, for
// all those (a generic block: its locals from r9 = &l[FP & 63], set at its entry from SR, never wrapping past l[63]:
// local codes up to 17, CALL's return SR). Most blocks were made again for each call depth (coolmini: 9.6K of 14.9K
// blocks at a pc already made, the code region filled and everything was made again)
#define EJ_GENMAX 46u
#define EJ_FPANY 0xffffffffu          // (ej_blk.fp of a generic block)
#define EJ_LOC 0x10000                // (ej_reg: a local from r9)
#define AJ_LR 14
#define EJ_HASH(pc) ((((pc) >> 1) ^ ((pc) >> 15)) & (EJ_TAB - 1))   // (all of a pc's blocks in one list)
// a block for this FP
#define EJ_FITS(k, f) ((k)->fp == (f) || ((k)->fp == EJ_FPANY && ((f) & 63) <= EJ_GENMAX))
static int s_ej_gen;                  // (while making a block: generic)
// a register's place: global (2..15 only: the others have their own reads and writes; its offset in the state) or
// local (its offset in the state, or EJ_LOC | its offset from r9 in a generic block)
static int ej_reg(int global, uint32_t code, uint32_t fp)
{
	if (global)
		return code >= 2 && code <= 15 ? (int)(4 * code) : -1;
	if (s_ej_gen)
		return EJ_LOC | (int)(4 * code);
	return EJ_OFS(l[0]) + (int)(4 * ((code + fp) & 0x3f));
}
static void ej_ld(aj_buf *b, int rt, int reg) { aj_ldr(b, rt, (reg & EJ_LOC) ? AJ_R9 : AJ_R4, reg & 0xffff); }
static void ej_st(aj_buf *b, int rt, int reg) { aj_str(b, rt, (reg & EJ_LOC) ? AJ_R9 : AJ_R4, reg & 0xffff); }
// r9 = &l[FP & 63] (a generic block: at its entry and after C that may have moved FP)
static void ej_rl(aj_buf *b)
{
	if (!s_ej_gen)
		return;
	aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R9, 0, AJ_R11, 1, 25);
	aj_dpi(b, AJ_AL, AJ_AND, 0, AJ_R9, AJ_R9, 0x3f);
	aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R9, AJ_R4, AJ_R9, 0, 2);
	aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R9, AJ_R9, (uint32_t)EJ_OFS(l[0]));
}
// decode_immediate_s from the words
static uint32_t ej_imm_s(uint32_t op, uint32_t w1, uint32_t w2)
{
	switch (op & 0x0f) {
	case 1: return w1 << 16 | w2;
	case 2: return w1;
	case 3: return 0xffff0000u | w1;
	default: return (uint32_t)s_immediate_values[op & 0x0f];
	}
}
// decode_const from the words
static uint32_t ej_const(uint32_t w1, uint32_t w2)
{
	if (w1 & 0x8000)
		return (w1 & 0x3fff) << 16 | w2 | ((w1 & 0x4000) ? 0xc0000000u : 0);
	return (w1 & 0x3fff) | ((w1 & 0x4000) ? 0xffffc000u : 0);
}

// the instruction as ARM code (1), or 0 when it is not one of these forms (the interpreter's step instead); b NULL:
// only the answer. Native forms: no access to PC / SR / the special globals, no memory, no exception: their effects
// are the handlers', their cycles (cc1 each) counted by the caller
static int ej_native(aj_buf *b, const ej_ins *in, uint32_t fp)
{
	const uint32_t op = in->op, hi = op >> 8, d = (op >> 4) & 15, s = op & 15;
	const int dg = !(hi & 2), sg = !(hi & 1);
	int rd, rs;
	switch (hi) {
	case 0x27:   // MOV Ld, Ls (H cleared, Z N)
		rd = ej_reg(0, d, fp);
		rs = ej_reg(0, s, fp);
		if (!b)
			return 1;
		ej_ld(b, AJ_R0, rs);
		ej_st(b, AJ_R0, rd);
		aj_dpr(b, AJ_AL, AJ_MOV, 1, AJ_R0, 0, AJ_R0, 0, 0);
		ej_flags(b, EJF_ZN, Z_MASK | N_MASK | H_MASK);
		return 1;
	case 0x14: case 0x15: case 0x16: case 0x17:   // MASK Rd, Rs, const (Z)
	case 0x18: case 0x19: case 0x1a: case 0x1b: { // SUM Rd, Rs, const (C V Z N)
		rd = ej_reg(dg, d, fp);
		rs = ej_reg(sg, s, fp);
		if (rd < 0 || rs < 0)
			return 0;
		if (!b)
			return 1;
		const uint32_t k = ej_const(in->w1, in->w2);
		ej_ld(b, AJ_R0, rs);
		if (hi <= 0x17) {
			ej_dpk(b, AJ_AND, 1, AJ_R0, AJ_R0, k);
			ej_st(b, AJ_R0, rd);
			ej_flags(b, EJF_Z, Z_MASK);
		} else {
			ej_dpk(b, AJ_ADD, 1, AJ_R0, AJ_R0, k);
			ej_st(b, AJ_R0, rd);
			ej_flags(b, EJF_ADD, C_MASK | V_MASK | Z_MASK | N_MASK);
		}
		return 1;
	}
	case 0x20: case 0x21: case 0x22: case 0x23:   // CMP Rd, Rs
	case 0x28: case 0x29: case 0x2a: case 0x2b:   // ADD Rd, Rs
	case 0x48: case 0x49: case 0x4a: case 0x4b:   // SUB Rd, Rs
	case 0x34: case 0x35: case 0x36: case 0x37:   // ANDN
	case 0x38: case 0x39: case 0x3a: case 0x3b:   // OR
	case 0x3c: case 0x3d: case 0x3e: case 0x3f:   // XOR
	case 0x54: case 0x55: case 0x56: case 0x57: { // AND
		rd = ej_reg(dg, d, fp);
		rs = ej_reg(sg, s, fp);
		if (rd < 0 || rs < 0)
			return 0;
		if (!b)
			return 1;
		ej_ld(b, AJ_R0, rd);
		ej_ld(b, AJ_R1, rs);
		const uint32_t g = hi & 0xfc;
		if (g == 0x20) {
			aj_dpr(b, AJ_AL, AJ_CMP, 1, 0, AJ_R0, AJ_R1, 0, 0);
			ej_flags(b, EJF_CMP, C_MASK | V_MASK | Z_MASK | N_MASK);
			return 1;
		}
		if (g == 0x28 || g == 0x48) {
			aj_dpr(b, AJ_AL, g == 0x28 ? AJ_ADD : AJ_SUB, 1, AJ_R0, AJ_R0, AJ_R1, 0, 0);
			ej_st(b, AJ_R0, rd);
			ej_flags(b, g == 0x28 ? EJF_ADD : EJF_SUB, C_MASK | V_MASK | Z_MASK | N_MASK);
			return 1;
		}
		const int opc = g == 0x34 ? AJ_BIC : g == 0x38 ? AJ_ORR : g == 0x3c ? AJ_EOR : AJ_AND;
		aj_dpr(b, AJ_AL, opc, 1, AJ_R0, AJ_R0, AJ_R1, 0, 0);
		ej_st(b, AJ_R0, rd);
		ej_flags(b, EJF_Z, Z_MASK);
		return 1;
	}
	case 0x58: case 0x59: case 0x5a: case 0x5b: {   // NEG Rd, Rs (C V Z N: 0 - Rs)
		rd = ej_reg(dg, d, fp);
		rs = ej_reg(sg, s, fp);
		if (rd < 0 || rs < 0)
			return 0;
		if (!b)
			return 1;
		ej_ld(b, AJ_R1, rs);
		aj_dpi(b, AJ_AL, AJ_RSB, 1, AJ_R0, AJ_R1, 0);
		ej_st(b, AJ_R0, rd);
		ej_flags(b, EJF_SUB, C_MASK | V_MASK | Z_MASK | N_MASK);
		return 1;
	}
	case 0x60: case 0x61: case 0x62: case 0x63:   // CMPI Rd, imm
	case 0x68: case 0x69: case 0x6a: case 0x6b: { // ADDI Rd, imm
		rd = ej_reg(dg, d, fp);
		if (rd < 0 || (hi >= 0x68 && !(op & 0x10f)))
			return 0;   // (ADDI with n 0: the carry's form)
		if (!b)
			return 1;
		const uint32_t imm = (hi & 1) ? ej_imm_s(op, in->w1, in->w2) : op & 0x0f;
		ej_ld(b, AJ_R0, rd);
		if (hi <= 0x63) {
			ej_dpk(b, AJ_CMP, 1, 0, AJ_R0, imm);
			ej_flags(b, EJF_CMP, C_MASK | V_MASK | Z_MASK | N_MASK);
		} else {
			ej_dpk(b, AJ_ADD, 1, AJ_R0, AJ_R0, imm);
			ej_st(b, AJ_R0, rd);
			ej_flags(b, EJF_ADD, C_MASK | V_MASK | Z_MASK | N_MASK);
		}
		return 1;
	}
	case 0x66: case 0x67: {   // MOVI Ld, imm (H V Z N: known here)
		rd = ej_reg(0, d, fp);
		if (!b)
			return 1;
		const uint32_t imm = (hi & 1) ? ej_imm_s(op, in->w1, in->w2) : op & 0x0f;
		aj_mov32(b, AJ_R0, imm);
		ej_st(b, AJ_R0, rd);
		const int hneed = !s_ej_hclr;
		s_ej_hclr = 1;
		if (!((Z_MASK | N_MASK | V_MASK) & s_ej_live) && !hneed)
			return 1;
		aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R11, AJ_R11, Z_MASK | N_MASK | V_MASK | H_MASK);
		const uint32_t f = (imm == 0 ? Z_MASK : 0) | SIGN_TO_N(imm);
		if (f)
			aj_dpi(b, AJ_AL, AJ_ORR, 0, AJ_R11, AJ_R11, f);
				return 1;
	}
	case 0x70: case 0x71: case 0x72: case 0x73: {   // CMPBI Rd, imm (Z), n != 0
		const uint32_t n = ((op & 0x100) >> 4) | (op & 0x0f);
		rd = ej_reg(dg, d, fp);
		if (rd < 0 || !n)
			return 0;
		if (!b)
			return 1;
		const uint32_t imm = n == 31 ? 0x7fffffffu : (hi & 1) ? ej_imm_s(op, in->w1, in->w2) : op & 0x0f;
		ej_ld(b, AJ_R0, rd);
		ej_dpk(b, AJ_TST, 1, 0, AJ_R0, imm);
		ej_flags(b, EJF_Z, Z_MASK);
		return 1;
	}
	case 0x74: case 0x75: case 0x76: case 0x77:   // ANDNI
	case 0x78: case 0x79: case 0x7a: case 0x7b:   // ORI
	case 0x7c: case 0x7d: case 0x7e: case 0x7f: { // XORI (Z)
		rd = ej_reg(dg, d, fp);
		if (rd < 0)
			return 0;
		if (!b)
			return 1;
		const int kind = hi <= 0x77 ? 1 : hi <= 0x7b ? 2 : 3;
		uint32_t imm;
		if (kind == 1 && (op & 0x10f) == 0x10f)
			imm = 0x7fffffffu;
		else
			imm = (hi & 1) ? ej_imm_s(op, in->w1, in->w2) : op & 0x0f;
		ej_ld(b, AJ_R0, rd);
		ej_dpk(b, kind == 1 ? AJ_BIC : kind == 2 ? AJ_ORR : AJ_EOR, 1, AJ_R0, AJ_R0, imm);
		ej_st(b, AJ_R0, rd);
		ej_flags(b, EJF_Z, Z_MASK);
		return 1;
	}
	case 0xa0: case 0xa1: case 0xa2: case 0xa3:   // SHRI Rd, n (C Z N)
	case 0xa4: case 0xa5: case 0xa6: case 0xa7: { // SARI Rd, n
		rd = ej_reg(dg, d, fp);
		if (rd < 0)
			return 0;
		if (!b)
			return 1;
		const uint32_t n = (hi & 1) ? 0x10 | (op & 0x0f) : op & 0x0f;
		ej_ld(b, AJ_R0, rd);
		if (n) {
			aj_dpr(b, AJ_AL, AJ_MOV, 1, AJ_R0, 0, AJ_R0, hi <= 0xa3 ? 1 : 2, (int)n);
			ej_st(b, AJ_R0, rd);
			ej_flags(b, EJF_CZN, C_MASK | Z_MASK | N_MASK);
		} else {   // (n 0: the value as it is, C cleared)
			aj_dpr(b, AJ_AL, AJ_MOV, 1, AJ_R0, 0, AJ_R0, 0, 0);
			ej_flags(b, EJF_ZN, C_MASK | Z_MASK | N_MASK);
		}
		return 1;
	}
	case 0xa8: case 0xa9: case 0xaa: case 0xab: {   // SHLI Rd, n (C V Z N: shl_common)
		rd = ej_reg(dg, d, fp);
		if (rd < 0)
			return 0;
		if (!b)
			return 1;
		const uint32_t n = (hi & 1) ? 0x10 | (op & 0x0f) : op & 0x0f;
		ej_ld(b, AJ_R1, rd);
		if (!n) {   // (the value as it is: C V cleared)
			aj_dpr(b, AJ_AL, AJ_MOV, 1, AJ_R0, 0, AJ_R1, 0, 0);
			ej_flags(b, EJF_ZN, C_MASK | V_MASK | Z_MASK | N_MASK);
			return 1;
		}
		aj_dpr(b, AJ_AL, AJ_MOV, 1, AJ_R0, 0, AJ_R1, 0, (int)n);   // movs r0, r1, lsl #n
		ej_st(b, AJ_R0, rd);
		if (!(s_ej_live & 0xf))
			return 1;
		ej_mrs(b, AJ_R3);
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R3, 0, AJ_R3, 1, 28);
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R3, AJ_R3, EJF_CZN);
		ej_ldrb_r(b, AJ_R3, AJ_R5, AJ_R3);
		// V: the bits shifted out and the result's sign not all the same (the top n + 1 bits of the value)
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R12, 0, AJ_R1, n == 31 ? 0 : 2, (int)(31 - n));   // asr (n 31: the value)
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R12, AJ_R12, 1);
		aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R12, 1);
		aj_dpi(b, 8 /* HI */, AJ_ORR, 0, AJ_R3, AJ_R3, V_MASK);
		aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R11, AJ_R11, C_MASK | V_MASK | Z_MASK | N_MASK);
		aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R11, AJ_R11, AJ_R3, 0, 0);
				return 1;
	}
	case 0xbc: case 0xbd: case 0xbe: case 0xbf: {   // MUL Rd, Rs (Z N; 3 cycles, 5 when either is past 16 bits)
		rd = ej_reg(dg, d, fp);
		rs = ej_reg(sg, s, fp);
		if (rd < 0 || rs < 0)
			return 0;
		if (!b)
			return 1;
		ej_ld(b, AJ_R0, rd);
		ej_ld(b, AJ_R1, rs);
		aj_put(b, 0xe0120190u);   // muls r2, r0, r1
		ej_st(b, AJ_R2, rd);
		ej_flags(b, EJF_ZN, Z_MASK | N_MASK);
		// the cycles here (ej_mul_cycles: the native count leaves them out)
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R0, AJ_R0, 0x8000);
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJ_R1, 0x8000);
		aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R0, AJ_R0, AJ_R1, 0, 0);
		aj_mov32(b, AJ_R3, 3);
		aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R0, 0x10000);
		aj_dpi(b, 2 /* CS */, AJ_MOV, 0, AJ_R3, 0, 5);
		aj_ldr(b, AJ_R2, AJ_R4, EJ_OFS(clck_scale));
		aj_ldr(b, AJ_R1, AJ_R4, EJ_OFS(icount));
		aj_put(b, 0xe0411213u);   // sub r1, r1, r3, lsl r2
		aj_str(b, AJ_R1, AJ_R4, EJ_OFS(icount));
		return 1;
	}
	case 0xce: {   // EXTEND: EMUL (N), EMAC
		const uint32_t func = in->w1;
		if (func != 0x100 && func != 0x102 && func != 0x10a)
			return 0;
		if (!b)
			return 1;
		ej_ld(b, AJ_R0, ej_reg(0, s, fp));
		ej_ld(b, AJ_R1, ej_reg(0, d, fp));
		if (func == 0x10a) {
			aj_ldr(b, AJ_R2, AJ_R4, EJ_OFS(g[15]));
			ej_mla(b, AJ_R0, AJ_R0, AJ_R1, AJ_R2);
		} else
			ej_mul(b, AJ_R0, AJ_R0, AJ_R1);
		aj_str(b, AJ_R0, AJ_R4, EJ_OFS(g[15]));
		return 1;
	}
	}
	return 0;
}

// the flags (C Z N V) a native instruction writes, and those a branch reads
static uint32_t ej_fw(const ej_ins *in)
{
	const uint32_t hi = in->op >> 8;
	if (in->native == 4)
		return Z_MASK | N_MASK;
	if (in->native != 1)
		return 0;
	if (hi == 0x27 || (hi >= 0xbc && hi <= 0xbf))
		return Z_MASK | N_MASK;
	if ((hi >= 0x14 && hi <= 0x17) || (hi >= 0x34 && hi <= 0x3f) || (hi >= 0x54 && hi <= 0x57) || (hi >= 0x70 && hi <= 0x7f))
		return Z_MASK;
	if (hi == 0x66 || hi == 0x67)
		return Z_MASK | N_MASK | V_MASK;
	if (hi >= 0xa0 && hi <= 0xa7)
		return C_MASK | Z_MASK | N_MASK;
	if (hi == 0xce)
		return 0;
	return C_MASK | Z_MASK | N_MASK | V_MASK;
}

// the state after native instructions, before an interpreter's step or the block's end: the cycles taken (acc, in
// cc1), SR's ILC and P as the last one's tail left them (len: its halfwords)
static void ej_settle(aj_buf *b, unsigned acc, unsigned len)
{
	if (acc) {
		aj_ldr(b, AJ_R2, AJ_R4, EJ_OFS(clck_scale));
		aj_ldr(b, AJ_R1, AJ_R4, EJ_OFS(icount));
		aj_mov32(b, AJ_R3, acc);
		aj_put(b, 0xe0411213u);   // sub r1, r1, r3, lsl r2
		aj_str(b, AJ_R1, AJ_R4, EJ_OFS(icount));
	}
	if (len) {
		aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R11, AJ_R11, 0x00180000u);
		aj_dpi(b, AJ_AL, AJ_ORR, 0, AJ_R11, AJ_R11, (uint32_t)len << ILC_SHIFT | P_MASK);
			}
}
// ---- loads and stores (the page table in r6 / r7) ----
typedef struct {
	int load, size, sign;   // a load or a store, of 1 / 2 / 4 bytes (a load's sign extended)
	int ptr, val;           // the pointer's and the value's offsets in the state (ptr -1: an absolute address, 0)
	uint32_t disp;          // address = pointer + disp
	uint32_t post;          // then the pointer + post (0: none)
	int post_after_check;   // (STW.P: the pointer moves before its 0 test)
	int dbl, val2;          // (LDD / STD .D .N: two words, the second register's offset)
} ej_memop;
// decode_dis from the words: the displacement and its sub type
static uint32_t ej_dis(uint32_t w1, uint32_t w2, uint32_t *sub)
{
	*sub = (w1 & 0x3000) >> 12;
	if (w1 & 0x8000)
		return w2 | (w1 & 0xfff) << 16 | ((w1 & 0x4000) ? 0xf0000000u : 0);
	return (w1 & 0xfff) | ((w1 & 0x4000) ? 0xfffff000u : 0);
}
// the instruction as a plain load or store (1), with its fields; 0: another form (the interpreter's step)
static int ej_memop_of(const ej_ins *in, uint32_t fp, ej_memop *m)
{
	const uint32_t op = in->op, hi = op >> 8, d = (op >> 4) & 15, s = op & 15;
	const int dg = !(hi & 2), sg = !(hi & 1);
	memset(m, 0, sizeof(*m));
	if (hi >= 0x90 && hi <= 0x9f) {
		uint32_t sub;
		const uint32_t extra = ej_dis(in->w1, in->w2, &sub);
		const int n_form = (hi & 4) != 0;
		m->load = hi <= 0x97;
		if (n_form) {   // (LD / ST .N: the pointer a global 2-15 or a local)
			if ((m->ptr = ej_reg(dg, d, fp)) < 0)
				return 0;
		} else if (dg && d == SR_REGISTER)
			m->ptr = -1;   // (the absolute address)
		else if ((m->ptr = ej_reg(dg, d, fp)) < 0)
			return 0;
		if ((m->val = ej_reg(sg, s, fp)) < 0)
			return 0;
		uint32_t step;
		switch (sub) {
		case 0:
			if (!m->load)
				return 0;   // (STBS: a range test)
			m->size = 1, m->sign = 1, step = extra;
			break;
		case 1:
			m->size = 1, step = extra;
			break;
		case 2:
			if (!m->load && (extra & 1))
				return 0;   // (STHS: a range test)
			m->size = 2, m->sign = (int)(extra & 1), step = extra & ~1u;
			break;
		default:
			if ((extra & 3) == 1) {   // (LDD / STD: the register after the value's too)
				m->dbl = 1;
				if (sg ? (s + 1 > 15 || s < 2) : 0)
					return 0;
				m->val2 = ej_reg(sg, sg ? s + 1 : (s + 1) & 15, fp);
				if (!sg)
					m->val2 = ej_reg(0, s + 1, fp);
				if (n_form && m->val2 == m->ptr && !m->load)
					return 0;   // (STD.N: its second value read after the pointer moved)
				m->size = 4, step = extra & ~1u;
				break;
			}
			if (extra & 3)
				return 0;   // (the I/O space, LDW.S / STW.S)
			m->size = 4, step = extra;
			break;
		}
		if (n_form) {
			m->post = step;
			if (m->load && dg == sg && d == s)
				m->post = 0;   // (the value into the pointer: not moved)
			if (m->dbl && m->load && !(dg != sg || (m->val != m->ptr && m->val2 != m->ptr)))
				m->post = 0;   // (LDD.N into the pointer)
		} else
			m->disp = step;
		return 1;
	}
	switch (hi) {
	case 0xd0: case 0xd1:   // LDW.R
	case 0xd4: case 0xd5:   // LDW.P
	case 0xd8: case 0xd9:   // STW.R
	case 0xdc: case 0xdd: { // STW.P
		const int g = !(hi & 1);
		m->load = hi <= 0xd5;
		m->size = 4;
		m->ptr = ej_reg(0, d, fp);
		if ((m->val = ej_reg(g, s, fp)) < 0)
			return 0;
		if (hi & 4) {
			m->post = 4;
			if (m->load && !g && m->val == m->ptr)
				m->post = 0;   // (Hidden Catch: the value into the pointer, not moved)
			m->post_after_check = !m->load;
		}
		return 1;
	}
	}
	return 0;
}
static void ej_ldrh_r(aj_buf *b, int rt, int rn, int rm) { aj_put(b, 0xe19000b0u | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (uint32_t)rm); }
static void ej_strh_r(aj_buf *b, int rt, int rn, int rm) { aj_put(b, 0xe18000b0u | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (uint32_t)rm); }
static void ej_strb_r(aj_buf *b, int rt, int rn, int rm) { aj_put(b, 0xe7c00000u | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (uint32_t)rm); }
static void ej_str_r(aj_buf *b, int rt, int rn, int rm) { aj_put(b, 0xe7800000u | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (uint32_t)rm); }
static void ej_sxth(aj_buf *b, int rd, int rm) { aj_put(b, 0xe6bf0070u | (uint32_t)rd << 12 | (uint32_t)rm); }
static void ej_sxtb(aj_buf *b, int rd, int rm) { aj_put(b, 0xe6af0070u | (uint32_t)rd << 12 | (uint32_t)rm); }

// the interpreter's step for the instruction at in (the native instructions before it settled first: acc cycles, plen
// the last one's halfwords, 0 none), then the run loop's tests before the next one (need: the native cycles to come)
// (in C, its words kept in the code after a branch over them: a step took ~50 ARM words inline, the 8 MB region
// filled with ~4800 blocks and was made again several times a minute in Raccoon World)
typedef struct {
	uint32_t a, op, acc, plen, need, next, cyc, flags;   // flags: 1 the tests after it, 2 the cycles put back (readd)
} ej_sd;
static int ej_cstep(const ej_sd *d)
{
	e132xs_t *const c = s_ej_c;
	if (s_ej_pa)
		ej_pa_count(d->a, d->op, 1);
	if (d->acc)
		c->icount -= (int32_t)(d->acc << c->clck_scale);
	if (d->plen)
		SR = (SR & 0xffe7ffffu) | d->plen << ILC_SHIFT | P_MASK;
	PC = d->a + 2;
	OP = d->op;
	c->instruction_length = 1 << ILC_SHIFT;
	s_ej_h[d->op >> 8]();
	if (d->flags & 1) {
		if (PC != d->next || (SR & T_MASK) || c->icount <= (int32_t)(d->need << c->clck_scale))
			return 1;
		if ((c->powerdown | (uint32_t)c->intblock | c->timer_int_pending | (ISR & 0x7f)) && ej_loud())
			return 1;
	}
	if (d->flags & 2)   // (the native path's count goes on as if it had run: its cycles so far and this one's back)
		c->icount += (int32_t)((d->acc + d->cyc) << c->clck_scale);
	return 0;
}
static void ej_step_(aj_buf *b, const ej_ins *in, unsigned acc, unsigned plen, int tests, unsigned need, int readd,
                     unsigned *ex, unsigned *nex)
{
	const unsigned skip = aj_bcc(b, AJ_AL);
	const unsigned at = b->n;
	aj_put(b, in->a);
	aj_put(b, in->op);
	aj_put(b, acc);
	aj_put(b, plen);
	aj_put(b, need);
	aj_put(b, in->a + 2 * in->len);
	aj_put(b, in->cyc);
	aj_put(b, (uint32_t)(tests | readd << 1));
	aj_patch(b, skip, b->n);
	// sub r0, pc, #(its distance): pc reads 8 ahead
	ej_sr_put(b);
	aj_put(b, 0xe24f0000u | (uint32_t)(4 * (b->n + 2 - at)));
	aj_call(b, (const void *)ej_cstep);
	ej_sr_get(b);
	ej_rl(b);
	aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R0, 0);
	aj_ct_exit(b, AJ_NE, ex, nex);
}
// an interpreter's step on the main path: inline (through ej_cstep the step-heavy boards lost 10%: Iron Fortress
// 27.3 -> 30.4 ms); the slow paths (rarely taken) go through ej_cstep
static void ej_step(aj_buf *b, const ej_ins *in, unsigned acc, unsigned plen, int tests, unsigned need, unsigned *ex,
                    unsigned *nex)
{
	ej_settle(b, acc, plen);
	aj_mov32(b, AJ_R1, in->a + 2);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
	aj_mov32(b, AJ_R1, in->op);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(op));
	aj_mov32(b, AJ_R1, 1u << ILC_SHIFT);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
	ej_sr_put(b);
	aj_call(b, (const void *)s_ej_h[in->op >> 8]);
	ej_sr_get(b);
	ej_rl(b);
	if (tests)
		ej_between(b, in->a + 2 * in->len, need, ex, nex);
}

// a load or a store: its host page's memory when the page has some and the pointer is not 0, else the interpreter's
// step (out of the line; after it the cycles the native path has not counted yet are put back: acc + 1, its own)
static void ej_mem(aj_buf *b, const ej_ins *in, const ej_memop *m, unsigned acc, unsigned plen, unsigned need,
                   unsigned *ex, unsigned *nex)
// (acc: the cycles before it; the slow path puts back acc + its own, in->cyc)
{
	unsigned slow[3], ns = 0;
	if (m->ptr >= 0) {
		ej_ld(b, AJ_R8, m->ptr);
		aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R8, 0);
		slow[ns++] = aj_bcc(b, AJ_EQ);
	} else
		aj_mov32(b, AJ_R8, 0);
	if (m->disp)
		ej_dpk(b, AJ_ADD, 0, AJ_R0, AJ_R8, m->disp);
	else
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R8, 0, 0);
	if (m->dbl) {   // (address + 4 in another 4 KB line: the interpreter. r12 held the constant before: the test was
		            // always "another page", the fast path never taken)
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R3, 0, AJ_R0, 0, 20);
		aj_mov32(b, AJ_R12, 0xffc00000u);
		aj_cmp(b, AJ_R3, AJ_R12);
		slow[ns++] = aj_bcc(b, 2 /* CS */);
	}
	const int tab = m->load ? AJ_R6 : AJ_R7;
	aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R1, 0, AJ_R0, 1, E132XS_PAGE_SHIFT);   // r1 = page
	aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R3, tab, AJ_R1, 0, 3);                 // r3 = &tab[page]
	aj_ldr(b, AJ_R2, AJ_R3, 0);                                            // base
	aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
	slow[ns++] = aj_bcc(b, AJ_EQ);
	aj_ldr(b, AJ_R3, AJ_R3, 4);                                            // mask
	aj_dpr(b, AJ_AL, AJ_AND, 0, AJ_R1, AJ_R0, AJ_R3, 0, 0);
	if (!m->load)
		ej_ld(b, AJ_LR, m->val);
	switch (m->size) {
	case 4:
		aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R1, AJ_R1, 3);
		if (m->dbl) {   // (the second word at address + 4 in the same page: its own offset)
			aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R12, AJ_R0, 4);
			aj_dpr(b, AJ_AL, AJ_AND, 0, AJ_R12, AJ_R12, AJ_R3, 0, 0);
			aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R12, AJ_R12, 3);
			if (m->load) {
				aj_ldr_rs(b, AJ_R0, AJ_R2, AJ_R1, 0);
				aj_ldr_rs(b, AJ_R1, AJ_R2, AJ_R12, 0);
				ej_st(b, AJ_R0, m->val);
				ej_st(b, AJ_R1, m->val2);
			} else {
				ej_str_r(b, AJ_LR, AJ_R2, AJ_R1);
				ej_ld(b, AJ_LR, m->val2);
				ej_str_r(b, AJ_LR, AJ_R2, AJ_R12);
			}
		} else if (m->load)
			aj_ldr_rs(b, AJ_R0, AJ_R2, AJ_R1, 0);
		else
			ej_str_r(b, AJ_LR, AJ_R2, AJ_R1);
		break;
	case 2:
		aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R1, AJ_R1, 1);
		aj_dpi(b, AJ_AL, AJ_EOR, 0, AJ_R1, AJ_R1, 2);
		if (m->load) {
			ej_ldrh_r(b, AJ_R0, AJ_R2, AJ_R1);
			if (m->sign)
				ej_sxth(b, AJ_R0, AJ_R0);
		} else
			ej_strh_r(b, AJ_LR, AJ_R2, AJ_R1);
		break;
	default:
		aj_dpi(b, AJ_AL, AJ_EOR, 0, AJ_R1, AJ_R1, 3);
		if (m->load) {
			ej_ldrb_r(b, AJ_R0, AJ_R2, AJ_R1);
			if (m->sign)
				ej_sxtb(b, AJ_R0, AJ_R0);
		} else
			ej_strb_r(b, AJ_LR, AJ_R2, AJ_R1);
		break;
	}
	if (m->load && !m->dbl)
		ej_st(b, AJ_R0, m->val);
	if (!m->load) {   // (the line's write count: r10 = c->lgw)
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R1, 0, AJ_R0, 1, 12);           // (E132XS_LINE: (a >> 12 ^ a >> 22) & 0x3ffff)
		aj_dpr(b, AJ_AL, AJ_EOR, 0, AJ_R1, AJ_R1, AJ_R0, 1, 22);
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R1, 0, AJ_R1, 0, 14);
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R1, 0, AJ_R1, 1, 14);
		aj_ldr_rs(b, AJ_R2, AJ_R10, AJ_R1, 2);
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R2, AJ_R2, 1);
		aj_put(b, 0xe7800100u | (uint32_t)AJ_R10 << 16 | (uint32_t)AJ_R2 << 12 | (uint32_t)AJ_R1);   // str r2, [r10, r1, lsl #2]
	}
	if (m->post) {
		ej_dpk(b, AJ_ADD, 0, AJ_R8, AJ_R8, m->post);
		ej_st(b, AJ_R8, m->ptr);
	}
	const unsigned join = aj_bcc(b, AJ_AL);
	for (unsigned i = 0; i < ns; i++)
		aj_patch(b, slow[i], b->n);
	ej_step_(b, in, acc, plen, 1, need, 1, ex, nex);
	aj_patch(b, join, b->n);
}

// a conditional branch (not one with a loop after it in the run loop) at the block's end: PC, M, the cycles, SR's ILC
static void ej_chain(aj_buf *b, unsigned *ex, unsigned *nex);
static void ej_branch(aj_buf *b, const ej_ins *in, unsigned acc, unsigned *ex, unsigned *nex)
{
	const uint32_t op = in->op, hi = op >> 8;
	static const uint32_t masks[6] = { V_MASK, Z_MASK, C_MASK, C_MASK | Z_MASK, N_MASK, N_MASK | Z_MASK };
	const uint32_t mask = hi == 0xfc ? 0 : masks[(hi & 0x0f) >> 1];   // (BR: always)
	const int set = !(hi & 1);
	uint32_t off;
	if (op & 0x80)
		off = (op & 0x7f) << 16 | (in->w1 & 0xfffe) | ((in->w1 & 1) ? 0xff800000u : 0);
	else
		off = (op & 0x7e) | ((op & 1) ? 0xffffff80u : 0);
	const uint32_t next = in->a + 2 * in->len;
	unsigned nt = 0;
	if (mask) {
		ej_dpk(b, AJ_TST, 1, 0, AJ_R11, mask);
		nt = aj_bcc(b, set ? AJ_EQ : AJ_NE);
	}
	ej_settle(b, acc + 2, 0);
	aj_mov32(b, AJ_R1, next + off);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
	ej_dpk(b, AJ_BIC, 0, AJ_R11, AJ_R11, 0x00180000u | M_MASK);
	aj_dpi(b, AJ_AL, AJ_ORR, 0, AJ_R11, AJ_R11, (uint32_t)in->len << ILC_SHIFT | P_MASK);
		aj_mov32(b, AJ_R1, op);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(op));
	aj_mov32(b, AJ_R1, in->len << ILC_SHIFT);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
	ej_chain(b, ex, nex);
	if (mask) {
		aj_patch(b, nt, b->n);
		ej_settle(b, acc + 1, in->len);
		aj_mov32(b, AJ_R1, next);
		aj_str(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
		aj_mov32(b, AJ_R1, op);
		aj_str(b, AJ_R1, AJ_R4, EJ_OFS(op));
		aj_mov32(b, AJ_R1, in->len << ILC_SHIFT);
		aj_str(b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
		ej_chain(b, ex, nex);
	}
}
// MOV Ld, Gs (s 0: the pc after it, 2-15): its own code when H is clear (tested here unless known), else the
// interpreter's step (the high globals); the slow path as ej_mem's
static int ej_movlg_ok(const ej_ins *in)
{
	const uint32_t s = in->op & 15;
	return (in->op >> 8) == 0x26 && (s == 0 || s >= 2);
}
static void ej_movlg(aj_buf *b, const ej_ins *in, uint32_t fp, unsigned acc, unsigned plen, unsigned need, unsigned *ex,
                     unsigned *nex)
{
	const uint32_t d = (in->op >> 4) & 15, s = in->op & 15;
	unsigned slow = 0;
	const int test = !s_ej_hclr;
	if (test) {
		aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R11, H_MASK);
		slow = aj_bcc(b, AJ_NE);
	}
	if (s == 0)
		aj_mov32(b, AJ_R0, in->a + 2);
	else
		aj_ldr(b, AJ_R0, AJ_R4, EJ_OFS(g[0]) + (int)(4 * s));
	ej_st(b, AJ_R0, ej_reg(0, d, fp));
	aj_dpr(b, AJ_AL, AJ_MOV, 1, AJ_R0, 0, AJ_R0, 0, 0);
	s_ej_hclr = 1;   // (H known clear here: it was, or ej_flags clears it... it was: tested)
	ej_flags(b, EJF_ZN, Z_MASK | N_MASK);
	if (!test)
		return;
	const unsigned join = aj_bcc(b, AJ_AL);
	aj_patch(b, slow, b->n);
	ej_step_(b, in, acc, plen, 1, need, 1, ex, nex);
	aj_patch(b, join, b->n);
}

// leave for the run loop at target (the state stored), or go on in its block: linked (the run loop links the slot when
// this exit is taken unlinked), its words not written since they were last found the same, its first native
// instructions' cycles left. (The interrupt test: nothing since the last one, no native instruction changes it; T, H,
// FP: the same)
static void ej_chain(aj_buf *b, unsigned *ex, unsigned *nex)
{
	if (s_ej_nslots >= EJ_SLOTS) {
		aj_ct_exit(b, AJ_AL, ex, nex);
		return;
	}
	if (s_ej_gen)   // (a generic block's exit: linked to generic blocks only, valid when FP & 63 is)
		s_ej_sgen[s_ej_nslots >> 3] |= (uint8_t)(1u << (s_ej_nslots & 7));
	else
		s_ej_sgen[s_ej_nslots >> 3] &= (uint8_t)~(1u << (s_ej_nslots & 7));
	ej_blk **const slot = &s_ej_slots[s_ej_nslots++];
	*slot = NULL;
	aj_mov32(b, AJ_R12, (uint32_t)(uintptr_t)slot);
	aj_ldr(b, AJ_R0, AJ_R12, 0);
	aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R0, 0);
	const unsigned link = aj_bcc(b, AJ_EQ);
	aj_ldr(b, AJ_R1, AJ_R0, (int)offsetof(ej_blk, pgen));
	aj_ldr(b, AJ_R1, AJ_R1, 0);
	aj_ldr(b, AJ_R2, AJ_R0, (int)offsetof(ej_blk, gen));
	aj_cmp(b, AJ_R1, AJ_R2);
	aj_ct_exit(b, AJ_NE, ex, nex);
	aj_ldr(b, AJ_R1, AJ_R0, (int)offsetof(ej_blk, lgen));
	aj_ldr(b, AJ_R1, AJ_R1, 0);
	aj_ldr(b, AJ_R2, AJ_R0, (int)offsetof(ej_blk, lg));
	aj_cmp(b, AJ_R1, AJ_R2);
	aj_ct_exit(b, AJ_NE, ex, nex);
	aj_ldr(b, AJ_R1, AJ_R4, EJ_OFS(icount));
	aj_ldr(b, AJ_R2, AJ_R0, (int)offsetof(ej_blk, need));
	aj_ldr(b, AJ_R3, AJ_R4, EJ_OFS(clck_scale));
	aj_put(b, 0xe1510312u);   // cmp r1, r2, lsl r3
	aj_ct_exit(b, AJ_LE, ex, nex);
	if (s_ej_gen) {
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R1, 0, AJ_R11, 1, 25);
		aj_dpi(b, AJ_AL, AJ_AND, 0, AJ_R1, AJ_R1, 0x3f);
		aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R1, EJ_GENMAX);
		aj_ct_exit(b, 8 /* HI */, ex, nex);
	}
	aj_ldr(b, 15, AJ_R0, (int)offsetof(ej_blk, body));   // (ldr pc: its code)
	aj_patch(b, link, b->n);
	aj_mov32(b, AJ_R1, (uint32_t)(uintptr_t)&s_ej_link);
	aj_str(b, AJ_R12, AJ_R1, 0);
	aj_ct_exit(b, AJ_AL, ex, nex);
}

// XM Rd, Rs, lim (an index scaled, range tested): here unless the test fails (the interpreter's step raises it)
static int ej_xm_ok(const ej_ins *in, uint32_t fp)
{
	const uint32_t hi = in->op >> 8, d = (in->op >> 4) & 15, s = in->op & 15;
	return hi >= 0x10 && hi <= 0x13 && ej_reg(!(hi & 2), d, fp) >= 0 && ej_reg(!(hi & 1), s, fp) >= 0;
}
static void ej_xm(aj_buf *b, const ej_ins *in, uint32_t fp, unsigned acc, unsigned plen, unsigned need, unsigned *ex,
                  unsigned *nex)
{
	const uint32_t hi = in->op >> 8, d = (in->op >> 4) & 15, s = in->op & 15;
	const uint32_t sub = (in->w1 & 0x7000) >> 12;
	uint32_t lim = in->w1 & 0xfff;
	if (in->w1 & 0x8000)
		lim = lim << 16 | in->w2;
	ej_ld(b, AJ_R0, ej_reg(!(hi & 1), s, fp));
	unsigned slow = 0;
	if (sub < 4) {
		aj_mov32(b, AJ_R12, lim);
		aj_cmp(b, AJ_R0, AJ_R12);
		slow = aj_bcc(b, 8 /* HI */);
	}
	if (sub & 3)
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R0, 0, (int)(sub & 3));
	ej_st(b, AJ_R0, ej_reg(!(hi & 2), d, fp));
	if (sub >= 4)
		return;
	const unsigned join = aj_bcc(b, AJ_AL);
	aj_patch(b, slow, b->n);
	ej_step_(b, in, acc, plen, 1, need, 1, ex, nex);
	aj_patch(b, join, b->n);
}

// a conditional branch inside a block: taken, the state as ej_branch's and the block leaves; not, it goes on (its
// cycle counted by the caller; its ILC left for the next settle: plen)
static void ej_branch_mid(aj_buf *b, const ej_ins *in, unsigned acc, unsigned *ex, unsigned *nex)
{
	const uint32_t op = in->op, hi = op >> 8;
	static const uint32_t masks[6] = { V_MASK, Z_MASK, C_MASK, C_MASK | Z_MASK, N_MASK, N_MASK | Z_MASK };
	const uint32_t mask = masks[(hi & 0x0f) >> 1];
	const int set = !(hi & 1);
	uint32_t off;
	if (op & 0x80)
		off = (op & 0x7f) << 16 | (in->w1 & 0xfffe) | ((in->w1 & 1) ? 0xff800000u : 0);
	else
		off = (op & 0x7e) | ((op & 1) ? 0xffffff80u : 0);
	const uint32_t next = in->a + 2 * in->len;
	ej_dpk(b, AJ_TST, 1, 0, AJ_R11, mask);
	const unsigned nt = aj_bcc(b, set ? AJ_EQ : AJ_NE);
	ej_settle(b, acc + 2, 0);
	aj_mov32(b, AJ_R1, next + off);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
	ej_dpk(b, AJ_BIC, 0, AJ_R11, AJ_R11, 0x00180000u | M_MASK);
	aj_dpi(b, AJ_AL, AJ_ORR, 0, AJ_R11, AJ_R11, (uint32_t)in->len << ILC_SHIFT | P_MASK);
		aj_mov32(b, AJ_R1, op);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(op));
	aj_mov32(b, AJ_R1, in->len << ILC_SHIFT);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
	ej_chain(b, ex, nex);
	aj_patch(b, nt, b->n);
}

// a delayed branch's target (decode_pcrel: the short form, or the long one with its second word; from past its words)
static uint32_t ej_db_target(const ej_ins *in)
{
	const uint32_t op = in->op;
	uint32_t off;
	if (op & 0x80)
		off = (op & 0x7f) << 16 | (in->w1 & 0xfffe) | ((in->w1 & 1) ? 0xff800000u : 0);
	else
		off = (op & 0x7e) | ((op & 1) ? 0xffffff80u : 0);
	return in->a + 2 * in->len + off;
}
// a delayed branch done here: DBcc (not DBR) whose delay slot is one of ej_native's (not MUL), when the run loop
// has no loop of its own after it (copy loops, the blend, the rectangles: e132xs.c's DBNE / DBN cases)
static int ej_db_ok(e132xs_t *c, const ej_ins *in, uint32_t fp)
{
	const uint32_t op = in->op, hi = op >> 8;
	if (hi < 0xe0 || hi > 0xeb || op == 0xe853)
		return 0;
	const uint32_t A = in->a, T = ej_db_target(in);
	if (hi == 0xe3 && !(op & 0x80)) {   // (the run loop's DBNE loops, short forms only: left to it)
		const uint32_t body = A - T;
		if (body <= 6 || body == 0x60 || (op == 0xe373 && body == 0xc))
			return 0;
		if ((pr16(c, T) >> 8) == 0x27 && (pr16(c, A + 2) >> 8) == 0x2b)
			return 0;   // (loop_rows' form)
	}
	ej_ins d;
	d.a = A + 2 * in->len;
	d.op = pr16(c, d.a);
	d.w1 = pr16(c, d.a + 2);
	d.w2 = pr16(c, d.a + 4);
	d.len = ej_len(d.op, d.w1);
	const uint32_t dh = d.op >> 8;
	if (!ej_native(NULL, &d, fp) || (dh >= 0xbc && dh <= 0xbf))
		return 0;
	return ((d.a & 0xffff) + 2 * d.len) <= 0x10000;
}
static void ej_db(aj_buf *b, const ej_ins *in, const ej_ins *d, uint32_t fp, unsigned acc, unsigned *ex, unsigned *nex)
{
	const uint32_t op = in->op, hi = op >> 8;
	static const uint32_t masks[6] = { V_MASK, Z_MASK, C_MASK, C_MASK | Z_MASK, N_MASK, N_MASK | Z_MASK };
	const uint32_t mask = masks[(hi & 0x0f) >> 1];
	const int set = !(hi & 1);
	const uint32_t target = ej_db_target(in);
	ej_dpk(b, AJ_TST, 1, 0, AJ_R11, mask);
	const unsigned nt = aj_bcc(b, set ? AJ_EQ : AJ_NE);
	// taken: the delay slot (its flags all kept), then the state the interpreter leaves at the target's head: PC,
	// delay_pc past the slot, delay_slot_taken, the interrupt block run out (its test at the target: nothing, as at
	// the last test), the cycles (DBcc 2 + the slot's)
	const uint32_t live = s_ej_live;
	const int hclr = s_ej_hclr;
	s_ej_live = 0xf;
	ej_native(b, d, fp);
	s_ej_live = live;
	s_ej_hclr = hclr;
	ej_settle(b, acc + 2 + d->cyc, d->len);
	aj_mov32(b, AJ_R1, target);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
	aj_mov32(b, AJ_R1, d->a + 2 * d->len);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(delay_pc));
	aj_mov32(b, AJ_R1, 1);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(delay_slot_taken));
	aj_mov32(b, AJ_R1, 0);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(intblock));
	aj_mov32(b, AJ_R1, d->op);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(op));
	aj_mov32(b, AJ_R1, d->len << ILC_SHIFT);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
	ej_chain(b, ex, nex);
	aj_patch(b, nt, b->n);   // (not taken: 1 cycle, the slot runs as the next instruction)
}

// CALL Ld, Rs, const at the block's end (op_call): the return pc and SR (its ILC this one's) into the new frame's
// first two locals, FP moved, FL 6, M cleared, PC = const + Rs (a static target with Rs = PC or SR: chained), the
// interrupt block of 2 run out at once (nothing to take: the last test's; the tests after go on as before)
static void ej_call(aj_buf *b, const ej_ins *in, uint32_t fp, unsigned acc, unsigned plen, unsigned *ex, unsigned *nex)
{
	const uint32_t op = in->op, sg = !(op & 0x100), s = op & 15, w1 = in->w1;
	uint32_t k;
	if (w1 & 0x8000)
		k = (w1 & 0x3fff) << 16 | in->w2 | ((w1 & 0x4000) ? 0xc0000000u : 0);
	else
		k = (w1 & 0x3fff) | ((w1 & 0x4000) ? 0xffffc000u : 0);
	const uint32_t next = in->a + 2 * in->len, d = ((op >> 4) & 15) ? (op >> 4) & 15 : 16;
	ej_settle(b, acc, plen);
	aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R11, AJ_R11, 0x00180000u);
	aj_dpi(b, AJ_AL, AJ_ORR, 0, AJ_R11, AJ_R11, (uint32_t)in->len << ILC_SHIFT);
	aj_mov32(b, AJ_R1, next);
	aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R11, S_MASK);
	aj_dpi(b, AJ_NE, AJ_ORR, 0, AJ_R1, AJ_R1, 1);
	ej_st(b, AJ_R1, ej_reg(0, d, fp));
	ej_st(b, AJ_R11, ej_reg(0, d + 1, fp));
	if (s_ej_gen) {   // (FP + d: the field at the top, its carry out dropped)
		ej_dpk(b, AJ_ADD, 0, AJ_R11, AJ_R11, d << 25);
		ej_dpk(b, AJ_BIC, 0, AJ_R11, AJ_R11, 0x01e00000u | M_MASK);
		ej_dpk(b, AJ_ORR, 0, AJ_R11, AJ_R11, 6u << 21 | P_MASK);
	} else {
		ej_dpk(b, AJ_BIC, 0, AJ_R11, AJ_R11, 0xfe000000u | 0x01e00000u | M_MASK);
		ej_dpk(b, AJ_ORR, 0, AJ_R11, AJ_R11, ((fp + d) & 0x7f) << 25 | 6u << 21 | P_MASK);
	}
		int fixed = 1;
	uint32_t target = 0;
	if (sg && s == 0)
		target = (k & ~1u) + next;   // (PC: past the CALL's words)
	else if (sg && s == SR_REGISTER)
		target = k & ~1u;
	else {
		fixed = 0;
		ej_ld(b, AJ_R1, sg ? (int)(4 * s) : ej_reg(0, s, fp));
		ej_dpk(b, AJ_ADD, 0, AJ_R1, AJ_R1, k & ~1u);
	}
	if (fixed)
		aj_mov32(b, AJ_R1, target);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
	aj_mov32(b, AJ_R1, 0);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(intblock));
	ej_settle(b, 1, 0);
	aj_mov32(b, AJ_R1, op);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(op));
	aj_mov32(b, AJ_R1, in->len << ILC_SHIFT);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
	if (fixed)
		ej_chain(b, ex, nex);
}
static int ej_call_ok(const ej_ins *in)
{
	const uint32_t hi = in->op >> 8, s = in->op & 15;
	return (hi == 0xee || hi == 0xef) && !(hi == 0xee && s >= 16);
}

// FRAME at the block's end (op_frame): FP down by its source field, FL its destination field, M cleared; when the
// register stack would overflow (registers written to the stack, maybe the frame error) the interpreter's step
static void ej_frame(aj_buf *b, const ej_ins *in, uint32_t fp, unsigned acc, unsigned plen, unsigned *ex, unsigned *nex)
{
	const uint32_t op = in->op, src = op & 15, dst = (op >> 4) & 15;
	const uint32_t realfp = (fp - src) & 0x7f, fl = ((dst - 1) & 0xf) + 1;
	// (difference = sext7(((SP & 0x1fc) >> 2) + 54 - (realfp + fl)): negative, its bit 6 set, means a spill)
	aj_ldr(b, AJ_R1, AJ_R4, EJ_OFS(g[SP_REGISTER]));
	aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R1, 0, AJ_R1, 1, 2);
	aj_dpi(b, AJ_AL, AJ_AND, 0, AJ_R1, AJ_R1, 0x7f);
	if (s_ej_gen) {   // (realfp from SR: 54 + src - fl - FP, its low 7 bits as the constant form's)
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJ_R1, (54u + src - fl) & 0x7f);
		aj_dpr(b, AJ_AL, AJ_SUB, 0, AJ_R1, AJ_R1, AJ_R11, 1, 25);
	} else
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJ_R1, (54u - realfp - fl) & 0x7f);
	aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R1, 0x40);
	const unsigned slow = aj_bcc(b, AJ_NE);
	ej_settle(b, acc + 1, 0);
	if (s_ej_gen) {   // (FP - src: the field at the top, its borrow dropped)
		if (src)
			ej_dpk(b, AJ_SUB, 0, AJ_R11, AJ_R11, src << 25);
		ej_dpk(b, AJ_BIC, 0, AJ_R11, AJ_R11, 0x01e00000u | 0x00180000u | M_MASK);
		ej_dpk(b, AJ_ORR, 0, AJ_R11, AJ_R11, dst << 21 | (uint32_t)in->len << ILC_SHIFT | P_MASK);
	} else {
		ej_dpk(b, AJ_BIC, 0, AJ_R11, AJ_R11, 0xfe000000u | 0x01e00000u | 0x00180000u | M_MASK);
		ej_dpk(b, AJ_ORR, 0, AJ_R11, AJ_R11, realfp << 25 | dst << 21 | (uint32_t)in->len << ILC_SHIFT | P_MASK);
	}
		aj_mov32(b, AJ_R1, in->a + 2 * in->len);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
	aj_mov32(b, AJ_R1, op);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(op));
	aj_mov32(b, AJ_R1, in->len << ILC_SHIFT);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
	aj_mov32(b, AJ_R1, 0);
	aj_str(b, AJ_R1, AJ_R4, EJ_OFS(delay_slot_taken));
	ej_chain(b, ex, nex);
	aj_patch(b, slow, b->n);
	ej_step(b, in, acc, plen, 0, 0, ex, nex);   // (then the block's end)
}

// a branch done here: Bcc but the ones the run loop follows with a loop of its own (0xf3 backwards, f855, f36b, f337)
static int ej_branch_ok(e132xs_t *c, const ej_ins *in)
{
	const uint32_t op = in->op, hi = op >> 8;
	if (hi == 0xfc)
		return op != 0xfc65 && op != 0xfc67;
	if (hi < 0xf0 || hi > 0xfb || (hi == 0xf8 && op == 0xf855))
		return 0;
	if (hi == 0xf3 && (op == 0xf337 || op == 0xf36b))
		return 0;
	if (hi == 0xf3 && !(op & 0x80) && (op & 1)) {   // (a BNE back: left to the run loop when loop_fast2 may take it)
		const uint32_t t = pr16(c, in->a + 2 + ((op & 0x7e) | 0xffffff80u)) >> 8;
		if (t == 0xd5 || t == 0x97 || t == 0xdf || t == 0xdd || t == 0x9f)
			return 0;
	}
	return 1;
}

// a pc where no block can be made, remembered (a block without code: the interpreter's steps there)
static ej_blk *ej_none(uint32_t pc, uint32_t fp, ej_blk *k)
{
	if (!k) {
		if (s_ej_npool >= EJ_BLOCKS)
			return NULL;
		k = &s_ej_pool[s_ej_npool++];
		const unsigned h = EJ_HASH(pc);
		k->next = s_ej_tab[h];
		s_ej_tab[h] = k;
	}
	k->pc = pc;
	k->fp = s_ej_gen ? EJ_FPANY : fp;
	k->code = NULL;
	s_ej_fails++;
	return k;
}

static ej_blk *ej_compile_(e132xs_t *c, uint32_t pc, uint32_t fp, ej_blk *k);
// a load at one of the driver's speedup pcs (e132xs_map_jitread: the handler sees the pc past the words read so far)
static int ej_jr_pc(const e132xs_t *c, const ej_ins *in, const ej_memop *m)
{
	if (!c->rdj || !m->load)
		return 0;
	for (int i = 0; i < c->jr_npc; i++)
		if (c->jr_pc[i] > in->a && c->jr_pc[i] <= in->a + 2 * in->len)
			return 1;
	return 0;
}
static ej_blk *ej_compile(e132xs_t *c, uint32_t pc, uint32_t fp, ej_blk *k)
{
	const unsigned m = rbx_prof_enter(EJ_PA_MAKE);
	ej_blk *r = ej_compile_(c, pc, fp, k);
	rbx_prof_leave(m);
	return r;
}
static ej_blk *ej_compile_(e132xs_t *c, uint32_t pc, uint32_t fp, ej_blk *k)
{
	s_ej_gen = k ? k->fp == EJ_FPANY : !s_ej_nogen && (fp & 63) <= EJ_GENMAX;   // (made again: as it was)
	const e132xs_page *p = &c->rd[pc >> E132XS_PAGE_SHIFT];
	if (!p->base || (pc & 1))
		return NULL;
	const uint32_t page_end = (pc | 0xfffu) + 1;   // (its 4 KB line's end: one write count; 0 at the top: no wrap)
	if ((!k && s_ej_npool >= EJ_BLOCKS) || s_ej_nwords + EJ_MAXB / 4 > EJ_WORDS) {
		ej_flush();   // (the pool full: everything again)
		k = NULL;
	}
	// the instructions
	ej_ins ins[EJ_MAXI];
	uint32_t a = pc;
	unsigned n = 0;
	int last = 0;
	while (n < EJ_MAXI) {
		if (page_end && a + 6 > page_end)
			break;   // (the words past the page: another page's)
		ej_ins *in = &ins[n];
		in->a = a;
		in->op = pr16(c, a);
		in->w1 = pr16(c, a + 2);
		in->w2 = pr16(c, a + 4);
		in->len = ej_len(in->op, in->w1);
		if (a + 2 * in->len - pc > EJ_MAXB - 8 || (pc & p->mask) + (a + 2 * in->len - pc) > p->mask + 1)
			break;   // (its words kept: within EJ_MAXB, inside the page's host block)
		ej_memop m;
		in->native = s_ej_nonative || last ? 0 : ej_native(NULL, in, fp) ? 1 : ej_memop_of(in, fp, &m) && !ej_jr_pc(c, in, &m) ? 2 :
		             ej_ends(in->op) == 1 && ej_branch_ok(c, in) ? 3 : ej_movlg_ok(in) ? 4 : ej_xm_ok(in, fp) ? 6 : ej_call_ok(in) ? 7 : (in->op >> 8) == 0xed ? 8 : 0;
		if (!in->native && !last && !s_ej_nonative && ej_db_ok(c, in, fp)) {   // (DBcc: taken, its slot and leave)
			in->native = 5;
			a += 2 * in->len;
			in->cyc = in->ncyc = 1;
			n++;
			continue;
		}
		if (in->native == 3 && (in->op >> 8) != 0xfc) {   // (Bcc: the block goes on when it is not taken)
			a += 2 * in->len;
			in->cyc = in->ncyc = 1;
			n++;
			continue;
		}
		in->cyc = in->ncyc = 1;
		if (in->native == 1 && (in->op >> 8) >= 0xbc && (in->op >> 8) <= 0xbf)
			in->cyc = 0, in->ncyc = 5;   // (MUL)
		else if (in->native == 2 && ej_memop_of(in, fp, &m) && m.dbl)
			in->cyc = in->ncyc = 2;      // (LDD / STD: an extra cycle)
		a += 2 * in->len;
		n++;
		if (last)
			break;   // (the delay slot done)
		const int e = ej_ends(in->op);
		if (e == 1)
			break;
		if (e == 2)
			last = 1;
	}
	if (!n)
		return ej_none(pc, fp, k);
	aj_buf b = { s_ej_buf, 0, EJ_BUFW, 0 };
	unsigned ex[AJ_CT_MAXEXIT], nex = 0;
	aj_push_r4_r11_lr(&b);
	aj_mov32(&b, AJ_R4, (uint32_t)(uintptr_t)c);
	aj_mov32(&b, AJ_R5, (uint32_t)(uintptr_t)s_ej_ft);
	aj_ldr(&b, AJ_R6, AJ_R4, c->rdj ? EJ_OFS(rdj) : EJ_OFS(rd));   // (the loads' table: e132xs_map_jitread)
	aj_ldr(&b, AJ_R7, AJ_R4, EJ_OFS(wr));
	aj_ldr(&b, AJ_R10, AJ_R4, EJ_OFS(lgw));
	ej_sr_get(&b);   // (a chained block keeps r11: its body after this)
	const unsigned body = b.n;
	ej_rl(&b);
	uint32_t live[EJ_MAXI];   // (the flags read after each instruction before they are written again)
	{
		uint32_t l = 0xf;   // (the block's end)
		for (int i = (int)n - 1; i >= 0; i--) {
			live[i] = l;
			if (!ins[i].native || ins[i].native == 3 || ins[i].native >= 5)
				l = 0xf;   // (an interpreter's step reads anything; a branch leaves when taken)
			else
				l = (l & ~ej_fw(&ins[i])) & 0xf;
		}
	}
	s_ej_hclr = 0;
	unsigned acc = 0;   // (cycles of the native instructions since the last settle)
	for (unsigned i = 0; i < n; i++) {
		const ej_ins *in = &ins[i];
		const unsigned plen = i && ins[i - 1].native ? ins[i - 1].len : 0;
		unsigned need = 0;   // (the native instructions after this one in its run: their cycles)
		for (unsigned j = i + 1; j < n && ins[j].native; j++)
			need += ins[j].ncyc;
		s_ej_live = live[i];
		switch (in->native) {
		case 1:
			ej_native(&b, in, fp);
			acc += in->cyc;
			continue;
		case 2: {
			ej_memop m;
			ej_memop_of(in, fp, &m);
			ej_mem(&b, in, &m, acc, plen, need, ex, &nex);
			acc += in->cyc;
			continue;
		}
		case 4:
			ej_movlg(&b, in, fp, acc, plen, need, ex, &nex);
			acc += in->cyc;
			continue;
		case 8:   // (FRAME: the block's end)
			ej_frame(&b, in, fp, acc, plen, ex, &nex);
			acc = 0;
			continue;
		case 7:   // (CALL: the block's end)
			ej_call(&b, in, fp, acc, plen, ex, &nex);
			acc = 0;
			continue;
		case 6:
			ej_xm(&b, in, fp, acc, plen, need, ex, &nex);
			acc += in->cyc;
			continue;
		case 5: {
			ej_ins d;   // (its delay slot)
			d.a = in->a + 2 * in->len;
			d.op = pr16(c, d.a);
			d.w1 = pr16(c, d.a + 2);
			d.w2 = pr16(c, d.a + 4);
			d.len = ej_len(d.op, d.w1);
			d.native = 1;
			d.cyc = d.ncyc = 1;
			ej_db(&b, in, &d, fp, acc, ex, &nex);
			acc += in->cyc;
			continue;
		}
		case 3:
			if (i + 1 < n) {   // (inside the block: taken, it leaves)
				ej_branch_mid(&b, in, acc, ex, &nex);
				acc += in->cyc;
				continue;
			}
			ej_branch(&b, in, acc, ex, &nex);
			acc = 0;
			continue;
		}
		ej_step(&b, in, acc, plen, i + 1 < n, need, ex, &nex);
		s_ej_hclr = 0;
		acc = 0;
	}
	if (ins[n - 1].native && ins[n - 1].native != 3 && ins[n - 1].native != 7 && ins[n - 1].native != 8) {   // (the end after a native one)
		const ej_ins *in = &ins[n - 1];
		ej_settle(&b, acc, in->len);
		aj_mov32(&b, AJ_R1, in->a + 2 * in->len);
		aj_str(&b, AJ_R1, AJ_R4, EJ_OFS(g[0]));
		aj_mov32(&b, AJ_R1, in->op);
		aj_str(&b, AJ_R1, AJ_R4, EJ_OFS(op));
		aj_mov32(&b, AJ_R1, in->len << ILC_SHIFT);
		aj_str(&b, AJ_R1, AJ_R4, EJ_OFS(instruction_length));
		ej_chain(&b, ex, &nex);
	}
	{   // (the end: SR back, then the pop; every exit comes here)
		const unsigned end = b.n;
		ej_sr_put(&b);
		aj_pop_r4_r11_pc(&b);
		for (unsigned i = 0; i < nex; i++)
			aj_patch(&b, ex[i], end);
	}
	void *code = aj_code_put(&s_ejc, &b);
	if (!code) {
		if (b.fail)
			return ej_none(pc, fp, k);
		ej_flush();   // (the region full: everything again)
		k = NULL;
		if (!(code = aj_code_put(&s_ejc, &b)))
			return NULL;
	}
	if (!k) {
		k = &s_ej_pool[s_ej_npool++];
		const unsigned h = EJ_HASH(pc);
		k->next = s_ej_tab[h];
		s_ej_tab[h] = k;
		s_ej_made++;
	} else
		s_ej_remade++;
	k->pc = pc;
	k->fp = s_ej_gen ? EJ_FPANY : fp;
	k->base = p->base;
	k->ofs = (pc & p->mask) & ~3u;
	k->nb = (uint16_t)((((a - 1) & p->mask) | 3) + 1 - k->ofs);
	k->n = (uint16_t)n;
	k->need = 0;
	k->nnat = 0;
	for (unsigned j = 0; j < n; j++)
		k->nnat += (uint16_t)(ins[j].native != 0);
	k->nh = 0;
	for (unsigned j = 0; j < n; j++)
		if (!ins[j].native) {
			if (s_ej_hpa)
				s_ej_hpa[(size_t)(k - s_ej_pool) * EJ_MAXI + k->nh] = ins[j].a;
			k->hop[k->nh++] = (uint8_t)(ins[j].op >> 8);
		}
	for (unsigned j = 0; j < n && ins[j].native; j++)
		k->need += ins[j].ncyc;
	k->words = s_ej_words + s_ej_nwords;
	s_ej_nwords += k->nb / 4u;
	memcpy(k->words, p->base + k->ofs, k->nb);
	k->code = (void (*)(void))code;
	k->body = (const uint32_t *)code + body;
	k->pgen = &c->pgw[pc >> E132XS_PAGE_SHIFT];
	k->gen = *k->pgen;
	k->lgen = &c->lgw[E132XS_LINE(pc)];
	k->lg = *k->lgen;
	return k;
}

static void ej_peek(void)
{
	if (s_ej_c && s_ej_c->rd && getenv("E1_PEEK")) {   // (E1_PEEK=addr,halfwords: the code there, at the end)
		unsigned pa = 0, pn = 0;
		sscanf(getenv("E1_PEEK"), "%x,%x", &pa, &pn);
		for (unsigned i = 0; i < pn; i += 8) {
			char line[128];
			int o = 0;
			for (unsigned j = i; j < pn && j < i + 8; j++)
				o += snprintf(line + o, sizeof(line) - (size_t)o, " %04x", (unsigned)pr16(s_ej_c, pa + 2 * j));
			rbx_log("e1 peek %08x:%s", pa + 2 * i, line);
		}
	}
}
static void ej_exit(void)
{
	ej_peek();
	free(s_ej_pool);
	free(s_ej_tab);
	free(s_ej_buf);
	free(s_ej_words);
	s_ej_words = NULL;
	if (s_ej_c)
		s_ej_c->pgw = s_ej_c->lgw = NULL;
	free(s_ej_pgw);
	s_ej_pgw = NULL;
	free(s_ej_lgw);
	s_ej_lgw = NULL;
	free(s_ej_slots);
	s_ej_slots = NULL;
	free(s_ej_sgen);
	s_ej_sgen = NULL;
	s_ej_pool = NULL;
	s_ej_tab = NULL;
	s_ej_buf = NULL;
	s_ej_c = NULL;
	s_ej_npool = 0;
	s_ej_on = -1;
}

// a block at PC run (1), or none (0: the interpreter's step). Called by the run loop when its interrupt test found
// nothing to do and cycles are left
static int ej_run_(e132xs_t *c);
static int ej_run(e132xs_t *c)
{
	const unsigned m = rbx_prof_enter(EJ_PA_ENTRY);
	const int r = ej_run_(c);
	rbx_prof_leave(m);
	return r;
}
static int ej_run_(e132xs_t *c)
{
	const uint32_t pc = PC, fp = GET_FP;
	if (UNLIKELY(SR & T_MASK)) {
		s_ej_why0[2]++;
		return 0;
	}
	const unsigned h = EJ_HASH(pc);
	ej_blk *k = s_ej_tab[h];
	while (k && (k->pc != pc || !EJ_FITS(k, fp)))
		k = k->next;
	const e132xs_page *p = &c->rd[pc >> E132XS_PAGE_SHIFT];
	if (!k) {
		if (!(k = ej_compile(c, pc, fp, NULL))) {
			s_ej_why0[0]++;
			return 0;
		}
	} else if (!k->code) {
		s_ej_why0[0]++;
		return 0;
	} else if (k->base != p->base || ((*k->pgen != k->gen || *k->lgen != k->lg) && memcmp(k->words, p->base + k->ofs, k->nb))) {
		if (!(k = ej_compile(c, pc, fp, k)))   // (the code changed there: made again in place)
			return 0;
	}
	if (!k->code) {
		s_ej_why0[0]++;
		return 0;
	}
	if (c->icount <= (int32_t)(k->need << c->clck_scale)) {
		s_ej_why0[1]++;
		return 0;
	}   // (the run loop's test would stop inside its first instructions: the interpreter's steps)
	k->gen = *k->pgen;   // (its words the same)
	k->lg = *k->lgen;
	s_ej_runs++;
	if (s_ej_stat) {
		s_ej_ins += k->n;
		s_ej_nat += k->nnat;
		for (unsigned j = 0; j < k->nh; j++) {
			s_ej_hop[k->hop[j]]++;
			if (s_ej_hpa) {
				const uint32_t ha = s_ej_hpa[(size_t)(k - s_ej_pool) * EJ_MAXI + j];
				ej_pa_count(ha, pr16(c, ha), 0);
			}
		}
	}
	rbx_prof_set(EJ_PA_BLOCK);
	s_ej_link = NULL;
	k->code();
	ej_blk **const slot = s_ej_link;
	if (slot) {   // (an exit not linked yet: to the block at the pc it left at, when there is one)
		const uint32_t npc = PC, nfp = GET_FP;
		const unsigned h2 = EJ_HASH(npc);
		ej_blk *t = s_ej_tab[h2];
		while (t && (t->pc != npc || !EJ_FITS(t, nfp)))
			t = t->next;
		if (t && t->code && (t->fp == EJ_FPANY || !(s_ej_sgen[(slot - s_ej_slots) >> 3] >> ((slot - s_ej_slots) & 7) & 1))) {
			*slot = t;
			s_ej_chains++;
		}
	}
	return 1;
}
#endif
