/*  ADSP-2100 family JIT, first stage (issue #26: Midway DCS in Ultimate Mortal Kombat 3): call-threaded blocks
    (cpu/armjit.h) of the predecoded handlers (pd_select), included by adsp2100.c. ARM hosts with executable memory
    from the frontend; elsewhere, without it, or RBX_ADSP_NOAJ=1: the predecoded interpreter (execute_pd).
    This file is part of ReBOX. GPL-2.0-or-later.

    A block is the program words from a pc to its page's end (at most AJ_MAXI), each one compiled as the interpreter's
    step: ppc = pc, pc = pc + 1, the handler with its opcode, icount - 1. It leaves when the handler moved the pc
    elsewhere (a jump, a call, a return, an interrupt taken), when the cycles ran out, when the program changed (a
    write into program memory by an instruction, s_aj_gen), or at the loop's end (A.m_loop, read at each instruction:
    the interpreter's step does the loop there). Its words are kept with it: used again only while the program memory
    still holds them (checked when s_aj_gen moved since). The handlers are the interpreter's: the same results.
    Queued (adsp_jit_set_queued: the ADSP on a worker thread, which cannot write code on the Vita: its VM domain does
    not open there): a pc without a block is stepped by the interpreter and queued; the host's thread compiles the
    queue (adsp_jit_service). A full code region is flushed in two steps: the host marks it (s_aj_full), the worker
    drops its table between blocks and says so (s_aj_ack), then the host starts the region and the pool again. */

#if defined(__arm__)
#define AJ_MAXI 16
#define AJ_CODE_BYTES (6u << 20)
#define AJ_BLOCKS 4096
typedef struct {
	void (*code)(void);
	uint32_t gen;
	uint32_t body;   // (the code after the prologue: a block chained to this one branches there)
	uint16_t pc, n;
	uint32_t ops[AJ_MAXI];
} aj_blk;
static aj_code s_ajc;
static aj_blk *s_aj_pool;      // (calloc: AJ_BLOCKS blocks)
static aj_blk **s_aj_tab;      // per pc (0x4000), NULL: none
static unsigned s_aj_npool;
static int s_aj_on = -1;       // (-1: not set up yet; 0: off)
static uint64_t s_aj_runs, s_aj_steps, s_aj_made, s_aj_flushes;
static int s_aj_stat = -1;
static int s_aj_queued;                 // (the worker queues, the host compiles)
static volatile int s_aj_full, s_aj_ack;   // (queued: the region or the pool full; the worker dropped its table)
#define AJ_QN 256
static uint16_t s_aj_q[AJ_QN];
static unsigned s_aj_qh, s_aj_qt;       // (the host's / the worker's: atomics)
static uint8_t s_aj_qd[0x4000 / 8];     // (pcs queued and not compiled yet)

static void aj_flush(void)
{
	if (s_aj_tab)
		memset(s_aj_tab, 0, 0x4000 * sizeof(*s_aj_tab));
	memset(s_aj_code, 0, sizeof(s_aj_code));
	s_aj_npool = 0;
	s_ajc.used = 0;
	s_aj_flushes++;
}
static void aj_stat_print(void)
{
	rbx_log("adsp jit: gen %u, %llu block runs, %llu interpreter steps, %llu blocks made, %llu flushes", (unsigned)s_aj_gen,
	        (unsigned long long)s_aj_runs, (unsigned long long)s_aj_steps, (unsigned long long)s_aj_made,
	        (unsigned long long)s_aj_flushes);
}
static void aj_setup(void)
{
	s_aj_on = 0;
	// (on: the second stage, the block's registers kept and the data moves, loads, modifies and register moves in ARM:
	// umk3 on the Vita 60 fps windows 72/82, underruns 48, the predecoded interpreter 68/82, 70; the first stage, calls
	// only, was slower: 51/82. Off: AJ_DEFAULT 0 or RBX_ADSP_NOAJ=1)
#ifndef AJ_DEFAULT
#define AJ_DEFAULT 1
#endif
	if (!(AJ_DEFAULT || getenv("RBX_ADSP_AJ")) || getenv("RBX_ADSP_NOAJ") || !s_pd)
		return;
	if (!aj_code_init(&s_ajc, AJ_CODE_BYTES))
		return;
	if (!s_aj_pool)
		s_aj_pool = (aj_blk *)calloc(AJ_BLOCKS, sizeof(aj_blk));
	if (!s_aj_tab)
		s_aj_tab = (aj_blk **)calloc(0x4000, sizeof(aj_blk *));
	if (!s_aj_pool || !s_aj_tab)
		return;
	if (s_aj_stat < 0) {
		s_aj_stat = getenv("RBX_ADSP_AJSTAT") != NULL;
		if (s_aj_stat)
			atexit(aj_stat_print);
	}
	aj_flush();
	s_aj_flushes = 0;
	s_aj_on = 1;
}
static void aj_exit(void)
{
	free(s_aj_pool);
	free(s_aj_tab);
	s_aj_pool = NULL;
	s_aj_tab = NULL;
	s_aj_on = -1;
}

static int aj_valid(aj_blk *k)
{
	const uint32_t *src = s_pd_src[(k->pc >> 10) & 15];
	for (unsigned i = 0; i < k->n; i++)
		if (src[(k->pc + i) & 0x3ff] != k->ops[i])
			return 0;
	k->gen = s_aj_gen;
	return 1;
}

// the interpreter's step at the loop's end (pd_step's loop part, the handler of op), for the blocks
static void aj_loop_step(uint32_t op)
{
	const uint32_t pc = A.m_pc;
	A.m_ppc = pc;
	const uint32_t lc = A.m_loop_condition;
	int keep;
	if (lc != 14)
		keep = T.m_condition_table[(lc << 8) | A.m_astat];
	else if ((int32_t)--A.m_cntr > 0)
		keep = 1;
	else {
		cntr_stack_pop();
		keep = 0;
	}
	if (keep)
		A.m_pc = pc_stack_top();
	else {
		loop_stack_pop();
		pc_stack_pop_val();
		A.m_pc++;
	}
	pd_select(op)(op);
}
// an unconditional jump, call or return (condition 15: always): the block ends after it (only shorter blocks)
static int aj_ends(uint32_t op)
{
	const uint32_t hi = op >> 16;
	return (hi == 0x0a || hi == 0x0b || (hi >= 0x18 && hi <= 0x1f)) && (op & 0xf) == 15;
}

// ---- second stage: the block's registers kept, the data moves in ARM ----
/*  r4 = &A, r5 = &s_aj_gen, r6 = its value at the entry, r7 = A.m_loop, r8 = A.m_icount (both kept in registers,
    stored when the block leaves or calls a handler), r9 = s_dpage. A.m_pc / A.m_ppc are stored only when the block
    leaves or calls a handler (native instructions do not read them). The data moves without a computation
    (dreg = DM(I, M) / DM(I, M) = dreg by DAG1 or DAG2: classes 0x60 / 0x68 / 0x70 / 0x78 with the MAC no-op) are
    written in ARM as data_read_dag1 / data_write_dag1 / ..._dag2 and write_reg0_pd do them; at run time a bit-reverse
    (DAG1), a page that is not plain memory goes to the handler's call instead (out of line). The rest: the handler's
    call as the first stage. */
#define AJR_A 4
#define AJR_GEN 5
#define AJR_GEN0 6
#define AJR_LOOP 7
#define AJR_CNT 8
#define AJR_PAGES 9
#define AOFF(f) ((int)offsetof(__typeof__(A), f))
enum { AJS_SLOW, AJS_LOOP, AJS_LEAVE };
typedef struct { uint8_t kind; uint32_t pc, op; unsigned from, back; } aj_stub;

// the loop ends (bit per pc): the end addresses of the DO instructions in program memory, read again when s_aj_gen
// moved. Only these get the loop's step in the block; at another pc that is the loop's end (a DO written as data
// later) the block leaves and the run loop steps it
static uint32_t s_aj_loopend[0x4000 / 32];
static uint32_t s_aj_loop_gen;
static void aj_scan_loops(void)
{
	if (s_aj_loop_gen == s_aj_gen)
		return;
	s_aj_loop_gen = s_aj_gen;
	memset(s_aj_loopend, 0, sizeof(s_aj_loopend));
	for (int pg = 0; pg < 16; pg++) {
		const uint32_t *w = s_pd_src[pg];
		if (w == s_pd_nomem)
			continue;
		for (int i = 0; i < 0x400; i++)
			if ((w[i] >> 18) == 0x05) {   // (0x14-0x17: DO until, the end at bits 4-17)
				const uint32_t e = BIT(w[i], 4, 14);
				s_aj_loopend[e >> 5] |= 1u << (e & 31);
			}
	}
}
static int aj_is_loopend(uint32_t pc) { return s_aj_loopend[(pc >> 5) & 0x1ff] >> (pc & 31) & 1; }
// the other native instructions (no run-time check): 5 load data register immediate (0x40-0x4f), 6 modify address
// register (0x09), 7 internal data move between two plain data registers (0x0d, group 0), 8 saturate MR (0x05)
static int aj_simple_kind(uint32_t op)
{
	const unsigned hi = op >> 16;
	if (hi >= 0x40 && hi <= 0x4f)
		return 5;
	if (hi == 0x09)
		return 6;
	if (hi == 0x0d && BIT(op, 8, 4) == 0)
		return 7;
	if (op == 0x050000)
		return 8;
	if (op == 0)
		return 9;   // (NOP)
	if ((op >> 16) == 0x0f && !BIT(op, 15) && BIT(op, 11, 4) < 8)
		return 10;   // (LSHIFT / ASHIFT by an immediate, HI / LO, OR: shift_op_imm's cases 0-7)
	return 0;
}
// I's post-modify (r0 = i), as data_read_dag*: i = (i + M) & 0x3fff, then into [base, base + l)
static void aj_dag_modify(aj_buf *b, int ireg, int mreg)
{
	aj_ldr(b, AJ_R1, AJR_A, AOFF(m_m) + 4 * mreg);
	aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R0, AJ_R0, AJ_R1, 0, 0);
	aj_ubfx(b, AJ_R0, AJ_R0, 0, 14);
	aj_ldr(b, AJ_R1, AJR_A, AOFF(m_base) + 4 * ireg);
	aj_ldr(b, AJ_R2, AJR_A, AOFF(m_l) + 4 * ireg);
	aj_dpr(b, AJ_AL, AJ_CMP, 1, 0, AJ_R0, AJ_R1, 0, 0);
	aj_dpr(b, 3 /* lo */, AJ_ADD, 0, AJ_R0, AJ_R0, AJ_R2, 0, 0);
	aj_dpr(b, 2 /* hs */, AJ_ADD, 0, AJ_R3, AJ_R1, AJ_R2, 0, 0);
	aj_dpr(b, 2 /* hs */, AJ_CMP, 1, 0, AJ_R0, AJ_R3, 0, 0);
	aj_dpr(b, 2 /* hs */, AJ_SUB, 0, AJ_R0, AJ_R0, AJ_R2, 0, 0);
	aj_str(b, AJ_R0, AJR_A, AOFF(m_i) + 4 * ireg);
}

// the leave of the block: A.m_icount stored (A.m_pc / m_ppc as they are)
static void aj2_leave(aj_buf *b)
{
	aj_str(b, AJR_CNT, AJR_A, AOFF(m_icount));
	aj_pop_r4_r11_pc(b);
}
static unsigned s_aj_prologue;   // (words of the last block's prologue)
// the chain (r1 = the pc to go on at; A.m_ppc stored, the count > 0): to that block's body when it is there and
// current, else the block leaves with A.m_pc = r1 (the run loop does the rest: a loop end, a flush, a check)
static void aj2_chain(aj_buf *b)
{
	unsigned out[5], nout = 0;
	aj_dpr(b, AJ_AL, AJ_CMP, 1, 0, AJ_R1, AJR_LOOP, 0, 0);
	out[nout++] = aj_bcc(b, AJ_EQ);
	aj_mov32(b, AJ_R2, (uint32_t)(uintptr_t)&s_aj_full);
	aj_ldr(b, AJ_R2, AJ_R2, 0);
	aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
	out[nout++] = aj_bcc(b, AJ_NE);
	aj_mov32(b, AJ_R2, (uint32_t)(uintptr_t)s_aj_tab);
	aj_ldr_rs(b, AJ_R2, AJ_R2, AJ_R1, 2);
	aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
	out[nout++] = aj_bcc(b, AJ_EQ);
	aj_ldr(b, AJ_R3, AJ_R2, (int)offsetof(aj_blk, gen));
	aj_ldr(b, AJ_R0, AJR_GEN, 0);
	aj_dpr(b, AJ_AL, AJ_CMP, 1, 0, AJ_R3, AJ_R0, 0, 0);
	out[nout++] = aj_bcc(b, AJ_NE);
	aj_ldr(b, AJ_R2, AJ_R2, (int)offsetof(aj_blk, body));
	aj_put(b, 0xe12fff12u);   // bx r2
	for (unsigned i = 0; i < nout; i++)
		aj_patch(b, out[i], b->n);
	aj_str(b, AJ_R1, AJR_A, AOFF(m_pc));
	aj2_leave(b);
}
// A.m_pc / m_ppc stored for a native instruction done at pc, then the leave
static void aj2_leave_after(aj_buf *b, uint32_t pc)
{
	aj_mov32(b, AJ_R1, pc);
	aj_str(b, AJ_R1, AJR_A, AOFF(m_ppc));
	aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJ_R1, 1);
	aj_str(b, AJ_R1, AJR_A, AOFF(m_pc));
	aj2_leave(b);
}
// after a handler's call (A.m_pc / m_icount / m_loop as the handler left them, the count not lowered yet): the count
// lowered, the leaves; then on at the next instruction
static void aj2_after_call(aj_buf *b, uint32_t pc, unsigned *leave, unsigned *nleave)
{
	aj_ldr(b, AJR_CNT, AJR_A, AOFF(m_icount));
	aj_ldr(b, AJR_LOOP, AJR_A, AOFF(m_loop));
	aj_subs_imm8(b, AJR_CNT, AJR_CNT, 1);
	leave[(*nleave)++] = aj_bcc(b, AJ_LE);
	aj_ldr(b, AJ_R1, AJR_GEN, 0);
	aj_dpr(b, AJ_AL, AJ_CMP, 1, 0, AJ_R1, AJR_GEN0, 0, 0);
	leave[(*nleave)++] = aj_bcc(b, AJ_NE);
	aj_ldr(b, AJ_R1, AJR_A, AOFF(m_pc));
	aj_mov32(b, AJ_R2, pc + 1);
	aj_dpr(b, AJ_AL, AJ_CMP, 1, 0, AJ_R1, AJ_R2, 0, 0);
	{	// (moved elsewhere: on to that block, r1 = the pc; ppc stored before the call)
		const unsigned same = aj_bcc(b, AJ_EQ);
		aj2_chain(b);
		aj_patch(b, same, b->n);
	}
}
// (RBX_ADSP_AJCALLS=1, the harness: the handler calls counted by the opcode's top byte, printed at the exit)
static uint32_t s_aj_calls[0x400];
static int s_aj_count_calls = -1;
static void aj_calls_print(void)
{
	for (int i = 0; i < 0x400; i++)
		if (s_aj_calls[i] > 100000)
			rbx_log("adsp jit calls: %03x %u", i, s_aj_calls[i]);
}
// the handler's call of op at pc (the interpreter's step but the count)
static void aj2_call(aj_buf *b, uint32_t pc, uint32_t op, unsigned *leave, unsigned *nleave)
{
	if (s_aj_count_calls < 0) {
		s_aj_count_calls = getenv("RBX_ADSP_AJCALLS") != NULL;
		if (s_aj_count_calls)
			atexit(aj_calls_print);
	}
	if (s_aj_count_calls) {
		const unsigned hi8 = op >> 16;
		const unsigned slot = hi8 == 0x0d ? 0x100 + (BIT(op, 8, 4) << 4) + BIT(op, 4, 4) : (hi8 & 0xe0) == 0x60 || (hi8 & 0xf0) == 0x20 ? 0x200 + ((hi8 & 0x1f) << 4) + BIT(op, 13, 4) : hi8;
		aj_mov32(b, AJ_R2, (uint32_t)(uintptr_t)&s_aj_calls[slot]);
		aj_ldr(b, AJ_R3, AJ_R2, 0);
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R3, AJ_R3, 1);
		aj_str(b, AJ_R3, AJ_R2, 0);
	}
	aj_mov32(b, AJ_R1, pc);
	aj_str(b, AJ_R1, AJR_A, AOFF(m_ppc));
	aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJ_R1, 1);
	aj_str(b, AJ_R1, AJR_A, AOFF(m_pc));
	aj_str(b, AJR_CNT, AJR_A, AOFF(m_icount));
	aj_mov32(b, AJ_R0, op);
	aj_call(b, (const void *)pd_select(op));
	aj2_after_call(b, pc, leave, nleave);
}

// ---- the ALU / MAC units in ARM (alu_op_ar_k / alu_op_af_k / mac_op_mr_k): r0-r3, r11 used ----
#define AJ_ADC 5
#define AJ_SBC 6
#define AJ_MVN 15
static void aj_mul(aj_buf *b, int rd, int rm, int rs) { aj_put(b, 0xe0000090u | (uint32_t)rd << 16 | (uint32_t)rs << 8 | (uint32_t)rm); }
// ldrb rt, [rn, rm]
static void aj_ldrb_r(aj_buf *b, int rt, int rn, int rm) { aj_put(b, 0xe7d00000u | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (uint32_t)rm); }
// rt = *(int16_t or uint16_t *)table[n] (the register a table of pointers names now)
static void aj_tabreg(aj_buf *b, int rt, void *const *slot, int sign)
{
	aj_mov32(b, rt, (uint32_t)(uintptr_t)slot);
	aj_ldr(b, rt, rt, 0);
	if (sign)
		aj_ldrsh(b, rt, rt, 0);
	else
		aj_ldrh(b, rt, rt, 0);
}
static void aj_sxtb(aj_buf *b, int rd, int rm) { aj_put(b, 0xe6af0070u | (uint32_t)rd << 12 | (uint32_t)rm); }
static void aj_sxth(aj_buf *b, int rd, int rm) { aj_put(b, 0xe6bf0070u | (uint32_t)rd << 12 | (uint32_t)rm); }
// write_reg0(reg, rv) (rv kept unless SE / MR2; r1 / r2 used)
static void aj_write_reg0(aj_buf *b, int reg, int rv)
{
	switch (reg) {
	case 0x09:   // SE = (int8_t)val
		aj_sxtb(b, AJ_R2, rv);
		aj_strh(b, AJ_R2, AJR_A, AOFF(m_core.se));
		break;
	case 0x0c:   // MR1 = val, MR2 = its sign
		aj_strh(b, rv, AJR_A, AOFF(m_core.mr.mrx.mr1));
		aj_sxth(b, AJ_R2, rv);
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R2, 0, AJ_R2, 2, 15);
		aj_strh(b, AJ_R2, AJR_A, AOFF(m_core.mr.mrx.mr2));
		break;
	case 0x0d:   // MR2 = (int8_t)val
		aj_sxtb(b, AJ_R2, rv);
		aj_strh(b, AJ_R2, AJR_A, AOFF(m_core.mr.mrx.mr2));
		break;
	default:
		aj_mov32(b, AJ_R1, (uint32_t)(uintptr_t)&T.m_read0_ptr[reg]);
		aj_ldr(b, AJ_R1, AJ_R1, 0);
		aj_strh(b, rv, AJ_R1, 0);
		break;
	}
}
// which unit / kind is written in ARM: unit 0 MAC to MR kinds 0 (none) 2 3 4 5, units 1 (AR) and 3 (AF) ALU kinds 3 7 9
static int aj_unit_ok(int unit, int kind)
{
	if (unit == 0)
		return 1;
	if (unit == 1 || unit == 3)
		return kind == 3 || kind == 7 || kind == 9 || kind == 12 || kind == 13 || kind == 14;
	return 0;
}
static void aj_emit_unit(aj_buf *b, uint32_t op, int unit, int kind)
{
	const int xo = BIT(op, 8, 3), yo = BIT(op, 11, 2);
	if (unit == 0) {
		if (kind == 0)
			return;
		// (kinds 4-15: X * Y, MR + X * Y, MR - X * Y by fours, each SS SU US UU; 1-3: X * Y, MR +- X * Y RND, SS)
		const int xs = kind < 4 || (kind & 3) <= 1, ys = kind < 4 || !(kind & 1);
		const int acc = kind == 2 || (kind >= 8 && kind <= 11) ? 1 : kind == 3 || kind >= 12 ? -1 : 0, rnd = kind <= 3;
		aj_tabreg(b, AJ_R2, &T.m_mac_xregs[xo], xs);
		aj_tabreg(b, AJ_R3, &T.m_mac_yregs[yo], ys);
		aj_mul(b, AJ_R2, AJ_R2, AJ_R3);
		aj_ldr(b, AJ_R11, AJR_A, AOFF(m_mstat));
		aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R11, MSTAT_INTEGER);
		aj_dpr(b, AJ_EQ, AJ_MOV, 0, AJ_R2, 0, AJ_R2, 0, 1);   // (fractional: << 1)
		if (!acc) {   // X * Y
			aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R2, 0, 0);
			aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R1, 0, AJ_R2, 2, 31);
		} else {   // MR +- X * Y
			aj_ldr(b, AJ_R0, AJR_A, AOFF(m_core.mr.mr));
			aj_ldr(b, AJ_R1, AJR_A, AOFF(m_core.mr.mr) + 4);
			if (acc > 0) {
				aj_dpr(b, AJ_AL, AJ_ADD, 1, AJ_R0, AJ_R0, AJ_R2, 0, 0);
				aj_dpr(b, AJ_AL, AJ_ADC, 0, AJ_R1, AJ_R1, AJ_R2, 2, 31);
			} else {
				aj_dpr(b, AJ_AL, AJ_SUB, 1, AJ_R0, AJ_R0, AJ_R2, 0, 0);
				aj_dpr(b, AJ_AL, AJ_SBC, 0, AJ_R1, AJ_R1, AJ_R2, 2, 31);
			}
		}
		if (rnd) {   // (RND: + 0x8000, bit 16 cleared when the product's low half was 0x8000)
			aj_dpi(b, AJ_AL, AJ_ADD, 1, AJ_R0, AJ_R0, 0x8000);
			aj_dpi(b, AJ_AL, AJ_ADC, 0, AJ_R1, AJ_R1, 0);
			aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R3, 0, AJ_R2, 0, 16);   // ((temp & 0xffff) == 0x8000: bit 16 cleared)
			aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R3, 0x80000000u);
			aj_dpi(b, AJ_EQ, AJ_BIC, 0, AJ_R0, AJ_R0, 0x10000);
		}
		// MV: bits 31..39 of the result not all 0 or all 1
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R3, 0, AJ_R0, 1, 31);
		aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R3, AJ_R3, AJ_R1, 0, 1);
		aj_dpi(b, AJ_AL, AJ_ADD, 0, AJ_R3, AJ_R3, 1);
		aj_ubfx(b, AJ_R3, AJ_R3, 0, 9);
		aj_ldr(b, AJ_R11, AJR_A, AOFF(m_astat));
		aj_dpi(b, AJ_AL, AJ_BIC, 0, AJ_R11, AJ_R11, MVFLAG);
		aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R3, 1);
		aj_dpi(b, 8 /* hi */, AJ_ORR, 0, AJ_R11, AJ_R11, MVFLAG);
		aj_str(b, AJ_R11, AJR_A, AOFF(m_astat));
		aj_str(b, AJ_R0, AJR_A, AOFF(m_core.mr.mr));
		aj_str(b, AJ_R1, AJR_A, AOFF(m_core.mr.mr) + 4);
		return;
	}
	// ALU: r2 = x, r3 = y (unsigned), r0 = the result; s / d as CALC_V's
	aj_tabreg(b, AJ_R2, &T.m_alu_xregs[xo], 0);
	aj_tabreg(b, AJ_R3, &T.m_alu_yregs[yo], 0);
	int s = AJ_R2, d = AJ_R3;
	const int nz = kind >= 12;   // (AND / OR / XOR: CALC_NZ)
	if (kind == 12 || kind == 13 || kind == 14)
		aj_dpr(b, AJ_AL, kind == 12 ? AJ_AND : kind == 13 ? AJ_ORR : AJ_EOR, 0, AJ_R0, AJ_R2, AJ_R3, 0, 0);
	else if (kind == 3)
		aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R0, AJ_R2, AJ_R3, 0, 0);
	else if (kind == 7)
		aj_dpr(b, AJ_AL, AJ_SUB, 0, AJ_R0, AJ_R2, AJ_R3, 0, 0);
	else {
		aj_dpr(b, AJ_AL, AJ_SUB, 0, AJ_R0, AJ_R3, AJ_R2, 0, 0);
		s = AJ_R3;
		d = AJ_R2;
	}
	aj_ldr(b, AJ_R1, AJR_A, AOFF(m_astat));
	aj_ldr(b, AJ_R11, AJR_A, AOFF(m_astat_clear));
	aj_dpr(b, AJ_AL, AJ_AND, 0, AJ_R1, AJ_R1, AJ_R11, 0, 0);
	aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R11, 0, AJ_R0, 1, 14);   // N: (r >> 14) & 2
	aj_dpi(b, AJ_AL, AJ_AND, 0, AJ_R11, AJ_R11, NFLAG);
	aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R1, AJ_R1, AJ_R11, 0, 0);
	aj_dpr(b, AJ_AL, AJ_MOV, 1, AJ_R11, 0, AJ_R0, 0, 16);   // Z: (r & 0xffff) == 0
	aj_dpi(b, AJ_EQ, AJ_ORR, 0, AJ_R1, AJ_R1, ZFLAG);
	if (!nz) {
	aj_dpr(b, AJ_AL, AJ_EOR, 0, AJ_R11, s, d, 0, 0);        // V: ((s ^ d ^ r ^ (r >> 1)) >> 13) & 4
	aj_dpr(b, AJ_AL, AJ_EOR, 0, AJ_R11, AJ_R11, AJ_R0, 0, 0);
	aj_dpr(b, AJ_AL, AJ_EOR, 0, AJ_R11, AJ_R11, AJ_R0, 1, 1);
	aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R11, 0, AJ_R11, 1, 13);
	aj_dpi(b, AJ_AL, AJ_AND, 0, AJ_R11, AJ_R11, VFLAG);
	aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R1, AJ_R1, AJ_R11, 0, 0);
	if (kind == 3)   // C: (r >> 13) & 8, a subtraction's (~r >> 13) & 8
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R11, 0, AJ_R0, 1, 13);
	else {
		aj_dpr(b, AJ_AL, AJ_MVN, 0, AJ_R11, 0, AJ_R0, 0, 0);
		aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R11, 0, AJ_R11, 1, 13);
	}
	aj_dpi(b, AJ_AL, AJ_AND, 0, AJ_R11, AJ_R11, CFLAG);
	aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R1, AJ_R1, AJ_R11, 0, 0);
	}
	aj_str(b, AJ_R1, AJR_A, AOFF(m_astat));
	if (unit == 1) {   // AR's saturation: V set in the saturating mode, the result 0x8000 (C) or 0x7fff
		aj_ldr(b, AJ_R11, AJR_A, AOFF(m_mstat));
		aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R11, MSTAT_SATURATE);
		aj_dpi(b, AJ_NE, AJ_TST, 1, 0, AJ_R1, VFLAG);
		const unsigned nosat = aj_bcc(b, AJ_EQ);
		aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R1, CFLAG);
		aj_movw(b, AJ_NE, AJ_R0, 0x8000);
		aj_movw(b, AJ_EQ, AJ_R0, 0x7fff);
		aj_patch(b, nosat, b->n);
		aj_strh(b, AJ_R0, AJR_A, AOFF(m_core.ar));
	} else
		aj_strh(b, AJ_R0, AJR_A, AOFF(m_core.af));
}

#define AJ2_MAXLEAVE 512
static unsigned aj_emit2(aj_buf *b, uint32_t pc0, const uint32_t *src, uint32_t *ops)
{
	unsigned leave[AJ2_MAXLEAVE], nleave = 0, n = 0;
	aj_stub stubs[AJ_MAXI * 3];
	unsigned nstub = 0;
	aj_push_r4_r11_lr(b);
	aj_mov32(b, AJR_A, (uint32_t)(uintptr_t)&A);
	aj_mov32(b, AJR_GEN, (uint32_t)(uintptr_t)&s_aj_gen);
	aj_ldr(b, AJR_GEN0, AJR_GEN, 0);
	aj_ldr(b, AJR_LOOP, AJR_A, AOFF(m_loop));
	aj_ldr(b, AJR_CNT, AJR_A, AOFF(m_icount));
	aj_mov32(b, AJR_PAGES, (uint32_t)(uintptr_t)s_dpage);
	s_aj_prologue = b->n;
	uint32_t pc = pc0;
	for (; n < AJ_MAXI && (pc >> 10) == (pc0 >> 10) && nleave < AJ2_MAXLEAVE - 8; pc++, n++) {
		const uint32_t op = src[pc & 0x3ff];
		ops[n] = op;
		const uint32_t p = pc & 0x3fff;
		// the loop's end here: the interpreter's step (aj_loop_step), out of line; at a pc no DO names, the block leaves
		// with A.m_pc = pc (the run loop steps it)
		aj_mov32(b, AJ_R1, p);
		aj_dpr(b, AJ_AL, AJ_CMP, 1, 0, AJR_LOOP, AJ_R1, 0, 0);
		stubs[nstub].kind = aj_is_loopend(p) ? AJS_LOOP : AJS_LEAVE;
		stubs[nstub].pc = p;
		stubs[nstub].op = op;
		stubs[nstub].from = aj_bcc(b, AJ_EQ);
		const unsigned ls = nstub++;
		const int sk = aj_simple_kind(op);
		if (sk) {
			switch (sk) {
			case 5:   // dreg = imm16
				aj_mov32(b, AJ_R3, BIT(op, 4, 16));
				aj_write_reg0(b, BIT(op, 0, 4), AJ_R3);
				break;
			case 6: {   // modify_address(i, m)
				const int t = BIT(op, 2, 3);
				aj_ldr(b, AJ_R0, AJR_A, AOFF(m_i) + 4 * t);
				aj_dag_modify(b, t, (t & 4) | (op & 3));
				break;
			}
			case 7:   // dreg = sreg (read_reg0 / write_reg0 of plain registers)
				aj_mov32(b, AJ_R1, (uint32_t)(uintptr_t)&T.m_read0_ptr[BIT(op, 0, 4)]);
				aj_ldr(b, AJ_R1, AJ_R1, 0);
				aj_ldrh(b, AJ_R3, AJ_R1, 0);
				aj_write_reg0(b, BIT(op, 4, 4), AJ_R3);
				break;
			case 9:   // NOP
				break;
			case 10: {   // SR (|)= x shifted by the constant sc
				const int sk2 = BIT(op, 11, 4), sc = (int8_t)op, ash = sk2 >= 4;
				aj_tabreg(b, AJ_R0, &T.m_shift_xregs[BIT(op, 8, 3)], ash);
				if (!(sk2 & 2))   // (HI)
					aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R0, 0, 16);
				if (sc > 0) {
					if (sc < 32)
						aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R0, 0, sc);
					else
						aj_dpi(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, 0);
				} else if (sc < 0) {
					if (-sc < 32)
						aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R0, ash ? 2 : 1, -sc);
					else if (ash)
						aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R0, 2, 31);
					else
						aj_dpi(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, 0);
				}
				if (sk2 & 1) {   // (OR)
					aj_ldr(b, AJ_R1, AJR_A, AOFF(m_core.sr.sr));
					aj_dpr(b, AJ_AL, AJ_ORR, 0, AJ_R0, AJ_R0, AJ_R1, 0, 0);
				}
				aj_str(b, AJ_R0, AJR_A, AOFF(m_core.sr.sr));
				break;
			}
			default: {   // saturate MR when MV
				aj_ldr(b, AJ_R0, AJR_A, AOFF(m_astat));
				aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R0, MVFLAG);
				const unsigned skip = aj_bcc(b, AJ_EQ);
				aj_ldrh(b, AJ_R1, AJR_A, AOFF(m_core.mr.mrx.mr2));
				aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R1, 0x80);
				aj_movw(b, AJ_NE, AJ_R0, 0xffff);   // (negative: 0xffff 0x8000 0x0000)
				aj_movw(b, AJ_NE, AJ_R1, 0x8000);
				aj_movw(b, AJ_NE, AJ_R2, 0x0000);
				aj_movw(b, AJ_EQ, AJ_R0, 0x0000);   // (else 0x0000 0x7fff 0xffff)
				aj_movw(b, AJ_EQ, AJ_R1, 0x7fff);
				aj_movw(b, AJ_EQ, AJ_R2, 0xffff);
				aj_strh(b, AJ_R0, AJR_A, AOFF(m_core.mr.mrx.mr2));
				aj_strh(b, AJ_R1, AJR_A, AOFF(m_core.mr.mrx.mr1));
				aj_strh(b, AJ_R2, AJR_A, AOFF(m_core.mr.mrx.mr0));
				aj_patch(b, skip, b->n);
				break;
			}
			}
			aj_subs_imm8(b, AJR_CNT, AJR_CNT, 1);
			const unsigned out = aj_bcc(b, AJ_GT);
			aj2_leave_after(b, p);
			aj_patch(b, out, b->n);
			stubs[ls].back = b->n;
			continue;
		}
		// a conditional jump (0x18-0x1b) but CE and the busy / polling loops the handler skips (target pc, pc - 2):
		// taken, the block leaves at the target; not taken, on
		if ((op >> 16) >= 0x18 && (op >> 16) <= 0x1b && BIT(op, 0, 4) != 14 && BIT(op, 4, 14) != p &&
		    ((BIT(op, 4, 14) + 2) & 0x3fff) != p) {
			const uint32_t target = BIT(op, 4, 14);
			unsigned no = 0;
			if (BIT(op, 0, 4) != 15) {   // (15: always)
				aj_ldr(b, AJ_R1, AJR_A, AOFF(m_astat));
				aj_mov32(b, AJ_R2, (uint32_t)(uintptr_t)&T.m_condition_table[BIT(op, 0, 4) << 8]);
				aj_ldrb_r(b, AJ_R2, AJ_R2, AJ_R1);
				aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
				no = aj_bcc(b, AJ_EQ);
			}
			aj_mov32(b, AJ_R1, p);
			aj_str(b, AJ_R1, AJR_A, AOFF(m_ppc));
			aj_mov32(b, AJ_R1, target);
			aj_str(b, AJ_R1, AJR_A, AOFF(m_pc));
			aj_subs_imm8(b, AJR_CNT, AJR_CNT, 1);
			{
				const unsigned stop = aj_bcc(b, AJ_LE);
				aj2_chain(b);
				aj_patch(b, stop, b->n);
				aj2_leave(b);
			}
			if (BIT(op, 0, 4) == 15) {   // (the block ends here)
				stubs[ls].back = b->n;
				n++;
				pc++;
				break;
			}
			aj_patch(b, no, b->n);
			aj_subs_imm8(b, AJR_CNT, AJR_CNT, 1);
			const unsigned on = aj_bcc(b, AJ_GT);
			aj2_leave_after(b, p);
			aj_patch(b, on, b->n);
			stubs[ls].back = b->n;
			continue;
		}
		// the multifunction forms with a unit in ARM: 1 conditional (0x20-0x27), 2 with a register move (0x28-0x2f),
		// 3 / 4 DAG1 read / write (0x60-0x6f), 5 / 6 DAG2 read / write (0x70-0x7f)
		const unsigned hi = op >> 16;
		int form = 0;
		if (hi >= 0x20 && hi <= 0x27) form = 1;
		else if (hi >= 0x28 && hi <= 0x2f) form = 2;
		else if (hi >= 0x60 && hi <= 0x67) form = 3;
		else if (hi >= 0x68 && hi <= 0x6f) form = 4;
		else if (hi >= 0x70 && hi <= 0x77) form = 5;
		else if (hi >= 0x78 && hi <= 0x7f) form = 6;
		else if (hi >= 0x80 && hi <= 0x83) form = 7;
		else if (hi >= 0x90 && hi <= 0x93) form = 8;
		else if (hi >= 0xa0 && hi <= 0xaf) form = 9;
		else if (hi >= 0x84 && hi <= 0x87 && BIT(op, 0, 4) < 12) form = 10;   // (I / M / L of DAG1 = DM(addr))
		const int unit = BIT(op, 17, 6) & 3, kind = BIT(op, 13, 4);
		if (form && form <= 6 && !aj_unit_ok(unit, kind))
			form = 0;
		if (form == 1 && BIT(op, 0, 4) == 14)   // (CE: slow_condition counts)
			form = 0;
		if (!form) {
			aj2_call(b, p, op, leave, &nleave);
			stubs[ls].back = b->n;
			if (aj_ends(op)) {
				n++;
				pc++;
				break;
			}
			continue;
		}
		unsigned slow[2], nslow = 0;
		if (form == 10) {   // I / M / L = DM(addr): write_reg1 (I: base again; M: 14 bits signed; L: the mask, base)
			const uint32_t addr = BIT(op, 4, 14);
			const int r = BIT(op, 0, 4), x = r & 3;
			aj_ldr(b, AJ_R2, AJR_PAGES, (int)((addr >> 10) & 15) * 32 + (int)offsetof(dpage_t, p16));
			aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
			slow[nslow++] = aj_bcc(b, AJ_EQ);
			aj_mov32(b, AJ_R3, (addr & 0x3ff) * 2);
			aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R2, AJ_R2, AJ_R3, 0, 0);
			aj_ldrh(b, AJ_R0, AJ_R2, 0);
			if (r < 4) {   // I
				aj_ubfx(b, AJ_R0, AJ_R0, 0, 14);
				aj_str(b, AJ_R0, AJR_A, AOFF(m_i) + 4 * x);
				aj_ldr(b, AJ_R1, AJR_A, AOFF(m_lmask) + 4 * x);
				aj_dpr(b, AJ_AL, AJ_AND, 0, AJ_R1, AJ_R0, AJ_R1, 0, 0);
				aj_str(b, AJ_R1, AJR_A, AOFF(m_base) + 4 * x);
			} else if (r < 8) {   // M: sext(val, 14)
				aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R0, 0, 18);
				aj_dpr(b, AJ_AL, AJ_MOV, 0, AJ_R0, 0, AJ_R0, 2, 18);
				aj_str(b, AJ_R0, AJR_A, AOFF(m_m) + 4 * x);
			} else {   // L
				aj_ubfx(b, AJ_R0, AJ_R0, 0, 14);
				aj_str(b, AJ_R0, AJR_A, AOFF(m_l) + 4 * x);
				aj_mov32(b, AJ_R1, (uint32_t)(uintptr_t)T.m_mask_table);
				aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJ_R1, AJ_R0, 0, 1);
				aj_ldrh(b, AJ_R1, AJ_R1, 0);
				aj_str(b, AJ_R1, AJR_A, AOFF(m_lmask) + 4 * x);
				aj_ldr(b, AJ_R0, AJR_A, AOFF(m_i) + 4 * x);
				aj_dpr(b, AJ_AL, AJ_AND, 0, AJ_R1, AJ_R0, AJ_R1, 0, 0);
				aj_str(b, AJ_R1, AJR_A, AOFF(m_base) + 4 * x);
			}
		} else if (form == 7 || form == 8) {   // dreg = DM(addr) / DM(addr) = dreg: the page now, the handler if not plain
			const uint32_t addr = BIT(op, 4, 14);
			aj_ldr(b, AJ_R2, AJR_PAGES, (int)((addr >> 10) & 15) * 32 + (form == 7 ? (int)offsetof(dpage_t, p16) : (int)offsetof(dpage_t, w16)));
			aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
			slow[nslow++] = aj_bcc(b, AJ_EQ);
			aj_mov32(b, AJ_R3, (addr & 0x3ff) * 2);
			aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R2, AJ_R2, AJ_R3, 0, 0);
			aj_mov32(b, AJ_R1, (uint32_t)(uintptr_t)&T.m_read0_ptr[BIT(op, 0, 4)]);
			aj_ldr(b, AJ_R1, AJ_R1, 0);
			if (form == 7) {
				aj_ldrh(b, AJ_R3, AJ_R2, 0);
				aj_write_reg0(b, BIT(op, 0, 4), AJ_R3);
			} else {
				aj_ldrh(b, AJ_R3, AJ_R1, 0);
				aj_strh(b, AJ_R3, AJ_R2, 0);
			}
		} else if (form == 9) {   // DM(I, M) = imm16 by DAG1: the checks, the write, the modify
			const int ireg = BIT(op, 2, 2), mreg = BIT(op, 0, 2);
			aj_ldr(b, AJ_R0, AJR_A, AOFF(m_mstat));
			aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R0, MSTAT_REVERSE);
			slow[nslow++] = aj_bcc(b, AJ_NE);
			aj_ldr(b, AJ_R0, AJR_A, AOFF(m_i) + 4 * ireg);
			aj_ubfx(b, AJ_R1, AJ_R0, 10, 4);
			aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJR_PAGES, AJ_R1, 0, 5);
			aj_ldr(b, AJ_R2, AJ_R1, (int)offsetof(dpage_t, w16));
			aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
			slow[nslow++] = aj_bcc(b, AJ_EQ);
			aj_ubfx(b, AJ_R3, AJ_R0, 0, 10);
			aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R2, AJ_R2, AJ_R3, 0, 1);
			aj_mov32(b, AJ_R3, BIT(op, 4, 16));
			aj_strh(b, AJ_R3, AJ_R2, 0);
			aj_dag_modify(b, ireg, mreg);
		} else if (form == 1) {   // if condition: the unit
			aj_ldr(b, AJ_R1, AJR_A, AOFF(m_astat));
			aj_mov32(b, AJ_R2, (uint32_t)(uintptr_t)&T.m_condition_table[BIT(op, 0, 4) << 8]);
			aj_ldrb_r(b, AJ_R2, AJ_R2, AJ_R1);
			aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
			const unsigned no = aj_bcc(b, AJ_EQ);
			aj_emit_unit(b, op, unit, kind);
			aj_patch(b, no, b->n);
		} else if (form == 2) {   // temp = sreg; the unit; dreg = temp
			aj_tabreg(b, AJ_R10, (void *const *)&T.m_read0_ptr[BIT(op, 0, 4)], 0);
			aj_emit_unit(b, op, unit, kind);
			aj_write_reg0(b, BIT(op, 4, 4), AJ_R10);
		} else {   // a data move by a DAG: the checks first (the handler instead, nothing done yet), r10 = the word
			const int dag2 = form >= 5, rd = form == 3 || form == 5;
			const int ireg = (dag2 ? 4 : 0) + BIT(op, 2, 2), mreg = (dag2 ? 4 : 0) + BIT(op, 0, 2), dreg = BIT(op, 4, 4);
			aj_ldr(b, AJ_R0, AJR_A, AOFF(m_i) + 4 * ireg);
			if (!dag2) {   // (bit-reverse addressing: the address from the table)
				aj_ldr(b, AJ_R2, AJR_A, AOFF(m_mstat));
				aj_dpi(b, AJ_AL, AJ_TST, 1, 0, AJ_R2, MSTAT_REVERSE);
				const unsigned plain = aj_bcc(b, AJ_EQ);
				aj_mov32(b, AJ_R2, (uint32_t)(uintptr_t)T.m_reverse_table);
				aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R2, AJ_R2, AJ_R0, 0, 1);
				aj_ldrh(b, AJ_R0, AJ_R2, 0);
				aj_patch(b, plain, b->n);
			}
			aj_ubfx(b, AJ_R1, AJ_R0, 10, 4);
			aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R1, AJR_PAGES, AJ_R1, 0, 5);   // (dpage_t: 32 bytes)
			if (rd) {   // r10 = DM(I, M) (a plain page, or program RAM's upper 16 bits); the unit; dreg = r10
				aj_ldr(b, AJ_R2, AJ_R1, (int)offsetof(dpage_t, p16));
				aj_ubfx(b, AJ_R3, AJ_R0, 0, 10);
				aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
				const unsigned hi = aj_bcc(b, AJ_EQ);
				aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R2, AJ_R2, AJ_R3, 0, 1);
				aj_ldrh(b, AJ_R10, AJ_R2, 0);
				const unsigned got = aj_bcc(b, AJ_AL);
				aj_patch(b, hi, b->n);
				aj_ldr(b, AJ_R2, AJ_R1, (int)offsetof(dpage_t, p32));
				aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
				slow[nslow++] = aj_bcc(b, AJ_EQ);
				aj_ldr_rs(b, AJ_R10, AJ_R2, AJ_R3, 2);
				aj_ubfx(b, AJ_R10, AJ_R10, 8, 16);
				aj_patch(b, got, b->n);
				aj_emit_unit(b, op, unit, kind);
				aj_write_reg0(b, dreg, AJ_R10);
			} else {
			aj_ldr(b, AJ_R2, AJ_R1, (int)offsetof(dpage_t, w16));
			aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, AJ_R2, 0);
			slow[nslow++] = aj_bcc(b, AJ_EQ);
			aj_ubfx(b, AJ_R3, AJ_R0, 0, 10);
			aj_dpr(b, AJ_AL, AJ_ADD, 0, AJ_R10, AJ_R2, AJ_R3, 0, 1);    // DM(I, M) = dreg; the unit (after the modify)
				aj_tabreg(b, AJ_R3, (void *const *)&T.m_read0_ptr[dreg], 0);
				aj_strh(b, AJ_R3, AJ_R10, 0);
			}
			aj_ldr(b, AJ_R0, AJR_A, AOFF(m_i) + 4 * ireg);
			aj_dag_modify(b, ireg, mreg);
			if (!rd)
				aj_emit_unit(b, op, unit, kind);
		}
		// done: the count
		aj_subs_imm8(b, AJR_CNT, AJR_CNT, 1);
		const unsigned out = aj_bcc(b, AJ_GT);
		aj2_leave_after(b, p);
		aj_patch(b, out, b->n);
		// the slow path: the handler, then on (out of line)
		for (unsigned i = 0; i < nslow; i++) {
			stubs[nstub].kind = AJS_SLOW;
			stubs[nstub].pc = p;
			stubs[nstub].op = op;
			stubs[nstub].from = slow[i];
			stubs[nstub].back = b->n;
			nstub++;
		}
		stubs[ls].back = b->n;
	}
	// the block's end: A.m_pc at the next instruction, A.m_ppc the last one
	aj_mov32(b, AJ_R1, (pc - 1) & 0x3fff);
	aj_str(b, AJ_R1, AJR_A, AOFF(m_ppc));
	aj_mov32(b, AJ_R1, pc & 0x3fff);
	aj2_chain(b);
	// the out of line parts
	for (unsigned i = 0; i < nstub; i++) {
		aj_patch(b, stubs[i].from, b->n);
		if (stubs[i].kind == AJS_LEAVE) {   // (A.m_pc = pc, nothing done: the run loop does the step)
			aj_mov32(b, AJ_R1, stubs[i].pc);
			aj_str(b, AJ_R1, AJR_A, AOFF(m_pc));
			aj2_leave(b);
			continue;
		}
		if (stubs[i].kind == AJS_SLOW)
			aj2_call(b, stubs[i].pc, stubs[i].op, leave, &nleave);
		else {   // the loop's end: aj_loop_step does the step (ppc, the loop's pc, the handler)
			aj_mov32(b, AJ_R1, stubs[i].pc);
			aj_str(b, AJ_R1, AJR_A, AOFF(m_pc));
			aj_str(b, AJR_CNT, AJR_A, AOFF(m_icount));
			aj_mov32(b, AJ_R0, stubs[i].op);
			aj_call(b, (const void *)aj_loop_step);
			aj2_after_call(b, stubs[i].pc, leave, &nleave);
		}
		const unsigned back = aj_bcc(b, AJ_AL);
		aj_patch(b, back, stubs[i].back);
		if (nleave >= AJ2_MAXLEAVE - 8)
			b->fail = 1;
	}
	// the leaves after a call (A.m_pc as the handler left it)
	const unsigned at = b->n;
	aj2_leave(b);
	for (unsigned i = 0; i < nleave; i++)
		aj_patch(b, leave[i], at);
	return n;
}

static aj_blk *aj_compile(uint32_t pc)
{
	const uint32_t *src = s_pd_src[(pc >> 10) & 15];
	if (src == s_pd_nomem)
		return NULL;
	if (s_aj_npool >= AJ_BLOCKS) {
		if (s_aj_queued) {
			s_aj_full = 1;
			return NULL;
		}
		aj_flush();
	}
	static uint32_t stage[AJ_MAXI * 128 + 64];
	aj_buf b = { stage, 0, sizeof(stage) / 4, 0 };
	aj_blk *k = &s_aj_pool[s_aj_npool];
	aj_scan_loops();
	const unsigned n = aj_emit2(&b, pc, src, k->ops);
	if (b.fail || !n)
		return NULL;
	void *code = aj_code_put(&s_ajc, &b);
	if (!code && s_aj_queued) {
		s_aj_full = 1;
		return NULL;
	}
	if (!code) {   // (the region full: everything again)
		aj_flush();
		k = &s_aj_pool[0];
		for (unsigned i = 0; i < n; i++)
			k->ops[i] = src[(pc + i) & 0x3ff];
		code = aj_code_put(&s_ajc, &b);
		if (!code)
			return NULL;
	}
	k->code = (void (*)(void))code;
	k->body = (uint32_t)(uintptr_t)code + s_aj_prologue * 4;
	k->pc = (uint16_t)pc;
	k->n = (uint16_t)n;
	const uint32_t gen0 = __atomic_load_n(&s_aj_gen, __ATOMIC_ACQUIRE);
	for (unsigned i = 0; i < n; i++) {   // (its words: a write into one moves s_aj_gen)
		const uint32_t a = (pc + i) & 0x3fff;
		__atomic_or_fetch(&s_aj_code[a >> 5], 1u << (a & 31), __ATOMIC_RELAXED);
	}
	if (s_aj_queued) {
		// (the worker runs the ADSP meanwhile: a word it wrote while this block was made, before the marks above were
		// there, moved no generation (issue #26: UMK3 stopped for good on the AAMA screen, the sound board loading
		// its program then). The words again now that the marks are seen: one changed, no block)
		__atomic_thread_fence(__ATOMIC_SEQ_CST);
		for (unsigned i = 0; i < n; i++)
			if (__atomic_load_n(&src[(pc + i) & 0x3ff], __ATOMIC_RELAXED) != k->ops[i])
				return NULL;
	}
	k->gen = gen0;
	s_aj_npool++;
	__atomic_store_n(&s_aj_tab[pc & 0x3fff], k, __ATOMIC_RELEASE);   // (the worker may look now)
	s_aj_made++;
	return k;
}

// the run loop with blocks: the interpreter's step where no block can go (a page not memory)
static void aj_run(void)
{
	adsp_pd *const pd = s_pd;
	do {
		const uint32_t pc = A.m_pc;
		if (pc == A.m_loop && !aj_is_loopend(pc)) {   // (a loop end no DO names: no block does its step)
			s_aj_steps++;
			pd_step(pd);
			--A.m_icount;
			continue;
		}
		if (s_aj_queued && __atomic_load_n(&s_aj_full, __ATOMIC_ACQUIRE) && !__atomic_load_n(&s_aj_ack, __ATOMIC_ACQUIRE)) {
			memset(s_aj_tab, 0, 0x4000 * sizeof(*s_aj_tab));   // (no block of the old region used again)
			__atomic_store_n(&s_aj_ack, 1, __ATOMIC_RELEASE);
		}
		{	// (a block does the loop's end too: aj_loop_step)
			aj_blk *k = __atomic_load_n(&s_aj_tab[pc & 0x3fff], __ATOMIC_ACQUIRE);
			if (k && (k->gen == s_aj_gen || aj_valid(k)))
				;
			else if (!s_aj_queued)
				k = aj_compile(pc);
			else {   // (the host compiles it: stepped here meanwhile)
				const unsigned i = pc & 0x3fff;
				if (!__atomic_load_n(&s_aj_full, __ATOMIC_RELAXED) && !(s_aj_qd[i >> 3] & (1 << (i & 7))) &&
				    s_aj_qt - __atomic_load_n(&s_aj_qh, __ATOMIC_ACQUIRE) < AJ_QN) {
					s_aj_qd[i >> 3] |= (uint8_t)(1 << (i & 7));
					s_aj_q[s_aj_qt % AJ_QN] = (uint16_t)i;
					__atomic_store_n(&s_aj_qt, s_aj_qt + 1, __ATOMIC_RELEASE);
				}
				k = NULL;
			}
			if (k) {
				s_aj_runs++;
				k->code();   // (icount lowered inside; left at <= 0 when the cycles ran out)
				continue;
			}
		}
		s_aj_steps++;
		pd_step(pd);
		--A.m_icount;
	} while (A.m_icount > 0);
}

// the host's thread: the queued blocks compiled (at most 32 a call)
static void aj_service(void)
{
	if (__atomic_load_n(&s_aj_on, __ATOMIC_ACQUIRE) != 1 || !s_aj_queued)
		return;
	if (__atomic_load_n(&s_aj_full, __ATOMIC_ACQUIRE)) {
		if (!__atomic_load_n(&s_aj_ack, __ATOMIC_ACQUIRE))
			return;
		s_ajc.used = 0;
		s_aj_npool = 0;
		memset(s_aj_code, 0, sizeof(s_aj_code));
		s_aj_flushes++;
		__atomic_store_n(&s_aj_ack, 0, __ATOMIC_RELEASE);
		__atomic_store_n(&s_aj_full, 0, __ATOMIC_RELEASE);
	}
	for (int n = 0; n < 32; n++) {
		const unsigned h = s_aj_qh;
		if (h == __atomic_load_n(&s_aj_qt, __ATOMIC_ACQUIRE))
			break;
		const unsigned i = s_aj_q[h % AJ_QN];
		if (!__atomic_load_n(&s_aj_full, __ATOMIC_RELAXED)) {
			aj_blk *k = __atomic_load_n(&s_aj_tab[i], __ATOMIC_ACQUIRE);
			if (!k || (k->gen != s_aj_gen && !aj_valid(k)))
				(void)aj_compile(i);
		}
		__atomic_and_fetch(&s_aj_qd[i >> 3], (uint8_t)~(1 << (i & 7)), __ATOMIC_RELEASE);
		__atomic_store_n(&s_aj_qh, h + 1, __ATOMIC_RELEASE);
	}
}
#endif
