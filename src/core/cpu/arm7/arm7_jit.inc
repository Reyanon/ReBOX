/*  ARM7 core: guest ARM code translated to host ARM code (included by arm7.c; ARM hosts with executable memory from the
    frontend, rbx_jit_alloc).
    This file is part of ReBOX. GPL-2.0-or-later.

    A block is the guest ARM code from a pc up to a branch, a write of R15, an instruction it does not translate, the
    end of its 1 KB page, or 32 instructions; only code in read-only pages (ROM) is translated, so no write can change
    it (with an arm9's translation on, a RAM page is made read-only for the virtual pages when a block is made from it,
    and a write to it that changes a value throws all the blocks away: arm7_mmu.inc mmu_code_mark / mmu_code_write;
    blocks are keyed by virtual pc and thrown away at every MMU flush). Each guest instruction becomes:
      - data processing with an immediate or a register shifted by an immediate (no R15 operand or result): the same
        instruction on host registers r0-r2, with the guest flags put into the host's first and taken back after;
      - LDR / STR (byte or word) with an immediate offset, pre-indexed, no write-back (no R15): a call of RD32 / RD8 /
        WR32 / WR8;
      - B / BL: the new pc, and the block ends;
      - the rest: a call of the interpreter for that one instruction (arm_exec), ending the block when it changed the
        pc's flow.
    The cycle count, the condition test, the speedup hook, the interrupt test and the end of the slice are done after
    every instruction exactly as arm7_run does them, so a run gives the same results with or without translation.
    (Later: single loads / stores use the guest registers in place and test interrupts only on their helper's way;
    an LDM / STM within one page of the page cache moves its words without a lookup each; the cycles of unconditional
    data processing are taken together; a block that loops to its own start (CPUs without the idle check) goes back
    inside its code while the slice lasts, its registers kept in the host's.) */

#if defined(__arm__) && !defined(__thumb__) || defined(__arm__)
#define ARM7_JIT_HOST 1
#endif

#ifdef ARM7_JIT_HOST

void *rbx_jit_alloc(unsigned size);
uint64_t rbx_clock_us(void);
void rbx_jit_write_begin(void);
void rbx_jit_write_end(void *code, unsigned size);

#define JIT_CODE_SIZE (8u << 20)
#define JIT_TRAMP 64   // words at the start of the code memory: the memory access slow paths (jit_code_init)
#define JIT_TAB_BITS 14
#define JIT_MAX_INSNS 32

// a block returns the pc of its last instruction for the idle check after it (arm7_run's prev_pc), or the next pc
// when there is nothing to check (the check needs R15 below it)
typedef uint32_t (*jit_block_fn)(arm7_t *c);
static uint32_t *s_jcode;            // JIT_CODE_SIZE executable (NULL: none yet)
static int s_jnone;
static unsigned s_jused;             // words
static struct { uint32_t pc; jit_block_fn fn; } s_jtab[1u << JIT_TAB_BITS][4];   // (4 ways a set)
static uint8_t s_jnext[1u << JIT_TAB_BITS];
#define JIT_BUF_WORDS (JIT_MAX_INSNS * 96 + 1024)
static uint32_t s_jbuf[JIT_BUF_WORDS];   // a block being made (it ends early when nearly full: jit_room)
static unsigned s_jn;
// (in a block icount lives in r5, spilled around calls; the exits branch to stubs and two tails at the block's end)
static unsigned s_stub_at[JIT_MAX_INSNS * 4], s_nstub;
static uint32_t s_stub_pc[JIT_MAX_INSNS * 4];
static uint8_t s_stub_nwb[JIT_MAX_INSNS * 4], s_stub_wb[JIT_MAX_INSNS * 4][7];   // (k << 4 | guest register: rc_*)
static unsigned s_tpc_at[JIT_MAX_INSNS * 4], s_ntpc;   // -> tail_pc: R15 = r0, return r0
static unsigned s_tret_at[JIT_MAX_INSNS * 4], s_ntret; // -> tail_ret: return r0 (R15 set)
#define JIT_NBL (JIT_MAX_INSNS * 8)
static unsigned s_bl_at[JIT_NBL], s_nbl;     // bl to a trampoline, patched at install
static uint8_t s_bl_k[JIT_NBL];
static unsigned s_ncold;   // (the unconditional accesses' miss ways still to make: jit_cold)
static int s_jloop;       // (the CPU has no idle skip: short backward jumps chained too, arm7_run's idle test off)
static uint32_t s_ipc;   // (the instruction being translated: R15 for the bus handlers of an access off the TLB)
// block chaining: an exit to a known pc goes straight into that block's code (after its prologue) through a slot,
// filled the first time (jit_chain); the slots are cleared with the code
#define JIT_CHAINS 65536
static void **s_chain;   // JIT_CHAINS (with the code memory)
static unsigned s_nchain;
static int s_jthumb;     // (the block being made is Thumb: the chain key's bit 0)
static int s_jin_run;    // arm7_run in progress (arm7_jit_reset then keeps the code memory)
static uint32_t s_jstat_builds, s_jstat_us;   // (arm7_jit_stats)
#define JIT_SEEN 4096
static uint32_t s_jseen[JIT_SEEN];   // pcs the flow came to once (pc + 1): a block is made the second time
static unsigned s_tramp_at[6];                          // ld32, ld8, st32, st8, ld16, st16 (words into the code memory)
// the computed jumps' cache (e_ind): an ARM pc + 1 (0: empty) and its block's code after the prologue, by pc bits 2-11
#define JIT_IC_BITS 10
static struct { uint32_t key; void *code; } s_jic[1u << JIT_IC_BITS];
static void jit_ic_clear(void) { memset(s_jic, 0, sizeof(s_jic)); }

static void jit_flush_all(void)
{
	jit_ic_clear();
	memset(s_jtab, 0, sizeof(s_jtab));
	memset(s_jnext, 0, sizeof(s_jnext));
	memset(s_jseen, 0, sizeof(s_jseen));
	if (s_chain)
		memset(s_chain, 0, JIT_CHAINS * sizeof(void *));
	s_nchain = 0;
	s_jused = JIT_TRAMP;   // (the trampolines stay)
}

// ---- helpers called by the generated code (c in r0) ----
// one instruction by the interpreter (its condition passed): 1 = the flow went on to pc + 4
static int jit_interp(arm7_t *c, uint32_t insn, uint32_t pc)
{
	const unsigned m = rbx_prof_enter(A7_PA_INTERP);
	arm7_count[A7C_JINTERP]++;
	R15 = pc;
	if (UNLIKELY((insn >> 28) == 0xf))
		arm9_exec_nv(c, insn);   // (archRev 5)
	else
		arm_exec(c, insn);
	if (c->pending_interrupt)
		check_irq_state(c);
	ICOUNT -= 3;
	rbx_prof_leave(m);
	return R15 == pc + 4 && !c->pending_interrupt;
}
// the slow path of the generated access: the access, and the page into the cache when it is mapped
static void tlb_fill_r(arm7_t *c, uint32_t a)
{
	arm7_count[A7C_SLOW]++;
	uint8_t *p = (uint8_t *)page_r(c, a);
	if (!p)
		arm7_count[A7C_NOPAGE]++;
	else {
		const unsigned k = (a >> ARM7_PAGE_SHIFT) & (ARM7_TLB_N - 1);
		c->tlb[k].r.tag = a >> ARM7_PAGE_SHIFT;
		c->tlb[k].r.mem = (uint8_t *)((uintptr_t)p - (a & ~(uint32_t)((1u << ARM7_PAGE_SHIFT) - 1)));
	}
}
static void tlb_fill_w(arm7_t *c, uint32_t a)
{
	arm7_count[A7C_SLOW]++;
	uint8_t *p = page_w(c, a);
	if (!p)
		arm7_count[A7C_NOPAGE]++;
	else {
		const unsigned k = (a >> ARM7_PAGE_SHIFT) & (ARM7_TLB_N - 1);
		c->tlb[k].w.tag = a >> ARM7_PAGE_SHIFT;
		c->tlb[k].w.mem = (uint8_t *)((uintptr_t)p - (a & ~(uint32_t)((1u << ARM7_PAGE_SHIFT) - 1)));
	}
}
// (the slow accesses: marked for the sampled profile around the access, the bus handlers' own marks undone after)
static uint32_t jit_ld32(arm7_t *c, uint32_t a)
{
	const unsigned m = rbx_prof_enter(A7_PA_MEM);
	tlb_fill_r(c, a);
	const uint32_t v = RD32(c, a);
	rbx_prof_leave(m);
	return v;
}
// one Thumb instruction by the interpreter: 1 = the flow went on to pc + 2 in Thumb state
static int jit_tinterp(arm7_t *c, uint32_t op, uint32_t pc)
{
	const unsigned m = rbx_prof_enter(A7_PA_INTERP);
	R15 = pc;
	thumb_exec(c, op);
	if (c->pending_interrupt)
		check_irq_state(c);
	ICOUNT -= 3;
	rbx_prof_leave(m);
	return R15 == pc + 2 && (CPSR & T_MASK) && !c->pending_interrupt;
}
// BX Rm (arm7ops_0123)
static void jit_bx(arm7_t *c, uint32_t rm)
{
	R15 = c->r[rm];
	if (R15 & 1) {
		R15--;
		set_cpsr(c, CPSR | T_MASK);
	}
}
static uint32_t jit_ld8(arm7_t *c, uint32_t a)
{
	const unsigned m = rbx_prof_enter(A7_PA_MEM);
	tlb_fill_r(c, a);
	const uint32_t v = RD8(c, a);
	rbx_prof_leave(m);
	return v;
}
static void jit_st32(arm7_t *c, uint32_t a, uint32_t v)
{
	const unsigned m = rbx_prof_enter(A7_PA_MEM);
	tlb_fill_w(c, a);
	WR32(c, a, v);
	rbx_prof_leave(m);
}
static uint32_t jit_ld16(arm7_t *c, uint32_t a)
{
	const unsigned m = rbx_prof_enter(A7_PA_MEM);
	tlb_fill_r(c, a);
	const uint32_t v = RD16(c, a);
	rbx_prof_leave(m);
	return v;
}
static void jit_st16(arm7_t *c, uint32_t a, uint32_t v)
{
	const unsigned m = rbx_prof_enter(A7_PA_MEM);
	tlb_fill_w(c, a);
	WR16(c, a, v);
	rbx_prof_leave(m);
}
// an LDM / STM's words one at a time, when they are not all in one cached page: each through the page cache as a
// generated access, the helper on a miss (R15 = the instruction's address, ipc); f: the register list, bit 16 load,
// 17 downward (the highest register first), 18 the idle check's count of writes that change a value
static void jit_blk(arm7_t *c, uint32_t a, uint32_t f, uint32_t ipc)
{
	const int load = (f >> 16) & 1, down = (f >> 17) & 1, cnt = (f >> 18) & 1;
	for (int k = 0; k < 16; k++) {
		const int r = down ? 15 - k : k;
		if (!((f >> r) & 1))
			continue;
		struct arm7_tlb *t = &c->tlb[(a >> ARM7_PAGE_SHIFT) & (ARM7_TLB_N - 1)];
		if (load) {
			if (t->r.tag == a >> ARM7_PAGE_SHIFT && !(a & 3)) {
				uint32_t v;
				memcpy(&v, t->r.mem + a, 4);
				c->r[r] = v;
			} else {
				R15 = ipc;
				c->r[r] = jit_ld32(c, a);
			}
		} else {
			const uint32_t v = c->r[r];
			if (t->w.tag == a >> ARM7_PAGE_SHIFT && !(a & 3)) {
				uint8_t *p = t->w.mem + a;
				if (cnt) {
					uint32_t old;
					memcpy(&old, p, 4);
					if (old != v)
						c->writes++;
				}
				memcpy(p, &v, 4);
			} else {
				R15 = ipc;
				jit_st32(c, a, v);
			}
		}
		a = down ? a - 4 : a + 4;
	}
}
// Thumb POP {..., PC}: the loaded word into R15 (thumb_exec tg0b_d)
static void jit_tpop_pc(arm7_t *c, uint32_t addr)
{
	if (!c->arch5)
		R15 = addr & ~1u;
	else {
		if (addr & 1)
			addr &= ~1u;
		else {
			set_cpsr(c, CPSR & ~T_MASK);
			if (addr & 2)
				addr += 2;
		}
		R15 = addr;
	}
}
static void jit_st8(arm7_t *c, uint32_t a, uint32_t v)
{
	const unsigned m = rbx_prof_enter(A7_PA_MEM);
	tlb_fill_w(c, a);
	WR8(c, a, v & 0xff);
	rbx_prof_leave(m);
}
// after a memory access that raised an interrupt line: the interpreter's test after the instruction
// an LDM's loaded R15 with bit 0 (archRev 5, HandleMemBlock): Thumb
static void jit_tfix(arm7_t *c)
{
	R15 &= ~1u;
	set_cpsr(c, CPSR | T_MASK);
}
static void jit_irq(arm7_t *c, uint32_t next)
{
	const unsigned m = rbx_prof_enter(A7_PA_CALL);
	R15 = next;
	check_irq_state(c);
	rbx_prof_leave(m);
}

// ---- emitter ----
static void E(uint32_t w) { s_jbuf[s_jn++] = w; }
static void e_ret(void);
static void e_call(const void *fn);
static unsigned e_bcond(uint32_t cond);
static void e_patch(unsigned at);
static void e_mov_r0_c(void);
#define OFS_R(n) ((uint32_t)offsetof(arm7_t, r) + 4u * (n))
#define OFS_CPSR ((uint32_t)offsetof(arm7_t, cpsr))
#define OFS_ICOUNT ((uint32_t)offsetof(arm7_t, icount))
#define OFS_PEND ((uint32_t)offsetof(arm7_t, pending_interrupt))
static void e_ldr(int rt, uint32_t off) { E(0xe5940000u | (uint32_t)rt << 12 | off); }    // ldr rt, [r4, #off]
static void e_str(int rt, uint32_t off) { E(0xe5840000u | (uint32_t)rt << 12 | off); }    // str rt, [r4, #off]
static void e_ldrb(int rt, uint32_t off) { E(0xe5d40000u | (uint32_t)rt << 12 | off); }   // ldrb rt, [r4, #off]
static void e_imm(int rd, uint32_t v)   // movw / movt
{
	E(0xe3000000u | (v & 0xf000u) << 4 | (uint32_t)rd << 12 | (v & 0xfffu));
	if (v >> 16)
		E(0xe3400000u | (v >> 16 & 0xf000u) << 4 | (uint32_t)rd << 12 | (v >> 16 & 0xfffu));
}
static void e_call(const void *fn)   // r12 = fn; blx r12 (r0-r3 arguments); icount (r5) spilled around it
{
	e_str(5, OFS_ICOUNT);
	e_imm(12, (uint32_t)(uintptr_t)fn);
	E(0xe12fff3cu);
	e_ldr(5, OFS_ICOUNT);
}
static void e_mov_r0_c(void) { E(0xe1a00004u); }   // mov r0, r4
// ---- the guest registers of a Thumb block in host r7-r11 ----
// A guest register (r0-r14) is loaded into a free host register at its first use and stays there; one written is
// dirty and put back to memory before anything that reads the registers there: a call of the interpreter, a branch
// or the block's end, and in each slice-end stub (the dirty ones of that point, e_stub). Memory accesses and their
// helpers do not read them (the bus handlers see R15 and the cycles only). Oldest used goes first when all are taken
// (an ARM block has a sixth slot, host lr: nothing in a block needs it (the prologue saved it) but the calls, and a
// call with the slots live (a memory helper's) keeps it in r12, which the trampolines keep; an ARM block of an
// archRev 5 CPU a seventh, host r6: its translation uses r6 only where the slots are reset, LDM / STM; archRev 4
// LDRSH and Thumb blocks use r6 with slots live)
#define RC_N 7
static int s_rc_n = 5;            // the slots of the block being made
static int s_rc_g[RC_N];          // the guest register in slot k's host register (rc_h; -1: none)
static unsigned s_rc_dirty;       // (bit k)
static unsigned s_rc_age[RC_N], s_rc_now;
// (an ARM block: the guest registers each instruction reads or writes through the slots (bit 16: the slots reset
// there), for the choice of the slot to give up: the one used again last, rc_slot)
static uint32_t s_use[JIT_MAX_INSNS];
static int s_use_n, s_cur_i;
static inline uint32_t rc_h(int k) { return k < 5 ? 7u + (uint32_t)k : k == 5 ? 14u : 6u; }
// (lr holds a guest register now: kept in r12 around a helper's bl)
static inline int rc_lr_live(void) { return s_rc_n > 5 && s_rc_g[5] >= 0; }
static void rc_reset(void)
{
	for (int k = 0; k < RC_N; k++)
		s_rc_g[k] = -1;
	s_rc_dirty = 0;
}
static void rc_store(int k) { e_str((int)rc_h(k), OFS_R(s_rc_g[k])); }
// the next instruction after the current one that uses guest g through the slots (JIT_MAX_INSNS: none before the
// slots are reset or the block ends)
static int rc_next_use(int g)
{
	for (int j = s_cur_i + 1; j < s_use_n; j++) {
		if (s_use[j] & (1u << g))
			return j;
		if (s_use[j] & 0x10000u)
			break;
	}
	return JIT_MAX_INSNS;
}
// the host slot for guest g (pin: slots that must not be given up), loaded when load. A slot given up: a free one,
// else the one whose register is used again last (a clean one first among those not used again), else the oldest
static int rc_slot(int g, unsigned pin, int load)
{
	for (int k = 0; k < s_rc_n; k++)
		if (s_rc_g[k] == g) {
			s_rc_age[k] = ++s_rc_now;
			return k;
		}
	int best = -1, bnext = -1;
	for (int k = 0; k < s_rc_n; k++) {
		if (pin & (1u << k))
			continue;
		if (s_rc_g[k] < 0) {
			best = k;
			break;
		}
		if (s_use_n) {
			int nx = rc_next_use(s_rc_g[k]) * 2;
			if (nx == 2 * JIT_MAX_INSNS && !(s_rc_dirty & (1u << k)))
				nx++;
			if (best < 0 || nx > bnext || (nx == bnext && s_rc_age[k] < s_rc_age[best])) {
				best = k;
				bnext = nx;
			}
		} else if (best < 0 || s_rc_age[k] < s_rc_age[best])
			best = k;
	}
	if (s_rc_g[best] >= 0 && (s_rc_dirty & (1u << best)))
		rc_store(best);
	s_rc_dirty &= ~(1u << best);
	s_rc_g[best] = g;
	s_rc_age[best] = ++s_rc_now;
	if (load)
		e_ldr((int)rc_h(best), OFS_R(g));
	return best;
}
// a guest register to read: its host register; *pin gets its slot
static uint32_t rc_get(int g, unsigned *pin)
{
	const int k = rc_slot(g, *pin, 1);
	*pin |= 1u << k;
	return rc_h(k);
}
// a guest register to write (its old value not needed): its host register, dirty
static uint32_t rc_def(int g, unsigned *pin)
{
	const int k = rc_slot(g, *pin, 0);
	*pin |= 1u << k;
	s_rc_dirty |= 1u << k;
	return rc_h(k);
}
// a guest register to read and write
static uint32_t rc_mod(int g, unsigned *pin)
{
	const int k = rc_slot(g, *pin, 1);
	*pin |= 1u << k;
	s_rc_dirty |= 1u << k;
	return rc_h(k);
}
static void rc_store_dirty(void)   // the dirty ones to memory on one way out (they stay dirty for the other)
{
	for (int k = 0; k < s_rc_n; k++)
		if (s_rc_dirty & (1u << k))
			rc_store(k);
}
static void rc_flush(void)   // the dirty ones to memory (they stay cached)
{
	for (int k = 0; k < s_rc_n; k++)
		if (s_rc_dirty & (1u << k))
			rc_store(k);
	s_rc_dirty = 0;
}

// a forward branch to patch: returns its index
static unsigned e_bcond(uint32_t cond) { E(cond << 28 | 0x0a000000u); return s_jn - 1; }
static void e_patch(unsigned at) { s_jbuf[at] |= ((s_jn - at - 2) & 0x00ffffffu); }
static void *jit_chain(arm7_t *c, void **slot, uint32_t key);
// leave the block for the code at target (R15 = target; ret: returned to arm7_run, for its idle check). When the
// slice goes on (r5 > 0) and arm7_run would not test an idle loop there (a short backward jump), straight into the
// target's block instead, its prologue skipped (r4, r5 and the stack are the same in every block); the block found
// the first time (jit_chain), and a "not run" (1, a Thumb block near the slice's end) then comes back to arm7_run
// with R15 set, as from it
static void e_chain(uint32_t target, uint32_t ret)
{
	e_imm(0, target);
	e_str(0, OFS_R(15));
	if (s_chain && s_nchain < JIT_CHAINS && (s_jloop || !(target < ret && ret - target <= 0x40))) {
		void **slot = &s_chain[s_nchain++];
		E(0xe3550000u);   // cmp r5, #0
		const unsigned b = e_bcond(0xd);   // ble: back to arm7_run (the slice's end)
		e_imm(12, (uint32_t)(uintptr_t)slot);
		E(0xe59cc000u);   // ldr r12, [r12]
		E(0xe35c0000u);   // cmp r12, #0
		E(0x112fff1cu);   // bxne r12
		e_mov_r0_c();
		e_imm(1, (uint32_t)(uintptr_t)slot);
		e_imm(2, target | (s_jthumb ? 1u : 0u));
		e_call((const void *)jit_chain);
		E(0xe3500000u);   // cmp r0, #0
		E(0x112fff10u);   // bxne r0
		e_patch(b);
	}
	e_imm(0, ret);
	e_ret();
}
// leave the block with the guest pc = pc (returned too: nothing for the idle check)
static void e_exit(uint32_t pc) { e_chain(pc, pc); }
static void *jit_ind(arm7_t *c, uint32_t ret);
// leave the block after a computed jump (R15 set; ret: returned, the jump's pc): straight into the new pc's block when
// the slice goes on and there is one (jit_ind)
// (first a small direct-mapped cache of ARM pcs and their entries, filled by jit_ind: a hit goes on without the call)
static void e_ind(uint32_t ret)
{
	E(0xe3550000u);   // cmp r5, #0
	const unsigned b = e_bcond(0xd);   // ble: back to arm7_run
	e_ldr(0, OFS_R(15));
	e_ldr(1, OFS_CPSR);
	E(0xe3110020u);   // tst r1, #T_MASK
	const unsigned st = e_bcond(0x1);   // bne: Thumb, the call
	unsigned si = 0;
	if (!s_jloop) {   // (jit_ind's idle loop test: pc < ret and ret - pc <= 0x40 -> the call)
		e_imm(1, ret - 1);
		E(0xe0411000u);   // sub r1, r1, r0
		E(0xe3510040u);   // cmp r1, #0x40
		si = e_bcond(0x3);   // blo
	}
	_Static_assert(JIT_IC_BITS == 10, "the cache index's field");
	e_imm(12, (uint32_t)(uintptr_t)s_jic);
	E(0xe7e91150u);   // ubfx r1, r0, #2, #10
	E(0xe08cc181u);   // add r12, r12, r1, lsl #3
	E(0xe59c1000u);   // ldr r1, [r12]
	E(0xe2800001u);   // add r0, r0, #1
	E(0xe1510000u);   // cmp r1, r0
	E(0x059cc004u);   // ldreq r12, [r12, #4]
	E(0x012fff1cu);   // bxeq r12
	e_patch(st);
	if (si)
		e_patch(si);
	e_mov_r0_c();
	e_imm(1, ret);
	e_call((const void *)jit_ind);
	E(0xe3500000u);   // cmp r0, #0
	E(0x112fff10u);   // bxne r0
	e_patch(b);
	e_imm(0, ret);
	e_ret();
}
// leave the block, R15 set, returning r0
static void e_ret(void)
{
	s_tret_at[s_ntret++] = s_jn;
	E(0xea000000u);   // b tail_ret
}
// a conditional exit to the stub that leaves with the guest pc = pc
static void e_stub(uint32_t cond, uint32_t pc)
{
	s_stub_at[s_nstub] = s_jn;
	s_stub_pc[s_nstub] = pc;
	unsigned nwb = 0;
	for (int k = 0; k < RC_N; k++)   // (the registers dirty here, put back by the stub)
		if (s_rc_dirty & (1u << k))
			s_stub_wb[s_nstub][nwb++] = (uint8_t)(k << 4 | s_rc_g[k]);
	s_stub_nwb[s_nstub++] = (uint8_t)nwb;
	E(cond << 28 | 0x0a000000u);
}
static void e_sub_icount(uint32_t n) { E(0xe2455000u | n); }   // sub r5, r5, #n
// (testing, the sampler's "profpc": the block's key into rbx_prof_pc at its entry, chained entries too)
static void e_prof_pc(uint32_t key)
{
	if (!rbx_prof_pc_on)
		return;
	e_imm(12, (uint32_t)(uintptr_t)&rbx_prof_pc);
	e_imm(0, key);
	E(0xe58c0000u);   // str r0, [r12]
}
static void e_begin(void)
{
	s_jn = s_nstub = s_ntpc = s_ntret = s_nbl = s_ncold = 0;
	rc_reset();
	E(0xe92d4ff8u);   // push {r3-r11, lr} (r7-r11: a Thumb block's registers; r3: the stack's 8-byte alignment)
	E(0xe1a04000u);   // mov r4, r0
	e_ldr(5, OFS_ICOUNT);
}
// the stubs and the tails after the block's code, the branches to them patched
static void e_finish(void)
{
	for (unsigned k = 0; k < s_nstub; k++) {
		s_jbuf[s_stub_at[k]] |= (s_jn - s_stub_at[k] - 2) & 0x00ffffffu;
		for (unsigned j = 0; j < s_stub_nwb[k]; j++)
			e_str((int)rc_h(s_stub_wb[k][j] >> 4), OFS_R(s_stub_wb[k][j] & 15));
		e_imm(0, s_stub_pc[k]);
		s_tpc_at[s_ntpc++] = s_jn;
		E(0xea000000u);
	}
	for (unsigned k = 0; k < s_ntpc; k++)
		s_jbuf[s_tpc_at[k]] |= (s_jn - s_tpc_at[k] - 2) & 0x00ffffffu;
	e_str(0, OFS_R(15));   // tail_pc
	for (unsigned k = 0; k < s_ntret; k++)
		s_jbuf[s_tret_at[k]] |= (s_jn - s_tret_at[k] - 2) & 0x00ffffffu;
	e_str(5, OFS_ICOUNT);  // tail_ret
	E(0xe8bd8ff8u);         // pop {r3-r11, pc}
}
static void e_flags_in(void)   // the guest NZCV into the host
{
	e_ldr(3, OFS_CPSR);
	E(0xe128f003u);   // msr APSR_nzcvq, r3
}
static void e_flags_out(void)   // the host NZCV into the guest cpsr
{
	E(0xe10f3000u);   // mrs r3, APSR
	e_ldr(12, OFS_CPSR);
	E(0xe1a03e23u);   // lsr r3, r3, #28
	E(0xe7dfce13u);   // bfi r12, r3, #28, #4
	e_str(12, OFS_CPSR);
}

#define OFS_TLBR ((uint32_t)offsetof(arm7_t, tlb))
#define OFS_TLBW ((uint32_t)(offsetof(arm7_t, tlb) + offsetof(struct arm7_tlb, w)))
_Static_assert(sizeof(struct arm7_tlb) == 16 && offsetof(arm7_t, tlb) + 16 < 4096,
               "a page cache entry of 16 bytes, its first within an ldr's reach of r4");
#define OFS_WRITES ((uint32_t)offsetof(arm7_t, writes))
// the page cache's entry for the address in host register ar: r12 at the entry, r3 its mem (the host address is
// r3 + ar), the alignment (bits in align) tested with the tag in one branch to the miss, returned for patching
static unsigned e_lookup(uint32_t tofs, uint32_t ar, uint32_t align)
{
	_Static_assert(ARM7_TLB_N == 512 && ARM7_PAGE_SHIFT == 10, "the lookup's field");
	E(0xe7e8c550u | ar);                 // ubfx r12, ar, #10, #9
	E(0xe084c20cu);                      // add r12, r4, r12, lsl #4
	E(0xe59c0000u | tofs);               // ldr r0, [r12, #tag]
	E(0xe1500520u | ar);                 // cmp r0, ar, lsr #10
	if (align)
		E(0x03100000u | ar << 16 | align);   // tsteq ar, #align
	const unsigned miss = e_bcond(0x1);  // bne
	E(0xe59c3000u | (tofs + 4));         // ldr r3, [r12, #mem]
	return miss;
}

// an access through the page cache, the helper on a miss (or an unaligned word): load -> r0; store of r2
static void e_access(int load, int size)   // (size 1, 2 or 4 bytes; an unaligned halfword: the helper)
{
	const int byte = size == 1, half = size == 2;
	const uint32_t tofs = load ? OFS_TLBR : OFS_TLBW;
	const unsigned miss = e_lookup(tofs, 1, byte ? 0 : half ? 1 : 3);
	const uint32_t ld = byte ? 0xe7d30001u : half ? 0xe19300b1u : 0xe7930001u;   // ldrb / ldrh / ldr r0, [r3, r1]
	if (load)
		E(ld);
	else if (s_jloop)   // (no idle check: the count of writes unused)
		E(byte ? 0xe7c32001u : half ? 0xe18320b1u : 0xe7832001u);   // strb / strh / str r2, [r3, r1]
	else {
		// (the idle check's count of writes that change a value)
		E(ld);                           // (the old value)
		E(byte ? 0xe7c32001u : half ? 0xe18320b1u : 0xe7832001u);   // strb / strh / str r2, [r3, r1]
		if (byte)
			E(0xe20220ffu);              // and r2, r2, #0xff
		else if (half)
			E(0xe6ff2072u);              // uxth r2, r2
		E(0xe1500002u);                  // cmp r0, r2
		e_ldr(0, OFS_WRITES);
		E(0x12800001u);                  // addne r0, r0, #1
		e_str(0, OFS_WRITES);
	}
	const unsigned done = e_bcond(0xe);
	e_patch(miss);
	// (a handler sees R15 as the interpreter's: the instruction's address; MAME speedup handlers compare it)
	e_imm(3, s_ipc);
	e_str(3, OFS_R(15));
	const int lr = rc_lr_live();
	if (lr)
		E(0xe1a0c00eu);   // mov r12, lr
	s_bl_at[s_nbl] = s_jn;   // bl trampoline (c, the address in r1, the value in r2)
	s_bl_k[s_nbl++] = (uint8_t)(half ? (load ? 4 : 5) : (load ? 0 : 2) + (byte ? 1 : 0));
	E(0xeb000000u);
	if (lr)
		E(0xe1a0e00cu);   // mov lr, r12
	e_patch(done);
}
// the same access with the address in host register ar and a store's value in vr (r2 when the idle check counts the
// writes), a load's value in dst; the words post (what follows the access on both ways: the load's move, the cycles)
// after the fast path, which then branches over the miss; the miss calls the helper, puts post too and is left open
// for the caller's miss-only code (the interrupt and slice tests: nothing else reaches a handler there). Returns the
// branch to patch at the end of the miss code
// (e_access2_fast: the fast way, returning the branch to the miss; e_access2_miss: the miss way, there)
static unsigned e_access2_fast(int load, int size, uint32_t ar, uint32_t vr, uint32_t dst, const uint32_t *post,
                               int npost)
{
	const int byte = size == 1, half = size == 2;
	const uint32_t tofs = load ? OFS_TLBR : OFS_TLBW;
	const unsigned miss = e_lookup(tofs, ar, byte ? 0 : half ? 1 : 3);
	const uint32_t ld = (byte ? 0xe7d30000u : half ? 0xe19300b0u : 0xe7930000u) | ar;   // ldrb / ldrh / ldr rX, [r3, ar]
	if (load)
		E(ld | dst << 12);
	else if (s_jloop)   // (no idle check: the count of writes unused)
		E((byte ? 0xe7c30000u : half ? 0xe18300b0u : 0xe7830000u) | vr << 12 | ar);   // strb / strh / str vr, [r3, ar]
	else {
		// (the idle check's count of writes that change a value)
		E(ld);                           // (the old value, r0)
		E((byte ? 0xe7c32000u : half ? 0xe18320b0u : 0xe7832000u) | ar);   // strb / strh / str r2, [r3, ar]
		if (byte)
			E(0xe20220ffu);              // and r2, r2, #0xff
		else if (half)
			E(0xe6ff2072u);              // uxth r2, r2
		E(0xe1500002u);                  // cmp r0, r2
		e_ldr(0, OFS_WRITES);
		E(0x12800001u);                  // addne r0, r0, #1
		e_str(0, OFS_WRITES);
	}
	for (int k = 0; k < npost; k++)
		E(post[k]);
	return miss;
}
static void e_access2_miss(int load, int size, uint32_t ar, uint32_t vr, uint32_t dst, const uint32_t *post, int npost,
                           uint32_t pend)
{
	const int byte = size == 1, half = size == 2;
	if (ar != 1)
		E(0xe1a01000u | ar);             // mov r1, ar
	if (!load && vr != 2)
		E(0xe1a02000u | vr);             // mov r2, vr
	if (pend)   // (the cycles not yet taken: the handler sees the interpreter's icount)
		e_sub_icount(pend);
	e_imm(3, s_ipc);
	e_str(3, OFS_R(15));
	const int lr = rc_lr_live();
	if (lr)
		E(0xe1a0c00eu);   // mov r12, lr
	s_bl_at[s_nbl] = s_jn;   // bl trampoline (c, the address in r1, the value in r2)
	s_bl_k[s_nbl++] = (uint8_t)(half ? (load ? 4 : 5) : (load ? 0 : 2) + (byte ? 1 : 0));
	E(0xeb000000u);
	if (lr)
		E(0xe1a0e00cu);   // mov lr, r12
	if (load && dst)
		E(0xe1a00000u | dst << 12);      // mov dst, r0
	for (int k = 0; k < npost; k++)
		E(post[k]);
}
static unsigned e_access2(int load, int size, uint32_t ar, uint32_t vr, uint32_t dst, const uint32_t *post, int npost,
                          uint32_t pend)
{
	const unsigned miss = e_access2_fast(load, size, ar, vr, dst, post, npost);
	const unsigned done = e_bcond(0xe);
	e_patch(miss);
	e_access2_miss(load, size, ar, vr, dst, post, npost, pend);
	return done;
}

// an unconditional single access's miss way, made after the block's instructions (the fast way goes straight on):
// what it needs of the instruction, the slots as they were there
struct jit_cold {
	unsigned miss, back;   // (the fast way's branch to it; where it goes back)
	uint8_t load, size, ar, vr, dst, npost;
	uint32_t post[5], pend, cyc, p;
	int i;
	int rc_g[RC_N];
	unsigned rc_dirty;
};
static struct jit_cold s_cold[JIT_MAX_INSNS];
#define JIT_COLD_WORDS 64   // (the most one takes: the room kept for it until it is made)

// room in the block buffer for one more instruction (the largest: a Thumb PUSH of 9 registers) and the block's end
static int jit_room(void)
{
	return s_jn + s_ncold * JIT_COLD_WORDS + 16 * 36 + 128 < JIT_BUF_WORDS && s_nbl + s_ncold + 20 < JIT_NBL &&
	       s_nstub + s_ncold + 4 < JIT_MAX_INSNS * 4 && s_ntpc + 4 < JIT_MAX_INSNS * 4 &&
	       s_ntret + s_ncold + 4 < JIT_MAX_INSNS * 4;
}

// the instruction's kind for the translator
enum { JK_DP, JK_MEM, JK_B, JK_BX, JK_LIT, JK_MUL, JK_HALF, JK_BLOCK, JK_DPPC, JK_LDRPC, JK_OTHER };
static int jit_kind(uint32_t insn)
{
	const uint32_t rd = (insn >> 12) & 0xf, rn = (insn >> 16) & 0xf;
	if ((insn & 0x0e000000u) == 0x02000000u && rd != 15 && (insn & 0x01900000u) != 0x01000000u &&
	    ((insn >> 21 & 0xd) == 0xd || rn != 15))
		return JK_DP;   // immediate operand
	if ((insn & 0x0e000010u) == 0 && rd != 15 && (insn & 0xf) != 15 && (insn & 0x01900000u) != 0x01000000u &&
	    ((insn >> 21 & 0xd) == 0xd || rn != 15))
		return JK_DP;   // register shifted by an immediate
	// LDR / STR (B) with an immediate offset or a register shifted by an immediate (not RRX), pre-indexed (write-back
	// or not) or post-indexed, Rd, Rn and Rm not R15
	if (((insn & 0x0e000000u) == 0x04000000u ||
	     ((insn & 0x0e000010u) == 0x06000000u && (insn & 0xf) != 15 && (insn & 0xff0u) != 0x060u)) &&
	    rd != 15 && rn != 15 && ((insn & INSN_SDT_P) || !(insn & INSN_SDT_W)))
		return JK_MEM;
	// data processing writing R15, no S, not a compare (Rn may be R15: pc + 8; Rm not)
	if ((((insn & 0x0e000000u) == 0x02000000u) || ((insn & 0x0e000010u) == 0 && (insn & 0xf) != 15)) && rd == 15 &&
	    !(insn & INSN_S) && (insn >> 21 & 0xc) != 0x8)
		return JK_DPPC;
	// LDR R15 (a word) with an immediate offset or a register shifted by an immediate (not RRX), pre-indexed without
	// write-back, Rn and Rm not R15: a jump table
	if (((insn & 0x0e000000u) == 0x04000000u ||
	     ((insn & 0x0e000010u) == 0x06000000u && (insn & 0xf) != 15 && (insn & 0xff0u) != 0x060u)) &&
	    rd == 15 && rn != 15 && (insn & 0x01700000u) == 0x01100000u)
		return JK_LDRPC;
	if ((insn & 0x0f300000u) == 0x05100000u && rn == 15 && rd != 15)
		return JK_LIT;   // LDR (B) Rd, [pc, #+-imm12]
	if ((insn & 0x0ffffff0u) == 0x012fff10u)
		return JK_BX;
	// MUL / MLA, no register R15 (HandleMul)
	if ((insn & 0x0fc000f0u) == 0x00000090u && (insn >> 16 & 0xf) != 15 && (insn & 0xf) != 15 &&
	    (insn >> 8 & 0xf) != 15 && (!(insn & INSN_MUL_A) || rd != 15))
		return JK_MUL;
	// LDRH / LDRSH / LDRSB / STRH with an immediate offset, pre-indexed (write-back or not) or post-indexed, Rd and
	// Rn not R15 (HandleHalfWordDT; not LDRD / STRD)
	if ((insn & 0x0e400090u) == 0x00400090u && (insn & 0x60) && ((insn & INSN_SDT_L) || (insn & 0x60) == 0x20) &&
	    rd != 15 && rn != 15 && ((insn & INSN_SDT_P) || !(insn & INSN_SDT_W)))
		return JK_HALF;
	// LDM / STM without the S bit, R15 not the base, the list not empty, R15 in it only for an incrementing LDM (R15
	// loaded last: the slow accesses' R15 before it) (HandleMemBlock)
	if ((insn & 0x0e400000u) == 0x08000000u && rn != 15 && (insn & 0xffff) &&
	    (!(insn & 0x8000) || ((insn & INSN_BDT_L) && (insn & INSN_BDT_U))))
		return JK_BLOCK;
	if ((insn & 0x0e000000u) == 0x0a000000u)
		return JK_B;
	return JK_OTHER;
}


// the block made in s_jbuf into the code memory
static jit_block_fn jit_install(void)
{
	if (s_jused + s_jn > JIT_CODE_SIZE / 4) {   // (full: all of it again)
		extern void rbx_log(const char *fmt, ...);
		rbx_log("arm7 jit: code memory full, cleared");
		jit_flush_all();
		if (s_jn > JIT_CODE_SIZE / 4)
			return NULL;
	}
	uint32_t *dst = s_jcode + s_jused;
	for (unsigned k = 0; k < s_nbl; k++)
		s_jbuf[s_bl_at[k]] |= (s_tramp_at[s_bl_k[k]] - (s_jused + s_bl_at[k]) - 2) & 0x00ffffffu;
	rbx_jit_write_begin();
	memcpy(dst, s_jbuf, s_jn * 4);
	rbx_jit_write_end(dst, s_jn * 4);
	s_jused += s_jn;
	return (jit_block_fn)(void *)dst;
}

// a literal load whose word is in a read-only mapped page (its value cannot change before the code is thrown away)
static int lit_ok(arm7_t *c, uint32_t p, uint32_t insn)
{
	const uint32_t off = insn & 0xfff;
	const uint32_t a = ((insn & INSN_SDT_U) ? p + off : p - off) + 8;
	if (c->mmu_on && !mmu_code_mark(c, a & ~3u))   // (translation on: the word's page marked as code)
		return 0;
	return page_r(c, a & ~3u) && !page_w(c, a & ~3u);
}

// the code memory, once, its trampolines first: push {r12, lr}; icount out; fn (c, r1, r2); icount in; pop {r12, pc}
static int jit_code_init(void)
{
	if (s_jcode)
		return 1;
	if (s_jnone)
		return 0;
	s_jcode = (uint32_t *)rbx_jit_alloc(JIT_CODE_SIZE);
	if (!s_jcode) {
		s_jnone = 1;
		return 0;
	}
	s_chain = (void **)calloc(JIT_CHAINS, sizeof(void *));   // (none: no chaining)
	s_nchain = 0;
	static const void *const fns[6] = { (const void *)jit_ld32, (const void *)jit_ld8, (const void *)jit_st32,
	                                    (const void *)jit_st8, (const void *)jit_ld16, (const void *)jit_st16 };
	s_jn = 0;
	for (int k = 0; k < 6; k++) {   // (8 words each: within JIT_TRAMP)
		s_tramp_at[k] = s_jn;
		E(0xe92d5000u);   // push {r12, lr}
		e_mov_r0_c();
		e_call(fns[k]);
		E(0xe8bd9000u);   // pop {r12, pc}
	}
	rbx_jit_write_begin();
	memcpy(s_jcode, s_jbuf, s_jn * 4);
	rbx_jit_write_end(s_jcode, s_jn * 4);
	s_jused = JIT_TRAMP;
	return 1;
}

// the guest registers an instruction of these kinds reads or writes through the slots (as jit_build takes them), and
// those it writes; other kinds: 0x10000 (the slots are reset there)
static uint32_t jit_uses(uint32_t insn, int kind, uint32_t *defs)
{
	const uint32_t rd = (insn >> 12) & 0xf, rn = (insn >> 16) & 0xf, rm = insn & 0xf;
	uint32_t u = 0, d = 0;
	switch (kind) {
	case JK_DP: {
		const uint32_t op = (insn >> 21) & 0xf;
		if ((op & 0xd) != 0xd)
			u |= 1u << rn;
		if (!(insn & INSN_I))
			u |= 1u << rm;
		if ((op & 0xc) != 0x8)
			d |= 1u << rd;
		break;
	}
	case JK_MUL:
		u |= 1u << rm | 1u << ((insn >> 8) & 0xf);
		if (insn & INSN_MUL_A)
			u |= 1u << rd;
		d |= 1u << rn;
		break;
	case JK_MEM:
	case JK_HALF: {
		const int pre = (insn & INSN_SDT_P) != 0;
		const int wb = pre ? (insn & INSN_SDT_W) != 0 : rd != rn;
		u |= 1u << rn | 1u << rd;
		if (kind == JK_MEM && (insn & 0x02000000u))
			u |= 1u << rm;
		if (wb)
			d |= 1u << rn;
		if (insn & INSN_SDT_L)
			d |= 1u << rd;
		break;
	}
	default:
		*defs = 0;
		return 0x10000u;
	}
	*defs = d;
	return u | d;
}

// translate the block at pc (ARM state, a read-only page): NULL = not now (no room, not translatable)
// an ARM data-processing immediate (imm8 ror 2r) of v: 1 and its field in *e, or 0
static int imm_enc(uint32_t v, uint32_t *e)
{
	for (uint32_t r = 0; r < 16; r++) {
		const uint32_t x = r ? (v << (2 * r) | v >> (32 - 2 * r)) : v;
		if (x < 256) {
			*e = r << 8 | x;
			return 1;
		}
	}
	return 0;
}
// the field of the smallest ARM immediate not below v (a slice check's "left": one larger only ends the stretch at
// its check more often, where the interpreter goes on exactly)
static uint32_t imm_ceil(uint32_t v)
{
	if (v < 256)
		return v;
	uint32_t sh = 2;
	while (((v + (1u << sh) - 1) >> sh) >= 256)
		sh += 2;
	const uint32_t m = (v + (1u << sh) - 1) >> sh;
	return ((32 - sh) / 2) << 8 | m;
}

static jit_block_fn jit_build(arm7_t *c, uint32_t pc)
{
	if (!jit_code_init())
		return NULL;
	if (c->mmu_on && !mmu_code_mark(c, pc))   // (translation on: the page marked as code, its writes watched)
		return NULL;
	const uint8_t *page = page_r(c, pc);
	if (!page || page_w(c, pc))
		return NULL;
	e_begin();
	e_prof_pc(pc);
	s_jthumb = 0;
	s_jloop = !c->idle_skip;
	// (the slice's end, as in Thumb blocks: a stretch of the block runs only when icount covers the most cycles all of
	// it but its last instruction can take (mc), else 1 is returned (at the entry) or the block is left (after an
	// instruction that calls out: the interpreter, a memory access's miss way, whose handlers may end the slice), and
	// the interpreter goes on to the exact end; the checks' immediates (the stretch's cycles) patched at the end)
	unsigned chk_at[JIT_MAX_INSNS + 1], chk_s[JIT_MAX_INSNS + 1], nchk = 0, n = 0;
	unsigned mc[JIT_MAX_INSNS];
	uint8_t checked[JIT_MAX_INSNS];
	chk_at[nchk] = s_jn;
	chk_s[nchk++] = 0;
	E(0xe3550000u);   // cmp r5, #left
	const unsigned entry_b = e_bcond(0xd);   // ble: return 1
	// (the instructions' registers up to the first that resets the slots, for the slots' choice; a loop: the block's
	// data processing, multiplies and single loads / stores end with a branch (not BL) back to pc, the CPU without an
	// idle check: its registers' slots loaded here (head) and the branch goes straight back after them while the
	// slice lasts, the slots put back as they were here)
	s_rc_n = c->arch5 ? 7 : 6;
	s_use_n = 0;
	int loop = 0;   // (the branch's index + 1)
	uint32_t ldefs = 0;
	int first = 1;   // (before anything but the loop's kinds)
	int lblock = 0;   // (the loop has an LDM / STM (not of R15): its slots reset there, none at the head)
	for (uint32_t j = 0, q = pc; j < JIT_MAX_INSNS && (q >> ARM7_PAGE_SHIFT) == (pc >> ARM7_PAGE_SHIFT) &&
	                             (!j || !FAST_AT(c, q)); j++, q += 4) {
		uint32_t w, d;
		memcpy(&w, page + POFS(q), 4);
		const int kd = (w >> 28) == 0xf ? JK_OTHER : jit_kind(w);
		s_use[j] = jit_uses(w, kd, &d);
		if (kd == JK_LIT) {   // (a literal from a read-only page: its register through the slots, jit_build)
			const uint32_t off = w & 0xfff;
			const uint32_t a = (((w & INSN_SDT_U) ? q + off : q - off) + 8) & ~3u;
			if (page_r(c, a) && !page_w(c, a)) {
				d = 1u << ((w >> 12) & 0xf);
				s_use[j] = d;
			}
		}
		s_use_n = (int)j + 1;
		if (!first)
			continue;
		ldefs |= d;
		if (kd == JK_B) {
			uint32_t off = (w & 0x00ffffffu) << 2;
			off = (off & 0x02000000u) ? (off | 0xfc000000u) : off;
			if (!(w & INSN_BL) && q + 8 + off == pc && s_jloop && j > 0)
				loop = (int)j + 1;
		}
		if (kd == JK_BLOCK && !(w & 0x8000u))
			lblock = 1;
		else if (s_use[j] & 0x10000u)
			first = 0;
	}
	int head_g[RC_N];
	unsigned loop_at = 0;
	if (loop) {
		s_cur_i = -1;
		for (int j = 0; j < loop - 1 && !lblock; j++)
			for (int g = 0; g < 15; g++) {
				if (!(s_use[j] & (1u << g)))
					continue;
				int have = 0, nfree = 0;
				for (int k = 0; k < s_rc_n; k++) {
					have |= s_rc_g[k] == g;
					nfree += s_rc_g[k] < 0;
				}
				if (!have && nfree)
					rc_slot(g, 0, 1);
			}
		for (int k = 0; k < s_rc_n; k++) {
			head_g[k] = s_rc_g[k];
			if (s_rc_g[k] >= 0 && (ldefs & (1u << s_rc_g[k])))
				s_rc_dirty |= 1u << k;   // (written in the loop: put back at every way out)
		}
		loop_at = s_jn;
	}
	int hf = 0;   // the host flags hold the guest NZCV (until a call or a compare of the translation)
	uint32_t p = pc;
	unsigned skip = 0;
	unsigned pic = 0;   // (cycles of unconditional data processing not yet taken from r5: taken before anything else)
	// icount -= k after an instruction that calls out (with the condition's not-passed path, one cycle, first), and
	// the stretch's check
#define A_CHK(k) do { 		e_sub_icount(k); 		if (skip) { 			const unsigned over_ = e_bcond(0xe); 			e_patch(skip); 			e_sub_icount(1); 			e_patch(over_); 			skip = 0; 		} 		chk_at[nchk] = s_jn; 		chk_s[nchk++] = (unsigned)i + 1; 		E(0xe3550000u);   /* cmp r5, #left */ 		e_stub(0xd, p + 4); 		checked[i] = 1; 		hf = 0; 	} while (0)
	// the miss way of an access (e_access2: its cycles taken on both ways): an interrupt line raised by a handler (the
	// interpreter's test after the instruction; the fast way reaches no handler)
#define M_CHK() do { \
		e_ldrb(0, OFS_PEND); \
		E(0xe3500000u);   /* cmp r0, #0 */ \
		const unsigned nb_ = e_bcond(0x0);   /* beq: none */ \
		rc_store_dirty(); \
		e_mov_r0_c(); \
		e_imm(1, p + 4); \
		e_call((const void *)jit_irq); \
		e_imm(0, p); \
		e_ret(); \
		e_patch(nb_); \
	} while (0)
	// a single access: an unconditional one's fast way goes on, its cycles joining pic, its miss way made after the
	// block's instructions (jit_cold: it takes all the cycles, and gives them back after its checks, going back with
	// the same pic); a conditional one's miss way after its fast way
#define E_ACC(load_, size_, ar_, vr_, dst_, post_, np_, cyc_) do { \
		if (cond == 0xe) { \
			struct jit_cold *k_ = &s_cold[s_ncold++]; \
			k_->miss = e_access2_fast(load_, size_, ar_, vr_, dst_, post_, np_); \
			k_->back = s_jn; \
			k_->load = (uint8_t)(load_); \
			k_->size = (uint8_t)(size_); \
			k_->ar = (uint8_t)(ar_); \
			k_->vr = (uint8_t)(vr_); \
			k_->dst = (uint8_t)(dst_); \
			k_->npost = (uint8_t)(np_); \
			memcpy(k_->post, post_, sizeof(uint32_t) * (size_t)(np_)); \
			k_->pend = pic; \
			k_->cyc = (cyc_); \
			k_->p = p; \
			k_->i = i; \
			memcpy(k_->rc_g, s_rc_g, sizeof(s_rc_g)); \
			k_->rc_dirty = s_rc_dirty; \
			pic += (cyc_); \
		} else { \
			const unsigned done_ = e_access2(load_, size_, ar_, vr_, dst_, post_, np_, 0); \
			M_CHK(); \
			S_CHK_MISS(); \
			e_patch(done_); \
		} \
		hf = 0; \
	} while (0)
	// then on the miss way (its cycles taken): the slice's check, a handler having perhaps ended the slice. The fast
	// way, reaching no handler, does not end the stretch: its cycles (mc) are in the stretch's check
#define S_CHK_MISS() do { \
		chk_at[nchk] = s_jn; \
		chk_s[nchk++] = (unsigned)i + 1; \
		E(0xe3550000u);   /* cmp r5, #left */ \
		e_stub(0xd, p + 4); \
	} while (0)
	for (int i = 0; i < JIT_MAX_INSNS; i++, p += 4) {
		s_ipc = p;
		s_cur_i = i;
		if ((p >> ARM7_PAGE_SHIFT) != (pc >> ARM7_PAGE_SHIFT) || (i && !jit_room()) ||
		    (i && FAST_AT(c, p))) {   // (the page's end, the buffer, a driver's routine)
			if (pic)
				e_sub_icount(pic);
			pic = 0;
			rc_flush();
			e_exit(p);
			break;
		}
		n = (unsigned)i + 1;
		mc[i] = 0;
		checked[i] = 0;
		uint32_t insn;
		memcpy(&insn, page + POFS(p), 4);
		const uint32_t cond = insn >> 28;
		// (and an unconditional single access's cycles too: e_acc_end)
		if (pic && (cond != 0xe || (jit_kind(insn) != JK_DP && jit_kind(insn) != JK_MEM && jit_kind(insn) != JK_HALF) ||
		            pic > 200)) {
			e_sub_icount(pic);
			pic = 0;
		}
		if (cond == 0xf && !c->arch5) {   // (never: archRev 4; archRev 5 runs it: jit_interp)
			e_sub_icount(1);
			mc[i] = 1;
			if (i == JIT_MAX_INSNS - 1) {
				rc_flush();
				e_exit(p + 4);
			}
			continue;
		}
		const int kind = cond == 0xf ? JK_OTHER : jit_kind(insn);
		// (data processing and multiplies work on the guest registers in host r7-r11 (rc_*), taken before the
		// condition's branch so both ways leave the same registers there; anything else: put back and forgotten)
		uint32_t ha = 0, hb = 0, hc = 0, hd = 0;
		int lit = 0;   // (a literal load translated: lit_ok)
		if (kind == JK_DP) {
			const uint32_t op = (insn >> 21) & 0xf;
			unsigned pin = 0;
			if ((op & 0xd) != 0xd)
				ha = rc_get((int)((insn >> 16) & 0xf), &pin);
			if (!(insn & INSN_I))
				hb = rc_get((int)(insn & 0xf), &pin);
			if ((op & 0xc) != 0x8)
				hd = cond == 0xe ? rc_def((int)((insn >> 12) & 0xf), &pin) : rc_mod((int)((insn >> 12) & 0xf), &pin);
		} else if (kind == JK_MUL) {
			unsigned pin = 0;
			ha = rc_get((int)(insn & 0xf), &pin);
			hb = rc_get((int)((insn >> 8) & 0xf), &pin);
			if (insn & INSN_MUL_A)
				hc = rc_get((int)((insn >> 12) & 0xf), &pin);
			hd = cond == 0xe ? rc_def((int)((insn >> 16) & 0xf), &pin) : rc_mod((int)((insn >> 16) & 0xf), &pin);
		} else if (kind == JK_MEM || kind == JK_HALF) {
			const int rn = (int)((insn >> 16) & 0xf), rd = (int)((insn >> 12) & 0xf);
			const int pre = (insn & INSN_SDT_P) != 0, load = (insn & INSN_SDT_L) != 0;
			const int wb = pre ? (insn & INSN_SDT_W) != 0 : rd != rn;   // (HandleMemSingle, HandleHalfWordDT)
			unsigned pin = 0;
			ha = wb ? rc_mod(rn, &pin) : rc_get(rn, &pin);
			if (kind == JK_MEM && (insn & 0x02000000u))
				hb = rc_get((int)(insn & 0xf), &pin);
			hd = !load ? rc_get(rd, &pin) : cond == 0xe ? rc_def(rd, &pin) : rc_mod(rd, &pin);
		} else if (kind == JK_LDRPC) {
			unsigned pin = 0;
			ha = rc_get((int)((insn >> 16) & 0xf), &pin);
			if (insn & 0x02000000u)
				hb = rc_get((int)(insn & 0xf), &pin);
		} else if (kind == JK_DPPC) {
			const uint32_t op = (insn >> 21) & 0xf;
			unsigned pin = 0;
			if ((op & 0xd) != 0xd && ((insn >> 16) & 0xf) != 15)
				ha = rc_get((int)((insn >> 16) & 0xf), &pin);
			if (!(insn & INSN_I))
				hb = rc_get((int)(insn & 0xf), &pin);
		} else if (kind == JK_LIT && (lit = lit_ok(c, p, insn)) != 0) {
			unsigned pin = 0;
			hd = cond == 0xe ? rc_def((int)((insn >> 12) & 0xf), &pin) : rc_mod((int)((insn >> 12) & 0xf), &pin);
		} else if (!(loop && i == loop - 1)) {   // (a loop's branch: its slots kept)
			rc_flush();
			rc_reset();
		}
		if (c->hook_eat && p == c->hook_pc) {   // (arm7_run: before the instruction)
			e_imm(1, (uint32_t)c->hook_eat);
			E(0xe0455001u);   // sub r5, r5, r1
			mc[i] += (unsigned)c->hook_eat;
		}
		skip = 0;
		if (cond != 0xe && cond != 0xf) {   // the condition: not passed -> one cycle (icount += 2 - 3)
			if (!hf)
				e_flags_in();
			hf = 1;
			skip = e_bcond(cond ^ 1);
		}
		int end = 0;
		if (kind == JK_DP) {
			const uint32_t op = (insn >> 21) & 0xf;
			const int has_rn = (op & 0xd) != 0xd, s = (insn & INSN_S) != 0;
			const int reg = !(insn & INSN_I);
			// (the guest flags in when the result or the flags out take some: carry in (ADC / SBC / RSC, RRX), and
			// a logical S op's C (no shift) and V; an arithmetic S op sets all four)
			const int arith = op == 2 || op == 3 || op == 4 || op == 10 || op == 11;
			const int need = op == 5 || op == 6 || op == 7 || (reg && (insn & 0xff0u) == 0x060u) || (s && !arith);
			if (cond == 0xe && need && !hf) {
				e_flags_in();
				hf = 1;
			}
			uint32_t h = 0xe0000000u | (insn & 0x0ff00fffu);
			h &= ~(0xfu << 16 | 0xfu << 12);
			h |= ha << 16 | hd << 12;   // (0 where the instruction has none)
			(void)has_rn;
			if (reg)
				h = (h & ~0xfu) | hb;
			E(h);   // <op>{s} hd, ha, op2
			if (s) {
				e_flags_out();
				hf = 1;
			}
			if (cond == 0xe)   // (HandleALU: += 2, register operand -= 1; then -= 3)
				pic += reg ? 2 : 1;
			else
				e_sub_icount(reg ? 2 : 1);
			mc[i] += reg ? 2 : 1;
		} else if (kind == JK_DPPC) {
			// (HandleALU, Rd = R15, S clear: the result to R15 as it is, 2 more cycles; the block ends, going on in the
			// new pc's block when there is one: e_ind)
			const uint32_t op = (insn >> 21) & 0xf;
			const int reg = !(insn & INSN_I);
			uint32_t hn = ha;
			if ((op & 0xd) != 0xd && ((insn >> 16) & 0xf) == 15) {
				e_imm(1, p + 8);
				hn = 1;
			}
			const int need = op == 5 || op == 6 || op == 7 || (reg && (insn & 0xff0u) == 0x060u);
			if (cond == 0xe && need && !hf) {
				e_flags_in();
				hf = 1;
			}
			uint32_t h = 0xe0000000u | (insn & 0x0ff00fffu);
			h &= ~(0xfu << 16 | 0xfu << 12);
			h |= hn << 16;   // (Rd: r0)
			if (reg)
				h = (h & ~0xfu) | hb;
			E(h);   // <op> r0, hn, op2
			e_str(0, OFS_R(15));
			rc_store_dirty();
			e_sub_icount(reg ? 4 : 3);
			e_ind(p);
			end = 1;
		} else if (kind == JK_LDRPC) {
			// (HandleMemSingle, LDR R15: the word to R15, archRev 5's bit 0 enters Thumb; 2 more cycles than a load;
			// the interrupt test with the new pc; the block ends, going on in the new pc's block: e_ind)
			if (insn & 0x02000000u) {
				E(0xe1a02000u | (insn & 0xff0u) | hb);   // mov r2, hm, <shift> #n
				E(((insn & INSN_SDT_U) ? 0xe0801002u : 0xe0401002u) | ha << 16);   // add / sub r1, ha, r2
			} else if (insn & 0xfff) {
				e_imm(2, insn & 0xfff);
				E(((insn & INSN_SDT_U) ? 0xe0801002u : 0xe0401002u) | ha << 16);   // add / sub r1, ha, r2
			} else
				E(0xe1a01000u | ha);   // mov r1, ha
			e_mov_r0_c();
			e_access(1, 4);
			e_str(0, OFS_R(15));
			rc_store_dirty();
			if (c->arch5) {
				E(0xe3100001u);   // tst r0, #1
				const unsigned t = e_bcond(0x0);   // beq
				e_mov_r0_c();
				e_call((const void *)jit_tfix);
				e_patch(t);
			}
			e_ldrb(0, OFS_PEND);
			E(0xe3500000u);   // cmp r0, #0
			const unsigned bp = e_bcond(0x0);   // beq: none
			e_mov_r0_c();
			e_ldr(1, OFS_R(15));
			e_call((const void *)jit_irq);
			e_sub_icount(5);
			e_imm(0, p);
			e_ret();
			e_patch(bp);
			e_sub_icount(5);
			e_ind(p);
			end = 1;
		} else if (kind == JK_MEM) {
			// (HandleMemSingle: pre-indexed with write-back sets Rn before the access; post-indexed takes Rn as the
			// address and adds the offset after, unless a load wrote Rn)
			// (Rn in ha, Rm in hb, Rd in hd: rc_*. The offset in r2; a post-indexed write-back (Rd not Rn) done before
			// the access: nothing reads Rn after the address)
			const uint32_t rn = (insn >> 16) & 0xf, rd = (insn >> 12) & 0xf;
			const int regoff = (insn & 0x02000000u) != 0;
			const uint32_t off = regoff ? 1u : insn & 0xfff;
			const int pre = (insn & INSN_SDT_P) != 0, wb = pre && (insn & INSN_SDT_W);
			const int load = (insn & INSN_SDT_L) != 0;
			uint32_t ienc = 0;   // (an immediate offset as an ARM immediate: no r2)
			const int imm = !regoff && off && imm_enc(off, &ienc);
			const uint32_t addop = (insn & INSN_SDT_U) ? 0x00800000u : 0x00400000u;   // (add / sub)
			uint32_t post[2];
			int np = 0;
			if (regoff)
				E(0xe1a02000u | (insn & 0xff0u) | hb);   // mov r2, hm, <shift> #n
			else if (off && !imm)
				e_imm(2, off);
			uint32_t ar = ha;   // (the address: Rn's register itself when nothing changes it first)
			if (pre && off) {
				if (imm)
					E(0xe2001000u | addop | ha << 16 | ienc);   // add / sub r1, ha, #off
				else
					E(0xe0001002u | addop | ha << 16);   // add / sub r1, ha, r2
				ar = 1;
			} else if (!pre && rd != rn && off && !imm) {
				E(0xe1a01000u | ha);   // mov r1, ha
				ar = 1;
			}
			if (wb && ar == 1)
				E(0xe1a00001u | ha << 12);   // mov ha, r1
			if (!pre && rd != rn && off) {   // post-indexed write-back (an immediate one after the access, both ways)
				if (imm)
					post[np++] = 0xe2000000u | addop | ha << 16 | ha << 12 | ienc;   // add / sub ha, ha, #off
				else
					E(0xe0000002u | addop | ha << 16 | ha << 12);   // add / sub ha, ha, r2
			}
			uint32_t vr = hd;
			if (!load && !s_jloop) {
				E(0xe1a02000u | hd);   // mov r2, hd
				vr = 2;
			}
			if (cond != 0xe)
				post[np++] = 0xe2455000u | (load ? 3u : 2u);   // sub r5, r5, #cycles
			mc[i] += load ? 3 : 2;
			E_ACC(load, (insn & INSN_SDT_B) ? 1 : 4, ar, vr, hd, post, np, load ? 3u : 2u);
		} else if (kind == JK_MUL) {
			// (HandleMul: icount -= 1 + mul_cycles(|Rs|), MLA one more; through jit_interp's -= 3 after its += 3)
			const int acc = (insn & INSN_MUL_A) != 0;
			if ((insn & INSN_S) && cond == 0xe && !hf)
				e_flags_in();   // (C and V kept)
			// (|Rs| into r1 before Rd is written; then one cycle for each of 0x100, 0x10000, 0x1000000 it reaches:
			// (31 - clz(|Rs| | 0xff)) >> 3, the flags untouched)
			E(0xe0201fc0u | hb << 16 | hb);   // eor r1, hs, hs, asr #31
			E(0xe0411fc0u | hb);              // sub r1, r1, hs, asr #31
			if (acc)
				E(0xe0200090u | (insn & INSN_S) | hd << 16 | hc << 12 | hb << 8 | ha);   // mla{s} hd, hm, hs, hn
			else
				E(0xe0000090u | (insn & INSN_S) | hd << 16 | hb << 8 | ha);   // mul{s} hd, hm, hs
			if (insn & INSN_S)
				e_flags_out();
			E(0xe38110ffu);   // orr r1, r1, #0xff
			E(0xe16f1f11u);   // clz r1, r1
			E(0xe261101fu);   // rsb r1, r1, #31
			E(0xe04551a1u);   // sub r5, r5, r1, lsr #3
			e_sub_icount(2 + acc);
			mc[i] += 5 + acc;
			hf = 0;
		} else if (kind == JK_HALF) {
			// (HandleHalfWordDT: pre-indexed with write-back sets Rn before the access; post-indexed takes Rn as the
			// address and adds the offset after, unless Rd is Rn; LDRSH reads the halfword at the even address, an
			// odd one giving its high byte sign-extended before archRev 5)
			const uint32_t off = ((insn >> 4) & 0xf0) | (insn & 0xf), rn = (insn >> 16) & 0xf, rd = (insn >> 12) & 0xf;
			const int pre = (insn & INSN_SDT_P) != 0, wb = pre && (insn & INSN_SDT_W), load = (insn & INSN_SDT_L) != 0;
			const uint32_t sh = insn & 0x60;
			// (the address: Rn's register itself unless an offset is added first or LDRSH clears its bit 0; the
			// post-indexed write-back after the access on both ways: Rn's register is not Rd's then)
			uint32_t ar = ha;
			if (pre && off) {
				E(((insn & INSN_SDT_U) ? 0xe2801000u : 0xe2401000u) | ha << 16 | off);   // add / sub r1, ha, #off
				ar = 1;
			} else if (load && sh == 0x60) {
				E(0xe1a01000u | ha);   // mov r1, ha
				ar = 1;
			}
			if (wb && ar == 1)
				E(0xe1a00001u | ha << 12);   // mov ha, r1
			const int odd4 = load && sh == 0x60 && !c->arch5;   // (archRev 4 LDRSH: the address's bit 0 kept in r6)
			if (odd4)
				E(0xe1a06001u);   // mov r6, r1
			if (load && sh == 0x60)
				E(0xe3c11001u);   // bic r1, r1, #1
			uint32_t vr = hd;
			if (!load && !s_jloop) {
				E(0xe1a02000u | hd);   // mov r2, hd
				vr = 2;
			}
			uint32_t post[5];
			int np = 0;
			if (load) {
				if (sh == 0x60) {
					post[np++] = 0xe6bf0070u | hd << 12 | hd;   // sxth hd, hd
					if (odd4) {
						post[np++] = 0xe3160001u;   // tst r6, #1
						post[np++] = 0x11a00440u | hd << 12 | hd;   // asrne hd, hd, #8
					}
				} else if (sh == 0x40)
					post[np++] = 0xe6af0070u | hd << 12 | hd;   // sxtb hd, hd
			}
			if (!pre && rd != rn && off)   // post-indexed write-back
				post[np++] = ((insn & INSN_SDT_U) ? 0xe2800000u : 0xe2400000u) | ha << 16 | ha << 12 | off;   // add / sub ha, ha, #off
			if (cond != 0xe)
				post[np++] = 0xe2455000u | (load ? 3u : 2u);   // sub r5, r5, #cycles (LDRH 3, STRH 2)
			mc[i] += load ? 3 : 2;
			E_ACC(load, sh == 0x40 ? 1 : 2, ar, vr, hd, post, np, load ? 3u : 2u);
		} else if (kind == JK_BLOCK && s_nbl + s_ncold + 20 < JIT_NBL &&
		           s_jn + s_ncold * JIT_COLD_WORDS + 16 * 36 + 128 < JIT_BUF_WORDS) {
			// (HandleMemBlock: the words in order at consecutive addresses, LDM's address word aligned first; the
			// registers of the current mode; write-back after, LDM's only when the base is not in the list; LDM
			// n + 2 cycles, STM n + 1)
			const uint32_t rb = (insn >> 16) & 0xf, pat = insn & 0xffff;
			const int load = (insn & INSN_BDT_L) != 0, up = (insn & INSN_BDT_U) != 0, pre = (insn & INSN_BDT_P) != 0;
			int n = 0;
			for (uint32_t q = pat; q; q &= q - 1)
				n++;
			e_ldr(6, OFS_R(rb));
			if (load) {
				E(0xe3c66003u);   // bic r6, r6, #3
				if (pre)
					E(up ? 0xe2866004u : 0xe2466004u);   // add / sub r6, r6, #4 (IB; DB)
			} else {
				int32_t first = up ? (pre ? 4 : 0) : (pre ? -4 * n : 4 - 4 * n);
				if (first > 0)
					E(0xe2866000u | (uint32_t)first);   // add r6, r6, #first
				else if (first < 0)
					E(0xe2466f00u | (uint32_t)(-first / 4));   // sub r6, r6, #-first (imm8 / 4, ror 30)
			}
			const int down = load && !up;   // (LDM decrementing: the highest register first, from the top)
			const int wback = (insn & INSN_BDT_W) && !(load && ((pat >> rb) & 1));
			const uint32_t cyc = load ? (uint32_t)n + 2 : (uint32_t)n + 1;
			// the fast way: all the words in one page of the page cache (a word-aligned STM's when the idle check does
			// not count the writes): one lookup, the words straight between the page and the registers
			unsigned fdone = 0;
			const int fast = load || s_jloop;
			if (fast) {
				unsigned sb[3];
				int nsb = 0;
				const uint32_t tofs = load ? OFS_TLBR : OFS_TLBW;
				E(0xe7e8c556u);   // ubfx r12, r6, #10, #9 (ARM7_TLB_N)
				E(0xe084c20cu);   // add r12, r4, r12, lsl #4
				E(0xe59c0000u | tofs);   // ldr r0, [r12, #tag]
				E(0xe1500526u);   // cmp r0, r6, lsr #10
				if (!load)
					E(0x03160003u);   // tsteq r6, #3
				sb[nsb++] = e_bcond(0x1);   // bne
				E(0xe7e90056u);   // ubfx r0, r6, #0, #10
				if (!down) {
					E(0xe3500f00u | ((0x400u - 4u * (uint32_t)n) >> 2));   // cmp r0, #0x400 - 4n
					sb[nsb++] = e_bcond(0x8);   // bhi
				} else {
					E(0xe3500000u | (4u * (uint32_t)n - 4u));   // cmp r0, #4n - 4
					sb[nsb++] = e_bcond(0x3);   // blo
				}
				E(0xe59c3000u | (tofs + 4));   // ldr r3, [r12, #mem]
				E(0xe0833006u);   // add r3, r3, r6 (mem: the page's host address less its guest address)
				if (down) {
					uint32_t j = 0;
					for (int k = 0; k < 16; k++) {
						const int r = 15 - k;
						if (!((pat >> r) & 1))
							continue;
						E(0xe5130000u | 4u * j);   // ldr r0, [r3, #-4j]
						e_str(0, OFS_R(r));
						j++;
					}
				} else {
					// (upward, the registers' words in their order: four at a time through r0-r2, r12, r3 moving on)
					static const uint32_t hr[4] = { 0, 1, 2, 12 };
					int gr[4], ng = 0, left = n;
					for (int k = 0; k < 16; k++) {
						if (!((pat >> k) & 1))
							continue;
						gr[ng++] = k;
						left--;
						if (ng < 4 && left)
							continue;
						uint32_t list = 0;
						for (int g = 0; g < ng; g++)
							list |= 1u << hr[g];
						const uint32_t wb3 = left ? 0x00200000u : 0;   // (r3! while words are left)
						if (load) {
							E(0xe8930000u | wb3 | list);   // ldmia r3{!}, {...}
							for (int g = 0; g < ng; g++)
								e_str((int)hr[g], OFS_R(gr[g]));
						} else {
							for (int g = 0; g < ng; g++)
								e_ldr((int)hr[g], OFS_R(gr[g]));
							E(0xe8830000u | wb3 | list);   // stmia r3{!}, {...}
						}
						ng = 0;
					}
				}
				if (wback) {
					e_ldr(0, OFS_R(rb));
					E((up ? 0xe2800f00u : 0xe2400f00u) | (uint32_t)n);   // add / sub r0, r0, #4n
					e_str(0, OFS_R(rb));
				}
				if (!(pat & 0x8000))
					e_sub_icount(cyc);
				fdone = e_bcond(0xe);
				for (int k = 0; k < nsb; k++)
					e_patch(sb[k]);
			}
			if (fast) {   // (else the words one at a time: a call of jit_blk, out of the fast way's code)
				e_mov_r0_c();
				E(0xe1a01006u);   // mov r1, r6
				e_imm(2, pat | (load ? 1u << 16 : 0) | (down ? 1u << 17 : 0) | (!s_jloop ? 1u << 18 : 0));
				e_imm(3, s_ipc);
				e_call((const void *)jit_blk);
			} else
				for (int k = 0; k < 16; k++) {
					const int r = down ? 15 - k : k;
					if (!((pat >> r) & 1))
						continue;
					E(0xe1a01006u);   // mov r1, r6
					e_mov_r0_c();
					e_ldr(2, OFS_R(r));
					e_access(0, 4);
					E(0xe2866004u);   // add r6, r6, #4
				}
			if (wback) {
				e_ldr(0, OFS_R(rb));
				E((up ? 0xe2800f00u : 0xe2400f00u) | (uint32_t)n);   // add / sub r0, r0, #4n
				e_str(0, OFS_R(rb));
			}
			if (fast && !(pat & 0x8000)) {
				e_sub_icount(cyc);
				mc[i] += cyc;
				M_CHK();
				S_CHK_MISS();
				e_patch(fdone);
				hf = 0;
			} else if (pat & 0x8000) {
				if (fast)
					e_patch(fdone);
				// (R15 loaded, the whole word: archRev 5's bit 0 enters Thumb; 2 more cycles; the interrupt test with
				// the new pc; the block ends, going on in the new pc's block when there is one: e_ind)
				if (c->arch5) {
					e_ldr(0, OFS_R(15));
					E(0xe3100001u);   // tst r0, #1
					const unsigned t = e_bcond(0x0);   // beq
					e_mov_r0_c();
					e_call((const void *)jit_tfix);
					e_patch(t);
				}
				e_ldrb(0, OFS_PEND);
				E(0xe3500000u);   // cmp r0, #0
				const unsigned bp = e_bcond(0x0);   // beq: none
				e_mov_r0_c();
				e_ldr(1, OFS_R(15));
				e_call((const void *)jit_irq);
				e_sub_icount(n + 4);
				e_imm(0, p);
				e_ret();
				e_patch(bp);
				e_sub_icount(n + 4);
				e_ind(p);
				end = 1;
			} else {
			e_ldrb(0, OFS_PEND);
			E(0xe3500000u);   // cmp r0, #0
			const unsigned b = e_bcond(0x0);   // beq: none
			e_mov_r0_c();
			e_imm(1, p + 4);
			e_call((const void *)jit_irq);
			e_sub_icount(load ? n + 2 : n + 1);
			e_imm(0, p);
			e_ret();
			e_patch(b);
			A_CHK(load ? n + 2 : n + 1);
			}
		} else if (kind == JK_B) {
			uint32_t off = (insn & 0x00ffffffu) << 2;
			off = (off & 0x02000000u) ? (off | 0xfc000000u) : off;
			if (insn & INSN_BL) {
				e_imm(0, p + 4);
				e_str(0, OFS_R(14));
			}
			e_sub_icount(3);
			mc[i] += 3;
			if (loop && i == loop - 1) {
				// (the loop's branch: back to the head while the first stretch's cycles are left (the entry's check),
				// the slots that differ from the head's put back and loaded again; else out as any branch)
				chk_at[nchk] = s_jn;
				chk_s[nchk++] = 0;
				E(0xe3550000u);   // cmp r5, #left
				const unsigned ex = e_bcond(0xd);   // ble
				// (a register the head has in another slot moves there: it is dirty there too when written in the
				// loop; one the head does not have is put back when dirty; the rest loaded. The moves in an order that
				// reads each slot before it is overwritten, a cycle broken through r0)
				int src[RC_N];   // (per slot: the slot its head register comes from, -1 memory, -2 nothing to do)
				for (int k = 0; k < s_rc_n; k++) {
					src[k] = -2;
					if (s_rc_g[k] == head_g[k])
						continue;
					int inhead = 0;
					for (int j = 0; j < s_rc_n; j++)
						inhead |= s_rc_g[k] >= 0 && head_g[j] == s_rc_g[k];
					if (s_rc_g[k] >= 0 && !inhead && (s_rc_dirty & (1u << k)))
						e_str((int)rc_h(k), OFS_R(s_rc_g[k]));
					if (head_g[k] < 0)
						continue;
					src[k] = -1;
					for (int j = 0; j < s_rc_n; j++)
						if (s_rc_g[j] == head_g[k])
							src[k] = j;
				}
				uint32_t src_h[RC_N];
				for (int k = 0; k < s_rc_n; k++)
					src_h[k] = src[k] >= 0 ? rc_h(src[k]) : 0;
				for (int left_n = s_rc_n; left_n > 0;) {
					int did = 0;
					for (int k = 0; k < s_rc_n; k++) {
						if (src[k] < 0)
							continue;
						int read_later = 0;   // (slot k still the source of a move not done)
						for (int j = 0; j < s_rc_n; j++)
							read_later |= j != k && src[j] >= 0 && src_h[j] == rc_h(k);
						if (read_later)
							continue;
						E(0xe1a00000u | rc_h(k) << 12 | src_h[k]);   // mov hk, hsrc
						src[k] = -2;
						did = 1;
					}
					left_n = 0;
					for (int k = 0; k < s_rc_n; k++)
						left_n += src[k] >= 0;
					if (left_n && !did) {   // (a cycle: one source through r0)
						for (int k = 0; k < s_rc_n; k++)
							if (src[k] >= 0) {
								E(0xe1a00000u | src_h[k]);   // mov r0, hsrc
								const uint32_t old = src_h[k];
								for (int j = 0; j < s_rc_n; j++)
									if (src[j] >= 0 && src_h[j] == old)
										src_h[j] = 0;
								break;
							}
					}
				}
				for (int k = 0; k < s_rc_n; k++)
					if (src[k] == -1)
						e_ldr((int)rc_h(k), OFS_R(head_g[k]));
				E(0xea000000u | ((loop_at - s_jn - 2) & 0x00ffffffu));   // b head
				e_patch(ex);
				rc_store_dirty();   // (the not-taken way puts them back too: the end below)
			}
			e_chain(p + 8 + off, p);   // (returned: the branch's pc, for the idle check)
			end = 1;   // (a conditional one too, after its not-taken path: one basic block a block)
		} else if (kind == JK_BX) {
			e_mov_r0_c();
			e_imm(1, insn & 0xf);
			e_call((const void *)jit_bx);
			e_sub_icount(3);
			e_ind(p);   // (p returned when it goes back: for the idle check)
			end = cond == 0xe;
		} else if (lit) {
			// a literal from the read-only page: its value now (RD32 / RD8 of a mapped page: no side effect), into
			// Rd's slot
			const uint32_t off = insn & 0xfff;
			const uint32_t a = ((insn & INSN_SDT_U) ? p + off : p - off) + 8;
			e_imm((int)hd, (insn & INSN_SDT_B) ? RD8(c, a) : RD32(c, a));
			e_sub_icount(3);
			mc[i] += 3;
		} else {
			e_mov_r0_c();
			e_imm(1, insn);
			e_imm(2, p);
			e_call((const void *)jit_interp);
			E(0xe3500000u);   // cmp r0, #0
			const unsigned b = e_bcond(0x1);   // bne: on to pc + 4
			e_imm(0, p);      // (returned: this instruction's pc, for the idle check)
			e_ret();
			e_patch(b);
			A_CHK(0);   // (jit_interp took the cycles)
		}
		if (skip) {   // (the condition failed: one cycle, on to the next)
			const unsigned over = e_bcond(0xe);
			e_patch(skip);
			e_sub_icount(1);
			e_patch(over);
			if (mc[i] < 1)
				mc[i] = 1;
		}
		if (end) {
			if (cond != 0xe) {
				rc_flush();
				e_exit(p + 4);   // (the condition failed: on after the branch, in another block)
			}
			break;
		}
		if (i == JIT_MAX_INSNS - 1) {
			if (pic)
				e_sub_icount(pic);
			pic = 0;
			rc_flush();
			e_exit(p + 4);
		}
	}
	// the unconditional accesses' miss ways (jit_cold)
	for (unsigned k = 0; k < s_ncold; k++) {
		const struct jit_cold *o = &s_cold[k];
		const uint32_t p = o->p;   // (M_CHK, S_CHK_MISS: the instruction's)
		const int i = o->i;
		memcpy(s_rc_g, o->rc_g, sizeof(s_rc_g));
		s_rc_dirty = o->rc_dirty;
		s_ipc = p;
		e_patch(o->miss);
		e_access2_miss(o->load, o->size, o->ar, o->vr, o->dst, o->post, o->npost, o->pend);
		e_sub_icount(o->cyc);
		M_CHK();
		S_CHK_MISS();
		E(0xe2855000u | (o->pend + o->cyc));   // add r5, r5, #(pic + cycles)
		E(0xea000000u | ((o->back - s_jn - 2) & 0x00ffffffu));   // b back
	}
#undef A_CHK
#undef M_CHK
#undef S_CHK_MISS
#undef E_ACC
	for (unsigned k = 0; k < nchk; k++) {   // (r5 > left: no instruction of the stretch but its last ends the slice)
		unsigned left = 0;
		for (unsigned j = chk_s[k]; j + 1 < n && !checked[j]; j++)
			left += mc[j];
		s_jbuf[chk_at[k]] |= imm_ceil(left);
	}
	e_patch(entry_b);
	E(0xe3a00001u);   // mov r0, #1 (not run)
	e_ret();
	e_finish();
	return jit_install();
}

// ---- Thumb blocks ----
// a literal word of a read-only mapped page (its value cannot change before the code is thrown away)
static int ro_word(arm7_t *c, uint32_t a)
{
	if (c->mmu_on && !mmu_code_mark(c, a & ~3u))
		return 0;
	return page_r(c, a & ~3u) && !page_w(c, a & ~3u);
}

// a Thumb block (the same rules as jit_build; every Thumb instruction costs 3 cycles).
// The guest flags stay in the host's between instructions (fd: not yet in the guest cpsr) and the cycles of the
// instructions that cannot end the slice are taken together (pend): both are put back before anything that can see
// them (a memory access, a call, a slice check, a branch, the block's end), so every access, call and exit sees the
// same icount and cpsr as the interpreter. The registers: rc_* above
static jit_block_fn jit_build_thumb(arm7_t *c, uint32_t pc)
{
	if (c->mmu_on && !mmu_code_mark(c, pc))   // (translation on: the page marked as code, its writes watched)
		return NULL;
	const uint8_t *page = page_r(c, pc);
	if (!page || page_w(c, pc))
		return NULL;
	s_rc_n = 5;
	s_use_n = 0;
	e_begin();
	e_prof_pc(pc | 1);
	rc_reset();
	// (the slice's end: a block runs only when icount covers all of it but its last instruction, else 1 is returned and
	// the interpreter goes on; inside, the count is checked only after what can take more cycles: memory, the
	// interpreter, the hook. The checks' immediates (cycles left after) patched at the end)
	unsigned chk_at[JIT_MAX_INSNS + 1], chk_i[JIT_MAX_INSNS + 1], nchk = 0, n = 0;
	chk_at[nchk] = s_jn;
	chk_i[nchk++] = (unsigned)-1;
	E(0xe3550000u);   // cmp r5, #left
	const unsigned entry_b = e_bcond(0xd);   // ble: return 1
	int hf = 0;        // the host flags hold the guest NZCV
	int fd = 0;        // ... and the guest cpsr does not yet
	unsigned pend = 0; // cycles not yet taken from r5
	int blh_i = -2;    // the last BL (hi) in this block, and its LR
	uint32_t blh_lr = 0;
	s_jthumb = 1;
	s_jloop = !c->idle_skip;
#define T_FLAGS() do { if (fd) { e_flags_out(); fd = 0; } } while (0)
#define T_CYC() do { if (pend) { e_sub_icount(pend); pend = 0; } } while (0)
#define T_SYNC() do { T_FLAGS(); T_CYC(); } while (0)
#define T_FIN() do { if (!hf) e_flags_in(); } while (0)
	uint32_t p = pc;
	for (int i = 0; i < JIT_MAX_INSNS; i++, p += 2) {
		s_ipc = p;
		if ((p >> ARM7_PAGE_SHIFT) != (pc >> ARM7_PAGE_SHIFT) || (i && !jit_room()) ||
		    (i && FAST_AT(c, p))) {   // (the page's end, the buffer, a driver's routine)
			T_SYNC();
			rc_flush();
			e_exit(p);
			break;
		}
		uint16_t op16;
		memcpy(&op16, page + POFS(p), 2);
		const uint32_t op = op16;
		n = (unsigned)i + 1;
		int chk = 0;
		unsigned pin = 0;
		if (c->hook_eat && p == c->hook_pc) {
			e_imm(1, (uint32_t)c->hook_eat);
			E(0xe0455001u);   // sub r5, r5, r1 (no flags)
			chk = 1;
		}
		const uint32_t top = op >> 11;   // (5 bits)
		const uint32_t hi = (op >> 6) & 0xf;   // (hi register operations)
		const uint32_t hrd = (op & 7) + ((hi & 2) ? 8 : 0), hrs = ((op >> 3) & 7) + ((hi & 1) ? 8 : 0);
		const int r_d = (int)(op & 7), r_s = (int)((op >> 3) & 7), r_n = (int)((op >> 6) & 7), r_8 = (int)((op >> 8) & 7);
		int done = 1, end = 0;
		if (top <= 2) {   // LSL / LSR / ASR #imm (thumb_exec tg00 / tg01_0)
			const uint32_t sh = (op >> 6) & 0x1f;
			T_FIN();
			const uint32_t hs = rc_get(r_s, &pin), hd = rc_def(r_d, &pin);
			E(0xe1b00000u | hd << 12 | sh << 7 | top << 5 | hs);   // movs hd, hs, lsl/lsr/asr #n (#0: none / 32 / 32)
			hf = fd = 1;
		} else if (top == 3) {   // ADD / SUB Rd, Rs, Rn / #imm3
			const uint32_t hs = rc_get(r_s, &pin);
			if (op & 0x0400) {
				const uint32_t hd = rc_def(r_d, &pin);
				E(((op & 0x0200) ? 0xe2500000u : 0xe2900000u) | hs << 16 | hd << 12 | (uint32_t)r_n);   // subs / adds hd, hs, #n
			} else {
				const uint32_t hn = rc_get(r_n, &pin), hd = rc_def(r_d, &pin);
				E(((op & 0x0200) ? 0xe0500000u : 0xe0900000u) | hs << 16 | hd << 12 | hn);   // subs / adds hd, hs, hn
			}
			hf = fd = 1;
		} else if (top >= 4 && top <= 7) {   // MOV / CMP / ADD / SUB Rd, #imm8
			const uint32_t imm = op & 0xff;
			if (top == 4) {
				T_FIN();
				const uint32_t hd = rc_def(r_8, &pin);
				E(0xe3b00000u | hd << 12 | imm);   // movs hd, #imm (C, V kept)
			} else if (top == 5) {
				const uint32_t hd = rc_get(r_8, &pin);
				E(0xe3500000u | hd << 16 | imm);   // cmp hd, #imm
			} else {
				const uint32_t hd = rc_mod(r_8, &pin);
				E((top == 6 ? 0xe2900000u : 0xe2500000u) | hd << 16 | hd << 12 | imm);   // adds / subs hd, hd, #imm
			}
			hf = fd = 1;
		} else if ((op & 0xfc00) == 0x4000 && hi != 0x2 && hi != 0x3 && hi != 0x4 && hi != 0x5 && hi != 0x6 &&
		           hi != 0x7) {   // ALU Rd, Rs: the ones the hardware does as thumb_alu does
			T_FIN();
			const uint32_t hd0 = rc_get(r_d, &pin), hs = rc_get(r_s, &pin);
			if (hi == 0x8 || hi == 0xa || hi == 0xb) {   // TST, CMP, CMN: the flags only (r0 = scratch)
				static const uint32_t fl[3] = { 0xe0100000u, 0xe0500000u, 0xe0900000u };   // ands / subs / adds r0, hd, hs
				E(fl[hi == 0x8 ? 0 : hi == 0xa ? 1 : 2] | hd0 << 16 | hs);
			} else {
				const uint32_t hd = rc_mod(r_d, &pin);
				switch (hi) {
				case 0x0: E(0xe0100000u | hd << 16 | hd << 12 | hs); break;   // ands
				case 0x1: E(0xe0300000u | hd << 16 | hd << 12 | hs); break;   // eors
				case 0x9: E(0xe2700000u | hs << 16 | hd << 12); break;        // negs: rsbs hd, hs, #0
				case 0xc: E(0xe1900000u | hd << 16 | hd << 12 | hs); break;   // orrs
				case 0xd: E(0xe0100090u | hd << 16 | hs << 8 | hd); break;    // muls hd, hd, hs
				case 0xe: E(0xe1d00000u | hd << 16 | hd << 12 | hs); break;   // bics
				default: E(0xe1f00000u | hd << 12 | hs); break;               // mvns hd, hs
				}
			}
			hf = fd = 1;
		} else if ((op & 0xfc00) == 0x4400 && hi >= 0x1 && hi <= 0xb && hrd != 15 && hrs != 15) {
			// hi register ADD / CMP / MOV without R15 (thumb_hireg 1-b): ADD, MOV no flags; CMP the flags of subs
			const uint32_t k = hi >> 2;   // 0 ADD, 1 CMP, 2 MOV
			if (k == 0) {
				const uint32_t hs = rc_get((int)hrs, &pin), hd = rc_mod((int)hrd, &pin);
				E(0xe0800000u | hd << 16 | hd << 12 | hs);   // add hd, hd, hs
			} else if (k == 1) {
				const uint32_t hd = rc_get((int)hrd, &pin), hs = rc_get((int)hrs, &pin);
				E(0xe1500000u | hd << 16 | hs);   // cmp hd, hs
				hf = fd = 1;
			} else {
				const uint32_t hs = rc_get((int)hrs, &pin), hd = rc_def((int)hrd, &pin);
				E(0xe1a00000u | hd << 12 | hs);   // mov hd, hs
			}
		} else if ((op & 0xf800) == 0x4800 && ro_word(c, (p & ~2u) + 4 + ((op & 0xff) << 2))) {
			// LDR Rd, [PC, #imm]: the ROM word now
			const uint32_t hd = rc_def(r_8, &pin);
			e_imm((int)hd, RD32(c, (p & ~2u) + 4 + ((op & 0xff) << 2)));
		} else if ((op & 0xf000) == 0x5000 && (((op >> 9) & 7) != 7 || c->arch5)) {
			// STR / STRH / STRB / LDRSB / LDR / LDRH / LDRB / LDRSH Rd, [Rn, Rm] (LDRSH: archRev 5 only, an odd
			// address not shifted)
			const uint32_t k = (op >> 9) & 7;
			static const uint8_t size[8] = { 4, 2, 1, 1, 4, 2, 1, 2 };
			T_SYNC();
			const uint32_t hs = rc_get(r_s, &pin), hn = rc_get(r_n, &pin);
			E(0xe0801000u | hs << 16 | hn);   // add r1, hs, hn
			if (k >= 3) {
				if (k == 7)
					E(0xe3c11001u);   // bic r1, r1, #1
				e_access(1, size[k]);
				const uint32_t hd = rc_def(r_d, &pin);
				if (k == 3)
					E(0xe6af0070u | hd << 12);   // sxtb hd, r0
				else if (k == 7)
					E(0xe6bf0070u | hd << 12);   // sxth hd, r0
				else
					E(0xe1a00000u | hd << 12);   // mov hd, r0
			} else {
				const uint32_t hd = rc_get(r_d, &pin);
				E(0xe1a02000u | hd);   // mov r2, hd
				e_access(0, size[k]);
			}
			chk = 1;
		} else if ((op & 0xe000) == 0x6000 || (op & 0xf000) == 0x8000) {
			// STR / LDR (word: imm5 * 4, byte: imm5), STRH / LDRH (imm5 * 2) Rd, [Rn, #imm]
			const int size = (op & 0xf000) == 0x8000 ? 2 : (op & 0x1000) ? 1 : 4;
			const uint32_t off = ((op >> 6) & 0x1f) << (size == 4 ? 2 : size == 2 ? 1 : 0);
			T_SYNC();
			const uint32_t hs = rc_get(r_s, &pin);
			E(0xe2801000u | hs << 16 | off);   // add r1, hs, #off (< 128)
			if (op & 0x0800) {
				e_access(1, size);
				const uint32_t hd = rc_def(r_d, &pin);
				E(0xe1a00000u | hd << 12);   // mov hd, r0
			} else {
				const uint32_t hd = rc_get(r_d, &pin);
				E(0xe1a02000u | hd);   // mov r2, hd
				e_access(0, size);
			}
			chk = 1;
		} else if ((op & 0xf000) == 0x9000) {   // STR / LDR Rd, [SP, #imm8 * 4] (the load aligned)
			const uint32_t off = (op & 0xff) << 2;
			T_SYNC();
			const uint32_t hsp = rc_get(13, &pin);
			E(0xe2801f00u | hsp << 16 | (off >> 2));   // add r1, hsp, #imm8 << 2
			if (op & 0x0800) {
				E(0xe3c11003u);   // bic r1, r1, #3
				e_access(1, 4);
				const uint32_t hd = rc_def(r_8, &pin);
				E(0xe1a00000u | hd << 12);   // mov hd, r0
			} else {
				const uint32_t hd = rc_get(r_8, &pin);
				E(0xe1a02000u | hd);   // mov r2, hd
				e_access(0, 4);
			}
			chk = 1;
		} else if ((op & 0xf000) == 0xa000) {   // ADD Rd, PC / SP, #imm8 * 4
			const uint32_t off = (op & 0xff) << 2;
			if (!(op & 0x0800)) {
				const uint32_t hd = rc_def(r_8, &pin);
				e_imm((int)hd, ((p + 4) & ~2u) + off);
			} else {
				const uint32_t hsp = rc_get(13, &pin), hd = rc_def(r_8, &pin);
				E(0xe2800f00u | hsp << 16 | hd << 12 | (off >> 2));   // add hd, hsp, #imm8 << 2
			}
		} else if ((op & 0xff00) == 0xb000) {   // ADD SP, #+-imm7 * 4
			const uint32_t hsp = rc_mod(13, &pin);
			E(((op & 0x80) ? 0xe2400f00u : 0xe2800f00u) | hsp << 16 | hsp << 12 | (op & 0x7f));   // sub / add hsp, hsp, #imm7 << 2
		} else if ((op & 0xfe00) == 0xb400 && (op & 0x1ff)) {   // PUSH {Rlist, LR} (tg0b_4 / 5: LR first, then r7..r0)
			const unsigned cnt = (unsigned)__builtin_popcount(op & 0x1ff);
			T_SYNC();
			const uint32_t hsp = rc_get(13, &pin);
			E(0xe2406000u | hsp << 16 | (cnt * 4));   // sub r6, hsp, #4n (the new SP)
			unsigned at = cnt;
			for (int r = 8; r >= 0; r--)
				if (op & (1u << r)) {
					at--;
					unsigned pr = 0;
					const uint32_t hr = rc_get(r == 8 ? 14 : r, &pr);
					E(0xe2861000u | (at * 4));   // add r1, r6, #at * 4
					E(0xe1a02000u | hr);         // mov r2, hr
					e_access(0, 4);
				}
			pin = 0;
			const uint32_t hsp2 = rc_def(13, &pin);
			E(0xe1a00006u | hsp2 << 12);   // mov hsp, r6
			chk = 1;
		} else if ((op & 0xfe00) == 0xbc00 && (op & 0x1ff)) {   // POP {Rlist, PC} (tg0b_c / d: r0..r7, then PC)
			const unsigned cnt = (unsigned)__builtin_popcount(op & 0x1ff);
			T_SYNC();
			const uint32_t hsp = rc_get(13, &pin);
			E(0xe1a06000u | hsp);   // mov r6, hsp
			unsigned at = 0;
			for (int r = 0; r < 8; r++)
				if (op & (1u << r)) {
					E(0xe2861000u | (at * 4));   // add r1, r6, #at * 4
					E(0xe3c11003u);              // bic r1, r1, #3 (RD32 of SP & ~3)
					e_access(1, 4);
					unsigned pr = 0;
					const uint32_t hr = rc_def(r, &pr);
					E(0xe1a00000u | hr << 12);   // mov hr, r0
					at++;
				}
			pin = 0;
			if (op & 0x0100) {
				E(0xe2861000u | (at * 4));   // add r1, r6, #at * 4
				E(0xe3c11003u);              // bic r1, r1, #3
				e_access(1, 4);
				const uint32_t hsp2 = rc_def(13, &pin);
				E(0xe2860000u | hsp2 << 12 | (cnt * 4));   // add hsp, r6, #4n
				rc_flush();
				E(0xe1a01000u);              // mov r1, r0
				e_mov_r0_c();
				e_call((const void *)jit_tpop_pc);
				e_sub_icount(3);
				e_imm(0, p);
				e_ret();
				end = 1;
			} else {
				const uint32_t hsp2 = rc_def(13, &pin);
				E(0xe2860000u | hsp2 << 12 | (cnt * 4));   // add hsp, r6, #4n
				chk = 1;
			}
		} else if ((op & 0xf000) == 0xd000 && ((op >> 8) & 0xf) < 0xe) {   // Bcond
			const uint32_t cond = (op >> 8) & 0xf;
			const int32_t offs = (int8_t)(op & 0xff);
			T_FIN();
			T_SYNC();   // (no host flags changed)
			rc_flush();
			const unsigned no = e_bcond(cond ^ 1);
			e_sub_icount(3);
			e_chain(p + 4 + (uint32_t)(offs * 2), p);
			e_patch(no);
			e_sub_icount(3);
			e_exit(p + 2);   // (a block is one basic block: no copies of the code after a jump target)
			end = 1;
		} else if ((op & 0xf800) == 0xe000) {   // B
			uint32_t offs = (op & 0x07ff) << 1;
			if (offs & 0x800)
				offs |= 0xfffff000u;
			T_SYNC();
			rc_flush();
			e_sub_icount(3);
			e_chain(p + 4 + offs, p);
			end = 1;
		} else if ((op & 0xf800) == 0xf000) {   // BL (hi): LR = pc + 4 + offset << 12
			uint32_t addr = (op & 0x07ff) << 12;
			if (addr & 0x400000)
				addr |= 0xff800000u;
			const uint32_t hl = rc_def(14, &pin);
			e_imm((int)hl, addr + p + 4);
			blh_i = i;
			blh_lr = addr + p + 4;
		} else if ((op & 0xf800) == 0xf800 && blh_i == i - 1) {   // BL (lo) after its BL (hi) here: a known target
			T_SYNC();
			const uint32_t hl = rc_def(14, &pin);
			e_imm((int)hl, (p + 2) | 1);
			rc_flush();
			e_sub_icount(3);
			e_chain((blh_lr & ~1u) + ((op & 0x07ff) << 1), p);
			end = 1;
		} else if ((op & 0xf800) == 0xf800) {   // BL (lo): pc = (LR & ~1) + offset << 1, LR = pc + 2 | 1
			T_SYNC();
			const uint32_t hl = rc_mod(14, &pin);
			E(0xe3c00001u | hl << 16);   // bic r0, hl, #1
			e_imm(2, (op & 0x07ff) << 1);
			E(0xe0800002u);   // add r0, r0, r2
			e_str(0, OFS_R(15));
			e_imm((int)hl, (p + 2) | 1);
			rc_flush();
			e_sub_icount(3);
			e_imm(0, p);
			e_ret();
			end = 1;
		} else
			done = 0;
		if (end)
			break;
		if (!done) {   // through the interpreter
			T_SYNC();
			rc_flush();
			rc_reset();   // (it may change any register)
			e_mov_r0_c();
			e_imm(1, op);
			e_imm(2, p);
			e_call((const void *)jit_tinterp);
			E(0xe3500000u);   // cmp r0, #0
			const unsigned b = e_bcond(0x1);   // bne: on to pc + 2
			e_imm(0, p);
			e_ret();
			e_patch(b);
			chk_at[nchk] = s_jn;
			chk_i[nchk++] = (unsigned)i;
			E(0xe3550000u);   // cmp r5, #left
			e_stub(0xd, p + 2);
			hf = 0;
		} else if (chk) {
			pend += 3;
			T_SYNC();
			chk_at[nchk] = s_jn;
			chk_i[nchk++] = (unsigned)i;
			E(0xe3550000u);   // cmp r5, #left
			e_stub(0xd, p + 2);   // (with the dirty registers of this point)
			hf = 0;
		} else
			pend += 3;
		if (i == JIT_MAX_INSNS - 1) {
			T_SYNC();
			rc_flush();
			e_exit(p + 2);
		}
	}
#undef T_FLAGS
#undef T_CYC
#undef T_SYNC
#undef T_FIN
	for (unsigned k = 0; k < nchk; k++) {   // (r5 > 3 * (left - 1): none of the rest can end the slice before the last)
		const unsigned left = n - 1 - chk_i[k];   // (chk_i -1: all n)
		s_jbuf[chk_at[k]] |= left ? 3 * (left - 1) : 0;
	}
	e_patch(entry_b);
	E(0xe3a00001u);   // mov r0, #1 (not run)
	e_ret();
	e_finish();
	return jit_install();
}

// the block for pc (made the first time); NULL: interpret
// (pc | 1: a Thumb block). A block is made only where the flow came by a jump or the end of a block (build): a slice
// starts wherever the last one stopped, and blocks made there would fill the code memory with copies of the same
// code; from there the interpreter runs up to the next jump
static jit_block_fn jit_lookup(arm7_t *c, uint32_t pc, int build)
{
	const unsigned i = ((pc >> 1) ^ (pc >> 15) ^ (pc >> 27)) & ((1u << JIT_TAB_BITS) - 1);
	for (int w = 0; w < 4; w++)
		if (s_jtab[i][w].pc == pc && s_jtab[i][w].fn)
			return s_jtab[i][w].fn;
	if (UNLIKELY(FAST_AT(c, pc)))   // (a driver's routine there: arm7_run)
		return NULL;
	if (!build || !jit_code_init())
		return NULL;
	// (made at the second time the flow comes here: code run once, a game's start-up or a round's set-up, is cheaper
	// interpreted than translated; a burst of a thousand new blocks took a frame of 50 ms on the Vita)
	uint32_t *seen = &s_jseen[(pc ^ (pc >> 13)) & (JIT_SEEN - 1)];
	if (*seen == ~pc)   // (no block could be made here: a page of code and data written often, ...)
		return NULL;
	if (*seen != pc + 1) {
		*seen = pc + 1;
		return NULL;
	}
	const unsigned m = rbx_prof_enter(A7_PA_MAKE);
	const uint64_t t0 = rbx_clock_us();
	jit_block_fn f = (pc & 1) ? jit_build_thumb(c, pc & ~1u) : jit_build(c, pc);
	s_jstat_builds++;
	s_jstat_us += (uint32_t)(rbx_clock_us() - t0);
	rbx_prof_leave(m);
	if (f) {   // (into the set's next way)
		const unsigned w = s_jnext[i]++ & 3;
		s_jtab[i][w].pc = pc;
		s_jtab[i][w].fn = f;
	} else
		*seen = ~pc;   // (not tried again: hapytour's IRQ code at 0x13c was tried every frame)
	return f;
}

// a chained exit's first time: the block at key if there is one (only arm7_run makes blocks: no block is running there),
// its code after the prologue into the slot; NULL: back to arm7_run
// the code after the prologue of the block at R15 (Thumb when the cpsr says so); NULL: back to arm7_run (none made yet,
// a misaligned pc, or a short backward jump arm7_run tests for an idle loop)
static void *jit_ind_(arm7_t *c, uint32_t ret)
{
	const uint32_t pc = R15;
	const int t = (c->cpsr & T_MASK) != 0;
	if (pc & (t ? 1u : 3u))
		return NULL;
	if (c->idle_skip && pc < ret && ret - pc <= 0x40)
		return NULL;
	const jit_block_fn f = jit_lookup(c, t ? pc | 1 : pc, 0);
	if (!f)
		return NULL;
	void *code = (void *)((uint32_t *)(void *)f + 3);
	if (!t) {
		const unsigned k = (pc >> 2) & ((1u << JIT_IC_BITS) - 1);
		s_jic[k].key = pc + 1;
		s_jic[k].code = code;
	}
	return code;
}
static void *jit_ind(arm7_t *c, uint32_t ret)
{
	const unsigned m = rbx_prof_enter(A7_PA_ENTRY);
	arm7_count[A7C_IND]++;
	void *r = jit_ind_(c, ret);
	if (!r)
		arm7_count[A7C_INDNO]++;
	rbx_prof_leave(m);
	return r;
}

static void *jit_chain(arm7_t *c, void **slot, uint32_t key)
{
	const unsigned m = rbx_prof_enter(A7_PA_ENTRY);
	jit_block_fn f = jit_lookup(c, key, 0);   // (made by arm7_run, which looks it up next: no block is running there)
	rbx_prof_leave(m);
	if (!f)
		return NULL;
	*slot = (void *)((uint32_t *)(void *)f + 3);   // (e_begin: push, mov r4, ldr r5)
	return *slot;
}

// (from a memory handler inside arm7_run a block is running, and a chained exit of it may make blocks: the code memory
// is kept then, so nothing overwrites the running code; the blocks are forgotten, the chains cut. Slots keep their
// owners: s_nchain stays. The memory is reused by the next reset outside a run, or when it is full: jit_install from
// arm7_run, where no block is running, jit_chain making nothing then)
void arm7_jit_stats(uint32_t *builds, uint32_t *us)
{
	*builds = s_jstat_builds;
	*us = s_jstat_us;
	s_jstat_builds = s_jstat_us = 0;
}

void arm7_jit_reset(void)
{
	if (!s_jin_run) {
		jit_flush_all();
		return;
	}
	jit_ic_clear();
	memset(s_jtab, 0, sizeof(s_jtab));
	memset(s_jnext, 0, sizeof(s_jnext));
	if (s_chain)
		memset(s_chain, 0, s_nchain * sizeof(void *));
}

#else
void arm7_jit_reset(void) {}
void arm7_jit_stats(uint32_t *builds, uint32_t *us) { *builds = *us = 0; }
#endif
