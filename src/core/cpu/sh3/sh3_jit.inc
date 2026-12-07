/*  SH-3 JIT (ADR-043): guest SH-3 code translated to host ARM code (included by sh3.c; ARM hosts with executable
    memory from the frontend, rbx_jit_alloc). The instruction semantics and the cycle, cache and bus timing are the
    interpreter's (sh3.c: MAME 0.289 src/devices/cpu/sh sh.cpp, sh4.cpp, sh3comn.cpp, sh7709s.cpp, BSD-3-Clause,
    copyright-holders: David Haywood, R. Belmont, Jesus Ramos): the same C functions for the timing model, inline only
    its common cases that are the same by construction (a cache hit on the line's way used last; the bus part of a
    not cacheable access to areas 1, 3, 4-6 with no write-back pending).
    This file is part of ReBOX. GPL-2.0-or-later.

    A block is the guest code from a pc up to an unconditional delayed transfer (and its slot), an instruction left to
    the interpreter (RTE, TRAPA, SLEEP, a transfer or LDC SR in a slot), the end of its 4 KB page or SJ_MAX_INSNS
    instructions. A conditional branch not taken goes on in the block, a taken one leaves it. The CV1000 runs its
    program from SDRAM, so code in RAM is translated: the page of a block loses its write table entry (writes reach
    sj_write through slow_w, the interpreter's and the DMA's too) and a write over translated code (4-byte granules)
    throws all blocks away; the block that wrote leaves after that instruction. A page without a read entry (the
    CV1000's idle variable page: reads through the board) is translated from its write entry's memory when the driver
    sets fetch_wr.
    Every instruction is done in the interpreter's order: the pc flush (drc_pc), arg0 of the C helpers, the
    instruction fetch penalty (icache_penalty), the operation with its accesses (the page tables directly, else
    slow_r / slow_w with c->pc and c->icount as the interpreter's SYNC leaves them) each followed by its data_penalty,
    then the interpreter's NEXT: the cycles gathered (pend) counted off at the DRC's update points, the slice's end
    there when icount < 0 and no interrupt is to be tested, the interrupt test after a helper or bus access left one
    (the block leaves, the interpreter's irq_check takes it). The run loop (sj_run) runs a block when the pc has one,
    else the interpreter until its next taken transfer (run(c, 1): JX). pend lives in r6 / c->jpend between them.
    Host registers in a block: r4 = c, r5 = icount, r6 = pend from before the block (not yet counted off), r7 = c->rd,
    r8 = c->wr (OPT_R8: a guest register, the write table found from r7), r10 = test_irq | flushed << 1 after a call that may change them, r11 = an access's address
    (OPT_RC, ADR-140: the flag in s_sj_irqf, r10 / lr / r6 hold a block's most used guest registers). */

#ifdef SH3_JIT
#include "../../rbx.h"

#define SJ_TAB_BITS 14
#define SJ_MAX_INSNS 64
#define SJ_MAXP 4096          // (pages with translated code)
#define SJ_BUF 8192
#define SJ_BUF_LIMIT 4400     // (no new instruction past this many words)
#define SJ_MAXX 400           // (exits of a block)

typedef uint32_t (*sj_fn)(void);
#define SJ_NONE ((sj_fn)(uintptr_t)1)   // (a table entry: no block at that pc)

static uint32_t *s_sj_code;             // executable (NULL: none yet)
static int s_sj_nocode;
static unsigned s_sj_used, s_sj_size, s_sj_srw;   // words (the first s_sj_srw: the shared routines)
static unsigned s_sj_cend;   // (OPT_SPLIT: the cold code's arena, from here to the end; s_sj_size without it)
static struct sj_ent { uint32_t pc; sj_fn fn; } (*s_sj_tab)[4];
static uint8_t *s_sj_next;
static uint32_t *s_sj_buf;
static int s_sj_on = -1;                // (-1: RBX_SH3_NOJIT not read yet)
static sh3_t *s_sj_cpu;                 // (the CPU the blocks are made for)
static uint32_t s_sj_flushpc = 1;       // (c->flush_pc the blocks are made with)
static uint32_t s_sj_flushed;           // (set by sj_flush: a running block leaves)
static uint32_t s_sj_xlr;               // (SR_EXIT's lr: the exit's data words)
static uint32_t *s_sj_slot;             // (a chain slot to patch with a jump to the block at c->pc)
static uint32_t s_sj_npg, s_sj_pg[SJ_MAXP];   // (the hooked pages, slot k + 1)
static uint8_t *s_sj_host[SJ_MAXP];          // (their memory: the write entry they had)
static uint8_t (*s_sj_bits)[128];       // (their translated 4-byte granules: data next to code does not throw the blocks away)
static uint32_t s_sj_dump;
static int s_sj_dbg;                    // RBX_SH3_JITDBG: 1 no native operations, 2 no chaining, 4 no native accesses, 8 the timing model by its C functions only
static uint64_t s_sj_us, s_sj_nb, s_sj_ni, s_sj_nflush, s_sj_nwflush, s_sj_runs, s_sj_interp;
static uint64_t s_sj_wh, s_sj_wx, s_sj_wc, s_sj_nfull;   // (RBX_SH3_JITSTAT: words made hot, exit stubs, cold; times full)
static uint32_t s_sj_cnt[H_COUNT];

// the code shape (ADR-130), RBX_SH3_JITOPT = a mask of these (default all but OPT_SPLIT; 0 = the code of ADR-043..077; the Vita:
// data folder file "sh3jitold"). Read once, before the first block
#define OPT_UPD   1u    // the count-off and the interrupt test after an access in one test (subs; cmppl r10; bne)
#define OPT_TBASE 2u    // r9 = the calibrated model's tag array: its check of the way used last in 4 instructions
#define OPT_A11   4u    // an access's address computed straight into r11
#define OPT_DYN   8u    // a transfer to a register's address: the next block found in the code (SR_DLOOK)
#define OPT_LIT   16u   // MOV.L / MOV.W @(disp,PC) from the block's page: the value known (its granule marked translated)
#define OPT_TF    32u   // a BT / BF / BT/S / BF/S right after the T bit was set: on the host flags
#define OPT_KREG  128u  // guest registers known at translation (MOV #imm, the literals of OPT_LIT): a JSR / JMP / BRAF /
                        // BSRF to a known address chained as BRA, a load from a known address read from its page directly
#define OPT_PCHK  256u  // an access's two tests before its page in one (rsbs; cmpcs; bcc)
#define OPT_SENT  64u   // an access's slow path that left r10 set makes icount a sentinel: the count-off's test only
#define OPT_RC    512u  // (ADR-140) a block's most used guest registers (R0-R15, SR) in host registers r10, lr, r6
                        // (r6 once the pend from before the block is counted off): loaded at first use, written back
                        // at the exits and before every C call; the interrupt flag (r10 before) in s_sj_irqf
static unsigned s_sj_opt = ~134217728u;   // (all but OPT_SPLIT: slower under qemu, not yet measured on the Vita; ADR-372)
static int32_t s_sj_stash;   // (OPT_SENT: icount while r5 is the sentinel)
static int s_rc;             // (OPT_RC: the block being made has the register cache)
static uint32_t s_rcl, s_rcd;   // (OPT_RC: its guest registers loaded, dirty)
static uint32_t s_kmask, s_kv[16];   // (OPT_KREG: the known guest registers, below)
// (OPT_KTAG) the lines known to be in the way used last of their sets at this point of the hot code (the calibrated
// model): each the line of a cacheable known address an access just had (tpenalty leaves it there), with only known
// accesses to other sets' lines after it. Forgotten at any other access, C call or shared routine (they may run
// tpenalty or change the array), at a block's start, and for a BT/S / BF/S not taken as its slot's translation is
#define SJ_KL_N 8
static uint32_t s_kl[SJ_KL_N];
static unsigned s_nkl;
// (OPT_BURST) the access being made is in a run: its host address is r3 + s_bofs (r3 made again from r11 in the tag
// check's cold path: write 1 the write table); 0: not
static int s_burst;
static int32_t s_bofs;
// (OPT2_BTAG, ADR-399) the run's way made after its lines were found in the ways used last: no tag checks (e_tskip)
static int s_btag;
// (ADR-413, RBX_SH3_APPROX) the instruction being made (its address: the samples' key), the block's fraction (1/256)
static uint32_t s_apc, s_apx_frac;
// (OPT_INLB) PR known at this point of the hot code (s_prv, set by a BSR / JSR / BSRF of the block); the target the
// block goes on at after the delayed transfer just made (0: none); the pages the block's code is in (RAM: hooked at
// its end), the continuations made
static int s_prk;
static uint32_t s_prv, s_cont;
// (OPT_TA) the access being made has its address in host register s_ta (11: r11 as before), s_tapost: its
// post-increment's instruction (0: none), made after the tag check and at the start of its cold path
static int s_ta = 11;
static uint32_t s_tapost;
// (OPT_KNC) the store being made is at the known address s_ska
static int s_sk;
static uint32_t s_ska;
#define SJ_INL_PG 4
static uint32_t s_ipg[SJ_INL_PG];
static const uint8_t *s_ipage[SJ_INL_PG];
static uint8_t s_iram[SJ_INL_PG];
static unsigned s_nipg, s_ninl, s_inl_n;
#define SJ_OPT(k) ((s_sj_opt & (k)) != 0)
#define SJ_R9 SJ_OPT(OPT_TBASE)
// the second option word (RBX_SH3_JITOPT2, ADR-376; default all but OPT2_TPC)
#define OPT2_EPEND 1u   // the cycles from before the block counted off at its entry (when nothing before its first
                        // count-off sees them); a chained exit with none gathered jumps past that (and past its own
                        // r6 = 0 when no cold path of the block uses r6 before its first count-off)
#define OPT2_TPX 2u     // SR_TP* shorter: cache_gen and the miss costs (as words) through r7 below c->rd, the class
                        // test in 2 instructions
#define OPT2_TPL 4u     // the tag check's cold path calls SR_TPL* with bl (its bx lr predicted by the return stack)
                        // when lr holds no guest register there
#define OPT2_DIV1 8u    // OPT_DIV1N's DIV1 in 15 host instructions (T and Q set with bfi)
#define OPT2_A0 16u     // a native DIV1's arg0 store left out when the next instructions up to another DIV1 cannot
                        // see it (ROTCL / ROTCR / ADDC / SUBC between): stored before anything else
#define OPT2_DZ 32u     // (with OPT2_EPEND) an OPT_DSITE exit with none gathered keeps the target's entry past its
                        // sub r5, r5, r6 (SR_DLOOK2Z)
#define OPT2_HDEC 64u   // (ADR-379) the visit table two ways (slots i, i ^ 1): a pc not in either takes one off the
                        // count of the way with fewer, which changes hands at 1 or less (before: at once, and a pc run
                        // 12 times a frame never had its 16 in a row when a pc run once a frame shared its slot)
#define OPT2_FALL 128u  // (ADR-379) the stub of the exit the hot code ends with right after it, in place of the jump
                        // there (one taken branch and one cache line less a run)
static uint64_t s_sj_nfall;   // (RBX_SH3_JITSTAT: blocks made so)
#define OPT2_TPC 256u   // (ADR-379, with OPT2_TPL) a miss of the way used last: blne SR_TPL* in the hot code (OPT_FUSE's
                        // check: blne SR_TPF*; blt to its cold path for icount < 0; an OPT_TA register's SR_TPLR* /
                        // SR_TPFR* with OPT2_TPX, else movne r11 first), not a branch to a cold path that calls it and
                        // branches back (two taken branches and a cold cache line a miss). One instruction more a hit
                        // (the blt): not by default (qemu: +0.5% instructions, the code cache model's misses -1.5%)
#define OPT2_XIN 512u   // (ADR-384) an exit to a known target made in the hot code where its jump to the stub was (a
                        // conditional transfer taken: one taken branch and a stub's cache line less)
static uint64_t s_sj_nxin;   // (RBX_SH3_JITSTAT: exits made so)
#define OPT2_BTAG 16384u   // (ADR-399) an OPT_BURST run with its lines in the ways used last: a way without tag checks
#define OPT2_TPR2 32768u   // (ADR-399, with OPT2_TPX) SR_TP*: the way used last from r2 as the check loaded it (one load less)
#define OPT2_TPFC 65536u   // (ADR-399, off: the same count, the test moved into SR_TPF*) OPT_FUSE's cold path of the check: SR_TPF* / SR_TPFX* test icount < 0
// (ADR-403) an access's page test and tag check in one: the line shadow c->cs[].sh (sh3.h) through r9. The hot code
// looks the set's {line, host - guest} up for its side (read / write): the same line is the way used last (a hit:
// tpenalty 0, nothing changed) with a plain page, so the access at delta + address, no other test. Else SR_SHX* (the
// page, the calibrated model, the shadow filled for both sides) and the access, or (no plain page) the master's slow
// path then SR_SHT* (the model). The model's other checks (OPT_KTAG, OPT_BURST) as before through r9 (ADR-405: tags
// and shadow in one record a set), their cold paths SR_TPS* (SR_TP* that takes the set's shadow away). On by default
// since ADR-405 (qemu, ddpdfk's heavy frames: -1.5% JIT instructions; ADR-403's first form, the shadow apart from the
// tags, was +4.1%)
#define OPT2_SHD 131072u
#define OPT2_ALIGN 2048u   // (ADR-384) a block's chained entry at the start of a 32-byte cache line (its first line all
                           // the block's)
#define OPT2_HREL 1024u // (ADR-384) a pc's visit slot given back when its block is made (before: it kept its count, 16+,
                        // and a pc run once a frame that shared the slot (OPT2_HDEC's two) took 15 frames to win it back
                        // and lost it again to the other of the two: never a block, the interpreter every frame)
static int s_a0p;               // (OPT2_A0: arg0 = s_a0v not stored yet in the hot code)
static uint32_t s_a0v;
static void e_a0_flush(void);   // (before a branch out, a call, a count-off: the store; kept pending in a cold path)
static unsigned s_sj_opt2 = ~(OPT2_TPC | 8192u | 65536u);   // (all but OPT2_TPC, ADR-379, OPT2_SPR 8192, ADR-397, OPT2_TPFC 65536, ADR-399; OPT2_SHD on since ADR-405)
#define SJ_OPT2(k) ((s_sj_opt2 & (k)) != 0)
// (OPT2_EPEND) a block's prologue ends with a word P, then its first chained word E (s_sj_entry): a block that counts
// the cycles from before it off at its entry (s_eag until its first count-off): E sub r5, r5, r6 (entered at E with
// them in r6, at E + 1 with none), P nop (r6 not used after E: entered at E + 1 with r6 anything) or mov r1, r1 (its
// cold paths see icount as before, r5 + r6 around them: r6 = 0 when entered at E + 1); else (as before): P a jump to
// E + 1, E r6 = 0. An exit, a C call, a branch past the count-off while s_eag: s_eag_bad, the block made again without
#define SJ_W_SUB56 0xe0455006u   // sub r5, r5, r6
#define SJ_W_NOP   0xe1a00000u
#define SJ_W_MOV11 0xe1a01001u   // mov r1, r1 (P of a block whose cold paths before its first count-off use r6)
#define SJ_W_R6Z   0xe3006000u   // movw r6, #0 (an exit stub's, before its chain slot)
static int s_eag, s_eagc, s_eag_bad, s_eag_try, s_eagcomp;
static unsigned s_eagw, s_sj_neag[2];
#define SJ_RCF (SJ_OPT(OPT_RC) && SJ_OPT(OPT_A11))   // (OPT_RC: every block has the flag in s_sj_irqf, r10 is free)
#define OPT_FUSE  1024u // (ADR-140) the count-off after an access before its tag check, one branch for both
                        // (subs r5; ...; cmpge tag; bne): the calibrated model, with OPT_RC, TBASE, UPD, SENT
#define OPT_DSITE 2048u // (ADR-140) an OPT_DYN exit's own last target {pc, entry} checked in the stub before SR_DLOOK
#define OPT_CLOOP 8192u // (ADR-262) a copy loop at a block's start: whole rounds by sj_copyloop, the same results
#define OPT_R8   16384u // (ADR-263) r8 a fourth register of OPT_RC: the write table c->wr is c->rd + SH3_PAGES entries
                        // (one add more a store), r8 kept over C calls
#define SJ_R8 (SJ_OPT(OPT_R8) && SJ_RCF)
#define OPT_LZ   32768u // (ADR-264) a known LZ unpacker's token loop run by sj_lz, the same results
#define OPT_LIT2 65536u // (ADR-282) OPT_LIT's literal in the next page too, when that page's writes are already hooked (code)
#define OPT_RTE 131072u // (ADR-284) RTE with a NOP in its slot ends a block: op_rte, the slot's fetch, the cycles dropped, on to
                        // SPC (or the interrupt test) as the interpreter's in_slot 2
#define OPT_KTAG 262144u // (ADR-36x) a known address's access (a literal, a known register's load): its tag check on
                        // constants, none when its line is known to be in its set's way used last (an access to it
                        // before, nothing that may change the tag array between)
#define OPT_CLOOP2 524288u // (ADR-36x) a copy loop whose destination pointer is a variable in memory at a block's start:
                        // whole rounds by sj_copyloop2 (as OPT_CLOOP), the same results
#define OPT_BURST 1048576u // (ADR-36x) a run of 3+ long stores (or loads) through one base register (MOV.L Rm,@-Rn,
                        // STS.L PR,@-Rn, MOV.L Rm,@(disp,Rn) ... / MOV.L @Rm+,Rn, @(disp,Rm) ...): one page test for
                        // the run, each access at r3 + its offset (else the code as before, made a second time)
#define OPT_BGAP 2097152u // (ADR-36x) OPT_BURST's run with plain ALU operations between its accesses
#define OPT_INLB 4194304u // (ADR-369) the block goes on at a delayed transfer's known target (BRA, BSR, a known JSR / JMP /
                          // BRAF / BSRF, RTS with PR set by the block) in place of its exit; RTS with a known PR as BRA
#define OPT_KTAG2 8388608u // (ADR-369) OPT_KTAG's line compared above the set's 9 bits (one movw, not movw + movt)
#define OPT_KNC 16777216u  // (ADR-369) a store to a known address: OPT_KTAG's check; a known not cacheable address (load or
                           // store): its constant penalty in the count-off, no tag check
#define OPT_DIV1N 33554432u // (ADR-369) DIV1 in host instructions (not sj_div1)
#define OPT_SPLIT 134217728u // (ADR-372) the blocks' cold code in its own arena from the code memory's end down: the hot
                            // code and the exits closer together (fewer instruction cache lines and TLB pages a frame)
#define OPT_TA 268435456u  // (ADR-372) an access through a guest's host register: the tag check on that register, r11 set
                          // in the cold paths only (no mov), a post-increment after the check, a pre-decrement in place
#define OPT_TPR 536870912u // (ADR-372) SR_TP* shorter: the set in r1 from the hot check, the class test not over the line,
                           // tcost through r4 + an offset
#define SJ_TPR (SJ_OPT(OPT_TPR) && SJ_R9)
#define OPT_DPC 1073741824u // (ADR-372) the pc flush test in a delay slot of a transfer to a register's address: the target
                            // still in r0 (no load of c->pc)
static int s_r0pc;   // (OPT_DPC: r0 = c->pc, stored just before)
#define OPT_HOT 67108864u   // (ADR-372) a block made at the 16th visit in a row in a 16384 entry table (2nd, 4096 before)
#define OPT_SHR   4096u // (ADR-166) the cold paths shared: an access's slow path, the code page store, the calibrated
                        // model's penalty and the update points' exit stubs as routines at the start of the code
                        // memory (the Vita: data folder file "sh3coldold" clears it)
static int s_shr;   // (OPT_SHR and its routines made)
// (OPT2_SHD) the line shadow in the blocks: r9 = c->cs (its sh[])
static int sj_shd(void)
{
	return SJ_OPT2(OPT2_SHD) && s_shr && SJ_R9 && SJ_R8 && SJ_OPT(OPT_SENT) && !s_sj_cpu->exact && !(s_sj_dbg & 12) &&
	       !(s_apx & APX_NOTAG);
}
// (ADR-413) RBX_SH3_APPROX: no tag checks in the blocks (sh3.c apx_cost256)
#define SJ_APX ((s_apx & APX_NOTAG) && !s_sj_cpu->exact)
#define SJ_DS_N 16384
static uint32_t (*s_sj_ds)[2];   // (OPT_DSITE: the exits' slots, s_sj_nds used; {1, 0} = none)
static unsigned s_sj_nds;
static int s_fuse_ok, s_fused;   // (OPT_FUSE: the instruction's update point follows its access; it was made there)
static uint32_t s_fcost, s_fnext;   // (its cost and its next pc)
static int s_fdyn;

// RBX_SH3_JITPROF=1 (testing): every block counts its entries; at exit the hottest blocks by entries x guest
// instructions, their host words (hot part / all)
#define SJ_PROF_N 65536
static int s_sj_prof;
static unsigned s_sj_nprof;
static struct sj_profr { uint32_t pc, n, ni, hot, words; uint8_t h[2 * SJ_MAX_INSNS + 4]; } *s_sj_profr;
static uint64_t s_sj_xc[8];   // (sj_run's exits: 0 slice end, 1 on (chainable), 2 on (dynamic), 3 on (other), 4 interrupt; 5: of 2, a block at the target)

// (OPT_DYN) the blocks by pc for the code's own lookup: direct mapped, {pc, where a chained jump enters}; an empty
// entry is {1, SR_EXITD} (no block at an odd pc; a match there still leaves to sj_run)
#define SJ_DT_BITS 12
static struct sj_dent { uint32_t pc, entry; } *s_sj_dtab;
static uint32_t s_sj_dt_empty;
static inline unsigned sj_dt_idx(uint32_t pc) { return ((pc ^ (pc >> 13)) >> 1) & ((1u << SJ_DT_BITS) - 1); }

#define SJ_HOT_BITS 12
#define SJ_HOT_N 2   // (ADR-284: 4 before; a function run once a frame never got 4 visits in a row in its slot)
// (OPT_HOT, ADR-372) a bigger visit table and more visits: the pcs run a few times only (most of the blocks made with 2
// visits in a 4096 table) filled the code memory every few seconds and everything was made again
#define SJ_HOT_BITS2 14
#define SJ_HOT_N2 16
static uint32_t s_sj_hotn = 0, s_sj_hotb = 0;   // (0: by OPT_HOT; RBX_SH3_HOTN, RBX_SH3_HOTB: testing)
static struct sj_hot { uint32_t pc, n; } *s_sj_hot;
static int s_sj_a7 = -1;
static void sj_tables_clear(void)
{
	if (s_sj_hot)
		memset(s_sj_hot, 0, sizeof(*s_sj_hot) << s_sj_hotb);
	s_sj_a7 = -1;
	if (s_sj_dtab)
		for (unsigned i = 0; i < (1u << SJ_DT_BITS); i++) {
			s_sj_dtab[i].pc = 1;
			s_sj_dtab[i].entry = s_sj_dt_empty;
		}
	if (s_sj_tab) {
		memset(s_sj_tab, 0, sizeof(*s_sj_tab) << SJ_TAB_BITS);
		memset(s_sj_next, 0, 1u << SJ_TAB_BITS);
	}
	s_sj_used = s_sj_srw;
	s_sj_cend = s_sj_size;
	s_sj_slot = NULL;
	s_sj_nds = 0;   // (OPT_DSITE: the exits' slots go with their code)
}

// nothing of the CPU touched (sh3_init: it may be gone)
static void sj_forget(void)
{
	if (s_sj_pslot)
		for (uint32_t k = 0; k < s_sj_npg; k++)
			s_sj_pslot[s_sj_pg[k]] = 0;
	if (s_sj_bits)
		memset(s_sj_bits, 0, (size_t)s_sj_npg * sizeof(*s_sj_bits));
	s_sj_npg = 0;
	s_sj_cpu = NULL;
	sj_tables_clear();
}

static void sj_seen_flush(void);
// all blocks thrown away, the write table as the map made it
static void sj_flush(sh3_t *c)
{
	const unsigned pa = rbx_prof_enter(SH3_PA_INVAL);
	idle_stop(c, 0);   // (the write table as recording found it first)
	if (s_sj_cpu == c && s_sj_pslot)
		for (uint32_t k = 0; k < s_sj_npg; k++)
			c->wr[s_sj_pg[k]] = s_sj_host[k];
	sh3_jsh_clear(c);   // (OPT2_SHD: a map may have changed)
	sj_forget();
	s_sj_cpu = c;
	s_sj_flushed = 1;
	if (s_sj_stat)
		sj_seen_flush();
	s_sj_nflush++;
	rbx_prof_leave(pa);
}

// a write to a page with translated code (a: masked, aligned to size): over a translated granule, the blocks go
static void sj_write(sh3_t *c, uint32_t a, uint32_t v, int size)
{
	const uint32_t pg = PAGE(a), g = (a & 0xfff) >> 2;
	uint8_t *p = s_sj_host[s_sj_pslot[pg] - 1];
	rbx_prof_set(SH3_PA_INVAL);   // (slow_w puts back the caller's)
	if ((s_sj_bits[s_sj_pslot[pg] - 1][g >> 3] >> (g & 7)) & 1) {
		s_sj_nwflush++;
		sj_flush(c);
	}
	if (size == 4) *(uint32_t *)(p + (a & 0xffc)) = v;
	else if (size == 2) *(uint16_t *)(p + ((a & 0xffe) ^ 2)) = (uint16_t)v;
	else p[(a & 0xfff) ^ 3] = (uint8_t)v;
}

/***************************************************************************
    helpers called by the blocks
***************************************************************************/

static uint64_t s_sj_calls[8];   // (RBX_SH3_JITSTAT: icache, dpen, apen, rd, wr, div1, exec)
#define SJ_CNT(k) (s_sj_calls[k]++)
static uint32_t sj_icache(sh3_t *c)
{
	SJ_CNT(0);
	const unsigned pa = rbx_prof_enter(SH3_PA_PENALTY);
	const uint32_t v = icache_penalty(c);
	rbx_prof_leave(pa);
	return v;
}
static uint64_t s_sj_dcls[5];
static uint32_t s_sj_unc[4096];   // (RBX_SH3_JITSTAT: the not cacheable accesses by MB)   // (RBX_SH3_JITSTAT: the C data penalties: on-chip, not cacheable, other way, miss, MRU)
static uint32_t sj_dpen(sh3_t *c, uint32_t a, uint32_t w)
{
	SJ_CNT(1);
	if (s_sj_stat) {
		const uint32_t ad = a < 0xe0000000u ? a : c->arg0, ca = (ad & SH34_AM) / 16;
		int k = a >= 0xe0000000u ? 0 : !is_cacheable(ad) ? 1 : 3;
		for (int i = 0; k == 3 && i < 4; i++)
			if (c->cache[ca & 255][i].tag == ca)
				k = c->cache[ca & 255][i].lru == 3 ? 4 : 2;
		s_sj_dcls[k]++;
		if (k == 1)
			s_sj_unc[(ad >> 20) & 0xfff]++;
	}
	const unsigned pa = rbx_prof_enter(SH3_PA_PENALTY);
	const uint32_t v = data_penalty(c, a, (int)w);
	rbx_prof_leave(pa);
	return v;
}
// the slow accesses (the interpreter's RD*N / WR*N slow paths); a write returns test_irq | flushed << 1
static uint32_t s_sj_rdmb[4096];
#define SJ_RDMB(a) (s_sj_stat ? (void)s_sj_rdmb[(a) >> 20]++ : (void)0)
static uint32_t s_sj_wrmb[4096];
#define SJ_WRMB(a) (s_sj_stat ? (void)s_sj_wrmb[(a) >> 20]++ : (void)0)
// (pc: bit 0 set by a load in a delay slot, ADR-175: c->rnorm for sh3.c's polling loop proof)
static uint32_t sj_rdn(sh3_t *c, uint32_t a, uint32_t pc, int size)
{
	c->pc = pc & ~1u;
	c->rnorm = !(pc & 1);
	const uint32_t v = slow_r(c, a, size);
	c->rnorm = 0;
	return v;
}
static uint32_t sj_rd8(sh3_t *c, uint32_t a, uint32_t pc) { SJ_CNT(3); SJ_RDMB(a); return sj_rdn(c, a, pc, 1); }
static uint32_t sj_rd16(sh3_t *c, uint32_t a, uint32_t pc) { SJ_CNT(3); SJ_RDMB(a); return sj_rdn(c, a & ~1u, pc, 2); }
static uint32_t sj_rd32(sh3_t *c, uint32_t a, uint32_t pc) { SJ_CNT(3); SJ_RDMB(a); return sj_rdn(c, a & ~3u, pc, 4); }
static uint32_t sj_wr8(sh3_t *c, uint32_t a, uint32_t v, uint32_t pc)
{
	SJ_CNT(4);
	SJ_WRMB(a);
	c->pc = pc;
	slow_w(c, a, v & 0xff, 1);
	return c->test_irq | s_sj_flushed << 1;
}
static uint32_t sj_wr16(sh3_t *c, uint32_t a, uint32_t v, uint32_t pc)
{
	SJ_CNT(4);
	SJ_WRMB(a);
	c->pc = pc;
	slow_w(c, a & ~1u, v & 0xffff, 2);
	return c->test_irq | s_sj_flushed << 1;
}
static uint32_t sj_wr32(sh3_t *c, uint32_t a, uint32_t v, uint32_t pc)
{
	SJ_CNT(4);
	SJ_WRMB(a);
	c->pc = pc;
	slow_w(c, a & ~3u, v, 4);
	return c->test_irq | s_sj_flushed << 1;
}
static void sj_div1(sh3_t *c, uint32_t op)
{
	SJ_CNT(5);
	const unsigned pa = rbx_prof_enter(SH3_PA_HELPER);
	op_div1(c, (op >> 4) & 15, (op >> 8) & 15);
	rbx_prof_leave(pa);
}

// an instruction's operation as the interpreter's label does it (c->pc = pc, c->icount as SYNC leaves them; the
// timing before it and the cycles after it are the block's). Returns test_irq | flushed << 1
#define XN ((op >> 8) & 15)
#define XM ((op >> 4) & 15)
#define XRN c->r[XN]
#define XRM c->r[XM]
#define XSETT(cond) do { if (cond) c->sr |= SH_T; else c->sr &= ~SH_T; } while (0)
#define XRD8N(v, addr) do { uint32_t a_ = (addr); const uint8_t *p_ = FASTP(c->rd, a_); \
	(v) = p_ ? p_[(a_ & 0xfff) ^ 3] : slow_r(c, a_, 1); } while (0)
#define XRD16N(v, addr) do { uint32_t a_ = (addr) & ~1u; const uint8_t *p_ = FASTP(c->rd, a_); \
	(v) = p_ ? *(const uint16_t *)(p_ + ((a_ & 0xffe) ^ 2)) : slow_r(c, a_, 2); } while (0)
#define XRD32N(v, addr) do { uint32_t a_ = (addr) & ~3u; const uint8_t *p_ = FASTP(c->rd, a_); \
	(v) = p_ ? *(const uint32_t *)(p_ + (a_ & 0xffc)) : slow_r(c, a_, 4); } while (0)
#define XWR8N(addr, v) do { uint32_t a_ = (addr), v_ = (v); uint8_t *p_ = FASTP(c->wr, a_); \
	if (p_) p_[(a_ & 0xfff) ^ 3] = (uint8_t)v_; else slow_w(c, a_, v_ & 0xff, 1); } while (0)
#define XWR16N(addr, v) do { uint32_t a_ = (addr) & ~1u, v_ = (v); uint8_t *p_ = FASTP(c->wr, a_); \
	if (p_) *(uint16_t *)(p_ + ((a_ & 0xffe) ^ 2)) = (uint16_t)v_; else slow_w(c, a_, v_ & 0xffff, 2); } while (0)
#define XWR32N(addr, v) do { uint32_t a_ = (addr) & ~3u, v_ = (v); uint8_t *p_ = FASTP(c->wr, a_); \
	if (p_) *(uint32_t *)(p_ + (a_ & 0xffc)) = v_; else slow_w(c, a_, v_, 4); } while (0)
#define XRD8(v, addr) do { uint32_t pa_ = (addr); XRD8N(v, pa_); c->icount -= (int32_t)data_penalty(c, pa_, 0); } while (0)
#define XRD16(v, addr) do { uint32_t pa_ = (addr); XRD16N(v, pa_); c->icount -= (int32_t)data_penalty(c, pa_, 0); } while (0)
#define XRD32(v, addr) do { uint32_t pa_ = (addr); XRD32N(v, pa_); c->icount -= (int32_t)data_penalty(c, pa_, 0); } while (0)
#define XWR8(addr, v) do { uint32_t pa_ = (addr); XWR8N(pa_, v); c->icount -= (int32_t)data_penalty(c, pa_, 1); } while (0)
#define XWR16(addr, v) do { uint32_t pa_ = (addr); XWR16N(pa_, v); c->icount -= (int32_t)data_penalty(c, pa_, 1); } while (0)
#define XWR32(addr, v) do { uint32_t pa_ = (addr); XWR32N(pa_, v); c->icount -= (int32_t)data_penalty(c, pa_, 1); } while (0)

SH3_INLINE uint32_t sj_exec_body(sh3_t *c, uint32_t op, uint32_t h, uint32_t pc)
{
	c->pc = pc;
	SJ_CNT(6);
	if (s_sj_stat)
		s_sj_cnt[h]++;
	switch (h) {
	case H_NOP: break;
	case H_STC_SR: XRN = c->sr; break;
	case H_STC_GBR: XRN = c->gbr; break;
	case H_STC_VBR: XRN = c->vbr; break;
	case H_STC_SSR: XRN = c->ssr; break;
	case H_STC_SPC: XRN = c->spc; break;
	case H_STC_SGR: XRN = c->sgr; break;
	case H_STC_DBR: XRN = c->dbr; break;
	case H_STC_RBANK: XRN = c->rbnk[(c->sr & SH_RB) ? 0 : 1][XM & 7]; break;
	case H_STS_FPUL: XRN = c->fpul; break;
	case H_STS_FPSCR: XRN = c->fpscr & 0x003fffff; break;
	case H_MOVB_S0: XWR8(XRN + c->r[0], XRM); break;
	case H_MOVW_S0: XWR16(XRN + c->r[0], XRM); break;
	case H_MOVL_S0: XWR32(XRN + c->r[0], XRM); break;
	case H_MULL: c->macl = XRN * XRM; break;
	case H_CLRT: c->sr &= ~SH_T; break;
	case H_SETT: c->sr |= SH_T; break;
	case H_CLRS: c->sr &= ~SH_S; break;
	case H_SETS: c->sr |= SH_S; break;
	case H_CLRMAC: c->mach = 0; c->macl = 0; break;
	case H_DIV0U: c->sr &= ~(SH_M | SH_Q | SH_T); break;
	case H_MOVT: XRN = c->sr & SH_T; break;
	case H_STS_MACH: XRN = c->mach; break;
	case H_STS_MACL: XRN = c->macl; break;
	case H_STS_PR: XRN = c->pr; break;
	case H_MOVCAL: XWR32(XRN, c->r[0]); break;
	case H_MOVB_L0: { uint32_t v; XRD8(v, XRM + c->r[0]); XRN = SEXT8(v); } break;
	case H_MOVW_L0: { uint32_t v; XRD16(v, XRM + c->r[0]); XRN = SEXT16(v); } break;
	case H_MOVL_L0: { uint32_t v; XRD32(v, XRM + c->r[0]); XRN = v; } break;
	case H_MACL: op_mac_l(c, XM, XN); break;
	case H_MOVL_S4: XWR32(XRN + (op & 15) * 4, XRM); break;
	case H_MOVB_S: XWR8(XRN, XRM); break;
	case H_MOVW_S: XWR16(XRN, XRM); break;
	case H_MOVL_S: XWR32(XRN, XRM); break;
	case H_MOVB_M: { uint32_t d = XRM; XRN -= 1; XWR8(XRN, d); } break;
	case H_MOVW_M: { uint32_t d = XRM; XRN -= 2; XWR16(XRN, d); } break;
	case H_MOVL_M: { uint32_t d = XRM; XRN -= 4; XWR32(XRN, d); } break;
	case H_DIV0S: {
		uint32_t sr = c->sr & ~(SH_Q | SH_M | SH_T);
		if (XRN & 0x80000000) sr |= SH_Q;
		if (XRM & 0x80000000) sr |= SH_M;
		if ((XRM ^ XRN) & 0x80000000) sr |= SH_T;
		c->sr = sr;
		break;
	}
	case H_TST: XSETT((XRN & XRM) == 0); break;
	case H_AND: XRN &= XRM; break;
	case H_XOR: XRN ^= XRM; break;
	case H_OR: XRN |= XRM; break;
	case H_CMPSTR: {
		uint32_t t = XRN ^ XRM;
		if ((t >> 24) && ((t >> 16) & 0xff) && ((t >> 8) & 0xff) && (t & 0xff)) c->sr &= ~SH_T;
		else c->sr |= SH_T;
		break;
	}
	case H_XTRCT: XRN = (XRN >> 16) | (XRM << 16); break;
	case H_MULU: c->macl = (uint32_t)(uint16_t)XRN * (uint16_t)XRM; break;
	case H_MULS: c->macl = (uint32_t)((int32_t)(int16_t)XRN * (int16_t)XRM); break;
	case H_CMPEQ: XSETT(XRN == XRM); break;
	case H_CMPHS: XSETT(XRN >= XRM); break;
	case H_CMPGE: XSETT((int32_t)XRN >= (int32_t)XRM); break;
	case H_DIV1: op_div1(c, XM, XN); break;
	case H_DMULU: { uint64_t p = (uint64_t)XRN * XRM; c->mach = (uint32_t)(p >> 32); c->macl = (uint32_t)p; } break;
	case H_CMPHI: XSETT(XRN > XRM); break;
	case H_CMPGT: XSETT((int32_t)XRN > (int32_t)XRM); break;
	case H_SUB: XRN -= XRM; break;
	case H_SUBC: {
		uint32_t tmp1 = XRN - XRM;
		uint32_t tmp0 = XRN;
		XRN = tmp1 - (c->sr & SH_T);
		XSETT(tmp0 < tmp1);
		if (tmp1 < XRN) c->sr |= SH_T;
		break;
	}
	case H_SUBV: {
		int32_t dest = (XRN >> 31) & 1;
		int32_t src = ((XRM >> 31) & 1) + dest;
		XRN -= XRM;
		int32_t ans = ((XRN >> 31) & 1) + dest;
		XSETT(src == 1 && ans == 1);
		break;
	}
	case H_ADD: XRN += XRM; break;
	case H_DMULS: {
		int64_t p = (int64_t)(int32_t)XRN * (int32_t)XRM;
		c->mach = (uint32_t)((uint64_t)p >> 32);
		c->macl = (uint32_t)p;
		break;
	}
	case H_ADDC: {
		uint32_t tmp1 = XRN + XRM;
		uint32_t tmp0 = XRN;
		XRN = tmp1 + (c->sr & SH_T);
		XSETT(tmp0 > tmp1);
		if (tmp1 > XRN) c->sr |= SH_T;
		break;
	}
	case H_ADDV: {
		int32_t dest = (XRN >> 31) & 1;
		int32_t src = ((XRM >> 31) & 1) + dest;
		XRN += XRM;
		int32_t ans = ((XRN >> 31) & 1) + dest;
		if (src != 1) XSETT(ans == 1); else c->sr &= ~SH_T;
		break;
	}
	case H_SHLL: c->sr = (c->sr & ~SH_T) | ((XRN >> 31) & SH_T); XRN <<= 1; break;
	case H_SHLR: c->sr = (c->sr & ~SH_T) | (XRN & SH_T); XRN >>= 1; break;
	case H_SHAR: c->sr = (c->sr & ~SH_T) | (XRN & SH_T); XRN = (uint32_t)((int32_t)XRN >> 1); break;
	case H_STSM_MACH: XRN -= 4; XWR32(XRN, c->mach); break;
	case H_STSM_MACL: XRN -= 4; XWR32(XRN, c->macl); break;
	case H_STSM_PR: XRN -= 4; XWR32(XRN, c->pr); break;
	case H_STCM_SR: XRN -= 4; XWR32(XRN, c->sr); break;
	case H_STCM_GBR: XRN -= 4; XWR32(XRN, c->gbr); break;
	case H_STCM_VBR: XRN -= 4; XWR32(XRN, c->vbr); break;
	case H_ROTL: c->sr = (c->sr & ~SH_T) | ((XRN >> 31) & SH_T); XRN = (XRN << 1) | (XRN >> 31); break;
	case H_ROTR: c->sr = (c->sr & ~SH_T) | (XRN & SH_T); XRN = (XRN >> 1) | (XRN << 31); break;
	case H_ROTCL: {
		uint32_t t = (XRN >> 31) & SH_T;
		XRN = (XRN << 1) | (c->sr & SH_T);
		c->sr = (c->sr & ~SH_T) | t;
		break;
	}
	case H_ROTCR: {
		uint32_t t = (c->sr & SH_T) << 31;
		XSETT(XRN & SH_T);
		XRN = (XRN >> 1) | t;
		break;
	}
	case H_LDSM_MACH: { uint32_t v; XRD32(v, XRN); c->mach = v; XRN += 4; } break;
	case H_LDSM_MACL: { uint32_t v; XRD32(v, XRN); c->macl = v; XRN += 4; } break;
	case H_LDSM_PR: { uint32_t v; XRD32(v, XRN); c->pr = v; XRN += 4; } break;
	case H_LDCM_GBR: { uint32_t v; XRD32(v, XRN); c->gbr = v; XRN += 4; } break;
	case H_LDCM_VBR: { uint32_t v; XRD32(v, XRN); c->vbr = v; XRN += 4; } break;
	case H_SHLL2: XRN <<= 2; break;
	case H_SHLL8: XRN <<= 8; break;
	case H_SHLL16: XRN <<= 16; break;
	case H_SHLR2: XRN >>= 2; break;
	case H_SHLR8: XRN >>= 8; break;
	case H_SHLR16: XRN >>= 16; break;
	case H_LDS_MACH: c->mach = XRN; break;
	case H_LDS_MACL: c->macl = XRN; break;
	case H_LDS_PR: c->pr = XRN; break;
	case H_TAS: {
		uint32_t ea = XRN, t;
		XRD8(t, ea);
		XSETT(t == 0);
		XWR8(ea, t | 0x80);
		break;
	}
	case H_LDC_GBR: c->gbr = XRN; break;
	case H_LDC_VBR: c->vbr = XRN; break;
	case H_MACW: op_mac_w(c, XM, XN); break;
	case H_DT: XRN--; XSETT(XRN == 0); break;
	case H_CMPPZ: XSETT((int32_t)XRN >= 0); break;
	case H_CMPPL: XSETT((int32_t)XRN > 0); break;
	case H_SHAD: {
		uint32_t m = c->r[XM];
		if (!(m & 0x80000000)) XRN = XRN << (m & 0x1f);
		else if (!(m & 0x1f)) XRN = (XRN & 0x80000000) ? 0xffffffff : 0;
		else XRN = (uint32_t)((int32_t)XRN >> ((~m & 0x1f) + 1));
		break;
	}
	case H_SHLD: {
		uint32_t m = c->r[XM];
		if (!(m & 0x80000000)) XRN = XRN << (m & 0x1f);
		else if (!(m & 0x1f)) XRN = 0;
		else XRN = XRN >> ((~m & 0x1f) + 1);
		break;
	}
	case H_LDC_RBANK: c->rbnk[(c->sr & SH_RB) ? 0 : 1][XM & 7] = XRN; break;
	case H_STCM_RBANK: { uint32_t d = c->rbnk[(c->sr & SH_RB) ? 0 : 1][XM & 7]; XRN -= 4; XWR32N(XRN, d); } break;
	case H_LDCM_RBANK: { uint32_t v, m = XM; XRD32N(v, XRN); c->rbnk[(c->sr & SH_RB) ? 0 : 1][m & 7] = v; XRN += 4; } break;
	case H_STCM_SGR: XRN -= 4; XWR32N(XRN, c->sgr); break;
	case H_STCM_SSR: XRN -= 4; XWR32N(XRN, c->ssr); break;
	case H_LDCM_SSR: { uint32_t v; XRD32N(v, XRN); c->ssr = v; XRN += 4; } break;
	case H_LDC_SSR: c->ssr = XRN; break;
	case H_STCM_SPC: XRN -= 4; XWR32N(XRN, c->spc); break;
	case H_LDCM_SPC: { uint32_t v; XRD32N(v, XRN); c->spc = v; XRN += 4; } break;
	case H_LDC_SPC: c->spc = XRN; break;
	case H_STSM_FPUL: XRN -= 4; XWR32N(XRN, c->fpul); break;
	case H_LDSM_FPUL: { uint32_t v; XRD32N(v, XRN); c->fpul = v; XRN += 4; } break;
	case H_LDS_FPUL: c->fpul = XRN; break;
	case H_STSM_FPSCR: XRN -= 4; XWR32N(XRN, c->fpscr & 0x003fffff); break;
	case H_LDSM_FPSCR: { uint32_t v; XRD32N(v, XRN); c->fpscr = v & 0x003fffff; XRN += 4; } break;
	case H_LDS_FPSCR: c->fpscr = XRN & 0x003fffff; break;
	case H_STCM_DBR: XRN -= 4; XWR32N(XRN, c->dbr); break;
	case H_LDCM_DBR: { uint32_t v; XRD32N(v, XRN); c->dbr = v; XRN += 4; } break;
	case H_LDC_DBR: c->dbr = XRN; break;
	case H_MOVL_L4: { uint32_t v; XRD32(v, XRM + (op & 15) * 4); XRN = v; } break;
	case H_MOVB_L: { uint32_t v; XRD8(v, XRM); XRN = SEXT8(v); } break;
	case H_MOVW_L: { uint32_t v; XRD16(v, XRM); XRN = SEXT16(v); } break;
	case H_MOVL_L: { uint32_t v; XRD32(v, XRM); XRN = v; } break;
	case H_MOV: XRN = XRM; break;
	case H_MOVB_P: { uint32_t m = XM, n = XN, v; XRD8(v, c->r[m]); c->r[n] = SEXT8(v); if (n != m) c->r[m] += 1; } break;
	case H_MOVW_P: { uint32_t m = XM, n = XN, v; XRD16(v, c->r[m]); c->r[n] = SEXT16(v); if (n != m) c->r[m] += 2; } break;
	case H_MOVL_P: { uint32_t m = XM, n = XN, v; XRD32(v, c->r[m]); c->r[n] = v; if (n != m) c->r[m] += 4; } break;
	case H_NOT: XRN = ~XRM; break;
	case H_SWAPB: { uint32_t v = XRM; XRN = (v & 0xffff0000) | ((v & 0xff) << 8) | ((v >> 8) & 0xff); } break;
	case H_SWAPW: { uint32_t v = XRM; XRN = (v << 16) | (v >> 16); } break;
	case H_NEGC: {
		uint32_t t = XRM;
		XRN = 0u - t - (c->sr & SH_T);
		XSETT(t || (c->sr & SH_T));
		break;
	}
	case H_NEG: XRN = 0u - XRM; break;
	case H_EXTUB: XRN = XRM & 0xff; break;
	case H_EXTUW: XRN = XRM & 0xffff; break;
	case H_EXTSB: XRN = SEXT8(XRM); break;
	case H_EXTSW: XRN = SEXT16(XRM); break;
	case H_ADDI: XRN += SEXT8(op); break;
	case H_MOVB_S4R0: XWR8(XRM + (op & 15), c->r[0]); break;
	case H_MOVW_S4R0: XWR16(XRM + (op & 15) * 2, c->r[0]); break;
	case H_MOVB_L4R0: { uint32_t v; XRD8(v, XRM + (op & 15)); c->r[0] = SEXT8(v); } break;
	case H_MOVW_L4R0: { uint32_t v; XRD16(v, XRM + (op & 15) * 2); c->r[0] = SEXT16(v); } break;
	case H_CMPIM: XSETT(c->r[0] == SEXT8(op)); break;
	case H_MOVW_I: { uint32_t v; XRD16(v, pc + (op & 0xff) * 2 + 2); XRN = SEXT16(v); } break;
	case H_MOVB_SG: XWR8(c->gbr + (op & 0xff), c->r[0]); break;
	case H_MOVW_SG: XWR16(c->gbr + (op & 0xff) * 2, c->r[0]); break;
	case H_MOVL_SG: XWR32(c->gbr + (op & 0xff) * 4, c->r[0]); break;
	case H_MOVB_LG: { uint32_t v; XRD8(v, c->gbr + (op & 0xff)); c->r[0] = SEXT8(v); } break;
	case H_MOVW_LG: { uint32_t v; XRD16(v, c->gbr + (op & 0xff) * 2); c->r[0] = SEXT16(v); } break;
	case H_MOVL_LG: { uint32_t v; XRD32(v, c->gbr + (op & 0xff) * 4); c->r[0] = v; } break;
	case H_MOVA: c->r[0] = ((pc + 2) & ~3u) + (op & 0xff) * 4; break;
	case H_TSTI: XSETT(((op & 0xff) & c->r[0]) == 0); break;
	case H_ANDI: c->r[0] &= op & 0xff; break;
	case H_XORI: c->r[0] ^= op & 0xff; break;
	case H_ORI: c->r[0] |= op & 0xff; break;
	case H_TSTB: { uint32_t v; XRD8(v, c->gbr + c->r[0]); XSETT(((op & 0xff) & v) == 0); } break;
	case H_ANDB: { uint32_t ea = c->gbr + c->r[0], v; XRD8(v, ea); XWR8(ea, (op & 0xff) & v); } break;
	case H_XORB: { uint32_t ea = c->gbr + c->r[0], v; XRD8(v, ea); XWR8(ea, v ^ (op & 0xff)); } break;
	case H_ORB: { uint32_t ea = c->gbr + c->r[0], v; XRD8(v, ea); XWR8(ea, v | (op & 0xff)); } break;
	case H_MOVL_I: { uint32_t v; XRD32(v, ((pc + 2) & ~3u) + (op & 0xff) * 4); XRN = v; } break;
	case H_MOVI: XRN = SEXT8(op); break;
	default: break;   // (the transfers and the instructions left to the interpreter: never here)
	}
	return c->test_irq | s_sj_flushed << 1;
}
static uint32_t sj_exec(sh3_t *c, uint32_t op, uint32_t h, uint32_t pc)
{
	const unsigned pa = rbx_prof_enter(SH3_PA_HELPER);
	const uint32_t r = sj_exec_body(c, op, h, pc);
	rbx_prof_leave(pa);
	return r;
}

// the instructions left to the interpreter (they change the flow and test the interrupts as the DRC's helpers do, or
// sleep): a block ends before them. LDC SR / LDC.L SR: in a block, not in a delay slot
static int sj_interp_only(int h)
{
	return h == H_RTE || h == H_TRAPA || h == H_SLEEP;
}
static int sj_slot_ok(int h)
{
	return !sj_interp_only(h) && h != H_LDC_SR && h != H_LDCM_SR && h != H_BT && h != H_BF;
}
static int sj_delayed(int h)
{
	return h == H_BRA || h == H_BSR || h == H_BTS || h == H_BFS || h == H_RTS || h == H_JMP || h == H_JSR ||
	       h == H_BRAF || h == H_BSRF;
}
// the operations that may access memory or change test_irq (c->icount synced around them, r10 after)
static int sj_touches(int h)
{
	return op_mem(h) || h == H_TSTB || h == H_ANDB || h == H_XORB || h == H_ORB || h == H_MACL || h == H_MACW ||
	       h == H_STCM_RBANK || h == H_LDCM_RBANK || h == H_STCM_SGR || h == H_STCM_SSR || h == H_LDCM_SSR ||
	       h == H_STCM_SPC || h == H_LDCM_SPC || h == H_STSM_FPUL || h == H_LDSM_FPUL || h == H_STSM_FPSCR ||
	       h == H_LDSM_FPSCR || h == H_STCM_DBR || h == H_LDCM_DBR;
}

/***************************************************************************
    emitter
***************************************************************************/

// two buffers: the block's code (hot) and its slow paths (cold, put after the exits at the end); E writes to the
// current one, e_bcond / e_patch work inside it
#define SJ_COLD 4096
static uint32_t s_cold[SJ_COLD];
static unsigned s_n, s_nc;
static uint32_t *s_cb = NULL;
static unsigned *s_cn = &s_n, s_ccap = SJ_BUF;
static int s_full;
// (RBX_SH3_JITCAT=file, testing, ADR-399) every code word's kind, written to the file at exit with the blocks: SC_* in
// bits 0-3, the guest instructions that start at the word (hot code, up to 7) in bits 4-6, bit 7 a cold path's word.
// s_cat: the kind of the words being made (SJC / SJC_END around an emitter)
enum { SC_NONE, SC_OP, SC_CTX, SC_MEM, SC_TAG, SC_CYC, SC_EXIT, SC_CALL, SC_MISC, SC_N };
static uint8_t s_cat = SC_OP, s_catn;
static uint8_t s_hcat[SJ_BUF], s_ccat[SJ_COLD];
static uint8_t *s_sj_cat;      // (the code memory's words, NULL: off)
static char s_sj_catf[256];
static void sj_cat_dump(void);
static void sj_cat_block(sj_fn f, uint32_t pc, unsigned words, unsigned n);
#define SJC(k) const uint8_t sjc0_ = s_cat; s_cat = (uint8_t)(k)
#define SJC_END() (s_cat = sjc0_)
static void E(uint32_t w)
{
	if (*s_cn < s_ccap) {
		if (s_cb == s_cold)
			s_ccat[*s_cn] = (uint8_t)(s_cat | 0x80u);
		else {
			s_hcat[*s_cn] = (uint8_t)(s_cat | (s_catn > 7 ? 7u : s_catn) << 4);
			s_catn = 0;
		}
		s_cb[(*s_cn)++] = w;
	} else
		s_full = 1;   // (the block is thrown away)
}
#define SJ_XREF 1024
static unsigned s_hx_at[SJ_XREF], s_hx_to[SJ_XREF], s_nhx;   // hot branches to cold positions
static unsigned s_cx_at[SJ_XREF], s_cx_to[SJ_XREF], s_ncx;   // cold branches back to hot positions
static unsigned s_hot_sites[8], s_nhot;
// a hot branch to the next cold path (cond)
static void e_tocold(uint32_t cond)
{
	if (s_nhot < 8) {
		s_hot_sites[s_nhot++] = s_n;
		E(cond << 28 | 0x0a000000u);
	} else
		s_full = 1;
}
// the cold path starts: the branches e_tocold made since the last one go here
static void e_cold(void)
{
	for (unsigned k = 0; k < s_nhot; k++)
		if (s_nhx < SJ_XREF) {
			s_hx_at[s_nhx] = s_hot_sites[k];
			s_hx_to[s_nhx++] = s_nc;
		} else
			s_full = 1;
	s_nhot = 0;
	s_cb = s_cold;
	s_cn = &s_nc;
	s_ccap = SJ_COLD;
	if (s_eag) {   // (OPT2_EPEND: icount as before the block's entry took the cycles from before it)
		E(0xe0855006u);   // add r5, r5, r6
		s_eagc = 1;
		s_eagcomp = 1;   // (its entry with none gathered needs r6 = 0)
	}
}
// the cold path ends: back to the hot code where it is now
static void e_hot(void)
{
	if (s_eagc) {
		E(SJ_W_SUB56);
		s_eagc = 0;
	}
	if (s_ncx < SJ_XREF) {
		s_cx_at[s_ncx] = s_nc;
		s_cx_to[s_ncx++] = s_n;
	} else
		s_full = 1;
	E(0xea000000u);
	s_cb = s_sj_buf;
	s_cn = &s_n;
	s_ccap = SJ_BUF;
}
// (in the cold code) a conditional branch back to the hot code where it is now; the cold path goes on
static void e_hot_if(uint32_t cond)
{
	if (s_eagc)
		E(SJ_W_SUB56);   // (no flags changed)
	if (s_ncx < SJ_XREF) {
		s_cx_at[s_ncx] = s_nc;
		s_cx_to[s_ncx++] = s_n;
	} else
		s_full = 1;
	E(cond << 28 | 0x0a000000u);
	if (s_eagc)
		E(0xe0855006u);   // add r5, r5, r6
}
// (e_finish's end: the cold code after the hot, the cross branches patched)
static unsigned s_cold_base;   // (where the cold code went: e_finish moves the cold bl sites)
static void e_cold_append(void)
{
	const unsigned h = s_n;
	s_cold_base = h;
	if (h + s_nc > SJ_BUF) {
		s_full = 1;
		return;
	}
	memcpy(s_sj_buf + h, s_cold, s_nc * 4);
	memcpy(s_hcat + h, s_ccat, s_nc);
	s_n += s_nc;
	for (unsigned k = 0; k < s_nhx; k++)
		s_sj_buf[s_hx_at[k]] |= (h + s_hx_to[k] - s_hx_at[k] - 2) & 0x00ffffffu;
	for (unsigned k = 0; k < s_ncx; k++)
		s_sj_buf[h + s_cx_at[k]] |= (s_cx_to[k] - (h + s_cx_at[k]) - 2) & 0x00ffffffu;
}
#define COFS(f) ((uint32_t)offsetof(sh3_t, f))
#define RO(n) (4u * (uint32_t)(n))
static void e_ldr(int rt, uint32_t off) { E(0xe5940000u | (uint32_t)rt << 12 | off); }    // ldr rt, [r4, #off]
static void e_str(int rt, uint32_t off) { E(0xe5840000u | (uint32_t)rt << 12 | off); }    // str rt, [r4, #off]
// a field past 4 KB of c: r12 = r4 + the 4 KB part (an ARM immediate below 64 KB)
static void e_strf(int rt, uint32_t off)
{
	if (off < 4096) { e_str(rt, off); return; }
	E(0xe284ca00u | ((off >> 12) & 0xf));   // add r12, r4, #(off & 0xf000)
	E(0xe58c0000u | (uint32_t)rt << 12 | (off & 0xfff));
}
static void e_a0_flush(void)
{
	if (!s_a0p)
		return;
	s_a0p = 0;   // (r0, r12)
	SJC(SC_MISC);
	E(0xe3000000u | (s_a0v & 0xf000u) << 4 | (s_a0v & 0xfffu));   // movw r0, #op
	e_strf(0, COFS(arg0));
	SJC_END();
	if (s_cn != &s_n)
		s_a0p = 1;   // (the hot code goes on without it)
}
static void e_ldrf(int rt, uint32_t off)
{
	if (off < 4096) { e_ldr(rt, off); return; }
	E(0xe284ca00u | ((off >> 12) & 0xf));
	E(0xe59c0000u | (uint32_t)rt << 12 | (off & 0xfff));
}
static void e_mov(int rd, int rm) { E(0xe1a00000u | (uint32_t)rd << 12 | (uint32_t)rm); }
static uint32_t ubfx(int rd, int rn, int lsb, int w) { return 0xe7e00050u | (uint32_t)(w - 1) << 16 | (uint32_t)rd << 12 | (uint32_t)lsb << 7 | (uint32_t)rn; }
static uint32_t bfi(int rd, int rn, int lsb, int w) { return 0xe7c00010u | (uint32_t)(lsb + w - 1) << 16 | (uint32_t)rd << 12 | (uint32_t)lsb << 7 | (uint32_t)rn; }
static void e_imm(int rd, uint32_t v)   // movw / movt
{
	E(0xe3000000u | (v & 0xf000u) << 4 | (uint32_t)rd << 12 | (v & 0xfffu));
	if (v >> 16)
		E(0xe3400000u | (v >> 16 & 0xf000u) << 4 | (uint32_t)rd << 12 | (v >> 16 & 0xfffu));
}
static void e_imm2(int rd, uint32_t v)  // movw + movt (a fixed length)
{
	E(0xe3000000u | (v & 0xf000u) << 4 | (uint32_t)rd << 12 | (v & 0xfffu));
	E(0xe3400000u | (v >> 16 & 0xf000u) << 4 | (uint32_t)rd << 12 | (v >> 16 & 0xfffu));
}
static int arm_imm(uint32_t v)   // the 12-bit operand for v, -1: none
{
	for (int r = 0; r < 16; r++) {
		const uint32_t x = r ? (v << (2 * r)) | (v >> (32 - 2 * r)) : v;
		if (x < 256)
			return r << 8 | (int)x;
	}
	return -1;
}
static void e_addi(int rd, int rn, uint32_t v)   // rd = rn + v (r12 for a large v)
{
	int k;
	if (!v) {
		if (rd != rn)
			e_mov(rd, rn);
	} else if ((k = arm_imm(v)) >= 0)
		E(0xe2800000u | (uint32_t)rn << 16 | (uint32_t)rd << 12 | (uint32_t)k);
	else if ((k = arm_imm(0u - v)) >= 0)
		E(0xe2400000u | (uint32_t)rn << 16 | (uint32_t)rd << 12 | (uint32_t)k);
	else {
		e_imm(12, v);
		E(0xe080000cu | (uint32_t)rn << 16 | (uint32_t)rd << 12);
	}
}
// a data processing op with an immediate operand (opc: 0 and, 1 eor, 12 orr, 14 bic, 10 cmp, 8 tst ...), r12 if the
// immediate has no ARM form
static void e_dpi(uint32_t opc, int s, int rd, int rn, uint32_t v)
{
	const int k = arm_imm(v);
	if (k >= 0)
		E(0xe2000000u | opc << 21 | (uint32_t)s << 20 | (uint32_t)rn << 16 | (uint32_t)rd << 12 | (uint32_t)k);
	else {
		e_imm(12, v);
		E(0xe0000000u | opc << 21 | (uint32_t)s << 20 | (uint32_t)rn << 16 | (uint32_t)rd << 12 | 12u);
	}
}
static void e_rc_pre(void);
static void e_rc_post(void);
static void e_call(const void *fn)   // blx fn (r0-r3 the arguments; OPT_RC: the dirty guest registers written back first)
{
	s_nkl = 0;
	if (s_eag && !s_eagc)   // (OPT2_EPEND: a C call that would see icount without the cycles from before)
		s_eag_bad = 1;
	e_rc_pre();
	e_imm(12, (uint32_t)(uintptr_t)fn);
	E(0xe12fff3cu);
	e_rc_post();
}
static unsigned e_bcond(uint32_t cond) { E(cond << 28 | 0x0a000000u); return *s_cn - 1; }
static void e_patch(unsigned at) { s_cb[at] |= ((*s_cn - at - 2) & 0x00ffffffu); }
static void e_bufs_reset(void)
{
	s_cb = s_sj_buf;
	s_cn = &s_n;
	s_ccap = SJ_BUF;
	s_n = s_nc = s_nhx = s_ncx = s_nhot = 0;
}

// the exits (stubs after the block's code)
// (XK_SPLIT, OPT_UPD: icount < 0 -> exit next, else exit pend; XK_SPLIT2, OPT_SENT: r10 0 -> exit next, else icount
// back from the sentinel, then as XK_SPLIT)
// (OPT_SHR: one stub for an update point's exits, its routine decides: XK_G2 = XK_SPLIT2 and its exits, XK_G1 =
// XK_SPLIT and its, XK_SQ = an XK_SLICE with the interrupt's exit, XK_EQ = an XK_EXIT code 1 with it)
enum { XK_SLICE, XK_EXIT, XK_SPLIT, XK_SPLIT2, XK_G2, XK_G1, XK_SQ, XK_EQ };
static int8_t s_rch[17];   // (OPT_RC, below)
// (rch: the register cache's host registers when the exit was made, OPT_INLB may change them after)
static struct { uint8_t kind, dyn, pdyn, chain, code, q, look, inl; uint16_t qto; uint32_t next, pend, wb; int8_t rch[17]; } s_x[SJ_MAXX];
static unsigned s_nx;
static unsigned s_site_at[SJ_MAXX * 2], s_site_to[SJ_MAXX * 2], s_nsite;
static unsigned e_newx(int kind, uint32_t next, int dyn, uint32_t pend, int pdyn, int code, int chain)
{
	if (s_eag)
		s_eag_bad = 1;
	if (s_nx >= SJ_MAXX - 1) {
		s_full = 1;
		return s_nx - 1;
	}
	s_x[s_nx].kind = (uint8_t)kind;
	s_x[s_nx].next = next;
	s_x[s_nx].dyn = (uint8_t)dyn;
	s_x[s_nx].pend = pend;
	s_x[s_nx].pdyn = (uint8_t)pdyn;
	s_x[s_nx].code = (uint8_t)code;
	s_x[s_nx].chain = (uint8_t)(chain && !dyn && !(s_sj_dbg & 2));
	// (OPT_DYN: the end of a transfer to a register's address, on at c->pc: the next block looked up in the code)
	s_x[s_nx].look = (uint8_t)(chain && dyn && kind == XK_EXIT && code == 1 && SJ_OPT(OPT_DYN) && !(s_sj_dbg & 2));
	s_x[s_nx].q = 0;
	s_x[s_nx].inl = 0;
	s_x[s_nx].wb = s_rc ? s_rcl & s_rcd : 0;   // (OPT_RC: the dirty guest registers its stub writes back)
	memcpy(s_x[s_nx].rch, s_rch, sizeof(s_rch));
	return s_nx++;
}
static void e_bto(uint32_t cond, unsigned to)
{
	if (s_eag)   // (OPT2_EPEND: an exit before the first count-off)
		s_eag_bad = 1;
	if (s_nsite >= SJ_MAXX * 2) {
		s_full = 1;
		return;
	}
	s_site_at[s_nsite] = s_cn == &s_nc ? s_nc | 0x80000000u : s_n;   // (a cold site: patched after e_cold_append)
	s_site_to[s_nsite++] = to;
	E(cond << 28 | 0x0a000000u);
}

// the shared routines at the start of the code memory; bl to one patched at install
// SR_DPEN0/1: data_penalty(c, r11, write), r5 -= it; SR_UNC0/1: its not cacheable cases inline (else SR_DPEN*);
// SR_APEN: access_penalty(c, r0, 0), r5 -= it (r0-r3, r12 clobbered)
// SR_DP0/1: data_penalty inline (else SR_UNC* / SR_DPEN*); SR_IC: icache_penalty inline (else SR_APEN / the C function)
// (OPT_SHR, ADR-166) SR_RD0 + 2 * (0 byte, 1 word, 2 long) + sign: an access's slow load (bl; r11 the address, r2 the
// pc, the value in r0); SR_WF0 + size index: the store to a page with translated code outside its granules (r12
// link: r11 the address, r1 the value; Z set when done, else clear: SR_WC0 + size index, bl, r3 the pc); SR_TP0/1:
// the calibrated model's cold path (r12 link, r5 -= the cost, flags as subs r5 / ge on a hit); SR_G2, G1, SQ, EQ (+1:
// the dynamic one, no next word): the update points' exits (bl, then next)
enum { SR_EXIT, SR_EXITD, SR_DPEN0, SR_DPEN1, SR_UNC0, SR_UNC1, SR_APEN, SR_DP0, SR_DP1, SR_IC, SR_DLOOK, SR_DLOOK2,
       SR_RD0, SR_WF0 = SR_RD0 + 6, SR_WC0 = SR_WF0 + 3, SR_TP0 = SR_WC0 + 3, SR_G2 = SR_TP0 + 2, SR_G2D, SR_G1, SR_G1D,
       SR_SQ, SR_SQD, SR_EQ, SR_EQD, SR_TPL0, SR_TPL1, SR_DLOOK2Z, SR_TPF0, SR_TPF1, SR_TPLR0, SR_TPFR0 = SR_TPLR0 + 6,
       SR_TPFX0 = SR_TPFR0 + 6, SR_SHX0 = SR_TPFX0 + 2, SR_SHT0 = SR_SHX0 + 4, SR_TPS0 = SR_SHT0 + 4,
       SR_N = SR_TPS0 + 4 };
       // (SR_TPS* + 2 * (1: lr link, else r12) + write: SR_TP* / SR_TPL* that also takes the set's shadow lines away, OPT2_SHD)
       // (SR_SHX* / SR_SHT* + 2 * write + (1: r12 link, else lr), OPT2_SHD)
       // (SR_TPFX*: SR_TP* that returns at once as SR_TPF* does, r12 link, OPT2_TPFC)
       // (SR_TPL*: SR_TP* with the return in lr, OPT2_TPL; SR_DLOOK2Z: SR_DLOOK2 for none gathered, OPT2_DZ; SR_TPF*:
       // SR_TPL* that returns at once with lt and cs when icount < 0 (its subs / cmp leaves cc on lt), OPT2_TPC;
       // SR_TPLR* / SR_TPFR* + 2 * (0 r6, 1 r8, 2 r10) + write: the address in that register, OPT2_TPC)
#define SJ_MAXBL 2048
static unsigned s_sr_at[SR_N];
static unsigned s_bl_at[SJ_MAXBL], s_nbl;
static uint8_t s_bl_to[SJ_MAXBL];
static void e_bl_raw(int sr)
{
	s_nkl = 0;
	if (s_nbl >= SJ_MAXBL) {
		s_full = 1;
		s_nbl = 0;
	}
	s_bl_at[s_nbl] = s_cn == &s_nc ? s_nc | 0x80000000u : s_n;   // (a cold site: moved by e_finish)
	s_bl_to[s_nbl++] = (uint8_t)sr;
	E(0xeb000000u);
}
static void e_b_r12(int sr)   // (OPT_SHR: a shared routine with the return address in r12; lr kept)
{
	s_nkl = 0;
	E(0xe28fc000u);   // add r12, pc, #0 (the word after the b)
	if (s_nbl >= SJ_MAXBL) {
		s_full = 1;
		s_nbl = 0;
	}
	s_bl_at[s_nbl] = s_cn == &s_nc ? s_nc | 0x80000000u : s_n;
	s_bl_to[s_nbl++] = (uint8_t)sr;
	E(0xea000000u);
}
static int e_lr_live(void);
static void e_shd_call(int sr)   // (OPT2_SHD: SR_SHX* / SR_SHT* + 2 * write; bl, or the r12 link when lr holds a guest)
{
	if (e_lr_live())
		e_b_r12(sr + 1);
	else
		e_bl_raw(sr);
}
static void e_bl(int sr)   // (a shared routine: lr and the routine's C call as e_call)
{
	e_rc_pre();
	e_bl_raw(sr);
	e_rc_post();
}

// the block's compile state: cycles gathered and not counted off (s_pend, + r6 when s_pdyn), r10 maybe set, the pc
// in c->pc (a slot of a transfer to a register's address)
static uint32_t s_pend;
static int s_pdyn, s_r10, s_dyn;
static int s_sj_inslot;   // (ADR-175: a delay slot being translated)

// OPT_RC (ADR-140): the register cache of a block. Guest g (R0-R15, 16 = SR) in host register s_rch[g] (r10, lr or
// r6; r6 only once s_pdyn is 0: until then g is used in c), loaded at its first use (s_rcl), dirty when written
// (s_rcd). Written back at every exit (the stub, before r6 is set), before every C call and shared routine (lr is
// reloaded after one in the cold code, forgotten in the hot), forgotten where a helper may change it. The hot code
// is one straight path (its cold paths come back to the point they left), so the state at each point is known
#define RC_SR 16
// (s_rc, s_rcl, s_rcd: at the options)
static int8_t s_rch[17];

static uint32_t s_sj_irqf;       // (OPT_RC: r10's test_irq | flushed << 1; 0 at a block's entry: sj_run clears it)
static uint32_t rc_off(int g) { return g == RC_SR ? COFS(sr) : RO(g); }
static int rc_h(int g)   // (the host register of g now, -1: in c)
{
	if (!s_rc || s_rch[g] < 0 || (s_rch[g] == 6 && s_pdyn))
		return -1;
	return s_rch[g];
}
// a register with g's value: its host register (loaded now at the first use) or s loaded from c
static int e_rg(int g, int s)
{
	const int h = rc_h(g);
	SJC(SC_CTX);
	if (h < 0) {
		e_ldr(s, rc_off(g));
		SJC_END();
		return s;
	}
	if (!((s_rcl >> g) & 1)) {
		e_ldr(h, rc_off(g));
		s_rcl |= 1u << g;
	}
	SJC_END();
	return h;
}
// the register to compute g's new value into (its host register or s), then e_rw(g, it)
static int e_rd(int g, int s) { const int h = rc_h(g); return h < 0 ? s : h; }
static void e_rw(int g, int r)
{
	const int h = rc_h(g);
	SJC(SC_CTX);
	if (h < 0) {
		e_str(r, rc_off(g));
		SJC_END();
		return;
	}
	if (r != h)
		e_mov(h, r);
	SJC_END();
	s_rcl |= 1u << g;
	s_rcd |= 1u << g;
}
// the dirty ones of mask to c (in the hot code: clean after it)
static void e_rc_wb(uint32_t mask)
{
	if (!s_rc)
		return;
	const uint32_t m = s_rcl & s_rcd & mask;
	SJC(SC_CTX);
	for (int g = 0; g < 17; g++)
		if ((m >> g) & 1)
			e_str(s_rch[g], rc_off(g));
	SJC_END();
	if (s_cn == &s_n)
		s_rcd &= ~m;
}
// (hot code, after e_rc_wb: c has them) the host registers of mask not holding their guests any more
static void e_rc_kill(uint32_t mask)
{
	s_rcl &= ~mask;
	s_rcd &= ~mask;
}
static void e_rc_pre(void) { e_rc_wb(~0u); }
static int e_lr_live(void)   // (lr holds a guest register at this point of the hot code)
{
	if (!s_rc)
		return 0;
	for (int g = 0; g < 17; g++)
		if (s_rch[g] == 14 && ((s_rcl >> g) & 1))
			return 1;
	return 0;
}
static void e_rc_post(void)
{
	if (!s_rc)
		return;
	for (int g = 0; g < 17; g++)
		if (s_rch[g] == 14 && ((s_rcl >> g) & 1)) {
			if (s_cn == &s_n)
				e_rc_kill(1u << g);
			else {
				SJC(SC_CTX);
				e_ldr(14, rc_off(g));   // (the cold code goes back to a hot point that has it)
				SJC_END();
			}
		}
}
// the flag r10 held, for a test: r10, or (OPT_RC) s_sj_irqf in r12
static int e_flag(void)
{
	if (!SJ_RCF)
		return 10;
	e_imm(12, (uint32_t)(uintptr_t)&s_sj_irqf);
	E(0xe59cc000u);   // ldr r12, [r12]
	return 12;
}
// the flag computed in r to where e_flag finds it
static void e_flag_set(int r)
{
	if (!SJ_RCF) {
		if (r != 10)
			e_mov(10, r);
		return;
	}
	e_imm(12, (uint32_t)(uintptr_t)&s_sj_irqf);
	E(0xe58c0000u | (uint32_t)r << 12);   // str r, [r12]
}

static unsigned s_sj_entry;   // (words of e_begin: where a chained jump from another block enters)
static uint32_t s_tpos, s_tcond;   // (OPT_TF: the host flags hold T as condition s_tcond while the hot code is at s_tpos)
static void e_begin(sh3_t *c)
{
	e_bufs_reset();
	s_nx = s_nsite = s_nbl = 0;
	s_full = 0;
	s_tpos = ~0u;
	s_kmask = 0;
	s_nkl = 0;
	s_sk = 0;
	s_rc = 0;
	s_rcl = s_rcd = 0;
	s_catn = 0;
	s_btag = 0;
	s_apx_frac = 128;   // (ADR-413: the block's fractions rounded)
	s_cat = SC_EXIT;   // (the prologue, the entry; each instruction's emitters set theirs)
	E(SJ_R9 ? 0xe92d4ff8u : 0xe92d4df0u);   // push {r3-r11, lr} / push {r4-r8, r10, r11, lr}
	e_imm2(4, (uint32_t)(uintptr_t)c);
	e_ldr(5, COFS(icount));
	E(0xe284ca00u | ((COFS(jpend) >> 12) & 0xf));               // add r12, r4, #hi
	E(0xe59c6000u | (COFS(jpend) & 0xfff));                     // ldr r6, [r12, #lo]
	e_imm2(7, (uint32_t)(uintptr_t)c->rd);
	if (!SJ_R8)
		e_imm2(8, (uint32_t)(uintptr_t)c->wr);
	if (SJ_R9)
		e_imm2(9, (uint32_t)(uintptr_t)&c->cs[0]);   // (OPT_TBASE: r9 = the tag array and the line shadow, ADR-405)
	E(0xe3a0a000u);   // mov r10, #0
	if (SJ_OPT2(OPT2_EPEND))   // (the prologue's last word: a nop, or a jump past the r6 = 0 below, sj_eag_end)
		E(SJ_W_NOP);
	s_sj_entry = s_n;
	s_eag = s_eagc = s_eag_bad = s_eagcomp = 0;
	if (SJ_OPT2(OPT2_EPEND)) {   // (the sub r5, r5, r6 when the block takes them at its entry, else r6 = 0)
		s_eagw = s_n;
		E(SJ_W_NOP);
		s_eag = s_eag_try;
	}
	if (s_sj_prof && s_sj_nprof < SJ_PROF_N) {   // (RBX_SH3_JITPROF: the block's entries, chained ones too)
		e_imm2(12, (uint32_t)(uintptr_t)&s_sj_profr[s_sj_nprof].n);
		E(0xe59c0000u);   // ldr r0, [r12]
		E(0xe2800001u);   // add r0, r0, #1
		E(0xe58c0000u);   // str r0, [r12]
	}
	s_pend = 0;
	s_pdyn = 1;
	s_r10 = 0;
	s_dyn = 0;
	s_sj_inslot = 0;
	s_a0p = 0;
	s_cat = SC_OP;
}

// an XK_EXIT's stub (after its interrupt test): the dirty registers written back, r6, the chain slot, the exit
static void e_stub1(unsigned k);
static void e_stub(unsigned k)
{
	SJC(SC_CTX);
	for (int g = 0; g < 17; g++)   // (OPT_RC: before r6 is set)
		if ((s_x[k].wb >> g) & 1)
			e_str(s_x[k].rch[g], rc_off(g));
	s_cat = SC_EXIT;
	e_stub1(k);
	SJC_END();
}
static void e_stub1(unsigned k)
{
	const int dsite = s_x[k].dyn && s_x[k].look && SJ_OPT(OPT_DSITE) && s_sj_ds && s_sj_nds < SJ_DS_N;
	// (OPT2_DZ: a site with none gathered keeps the target's entry past its sub r5, r5, r6: SR_DLOOK2Z)
	const int dz = dsite && SJ_OPT2(OPT2_DZ) && SJ_OPT2(OPT2_EPEND) && s_x[k].kind == XK_EXIT && !s_x[k].pdyn &&
	               !s_x[k].pend;
	if (s_x[k].kind == XK_EXIT) {
		const uint32_t p = s_x[k].pend;
		if (s_x[k].pdyn)
			e_addi(6, 6, p);
		else
			e_imm(6, p);
	}
	if (s_x[k].chain)
		E(0xe1a00000u);   // the slot (nop)
	const uint32_t code = (s_x[k].kind == XK_EXIT ? s_x[k].code : 0) | (s_x[k].chain ? 0x100u : 0) |
	                      (s_x[k].dyn ? 0x200u : 0);   // (0x200: RBX_SH3_JITPROF's count only)
	if (dsite) {
		// (OPT_DSITE: ldr r0, pc; r12 = the slot; ldm r12, {r1, r2}; cmp r0, r1; bxeq r2; else SR_DLOOK2)
		uint32_t *const ds = s_sj_ds[s_sj_nds++];
		ds[0] = 1;
		ds[1] = 0;
		e_ldr(0, COFS(pc));
		if (SJ_OPT(OPT_DPC))
			E(0xe59fc010u);   // ldr r12, [pc, #16] (OPT_DPC: the slot's address after the code word)
		else
			e_imm2(12, (uint32_t)(uintptr_t)ds);
		E(0xe89c0006u);   // ldm r12, {r1, r2}
		E(0xe1500001u);   // cmp r0, r1
		E(0x012fff12u);   // bxeq r2
		e_bl_raw(dz ? SR_DLOOK2Z : SR_DLOOK2);
		E(code);
		if (SJ_OPT(OPT_DPC))
			E((uint32_t)(uintptr_t)ds);
	} else if (s_x[k].dyn) {
		e_bl_raw(s_x[k].look ? SR_DLOOK : SR_EXITD);
		E(code);
	} else {
		e_bl_raw(SR_EXIT);
		E(s_x[k].next);
		E(code);
	}
}

static void e_finish1(void);
static void e_finish(void)
{
	SJC(SC_EXIT);
	e_finish1();
	SJC_END();
}
static void e_finish1(void)
{
	unsigned at[SJ_MAXX], ord[SJ_MAXX], first = SJ_MAXX;
	// (OPT2_FALL: the hot code's last word a jump to an exit's stub, no cold path back to the word after it: that stub
	// first, where the jump was)
	if (SJ_OPT2(OPT2_FALL) && s_n && s_sj_buf[s_n - 1] == 0xea000000u && s_nsite && s_site_at[s_nsite - 1] == s_n - 1) {
		int ok = s_site_to[s_nsite - 1] < s_nx;
		for (unsigned k = 0; k < s_ncx && ok; k++)
			if (s_cx_to[k] >= s_n)
				ok = 0;
		if (ok) {
			first = s_site_to[s_nsite - 1];
			s_nsite--;
			s_n--;
			s_sj_nfall++;
		}
	}
	for (unsigned k = 0, i = 0; k < s_nx; k++)
		if (k != first)
			ord[i++ + (first < SJ_MAXX)] = k;
	if (first < SJ_MAXX)
		ord[0] = first;
	for (unsigned kk = 0; kk < s_nx; kk++) {
		const unsigned k = ord[kk];
		at[k] = s_n;
		if (s_x[k].inl)   // (OPT2_XIN: made in the hot code)
			continue;
		if (s_x[k].kind >= XK_G2) {   // (OPT_SHR: the dirty registers, [r6 as XK_EXIT's], the routine, [next])
			s_cat = SC_CTX;
			for (int g = 0; g < 17; g++)
				if ((s_x[k].wb >> g) & 1)
					e_str(s_x[k].rch[g], rc_off(g));
			s_cat = SC_EXIT;
			if (s_x[k].kind == XK_EQ) {
				if (s_x[k].pdyn)
					e_addi(6, 6, s_x[k].pend);
				else
					e_imm(6, s_x[k].pend);
			}
			e_bl_raw((s_x[k].kind == XK_G2 ? SR_G2 : s_x[k].kind == XK_G1 ? SR_G1 : s_x[k].kind == XK_SQ ? SR_SQ : SR_EQ) +
			         (s_x[k].dyn ? 1 : 0));
			if (!s_x[k].dyn)
				E(s_x[k].next);
			continue;
		}
		if (s_x[k].kind == XK_SPLIT2) {
			E(0xe3500000u | (uint32_t)e_flag() << 16);   // cmp r10, #0
			e_bto(0x0, s_x[k].next);
			e_imm(12, (uint32_t)(uintptr_t)&s_sj_stash);
			E(0xe59cc000u);   // ldr r12, [r12]
			E(0xe2455103u);   // sub r5, r5, #0xc0000000
			E(0xe085500cu);   // add r5, r5, r12
		}
		if (s_x[k].kind == XK_SPLIT || s_x[k].kind == XK_SPLIT2) {
			E(0xe3550000u);   // cmp r5, #0
			e_bto(0xb, s_x[k].next);
			e_bto(0xe, s_x[k].pend);
			continue;
		}
		if (s_x[k].q) {   // (the interrupt's exit when r10 bit 0 is set)
			E(0xe3100001u | (uint32_t)e_flag() << 16);   // tst r10, #1
			e_bto(0x1, s_x[k].qto);
		}
		e_stub(k);
	}
	for (unsigned k = 0; k < s_nsite; k++)
		if (!(s_site_at[k] >> 31))
			s_sj_buf[s_site_at[k]] |= (at[s_site_to[k]] - s_site_at[k] - 2) & 0x00ffffffu;
	e_cold_append();
	for (unsigned k = 0; k < s_nsite; k++)
		if (s_site_at[k] >> 31) {
			const unsigned w = s_cold_base + (s_site_at[k] & 0x7fffffffu);
			s_sj_buf[w] |= (at[s_site_to[k]] - w - 2) & 0x00ffffffu;
		}
	for (unsigned k = 0; k < s_nbl; k++)
		if (s_bl_at[k] >> 31)
			s_bl_at[k] = s_cold_base + (s_bl_at[k] & 0x7fffffffu);
}

// leave for next (code 1: on at next, 2: the interrupt test first) with the cycles gathered
static void e_exit1(uint32_t next, int dyn, int code, int chain);
static void e_exit(uint32_t next, int dyn, int code, int chain)
{
	SJC(SC_EXIT);
	e_exit1(next, dyn, code, chain);
	SJC_END();
}
static void e_exit1(uint32_t next, int dyn, int code, int chain)
{
	e_a0_flush();
	const unsigned x = e_newx(XK_EXIT, next, dyn, s_pend, s_pdyn, code, chain);
	// (OPT2_XIN: a known target's stub in the hot code where its jump would be; the code after it is reached by
	// branches only, a conditional transfer's not taken one. The stub's bl forgets no known line of the hot code. Not
	// a stub with no word for r6: the word before its chain slot would be the hot code's, which sj_chain looks at)
	if (SJ_OPT2(OPT2_XIN) && !dyn && s_cn == &s_n && !s_full && s_x[x].kind == XK_EXIT && !s_x[x].q &&
	    !(s_x[x].pdyn && !s_x[x].pend)) {
		const unsigned nkl = s_nkl;
		s_x[x].inl = 1;
		e_stub(x);
		s_nkl = nkl;
		s_sj_nxin++;
		return;
	}
	e_bto(0xe, x);
}
// MAME's update point: the gathered cycles counted off; the slice ends when icount < 0 and no interrupt is to be
// tested (with one: the interrupt test, which ends the slice after it)
// (r5 -= the gathered cycles; OPT_UPD: the last subtraction sets the flags as cmp r5, #0 would: icount is far from
// overflowing, so N is lt)
static void e_countoff1(void);
static void e_countoff(void)
{
	SJC(SC_CYC);
	e_countoff1();
	SJC_END();
}
static void e_countoff1(void)
{
	const int s = SJ_OPT(OPT_UPD);
	if (s_eag) {   // (OPT2_EPEND: the block's entry subtracts r6; not when this count-off is in a cold path only)
		if (s_cn != &s_n)
			s_eag_bad = 1;
		s_sj_buf[s_eagw] = SJ_W_SUB56;
		s_eag = 0;
		s_pdyn = 0;
	}
	if (s_pdyn)
		E((s && !s_pend ? 0xe0555006u : 0xe0455006u));   // sub(s) r5, r5, r6
	if (s_pend) {
		const int k = arm_imm(s_pend);
		if (k >= 0)
			E((s ? 0xe2555000u : 0xe2455000u) | (uint32_t)k);   // sub(s) r5, r5, #k
		else {
			e_imm(12, s_pend);
			E(s ? 0xe055500cu : 0xe045500cu);
		}
	}
	if (!s || (!s_pend && !s_pdyn))
		E(0xe3550000u);   // cmp r5, #0
	s_pend = 0;
	s_pdyn = 0;
}
// (XK_SPLIT2 / XK_SPLIT and their exits: the slice's end, the interrupt's, on; OPT_SHR: one XK_G2 / XK_G1)
static unsigned e_split(int kind, uint32_t next, int dyn)
{
	if (s_shr)
		return e_newx(kind == XK_SPLIT2 ? XK_G2 : XK_G1, next, dyn, 0, 0, 0, 0);
	const unsigned z = e_newx(kind, 0, dyn, 0, 0, 0, 0);
	const unsigned x = e_newx(XK_SLICE, next, dyn, 0, 0, 0, 0);
	s_x[x].q = 1;
	s_x[x].qto = (uint16_t)e_newx(XK_EXIT, next, dyn, 0, 0, 2, 0);
	const unsigned y = e_newx(XK_EXIT, next, dyn, 0, 0, 1, 0);
	s_x[y].q = 1;
	s_x[y].qto = (uint16_t)e_newx(XK_EXIT, next, dyn, 0, 0, 2, 0);
	s_x[z].next = x;   // (the split: icount < 0 -> x, else y)
	s_x[z].pend = y;
	return z;
}
static void e_update(uint32_t next, int dyn)
{
	e_a0_flush();
	SJC(SC_CYC);
	e_countoff();
	unsigned x;
	if (s_r10 && s_shr)
		x = e_newx(XK_SQ, next, dyn, 0, 0, 0, 0);
	else {
		x = e_newx(XK_SLICE, next, dyn, 0, 0, 0, 0);
		if (s_r10) {
			s_x[x].q = 1;
			s_x[x].qto = (uint16_t)e_newx(XK_EXIT, next, dyn, 0, 0, 2, 0);
		}
	}
	e_bto(0xb, x);    // blt
	SJC_END();
}
// the interrupt test after a call that may have set test_irq (or flushed the blocks: leave, unchained)
static void e_irqtest(uint32_t next, int dyn)
{
	if (!s_r10)
		return;
	e_a0_flush();
	SJC(SC_CYC);
	E(0xe3500000u | (uint32_t)e_flag() << 16);   // cmp r10, #0
	unsigned x;
	if (s_shr)
		x = e_newx(XK_EQ, next, dyn, s_pend, s_pdyn, 1, 0);
	else {
		x = e_newx(XK_EXIT, next, dyn, s_pend, s_pdyn, 1, 0);
		s_x[x].q = 1;
		s_x[x].qto = (uint16_t)e_newx(XK_EXIT, next, dyn, s_pend, s_pdyn, 2, 0);
	}
	e_bto(0x1, x);    // bne
	s_r10 = 0;
	SJC_END();
}
// the count-off (upd) and the interrupt test after an instruction: OPT_UPD with r10 maybe set, one test in the hot
// code (subs r5 ...; cmppl r10, #0; bne) to a stub that takes the same exits as e_update then e_irqtest
static void e_update_irq1(uint32_t next, int dyn, int upd);
static void e_update_irq(uint32_t next, int dyn, int upd)
{
	if (upd || s_r10)
		e_a0_flush();
	SJC(SC_CYC);
	e_update_irq1(next, dyn, upd);
	SJC_END();
}
static void e_update_irq1(uint32_t next, int dyn, int upd)
{
	if (upd && s_r10 == 2) {   // (OPT_SENT: r10 set -> r5 below 0)
		e_countoff();
		e_bto(0xb, e_split(XK_SPLIT2, next, dyn));    // blt
		s_r10 = 0;
		return;
	}
	if (!upd || !s_r10 || !SJ_OPT(OPT_UPD)) {
		if (upd)
			e_update(next, dyn);
		e_irqtest(next, dyn);
		return;
	}
	e_countoff();
	E(0x53500000u | (uint32_t)e_flag() << 16);   // cmppl r10, #0
	e_bto(0x1, e_split(XK_SPLIT, next, dyn));    // bne
	s_r10 = 0;
}

// (OPT_FUSE) the exits e_update_irq's test takes (r5 < 0 after its count-off), made where the test is
static unsigned e_upd_exits(uint32_t next, int dyn)
{
	if (s_r10 == 2)
		return e_split(XK_SPLIT2, next, dyn);
	return e_newx(XK_SLICE, next, dyn, 0, 0, 0, 0);
}

// the T bit from the host condition cond (after a compare)
static void e_tflags(uint32_t cond)   // (OPT_TF: the host flags hold T as cond here)
{
	if (s_cn == &s_n) {
		s_tpos = s_n;
		s_tcond = cond;
	}
}
static void e_sett(uint32_t cond)
{
	const int r = e_rg(RC_SR, 2), d = e_rd(RC_SR, 2);
	E(0xe3c00001u | (uint32_t)r << 16 | (uint32_t)d << 12);   // bic r2, r2, #1
	E(cond << 28 | 0x03800001u | (uint32_t)d << 16 | (uint32_t)d << 12);   // orr<cond> r2, r2, #1
	e_rw(RC_SR, d);
	e_tflags(cond);
}
// a conditional transfer's branch when it is not taken (bt: taken on T set): on the host flags when nothing was
// emitted since the T bit was set (OPT_TF), else on c->sr
static unsigned e_tbranch(int bt)
{
	if (s_eag)   // (OPT2_EPEND: the path not taken drops the cycles from before the block)
		s_eag_bad = 1;
	if (SJ_OPT(OPT_TF) && s_cn == &s_n && s_tpos == s_n)
		return e_bcond(bt ? s_tcond ^ 1 : s_tcond);
	E(0xe3100001u | (uint32_t)e_rg(RC_SR, 0) << 16);   // tst r0, #1
	return e_bcond(bt ? 0x0 : 0x1);
}
// the pc of the instruction (its address + 2, or the transfer's target in a slot) -> rd
static void e_pcv(int rd, uint32_t pcv)
{
	if (s_dyn)
		e_ldr(rd, COFS(pc));
	else
		e_imm(rd, pcv);
}
// (ADR-175) a load's pc for sj_rd*: bit 0 set in a delay slot (s_sj_inslot; s_dyn is a slot's)
static void e_pcv_ld(uint32_t pcv)
{
	if (s_dyn) {
		e_ldr(2, COFS(pc));
		E(0xe3822001u);   // orr r2, r2, #1
	} else
		e_imm(2, pcv | (uint32_t)s_sj_inslot);
}

/***************************************************************************
    the timing model's common case inline (sh3.c cache_access: a hit on the way used last, lru 3, changes nothing but
    the dirty bit of a write; the interpreter's hint is only its shortcut to the same answer), else its C functions
***************************************************************************/

#define SJ_CACHE COFS(cache)
// the cache line of the address in ra (not r1-r3): falls through at a hit on the line's way used last (r3 = that
// way's entry), else e_tocold to the next cold path (not cacheable, not in the cache, or the LRU to update: the C
// function decides). Clobbers r1-r3
static void e_cacheable(int ra)   // Z clear when the address in ra is cacheable. Clobbers r1
{
	E(0xe1a01ea0u | (uint32_t)ra);           // lsr r1, ra, #29
	E(0xe3510005u);                          // cmp r1, #5
	E(0x13510007u);                          // cmpne r1, #7
}
static void e_mru2(int ra, int test);
static void e_mru(int ra) { e_mru2(ra, 1); }
static void e_mru2(int ra, int test)
{
	if (test) {
		e_cacheable(ra);
		e_tocold(0x0);                       // beq: not cacheable
	}
	E(ubfx(1, ra, 4, 25));                   // r1 = (a & 0x1fffffff) / 16
	E(0xe20120ffu);                          // and r2, r1, #255
	E(0xe0843282u);                          // add r3, r4, r2, lsl #5
	e_addi(3, 3, SJ_CACHE);
	E(0xe5932000u);                          // ldr r2, [r3]
	E(0xe1520001u);                          // cmp r2, r1
	for (int w = 1; w < 4; w++) {
		E(0x15b32008u);                      // ldrne r2, [r3, #8]!
		E(0x11520001u);                      // cmpne r2, r1
	}
	e_tocold(0x1);                           // bne: not in the cache
	E(0xe5d32004u);                          // ldrb r2, [r3, #4] (lru)
	E(0xe3520003u);                          // cmp r2, #3
	e_tocold(0x1);                           // bne: the C function updates the LRU
}
static uint32_t sj_apen(sh3_t *c, uint32_t a, uint32_t w)
{
	SJ_CNT(2);
	const unsigned pa = rbx_prof_enter(SH3_PA_PENALTY);
	const uint32_t v = access_penalty(c, a, (int)w);
	rbx_prof_leave(pa);
	return v;
}
// (the fields access_penalty's bus part uses, in one 4 KB part of c past the cache)
static int sj_bus_fields_ok(void)
{
	const uint32_t hi = COFS(wb_address) & ~0xfffu;
	return (COFS(last_area) & ~0xfffu) == hi && (COFS(wb_active_cycles) & ~0xfffu) == hi &&
	       (COFS(last_sdram_page) & ~0xfffu) == hi && (COFS(precharge_remaining) & ~0xfffu) == hi &&
	       (COFS(wcr1) & ~0xfffu) == hi && (COFS(wcr2) & ~0xfffu) == hi && (COFS(mcr) & ~0xfffu) == hi;
}
#define FLD(f) (COFS(f) & 0xfff)
// access_penalty of a not cacheable access at r11 (cache_access: 0, nothing changed) for areas 1, 3 (SDRAM) and
// 4-6 with no write-back pending (wb_address 0): its bus part inline, r5 -= it. The other cases branch to the sites
// put in toc[] (3 of them: the C function)
static void e_uncached(int write, unsigned *toc)
{
	E(0xe284ca00u | ((COFS(wb_address) >> 12) & 0xf));   // add r12, r4, #hi
	E(0xe59c0000u | FLD(wb_address));                     // ldr r0, [r12, #wb_address]
	E(0xe3500000u);                                       // cmp r0, #0
	toc[0] = e_bcond(0x1);                                // bne -> C
	E(ubfx(1, 11, 26, 3));                                // r1 = area
	E(0xe3510003u);                                       // cmp r1, #3
	const unsigned sd = e_bcond(0x0);                     // beq
	E(0xe3510001u);                                       // cmp r1, #1
	const unsigned a1 = e_bcond(0x0);                     // beq
	E(0xe3510004u);                                       // cmp r1, #4
	toc[1] = e_bcond(0x3);                                // blo -> C (areas 0, 2)
	E(0xe3510006u);                                       // cmp r1, #6
	toc[2] = e_bcond(0x8);                                // bhi -> C (area 7)
	// areas 4-6: bus = 3 + single[(wcr2 >> (7 + (area - 4) * 3)) & 7], + wcr1 when the area changed
	E(0xe59c0000u | FLD(wcr2));                           // ldr r0, [r12, #wcr2]
	E(0xe6ff0070u);                                       // uxth r0, r0
	E(0xe2412004u);                                       // sub r2, r1, #4
	E(0xe0822082u);                                       // add r2, r2, r2, lsl #1
	E(0xe2822007u);                                       // add r2, r2, #7
	E(0xe1a00230u);                                       // lsr r0, r0, r2
	E(0xe2000007u);                                       // and r0, r0, #7
	E(0xe3500004u);                                       // cmp r0, #4
	E(0xc1a00080u);                                       // lslgt r0, r0, #1
	E(0xc2400004u);                                       // subgt r0, r0, #4 (single[]: 0 1 2 3 4 6 8 10)
	E(0xe2802003u);                                       // add r2, r0, #3
	E(0xe59c3000u | FLD(last_area));                      // ldr r3, [r12, #last_area]
	E(0xe1530001u);                                       // cmp r3, r1
	const unsigned same = e_bcond(0x0);
	E(0xe59c0000u | FLD(wcr1));                           // ldr r0, [r12, #wcr1]
	E(0xe1a03081u);                                       // lsl r3, r1, #1
	E(0xe1a00330u);                                       // lsr r0, r0, r3
	E(0xe2000003u);                                       // and r0, r0, #3
	E(0xe3500000u);                                       // cmp r0, #0
	E(0x03a00001u);                                       // moveq r0, #1
	E(0xe0822000u);                                       // add r2, r2, r0
	const unsigned nosd = e_bcond(0xe);
	e_patch(a1);
	E(0xe3a02003u);                                       // mov r2, #3 (area 1: no wait states)
	e_patch(same);
	e_patch(nosd);
	E(0xe58c1000u | FLD(last_area));                      // str r1, [r12, #last_area]
	E(0xe3a03000u);                                       // mov r3, #0 (cpu)
	E(0xe58c3000u | FLD(precharge_remaining));            // str r3, [r12, #precharge_remaining]
	const unsigned common = e_bcond(0xe);
	// SDRAM: bus = 3 + rcd + (write ? trwl : wcr2), + wcr1 when the area changed; the page's precharge
	e_patch(sd);
	E(0xe59c0000u | FLD(mcr));                            // ldr r0, [r12, #mcr]
	E(ubfx(2, 0, 12, 2));
	E(0xe2822004u);                                       // add r2, r2, #4 (3 + rcd)
	if (write) {
		E(ubfx(3, 0, 10, 2));
		E(0xe0822003u);                                   // add r2, r2, r3
		E(0xe2822001u);                                   // add r2, r2, #1 (trwl)
	} else {
		E(0xe59c3000u | FLD(wcr2));                       // ldr r3, [r12, #wcr2]
		E(ubfx(3, 3, 5, 2));
		E(0xe3530000u);                                   // cmp r3, #0
		E(0x03a03001u);                                   // moveq r3, #1
		E(0xe0822003u);                                   // add r2, r2, r3
	}
	E(0xe59c3000u | FLD(last_area));                      // ldr r3, [r12, #last_area]
	E(0xe1530001u);                                       // cmp r3, r1
	const unsigned same3 = e_bcond(0x0);
	E(0xe59c3000u | FLD(wcr1));                           // ldr r3, [r12, #wcr1]
	E(ubfx(3, 3, 6, 2));
	E(0xe3530000u);
	E(0x03a03001u);
	E(0xe0822003u);
	e_patch(same3);
	E(0xe58c1000u | FLD(last_area));                      // str r1, [r12, #last_area]
	E(0xe1a0152bu);                                       // lsr r1, r11, #10 (the page)
	E(0xe3a03000u);                                       // mov r3, #0
	E(0xe59c0000u | FLD(last_sdram_page));                // ldr r0, [r12, #last_sdram_page]
	E(0xe1500001u);                                       // cmp r0, r1
	E(0x059c3000u | FLD(precharge_remaining));            // ldreq r3, [r12, #precharge_remaining]
	E(0xe58c1000u | FLD(last_sdram_page));                // str r1, [r12, #last_sdram_page]
	E(0xe59c0000u | FLD(mcr));                            // ldr r0, [r12, #mcr]
	E(ubfx(0, 0, 14, 2));
	E(0xe2800001u);                                       // add r0, r0, #1
	E(0xe1a00080u);                                       // lsl r0, r0, #1 (mcr_tpc * 2)
	E(0xe58c0000u | FLD(precharge_remaining));            // str r0, [r12, #precharge_remaining]
	e_patch(common);
	E(0xe59c0000u | FLD(wb_active_cycles));               // ldr r0, [r12, #wb_active_cycles]
	E(0xe0833000u);                                       // add r3, r3, r0
	E(0xe3a00000u);                                       // mov r0, #0
	E(0xe58c0000u | FLD(wb_active_cycles));               // str r0, [r12, #wb_active_cycles]
	E(0xe0830082u);                                       // add r0, r3, r2, lsl #1
	E(0xe0455000u);                                       // sub r5, r5, r0
}
// data_penalty for the access at r11: r5 -= it (bl SR_DP*, the shared routine made by e_dpen_sr)
static void e_sites_to(unsigned target);
static void e_dpen_sr(int write);
// the calibrated model (sh3.c tpenalty, c->exact 0) for the access at r11: inline the check of the set's way used
// last (a hit costs nothing; a not cacheable address is never a tag); in the cold code the other way (a hit: the two
// swap), a miss (the line in, the older out) or a not cacheable access: r5 -= the class's cost
// tcost[write][r11 >> 26]. Clobbers r0-r3
typedef char sj_tag_ofs_ok[sizeof(struct sh3_cset) == 32 && offsetof(struct sh3_cset, sh) == 16 &&
                           offsetof(sh3_t, cache_gen) == offsetof(sh3_t, cs) + sizeof(((sh3_t *)0)->cs) ? 1 : -1];
static void e_tpen_x(int write, int known, uint32_t ka);
static void e_tpen(int write) { e_tpen_x(write, 0, 0); }
static void e_wrpage(void);
// (OPT_BURST) r3 = the run's host base again from the access at r11: its page entry + (r11 & 0xffc) - s_bofs (r2)
static void e_burst_r3(int write)
{
	SJC(SC_MEM);
	E(ubfx(2, 11, 12, 17));
	if (write)
		e_wrpage();
	else
		E(0xe7973102u);                      // ldr r3, [r7, r2, lsl #2]
	E(ubfx(2, 11, 2, 10));
	E(0xe0833102u);                          // add r3, r3, r2, lsl #2
	if (s_bofs > 0)
		E(0xe2433000u | (uint32_t)s_bofs);   // sub r3, r3, #ofs
	else if (s_bofs < 0)
		E(0xe2833000u | (uint32_t)-s_bofs);  // add r3, r3, #-ofs
	SJC_END();
}
// (known: the address is ka, a constant; r11 not set in the hot code, only in the cold)
static void e_tpen_x1(int write, int known, uint32_t ka);
// (OPT2_BTAG) an access known to hit the way used last: e_tpen_x without its check (OPT_FUSE's count-off and exits,
// OPT_TA's post-increment as it makes them)
static void e_tskip(void)
{
	const int fuse = s_fuse_ok && SJ_OPT(OPT_FUSE) && SJ_RCF && SJ_R9 && SJ_OPT(OPT_SENT) && SJ_OPT(OPT_UPD) &&
	                 s_r10 != 1;
	s_nkl = 0;
	if (fuse) {
		s_pend += s_fcost;
		e_countoff();
		s_fused = 1;
	}
	if (s_tapost)
		E(s_tapost);   // (no flags changed: before the exits, as the check's cold path has it)
	if (fuse) {
		e_bto(0xb, e_upd_exits(s_fnext, s_fdyn));   // blt: the update point's exits
		s_r10 = 0;
	}
}
static void e_tpen_x(int write, int known, uint32_t ka)
{
	SJC(SC_TAG);
	if (s_btag && SJ_R9 && !s_sj_cpu->exact)
		e_tskip();
	else
		e_tpen_x1(write, known, ka);
	SJC_END();
}
static void e_tpen_x1(int write, int known, uint32_t ka)
{
	uint32_t co = 0;                         // (r3 + co: the set's way used last)
	const int fuse = s_fuse_ok && SJ_OPT(OPT_FUSE) && SJ_RCF && SJ_R9 && SJ_OPT(OPT_SENT) && SJ_OPT(OPT_UPD) &&
	                 s_r10 != 1;
	unsigned fneg = 0, fz = 0, fx = ~0u;
	const int shd = sj_shd();   // (OPT2_SHD: SR_SHT* for SR_TP*)
	const int tpf = fuse && s_shr && SJ_OPT2(OPT2_TPFC) && !shd;   // (OPT2_TPFC)
	if (fuse) {   // (the update point's count-off first: subs r5 ...)
		s_pend += s_fcost;
		e_countoff();
		s_fused = 1;
	}
	if (SJ_R9) {
		if (known) {   // (OPT_KTAG: the set's word and the line as constants)
			const uint32_t off = ((ka >> 4) & 511) * (uint32_t)sizeof(struct sh3_cset);
			const uint32_t neg = COFS(rd) - COFS(cs) - off;   // (the set's record below r7 = c->rd)
			if (off < 4096)
				E(0xe5992000u | off);            // ldr r2, [r9, #off]
			else if (neg < 4096)
				E(0xe5172000u | neg);            // ldr r2, [r7, #-neg]
			else {
				E(0xe2892a00u | off >> 12);      // add r2, r9, #(off & 0xf000)
				E(0xe5922000u | (off & 0xfffu)); // ldr r2, [r2, #off & 0xfff]
			}
			if (SJ_OPT(OPT_KTAG2) && (ka >> 13) && (ka >> 13) <= 0xffffu) {
				// (OPT_KTAG2: a tag in set s is a line with s in its low 9 bits, or 0 as reset left it: the line
				// above them, one movw; a known address >= 0x2000 never matches a 0)
				E(0xe300c000u | ((ka >> 13) & 0xf000u) << 4 | ((ka >> 13) & 0xfffu));   // movw r12, #(ka >> 13)
				E(fuse ? 0xa15c04a2u : 0xe15c04a2u);   // cmp(ge) r12, r2, lsr #9
			} else {
				e_imm(12, ka >> 4);
				E(fuse ? 0xa152000cu : 0xe152000cu); // cmp(ge) r2, r12
			}
		} else {
			const uint32_t ta = known ? 11u : (uint32_t)s_ta;   // (OPT_TA: the address in a guest's host register)
			if (SJ_TPR && s_shr) {   // (OPT_TPR: the set kept in r1 for SR_TP*)
				E(ubfx(1, (int)ta, 4, 9));       // r1 = the set
				E(0xe7992281u);                  // ldr r2, [r9, r1, lsl #5] (the way used last)
			} else {
				E(ubfx(2, (int)ta, 4, 9));       // r2 = the set
				E(0xe7992282u);                  // ldr r2, [r9, r2, lsl #5] (the way used last)
			}
			E((fuse ? 0xa1520220u : 0xe1520220u) | ta);   // cmp(ge) r2, r11, lsr #4 (the line)
		}
		// (OPT2_TPC: a miss of the way used last calls SR_TPL* (SR_TPF* with OPT_FUSE) from the hot code, blne, no cold
		// path but OPT_FUSE's icount < 0 after it)
		if (!known && !s_burst && s_shr && SJ_TPR && SJ_OPT2(OPT2_TPL) && SJ_OPT2(OPT2_TPC) && !s_eag && !e_lr_live() &&
		    !shd) {
			// (OPT2_TPX: SR_TPLR* / SR_TPFR* for an OPT_TA register; else r11 set for them)
			const int ri = SJ_OPT2(OPT2_TPX) ? (s_ta == 6 ? 0 : s_ta == 8 ? 1 : s_ta == 10 ? 2 : -1) : -1;
			if (s_ta != 11 && ri < 0)
				E(0x11a0b000u | (uint32_t)s_ta);   // movne r11, ra
			e_bl_raw(ri >= 0 ? (fuse ? SR_TPFR0 : SR_TPLR0) + 2 * ri + write : (fuse ? SR_TPF0 : SR_TPL0) + write);
			s_cb[*s_cn - 1] = (s_cb[*s_cn - 1] & 0x0fffffffu) | 0x10000000u;   // blne
			if (fuse)
				e_tocold(0xb);                   // blt: icount < 0 (cs: before the penalty, cc: after it)
			if (s_tapost)
				E(s_tapost);
			if (!fuse)
				return;
			e_cold();
			if (s_ta != 11)
				e_mov(11, s_ta);                 // (SR_DPEN*'s address)
			if (s_tapost)
				E(s_tapost);
			fz = e_upd_exits(s_fnext, s_fdyn);
			fneg = e_bcond(0x2);                 // bcs: the penalty in C first
			e_bto(0xe, fz);
			e_hot();
			goto fneg_tail;
		}
		e_tocold(0x1);                       // bne (OPT_FUSE: or icount < 0)
		if (!known && s_tapost)
			E(s_tapost);                     // (OPT_TA: the post-increment, after the check that used the address)
		e_cold();
		if (known) {
			e_imm(11, ka);                   // (the cold paths' address)
			if (SJ_TPR && s_shr)
				e_imm(1, (ka >> 4) & 511);   // (OPT_TPR: SR_TP*'s set)
		} else if (s_ta != 11) {
			e_mov(11, s_ta);
			if (s_tapost)
				E(s_tapost);                 // (the cold path goes back after the hot one's)
		}
		if (fuse) {   // (icount < 0: below; else a miss of the way used last)
			fz = e_upd_exits(s_fnext, s_fdyn);
			if (!tpf) {   // (OPT2_TPFC: SR_TPF* / SR_TPFX* test it)
				E(0xe3550000u);              // cmp r5, #0
				fneg = e_bcond(0xb);         // blt
			}
		}
		if (!s_shr) {   // (SR_TP* finds them)
			E(0xe1a0122bu);                  // lsr r1, r11, #4
			E(ubfx(2, 11, 4, 9));
			E(0xe0893282u);                  // add r3, r9, r2, lsl #5
		}
		co = 0;
	} else {
		E(0xe1a0122bu);                      // lsr r1, r11, #4 (the line)
		E(ubfx(2, 11, 4, 9));                // r2 = its set
		e_imm2(3, (uint32_t)(uintptr_t)&s_sj_cpu->cs[0]);
		E(0xe0833282u);                      // add r3, r3, r2, lsl #5
		E(0xe5932000u);                      // ldr r2, [r3] (the way used last)
		E(0xe1520001u);                      // cmp r2, r1
		e_tocold(0x1);                       // bne
		e_cold();
	}
	if (s_shr) {   // (ADR-166: the same in SR_TP*, r12 link)
		if (shd && SJ_TPR && SJ_OPT2(OPT2_TPX) && SJ_OPT2(OPT2_TPR2)) {   // (OPT2_SHD: SR_TPS*, r1 and r2 as for SR_TP*)
			if (!e_lr_live())
				e_bl_raw(SR_TPS0 + 2 + write);
			else
				e_b_r12(SR_TPS0 + write);
		} else if (shd)
			e_shd_call(SR_SHT0 + 2 * write);   // (OPT2_SHD)
		else if (SJ_OPT2(OPT2_TPL) && !e_lr_live())
			e_bl_raw((tpf ? SR_TPF0 : SR_TPL0) + write);   // (OPT2_TPL: bl, its return predicted)
		else
			e_b_r12((tpf ? SR_TPFX0 : SR_TP0) + write);
		if (fuse && tpf)
			fx = e_bcond(0xb);                   // blt: below (cs: icount < 0 before the penalty)
		else if (fuse)
			e_bto(0xb, fz);                      // blt: the update point's exits
		if (s_burst)
			e_burst_r3(write);
	} else {
		E(0xe5930000u | co);                     // ldr r0, [r3, #co]
		E(0xe5932000u | (co + 8));               // ldr r2, [r3, #co + 8] (the other way)
		E(0xe1520001u);                          // cmp r2, r1
		const unsigned miss = e_bcond(0x1);      // bne
		E(0xe5831000u | co);                     // str r1, [r3, #co]
		E(0xe5830000u | (co + 8));               // str r0, [r3, #co + 8]
		e_imm(2, (uint32_t)(uintptr_t)&s_sj_cpu->cache_gen);
		E(0xe5921000u);                          // ldr r1, [r2]
		E(0xe2811001u);                          // add r1, r1, #1
		E(0xe5821000u);                          // str r1, [r2]
		const unsigned done = e_bcond(0xe);
		e_patch(miss);
		e_cacheable(11);
		const unsigned unc = e_bcond(0x0);       // beq: not cacheable
		E(0xe1a0122bu);                          // lsr r1, r11, #4
		E(0xe5831000u | co);                     // str r1, [r3, #co]
		E(0xe5830000u | (co + 8));               // str r0, [r3, #co + 8]
		e_imm(2, (uint32_t)(uintptr_t)&s_sj_cpu->cache_gen);
		E(0xe5921000u);                          // ldr r1, [r2]
		E(0xe2811001u);                          // add r1, r1, #1
		E(0xe5821000u);                          // str r1, [r2]
		e_patch(unc);
		e_imm(3, (uint32_t)(uintptr_t)s_sj_cpu->tcost[write]);
		E(0xe1a00d2bu);                          // lsr r0, r11, #26
		E(0xe0833080u);                          // add r3, r3, r0, lsl #1
		E(0xe1d300b0u);                          // ldrh r0, [r3]
		if (fuse) {
			E(0xe0555000u);                      // subs r5, r5, r0
			e_bto(0xb, fz);                      // blt: the update point's exits
		} else
			E(0xe0455000u);                      // sub r5, r5, r0
		e_patch(done);
	}
	e_hot();
fneg_tail:
	if (fuse) {   // (icount < 0 after the count-off: the penalty in C, then the exits)
		s_cb = s_cold;
		s_cn = &s_nc;
		s_ccap = SJ_COLD;
		if (fx != ~0u) {   // (OPT2_TPFC: lt after SR_TPF* / SR_TPFX*: cs, icount < 0 before it, the penalty in C)
			e_patch(fx);
			fneg = e_bcond(0x2);             // bcs
			e_bto(0xe, fz);                  // b: the update point's exits
		}
		e_patch(fneg);
		e_bl(SR_DPEN0 + write);
		e_bto(0xe, fz);
		s_cb = s_sj_buf;
		s_cn = &s_n;
		s_ccap = SJ_BUF;
		s_r10 = 0;
	}
}
static void e_dpen(int write);
// (OPT_KNC) a known not cacheable address's penalty: tpenalty's tcost[write][a >> 26], the tag array untouched. In the
// fused count-off (e_tpen_x's: then the update point's exits when icount < 0), else at once
static void e_knc1(int write, uint32_t a);
static void e_knc(int write, uint32_t a)
{
	SJC(SC_TAG);
	e_knc1(write, a);
	SJC_END();
}
// (ADR-413, RBX_SH3_APPROX) the access's constant penalty for the instruction at s_apc (sh3.c apx_cost256, the
// block's fractions carried from site to site), no tag check: as e_knc1 / e_tskip (OPT_TA's post-increment)
static uint64_t s_sj_napx;   // (RBX_SH3_JITSTAT: sites made so)
static void e_apx(void)
{
	SJC(SC_TAG);
	s_apx_frac += apx_cost256(s_apc);
	const uint32_t cost = s_apx_frac >> 8;
	s_apx_frac &= 255;
	const int fuse = s_fuse_ok && SJ_OPT(OPT_FUSE) && SJ_RCF && SJ_R9 && SJ_OPT(OPT_SENT) && SJ_OPT(OPT_UPD) &&
	                 s_r10 != 1;
	s_nkl = 0;
	s_sj_napx++;
	if (fuse) {
		s_pend += s_fcost + cost;
		e_countoff();
		s_fused = 1;
	}
	if (s_tapost)
		E(s_tapost);   // (no flags changed)
	if (fuse) {
		e_bto(0xb, e_upd_exits(s_fnext, s_fdyn));   // blt: the update point's exits
		s_r10 = 0;
	} else if (cost) {
		const int k = arm_imm(cost);
		if (k >= 0)
			E(0xe2455000u | (uint32_t)k);   // sub r5, r5, #cost
		else {
			e_imm(12, cost);
			E(0xe045500cu);                 // sub r5, r5, r12
		}
	}
	SJC_END();
}
static void e_knc1(int write, uint32_t a)
{
	const uint32_t cost = s_sj_cpu->tcost[write][a >> 26];
	const int fuse = s_fuse_ok && SJ_OPT(OPT_FUSE) && SJ_RCF && SJ_R9 && SJ_OPT(OPT_SENT) && SJ_OPT(OPT_UPD) &&
	                 s_r10 != 1;
	if (fuse) {
		s_pend += s_fcost + cost;
		e_countoff();
		s_fused = 1;
		e_bto(0xb, e_upd_exits(s_fnext, s_fdyn));   // blt: the update point's exits
		s_r10 = 0;
		return;
	}
	if (!cost)
		return;
	const int k = arm_imm(cost);
	if (k >= 0)
		E(0xe2455000u | (uint32_t)k);   // sub r5, r5, #cost
	else {
		e_imm(12, cost);
		E(0xe045500cu);                 // sub r5, r5, r12
	}
}
// a load's (store's: write) penalty at the known address a (OPT_LIT, OPT_KREG): OPT_KTAG's check, or none (a known
// line), or e_dpen's
static void e_dpen_k1(uint32_t a, int write);
static void e_dpen_k(uint32_t a, int write)
{
	SJC(SC_TAG);
	e_dpen_k1(a, write);
	SJC_END();
}
static void e_dpen_k1(uint32_t a, int write)
{
	if (!SJ_OPT(OPT_KTAG) || s_sj_cpu->exact || !SJ_R9 || (s_sj_dbg & 8)) {
		e_imm(11, a);
		e_dpen(write);
		return;
	}
	const uint32_t ln = a >> 4;
	const int cach = (a >> 29) != 5 && (a >> 29) != 7;
	if (!cach && SJ_OPT(OPT_KNC) && s_shr) {
		e_knc(write, a);   // (no line changes)
		return;
	}
	if (SJ_APX) {
		e_apx();
		return;
	}
	for (unsigned k = 0; cach && k < s_nkl; k++)
		if (s_kl[k] == ln)
			return;   // (in the way used last: no penalty, nothing changes)
	uint32_t kl[SJ_KL_N];
	unsigned n = 0;
	for (unsigned k = 0; k < s_nkl; k++)   // (the other sets' lines stay where they are)
		if ((s_kl[k] ^ ln) & 511)
			kl[n++] = s_kl[k];
	e_tpen_x(write, 1, a);
	s_nkl = 0;
	if (s_cn != &s_n)
		return;
	if (cach) {
		if (n == SJ_KL_N)
			n--;
		kl[n++] = ln;
	}
	memcpy(s_kl, kl, n * sizeof(kl[0]));
	s_nkl = n;
}
static void e_dpen1(int write);
static void e_dpen(int write)
{
	SJC(SC_TAG);
	e_dpen1(write);
	SJC_END();
}
static void e_dpen1(int write)
{
	s_nkl = 0;
	if (SJ_APX) {
		e_apx();
		return;
	}
	if (!s_sj_cpu->exact) {
		e_tpen(write);
		return;
	}
	if (s_sj_dbg & 8) {
		e_bl(SR_DPEN0 + write);
		return;
	}
	e_dpen_sr(write);
}
// (sr: SR_DP*, a shared routine; else inline in a block, its other cases in the cold code)
static int s_sr_gen;
static void e_dpen_sr(int write)
{
	if (s_sr_gen)
		s_nhot = 0;
	E(0xe35b020eu);                          // cmp r11, #0xe0000000
	e_tocold(0x2);                           // bhs: arg0 stays (the C function)
	e_strf(11, COFS(arg0));
	e_cacheable(11);
	const unsigned ub = e_bcond(0x0);        // beq: not cacheable
	e_mru2(11, 0);
	if (write) {
		E(0xe3a02001u);                      // mov r2, #1
		E(0xe5c32005u);                      // strb r2, [r3, #5] (dirty)
	}
	if (s_sr_gen) {
		E(0xe12fff1eu);                      // bx lr (a hit: 0)
		e_sites_to(s_sr_at[SR_DPEN0 + write]);
		s_sj_buf[ub] |= (s_sr_at[SR_UNC0 + write] - ub - 2) & 0x00ffffffu;
		return;
	}
	e_cold();                                // (the C function: the sites of e_tocold above)
	e_bl(SR_DPEN0 + write);
	e_hot();
	if (s_nhx < SJ_XREF) {                   // (not cacheable: bl SR_UNC*, back to the same place)
		s_hx_at[s_nhx] = ub;
		s_hx_to[s_nhx++] = s_nc;
	} else
		s_full = 1;
	s_cb = s_cold;
	s_cn = &s_nc;
	s_ccap = SJ_COLD;
	e_bl(SR_UNC0 + write);
	e_hot();
}
// icache_penalty: r5 -= it (in a block: bl SR_IC, the shared routine made by e_ipen_sr)
static int s_sr_ic_ok;
static void e_ipen_sr(void);
static void e_ipen(void)
{
	if (!s_sj_cpu->exact)   // (the calibrated model: no instruction fetch cost)
		return;
	if (s_sr_ic_ok && !(s_sj_dbg & 8)) {
		e_ipen_sr();   // (inline: s_sr_gen 0)
		return;
	}
	e_mov(0, 4);
	e_call((const void *)sj_icache);
	E(0xe0455000u);
}
static void e_sites_to(unsigned target)   // (the e_tocold sites, in a shared routine: branches to target)
{
	for (unsigned k = 0; k < s_nhot; k++)
		s_sj_buf[s_hot_sites[k]] |= (target - s_hot_sites[k] - 2) & 0x00ffffffu;
	s_nhot = 0;
}
static void e_ipen_sr(void)
{
	if (s_sr_gen)
		s_nhot = 0;
	const uint32_t hi = COFS(wb_active_cycles) & ~0xfffu;
	if ((COFS(precharge_remaining) & ~0xfffu) != hi || (COFS(drc_pc) & ~0xfffu) != hi || (COFS(mcr) & ~0xfffu) != hi)
		return;   // (e_ipen calls the C function)
	E(0xe284ca00u | ((hi >> 12) & 0xf));                      // add r12, r4, #hi
	E(0xe59c0000u | (COFS(wb_active_cycles) & 0xfff));        // ldr r0, [r12, #wb_active_cycles]
	E(0xe3500000u);                                           // cmp r0, #0
	const unsigned nowb = e_bcond(0x0);                       // beq
	E(0xe2500001u);                                           // subs r0, r0, #1
	E(0xe58c0000u | (COFS(wb_active_cycles) & 0xfff));        // str r0, [r12, #wb_active_cycles]
	const unsigned mru1 = e_bcond(0x1);                       // bne
	E(0xe59c1000u | (COFS(mcr) & 0xfff));                     // ldr r1, [r12, #mcr]
	E(ubfx(1, 1, 14, 2));
	E(0xe2811001u);                                           // add r1, r1, #1
	E(0xe1a01081u);                                           // lsl r1, r1, #1 (mcr_tpc * 2)
	E(0xe58c1000u | (COFS(precharge_remaining) & 0xfff));     // str r1, [r12, #precharge_remaining]
	const unsigned mru2 = e_bcond(0xe);
	e_patch(nowb);
	E(0xe59c1000u | (COFS(precharge_remaining) & 0xfff));     // ldr r1, [r12, #precharge_remaining]
	E(0xe3510000u);                                           // cmp r1, #0
	E(0x12411001u);                                           // subne r1, r1, #1
	E(0x158c1000u | (COFS(precharge_remaining) & 0xfff));     // strne r1, [r12, #precharge_remaining]
	e_patch(mru1);
	e_patch(mru2);
	E(0xe59c0000u | (COFS(drc_pc) & 0xfff));                  // ldr r0, [r12, #drc_pc]
	e_mru(0);
	if (s_sr_gen) {
		E(0xe12fff1eu);                                       // bx lr (a hit: 0)
		e_sites_to(s_sr_at[SR_APEN]);                         // access_penalty(c, drc_pc, 0)
		s_sr_ic_ok = 1;
		return;
	}
	e_cold();
	e_bl(SR_APEN);                                            // access_penalty(c, drc_pc, 0)
	e_hot();
}

/***************************************************************************
    memory accesses (the interpreter's RD* / WR*: the page table, else slow_r / slow_w; then the data penalty)
***************************************************************************/

// (OPT_PCHK) an access's two tests (on-chip area, no page) in one: a > 0xdf000000 or no page -> the slow path. The
// same paths as the two tests when no page of 0x1f000000-0x1fffffff (area 7) has a read or write entry or translated
// code: then the addresses 0xdf000001-0xdfffffff find no page either. Known again after every flush (s_sj_a7 -1)
static int e_pchk(void)
{
	if (!SJ_OPT(OPT_PCHK))
		return 0;
	if (s_sj_a7 < 0) {
		const sh3_t *const c = s_sj_cpu;
		s_sj_a7 = 1;
		for (uint32_t pg = PAGE(0x1f000000u); pg <= PAGE(0x1fffffffu); pg++)
			if (c->rd[pg] || c->wr[pg] || s_sj_pslot[pg]) {
				s_sj_a7 = 0;
				break;
			}
	}
	return s_sj_a7;
}
// (OPT_SENT, the cold path of an access, r10 just set) r10 != 0: icount to s_sj_stash, r5 = SJ_SENT, so that the
// count-off after the access (r5 stays far below 0) finds it in its one test and its stub puts icount back

static void e_sentinel(int f)   // (f: the register with the flag)
{
	if (!SJ_OPT(OPT_SENT))
		return;
	SJC(SC_CYC);
	E(0xe3500000u | (uint32_t)f << 16);   // cmp r10, #0
	e_imm(12, (uint32_t)(uintptr_t)&s_sj_stash);
	E(0x158c5000u);                    // strne r5, [r12]
	E(0x13a05103u);                    // movne r5, #0xc0000000
	SJC_END();
}
// (OPT_TA) the access's tag check may use ra (a guest's host register) for r11: the calibrated model's inline check
static int e_ta_ok(int ra)
{
	return (ra == 10 || ra == 8 || ra == 14 || ra == 6) && SJ_OPT(OPT_TA) && SJ_RCF && SJ_R9 && SJ_OPT(OPT_A11) && !s_sj_cpu->exact && !(s_sj_dbg & 8);
}
// (OPT2_SHD) the line shadow's paths of an access at A (r11, or OPT_TA's register; ADR-403). Hot: [the fused
// count-off], the set's {line, delta} for the side (r2, r3), the access at r3 + A when the line is A's (with OPT_FUSE:
// and icount >= 0); else the cold path: SR_SHX* (a plain page: the model, the shadow filled, r3) and back to the hot
// access, or (lt) the access here and the update point's exits; else (no plain page) the master's page test and
// access / slow path with icount as it had it (the count-off taken back around them), then SR_SHT*
static void e_cold_to_hot(uint32_t cond, unsigned hpos)   // (in the cold code: a branch to hot position hpos)
{
	if (s_eagc)
		E(SJ_W_SUB56);
	if (s_ncx < SJ_XREF) {
		s_cx_at[s_ncx] = s_nc;
		s_cx_to[s_ncx++] = hpos;
	} else
		s_full = 1;
	E(cond << 28 | 0x0a000000u);
	if (s_eagc && cond != 0xe)
		E(0xe0855006u);   // add r5, r5, r6
}
static void e_to_buf(int cold)   // (the hot / cold buffer, nothing else changed)
{
	s_cb = cold ? s_cold : s_sj_buf;
	s_cn = cold ? &s_nc : &s_n;
	s_ccap = cold ? SJ_COLD : SJ_BUF;
}
static int e_shd_fuse(void)
{
	return s_fuse_ok && SJ_OPT(OPT_FUSE) && SJ_RCF && SJ_R9 && SJ_OPT(OPT_SENT) && SJ_OPT(OPT_UPD) && s_r10 != 1;
}
// (fused) the count-off: what it took (pd: r6, pe) for the cold path to give back
static void e_shd_countoff(int *pd, uint32_t *pe)
{
	s_pend += s_fcost;
	*pd = s_pdyn && !s_eag;
	*pe = s_pend;
	e_countoff();
	s_fused = 1;
}
static void e_shd_adj(int pd, uint32_t pe, int add)   // (r5 += / -= what the count-off took; flags kept)
{
	SJC(SC_CYC);
	if (pd)
		E(add ? 0xe0855006u : SJ_W_SUB56);   // add / sub r5, r5, r6
	const int k = arm_imm(pe);
	if (k >= 0)
		E((add ? 0xe2855000u : 0xe2455000u) | (uint32_t)k);
	else {
		e_imm(12, pe);
		E(add ? 0xe085500cu : 0xe045500cu);
	}
	SJC_END();
}
static void e_shd_check(int A, int w, int fuse)
{
	SJC(SC_TAG);
	E(ubfx(0, A, 4, 9));                                  // r0 = the set
	E(0xe0890280u);                                       // add r0, r9, r0, lsl #5 (its record: SR_SHX*'s r0)
	E(w ? 0xe1c021d8u : 0xe1c021d0u);                     // ldrd r2, r3, [r0, #16 + 8 * w]
	E((fuse ? 0xa1520220u : 0xe1520220u) | (uint32_t)A); // cmp(ge) r2, A, lsr #4
	e_tocold(0x1);                                        // bne
	SJC_END();
}
static void e_shd_acc(int w, int size, int sx, uint32_t V, int A)   // (at r3 + A; r12)
{
	SJC(SC_MEM);
	if (size == 4) {   // (the address's low bits dropped, as the page path does)
		E(0xe3c0c003u | (uint32_t)A << 16);                    // bic r12, A, #3
		E((w ? 0xe783000cu : 0xe793000cu) | V);                // ldr / str V, [r3, r12]
	} else {
		if (size == 2) {
			E(0xe3c0c001u | (uint32_t)A << 16);                // bic r12, A, #1
			E(0xe22cc002u);                                    // eor r12, r12, #2
		} else
			E(0xe220c003u | (uint32_t)A << 16);                // eor r12, A, #3
		if (w)
			E((size == 2 ? 0xe18300bcu : 0xe7c3000cu) | V);      // strh / strb V, [r3, r12]
		else if (size == 2)
			E((sx ? 0xe19300fcu : 0xe19300bcu) | V);             // ldrsh / ldrh V, [r3, r12]
		else
			E((sx ? 0xe19300dcu : 0xe7d3000cu) | V);             // ldrsb / ldrb V, [r3, r12]
	}
	SJC_END();
}
// (the master's page test at r11 for the side: r3 its entry; the branches to the slow path: *nsl of them in sl)
static void e_shd_page(int w, unsigned *sl, int *nsl)
{
	SJC(SC_MEM);
	if (e_pchk()) {
		E(ubfx(w ? 2 : 1, 11, 12, 17));
		if (w)
			e_wrpage();
		else
			E(0xe7973101u);                // ldr r3, [r7, r1, lsl #2]
		E(0xe27bc4dfu);                    // rsbs r12, r11, #0xdf000000
		E(0x23530001u);                    // cmpcs r3, #1
		sl[(*nsl)++] = e_bcond(0x3);       // bcc
	} else {
		E(0xe35b020eu);                    // cmp r11, #0xe0000000
		sl[(*nsl)++] = e_bcond(0x2);       // bhs
		E(ubfx(w ? 2 : 1, 11, 12, 17));
		if (w)
			e_wrpage();
		else
			E(0xe7973101u);                // ldr r3, [r7, r1, lsl #2]
		E(0xe3530000u);                    // cmp r3, #0
		sl[(*nsl)++] = e_bcond(0x0);       // beq
	}
	SJC_END();
}
static void e_shd_post_ld(int dg, uint32_t dst, int v, int ta, int pg, uint32_t psz)   // (e_load1's after the value)
{
	if (dg >= 0)
		e_rw(dg, v);
	else
		e_str(0, dst);
	if (pg >= 0) {
		const int d = e_rd(pg, 0);
		if (ta)
			E(0xe2800000u | (uint32_t)d << 16 | (uint32_t)d << 12 | psz);   // add d, d, #psz
		else
			E(0xe28b0000u | (uint32_t)d << 12 | psz);   // add r0, r11, #psz
		e_rw(pg, d);
	}
}
static void e_load_shd(int size, int sx, int dg, uint32_t dst, uint32_t pcv, int ra, int pg, uint32_t psz, int v, int ta)
{
	const uint32_t V = (uint32_t)v << 12;
	const int A = ta ? ra : 11;
	const uint8_t cat0 = s_cat;
	s_r10 = 2;
	const int fuse = e_shd_fuse();
	int pd = 0;
	uint32_t pe = 0;
	if (fuse)
		e_shd_countoff(&pd, &pe);
	e_shd_check(A, 0, fuse);
	const unsigned hacc = s_n;
	e_shd_acc(0, size, sx, V, A);
	const unsigned hpost = s_n;
	e_cold();
	if (A != 11)
		e_mov(11, A);
	s_cat = SC_TAG;
	e_shd_call(SR_SHX0);
	s_cat = cat0;
	unsigned toS = ~0u, toP = ~0u;
	if (fuse)
		toS = e_bcond(0x3);                      // bcc: no plain page
	e_cold_to_hot(fuse ? 0xa : 0x2, hacc);       // bge / bcs: the hot access
	if (fuse) {   // (lt)
		e_shd_acc(0, size, sx, V, 11);
		toP = e_bcond(0xe);
		e_patch(toS);
	}
	if (fuse)
		e_shd_adj(pd, pe, 1);
	unsigned toT = ~0u;
	s_cat = SC_MEM;
	if (!e_pchk()) {   // (else SR_SHX*'s test was the page test's: no plain page, the slow path)
		unsigned sl[2];
		int nsl = 0;
		e_shd_page(0, sl, &nsl);
		s_cat = SC_MEM;
		if (size == 4) {
			E(ubfx(1, 11, 2, 10));
			E(0xe7930101u | V);            // ldr r0, [r3, r1, lsl #2]
		} else if (size == 2) {
			E(ubfx(1, 11, 1, 11));
			E(0xe2211001u);                // eor r1, r1, #1
			E(0xe0833081u);                // add r3, r3, r1, lsl #1
			E((sx ? 0xe1d300f0u : 0xe1d300b0u) | V);   // ldrsh / ldrh r0, [r3]
		} else {
			E(ubfx(1, 11, 0, 12));
			E(0xe2211003u);                // eor r1, r1, #3
			E((sx ? 0xe19300d1u : 0xe7d30001u) | V);   // ldrsb / ldrb r0, [r3, r1]
		}
		toT = e_bcond(0xe);
		for (int k = 0; k < nsl; k++)
			e_patch(sl[k]);
	}
	e_pcv_ld(pcv);
	e_bl(SR_RD0 + 2 * (size == 4 ? 2 : size == 2 ? 1 : 0) + (sx && size < 4));
	if (v)
		e_mov(v, 0);
	s_cat = cat0;
	if (toT != ~0u)
		e_patch(toT);
	if (fuse)
		e_shd_adj(pd, pe, 0);
	s_cat = SC_TAG;
	if (!v)
		E(0xe52d0004u);                          // str r0, [sp, #-4]! (the value)
	if (v == 14)   // (the value in lr: the r12 link)
		e_b_r12(SR_SHT0 + 1);
	else
		e_shd_call(SR_SHT0);
	if (!v)
		E(0xe49d0004u);                          // ldr r0, [sp], #4
	s_cat = cat0;
	e_cold_to_hot(fuse ? 0xa : 0xe, hpost);      // (bge) the hot code after the access
	e_to_buf(0);
	e_shd_post_ld(dg, dst, v, ta, pg, psz);
	if (fuse) {   // (lt: the update point's exits after the value is written)
		e_to_buf(1);
		e_patch(toP);
		e_shd_post_ld(dg, dst, v, ta, pg, psz);
		e_bto(0xe, e_upd_exits(s_fnext, s_fdyn));
		e_to_buf(0);
		s_r10 = 0;
	}
	s_eagc = 0;
	s_nkl = 0;
}
// a load of size bytes at ra (r0, or r11 with OPT_A11; sx: sign-extended), to guest register dg (OPT_RC: maybe its
// host register) or (dg < 0) the field of c at dst (MACH ...); then guest register pg (>= 0, ra 11) += psz (the
// post-increment), then the penalty. Clobbers r0-r3, r12, r11 (= the address after it)
static void e_load1(int size, int sx, int dg, uint32_t dst, uint32_t pcv, int ra, int pg, uint32_t psz);
static void e_load(int size, int sx, int dg, uint32_t dst, uint32_t pcv, int ra, int pg, uint32_t psz)
{
	SJC(SC_MEM);
	e_load1(size, sx, dg, dst, pcv, ra, pg, psz);
	SJC_END();
}
static void e_load1(int size, int sx, int dg, uint32_t dst, uint32_t pcv, int ra, int pg, uint32_t psz)
{
	const uint32_t A = (uint32_t)ra;
	const int v = dg >= 0 ? e_rd(dg, 0) : 0;   // (the value's register)
	const uint32_t V = (uint32_t)v << 12;
	// (OPT_TA: the address stays in ra, a guest's host register the load does not write; a post-increment of it after
	// the tag check)
	const int ta = e_ta_ok(ra) && v != ra && (pg < 0 || e_rd(pg, 0) == ra);
	if (ra != 11 && !ta)
		e_mov(11, ra);
	if (s_burst) {   // (OPT_BURST: a long at r3 + s_bofs, the page tested for the run)
		E((s_bofs < 0 ? 0xe5130000u | (uint32_t)-s_bofs : 0xe5930000u | (uint32_t)s_bofs) | V);   // ldr r0, [r3, #ofs]
		goto loaded;
	}
	if (sj_shd()) {   // (OPT2_SHD: the line shadow)
		e_load_shd(size, sx, dg, dst, pcv, ra, pg, psz, v, ta);
		return;
	}
	if (e_pchk()) {
		E(ubfx(1, ra, 12, 17));        // r1 = (a & 0x1fffffff) >> 12
		E(0xe7973101u);                // ldr r3, [r7, r1, lsl #2]
		E(0xe270c4dfu | A << 16);      // rsbs r12, ra, #0xdf000000
		E(0x23530001u);                // cmpcs r3, #1
		e_tocold(0x3);                 // bcc
	} else {
		E(0xe350020eu | A << 16);      // cmp ra, #0xe0000000
		e_tocold(0x2);                 // bhs
		E(ubfx(1, ra, 12, 17));        // r1 = (a & 0x1fffffff) >> 12
		E(0xe7973101u);                // ldr r3, [r7, r1, lsl #2]
		E(0xe3530000u);                // cmp r3, #0
		e_tocold(0x0);                 // beq
	}
	if (size == 4) {
		E(ubfx(1, ra, 2, 10));
		E(0xe7930101u | V);            // ldr r0, [r3, r1, lsl #2]
	} else if (size == 2) {
		E(ubfx(1, ra, 1, 11));
		E(0xe2211001u);                // eor r1, r1, #1
		E(0xe0833081u);                // add r3, r3, r1, lsl #1
		E((sx ? 0xe1d300f0u : 0xe1d300b0u) | V);   // ldrsh / ldrh r0, [r3]
	} else {
		E(ubfx(1, ra, 0, 12));
		E(0xe2211003u);                // eor r1, r1, #3
		E((sx ? 0xe19300d1u : 0xe7d30001u) | V);   // ldrsb / ldrb r0, [r3, r1]
	}
	e_cold();
	if (ta)
		e_mov(11, ra);
	if (s_shr) {   // (ADR-166: the same in SR_RD*)
		e_pcv_ld(pcv);
		e_bl(SR_RD0 + 2 * (size == 4 ? 2 : size == 2 ? 1 : 0) + (sx && size < 4));
		if (v)
			e_mov(v, 0);
	} else {
		e_str(5, COFS(icount));
		e_mov(1, ra);
		e_mov(0, 4);
		e_pcv_ld(pcv);
		e_call(size == 4 ? (const void *)sj_rd32 : size == 2 ? (const void *)sj_rd16 : (const void *)sj_rd8);
		e_ldr(5, COFS(icount));
		const int f = SJ_RCF ? 2 : 10;     // (the flag's register)
		e_ldr(f, COFS(test_irq));
		e_imm(12, (uint32_t)(uintptr_t)&s_sj_flushed);   // (a handler that changed the map: the blocks went)
		E(0xe59cc000u);                    // ldr r12, [r12]
		E(0xe180008cu | (uint32_t)f << 16 | (uint32_t)f << 12);   // orr r10, r10, r12, lsl #1
		if (SJ_RCF)
			e_flag_set(f);
		e_sentinel(f);
		if (sx && size < 4)
			E(size == 2 ? 0xe6bf0070u : 0xe6af0070u);   // sxth / sxtb r0, r0
		if (v)
			e_mov(v, 0);
	}
	e_hot();
loaded:
	if (dg >= 0)
		e_rw(dg, v);
	else
		e_str(0, dst);
	if (pg >= 0) {
		const int d = e_rd(pg, 0);
		if (ta)   // (OPT_TA: made by e_tpen_x after its check; written now for the exits made there)
			s_tapost = 0xe2800000u | (uint32_t)d << 16 | (uint32_t)d << 12 | psz;   // add d, d, #psz
		else
			E(0xe28b0000u | (uint32_t)d << 12 | psz);   // add r0, r11, #psz
		e_rw(pg, d);
	}
	s_r10 = SJ_OPT(OPT_SENT) ? 2 : 1;
	if (ta)
		s_ta = ra;
	e_dpen(0);
	s_ta = 11;
	s_tapost = 0;
}
// r3 = the write table's entry of page r2 (OPT_R8: from r7, r2 changed)
_Static_assert(offsetof(sh3_t, wr) == offsetof(sh3_t, rd) + sizeof(((sh3_t *)0)->rd) && SH3_PAGES == 0x20000u,
               "OPT_R8: the write table right after the read table");
static void e_wrpage(void)
{
	if (SJ_R8) {
		E(0xe2822802u);   // add r2, r2, #0x20000
		E(0xe7973102u);   // ldr r3, [r7, r2, lsl #2]
	} else
		E(0xe7983102u);   // ldr r3, [r8, r2, lsl #2]
}
// (OPT2_SHD) e_store1 through the line shadow (e_load_shd's paths)
static void e_store_shd(int size, uint32_t pcv, int rv, int A)
{
	const uint32_t RV = (uint32_t)rv << 12;
	const int si = size == 4 ? 2 : size == 2 ? 1 : 0;
	const uint8_t cat0 = s_cat;
	s_r10 = 2;
	const int fuse = e_shd_fuse();
	int pd = 0;
	uint32_t pe = 0;
	if (fuse)
		e_shd_countoff(&pd, &pe);
	e_shd_check(A, 1, fuse);
	const unsigned hacc = s_n;
	e_shd_acc(1, size, 0, RV, A);
	const unsigned hpost = s_n;
	e_cold();
	if (A != 11)
		e_mov(11, A);
	s_cat = SC_TAG;
	if (rv == 1)
		E(0xe52d1004u);                          // str r1, [sp, #-4]! (the value)
	e_shd_call(SR_SHX0 + 2);
	if (rv == 1)
		E(0xe49d1004u);                          // ldr r1, [sp], #4
	s_cat = cat0;
	unsigned toS = ~0u, fz = 0;
	if (fuse)
		toS = e_bcond(0x3);                      // bcc: no plain page
	e_cold_to_hot(fuse ? 0xa : 0x2, hacc);       // bge / bcs: the hot access
	if (fuse) {   // (lt: the access here, the update point's exits)
		e_shd_acc(1, size, 0, RV, 11);
		fz = e_upd_exits(s_fnext, s_fdyn);
		e_bto(0xe, fz);
		e_patch(toS);
		e_shd_adj(pd, pe, 1);
	}
	unsigned toT[2] = { ~0u, ~0u };
	s_cat = SC_MEM;
	if (!e_pchk()) {   // (else SR_SHX*'s test was the page test's: no plain page, the slow path)
		unsigned sl[2];
		int nsl = 0;
		e_shd_page(1, sl, &nsl);
		s_cat = SC_MEM;
		if (size == 4) {
			E(ubfx(2, 11, 2, 10));
			E(0xe7830102u | RV);           // str r1, [r3, r2, lsl #2]
		} else if (size == 2) {
			E(ubfx(2, 11, 1, 11));
			E(0xe2222001u);                // eor r2, r2, #1
			E(0xe0833082u);                // add r3, r3, r2, lsl #1
			E(0xe1c300b0u | RV);           // strh r1, [r3]
		} else {
			E(ubfx(2, 11, 0, 12));
			E(0xe2222003u);                // eor r2, r2, #3
			E(0xe7c30002u | RV);           // strb r1, [r3, r2]
		}
		toT[0] = e_bcond(0xe);
		for (int k = 0; k < nsl; k++)
			e_patch(sl[k]);
	}
	if (rv != 1)
		e_mov(1, rv);
	e_b_r12(SR_WF0 + si);
	toT[1] = e_bcond(0x0);                       // beq: done
	e_pcv(3, pcv);
	e_bl(SR_WC0 + si);
	if (toT[0] != ~0u)
		e_patch(toT[0]);
	e_patch(toT[1]);
	s_cat = cat0;
	if (fuse)
		e_shd_adj(pd, pe, 0);
	s_cat = SC_TAG;
	e_shd_call(SR_SHT0 + 2);
	s_cat = cat0;
	if (fuse)
		e_bto(0xb, fz);                          // blt: the update point's exits
	e_cold_to_hot(0xe, hpost);
	e_to_buf(0);
	if (fuse)
		s_r10 = 0;
	s_eagc = 0;
	s_nkl = 0;
}
// a store of rv (r1, or a guest's host register; size bytes) at ra (r0, or r11 with OPT_A11), then the penalty.
// Clobbers r0-r3, r12, r11 (= the address after it)
static void e_store1(int size, uint32_t pcv, int ra, int rv);
static void e_store(int size, uint32_t pcv, int ra, int rv)
{
	SJC(SC_MEM);
	e_store1(size, pcv, ra, rv);
	SJC_END();
}
static void e_store1(int size, uint32_t pcv, int ra, int rv)
{
	const uint32_t A = (uint32_t)ra, RV = (uint32_t)rv << 12;
	const int ta = e_ta_ok(ra);   // (OPT_TA: the address stays in ra, r11 set in the cold paths)
	if (ra != 11 && !ta)
		e_mov(11, ra);
	if (s_burst) {   // (OPT_BURST: a long at r3 + s_bofs, the page tested for the run)
		E((s_bofs < 0 ? 0xe5030000u | (uint32_t)-s_bofs : 0xe5830000u | (uint32_t)s_bofs) | RV);   // str r1, [r3, #ofs]
		goto stored;
	}
	if (sj_shd() && !s_sk) {   // (OPT2_SHD: the line shadow; OPT_KNC's known addresses as before)
		e_store_shd(size, pcv, rv, ta ? ra : 11);
		return;
	}
	if (e_pchk()) {
		E(ubfx(2, ra, 12, 17));
		e_wrpage();
		E(0xe270c4dfu | A << 16);      // rsbs r12, ra, #0xdf000000
		E(0x23530001u);                // cmpcs r3, #1
		e_tocold(0x3);                 // bcc
	} else {
		E(0xe350020eu | A << 16);      // cmp ra, #0xe0000000
		e_tocold(0x2);
		E(ubfx(2, ra, 12, 17));
		e_wrpage();
		E(0xe3530000u);
		e_tocold(0x0);
	}
	if (size == 4) {
		E(ubfx(2, ra, 2, 10));
		E(0xe7830102u | RV);           // str r1, [r3, r2, lsl #2]
	} else if (size == 2) {
		E(ubfx(2, ra, 1, 11));
		E(0xe2222001u);                // eor r2, r2, #1
		E(0xe0833082u);                // add r3, r3, r2, lsl #1
		E(0xe1c300b0u | RV);           // strh r1, [r3]
	} else {
		E(ubfx(2, ra, 0, 12));
		E(0xe2222003u);                // eor r2, r2, #3
		E(0xe7c30002u | RV);           // strb r1, [r3, r2]
	}
	e_cold();
	if (ta)
		e_mov(11, ra);
	if (s_shr) {   // (ADR-166: the same in SR_WF* (r12 link: Z set when done) and SR_WC*)
		const int si = size == 4 ? 2 : size == 2 ? 1 : 0;
		if (rv != 1)
			e_mov(1, rv);
		e_b_r12(SR_WF0 + si);
		e_hot_if(0x0);                       // beq: back
		e_pcv(3, pcv);
		e_bl(SR_WC0 + si);
	} else {
		// a page with translated code, outside its translated granules and not while idle rounds record: the write to
		// its memory here, as slow_w / sj_write do it (nslow counted), r10 = test_irq as sj_wr* return it
		unsigned toc[5];
		E(0xe35b020eu);                          // cmp r11, #0xe0000000
		toc[0] = e_bcond(0x2);                   // bhs -> C
		E(ubfx(2, 11, 12, 17));                  // r2 = the page
		e_imm(3, (uint32_t)(uintptr_t)s_sj_pslot);
		E(0xe0833082u);                          // add r3, r3, r2, lsl #1
		E(0xe1d330b0u);                          // ldrh r3, [r3] (its slot + 1)
		E(0xe3530000u);                          // cmp r3, #0
		toc[1] = e_bcond(0x0);                   // beq -> C
		e_imm(12, (uint32_t)(uintptr_t)&s_sj_cpu->idle.rec);
		E(0xe59cc000u);                          // ldr r12, [r12]
		E(0xe35c0000u);                          // cmp r12, #0
		toc[2] = e_bcond(0x1);                   // bne -> C
		E(0xe2433001u);                          // sub r3, r3, #1
		E(ubfx(12, 11, 2, 10));                  // r12 = the 4-byte granule
		e_imm(0, (uint32_t)(uintptr_t)s_sj_bits);
		E(0xe0800383u);                          // add r0, r0, r3, lsl #7
		E(0xe7d001acu);                          // ldrb r0, [r0, r12, lsr #3]
		E(0xe20cc007u);                          // and r12, r12, #7
		E(0xe1a00c30u);                          // lsr r0, r0, r12
		E(0xe3100001u);                          // tst r0, #1
		toc[3] = e_bcond(0x1);                   // bne: translated -> C (the blocks go)
		e_imm(0, (uint32_t)(uintptr_t)s_sj_host);
		E(0xe7900103u);                          // ldr r0, [r0, r3, lsl #2] (its memory)
		if (size == 4) {
			E(ubfx(2, 11, 2, 10));
			E(0xe7800102u | RV);                 // str r1, [r0, r2, lsl #2]
		} else if (size == 2) {
			E(ubfx(2, 11, 1, 11));
			E(0xe2222001u);                      // eor r2, r2, #1
			E(0xe0800082u);                      // add r0, r0, r2, lsl #1
			E(0xe1c000b0u | RV);                 // strh r1, [r0]
		} else {
			E(ubfx(2, 11, 0, 12));
			E(0xe2222003u);                      // eor r2, r2, #3
			E(0xe7c00002u | RV);                 // strb r1, [r0, r2]
		}
		e_imm(0, (uint32_t)(uintptr_t)&s_sj_cpu->nslow);
		E(0xe5902000u);                          // ldr r2, [r0]
		E(0xe2822001u);                          // add r2, r2, #1
		E(0xe5802000u);                          // str r2, [r0]
		const int f = SJ_RCF ? 0 : 10;           // (the flag's register)
		e_ldr(f, COFS(test_irq));
		toc[4] = e_bcond(0xe);                   // b done
		for (int k = 0; k < 4; k++)
			e_patch(toc[k]);
		e_mov(0, 11);                            // (the C path: r0 = the address again)
		e_str(5, COFS(icount));
		e_mov(2, rv);
		e_mov(1, 0);
		e_mov(0, 4);
		e_pcv(3, pcv);
		e_call(size == 4 ? (const void *)sj_wr32 : size == 2 ? (const void *)sj_wr16 : (const void *)sj_wr8);
		if (f)
			e_mov(10, 0);
		e_ldr(5, COFS(icount));
		e_patch(toc[4]);
		if (SJ_RCF)
			e_flag_set(f);
		e_sentinel(f);
	}
	e_hot();
stored:
	s_r10 = SJ_OPT(OPT_SENT) ? 2 : 1;
	if (s_sk) {   // (OPT_KNC: the known address's check)
		s_sk = 0;
		e_dpen_k(s_ska, 1);   // (r11 = the known address where it needs one)
	} else {
		if (ta)
			s_ta = ra;
		e_dpen(1);
		s_ta = 11;
	}
}

/***************************************************************************
    operations
***************************************************************************/

#define EN ((int)((op >> 8) & 15))
#define EM ((int)((op >> 4) & 15))

// (OPT_KREG) the guest registers whose value the translation knows (bit k: R k = s_kv[k]); none at a block's start, an
// instruction's writes (sj_wmask: all when not listed) take them away, MOV #imm / a literal / MOVA / MOV / ADD #imm
// give them

static uint32_t sj_wmask(int h, uint32_t op)
{
	const uint32_t n = 1u << ((op >> 8) & 15), m = 1u << ((op >> 4) & 15);
	switch (h) {
	case H_NOP: case H_CMPEQ: case H_CMPHS: case H_CMPGE: case H_CMPHI: case H_CMPGT: case H_CMPPZ: case H_CMPPL:
	case H_CMPIM: case H_CMPSTR: case H_TST: case H_TSTI: case H_CLRT: case H_SETT: case H_CLRS: case H_SETS:
	case H_CLRMAC: case H_DIV0U: case H_DIV0S: case H_MULL: case H_MULU: case H_MULS: case H_DMULU: case H_DMULS:
	case H_LDS_MACH: case H_LDS_MACL: case H_LDS_PR: case H_LDC_GBR: case H_LDC_VBR: case H_LDC_SSR: case H_LDC_SPC:
	case H_LDC_DBR: case H_LDS_FPUL: case H_LDS_FPSCR: case H_LDC_RBANK:
	case H_MOVB_S: case H_MOVW_S: case H_MOVL_S: case H_MOVB_S0: case H_MOVW_S0: case H_MOVL_S0: case H_MOVL_S4:
	case H_MOVB_S4R0: case H_MOVW_S4R0: case H_MOVB_SG: case H_MOVW_SG: case H_MOVL_SG: case H_MOVCAL:
	case H_TSTB: case H_ANDB: case H_XORB: case H_ORB: case H_TAS:
		return 0;
	case H_MOV: case H_MOVI: case H_ADD: case H_ADDI: case H_SUB: case H_AND: case H_OR: case H_XOR: case H_NOT:
	case H_NEG: case H_NEGC: case H_EXTUB: case H_EXTUW: case H_EXTSB: case H_EXTSW: case H_SWAPB: case H_SWAPW:
	case H_XTRCT: case H_SHLL: case H_SHLR: case H_SHAR: case H_SHLL2: case H_SHLL8: case H_SHLL16: case H_SHLR2:
	case H_SHLR8: case H_SHLR16: case H_ROTL: case H_ROTR: case H_ROTCL: case H_ROTCR: case H_SHAD: case H_SHLD:
	case H_ADDC: case H_SUBC: case H_ADDV: case H_SUBV: case H_DT: case H_MOVT: case H_DIV1:
	case H_STS_MACH: case H_STS_MACL: case H_STS_PR: case H_STC_SR: case H_STC_GBR: case H_STC_VBR: case H_STC_SSR:
	case H_STC_SPC: case H_STC_SGR: case H_STC_DBR: case H_STC_RBANK: case H_STS_FPUL: case H_STS_FPSCR:
	case H_MOVB_L: case H_MOVW_L: case H_MOVL_L: case H_MOVB_L0: case H_MOVW_L0: case H_MOVL_L0: case H_MOVL_L4:
	case H_MOVW_I: case H_MOVL_I:
	case H_MOVB_M: case H_MOVW_M: case H_MOVL_M: case H_STSM_MACH: case H_STSM_MACL: case H_STSM_PR: case H_STCM_SR:
	case H_STCM_GBR: case H_STCM_VBR: case H_STCM_RBANK: case H_STCM_SGR: case H_STCM_SSR: case H_STCM_SPC:
	case H_STSM_FPUL: case H_STSM_FPSCR: case H_STCM_DBR:
	case H_LDSM_MACH: case H_LDSM_MACL: case H_LDSM_PR: case H_LDCM_GBR: case H_LDCM_VBR: case H_LDCM_RBANK:
	case H_LDCM_SSR: case H_LDCM_SPC: case H_LDSM_FPUL: case H_LDSM_FPSCR: case H_LDCM_DBR:
		return n;
	case H_MOVB_P: case H_MOVW_P: case H_MOVL_P: case H_MACL: case H_MACW:
		return n | m;
	case H_ANDI: case H_ORI: case H_XORI: case H_MOVA: case H_MOVB_L4R0: case H_MOVW_L4R0: case H_MOVB_LG:
	case H_MOVW_LG: case H_MOVL_LG:
		return 1;
	default:
		return 0xffff;
	}
}
// after the instruction (h, op): what it wrote is not known any more, unless it is one of these (lit: a literal was
// folded, s_litv its value)
static uint32_t s_litv;
static void sj_kafter(int h, uint32_t op, uint32_t pcv, int lit)
{
	if (!SJ_OPT(OPT_KREG))
		return;
	const int n = (int)((op >> 8) & 15), m = (int)((op >> 4) & 15);
	const uint32_t was = s_kmask, vm = s_kv[m], vn = s_kv[n];
	s_kmask &= ~sj_wmask(h, op);
	switch (h) {
	case H_MOVI: s_kv[n] = SEXT8(op); s_kmask |= 1u << n; break;
	case H_MOVW_I: case H_MOVL_I: if (lit) { s_kv[n] = s_litv; s_kmask |= 1u << n; } break;
	case H_MOVA: if (!s_dyn) { s_kv[0] = ((pcv + 2) & ~3u) + (op & 0xff) * 4; s_kmask |= 1; } break;
	case H_MOV: if ((was >> m) & 1) { s_kv[n] = vm; s_kmask |= 1u << n; } break;
	case H_ADDI: if ((was >> n) & 1) { s_kv[n] = vn + SEXT8(op); s_kmask |= 1u << n; } break;
	default: break;
	}
}
// (OPT_KREG) a load of size bytes from the known address a (the unmasked address: the penalty's), when its page has
// a read entry (only sh3_map changes those, and it throws the blocks away): read from it, the access's timing as
// e_load's. 0: not here
static int e_kload(uint32_t a, int size, int sx, int dg)
{
	const sh3_t *const c = s_sj_cpu;
	if (a >= 0xe0000000u)
		return 0;
	const uint8_t *const p = c->rd[PAGE(a & SH34_AM)];
	if (!p)
		return 0;
	const int v = e_rd(dg, 0);
	const uint32_t V = (uint32_t)v << 12;
	SJC(SC_MEM);
	if (size == 4) {
		e_imm(3, (uint32_t)(uintptr_t)(p + (a & 0xffc)));
		E(0xe5930000u | V);                      // ldr r0, [r3]
	} else if (size == 2) {
		e_imm(3, (uint32_t)(uintptr_t)(p + ((a & 0xffe) ^ 2)));
		E((sx ? 0xe1d300f0u : 0xe1d300b0u) | V);   // ldrsh / ldrh r0, [r3]
	} else {
		e_imm(3, (uint32_t)(uintptr_t)(p + ((a & 0xfff) ^ 3)));
		E((sx ? 0xe1d300d0u : 0xe5d30000u) | V);   // ldrsb / ldrb r0, [r3]
	}
	SJC_END();
	e_rw(dg, v);
	e_dpen_k(a, 0);
	return 1;
}
#define SJ_K(r) (SJ_OPT(OPT_KREG) && ((s_kmask >> (r)) & 1))
static void sj_sk(int known, uint32_t a)   // (OPT_KNC: the next store's address, when known)
{
	s_sk = known && SJ_OPT(OPT_KNC);
	s_ska = a;
}

// (OPT_LIT) a MOV.W / MOV.L @(disp,PC) whose literal at la is in the block's page, read through its read entry (the
// interpreter's fast path): the value as it is now, its 4-byte granule marked translated (a write to it throws the
// blocks away as one over code does; a ROM page: no write reaches it). The access's timing as e_load's
static uint32_t s_bpg;           // (the block's page, its memory, RAM)
static const uint8_t *s_bpage;
static int s_bram;
static uint32_t s_lit[2 * SJ_MAX_INSNS];
static unsigned s_nlit;
static int s_lit_done;   // (the instruction's literal was folded)
static int e_literal(uint32_t la, int size, int dg)
{
	const sh3_t *const c = s_sj_cpu;
	if (!SJ_OPT(OPT_LIT) || la >= 0xe0000000u || !s_bpage || c->rd[s_bpg] != s_bpage ||
	    s_nlit >= sizeof(s_lit) / sizeof(s_lit[0]))
		return 0;
	const uint32_t lpg = PAGE(la & SH34_AM);
	const uint8_t *lp = s_bpage;
	if (lpg != s_bpg) {   // (OPT_LIT2: the next page, RAM like the block's, its writes through sj_write already)
		if (!SJ_OPT(OPT_LIT2) || !s_bram || lpg != s_bpg + 1 || !s_sj_pslot[lpg] || !c->rd[lpg] ||
		    c->rd[lpg] != s_sj_host[s_sj_pslot[lpg] - 1])
			return 0;
		lp = c->rd[lpg];
	}
	const uint32_t v = size == 4 ? *(const uint32_t *)(lp + (la & 0xffc)) :
	                   SEXT16(*(const uint16_t *)(lp + ((la & 0xffe) ^ 2)));
	const int r = e_rd(dg, 0);
	e_imm(r, v);
	e_rw(dg, r);
	e_dpen_k(la, 0);
	s_litv = v;
	s_lit_done = 1;
	if (s_bram)
		s_lit[s_nlit++] = la;
	return 1;
}

// (OPT_RC) the address g + disp of an access in R (r11, or r0 without OPT_A11), or g's host register itself (disp 0)
static int e_addr(int g, uint32_t disp, int R)
{
	const int a = e_rg(g, R);
	if (!disp)
		return a;
	SJC(SC_MEM);
	e_addi(R, a, disp);
	SJC_END();
	return R;
}
#define RN_ (1u << 16)
#define RD_ (1u << 12)
// d(n) = insn(a, b): an ALU operation with Rd at bit 12, its first operand at 16, its second at 0
static void e_op(int n, int a, int b, uint32_t insn)
{
	const int d = e_rd(n, 0);
	E(insn | (uint32_t)a << 16 | (uint32_t)d << 12 | (uint32_t)b);
	e_rw(n, d);
}

// the operation of h natively: 1 done, 0 not (sj_exec does it)
static int e_native(uint32_t op, int h, uint32_t pcv)
{
	if (s_sj_dbg & 1)
		return 0;
	const int n = EN, m = EM;
	const uint32_t i8 = op & 0xff, s8 = SEXT8(op);
	const int mem = !(s_sj_dbg & 4);
	switch (h) {
	case H_NOP: return 1;
	case H_MOV: e_rw(n, e_rg(m, 0)); return 1;
	case H_MOVI: { const int d = e_rd(n, 0); e_imm(d, s8); e_rw(n, d); return 1; }
	case H_MOVA: {
		if (s_dyn) return 0;
		const int d = e_rd(0, 0);
		e_imm(d, ((pcv + 2) & ~3u) + i8 * 4); e_rw(0, d); return 1;
	}
	case H_MOVT: { const int t = e_rg(RC_SR, 0); e_op(n, t, 0, 0xe2000001u); return 1; }   // and r0, r0, #1
	case H_ADD: { const int a = e_rg(n, 0), b = e_rg(m, 1); e_op(n, a, b, 0xe0800000u); return 1; }
	case H_ADDI: {
		const int a = e_rg(n, 0), d = e_rd(n, 0);
		e_addi(d, a, s8); e_rw(n, d); return 1;
	}
	case H_SUB: { const int a = e_rg(n, 0), b = e_rg(m, 1); e_op(n, a, b, 0xe0400000u); return 1; }
	case H_AND: { const int a = e_rg(n, 0), b = e_rg(m, 1); e_op(n, a, b, 0xe0000000u); return 1; }
	case H_OR: { const int a = e_rg(n, 0), b = e_rg(m, 1); e_op(n, a, b, 0xe1800000u); return 1; }
	case H_XOR: { const int a = e_rg(n, 0), b = e_rg(m, 1); e_op(n, a, b, 0xe0200000u); return 1; }
	case H_NOT: e_op(n, 0, e_rg(m, 0), 0xe1e00000u); return 1;        // mvn r0, r0
	case H_NEG: e_op(n, e_rg(m, 0), 0, 0xe2600000u); return 1;        // rsb r0, r0, #0
	case H_EXTUB: e_op(n, 0, e_rg(m, 0), 0xe6ef0070u); return 1;
	case H_EXTUW: e_op(n, 0, e_rg(m, 0), 0xe6ff0070u); return 1;
	case H_EXTSB: e_op(n, 0, e_rg(m, 0), 0xe6af0070u); return 1;
	case H_EXTSW: e_op(n, 0, e_rg(m, 0), 0xe6bf0070u); return 1;
	case H_SWAPB: {
		const int a = e_rg(m, 0), d = e_rd(n, 0);
		E(0xe6bf1fb0u | (uint32_t)a);   // rev16 r1, r0
		if (d != a) e_mov(d, a);
		E(bfi(d, 1, 0, 16));            // r0[15:0] = r1[15:0]
		e_rw(n, d);
		return 1;
	}
	case H_SWAPW: e_op(n, 0, e_rg(m, 0), 0xe1a00860u); return 1;      // ror r0, r0, #16
	case H_XTRCT: {
		const int a = e_rg(n, 0), b = e_rg(m, 1);
		int d = e_rd(n, 0);
		if (d == b) d = 0;   // (n == m)
		E(0xe1a00820u | (uint32_t)d << 12 | (uint32_t)a);                      // lsr r0, r0, #16
		E(0xe1800800u | (uint32_t)d << 16 | (uint32_t)d << 12 | (uint32_t)b);  // orr r0, r0, r1, lsl #16
		e_rw(n, d);
		return 1;
	}
	case H_SHLL2: case H_SHLL8: case H_SHLL16: case H_SHLR2: case H_SHLR8: case H_SHLR16: {
		const uint32_t sh = (h == H_SHLL2 || h == H_SHLR2) ? 2 : (h == H_SHLL8 || h == H_SHLR8) ? 8 : 16;
		const int right = h == H_SHLR2 || h == H_SHLR8 || h == H_SHLR16;
		e_op(n, 0, e_rg(n, 0), 0xe1a00000u | sh << 7 | (right ? 0x20u : 0));
		return 1;
	}
	case H_SHLL: case H_SHLR: case H_SHAR: {
		const int a = e_rg(n, 0), t = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
		E((h == H_SHLL ? 0xe1b00080u : h == H_SHLR ? 0xe1b000a0u : 0xe1b000c0u) | (uint32_t)d << 12 | (uint32_t)a);   // lsls / lsrs / asrs r0, r0, #1
		E(0xe3c00001u | (uint32_t)t << 16 | (uint32_t)dt << 12);   // bic r2, r2, #1
		E(0x23800001u | (uint32_t)dt << 16 | (uint32_t)dt << 12);  // orrcs r2, r2, #1
		e_rw(n, d);
		e_rw(RC_SR, dt);
		e_tflags(0x2);
		return 1;
	}
	case H_ROTL: {
		const int a = e_rg(n, 0), t = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
		E(0xe1a00fe0u | (uint32_t)d << 12 | (uint32_t)a);   // ror r0, r0, #31
		if (dt != t) e_mov(dt, t);
		E(bfi(dt, d, 0, 1));
		e_rw(n, d); e_rw(RC_SR, dt);
		return 1;
	}
	case H_ROTR: {
		const int a = e_rg(n, 0), t = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
		if (dt != t) e_mov(dt, t);
		E(bfi(dt, a, 0, 1));
		E(0xe1a000e0u | (uint32_t)d << 12 | (uint32_t)a);   // ror r0, r0, #1
		e_rw(n, d); e_rw(RC_SR, dt);
		return 1;
	}
	case H_ROTCL: {
		const int a = e_rg(n, 0), t = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
		E(0xe1a01fa0u | (uint32_t)a);        // lsr r1, r0, #31
		E(0xe2003001u | (uint32_t)t << 16);  // and r3, r2, #1
		E(0xe1830080u | (uint32_t)d << 12 | (uint32_t)a);   // orr r0, r3, r0, lsl #1
		if (dt != t) e_mov(dt, t);
		E(bfi(dt, 1, 0, 1));
		e_rw(n, d); e_rw(RC_SR, dt);
		return 1;
	}
	case H_ROTCR: {
		const int a = e_rg(n, 0), t = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
		E(0xe2003001u | (uint32_t)t << 16);  // and r3, r2, #1
		if (dt != t) e_mov(dt, t);
		E(bfi(dt, a, 0, 1));
		E(0xe1a000a0u | (uint32_t)d << 12 | (uint32_t)a);   // lsr r0, r0, #1
		E(0xe1800f83u | (uint32_t)d << 16 | (uint32_t)d << 12);   // orr r0, r0, r3, lsl #31
		e_rw(n, d); e_rw(RC_SR, dt);
		return 1;
	}
	case H_SHAD: case H_SHLD: {
		const int a = e_rg(n, 0), b = e_rg(m, 1), d = e_rd(n, 0);
		E(0xe3100102u | (uint32_t)b << 16);  // tst r1, #0x80000000
		E(0xe200201fu | (uint32_t)b << 16);  // and r2, r1, #0x1f
		E(0x12622020u);        // rsbne r2, r2, #32
		E(0x01a00210u | (uint32_t)d << 12 | (uint32_t)a);   // lsleq r0, r0, r2
		E((h == H_SHAD ? 0x11a00250u : 0x11a00230u) | (uint32_t)d << 12 | (uint32_t)a);   // asrne / lsrne r0, r0, r2
		e_rw(n, d);
		return 1;
	}
	case H_CMPEQ: case H_CMPHS: case H_CMPGE: case H_CMPHI: case H_CMPGT: case H_TST: {
		const int a = e_rg(n, 0), b = e_rg(m, 1);
		E((h == H_TST ? 0xe1100000u : 0xe1500000u) | (uint32_t)a << 16 | (uint32_t)b);   // cmp / tst r0, r1
		e_sett(h == H_CMPEQ || h == H_TST ? 0x0 : h == H_CMPHS ? 0x2 : h == H_CMPGE ? 0xa : h == H_CMPHI ? 0x8 : 0xc);
		return 1;
	}
	case H_CMPPZ: case H_CMPPL:
		E(0xe3500000u | (uint32_t)e_rg(n, 0) << 16);   // cmp r0, #0
		e_sett(h == H_CMPPZ ? 0xa : 0xc);
		return 1;
	case H_CMPIM: { const int a = e_rg(0, 0); e_imm(1, s8); E(0xe1500001u | (uint32_t)a << 16); e_sett(0x0); return 1; }
	case H_CMPSTR: {
		const int a = e_rg(n, 0), b = e_rg(m, 1);
		E(0xe0200000u | (uint32_t)a << 16 | (uint32_t)b);   // eor r0, r0, r1
		E(0xe31004ffu);        // tst r0, #0xff000000
		E(0x131008ffu);        // tstne r0, #0xff0000
		E(0x13100cffu);        // tstne r0, #0xff00
		E(0x131000ffu);        // tstne r0, #0xff
		e_sett(0x0);
		return 1;
	}
	case H_TSTI: E(0xe3100000u | (uint32_t)e_rg(0, 0) << 16 | i8); e_sett(0x0); return 1;
	case H_ANDI: e_op(0, e_rg(0, 0), 0, 0xe2000000u | i8); return 1;
	case H_ORI: e_op(0, e_rg(0, 0), 0, 0xe3800000u | i8); return 1;
	case H_XORI: e_op(0, e_rg(0, 0), 0, 0xe2200000u | i8); return 1;
	case H_DT: e_op(n, e_rg(n, 0), 0, 0xe2500001u); e_sett(0x0); return 1;   // subs r0, r0, #1
	case H_CLRT: case H_SETT: case H_DIV0U: {
		const int t = e_rg(RC_SR, 2), dt = e_rd(RC_SR, 2);
		if (h == H_DIV0U) {
			E(0xe3c00c03u | (uint32_t)t << 16 | (uint32_t)dt << 12);   // bic r2, r2, #0x300
			E(0xe3c00001u | (uint32_t)dt << 16 | (uint32_t)dt << 12);  // bic r2, r2, #1
		} else
			E((h == H_SETT ? 0xe3800001u : 0xe3c00001u) | (uint32_t)t << 16 | (uint32_t)dt << 12);   // orr / bic r2, r2, #1
		e_rw(RC_SR, dt);
		return 1;
	}
	case H_DIV0S: {
		const int a = e_rg(n, 0), b = e_rg(m, 1), t = e_rg(RC_SR, 2), dt = e_rd(RC_SR, 2);
		const uint32_t D = (uint32_t)dt << 16 | (uint32_t)dt << 12;
		E(0xe3c00c03u | (uint32_t)t << 16 | (uint32_t)dt << 12); E(0xe3c00001u | D);   // bic r2, #0x301
		E(0xe1a03fa0u | (uint32_t)a);        // lsr r3, r0, #31
		E(0xe1800403u | D);                  // orr r2, r2, r3, lsl #8
		E(0xe1a03fa0u | (uint32_t)b);        // lsr r3, r1, #31
		E(0xe1800483u | D);                  // orr r2, r2, r3, lsl #9
		E(0xe0203000u | (uint32_t)a << 16 | (uint32_t)b);   // eor r3, r0, r1
		E(0xe1800fa3u | D);                  // orr r2, r2, r3, lsr #31
		e_rw(RC_SR, dt);
		return 1;
	}
	case H_DIV1:
		if (SJ_OPT(OPT_DIV1N)) {   // (op_div1: Q' = Rn's bit 31, Rn = Rn << 1 | T, Rn -= Rm when Q == M else += Rm;
			// T = Q' ^ carry ^ (Q ^ M) with ARM's carry of subs / adds (one adcs: Rn + ~Rm + 1 or Rn + Rm + 0), Q = T ^ M ^ 1)
			const int a = e_rg(n, 0), b = e_rg(m, 1), s = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
			const uint32_t S = (uint32_t)s, D = (uint32_t)d, DT = (uint32_t)dt;
			if (SJ_OPT2(OPT2_DIV1)) {   // (as below; T and Q set with two bfi)
				const uint32_t B = m == n ? D : (uint32_t)b;
				E(0xe2003001u | S << 16);                       // and r3, s, #1 (T)
				E(0xe1a0cfa0u | (uint32_t)a);                   // lsr r12, a, #31 (Q')
				E(0xe1830080u | D << 12 | (uint32_t)a);         // orr d, r3, a, lsl #1
				E(0xe02030a0u | S << 16 | S);                   // eor r3, s, s, lsr #1 (bit 8: Q ^ M)
				E(0xe3130c01u);                                 // tst r3, #0x100 (eq: subtract; C = 0)
				E(0xe02cc423u);                                 // eor r12, r12, r3, lsr #8
				E(0x01e03000u | B);                             // mvneq r3, b
				E(0x11a03000u | B);                             // movne r3, b
				E(0x01530003u);                                 // cmpeq r3, r3 (C = 1)
				E(0xe0b00003u | D << 16 | D << 12);             // adcs d, d, r3
				E(0xe2acc000u);                                 // adc r12, r12, #0 (bit 0: T')
				if (dt != s)
					e_mov(dt, s);
				E(bfi(dt, 12, 0, 1));                           // T = T'
				E(0xe02cc4a0u | S);                             // eor r12, r12, s, lsr #9 (bit 0: T' ^ M)
				E(0xe22cc001u);                                 // eor r12, r12, #1 (Q = T' ^ M ^ 1)
				E(bfi(dt, 12, 8, 1));
				e_rw(n, d);
				e_rw(RC_SR, dt);
				return 1;
			}
			E(0xe2003001u | S << 16);                           // and r3, s, #1 (T)
			E(0xe1a0cfa0u | (uint32_t)a);                       // lsr r12, a, #31 (Q')
			E(0xe1830080u | D << 12 | (uint32_t)a);             // orr d, r3, a, lsl #1
			const uint32_t B = m == n ? D : (uint32_t)b;        // (Rm: the shifted Rn when m == n)
			E(0xe02030a0u | S << 16 | S);                       // eor r3, s, s, lsr #1 (bit 8: Q ^ M)
			E(0xe3130c01u);                                     // tst r3, #0x100 (eq: subtract; C = 0)
			E(0xe02cc423u);                                     // eor r12, r12, r3, lsr #8
			E(0x01e03000u | B);                                 // mvneq r3, b
			E(0x11a03000u | B);                                 // movne r3, b
			E(0x01530003u);                                     // cmpeq r3, r3 (C = 1)
			E(0xe0b00003u | D << 16 | D << 12);                 // adcs d, d, r3
			E(0xe2acc000u);                                     // adc r12, r12, #0 (bit 0: T)
			E(0xe20c3001u);                                     // and r3, r12, #1
			E(0xe023c4a0u | S);                                 // eor r12, r3, s, lsr #9 (bit 0: T ^ M = !Q)
			E(0xe3c00c01u | S << 16 | DT << 12);                // bic dt, s, #0x100
			E(0xe3c00001u | DT << 16 | DT << 12);               // bic dt, dt, #1
			E(0xe1800003u | DT << 16 | DT << 12);               // orr dt, dt, r3
			E(0xe31c0001u);                                     // tst r12, #1
			E(0x03800c01u | DT << 16 | DT << 12);               // orreq dt, dt, #0x100
			e_rw(n, d);
			e_rw(RC_SR, dt);
			return 1;
		}
		e_mov(0, 4);
		e_imm(1, op);
		e_call((const void *)sj_div1);   // (OPT_RC: the guest registers written back first)
		e_rc_kill(1u << n | 1u << RC_SR);
		return 1;
	case H_ADDC: case H_SUBC: {
		const int a = e_rg(n, 0), b = e_rg(m, 1), t = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
		const uint32_t ab = (uint32_t)a << 16 | (uint32_t)d << 12 | (uint32_t)b;
		if (h == H_ADDC) {
			E(0xe1b030a0u | (uint32_t)t);   // lsrs r3, r2, #1 (C = T)
			E(0xe0b00000u | ab);            // adcs r0, r0, r1
			E(0xe3c00001u | (uint32_t)t << 16 | (uint32_t)dt << 12);
			E(0x23800001u | (uint32_t)dt << 16 | (uint32_t)dt << 12);   // orrcs
		} else {
			E(0xe2003001u | (uint32_t)t << 16);   // and r3, r2, #1
			E(0xe2733000u);    // rsbs r3, r3, #0 (C = !T)
			E(0xe0d00000u | ab);            // sbcs r0, r0, r1
			E(0xe3c00001u | (uint32_t)t << 16 | (uint32_t)dt << 12);
			E(0x33800001u | (uint32_t)dt << 16 | (uint32_t)dt << 12);   // orrcc
		}
		e_rw(n, d);
		e_rw(RC_SR, dt);
		return 1;
	}
	case H_NEGC: {
		const int b = e_rg(m, 1), t = e_rg(RC_SR, 2), d = e_rd(n, 0), dt = e_rd(RC_SR, 2);
		E(0xe2003001u | (uint32_t)t << 16);  // and r3, r2, #1
		E(0xe2733000u);        // rsbs r3, r3, #0 (C = !T)
		E(0xe2f00000u | (uint32_t)b << 16 | (uint32_t)d << 12);   // rscs r0, r1, #0
		E(0xe3c00001u | (uint32_t)t << 16 | (uint32_t)dt << 12);
		E(0x33800001u | (uint32_t)dt << 16 | (uint32_t)dt << 12);   // orrcc
		e_rw(n, d);
		e_rw(RC_SR, dt);
		return 1;
	}
	case H_MULL: { const int a = e_rg(n, 0), b = e_rg(m, 1); E(0xe0000090u | (uint32_t)b << 8 | (uint32_t)a); e_str(0, COFS(macl)); return 1; }   // mul r0, r0, r1
	case H_MULU: case H_MULS: {
		const int a = e_rg(n, 0), b = e_rg(m, 1);
		E((h == H_MULU ? 0xe6ff0070u : 0xe6bf0070u) | (uint32_t)a);          // uxth / sxth r0, r0
		E((h == H_MULU ? 0xe6ff1070u : 0xe6bf1070u) | (uint32_t)b);          // uxth / sxth r1, r1
		E(0xe0000190u); e_str(0, COFS(macl));
		return 1;
	}
	case H_DMULU: case H_DMULS: {
		const int a = e_rg(n, 0), b = e_rg(m, 1);
		E((h == H_DMULU ? 0xe0832090u : 0xe0c32090u) | (uint32_t)b << 8 | (uint32_t)a);   // umull / smull r2, r3, r0, r1
		e_str(3, COFS(mach));
		e_str(2, COFS(macl));
		return 1;
	}
	case H_STS_MACH: case H_STS_MACL: case H_STS_PR: case H_STC_GBR: {
		const int d = e_rd(n, 0);
		e_ldr(d, h == H_STS_MACH ? COFS(mach) : h == H_STS_MACL ? COFS(macl) : h == H_STS_PR ? COFS(pr) : COFS(gbr));
		e_rw(n, d);
		return 1;
	}
	case H_STC_SR: e_rw(n, e_rg(RC_SR, 0)); return 1;
	case H_LDS_MACH: e_str(e_rg(n, 0), COFS(mach)); return 1;
	case H_LDS_MACL: e_str(e_rg(n, 0), COFS(macl)); return 1;
	case H_LDS_PR: e_str(e_rg(n, 0), COFS(pr)); return 1;
	case H_LDC_GBR: e_str(e_rg(n, 0), COFS(gbr)); return 1;
	case H_CLRMAC: E(0xe3a00000u); e_str(0, COFS(mach)); e_str(0, COFS(macl)); return 1;
	default: break;
	}
	if (!mem)
		return 0;
	const int R = SJ_OPT(OPT_A11) ? 11 : 0;   // (the address's register)
	switch (h) {
	// ---- loads
	case H_MOVB_L: case H_MOVW_L: case H_MOVL_L:
		if (SJ_K(m) && e_kload(s_kv[m], h == H_MOVB_L ? 1 : h == H_MOVW_L ? 2 : 4, 1, n))
			return 1;
		e_load(h == H_MOVB_L ? 1 : h == H_MOVW_L ? 2 : 4, 1, n, 0, pcv, e_addr(m, 0, R), -1, 0);
		return 1;
	case H_MOVB_L0: case H_MOVW_L0: case H_MOVL_L0: {
		const int a = e_rg(m, 0), b = e_rg(0, 1);
		E(0xe0800000u | (uint32_t)a << 16 | (uint32_t)R << 12 | (uint32_t)b);   // add R, r0, r1
		e_load(h == H_MOVB_L0 ? 1 : h == H_MOVW_L0 ? 2 : 4, 1, n, 0, pcv, R, -1, 0);
		return 1;
	}
	case H_MOVL_L4:
		if (SJ_K(m) && e_kload(s_kv[m] + (op & 15) * 4, 4, 0, n))
			return 1;
		e_load(4, 0, n, 0, pcv, e_addr(m, (op & 15) * 4, R), -1, 0);
		return 1;
	case H_MOVB_L4R0: case H_MOVW_L4R0:
		if (SJ_K(m) && e_kload(s_kv[m] + (op & 15) * (h == H_MOVB_L4R0 ? 1u : 2u), h == H_MOVB_L4R0 ? 1 : 2, 1, 0))
			return 1;
		e_load(h == H_MOVB_L4R0 ? 1 : 2, 1, 0, 0, pcv, e_addr(m, (op & 15) * (h == H_MOVB_L4R0 ? 1u : 2u), R), -1, 0);
		return 1;
	case H_MOVB_LG: case H_MOVW_LG: case H_MOVL_LG: {
		const uint32_t sz = h == H_MOVB_LG ? 1 : h == H_MOVW_LG ? 2 : 4;
		e_ldr(R, COFS(gbr)); e_addi(R, R, i8 * sz);
		e_load((int)sz, 1, 0, 0, pcv, R, -1, 0);
		return 1;
	}
	case H_MOVW_I: case H_MOVL_I: {
		if (s_dyn) return 0;
		const uint32_t la = h == H_MOVW_I ? pcv + i8 * 2 + 2 : ((pcv + 2) & ~3u) + i8 * 4;
		if (e_literal(la, h == H_MOVW_I ? 2 : 4, n))
			return 1;
		e_imm(R, la);
		e_load(h == H_MOVW_I ? 2 : 4, h == H_MOVW_I, n, 0, pcv, R, -1, 0);
		return 1;
	}
	case H_MOVB_P: case H_MOVW_P: case H_MOVL_P: {
		const int sz = h == H_MOVB_P ? 1 : h == H_MOVW_P ? 2 : 4;
		const int inc = SJ_RCF && n != m;   // (OPT_RC: the post-increment in e_load, before the penalty)
		e_load(sz, 1, n, 0, pcv, e_addr(m, 0, R), inc ? m : -1, (uint32_t)sz);
		if (n != m && !inc) {
			if (R == 11) E(0xe28b0000u | (uint32_t)sz);   // add r0, r11, #sz (r11: the address, Rm before)
			else { e_ldr(0, RO(m)); E(0xe2800000u | (uint32_t)sz); }
			e_str(0, RO(m));
		}
		return 1;
	}
	case H_LDSM_MACH: case H_LDSM_MACL: case H_LDSM_PR: case H_LDCM_GBR: {
		const uint32_t f = h == H_LDSM_MACH ? COFS(mach) : h == H_LDSM_MACL ? COFS(macl) : h == H_LDSM_PR ? COFS(pr) : COFS(gbr);
		e_load(4, 0, -1, f, pcv, e_addr(n, 0, R), SJ_RCF ? n : -1, 4);
		if (!SJ_RCF) {
			if (R == 11) E(0xe28b0004u);   // add r0, r11, #4
			else { e_ldr(0, RO(n)); E(0xe2800004u); }   // add r0, r0, #4
			e_str(0, RO(n));
		}
		return 1;
	}
	// ---- stores
	case H_MOVB_S: case H_MOVW_S: case H_MOVL_S: {
		const int a = e_addr(n, 0, R);
		const int v = e_rg(m, 1);
		sj_sk(SJ_K(n), s_kv[n]);
		e_store(h == H_MOVB_S ? 1 : h == H_MOVW_S ? 2 : 4, pcv, a, v);
		return 1;
	}
	case H_MOVB_S0: case H_MOVW_S0: case H_MOVL_S0: {
		const int a = e_rg(n, 0), b = e_rg(0, 1);
		E(0xe0800000u | (uint32_t)a << 16 | (uint32_t)R << 12 | (uint32_t)b);   // add R, r0, r1
		const int v = e_rg(m, 1);
		sj_sk(SJ_K(n) && SJ_K(0), s_kv[n] + s_kv[0]);
		e_store(h == H_MOVB_S0 ? 1 : h == H_MOVW_S0 ? 2 : 4, pcv, R, v);
		return 1;
	}
	case H_MOVL_S4: {
		const int a = e_addr(n, (op & 15) * 4, R);
		const int v = e_rg(m, 1);
		sj_sk(SJ_K(n), s_kv[n] + (op & 15) * 4);
		e_store(4, pcv, a, v);
		return 1;
	}
	case H_MOVB_S4R0: case H_MOVW_S4R0: {
		const int a = e_addr(m, (op & 15) * (h == H_MOVB_S4R0 ? 1u : 2u), R);
		const int v = e_rg(0, 1);
		sj_sk(SJ_K(m), s_kv[m] + (op & 15) * (h == H_MOVB_S4R0 ? 1u : 2u));
		e_store(h == H_MOVB_S4R0 ? 1 : 2, pcv, a, v);
		return 1;
	}
	case H_MOVB_SG: case H_MOVW_SG: case H_MOVL_SG: {
		const uint32_t sz = h == H_MOVB_SG ? 1 : h == H_MOVW_SG ? 2 : 4;
		e_ldr(R, COFS(gbr)); e_addi(R, R, i8 * sz);
		e_store((int)sz, pcv, R, e_rg(0, 1));
		return 1;
	}
	case H_MOVB_M: case H_MOVW_M: case H_MOVL_M: {
		const uint32_t sz = h == H_MOVB_M ? 1 : h == H_MOVW_M ? 2 : 4;
		int v = e_rg(m, 1);
		if (m == n && v != 1) {   // (the value before the decrement)
			e_mov(1, v);
			v = 1;
		}
		const int a = e_rg(n, 0);
		const int d = rc_h(n) == a && e_ta_ok(a) && R == 11 ? a : R;   // (OPT_TA: Rn's host register decremented in place)
		E(0xe2400000u | (uint32_t)a << 16 | (uint32_t)d << 12 | sz);   // sub R, r0, #sz
		e_rw(n, d);
		e_store((int)sz, pcv, d, v);
		return 1;
	}
	case H_MOVCAL: {
		const int a = e_addr(n, 0, R);
		e_store(4, pcv, a, e_rg(0, 1));
		return 1;
	}
	case H_STSM_MACH: case H_STSM_MACL: case H_STSM_PR: case H_STCM_GBR: case H_STCM_SR: {
		const uint32_t f = h == H_STSM_MACH ? COFS(mach) : h == H_STSM_MACL ? COFS(macl) : h == H_STSM_PR ? COFS(pr) :
		                   COFS(gbr);
		const int a = e_rg(n, 0);
		const int d = rc_h(n) == a && e_ta_ok(a) && R == 11 ? a : R;   // (OPT_TA: Rn's host register decremented in place)
		E(0xe2400004u | (uint32_t)a << 16 | (uint32_t)d << 12);       // sub R, r0, #4
		e_rw(n, d);
		int v = 1;
		if (h == H_STCM_SR)
			v = e_rg(RC_SR, 1);
		else
			e_ldr(1, f);
		e_store(4, pcv, d, v);
		return 1;
	}
	default:
		return 0;
	}
}

/***************************************************************************
    instructions and blocks
***************************************************************************/

// the interpreter's GO (the pc flush, arg0, the instruction fetch penalty), the operation (native or sj_exec);
// pcv: the instruction's pc (its address + 2, a slot's: the target; c->pc when s_dyn)
static void e_go1(sh3_t *c, uint32_t op, int h, uint32_t pcv);
static void e_go(sh3_t *c, uint32_t op, int h, uint32_t pcv)
{
	if (s_cn == &s_n && s_catn < 255)
		s_catn++;   // (RBX_SH3_JITCAT: a guest instruction starts at the next hot word)
	SJC(SC_MISC);
	e_go1(c, op, h, pcv);
	SJC_END();
}
static void e_go1(sh3_t *c, uint32_t op, int h, uint32_t pcv)
{
	if (s_a0p && !op_helper(h) && h != H_ROTCL && h != H_ROTCR && h != H_ADDC && h != H_SUBC)
		e_a0_flush();   // (OPT2_A0: only those leave a pending arg0 unseen)
	if (c->flush_pc != 1) {   // (MAME sh2drc_add_pcflush: pc == flush_pc + 2)
		if (!s_dyn) {
			if (pcv == c->flush_pc + 2) {
				e_imm(0, pcv - 2);
				e_strf(0, COFS(drc_pc));
			}
		} else {
			if (!s_r0pc || !SJ_OPT(OPT_DPC))   // (OPT_DPC: r0 still has it, just stored by e_delayed)
				e_ldr(0, COFS(pc));
			e_imm(1, c->flush_pc + 2);
			E(0xe1500001u);                 // cmp r0, r1
			const unsigned b = e_bcond(0x1);
			E(0xe2400002u);                 // sub r0, r0, #2
			e_strf(0, COFS(drc_pc));
			e_patch(b);
		}
	}
	s_r0pc = 0;
	if (op_helper(h)) {
		s_a0p = 0;   // (OPT2_A0: one pending is overwritten here)
		if (SJ_OPT2(OPT2_A0) && h == H_DIV1 && SJ_OPT(OPT_DIV1N) && !c->exact && !s_sj_inslot) {
			s_a0p = 1;
			s_a0v = op;
		} else {
			e_imm(0, op);
			e_strf(0, COFS(arg0));
		}
	}
	if ((0x8011u >> (op >> 12)) & 1)
		e_ipen();
}
static void e_insn_c(uint32_t op, int h, uint32_t pcv);
static void e_insn(sh3_t *c, uint32_t op, int h, uint32_t pcv)
{
	e_go(c, op, h, pcv);
	SJC(SC_OP);
	const int nat = e_native(op, h, pcv);
	if (!nat) {
		s_cat = SC_CALL;
		e_insn_c(op, h, pcv);
	}
	SJC_END();
}
static void e_insn_c(uint32_t op, int h, uint32_t pcv)
{
	const int t = sj_touches(h);
	if (t)
		e_str(5, COFS(icount));
	e_mov(0, 4);
	e_imm(1, op);
	e_imm(2, (uint32_t)h);
	e_pcv(3, pcv);
	e_call((const void *)sj_exec);   // (OPT_RC: the guest registers written back first)
	e_rc_kill(~0u);                  // (any of them may have changed)
	if (t) {
		e_flag_set(0);
		e_ldr(5, COFS(icount));
		s_r10 = 1;
	}
}

static inline uint16_t sj_op(const uint8_t *page, uint32_t a) { return *(const uint16_t *)(page + ((a & 0xffe) ^ 2)); }

static unsigned s_nmark;
static uint32_t s_mark[2 * SJ_MAX_INSNS + 4];

// the memory of the code in page pg as sj_build takes it (the read entry, or the write entry's: fetch_wr; RAM, a write
// entry, the same memory), NULL: none; *ram: a write entry (its writes to be hooked)
static const uint8_t *sj_code_page(sh3_t *c, uint32_t pg, int *ram)
{
	uint8_t *const host = s_sj_pslot[pg] ? s_sj_host[s_sj_pslot[pg] - 1] : c->wr[pg];
	const uint8_t *page = c->rd[pg];
	if (!page) {
		if (!c->fetch_wr || !host)
			return NULL;
		page = host;
	} else if (host && host != page)
		return NULL;
	*ram = host != NULL;
	return page;
}
// (OPT_INLB) the block may go on at t (after a delayed transfer, s_inl_n instructions made): room left, t not made yet
// in the block (no loops), its page one of the block's or a new one with code memory
static int s_sj_inln = 8, s_sj_inli = 24, s_sj_inlk = 3;   // (OPT_INLB: RBX_SH3_INL = continuations, the block's
                                                            // guest instructions before one, kinds: 1 BRA, 2 calls, 4 RTS,
                                                            // 8 JMP / BRAF; more code made than these gains, ADR-369)
static int sj_inl_ok(sh3_t *c, uint32_t t)
{
	if (!SJ_OPT(OPT_INLB) || (t & 1) || t >= 0xe0000000u || s_ninl >= s_sj_inln || s_inl_n + 2 + 8 > s_sj_inli || s_inl_n + 2 + 8 > SJ_MAX_INSNS ||
	    s_n + s_nc > SJ_BUF_LIMIT - 1200 || s_nx > SJ_MAXX - 64 || s_nsite > SJ_MAXX * 2 - 128 || s_nbl > SJ_MAXBL - 256)
		return 0;
	for (unsigned k = 0; k < s_nmark; k++)
		if (s_mark[k] == t)
			return 0;
	const uint32_t pg = PAGE(t & SH34_AM);
	for (unsigned k = 0; k < s_nipg; k++)
		if (s_ipg[k] == pg)
			return s_ipage[k] != NULL;
	if (s_nipg >= SJ_INL_PG)
		return 0;
	int ram = 0;
	const uint8_t *const p = sj_code_page(c, pg, &ram);
	if (!p)
		return 0;
	s_ipg[s_nipg] = pg;
	s_ipage[s_nipg] = p;
	s_iram[s_nipg++] = (uint8_t)ram;
	return 1;
}

// r0 = a delayed transfer's target computed at run time: 0 becomes a + 4. The interpreter keeps the pending target
// in delay with 0 for none (MAME's sh_common_execution m_delay), so a transfer to address 0 does not happen there:
// the slot runs with the pc after it and the code goes on after the slot (only pr changed by JSR / BSRF)
static void e_dyn0(uint32_t a)
{
	E(0xe3500000u);   // cmp r0, #0
	if (s_nhot) {     // (other cold branches pending: in line)
		const unsigned nz = e_bcond(0x1);   // bne
		e_imm(0, a + 4);
		e_patch(nz);
		return;
	}
	e_tocold(0x0);    // beq
	e_cold();
	e_imm(0, a + 4);
	e_hot();
}

// a delayed transfer at a (h, op) with its slot (hs, sop) at a + 2: the slot run with the target as its pc, the
// count-off, the exit to the target (a target of 0: a + 4, see e_dyn0)
static void e_delayed1(sh3_t *c, uint32_t a, uint32_t op, int h, uint32_t sop, int hs);
static void e_delayed(sh3_t *c, uint32_t a, uint32_t op, int h, uint32_t sop, int hs)
{
	SJC(SC_EXIT);
	e_delayed1(c, a, op, h, sop, hs);
	SJC_END();
}
static void e_delayed1(sh3_t *c, uint32_t a, uint32_t op, int h, uint32_t sop, int hs)
{
	const int n = EN;
	e_go(c, op, h, a + 2);   // (the icache of groups 0 and 4; the transfer's operation below)
	uint32_t t = 0;
	int dyn = 0;
	unsigned nt = 0;
	switch (h) {
	case H_BRA: t = a + 4 + SEXT12(op & 0xfff) * 2; break;
	case H_BSR: t = a + 4 + SEXT12(op & 0xfff) * 2; e_imm(0, a + 4); e_str(0, COFS(pr)); break;
	case H_BTS: case H_BFS:
		t = a + 4 + SEXT8(op) * 2;
		nt = e_tbranch(h == H_BTS);         // (not taken)
		break;
	case H_RTS:
		if (SJ_OPT(OPT_INLB) && s_prk) { t = s_prv; break; }   // (OPT_INLB: PR set in this block, as BRA)
		e_ldr(0, COFS(pr)); e_dyn0(a); e_str(0, COFS(pc)); dyn = 1; s_r0pc = 1; break;
	case H_JMP: case H_JSR:
		if (h == H_JSR) { e_imm(1, a + 4); e_str(1, COFS(pr)); }
		if (SJ_K(n)) { t = s_kv[n]; break; }   // (OPT_KREG: as BRA)
		{   // (the register cache's copy into r0, then a target of 0 falls through: ADR-135 with ADR-140)
			const int rr = e_rg(n, 0);
			if (rr != 0)
				e_mov(0, rr);
		}
		e_dyn0(a); e_str(0, COFS(pc)); dyn = 1; s_r0pc = 1;
		break;
	case H_BRAF: case H_BSRF:
		if (h == H_BSRF) { e_imm(1, a + 4); e_str(1, COFS(pr)); }
		if (SJ_K(n)) { t = s_kv[n] + a + 4; break; }
		e_addi(0, e_rg(n, 0), a + 4); e_dyn0(a); e_str(0, COFS(pc)); dyn = 1; s_r0pc = 1;
		break;
	default: break;
	}
	if (!dyn && t == 0)   // (a target of 0: no transfer, as for e_dyn0)
		t = a + 4;
	if (h == H_BSR || h == H_JSR || h == H_BSRF) {   // (OPT_INLB: PR known from here)
		s_prk = 1;
		s_prv = a + 4;
	}
	// (OPT_INLB) a transfer to a known address the block goes on at: no exit after the slot's update point
	const int kind = h == H_BRA ? 1 : h == H_BSR || h == H_JSR || h == H_BSRF ? 2 : h == H_RTS ? 4 : 8;
	const int cont = !dyn && h != H_BTS && h != H_BFS && (s_sj_inlk & kind) && sj_inl_ok(c, t);
	const uint32_t pend0 = s_pend;
	const int pdyn0 = s_pdyn;
	s_pend += (uint32_t)op_cost(h);
	s_dyn = dyn;
	const uint32_t kmask0 = s_kmask;   // (not taken: the slot is translated again as an instruction)
	uint32_t kl0[SJ_KL_N];
	const unsigned nkl0 = s_nkl;
	memcpy(kl0, s_kl, sizeof(kl0));
	const uint32_t rcl0 = s_rcl, rcd0 = s_rcd;
	s_fuse_ok = 1; s_fcost = (uint32_t)op_cost(hs); s_fnext = t; s_fdyn = dyn; s_fused = 0;
	s_sj_inslot = 1;
	s_apc = a + 2;   // (ADR-413: the slot's samples)
	e_insn(c, sop, hs, t);
	s_sj_inslot = 0;
	s_fuse_ok = 0;
	if (hs == H_LDS_PR || hs == H_LDSM_PR)
		s_prk = 0;
	if (s_fused)
		s_fused = 0;   // (OPT_FUSE: counted off and tested in its access)
	else {
		s_pend += (uint32_t)op_cost(hs);
		e_update_irq(t, dyn, 1);
	}
	if (cont) {   // (on at t: the slot's state stays, what it wrote is not known any more)
		s_kmask &= ~sj_wmask(hs, sop);
		s_nkl = 0;
		s_dyn = 0;
		s_cont = t;
		return;
	}
	e_exit(t, dyn, 1, 1);
	s_dyn = 0;
	s_kmask = kmask0;
	s_nkl = nkl0;
	memcpy(s_kl, kl0, sizeof(kl0));
	s_rcl = rcl0;
	s_rcd = rcd0;
	if (h == H_BTS || h == H_BFS) {   // not taken: the cycles gathered are dropped, on with the slot as an instruction
		e_patch(nt);
		(void)pend0; (void)pdyn0;
		s_pend = 0;
		s_pdyn = 0;
		s_r10 = 0;
	}
}

// translate the block at pc: NULL = none now, SJ_NONE = none at that pc
// (OPT_RC) the guest registers a block uses most get the host registers: its instructions as sj_build will take
// them, each reading or writing one counted
static uint32_t sj_rc_uses(int h, uint32_t op)
{
	const uint32_t n = 1u << ((op >> 8) & 15), m = 1u << ((op >> 4) & 15), T = 1u << RC_SR;
	uint32_t u = 0;
	switch (op >> 12) {
	case 0x0: u = ((op & 15) >= 4 && (op & 15) <= 7) || (op & 15) >= 12 ? n | m | 1 : n; break;
	case 0x1: case 0x2: case 0x3: case 0x6: u = n | m; break;
	case 0x4: case 0x7: case 0x9: case 0xd: case 0xe: u = n; break;
	case 0x5: u = n | m; break;
	case 0x8: u = (op & 0x0f00) <= 0x0500 ? 1 | m : 1; break;
	case 0xc: u = 1; break;
	default: break;
	}
	switch (h) {
	case H_CMPEQ: case H_CMPHS: case H_CMPGE: case H_CMPHI: case H_CMPGT: case H_CMPPZ: case H_CMPPL: case H_CMPIM:
	case H_CMPSTR: case H_TST: case H_TSTI: case H_DT: case H_BT: case H_BF: case H_BTS: case H_BFS: case H_MOVT:
	case H_SHLL: case H_SHLR: case H_SHAR: case H_ROTL: case H_ROTR: case H_ROTCL: case H_ROTCR: case H_ADDC:
	case H_SUBC: case H_NEGC: case H_CLRT: case H_SETT:
		u |= T;
		break;
	default: break;
	}
	return u;
}
static int s_sj_rcdbg = 39, s_sj_rcmax = -1, s_sj_rcmin = 3;   // (RBX_SH3_RCDBG: bits 0-2, 5 the host registers r10, [r8], lr, r6, 8 not SR;
                                               // RBX_SH3_RCMAX: only the first n blocks)
static void sj_rc_alloc(const uint8_t *page, uint32_t pc, uint32_t pg)
{
	if (!SJ_OPT(OPT_RC) || !SJ_OPT(OPT_A11))
		return;
	unsigned cnt[17] = { 0 };
	uint32_t a = pc;
	for (int k = 0; k < SJ_MAX_INSNS && PAGE(a & SH34_AM) == pg; k++, a += 2) {
		const uint32_t op = sj_op(page, a);
		const int h = decode(op);
		if (sj_interp_only(h) || h == H_LDC_SR || h == H_LDCM_SR)
			break;
		const uint32_t u = sj_rc_uses(h, op);
		for (int g = 0; g < 17; g++)
			cnt[g] += (u >> g) & 1;
		if (sj_delayed(h) && h != H_BTS && h != H_BFS) {
			if (PAGE((a + 2) & SH34_AM) == pg) {
				const uint32_t so = sj_op(page, a + 2), us = sj_rc_uses(decode(so), so);
				for (int g = 0; g < 17; g++)
					cnt[g] += (us >> g) & 1;
			}
			break;
		}
	}
	static const int8_t host[4] = { 10, 8, 14, 6 };   // (OPT_R8 off: 10, 14, 6)
	if (s_sj_rcdbg & 8)
		cnt[RC_SR] = 0;
	if (s_sj_rcmax >= 0 && s_sj_nb >= (uint64_t)s_sj_rcmax)
		return;
	for (int g = 0; g < 17; g++)
		s_rch[g] = -1;
	const int nh = SJ_R8 ? 4 : 3;
	for (int k = 0; k < nh; k++) {
		int best = -1;
		for (int g = 0; g < 17; g++)
			if (s_rch[g] < 0 && cnt[g] >= (unsigned)s_sj_rcmin && (best < 0 || cnt[g] > cnt[best]))
				best = g;
		if (best < 0)
			break;
		if (!((s_sj_rcdbg >> (k == 3 ? 5 : k)) & 1)) {
			cnt[best] = 0;
			continue;
		}
		const int hk = SJ_R8 ? k : k + (k > 0);   // (without r8: 10, 14, 6)
		s_rch[best] = (s_sj_rcdbg & 16) ? host[hk ^ 1 ^ (hk >> 1)] : host[hk];
		cnt[best] = 0;
		s_rc = 1;
	}
}
// (OPT_INLB) the register cache chosen again for the code at pc the block goes on at (hot code, nothing gathered): the
// guest registers that leave their host register written back when dirty
static void sj_rc_remap(const uint8_t *page, uint32_t pc, uint32_t pg)
{
	if (!SJ_OPT(OPT_RC) || !SJ_OPT(OPT_A11))
		return;
	int8_t old[17];
	memcpy(old, s_rch, sizeof(old));
	const int rc0 = s_rc;
	if (!rc0)
		s_rcl = s_rcd = 0;
	s_rc = 0;
	for (int g = 0; g < 17; g++)
		s_rch[g] = -1;
	sj_rc_alloc(page, pc, pg);
	for (int g = 0; g < 17; g++) {
		if (!rc0 || old[g] < 0 || (s_rc && s_rch[g] == old[g]))
			continue;
		if ((s_rcl & s_rcd) >> g & 1)
			e_str(old[g], rc_off(g));
		e_rc_kill(1u << g);
	}
	if (!s_rc) {
		s_rcl = s_rcd = 0;
		for (int g = 0; g < 17; g++)
			s_rch[g] = -1;
	}
}

/* (ADR-262, OPT_CLOOP) a copy loop at a block's start, as the games' memcpy and LZ unpackers have them:
     MOV.x @Rs+,Rt ; DT Rc ; MOV.x Rt,@Rd ; BF/S <the loop> ; ADD #size,Rd    (DT and the store either way round)
   (futaribl's heavy scenes: one such loop was a fifth of the JIT's time). The block calls sj_copyloop first, which
   runs whole rounds (byte and long copies) as the interpreter would (the same accesses in order, the calibrated model's
   tag array and penalties, the same count-offs) while nothing but the copy can happen in them: Rc > 1 (the loop goes
   on), icount above a round's clocks with both accesses missing (no count-off below 0), both addresses on plain RAM
   pages (the read and write entries the block's fast paths use: no board, no translated code, no idle recording),
   nothing gathered before the block (r6 0). Then Rs, Rd, Rc, Rt and T as the rounds left them, and the block's code
   goes on as before (the last round, a slice end, a slow page). (12-04: a host loop in the block, sj_cl_pen at a line
   change, was no faster on the Vita; a C loop with tpenalty at every access and the dearest miss found every call was
   slower) */
static uint64_t s_sj_clr, s_sj_clc;   // (RBX_SH3_JITSTAT: rounds run in the copy loops, entries)
static inline const uint8_t *lz_rp(const sh3_t *c, uint32_t a)
{
	return a <= 0xdf000000u ? c->rd[PAGE(a & SH34_AM)] : NULL;
}
static inline uint8_t *lz_wp(const sh3_t *c, uint32_t a)
{
	return a <= 0xdf000000u ? c->wr[PAGE(a & SH34_AM)] : NULL;
}
static inline int sj_cacheable(uint32_t a) { return (a >> 29) != 5 && (a >> 29) != 7; }
typedef struct { uint8_t size, rs, rt, rd, rc; } sj_cl_t;
#define SJ_CL_N 64
static sj_cl_t s_sj_cl[SJ_CL_N];
static unsigned s_sj_ncl;
// a line's tag looked at by tpenalty at its first access, after that only when the other stream's line between is
// another line of the same set (then it may not be in the way used last); not cacheable: every access
static inline __attribute__((always_inline)) int32_t cl_run(sh3_t *c, int32_t icount, const sj_cl_t *de, const uint32_t sz)
{
	uint32_t *const r = c->r;
	uint32_t rs = r[de->rs], rd = r[de->rd], rc = r[de->rc], v = r[de->rt];
	const int32_t need = 6 + 2 * s_tmax;
	uint32_t sl = ~0u, dl = ~0u, spg = ~0u, dpg = ~0u, n = 0;
	const uint8_t *ps = NULL;
	uint8_t *pd = NULL;
	int cs = 0, cd = 0;
	while (rc > 1 && icount >= need) {
		if ((rs >> 12) != spg) {
			if (!(ps = lz_rp(c, rs)))
				break;
			spg = rs >> 12;
			cs = sj_cacheable(rs);
		}
		if ((rd >> 12) != dpg) {
			if (!(pd = lz_wp(c, rd)))
				break;
			dpg = rd >> 12;
			cd = sj_cacheable(rd);
		}
		const uint32_t ls = cs ? rs >> 4 : ~0u, ld = cd ? rd >> 4 : ~1u;   // (not cacheable: tpenalty every access)
		if (sz == 1)
			v = (uint32_t)(int32_t)(int8_t)ps[(rs & 0xfff) ^ 3];
		else
			v = *(const uint32_t *)(ps + (rs & 0xffc));
		if (!cs || ls != sl || (((ls ^ dl) & 511) == 0 && ls != dl))
			icount -= (int32_t)tpenalty(c, rs, 0);
		if (sz == 1)
			pd[(rd & 0xfff) ^ 3] = (uint8_t)v;
		else
			*(uint32_t *)(pd + (rd & 0xffc)) = v;
		if (!cd || ld != dl || (((ld ^ ls) & 511) == 0 && ld != ls))
			icount -= (int32_t)tpenalty(c, rd, 1);
		sl = ls;
		dl = ld;
		rs += sz;
		rd += sz;
		rc--;
		icount -= 6;
		n++;
		// (the rest of both lines: in the way used last, both, when the lines are in two sets or one line)
		if (cs && cd && (rs >> 4) == sl && (rd >> 4) == dl && (((sl ^ dl) & 511) || sl == dl) && rc > 1 && icount >= 6) {
			uint32_t m = (16 - (rs & 15) + sz - 1) / sz;
			const uint32_t md = (16 - (rd & 15) + sz - 1) / sz;
			if (md < m)
				m = md;
			if (rc - 1 < m)
				m = rc - 1;
			if ((uint32_t)(icount / 6) < m)
				m = (uint32_t)(icount / 6);
			for (uint32_t j = 0; j < m; j++, rs += sz, rd += sz) {
				if (sz == 1) {
					v = (uint32_t)(int32_t)(int8_t)ps[(rs & 0xfff) ^ 3];
					pd[(rd & 0xfff) ^ 3] = (uint8_t)v;
				} else {
					v = *(const uint32_t *)(ps + (rs & 0xffc));
					*(uint32_t *)(pd + (rd & 0xffc)) = v;
				}
			}
			rc -= m;
			icount -= 6 * (int32_t)m;
			n += m;
		}
	}
	if (n) {
		r[de->rs] = rs;
		r[de->rt] = v;
		r[de->rd] = rd;
		r[de->rc] = rc;
		c->sr &= ~SH_T;
		if (s_sj_stat) {
			s_sj_clr += n;
			s_sj_clc++;
		}
	}
	return icount;
}
static uint64_t s_sj_cl0, s_sj_cl20, s_sj_unp0;   // (RBX_SH3_JITSTAT: the helpers' calls, with or without rounds)
static int32_t sj_copyloop(sh3_t *c, int32_t icount, const sj_cl_t *de)
{
	if (s_sj_stat)
		s_sj_cl0++;
	if (rbx_prof_pc_on)   // (testing: the sampler's "profpc" counts this as block 2)
		rbx_prof_pc = 2;
	return de->size == 1 ? cl_run(c, icount, de, 1) : cl_run(c, icount, de, 4);
}
// the block at pc starts with such a loop: its sj_copyloop call made (r4 c, r5 icount, r6 the pend from before)
static void sj_cl_emit(sh3_t *c, const uint8_t *page, uint32_t pc)
{
	if (!SJ_OPT(OPT_CLOOP) || c->exact || (pc & 0xfff) > 0xff6 || c->flush_pc - pc <= 8u)
		return;
	uint32_t o[5];
	int h[5];
	for (int i = 0; i < 5; i++) {
		o[i] = sj_op(page, pc + 2 * (uint32_t)i);
		h[i] = decode(o[i]);
		if (op_helper(h[i]))
			return;
	}
	const int sz = h[0] == H_MOVB_P ? 1 : h[0] == H_MOVW_P ? 2 : h[0] == H_MOVL_P ? 4 : 0;
	const int hs = sz == 1 ? H_MOVB_S : sz == 2 ? H_MOVW_S : H_MOVL_S;
	if (!sz || h[3] != H_BFS || h[4] != H_ADDI)
		return;
	const int st = h[1] == H_DT ? 2 : 1, dt = 3 - st;
	if (h[dt] != H_DT || h[st] != hs)
		return;
	const int rt = (o[0] >> 8) & 15, rs = (o[0] >> 4) & 15, rc = (o[dt] >> 8) & 15, rd = (o[st] >> 8) & 15;
	if ((int)((o[st] >> 4) & 15) != rt || (int)((o[4] >> 8) & 15) != rd || (int)(int8_t)(o[4] & 0xff) != sz ||
	    pc + 2 * 3 + 4 + (uint32_t)(int32_t)(int8_t)(o[3] & 0xff) * 2 != pc)
		return;
	if (rs == rt || rs == rd || rs == rc || rt == rd || rt == rc || rd == rc)
		return;
	if (sz == 2)
		return;
	const sj_cl_t want = { (uint8_t)sz, (uint8_t)rs, (uint8_t)rt, (uint8_t)rd, (uint8_t)rc };
	unsigned k = 0;
	while (k < s_sj_ncl && memcmp(&s_sj_cl[k], &want, sizeof(want)))
		k++;
	if (k == s_sj_ncl) {
		if (k == SJ_CL_N)
			return;
		s_sj_cl[s_sj_ncl++] = want;
	}
	E(0xe3560000u);   // cmp r6, #0
	const unsigned skip = e_bcond(0x1);
	E(0xe1a00004u);   // mov r0, r4
	E(0xe1a01005u);   // mov r1, r5
	e_imm(2, (uint32_t)(uintptr_t)&s_sj_cl[k]);
	e_call((const void *)sj_copyloop);
	E(0xe1a05000u);   // mov r5, r0
	e_patch(skip);
}

/* (ADR-36x, OPT_CLOOP2) a copy loop whose destination pointer is a variable in memory at @Rp (ddpdfk 0c1f672c, a
   twentieth of the JIT's host instructions in its heavy scene):
     MOV.L @Rp,Rd ; DT Rc ; MOV.x @Rs+,Rt ; MOV.x Rt,@Rd ; MOV.L @Rp,Rq ; ADD #size,Rq ; BF/S <the loop> ; MOV.L Rq,@Rp
   The block calls sj_copyloop2 first, which runs whole rounds as the interpreter would: the five accesses in order on
   the memory (a store may change what a later load reads), tpenalty at each (the calibrated model), the round's clocks.
   Only while nothing but the copy can happen in a round: Rc > 1, icount above the round's clocks with all five accesses
   missing (no count-off below 0), every address on a plain RAM page (rd / wr entries below 0xdf000000: no board, no
   translated code, no idle recording), nothing gathered before the block (r6 0). Then the registers and T as the
   rounds left them; the block's code does the rest (the last round, a slice end, a slow page) */
typedef struct { uint8_t size, rp, rd, rc, rs, rt, rq; uint8_t cyc; } sj_cl2_t;
#define SJ_CL2_N 32
static sj_cl2_t s_sj_cl2[SJ_CL2_N];
static unsigned s_sj_ncl2;
static uint64_t s_sj_cl2r, s_sj_cl2c;   // (RBX_SH3_JITSTAT: rounds, entries)
static inline __attribute__((always_inline)) int32_t cl2_run(sh3_t *c, int32_t icount, const sj_cl2_t *de, const uint32_t sz)
{
	uint32_t *const r = c->r;
	const uint32_t p = r[de->rp];
	uint32_t d = r[de->rd], rc = r[de->rc], s = r[de->rs], t = r[de->rt], q = r[de->rq], n = 0;
	const int32_t need = de->cyc + 5 * s_tmax;
	const uint8_t *const pp = lz_rp(c, p);
	uint8_t *const pw = lz_wp(c, p);
	if (!pp || !pw)
		return icount;
	while (rc > 1 && icount >= need) {
		const uint32_t nd = *(const uint32_t *)(pp + (p & 0xffc));
		const uint8_t *const ps = lz_rp(c, s);
		uint8_t *const pd = lz_wp(c, nd);
		if (!ps || !pd)
			break;
		d = nd;
		icount -= (int32_t)tpenalty(c, p, 0);
		rc--;
		if (sz == 1)
			t = (uint32_t)(int32_t)(int8_t)ps[(s & 0xfff) ^ 3];
		else
			t = *(const uint32_t *)(ps + (s & 0xffc));
		icount -= (int32_t)tpenalty(c, s, 0);
		s += sz;
		if (sz == 1)
			pd[(d & 0xfff) ^ 3] = (uint8_t)t;
		else
			*(uint32_t *)(pd + (d & 0xffc)) = t;
		icount -= (int32_t)tpenalty(c, d, 1);
		q = *(const uint32_t *)(pp + (p & 0xffc));
		icount -= (int32_t)tpenalty(c, p, 0);
		q += sz;
		*(uint32_t *)(pw + (p & 0xffc)) = q;
		icount -= (int32_t)tpenalty(c, p, 1);
		icount -= de->cyc;
		n++;
	}
	if (n) {
		r[de->rd] = d;
		r[de->rc] = rc;
		r[de->rs] = s;
		r[de->rt] = t;
		r[de->rq] = q;
		c->sr &= ~SH_T;
		if (s_sj_stat) {
			s_sj_cl2r += n;
			s_sj_cl2c++;
		}
	}
	return icount;
}
static int32_t sj_copyloop2(sh3_t *c, int32_t icount, const sj_cl2_t *de)
{
	if (s_sj_stat)
		s_sj_cl20++;
	if (rbx_prof_pc_on)   // (testing: the sampler's "profpc" counts this as block 3)
		rbx_prof_pc = 3;
	return de->size == 1 ? cl2_run(c, icount, de, 1) : cl2_run(c, icount, de, 4);
}
static void sj_cl2_emit(sh3_t *c, const uint8_t *page, uint32_t pc)
{
	if (!SJ_OPT(OPT_CLOOP2) || c->exact || (pc & 0xfff) > 0xff0 || c->flush_pc - pc <= 14u)
		return;
	uint32_t o[8];
	int h[8];
	for (int i = 0; i < 8; i++) {
		o[i] = sj_op(page, pc + 2 * (uint32_t)i);
		h[i] = decode(o[i]);
		if (op_helper(h[i]))
			return;
	}
	const int sz = h[2] == H_MOVB_P ? 1 : h[2] == H_MOVL_P ? 4 : 0;
	if (!sz || h[0] != H_MOVL_L || h[1] != H_DT || h[3] != (sz == 1 ? H_MOVB_S : H_MOVL_S) || h[4] != H_MOVL_L ||
	    h[5] != H_ADDI || h[6] != H_BFS || h[7] != H_MOVL_S)
		return;
	const int rp = (o[0] >> 4) & 15, rd = (o[0] >> 8) & 15, rc = (o[1] >> 8) & 15, rs = (o[2] >> 4) & 15,
	          rt = (o[2] >> 8) & 15, rq = (o[4] >> 8) & 15;
	if ((int)((o[3] >> 4) & 15) != rt || (int)((o[3] >> 8) & 15) != rd || (int)((o[4] >> 4) & 15) != rp ||
	    (int)((o[5] >> 8) & 15) != rq || (int)(int8_t)(o[5] & 0xff) != sz || (int)((o[7] >> 4) & 15) != rq ||
	    (int)((o[7] >> 8) & 15) != rp || pc + 2 * 6 + 4 + (uint32_t)(int32_t)(int8_t)(o[6] & 0xff) * 2 != pc)
		return;
	const int regs[6] = { rp, rd, rc, rs, rt, rq };
	for (int i = 0; i < 6; i++)
		for (int j = i + 1; j < 6; j++)
			if (regs[i] == regs[j])
				return;
	int cyc = 0;
	for (int i = 0; i < 8; i++)
		cyc += op_cost(h[i]);
	if (cyc > 255)
		return;
	const sj_cl2_t want = { (uint8_t)sz, (uint8_t)rp, (uint8_t)rd, (uint8_t)rc, (uint8_t)rs, (uint8_t)rt, (uint8_t)rq,
	                        (uint8_t)cyc };
	unsigned k = 0;
	while (k < s_sj_ncl2 && memcmp(&s_sj_cl2[k], &want, sizeof(want)))
		k++;
	if (k == s_sj_ncl2) {
		if (k == SJ_CL2_N)
			return;
		s_sj_cl2[s_sj_ncl2++] = want;
	}
	E(0xe3560000u);   // cmp r6, #0
	const unsigned skip = e_bcond(0x1);
	E(0xe1a00004u);   // mov r0, r4
	E(0xe1a01005u);   // mov r1, r5
	e_imm(2, (uint32_t)(uintptr_t)&s_sj_cl2[k]);
	e_call((const void *)sj_copyloop2);
	E(0xe1a05000u);   // mov r5, r0
	e_patch(skip);
}

/* (ADR-264, OPT_LZ) the LZ unpacker of futaribl / mushisam (futaribl 0c06d770: a flag bit a token, a literal byte or
   a 2-byte match of 3-34 bytes; a third of the JIT's time in futaribl's heavy scenes). The block at its token loop's
   head (pend 0 there always: a taken BT/S counted off or a BF/S not taken) calls sj_lz first, which runs whole tokens
   as the interpreter would: the same registers, T, memory, the calibrated model's accesses in order, the clocks the
   update points count off (the ones a not taken branch drops left out). A token only when it cannot end the slice
   (icount above its clocks + its accesses x the dearest miss), its accesses on the block's fast pages (read / write
   entries, below 0xdf000000: no board, no translated code), and not the last one (r8 > 1). The block's code then
   goes on as before */
static const uint16_t s_lz_sig[] = {   // (from the head - 6: cmp/pl r8; bf/s exit; mov #0,r5; the loop ... rts; the literal)
	0x4815, 0x8f28, 0xe500, 0x2558, 0x8f04, 0xe280, 0x6094, 0xe508, 0x660c, 0xe280, 0x2269, 0x602c, 0x2008, 0x8926,
	0x6373, 0x6134, 0x6230, 0x601c, 0x632c, 0x4018, 0x203b, 0xe21f, 0x2209, 0x4009, 0x4001, 0x7203, 0x4009, 0x6343,
	0x2228, 0x8d05, 0x3308, 0x6034, 0x4210, 0x2400, 0x8ffb, 0x7401, 0x7702, 0x366c, 0x78ff, 0x75ff, 0x4815, 0x8dd8,
	0x666c, 0x60a3, 0x6fe3, 0x6ef6, 0x6af6, 0x69f6, 0x000b, 0x68f6, 0, 0, 0, 0x6274, 0x2420, 0xafec, 0x7401 };
static uint64_t s_sj_lzt, s_sj_lzc;   // (RBX_SH3_JITSTAT: tokens, calls)
#define LZ_SX8(v) ((uint32_t)(int32_t)(int8_t)(v))
static int32_t sj_lz(sh3_t *c, int32_t icount)
{
	if (rbx_prof_pc_on)   // (testing: block 1)
		rbx_prof_pc = 1;
	uint32_t *const r = c->r;
	uint32_t r0 = r[0], r1 = r[1], r2 = r[2], r3 = r[3], r4 = r[4], r5 = r[5], r6 = r[6], r7 = r[7], r8 = r[8], r9 = r[9];
	uint32_t n = 0, n7 = ~0u, n4 = ~0u;   // (the pages of r7 and r4 looked up last)
	const uint8_t *c7 = NULL;
	uint8_t *c4 = NULL;
	const int32_t tm = s_tmax;
	// (literals in a row: r7's line and r4's line taken in turn. Read again with only the other's line between, in
	// another set or the same line, a line is in the way used last: no penalty, nothing changes (the copy loop's rule).
	// l7, l4: the lines of the last two accesses when they were r7's then r4's (~0: not known, a reload or a match)
	uint32_t l7 = ~0u, l4 = ~0u;
	while ((int32_t)(r8 - 1) > 0) {
		const int reload = r5 == 0;
		const uint8_t *pf = NULL;
		uint32_t f = r6;
		if (reload) {
			if (!(pf = lz_rp(c, r9)))
				break;
			f = pf[(r9 & 0xfff) ^ 3];
		}
		if ((r7 >> 12) != n7) {
			n7 = r7 >> 12;
			c7 = lz_rp(c, r7);
		}
		if ((r4 >> 12) != n4) {
			n4 = r4 >> 12;
			c4 = lz_wp(c, r4);
		}
		const uint8_t *const ps = c7;
		uint8_t *const pd = c4;
		if (!ps || !pd)
			break;
		if (!(f & 0x80)) {   // (a literal: 22 clocks, 23 with the flag byte read; 2 accesses + the flag's)
			if (icount - (22 + reload) - (2 + reload) * tm < 0)
				break;
			icount -= 22 + reload;
			if (reload) {
				icount -= (int32_t)tpenalty(c, r9, 0);
				r0 = LZ_SX8(f);
				r9++;
				r5 = 8;
				r6 = f;
				l7 = l4 = ~0u;
			}
			const int cach = (r7 >> 29) != 5 && (r7 >> 29) != 7 && (r4 >> 29) != 5 && (r4 >> 29) != 7;
			r2 = LZ_SX8(ps[(r7 & 0xfff) ^ 3]);
			const uint32_t m7 = r7 >> 4;
			if (!cach || m7 != l7 || l4 == ~0u || (((l4 ^ l7) & 511) == 0 && l4 != l7))
				icount -= (int32_t)tpenalty(c, r7, 0);
			r7++;
			pd[(r4 & 0xfff) ^ 3] = (uint8_t)r2;
			const uint32_t m4 = r4 >> 4;
			if (!cach || m4 != l4 || (((m7 ^ l4) & 511) == 0 && m7 != l4))
				icount -= (int32_t)tpenalty(c, r4, 1);
			r4++;
			r0 = 0;
			if (cach) {
				l7 = m7;
				l4 = m4;
			} else
				l7 = l4 = ~0u;
		} else {   // (a match of L bytes: 6 L + 14 clocks, 12 with the flag byte read; 2 + 2 L accesses + the flag's)
			if (((r7 + 1) & 0xfff) == 0 && !lz_rp(c, r7 + 1))
				break;
			const uint8_t *ps1 = ((r7 + 1) & 0xfff) ? ps : lz_rp(c, r7 + 1);
			const uint32_t b0 = ps[(r7 & 0xfff) ^ 3], b1 = ps1[((r7 + 1) & 0xfff) ^ 3];
			const uint32_t x = b0 << 8 | b1, L = (x & 31) + 3, src = r4 - (x >> 5);
			if (icount - (int32_t)(6 * L + 14 - 2 * reload) - (int32_t)(2 + 2 * L + reload) * tm < 0)
				break;
			if (!lz_rp(c, src) || !lz_rp(c, src + L - 1) || !lz_wp(c, r4 + L - 1) || src + L < src || r4 + L < r4)
				break;
			icount -= (int32_t)(6 * L + 14 - 2 * reload);
			if (reload) {
				icount -= (int32_t)tpenalty(c, r9, 0);
				r9++;
				r5 = 8;
				r6 = f;
			}
			r1 = LZ_SX8(b0);
			icount -= (int32_t)tpenalty(c, r7, 0);
			icount -= (int32_t)tpenalty(c, r7 + 1, 0);
			r3 = src;
			// (both cacheable: a line read or written again with only the other's line between in another set, or
			// the same line, is in the way used last, no penalty and no change: tpenalty only at a line's first)
			const int cach = (src >> 29) != 5 && (src >> 29) != 7 && (r4 >> 29) != 5 && (r4 >> 29) != 7;
			uint32_t sl = ~0u, dl = ~0u;
			const uint8_t *q = NULL;
			uint8_t *d = NULL;
			for (uint32_t k = 0; k < L; k++) {
				if (!q || !(r3 & 0xfff))
					q = lz_rp(c, r3);
				r0 = LZ_SX8(q[(r3 & 0xfff) ^ 3]);
				const uint32_t ls = r3 >> 4;
				if (!cach || ls != sl || (((ls ^ dl) & 511) == 0 && ls != dl))
					icount -= (int32_t)tpenalty(c, r3, 0);
				sl = ls;
				r3++;
				if (!d || !(r4 & 0xfff))
					d = lz_wp(c, r4);
				d[(r4 & 0xfff) ^ 3] = (uint8_t)r0;
				const uint32_t ld = r4 >> 4;
				if (!cach || ld != dl || (((ld ^ sl) & 511) == 0 && ld != sl))
					icount -= (int32_t)tpenalty(c, r4, 1);
				dl = ld;
				r4++;
				// (the rest of both lines: in the way used last, both, when the lines are in two sets or one line)
				if (cach && (r3 & 15) && (r4 & 15) && (((sl ^ dl) & 511) || sl == dl)) {
					uint32_t m = 16 - (r3 & 15);
					if (16 - (r4 & 15) < m)
						m = 16 - (r4 & 15);
					if (L - 1 - k < m)
						m = L - 1 - k;
					for (uint32_t j = 0; j < m; j++, r3++, r4++) {
						r0 = q[(r3 & 0xfff) ^ 3];
						d[(r4 & 0xfff) ^ 3] = (uint8_t)r0;
					}
					if (m)
						r0 = LZ_SX8(r0);
					k += m;
				}
			}
			r2 = 0;
			r7 += 2;
			l7 = l4 = ~0u;
		}
		r6 = (r6 + r6) & 0xff;
		r8--;
		r5--;
		n++;
	}
	if (n) {
		r[0] = r0; r[1] = r1; r[2] = r2; r[3] = r3; r[4] = r4; r[5] = r5; r[6] = r6; r[7] = r7; r[8] = r8; r[9] = r9;
		c->sr |= SH_T;
		if (s_sj_stat) {
			s_sj_lzt += n;
			s_sj_lzc++;
		}
	}
	return icount;
}
#undef LZ_SX8
// the block at pc is that loop's head: the sj_lz call made (r4 c, r5 icount, r6 the pend from before)
static void sj_lz_emit(sh3_t *c, const uint8_t *page, uint32_t pc)
{
	const unsigned nw = sizeof(s_lz_sig) / sizeof(s_lz_sig[0]);
	if (!SJ_OPT(OPT_LZ) || c->exact || (pc & 0xfff) < 6 || (pc & 0xfff) - 6 + 2 * nw > 0x1000)
		return;
	for (unsigned k = 0; k < nw; k++)
		if (s_lz_sig[k] && sj_op(page, pc - 6 + 2 * k) != s_lz_sig[k])
			return;
	E(0xe3560000u);   // cmp r6, #0
	const unsigned skip = e_bcond(0x1);
	E(0xe1a00004u);   // mov r0, r4
	E(0xe1a01005u);   // mov r1, r5
	e_call((const void *)sj_lz);
	E(0xe1a05000u);   // mov r5, r0
	e_patch(skip);
}

/* (ADR-389, OPT2_UNP) ddpdfk's other LZ unpacker (0c1f66e0: a token a call, a flag bit, a literal byte or a 2-byte
   match of 3-34 bytes; its pointers, flag byte and counters are variables in memory) and its caller's token loop
     L: JSR @R12 ; NOP ; TST R0,R0 ; BT <out> ; MOV.L @(4,R9),R7 ; ADD #1,R8 ; CMP/HS R7,R8 ; BF L
   (9 of every 30 frames in play, 2,500 tokens a frame: over half the guest instructions of those frames). The block
   at L calls sj_unp first, which runs whole rounds (the call, its token, the loop's test) as the interpreter would:
   the same registers, T, PR, memory, the calibrated model's accesses in order, the clocks the update points count off
   (the ones a not taken branch drops left out). Only rounds that go on at L (the unpacker returns 1, the count below
   the budget), that cannot end the slice (icount above their clocks + their accesses x the dearest miss), whose
   accesses are on plain RAM pages (rd / wr entries below 0xdf000000: no board, no translated code, no idle recording)
   and whose data (the streams, the output) is away from the variables, the stack word, the budget and the code. Then
   the block's code does the rest as before (the last round, a slice end, a slow page).
   The round's accesses to the variables, the literals, the stack word and the budget ("control" lines) leave the tag
   array as it is while each of their lines is its set's way used last: from the round's start (all of them seen to be)
   to its first data access that is not its set's way used last in a set with a control line, only the data accesses
   are looked up (tpenalty would return 0 and change nothing for the others); after it, every access. */
#define OPT2_UNP 4096u
static const uint16_t s_unp_lsig[8] = { 0x4c0b, 0x0009, 0x2008, 0x8905, 0x5791, 0x7801, 0x3872, 0x8bf7 };
static const struct { uint16_t at, n; uint16_t op[68]; } s_unp_fsig[3] = {
	{ 0x00, 68, { 0x2fe6, 0xd72d, 0x6072, 0x2008, 0x8f52, 0x6ef3, 0xd02b, 0xe208, 0x6302, 0xd52b, 0x6434, 0x2722, 0x2540,
	              0x2032, 0x6650, 0x4611, 0x8936, 0xd028, 0x6402, 0x6644, 0x6340, 0x626c, 0x673c, 0x4218, 0x227b, 0xe71f,
	              0x2729, 0xd124, 0x4209, 0x4201, 0x6312, 0x7703, 0x4209, 0x2778, 0x8d0a, 0x3328, 0x6613, 0x0009, 0x6462,
	              0x4710, 0x6034, 0x2400, 0x6262, 0x7201, 0x8ff8, 0x2622, 0xd719, 0x6372, 0x7302, 0x2732, 0xd119, 0x6450,
	              0xd013, 0x344c, 0x6612, 0x6302, 0x76ff, 0x2540, 0x2668, 0x73ff, 0x2032, 0x0529, 0x2558, 0x2162, 0x0029,
	              0x6fe3, 0x000b, 0x6ef6 } },
	{ 0x90, 13, { 0xd60c, 0xd40d, 0x6262, 0x6342, 0x6720, 0x2370, 0x6042, 0x6262, 0x7001, 0x7201, 0x2402, 0xafdd, 0x2622 } },
	{ 0xb0, 3, { 0xd503, 0xafb4, 0x6650 } },
};
// the MOV.L @(disp,PC) of the unpacker: offset, disp (S: the flag bits left, FP: the flag stream, F: the flag byte,
// DP: the data stream, DST: the output, C: the tokens left)
enum { UL_S, UL_FP, UL_F1, UL_F2, UL_DP1, UL_DST1, UL_DP2, UL_C, UL_S2, UL_DP3, UL_DST2, UL_N };
static const uint8_t s_unp_lit[UL_N][2] = { { 0x02, 0x2d }, { 0x0c, 0x2b }, { 0x12, 0x2b }, { 0xb0, 0x03 }, { 0x22, 0x28 },
                                            { 0x36, 0x24 }, { 0x5c, 0x19 }, { 0x64, 0x19 }, { 0x68, 0x13 }, { 0x90, 0x0c },
                                            { 0x92, 0x0d } };
#define UNP_CODE 0xcc   // (the code and its literals from F)
static uint64_t s_sj_unpt, s_sj_unpc, s_sj_unpf;   // (RBX_SH3_JITSTAT: rounds, calls, rounds with the control lines left out)
static int s_sj_unpfull;   // (RBX_SH3_UNPFULL=1: every access looked up, testing)
#define UNP_SX8(v) ((uint32_t)(int32_t)(int8_t)(v))
static inline int unp_rok(const sh3_t *c, uint32_t a, uint32_t n)
{
	const uint32_t e = a + n - 1;
	return e >= a && e <= 0xdf000000u && c->rd[PAGE(a & SH34_AM)] && c->rd[PAGE(e & SH34_AM)];
}
static inline uint32_t unp_r32(const sh3_t *c, uint32_t a) { return *(const uint32_t *)(c->rd[PAGE(a & SH34_AM)] + (a & 0xffc)); }
static inline uint32_t unp_r8(const sh3_t *c, uint32_t a) { return c->rd[PAGE(a & SH34_AM)][(a & 0xfff) ^ 3]; }
static inline void unp_w8(sh3_t *c, uint32_t a, uint32_t v) { c->wr[PAGE(a & SH34_AM)][(a & 0xfff) ^ 3] = (uint8_t)v; }
// the unpacker's code at F (its page's read entry), as the signature; the bytes of the last code found kept to
// see it again with a memcmp (any game, any address: the bytes are compared)
static uint32_t s_unp_lastf = 1;
static uint8_t s_unp_img[UNP_CODE + 4];
static int unp_code(const sh3_t *c, uint32_t F)
{
	if ((F & 1) || (F & 0xfff) > 0x1000 - UNP_CODE - 4 || !unp_rok(c, F, UNP_CODE))
		return 0;
	const uint8_t *const page = c->rd[PAGE(F & SH34_AM)];
	if (F == s_unp_lastf && !memcmp(page + (F & 0xffc), s_unp_img, sizeof s_unp_img))
		return 1;
	for (int s = 0; s < 3; s++)
		for (unsigned k = 0; k < s_unp_fsig[s].n; k++)
			if (sj_op(page, F + s_unp_fsig[s].at + 2 * k) != s_unp_fsig[s].op[k])
				return 0;
	memcpy(s_unp_img, page + (F & 0xffc), sizeof s_unp_img);
	s_unp_lastf = F;
	return 1;
}
// physical byte ranges [lo, lo + n) that must not overlap
typedef struct { uint32_t lo, n; } unp_rng_t;
static inline int unp_over(uint32_t a, uint32_t n, const unp_rng_t *g, int ng)
{
	const uint32_t p = a & SH34_AM;
	if (p + n > SH34_AM + 1u)
		return 1;
	for (int k = 0; k < ng; k++)
		if (p < g[k].lo + g[k].n && g[k].lo < p + n)
			return 1;
	return 0;
}
// (a look-up that missed the way used last: tpenalty out of line, the check before it inline)
static __attribute__((noinline)) uint32_t unp_tp(sh3_t *c, uint32_t a, int w) { return tpenalty(c, a, w); }
// a stream's window: the addresses [lo, hi) around its last one, in one page, on a plain RAM page (read entry; and
// write entry for the output) and away from the ranges g
typedef struct { uint32_t lo, hi; } unp_win_t;
#define UNP_IN(w, a, n) ((a) >= (w).lo && (a) + (n) <= (w).hi)
static int unp_wfill(const sh3_t *c, unp_win_t *w, uint32_t a, int wr, const unp_rng_t *g, int ng)
{
	w->lo = 1;
	w->hi = 0;
	if (a > 0xdf000000u || !c->rd[PAGE(a & SH34_AM)] || (wr && !c->wr[PAGE(a & SH34_AM)]))
		return 0;
	const uint32_t p = a & SH34_AM;
	uint32_t lo = p & ~0xfffu, hi = lo + 0x1000;
	for (int k = 0; k < ng; k++) {
		const uint32_t e = g[k].lo + g[k].n;
		if (e <= p) {
			if (e > lo)
				lo = e;
		} else if (g[k].lo > p) {
			if (g[k].lo < hi)
				hi = g[k].lo;
		} else
			return 0;
	}
	w->lo = a - (p - lo);
	w->hi = a + (hi - p);
	if (w->hi > 0xdf000001u)
		w->hi = 0xdf000001u;
	return 1;
}
static int32_t sj_unp(sh3_t *c, int32_t icount, uint32_t head)
{
	uint32_t *const r = c->r;
	const uint32_t F = r[12];
	const int32_t tm = s_tmax;
	if (s_sj_stat)
		s_sj_unp0++;
	if (icount < 56 + 30 * tm || c->exact || c->test_irq || c->delay || c->trace || c->flush_pc - F < UNP_CODE ||
	    c->flush_pc - head < 16u)
		return icount;
	const uint32_t sp = r[15] - 4, vB = r[9] + 4;
	if ((vB & 3) || !unp_rok(c, vB, 4) || r[8] + 1 >= unp_r32(c, vB) || !unp_code(c, F))   // (a round at least)
		return icount;
	if (rbx_prof_pc_on)   // (testing: block 4)
		rbx_prof_pc = 4;
	uint32_t la[UL_N], lv[UL_N];
	for (int k = 0; k < UL_N; k++) {
		la[k] = ((F + s_unp_lit[k][0] + 4) & ~3u) + 4u * s_unp_lit[k][1];
		if (!unp_rok(c, la[k], 4))
			return icount;
		lv[k] = unp_r32(c, la[k]);
	}
	const uint32_t vS = lv[UL_S], vFP = lv[UL_FP], vF = lv[UL_F1], vDP = lv[UL_DP1], vDST = lv[UL_DST1], vC = lv[UL_C];
	if (lv[UL_S2] != vS || lv[UL_F2] != vF || lv[UL_DP2] != vDP || lv[UL_DP3] != vDP || lv[UL_DST2] != vDST ||
	    ((vS | vFP | vDP | vDST | vC | sp | vB) & 3))
		return icount;
	// the variables and the stack word on RAM pages whose read and write entries are one memory (the interpreter
	// reads through one and writes through the other)
	const uint32_t vw[7] = { vS, vFP, vF, vDP, vDST, vC, sp };
	for (int k = 0; k < 7; k++)
		if (!unp_rok(c, vw[k], 4 - 3 * (k == 2)) || c->wr[PAGE(vw[k] & SH34_AM)] != c->rd[PAGE(vw[k] & SH34_AM)])
			return icount;
	// the control words, each away from the others
	const unp_rng_t g0[10] = { { vS & SH34_AM, 4 }, { vFP & SH34_AM, 4 }, { vF & SH34_AM, 1 }, { vDP & SH34_AM, 4 },
	                           { vDST & SH34_AM, 4 }, { vC & SH34_AM, 4 }, { sp & SH34_AM, 4 }, { vB & SH34_AM, 4 },
	                           { F & SH34_AM, UNP_CODE }, { head & SH34_AM, 16 } };
	for (int k = 1; k < 10; k++)
		if (unp_over(g0[k].lo, g0[k].n, g0, k))
			return icount;
	// the data away from all of them (the variables as one range)
	uint32_t vlo = ~0u, vhi = 0;
	for (int k = 0; k < 6; k++) {
		if (g0[k].lo < vlo)
			vlo = g0[k].lo;
		if (g0[k].lo + g0[k].n > vhi)
			vhi = g0[k].lo + g0[k].n;
	}
	const unp_rng_t g[5] = { { vlo, vhi - vlo }, g0[6], g0[7], g0[8], g0[9] };
	unp_win_t wP = { 1, 0 }, wD = { 1, 0 }, wC = { 1, 0 }, wO = { 1, 0 };   // (the streams' windows, empty)
	// the control lines (fast rounds: none if one is not cacheable or two are in one set) and their sets
	uint32_t cl[UL_N + 8], cset[16] = { 0 };
	int ncl = 0, fastok = !s_sj_unpfull;
	{
		const uint32_t ca[UL_N + 8] = { sp, vS, vFP, vF, vDP, vDST, vC, vB, la[0], la[1], la[2], la[3], la[4], la[5], la[6],
		                                la[7], la[8], la[9], la[10] };
		for (int k = 0; k < UL_N + 8; k++) {
			const uint32_t ln = ca[k] >> 4;
			int dup = 0;
			if ((cset[(ln & 511) >> 5] >> (ln & 31)) & 1) {   // (its set has one: that line or another)
				for (int j = 0; j < ncl; j++)
					if (cl[j] == ln)
						dup = 1;
				if (!dup)
					fastok = 0;
			}
			if (!dup) {
				cl[ncl++] = ln;
				cset[(ln & 511) >> 5] |= 1u << (ln & 31);
			}
			if (!sj_cacheable(ca[k]))
				fastok = 0;
		}
	}
	const struct sh3_cset *const tag = c->cs;   // (ADR-405)
	uint32_t *const pS = (uint32_t *)(c->wr[PAGE(vS & SH34_AM)] + (vS & 0xffc));
	uint32_t *const pFP = (uint32_t *)(c->wr[PAGE(vFP & SH34_AM)] + (vFP & 0xffc));
	uint8_t *const pF = c->wr[PAGE(vF & SH34_AM)] + ((vF & 0xfff) ^ 3);
	uint32_t *const pDP = (uint32_t *)(c->wr[PAGE(vDP & SH34_AM)] + (vDP & 0xffc));
	uint32_t *const pDST = (uint32_t *)(c->wr[PAGE(vDST & SH34_AM)] + (vDST & 0xffc));
	uint32_t *const pC = (uint32_t *)(c->wr[PAGE(vC & SH34_AM)] + (vC & 0xffc));
	uint32_t *const pSP = (uint32_t *)(c->wr[PAGE(sp & SH34_AM)] + (sp & 0xffc));
	const uint32_t *const pB = (const uint32_t *)(c->rd[PAGE(vB & SH34_AM)] + (vB & 0xffc));
	uint32_t r14 = r[14], r8 = r[8], R2 = 0, R3 = 0, R4 = 0, R6 = 0, R7 = 0, n = 0, nf = 0;
	int mru = 0;   // (the control lines known to be their sets' ways used last: after a fast round)
	// a look-up (data: one that is not its set's way used last while every control line is (a fast round) is another
	// line of a control line's set if that set has one: the control accesses after it are looked up)
#define UNP_P(a, w) do { const uint32_t a_ = (a), l_ = a_ >> 4; \
	if (tag[l_ & 511].t[0] != l_) icount -= (int32_t)unp_tp(c, a_, (w)); } while (0)
#define UNP_PD(a, w) do { const uint32_t a_ = (a), l_ = a_ >> 4; \
	if (tag[l_ & 511].t[0] != l_) { full |= (int)((cset[(l_ & 511) >> 5] >> (l_ & 31)) & 1); \
		icount -= (int32_t)unp_tp(c, a_, (w)); } } while (0)
#define UNP_PC(a, w) do { if (full) UNP_P(a, w); } while (0)
	for (;;) {
		// the round looked at first (no change): its path, its data, the loop's test
		const uint32_t S = *pS;
		const int reload = S == 0;
		uint32_t p = 0, fb;
		if (reload) {
			p = *pFP;
			if (!UNP_IN(wP, p, 1) && !unp_wfill(c, &wP, p, 0, g, 5))
				break;
			fb = UNP_SX8(unp_r8(c, p));
		} else
			fb = UNP_SX8(*pF);
		const int lit = (int32_t)fb >= 0;
		const uint32_t ds = *pDP, dd = *pDST;
		uint32_t L = 1, cs = ds;   // (cs: the bytes copied from; a literal: its byte)
		if (!UNP_IN(wD, ds, 2u - lit) && !(unp_wfill(c, &wD, ds, 0, g, 5) && UNP_IN(wD, ds, 2u - lit)))
			break;
		if (!lit) {
			const uint32_t x = unp_r8(c, ds) << 8 | unp_r8(c, ds + 1);
			L = (x & 31) + 3;
			cs = dd - (x >> 5);
			if (!UNP_IN(wC, cs, L) && !(unp_wfill(c, &wC, cs, 0, g, 5) && UNP_IN(wC, cs, L)))
				break;
		}
		if (!UNP_IN(wO, dd, L) && !(unp_wfill(c, &wO, dd, 1, g, 5) && UNP_IN(wO, dd, L)))
			break;
		const uint32_t cnt = *pC;
		if (cnt == 1 || r8 + 1 >= *pB)   // (the unpacker returns 0 / the budget reached: the block's code)
			break;
		// the clocks: JSR, NOP 2; 66e0-66e4 3; the flag byte 8 (in F) / 10 (read); a literal 18 / a match 18 + 9 L;
		// the tail and RTS 19; the loop's test 6 (TST, BT not taken dropped)
		const int32_t clocks = 2 + 3 + (reload ? 10 : 8) + 18 + 9 * (int32_t)(lit ? 0 : L) + 19 + 6;
		if (icount - clocks - (int32_t)(30 + 5 * L) * tm < 0)
			break;
		// the control lines left out while each is its set's way used last
		int full = !fastok;
		if (!full && !mru)
			for (int j = 0; j < ncl; j++)
				if (tag[cl[j] & 511].t[0] != cl[j]) {
					full = 1;
					break;
				}
		// the round, its accesses in order (JSR @R12 ; NOP)
		*pSP = r14;                  // MOV.L R14,@-R15
		UNP_PC(sp, 1);
		UNP_PC(la[UL_S], 0);         // MOV.L @(disp,PC),R7
		UNP_PC(vS, 0);               // MOV.L @R7,R0 ; TST R0,R0 ; BF/S
		if (!reload) {
			UNP_PC(la[UL_F2], 0);    // (MOV R15,R14) MOV.L @(disp,PC),R5 ; BRA
			UNP_PC(vF, 0);           // MOV.B @R5,R6
		} else {
			UNP_PC(la[UL_FP], 0);    // MOV R15,R14 ; MOV.L @(disp,PC),R0
			UNP_PC(vFP, 0);          // MOV #8,R2 ; MOV.L @R0,R3
			UNP_PC(la[UL_F1], 0);    // MOV.L @(disp,PC),R5
			UNP_PD(p, 0);            // MOV.B @R3+,R4
			*pS = 8;                 // MOV.L R2,@R7
			UNP_PC(vS, 1);
			*pF = (uint8_t)fb;       // MOV.B R4,@R5
			UNP_PC(vF, 1);
			*pFP = p + 1;            // MOV.L R3,@R0
			UNP_PC(vFP, 1);
			UNP_PC(vF, 0);           // MOV.B @R5,R6
		}
		if (lit) {   // CMP/PZ R6 ; BT
			UNP_PC(la[UL_DP3], 0);   // MOV.L @(disp,PC),R6
			UNP_PC(la[UL_DST2], 0);  // MOV.L @(disp,PC),R4
			UNP_PC(vDP, 0);          // MOV.L @R6,R2
			UNP_PC(vDST, 0);         // MOV.L @R4,R3
			const uint32_t b = unp_r8(c, ds);
			UNP_PD(ds, 0);           // MOV.B @R2,R7
			unp_w8(c, dd, b);        // MOV.B R7,@R3
			UNP_PD(dd, 1);
			UNP_PC(vDST, 0);         // MOV.L @R4,R0
			UNP_PC(vDP, 0);          // MOV.L @R6,R2 ; ADD #1,R0 ; ADD #1,R2
			*pDST = dd + 1;          // MOV.L R0,@R4
			UNP_PC(vDST, 1);
			*pDP = ds + 1;           // BRA ; MOV.L R2,@R6
			UNP_PC(vDP, 1);
			R2 = ds + 1;
		} else {
			UNP_PC(la[UL_DP1], 0);   // MOV.L @(disp,PC),R0
			UNP_PC(vDP, 0);          // MOV.L @R0,R4
			UNP_PD(ds, 0);           // MOV.B @R4+,R6
			UNP_PD(ds + 1, 0);       // MOV.B @R4,R3 ; EXTU.B ; EXTU.B ; SHLL8 ; OR ; MOV #31,R7 ; AND
			UNP_PC(la[UL_DST1], 0);  // MOV.L @(disp,PC),R1 ; SHLR2 ; SHLR
			UNP_PC(vDST, 0);         // MOV.L @R1,R3 ; ADD #3,R7 ; SHLR2 ; TST ; BT/S (not taken) ; SUB ; MOV ; NOP
			// (both ranges in one page each: their windows)
			const uint8_t *const ps = c->rd[PAGE(cs & SH34_AM)];
			uint8_t *const pd = c->wr[PAGE(dd & SH34_AM)];
			uint32_t s = cs, d = dd;
			for (uint32_t k = 0; k < L; k++, s++, d++) {
				UNP_PC(vDST, 0);                               // MOV.L @R6,R4 ; DT R7
				pd[(d & 0xfff) ^ 3] = ps[(s & 0xfff) ^ 3];
				UNP_PD(s, 0);                                  // MOV.B @R3+,R0
				UNP_PD(d, 1);                                  // MOV.B R0,@R4
				if (full) {
					UNP_P(vDST, 0);                            // MOV.L @R6,R2 ; ADD #1,R2 ; BF/S
					*pDST = d + 1;                             // MOV.L R2,@R6
					UNP_P(vDST, 1);
				}
			}
			*pDST = d;
			UNP_PC(la[UL_DP2], 0);   // MOV.L @(disp,PC),R7
			UNP_PC(vDP, 0);          // MOV.L @R7,R3 ; ADD #2,R3
			*pDP = ds + 2;           // MOV.L R3,@R7
			UNP_PC(vDP, 1);
			R2 = dd + L;
		}
		UNP_PC(la[UL_C], 0);         // MOV.L @(disp,PC),R1
		const uint32_t f2 = UNP_SX8(*pF);
		UNP_PC(vF, 0);               // MOV.B @R5,R4
		UNP_PC(la[UL_S2], 0);        // MOV.L @(disp,PC),R0 ; ADD R4,R4
		R4 = f2 + f2;
		UNP_PC(vC, 0);               // MOV.L @R1,R6
		R3 = *pS - 1;
		UNP_PC(vS, 0);               // MOV.L @R0,R3 ; ADD #-1,R6
		R6 = cnt - 1;
		*pF = (uint8_t)R4;           // MOV.B R4,@R5 ; TST R6,R6 ; ADD #-1,R3
		UNP_PC(vF, 1);
		*pS = R3;                    // MOV.L R3,@R0 ; MOVT R5 ; TST R5,R5
		UNP_PC(vS, 1);
		*pC = R6;                    // MOV.L R6,@R1 ; MOVT R0 ; MOV R14,R15 ; RTS
		UNP_PC(vC, 1);
		r14 = *pSP;                  // MOV.L @R15+,R14
		UNP_PC(sp, 0);
		R7 = *pB;                    // TST R0,R0 ; BT ; MOV.L @(4,R9),R7
		UNP_PC(vB, 0);
		r8++;                        // ADD #1,R8 ; CMP/HS R7,R8 ; BF
		icount -= clocks;
		n++;
		nf += (uint32_t)!full;
		mru = !full;
	}
#undef UNP_P
#undef UNP_PD
#undef UNP_PC
	if (n) {
		r[0] = 1;
		r[1] = vC;
		r[2] = R2;
		r[3] = R3;
		r[4] = R4;
		r[5] = 0;
		r[6] = R6;
		r[7] = R7;
		r[8] = r8;
		r[14] = r14;
		c->pr = head + 4;
		c->sr &= ~SH_T;
		if (s_sj_stat) {
			s_sj_unpt += n;
			s_sj_unpf += nf;
			s_sj_unpc++;
		}
	}
	return icount;
}
#undef UNP_SX8
// the block at pc is that loop's head: the sj_unp call made (r4 c, r5 icount, r6 the pend from before)
static void sj_unp_emit(sh3_t *c, const uint8_t *page, uint32_t pc)
{
	if (!SJ_OPT2(OPT2_UNP) || c->exact || (pc & 0xfff) > 0x1000 - 16 || c->flush_pc - pc < 16u)
		return;
	for (unsigned k = 0; k < 8; k++)
		if (sj_op(page, pc + 2 * k) != s_unp_lsig[k])
			return;
	E(0xe3560000u);   // cmp r6, #0
	const unsigned skip = e_bcond(0x1);
	E(0xe1a00004u);   // mov r0, r4
	E(0xe1a01005u);   // mov r1, r5
	e_imm(2, pc);
	e_call((const void *)sj_unp);
	E(0xe1a05000u);   // mov r5, r0
	e_patch(skip);
}

/* (ADR-397, OPT2_SPR) ddpdfk's sprite record maker (0c1de4c4, called by its draw-sprite functions 0c1e44b0 and
   0c1e45c0: ~500 calls in a frame of its heavy scenes, ~1,000 host instructions each in the blocks): a 68-byte record
   taken from a pool, filled from the caller's parameter block and two clip tests, and linked onto one of 512 lists
   through a node from a second pool. The block at its entry calls sj_spr first, which runs the whole call up to and
   with its RTS as the interpreter would: the same registers, T, memory, the calibrated model's accesses (the literal
   loads too), the clocks (a transfer 2, anything else 1; counted off after a memory instruction and a transfer taken,
   dropped by a conditional branch not taken), then leaves for PR. Only the common path (a record and a node free, the
   count of that kind not 0), when no update point can end the slice (icount above all the clocks + the accesses x the
   dearest miss), with no interrupt to test, every access on a plain RAM page (rd / wr entries below 0xdf000000, one
   memory for both where it writes; a page with translated code only away from its granules) and the addresses the
   call computes from memory (the list index, the node pool, the list's last node) away from what it writes before
   reading them. Else the block's code as before.
   The fast way (most calls): when no two lines the call touches share a set, the model's work is each line's first
   access (the others hit the way used last and change nothing), so the lines' penalties are taken first and the call
   runs without the model (RBX_SH3_SPRFULL=1: each access through it, testing).
   Off by default (RBX_SH3_JITOPT2=0xfffffeff turns it on): measured in qemu it costs about what the blocks it
   replaces do (sj_spr + spr_host ~1,100 host instructions a call), no gain */
#define OPT2_SPR 8192u
#define SPR_CODE 0x130   // (the code and its literals from F)
static const struct { uint16_t at, n; uint16_t op[92]; } s_spr_sig[4] = {
	{ 0x00, 11, { 0xd205, 0x344c, 0x5122, 0xd605, 0x5321, 0xd005, 0x3310, 0x8f09, 0x364c, 0x000b, 0x0009 } },
	{ 0x24, 7, { 0x6061, 0x2008, 0x8f06, 0x70ff, 0xd001, 0x000b, 0x0009 } },
	{ 0x38, 91, { 0x6753, 0x2fa6, 0x2fb6, 0x2fc6, 0x5c70, 0x5671, 0x4c28, 0xdb2a, 0x11c1, 0x1162, 0x11c3, 0x1164, 0x11bc,
	              0xd628, 0xdb28, 0x360c, 0xdc27, 0x6c65, 0xd027, 0x6b61, 0xd325, 0xd627, 0x5a73, 0x5575, 0x3acc, 0x1159,
	              0x11a7, 0x2a09, 0x2aa8, 0x8d06, 0x6ca3, 0x3c5c, 0xd522, 0x3c56, 0x8f01, 0x0009, 0x236b, 0xd520, 0x35a8,
	              0x1155, 0x5a74, 0x5576, 0x3abc, 0x115a, 0x11a8, 0x2a09, 0x2aa8, 0x8d06, 0x6ca3, 0x3c5c, 0xd519, 0x3c56,
	              0x8f01, 0x4600, 0x236b, 0xd517, 0x113b, 0x35a8, 0xd016, 0x1156, 0x1100, 0x6513, 0x5672, 0xd415, 0xd00f,
	              0x110e, 0xd014, 0x2609, 0x4608, 0x366c, 0xd713, 0x376c, 0xd613, 0xdc14, 0x5061, 0x30c0, 0x8d27, 0x6362,
	              0x330c, 0x5c71, 0x7010, 0x1352, 0x1601, 0x1731, 0x153e, 0x2cc8, 0x8f1c, 0x1341, 0x2732, 0xa01a, 0x0009 } },
	{ 0x120, 8, { 0x1c30, 0x6013, 0x6cf6, 0x7144, 0x6bf6, 0x1212, 0x000b, 0x6af6 } },
};
static uint64_t s_sj_sprn, s_sj_spr0;   // (RBX_SH3_JITSTAT: calls run, calls)
static uint32_t s_sj_sprdone;           // (the last sj_spr ran the call: the block leaves for c->pc)
static uint32_t s_spr_lastf = 1;
static uint8_t s_spr_img[SPR_CODE];
static uint16_t s_spr_lo[SPR_CODE / 2];   // (each MOV.L @(disp,PC)'s literal, from F)
#define SPR_MAXL 40
static uint32_t s_spr_ll[24], s_spr_nll;   // (the literals' lines, spr_code)
static uint32_t s_spr_st[512], s_spr_gen;  // (spr_add: the sets taken in this call)
static int s_spr_full;                     // (RBX_SH3_SPRFULL=1: every access through the model, testing)
static uint64_t s_sj_sprf;                 // (RBX_SH3_JITSTAT: calls the fast way)
static int spr_code(const sh3_t *c, uint32_t F)
{
	if ((F & 3) || (F & 0xfff) > 0x1000 - SPR_CODE || !unp_rok(c, F, SPR_CODE))
		return 0;
	const uint8_t *const page = c->rd[PAGE(F & SH34_AM)];
	if (F == s_spr_lastf && !memcmp(page + (F & 0xffc), s_spr_img, SPR_CODE))
		return 1;
	for (int s = 0; s < 4; s++)
		for (unsigned k = 0; k < s_spr_sig[s].n; k++)
			if (sj_op(page, F + s_spr_sig[s].at + 2 * k) != s_spr_sig[s].op[k])
				return 0;
	for (int s = 0; s < 4; s++)   // (the clocks sj_spr counts: a transfer 2, anything else 1; the literals in the code)
		for (unsigned k = 0; k < s_spr_sig[s].n; k++) {
			const uint32_t o = s_spr_sig[s].at + 2 * k, op = s_spr_sig[s].op[k];
			const int h = decode(op), br = (op & 0xfd00) == 0x8d00 || (op & 0xf000) == 0xa000 || op == 0x000b;
			if (op_cost(h) != 1 + br)
				return 0;
			if ((op & 0xf000) == 0xd000) {
				const uint32_t lo = ((o + 4) & ~3u) + 4 * (op & 0xff);
				if (lo + 4 > SPR_CODE)
					return 0;
				s_spr_lo[o / 2] = (uint16_t)lo;
			}
		}
	// the lines of the literals loaded on every path; those of the two loaded on some (0x78, 0x9c) among them, else
	// no fast way (s_spr_nll 0)
	static const uint8_t lits[] = { 0x00, 0x06, 0x0a, 0x46, 0x52, 0x54, 0x58, 0x5c, 0x60, 0x62, 0x82, 0xa6, 0xac, 0xb6,
	                                0xb8, 0xbc, 0xc4, 0xc8, 0xca };
	s_spr_nll = 0;
	for (unsigned k = 0; k < sizeof lits; k++) {
		const uint32_t ln = (F + s_spr_lo[lits[k] / 2]) >> 4;
		unsigned j = 0;
		while (j < s_spr_nll && s_spr_ll[j] != ln)
			j++;
		if (j == s_spr_nll)
			s_spr_ll[s_spr_nll++] = ln;
	}
	for (unsigned k = 0; k < 2; k++) {
		const uint32_t ln = (F + s_spr_lo[(k ? 0x9c : 0x78) / 2]) >> 4;
		unsigned j = 0;
		while (j < s_spr_nll && s_spr_ll[j] != ln)
			j++;
		if (j == s_spr_nll)
			s_spr_nll = 0;
	}
	memcpy(s_spr_img, page + (F & 0xffc), SPR_CODE);
	s_spr_lastf = F;
	return 1;
}
// (the fast way) the lines of [a, a + n) to the list (w: its first access a write), each in a set no other line of the
// list is in: else 0
static int spr_add(uint32_t *ln, uint8_t *lw, unsigned *nl, uint32_t a, uint32_t n, int w)
{
	if ((a >> 29) == 5 || (a >> 29) == 7)
		return 0;
	for (uint32_t l = a >> 4; l <= (a + n - 1) >> 4; l++) {
		uint32_t *const s = &s_spr_st[l & 511];
		if (*s == s_spr_gen) {   // (the line of a range before: its first access the one before, as the ranges come in
			                     // the order of their first accesses; but a literal's line read later as well)
			unsigned j = 0;
			while (j < *nl && ln[j] != l)
				j++;
			if (j == *nl || (lw[j] != w && j < s_spr_nll))
				return 0;
			continue;
		}
		if (*nl >= SPR_MAXL)
			return 0;
		*s = s_spr_gen;
		ln[*nl] = l;
		lw[(*nl)++] = (uint8_t)w;
	}
	return 1;
}
// a range [a, a + n) on one plain RAM page (wr: written too, through the same memory): its host address, else 0
static inline uintptr_t spr_host(const sh3_t *c, uint32_t a, uint32_t n, int wr)
{
	if (a > 0xdf000000u || ((a & 0xfff) + n) > 0x1000)
		return 0;
	const uint32_t pg = PAGE(a & SH34_AM);
	const uint8_t *const p = c->rd[pg];
	if (!p)
		return 0;
	if (wr && c->wr[pg] != p) {   // (a page with translated code: its write entry hooked, sj_write; no granule of it)
		const unsigned slot = s_sj_pslot[pg];
		if (c->wr[pg] || !slot || s_sj_host[slot - 1] != p)
			return 0;
		for (uint32_t g = (a & 0xfff) >> 2; g <= ((a & 0xfff) + n - 1) >> 2; g++)
			if ((s_sj_bits[slot - 1][g >> 3] >> (g & 7)) & 1)
				return 0;
	}
	return (uintptr_t)p + (a & 0xfff);
}
static inline int spr_apart(uintptr_t a, uint32_t n, uintptr_t b, uint32_t m) { return a + n <= b || b + m <= a; }
// the call (sj_spr's checks passed). full: each access through the calibrated model; else the model's work done
// before (spr_fast: the lines each touched once, the others hits that change nothing)
SH3_INLINE int32_t spr_run(sh3_t *c, int32_t icount, uint32_t F, const int full, uintptr_t hcode, uint32_t pool,
                           uintptr_t hpool, uint32_t cnta, uintptr_t hcnt, uint32_t prm, uintptr_t hprm, uint32_t sp,
                           uintptr_t hst, uint32_t rec, uintptr_t hrec, uint32_t tab, uintptr_t htab, uint32_t hdr,
                           uintptr_t hhdr, uint32_t slot, uintptr_t hslot, uint32_t node, uintptr_t hnode, uint32_t tail,
                           uintptr_t htail)
{
	uint32_t *const r = c->r;
#define SPR_L(o) (*(const uint32_t *)(hcode + s_spr_lo[(o) / 2]))
#define SPR_LA(o) (F + s_spr_lo[(o) / 2])
	// the call, its accesses in order (host words: hb + the guest address - gb, one page checked above). The clocks:
	// each instruction 1 but the transfers (BF/S, BT/S, BRA, RTS: 2); the gathered ones counted off after a memory
	// instruction and a transfer taken (with its slot), dropped by a conditional branch not taken
	uint32_t pend = 0, R0, R1, R2, R3, R4, R5, R6, R7, R10, R11, R12, R15 = sp, T;
	const uint32_t sg = sp - 12, ng = node + 4;
#define SPR_A() (pend += 1)
#define SPR_M() do { icount -= (int32_t)pend + 1; pend = 0; } while (0)
#define SPR_TK() do { icount -= (int32_t)pend + 3; pend = 0; } while (0)
#define SPR_NT() (pend = 0)
#define SPR_P(a, w) do { const uint32_t ln_ = (a) >> 4; \
		if (full && c->cs[ln_ & 511].t[0] != ln_) icount -= (int32_t)tpenalty(c, (a), (w)); } while (0)
#define SPR_HW(hb, gb, a) ((uint32_t *)((hb) + (uint32_t)((a) - (gb))))
#define SPR_HH(hb, gb, a) ((const uint16_t *)((((hb) + (uint32_t)((a) - (gb))) & ~(uintptr_t)3) + (((a) & 2) ^ 2)))
#define SPR_LD(o, rr) do { rr = SPR_L(o); SPR_P(SPR_LA(o), 0); SPR_M(); } while (0)
#define SPR_RD(rr, hb, gb, a) do { const uint32_t a_ = (a); rr = *SPR_HW(hb, gb, a_); SPR_P(a_, 0); SPR_M(); } while (0)
#define SPR_WR(hb, gb, a, v) do { const uint32_t a_ = (a); *SPR_HW(hb, gb, a_) = (v); SPR_P(a_, 1); SPR_M(); } while (0)
	R4 = r[4]; R5 = r[5]; R10 = r[10]; R11 = r[11]; R12 = r[12];
	SPR_LD(0x00, R2);                          // MOV.L @(disp,PC),R2
	R4 += R4; SPR_A();                         // ADD R4,R4
	SPR_RD(R1, hpool, pool, R2 + 8);           // MOV.L @(8,R2),R1
	SPR_LD(0x06, R6);                          // MOV.L @(disp,PC),R6
	SPR_RD(R3, hpool, pool, R2 + 4);           // MOV.L @(4,R2),R3
	SPR_LD(0x0a, R0);                          // MOV.L @(disp,PC),R0
	T = R1 == R3; SPR_A();                     // CMP/EQ R1,R3
	R6 += R4; SPR_TK();                        // BF/S (taken) ; ADD R4,R6
	R0 = (uint32_t)(int32_t)(int16_t)*SPR_HH(hcnt, cnta, R6); SPR_P(R6, 0); SPR_M();   // MOV.W @R6,R0
	T = R0 == 0; SPR_A();                      // TST R0,R0
	R0 -= 1; SPR_TK();                         // BF/S (taken) ; ADD #-1,R0
	R7 = R5; SPR_A();                          // MOV R5,R7
	R15 -= 4; SPR_WR(hst, sg, R15, R10);       // MOV.L R10,@-R15
	R15 -= 4; SPR_WR(hst, sg, R15, R11);       // MOV.L R11,@-R15
	R15 -= 4; SPR_WR(hst, sg, R15, R12);       // MOV.L R12,@-R15
	SPR_RD(R12, hprm, prm, R7);                // MOV.L @(0,R7),R12
	SPR_RD(R6, hprm, prm, R7 + 4);             // MOV.L @(4,R7),R6
	R12 <<= 16; SPR_A();                       // SHLL16 R12
	SPR_LD(0x46, R11);                         // MOV.L @(disp,PC),R11
	SPR_WR(hrec, rec, R1 + 4, R12);            // MOV.L R12,@(4,R1)
	SPR_WR(hrec, rec, R1 + 8, R6);             // MOV.L R6,@(8,R1)
	SPR_WR(hrec, rec, R1 + 12, R12);           // MOV.L R12,@(12,R1)
	SPR_WR(hrec, rec, R1 + 16, R6);            // MOV.L R6,@(16,R1)
	SPR_WR(hrec, rec, R1 + 48, R11);           // MOV.L R11,@(48,R1)
	SPR_LD(0x52, R6);                          // MOV.L @(disp,PC),R6
	SPR_LD(0x54, R11);                         // MOV.L @(disp,PC),R11
	R6 += R0; SPR_A();                         // ADD R0,R6
	SPR_LD(0x58, R12);                         // MOV.L @(disp,PC),R12
	R12 = (uint32_t)(int32_t)(int16_t)*SPR_HH(htab, tab, R6); SPR_P(R6, 0); R6 += 2; SPR_M();   // MOV.W @R6+,R12
	SPR_LD(0x5c, R0);                          // MOV.L @(disp,PC),R0
	R11 = (uint32_t)(int32_t)(int16_t)*SPR_HH(htab, tab, R6); SPR_P(R6, 0); SPR_M();            // MOV.W @R6,R11
	SPR_LD(0x60, R3);                          // MOV.L @(disp,PC),R3
	SPR_LD(0x62, R6);                          // MOV.L @(disp,PC),R6
	SPR_RD(R10, hprm, prm, R7 + 12);           // MOV.L @(12,R7),R10
	SPR_RD(R5, hprm, prm, R7 + 20);            // MOV.L @(20,R7),R5
	R10 += R12; SPR_A();                       // ADD R12,R10
	SPR_WR(hrec, rec, R1 + 36, R5);            // MOV.L R5,@(36,R1)
	SPR_WR(hrec, rec, R1 + 28, R10);           // MOV.L R10,@(28,R1)
	R10 &= R0; SPR_A();                        // AND R0,R10
	T = R10 == 0; SPR_A();                     // TST R10,R10
	if (T) {
		R12 = R10; SPR_TK();                   // BT/S (taken) ; MOV R10,R12
	} else {
		SPR_NT(); R12 = R10; SPR_A();          // BT/S (not taken) ; MOV R10,R12
		R12 += R5; SPR_A();                    // ADD R5,R12
		SPR_LD(0x78, R5);                      // MOV.L @(disp,PC),R5
		T = R12 > R5; SPR_A();                 // CMP/HI R5,R12
		if (!T)
			SPR_TK();                          // BF/S (taken) ; NOP
		else {
			SPR_NT(); SPR_A();                 // BF/S (not taken) ; NOP
			R3 |= R6; SPR_A();                 // OR R6,R3
		}
	}
	SPR_LD(0x82, R5);                          // MOV.L @(disp,PC),R5
	R5 -= R10; SPR_A();                        // SUB R10,R5
	SPR_WR(hrec, rec, R1 + 20, R5);            // MOV.L R5,@(20,R1)
	SPR_RD(R10, hprm, prm, R7 + 16);           // MOV.L @(16,R7),R10
	SPR_RD(R5, hprm, prm, R7 + 24);            // MOV.L @(24,R7),R5
	R10 += R11; SPR_A();                       // ADD R11,R10
	SPR_WR(hrec, rec, R1 + 40, R5);            // MOV.L R5,@(40,R1)
	SPR_WR(hrec, rec, R1 + 32, R10);           // MOV.L R10,@(32,R1)
	R10 &= R0; SPR_A();                        // AND R0,R10
	T = R10 == 0; SPR_A();                     // TST R10,R10
	if (T) {
		R12 = R10; SPR_TK();                   // BT/S (taken) ; MOV R10,R12
	} else {
		SPR_NT(); R12 = R10; SPR_A();          // BT/S (not taken) ; MOV R10,R12
		R12 += R5; SPR_A();                    // ADD R5,R12
		SPR_LD(0x9c, R5);                      // MOV.L @(disp,PC),R5
		T = R12 > R5; SPR_A();                 // CMP/HI R5,R12
		const int bf = !T;
		T = R6 >> 31; R6 <<= 1;                // (the slot) SHLL R6
		if (bf)
			SPR_TK();                          // BF/S (taken) ; SHLL R6
		else {
			SPR_NT(); SPR_A();                 // BF/S (not taken) ; SHLL R6
			R3 |= R6; SPR_A();                 // OR R6,R3
		}
	}
	SPR_LD(0xa6, R5);                          // MOV.L @(disp,PC),R5
	SPR_WR(hrec, rec, R1 + 44, R3);            // MOV.L R3,@(44,R1)
	R5 -= R10; SPR_A();                        // SUB R10,R5
	SPR_LD(0xac, R0);                          // MOV.L @(disp,PC),R0
	SPR_WR(hrec, rec, R1 + 24, R5);            // MOV.L R5,@(24,R1)
	SPR_WR(hrec, rec, R1, R0);                 // MOV.L R0,@(0,R1)
	R5 = R1; SPR_A();                          // MOV R1,R5
	SPR_RD(R6, hprm, prm, R7 + 8);             // MOV.L @(8,R7),R6
	SPR_LD(0xb6, R4);                          // MOV.L @(disp,PC),R4
	SPR_LD(0xb8, R0);                          // MOV.L @(disp,PC),R0
	SPR_WR(hrec, rec, R1 + 56, R0);            // MOV.L R0,@(56,R1)
	SPR_LD(0xbc, R0);                          // MOV.L @(disp,PC),R0
	R6 &= R0; SPR_A();                         // AND R0,R6
	R6 <<= 2; SPR_A();                         // SHLL2 R6
	R6 += R6; SPR_A();                         // ADD R6,R6
	SPR_LD(0xc4, R7);                          // MOV.L @(disp,PC),R7
	R7 += R6; SPR_A();                         // ADD R6,R7
	SPR_LD(0xc8, R6);                          // MOV.L @(disp,PC),R6
	SPR_LD(0xca, R12);                         // MOV.L @(disp,PC),R12
	SPR_RD(R0, hhdr, hdr, R6 + 4);             // MOV.L @(4,R6),R0
	T = R12 == R0; SPR_A();                    // CMP/EQ R12,R0
	SPR_NT();                                  // BT/S (not taken: a node free, seen above)
	SPR_RD(R3, hhdr, hdr, R6);                 // MOV.L @R6,R3
	R3 += R0; SPR_A();                         // ADD R0,R3
	SPR_RD(R12, hslot, slot, R7 + 4);          // MOV.L @(4,R7),R12
	R0 += 16; SPR_A();                         // ADD #16,R0
	SPR_WR(hnode, ng, R3 + 8, R5);             // MOV.L R5,@(8,R3)
	SPR_WR(hhdr, hdr, R6 + 4, R0);             // MOV.L R0,@(4,R6)
	SPR_WR(hslot, slot, R7 + 4, R3);           // MOV.L R3,@(4,R7)
	SPR_WR(hrec, rec, R5 + 56, R3);            // MOV.L R3,@(56,R5)
	T = R12 == 0; SPR_A();                     // TST R12,R12
	if (!T) {
		*SPR_HW(hnode, ng, R3 + 4) = R4; SPR_P(R3 + 4, 1);   // (the slot) MOV.L R4,@(4,R3)
		SPR_TK();                              // BF/S (taken)
		SPR_WR(htail, tail, R12, R3);          // MOV.L R3,@(0,R12)
	} else {
		SPR_NT(); SPR_WR(hnode, ng, R3 + 4, R4);   // BF/S (not taken) ; MOV.L R4,@(4,R3)
		SPR_WR(hslot, slot, R7, R3);           // MOV.L R3,@R7
		SPR_TK();                              // BRA ; NOP
	}
	R0 = R1; SPR_A();                          // MOV R1,R0
	SPR_RD(R12, hst, sg, R15); R15 += 4;       // MOV.L @R15+,R12
	R1 += 68; SPR_A();                         // ADD #68,R1
	SPR_RD(R11, hst, sg, R15); R15 += 4;       // MOV.L @R15+,R11
	SPR_WR(hpool, pool, R2 + 8, R1);           // MOV.L R1,@(8,R2)
	R10 = *SPR_HW(hst, sg, R15); SPR_P(R15, 0); R15 += 4;   // (the slot) MOV.L @R15+,R10
	SPR_TK();                                  // RTS
#undef SPR_L
#undef SPR_LA
#undef SPR_A
#undef SPR_M
#undef SPR_TK
#undef SPR_NT
#undef SPR_P
#undef SPR_HW
#undef SPR_HH
#undef SPR_LD
#undef SPR_RD
#undef SPR_WR
	r[0] = R0; r[1] = R1; r[2] = R2; r[3] = R3; r[4] = R4; r[5] = R5; r[6] = R6; r[7] = R7;
	r[10] = R10; r[11] = R11; r[12] = R12; r[15] = R15;
	c->sr = (c->sr & ~SH_T) | (T ? SH_T : 0);
	c->pc = c->pr;
	return icount;
}
static int32_t sj_spr(sh3_t *c, int32_t icount, uint32_t F)
{
	uint32_t *const r = c->r;
	s_sj_sprdone = 0;
	if (s_sj_stat)
		s_sj_spr0++;
	const int32_t tm = s_tmax;
	if (icount < 256 + 64 * tm || c->exact || c->test_irq || c->delay || c->trace || c->flush_pc + 2u - F <= SPR_CODE ||
	    !c->pr || !spr_code(c, F))
		return icount;
	const uintptr_t hcode = (uintptr_t)c->rd[PAGE(F & SH34_AM)] + (F & 0xfff);
	// the literal of the MOV.L @(disp,PC) at F + o: its value, its address
#define SPR_L(o) (*(const uint32_t *)(hcode + s_spr_lo[(o) / 2]))
#define SPR_LA(o) (F + s_spr_lo[(o) / 2])
	// the path looked at first (no change): a record free, the count not 0, a node free
	const uint32_t pool = SPR_L(0x00);
	const uintptr_t hpool = spr_host(c, pool, 12, 1);
	if (!hpool || (pool & 3))
		return icount;
	const uint32_t rec = *(const uint32_t *)(hpool + 8), rend = *(const uint32_t *)(hpool + 4);
	if (rec == rend)
		return icount;
	const uint32_t cnta = SPR_L(0x06) + r[4] * 2;
	const uintptr_t hcnt = spr_host(c, cnta, 2, 0);
	if (!hcnt || (cnta & 1))
		return icount;
	const uint32_t cnt = (uint32_t)(int32_t)(int16_t)*(const uint16_t *)((hcnt & ~(uintptr_t)3) + ((cnta & 2) ^ 2));
	if (!cnt)
		return icount;
	const uint32_t prm = r[5], sp = r[15], tab = SPR_L(0x52) + cnt - 1;
	const uintptr_t hprm = spr_host(c, prm, 28, 0), hst = spr_host(c, sp - 12, 12, 1), hrec = spr_host(c, rec, 60, 1),
	                htab = spr_host(c, tab, 4, 0);
	if (!hprm || !hst || !hrec || !htab || ((prm | sp | rec) & 3) || (tab & 1))
		return icount;
	if (!spr_apart(hst, 12, hprm + 8, 4) || !spr_apart(hrec, 60, hprm + 8, 4) || !spr_apart(hst, 12, hcode, SPR_CODE) ||
	    !spr_apart(hrec, 60, hcode, SPR_CODE))
		return icount;
	const uint32_t idx = *(const uint32_t *)(hprm + 8) & SPR_L(0xbc);
	const uint32_t slot = SPR_L(0xc4) + idx * 8, hdr = SPR_L(0xc8);
	const uintptr_t hslot = spr_host(c, slot, 8, 1), hhdr = spr_host(c, hdr, 8, 1);
	if (!hslot || !hhdr || ((slot | hdr) & 3) || !spr_apart(hst, 12, hslot + 4, 4) || !spr_apart(hrec, 60, hslot + 4, 4) ||
	    !spr_apart(hst, 12, hhdr, 8) || !spr_apart(hrec, 60, hhdr, 8))
		return icount;
	const uint32_t used = *(const uint32_t *)(hhdr + 4);
	if (used == SPR_L(0xca))
		return icount;
	const uint32_t node = *(const uint32_t *)hhdr + used, tail = *(const uint32_t *)(hslot + 4);
	const uintptr_t hnode = spr_host(c, node + 4, 8, 1), htail = tail ? spr_host(c, tail, 4, 1) : 1;
	if (!hnode || !htail || ((node | tail) & 3))
		return icount;
	// the lines the call touches (the literals', the stack's, the records' ...) each in a set of its own: the model's
	// work is the first access to each line (later ones hit the way used last and change nothing), done here
	int full = s_spr_full;
	if (!full) {
		uint32_t ln[SPR_MAXL];
		uint8_t lw[SPR_MAXL];
		unsigned nl = 0;
		if (!++s_spr_gen) {
			memset(s_spr_st, 0, sizeof s_spr_st);
			s_spr_gen = 1;
		}
		int ok = s_spr_nll > 0;
		for (unsigned k = 0; ok && k < s_spr_nll; k++)
			ok = spr_add(ln, lw, &nl, s_spr_ll[k] << 4, 1, 0);
		ok = ok && spr_add(ln, lw, &nl, pool + 4, 8, 0) && spr_add(ln, lw, &nl, cnta, 2, 0) &&
		     spr_add(ln, lw, &nl, sp - 12, 12, 1) && spr_add(ln, lw, &nl, prm, 28, 0) && spr_add(ln, lw, &nl, rec, 60, 1) &&
		     spr_add(ln, lw, &nl, tab, 4, 0) && spr_add(ln, lw, &nl, hdr, 8, 0) && spr_add(ln, lw, &nl, slot + 4, 4, 0) &&
		     spr_add(ln, lw, &nl, node + 4, 8, 1) &&
		     (tail ? spr_add(ln, lw, &nl, tail, 4, 1) :
		             (slot >> 4 == (slot + 4) >> 4 || spr_add(ln, lw, &nl, slot, 4, 1)));
		if (ok) {
			if (s_sj_stat)
				s_sj_sprf++;
			for (unsigned k = 0; k < nl; k++)
				icount -= (int32_t)tpenalty(c, ln[k] << 4, lw[k]);
		} else
			full = 1;
	}
	if (rbx_prof_pc_on)   // (testing: block 5)
		rbx_prof_pc = 5;
	if (full)
		icount = spr_run(c, icount, F, 1, hcode, pool, hpool, cnta, hcnt, prm, hprm, sp, hst, rec, hrec, tab, htab, hdr,
		                 hhdr, slot, hslot, node, hnode, tail, htail);
	else
		icount = spr_run(c, icount, F, 0, hcode, pool, hpool, cnta, hcnt, prm, hprm, sp, hst, rec, hrec, tab, htab, hdr,
		                 hhdr, slot, hslot, node, hnode, tail, htail);
#undef SPR_L
#undef SPR_LA
	s_sj_sprdone = 1;
	if (s_sj_stat)
		s_sj_sprn++;
	return icount;
}
// the block at pc is the maker's entry: the sj_spr call, then the exit to c->pc (PR) when it ran the call
static void sj_spr_emit(sh3_t *c, const uint8_t *page, uint32_t pc)
{
	if (!SJ_OPT2(OPT2_SPR) || c->exact || (pc & 3) || (pc & 0xfff) > 0x1000 - SPR_CODE || c->flush_pc + 2u - pc <= SPR_CODE)
		return;
	for (int s = 0; s < 4; s++)
		for (unsigned k = 0; k < s_spr_sig[s].n; k++)
			if (sj_op(page, pc + s_spr_sig[s].at + 2 * k) != s_spr_sig[s].op[k])
				return;
	E(0xe3560000u);   // cmp r6, #0
	const unsigned skip = e_bcond(0x1);
	E(0xe1a00004u);   // mov r0, r4
	E(0xe1a01005u);   // mov r1, r5
	e_imm(2, pc);
	e_call((const void *)sj_spr);
	E(0xe1a05000u);   // mov r5, r0
	e_imm(12, (uint32_t)(uintptr_t)&s_sj_sprdone);
	E(0xe59c0000u);   // ldr r0, [r12]
	E(0xe3500000u);   // cmp r0, #0
	const unsigned none = e_bcond(0x0);
	e_exit(0, 1, 1, 1);
	e_patch(none);
	e_patch(skip);
}

// an instruction (not a transfer) and its update point, as sj_build makes them
static void sj_step(sh3_t *c, uint32_t op, int h, uint32_t a)
{
	s_lit_done = 0;
	s_fuse_ok = op_mem(h); s_fcost = (uint32_t)op_cost(h); s_fnext = a + 2; s_fdyn = 0; s_fused = 0;
	s_apc = a;   // (ADR-413: the instruction's samples)
	e_insn(c, op, h, a + 2);
	s_fuse_ok = 0;
	if (h == H_LDS_PR || h == H_LDSM_PR)
		s_prk = 0;
	sj_kafter(h, op, a + 2, s_lit_done);
	if (s_fused)
		s_fused = 0;   // (OPT_FUSE: counted off and tested in its access)
	else {
		s_pend += (uint32_t)op_cost(h);
		e_update_irq(a + 2, 0, op_mem(h));
	}
}

/* (ADR-36x, OPT_BURST) a run of k >= 3 long stores or k >= 3 long loads in a row through one base register: pushes
   (MOV.L Rm,@-Rn with m != n, STS.L PR,@-Rn), MOV.L Rm,@(disp,Rn) / @Rn, or pops (MOV.L @Rm+,Rn with n != m, LDS.L
   @Rm+,PR), MOV.L @(disp,Rm),Rn / @Rm,Rn (one that writes the base the run's last), as the functions' entries and
   ends and the structure copies have them. One test that the run's longs are in one page with a plain entry (the
   write table for stores, the read for loads; below 0xdf000000), r3 = the host address of the first; then the run's
   code with each access at r3 + its offset in place of its page test (all else as before: the tag check and
   count-off of each, r3 made again in the tag check's cold path). When the test fails: the run's code as before,
   made a second time (both ways leave the same translation state: the same emitter calls, checked) */
static struct sj_bstate {
	uint32_t rcl, rcd, kmask, kv[16], pend, tpos, tcond;
	int pdyn, r10, dyn, eag;
	unsigned nkl;
	uint32_t kl[SJ_KL_N];
} s_bst, s_bst1, s_bst2;
static unsigned s_bjoin, s_bjoin2 = ~0u;
static uint64_t s_sj_nbtag;   // (RBX_SH3_JITSTAT: OPT2_BTAG runs made)
static void sj_bsave(struct sj_bstate *b)
{
	memset(b, 0, sizeof(*b));
	b->rcl = s_rcl; b->rcd = s_rcd; b->kmask = s_kmask; memcpy(b->kv, s_kv, sizeof(b->kv)); b->pend = s_pend;
	b->tpos = s_tpos; b->tcond = s_tcond; b->pdyn = s_pdyn; b->eag = s_eag; b->r10 = s_r10; b->dyn = s_dyn; b->nkl = s_nkl;
	memcpy(b->kl, s_kl, s_nkl * sizeof(s_kl[0]));
}
static void sj_bload(const struct sj_bstate *b)
{
	s_rcl = b->rcl; s_rcd = b->rcd; s_kmask = b->kmask; memcpy(s_kv, b->kv, sizeof(s_kv)); s_pend = b->pend;
	s_tpos = b->tpos; s_tcond = b->tcond; s_pdyn = b->pdyn; s_eag = b->eag; s_r10 = b->r10; s_dyn = b->dyn; s_nkl = b->nkl;
	memcpy(s_kl, b->kl, s_nkl * sizeof(s_kl[0]));
}
// an instruction of a run: its table (1 write, 2 read; 0 none), base register, its address from the base as the base
// is before it (d), the base's change (inc), whether it writes the base otherwise (the run's last then)
static int sj_belem(uint32_t op, int *base, int *d, int *inc, int *wb)
{
	const int h = decode(op), n = (int)((op >> 8) & 15), m = (int)((op >> 4) & 15);
	*inc = 0;
	*wb = 0;
	switch (h) {
	case H_MOVL_M: if (m == n) return 0; *base = n; *d = -4; *inc = -4; return 1;
	case H_STSM_PR: *base = n; *d = -4; *inc = -4; return 1;
	case H_MOVL_S4: *base = n; *d = (int)(op & 15) * 4; return 1;
	case H_MOVL_S: *base = n; *d = 0; return 1;
	case H_MOVL_P: if (m == n) return 0; *base = m; *d = 0; *inc = 4; return 2;
	case H_LDSM_PR: *base = n; *d = 0; *inc = 4; return 2;
	case H_MOVL_L4: *base = m; *d = (int)(op & 15) * 4; *wb = n == m; return 2;
	case H_MOVL_L: *base = m; *d = 0; *wb = n == m; return 2;
	default: return 0;
	}
}
// an instruction a run may have between its accesses: a plain ALU operation that uses no r3 (and is no access, no
// call, no exit); its written register in *w
static int sj_bgap(uint32_t op, int *w)
{
	switch (decode(op)) {
	case H_MOV: case H_MOVI: case H_ADD: case H_ADDI: case H_SUB: case H_AND: case H_OR: case H_XOR: case H_NOT:
	case H_NEG: case H_EXTUB: case H_EXTUW: case H_EXTSB: case H_EXTSW: case H_SHLL2: case H_SHLL8: case H_SHLL16:
	case H_SHLR2: case H_SHLR8: case H_SHLR16:
		*w = (int)((op >> 8) & 15);
		return 1;
	default:
		return 0;
	}
}
// the run at a: its fast way made (the test, then the run's code with s_burst), the slow way to make next (the
// state as before the run, s_bst; the fast way's end state in s_bst1, its jump over the slow way s_bjoin). Returns k
static int sj_burst(sh3_t *c, const uint8_t *page, uint32_t pg, uint32_t a, int n)
{
	if (!SJ_OPT(OPT_BURST) || c->exact || !s_shr || !SJ_R9 || !SJ_RCF || !e_pchk() || (s_sj_dbg & 5))
		return 0;
	int base, d, inc, wb, kind, rel[24];
	if (!(kind = sj_belem(sj_op(page, a), &base, &d, &inc, &wb)) || SJ_K(base))
		return 0;
	int k = 0, na = 0, ni = 0, delta = 0, lo = 0, hi = 0;   // (k instructions so far, na accesses; ni: up to the last)
	for (;;) {   // (rel: each instruction's address from the base before the run, the accesses')
		rel[k] = delta + d;
		lo = !na || rel[k] < lo ? rel[k] : lo;
		hi = !na || rel[k] > hi ? rel[k] : hi;
		delta += inc;
		k++;
		na++;
		ni = k;
		for (;;) {   // (ALU operations between, not writing the base)
			int b2, w;
			if (wb || k >= 24 || n + k >= SJ_MAX_INSNS || PAGE((a + 2 * (uint32_t)k) & SH34_AM) != pg)
				goto end;
			const uint32_t op = sj_op(page, a + 2 * (uint32_t)k);
			if (sj_belem(op, &b2, &d, &inc, &wb) == kind && b2 == base)
				break;
			if (!SJ_OPT(OPT_BGAP) || !sj_bgap(op, &w) || w == base)
				goto end;
			rel[k++] = 0;
		}
	}
end:
	k = ni;
	if (na < 3 || c->flush_pc - a < 2u * (uint32_t)k)   // (no pc flush inside the run)
		return 0;
	e_a0_flush();   // (OPT2_A0: before the two ways)
	// the test: r11 = the first access's address, the lowest and highest in one page; that page's entry
	const int r = e_rg(base, 0);
	e_addi(11, r, (uint32_t)rel[0]);
	e_addi(12, r, (uint32_t)lo);
	e_addi(2, r, (uint32_t)hi);
	E(0xe02cc002u);                       // eor r12, r12, r2
	E(0xe35c0a01u);                       // cmp r12, #0x1000
	const unsigned f0 = e_bcond(0x2);     // bhs: another page
	E(ubfx(2, 11, 12, 17));
	if (kind == 1)
		e_wrpage();
	else
		E(0xe7973102u);                   // ldr r3, [r7, r2, lsl #2]
	E(0xe27bc4dfu);                       // rsbs r12, r11, #0xdf000000
	E(0x23530001u);                       // cmpcs r3, #1
	const unsigned f1 = e_bcond(0x3);     // bcc: no plain page
	E(ubfx(2, 11, 2, 10));
	E(0xe0833102u);                       // add r3, r3, r2, lsl #2
	sj_bsave(&s_bst);
	// (OPT2_BTAG) the lines the run touches: those of lo, lo + 16 ... below hi, and hi (every address in [lo, hi] is in
	// one of them). All in the way used last of their sets now: each access of the run hits (tpenalty: 0, nothing
	// changed) and the run has no other access, so the way without the tag checks; else the way with them. Only for a
	// run with two accesses more than lines (sparse runs, mostly stores to new records, missed the test too often)
	int pts[5], np = 0;
	for (int p = lo; np < 5; p += 16) {
		if (p >= hi) {
			pts[np++] = hi;
			break;
		}
		pts[np++] = p;
	}
	unsigned ft = ~0u;
	s_bjoin2 = ~0u;
	if (SJ_OPT2(OPT2_BTAG) && pts[np - 1] == hi && na >= np + 2 && !SJ_APX) {
		s_cat = SC_TAG;
		for (int j = 0; j < np; j++) {   // (r11 = the first access's address; r12 another; Z clear at the first miss)
			int q = 11;
			if (pts[j] != rel[0]) {
				e_addi(12, r, (uint32_t)pts[j]);
				q = 12;
			}
			E(ubfx(1, q, 4, 9));                               // r1 = the set
			E((j ? 0x07992281u : 0xe7992281u));                // ldr(eq) r2, [r9, r1, lsl #5] (the way used last)
			E((j ? 0x01520220u : 0xe1520220u) | (uint32_t)q);  // cmp(eq) r2, q, lsr #4 (the line)
		}
		ft = e_bcond(0x1);                // bne: the way with the checks
		s_cat = SC_MEM;
		uint32_t x = a;
		for (int j = 0; j < k; j++, x += 2) {
			s_burst = 1;
			s_btag = 1;
			s_bofs = rel[j] - rel[0];
			const uint32_t op = sj_op(page, x);
			sj_step(c, op, decode(op), x);
		}
		s_burst = 0;
		s_btag = 0;
		sj_bsave(&s_bst2);
		s_bjoin2 = e_bcond(0xe);          // b: over the others
		e_patch(ft);
		sj_bload(&s_bst);
		s_sj_nbtag++;
	}
	uint32_t x = a;
	for (int j = 0; j < k; j++, x += 2) {
		s_burst = 1;
		s_bofs = rel[j] - rel[0];
		const uint32_t op = sj_op(page, x);
		sj_step(c, op, decode(op), x);
	}
	s_burst = 0;
	sj_bsave(&s_bst1);
	if (s_bjoin2 != ~0u && memcmp(&s_bst1, &s_bst2, sizeof(s_bst1))) {   // (both must leave the same translation state)
		rbx_log("sh3 jit: OPT2_BTAG: two ways differ at %08x, off", a);
		s_sj_opt2 &= ~OPT2_BTAG;
		s_full = 1;
	}
	s_bjoin = e_bcond(0xe);               // b: over the slow way
	e_patch(f0);
	e_patch(f1);
	sj_bload(&s_bst);
	return k;
}

static sj_fn sj_install(void);
static int sj_hook(sh3_t *c, uint32_t pg);
static sj_fn sj_build1(sh3_t *c, uint32_t pc)
{
	if (pc >= 0xe0000000u || (pc & 1))
		return SJ_NONE;
	if (c->idle.rec)   // (the write entries back before a page is looked at or hooked)
		idle_stop(c, 0);
	uint32_t pg = PAGE(pc & SH34_AM);
	// the code's memory: the read entry, or the write entry's (fetch_wr); RAM (a write entry) must be the same memory
	int ram0 = 0;
	const uint8_t *page = sj_code_page(c, pg, &ram0);
	if (!page)
		return SJ_NONE;
	e_begin(c);
	s_nmark = 0;
	s_nlit = 0;
	s_bpg = pg;
	s_bpage = page;
	s_bram = ram0;
	s_prk = 0;
	s_cont = 0;
	s_ninl = 0;
	s_nipg = 1;
	s_ipg[0] = pg;
	s_ipage[0] = page;
	s_iram[0] = (uint8_t)ram0;
	sj_rc_alloc(page, pc, pg);
	if (rbx_prof_pc_on) {   // (testing: the block's address for the sampler)
		e_imm2(0, pc);
		e_imm2(12, (uint32_t)(uintptr_t)&rbx_prof_pc);
		E(0xe58c0000u);   // str r0, [r12]
	}
	s_cat = SC_CALL;   // (RBX_SH3_JITCAT: the helpers' calls at the block's start)
	sj_cl_emit(c, page, pc);
	sj_cl2_emit(c, page, pc);
	sj_lz_emit(c, page, pc);
	sj_unp_emit(c, page, pc);
	sj_spr_emit(c, page, pc);
	uint32_t a = pc;
	int n = 0;
	for (;;) {
		s_cat = SC_EXIT;
		if (PAGE(a & SH34_AM) != pg || n >= SJ_MAX_INSNS || s_n + s_nc > SJ_BUF_LIMIT || s_nx > SJ_MAXX - 24) {
			e_exit(a, 0, 1, 1);
			break;
		}
		const uint32_t op = sj_op(page, a);
		const int h = decode(op);
		if (h == H_RTE && SJ_OPT(OPT_RTE) && PAGE((a + 2) & SH34_AM) == pg && sj_op(page, a + 2) == 0x0009) {
			e_go(c, op, h, a + 2);   // (the RTE's fetch)
			e_rc_wb(~0u);            // (OPT_RC: the bank may change)
			e_mov(0, 4);
			e_call((const void *)op_rte);
			e_rc_kill(~0u);
			s_kmask = 0;
			e_ldr(0, COFS(delay));   // pc = the target (SPC), no transfer pending
			e_imm(1, 0);
			e_str(1, COFS(delay));
			e_str(0, COFS(pc));
			if (SJ_RCF) {
				e_ldr(0, COFS(test_irq));
				e_flag_set(0);
			} else
				e_ldr(10, COFS(test_irq));
			s_r10 = 1;
			s_dyn = 1;
			e_go(c, 0x0009, decode(0x0009), 0);   // (the NOP slot's fetch at the target)
			s_pend = 0;   // (in_slot 2: the cycles gathered, the RTE's and the slot's dropped)
			s_pdyn = 0;
			e_irqtest(0, 1);
			e_exit(0, 1, 1, 1);
			s_dyn = 0;
			s_mark[s_nmark++] = a;
			s_mark[s_nmark++] = a + 2;
			n += 2;
			break;
		}
		if (sj_interp_only(h)) {
			if (!n)
				return SJ_NONE;
			e_exit(a, 0, 1, 1);
			break;
		}
		if (sj_delayed(h)) {
			const uint32_t sa = a + 2;
			const uint32_t sop = PAGE(sa & SH34_AM) == pg ? sj_op(page, sa) : 0;
			const int hs = decode(sop);
			if (PAGE(sa & SH34_AM) != pg || !sj_slot_ok(hs) || sj_delayed(hs)) {
				if (!n)
					return SJ_NONE;
				e_exit(a, 0, 1, 1);
				break;
			}
			s_inl_n = (unsigned)n;
			s_cont = 0;
			e_delayed(c, a, op, h, sop, hs);
			s_mark[s_nmark++] = a;
			s_mark[s_nmark++] = sa;
			n++;
			if (h == H_BTS || h == H_BFS) {
				a += 2;
				continue;
			}
			n++;
			if (s_cont) {   // (OPT_INLB: on at the target, in its page)
				a = s_cont;
				s_cont = 0;
				s_ninl++;
				pg = PAGE(a & SH34_AM);
				for (unsigned k = 0; k < s_nipg; k++)
					if (s_ipg[k] == pg) {
						page = s_ipage[k];
						s_bpg = pg;
						s_bpage = page;
						s_bram = s_iram[k];
					}
				sj_rc_remap(page, a, pg);   // (the register cache for the code from here)
				continue;
			}
			break;
		}
		if (h == H_BT || h == H_BF) {
			e_go(c, op, h, a + 2);
			const uint32_t t = a + 4 + SEXT8(op) * 2;
			const unsigned nt = e_tbranch(h == H_BT);   // (not taken)
			s_pend += (uint32_t)op_cost(h);
			e_update(t, 0);
			e_exit(t, 0, 1, 1);
			e_patch(nt);
			s_pend = 0;
			s_pdyn = 0;
			s_mark[s_nmark++] = a;
			n++;
			a += 2;
			continue;
		}
		if (h == H_LDC_SR || h == H_LDCM_SR) {   // (drc_pc = pc, the helper, the cycles dropped, the interrupt test)
			e_go(c, op, h, a + 2);
			e_imm(0, a + 2);
			e_strf(0, COFS(drc_pc));
			e_rc_wb(~0u);   // (OPT_RC: the bank may change)
			if (h == H_LDC_SR) {
				e_mov(0, 4);
				e_ldr(1, RO(EN));
				e_call((const void *)op_ldcsr);
			} else {
				e_str(5, COFS(icount));
				e_imm(0, a + 2);
				e_str(0, COFS(pc));
				e_mov(0, 4);
				e_imm(1, (op >> 8) & 15);
				e_call((const void *)op_ldcmsr);
				e_ldr(5, COFS(icount));
			}
			if (SJ_RCF) {
				e_ldr(0, COFS(test_irq));
				e_flag_set(0);
			} else
				e_ldr(10, COFS(test_irq));
			e_rc_kill(~0u);
			s_r10 = 1;
			s_pend = 0;
			s_pdyn = 0;
			s_kmask = 0;   // (the register bank may have changed)
			e_irqtest(a + 2, 0);
			s_mark[s_nmark++] = a;
			n++;
			a += 2;
			continue;
		}
		s_cat = SC_MEM;   // (OPT_BURST's run test)
		const int nb = sj_burst(c, page, pg, a, n);
		if (nb) {
			for (int k = 0; k < nb; k++, a += 2, n++) {
				s_mark[s_nmark++] = a;
				sj_step(c, sj_op(page, a), decode(sj_op(page, a)), a);
			}
			e_patch(s_bjoin);
			if (s_bjoin2 != ~0u)
				e_patch(s_bjoin2);
			s_bjoin2 = ~0u;
			sj_bsave(&s_bst);
			if (memcmp(&s_bst, &s_bst1, sizeof(s_bst))) {   // (the two ways must leave the same translation state)
				rbx_log("sh3 jit: OPT_BURST: two ways differ at %08x, off", a);
				s_sj_opt &= ~OPT_BURST;
				s_full = 1;
			}
			continue;
		}
		sj_step(c, op, h, a);
		s_mark[s_nmark++] = a;
		n++;
		a += 2;
	}
	if (s_eag_bad)   // (OPT2_EPEND: made again without it, sj_build)
		return NULL;
	if (SJ_OPT2(OPT2_EPEND) && s_sj_buf[s_eagw] == SJ_W_SUB56 && s_eagcomp)
		s_sj_buf[s_eagw - 1] = SJ_W_MOV11;   // (its cold paths use r6 before the first count-off: entered with r6 = 0)
	if (SJ_OPT2(OPT2_EPEND) && s_sj_buf[s_eagw] != SJ_W_SUB56) {
		// (a block that counts them off as before: its entry with none gathered sets r6 = 0, the one with them is
		// after it; the prologue jumps there)
		s_sj_buf[s_eagw] = SJ_W_R6Z;
		s_sj_buf[s_eagw - 1] = 0xea000000u;   // b (the word after the r6 = 0)
	}
	if (s_full)
		return NULL;
	for (unsigned k = 0; k < s_nipg; k++)   // (a ROM page: no write reaches its memory)
		if (s_iram[k] && !sj_hook(c, s_ipg[k]))
			return NULL;
	const unsigned nhot = s_n;
	e_finish();
	if (s_full)
		return NULL;
	const sj_fn f = sj_install();
	if (!f)
		return NULL;
	sj_cat_block(f, pc, s_n, (unsigned)n);
	if (s_sj_dump && pc == s_sj_dump) {   // (RBX_SH3_JITDUMP=pc: that block's code to /tmp/sj_dump.bin)
		FILE *df = fopen("/tmp/sj_dump.bin", "wb");
		if (df) {
			fwrite((const void *)f, 4, s_n, df);
			fclose(df);
		}
		rbx_log("sh3 jit: block %08x: %d instructions, %u words at %p (hot %u)", pc, n, s_n, (const void *)f, nhot);
		for (unsigned k = 0; k < s_nmark; k++)
			rbx_log("sh3 jit: guest %08x %04x", s_mark[k], sj_op(page, s_mark[k]));
	}
	if (s_sj_dump == 1) {   // (RBX_SH3_JITDUMP=1: every block to /tmp/sj_all.bin, a header of 8 words before each)
		FILE *df = fopen("/tmp/sj_all.bin", "ab");
		if (df) {
			const uint32_t hd[8] = { 0x5348334au, pc, (uint32_t)n, nhot, s_cold_base, s_n,
			                         (uint32_t)(uintptr_t)f, (uint32_t)(uintptr_t)s_sj_code };
			fwrite(hd, 4, 8, df);
			fwrite((const void *)f, 4, s_n, df);
			fclose(df);
		}
	}
	if (s_sj_prof && s_sj_nprof < SJ_PROF_N) {
		struct sj_profr *const pr = &s_sj_profr[s_sj_nprof++];
		pr->pc = pc;
		pr->ni = (uint32_t)n;
		pr->hot = s_cold_base;
		pr->words = s_n;
		for (unsigned k = 0; k < s_nmark && k < sizeof(pr->h); k++)
			pr->h[k] = (uint8_t)(decode(sj_op(page, s_mark[k])) + 1);
		if (s_sj_prof == 2) {   // (RBX_SH3_JITPROF=2: the blocks' guest code to /tmp/sj_blocks.txt, for offline counts)
			FILE *bf = fopen("/tmp/sj_blocks.txt", "a");
			if (bf) {
				fprintf(bf, "B %08x %u", pc, s_cold_base);
				for (unsigned k = 0; k < s_nmark; k++)
					fprintf(bf, " %08x:%04x", s_mark[k], sj_op(page, s_mark[k]));
				fputc('\n', bf);
				fclose(bf);
			}
		}
	}
	for (unsigned k = 0; k < s_nmark + s_nlit; k++) {   // (the translated granules, the literals' too: OPT_LIT2's in the
		const uint32_t a = k < s_nmark ? s_mark[k] : s_lit[k - s_nmark];   // next page; none in a ROM page)
		const uint32_t g = (a & 0xfff) >> 2, slot = s_sj_pslot[PAGE(a & SH34_AM)];
		if (slot)
			s_sj_bits[slot - 1][g >> 3] |= (uint8_t)(1u << (g & 7));
	}
	s_sj_nb++;
	s_sj_ni += (unsigned)n;
	s_sj_wh += nhot;
	s_sj_wx += s_cold_base - nhot;
	s_sj_wc += s_n - s_cold_base;
	return f;
}
static sj_fn sj_build(sh3_t *c, uint32_t pc)
{
	s_eag_try = SJ_OPT2(OPT2_EPEND);
	sj_fn f = sj_build1(c, pc);
	if (s_eag_try && s_eag_bad) {   // (OPT2_EPEND: something before the first count-off sees the cycles from before)
		s_eag_try = 0;
		f = sj_build1(c, pc);
	}
	s_eag = s_eagc = 0;
	if (f && f != SJ_NONE)
		s_sj_neag[s_eag_try && !s_eag_bad]++;
	s_eag_try = 0;
	return f;
}

// the page's writes to sj_write from now on (RAM: rd == wr)
static int sj_hook(sh3_t *c, uint32_t pg)
{
	if (s_sj_pslot[pg])
		return 1;
	if (s_sj_npg >= SJ_MAXP) {
		sj_flush(c);
		return 0;
	}
	s_sj_host[s_sj_npg] = c->wr[pg];
	s_sj_pg[s_sj_npg++] = pg;
	s_sj_pslot[pg] = (uint16_t)s_sj_npg;
	c->wr[pg] = NULL;
	sh3_jsh_clear(c);   // (OPT2_SHD: its write entry went)
	return 1;
}

// (OPT_SHR, ADR-166) the shared cold paths, made once with the options (the CPU through r4 only: a CPU after this
// one uses them as well). tail: SR_EXIT's end (r1 = the code)
static void e_btail(unsigned tail) { E(0xea000000u | ((tail - s_n - 2) & 0x00ffffffu)); }
static void e_r4ofs(int rd, uint32_t off)   // rd = r4 + off (no r12)
{
	e_imm(rd, off);
	E(0xe0840000u | (uint32_t)rd << 12 | (uint32_t)rd);   // add rd, r4, rd
}
static void e_inc_r4(uint32_t off)   // c->(off)++ (r1, r2)
{
	e_imm(2, off);
	E(0xe7941002u);   // ldr r1, [r4, r2]
	E(0xe2811001u);   // add r1, r1, #1
	E(0xe7841002u);   // str r1, [r4, r2]
}
_Static_assert(offsetof(sh3_t, rd) - offsetof(sh3_t, tcr32) == 256 && offsetof(sh3_t, rd) - offsetof(sh3_t, tcw32) == 512 &&
               offsetof(sh3_t, rd) - offsetof(sh3_t, cache_gen) == 516, "OPT2_TPX: cache_gen, tcw32, tcr32 right before rd");
static void e_inc_gen7(void)   // c->cache_gen++ through r7 = c->rd (r1)
{
	E(0xe5171000u | 516u);   // ldr r1, [r7, #-516]
	E(0xe2811001u);          // add r1, r1, #1
	E(0xe5071000u | 516u);   // str r1, [r7, #-516]
}
static void sj_gen_shared(unsigned tail)
{
	s_rc = 0;
	s_rcl = s_rcd = 0;
	// SR_RD*: as e_load's slow path
	for (int k = 0; k < 6; k++) {
		const int size = k >> 1 == 2 ? 4 : k >> 1 == 1 ? 2 : 1, sx = k & 1;
		s_sr_at[SR_RD0 + k] = s_n;
		E(0xe92d4008u);   // push {r3, lr}
		e_str(5, COFS(icount));
		e_mov(1, 11);
		e_mov(0, 4);
		e_call(size == 4 ? (const void *)sj_rd32 : size == 2 ? (const void *)sj_rd16 : (const void *)sj_rd8);
		e_ldr(5, COFS(icount));
		const int f = SJ_RCF ? 2 : 10;
		e_ldr(f, COFS(test_irq));
		e_imm(12, (uint32_t)(uintptr_t)&s_sj_flushed);
		E(0xe59cc000u);                    // ldr r12, [r12]
		E(0xe180008cu | (uint32_t)f << 16 | (uint32_t)f << 12);   // orr r10, r10, r12, lsl #1
		if (SJ_RCF)
			e_flag_set(f);
		e_sentinel(f);
		if (sx && size < 4)
			E(size == 2 ? 0xe6bf0070u : 0xe6af0070u);   // sxth / sxtb r0, r0
		E(0xe8bd8008u);   // pop {r3, pc}
	}
	// SR_WF*: e_store's write to a code page (r12 the return; r0, r2, r3 clobbered, r1 kept)
	for (int k = 0; k < 3; k++) {
		const int size = k == 2 ? 4 : k == 1 ? 2 : 1;
		unsigned toc[4];
		s_sr_at[SR_WF0 + k] = s_n;
		E(0xe35b020eu);                          // cmp r11, #0xe0000000
		toc[0] = e_bcond(0x2);                   // bhs -> no
		E(ubfx(2, 11, 12, 17));                  // r2 = the page
		e_imm(3, (uint32_t)(uintptr_t)s_sj_pslot);
		E(0xe0833082u);                          // add r3, r3, r2, lsl #1
		E(0xe1d330b0u);                          // ldrh r3, [r3] (its slot + 1)
		E(0xe3530000u);                          // cmp r3, #0
		toc[1] = e_bcond(0x0);                   // beq -> no
		e_r4ofs(0, COFS(idle.rec));
		E(0xe5900000u);                          // ldr r0, [r0]
		E(0xe3500000u);                          // cmp r0, #0
		toc[2] = e_bcond(0x1);                   // bne -> no
		E(0xe2433001u);                          // sub r3, r3, #1
		E(ubfx(2, 11, 2, 10));                   // r2 = the 4-byte granule
		e_imm(0, (uint32_t)(uintptr_t)s_sj_bits);
		E(0xe0800383u);                          // add r0, r0, r3, lsl #7
		E(0xe7d001a2u);                          // ldrb r0, [r0, r2, lsr #3]
		E(0xe2022007u);                          // and r2, r2, #7
		E(0xe1a00230u);                          // lsr r0, r0, r2
		E(0xe3100001u);                          // tst r0, #1
		toc[3] = e_bcond(0x1);                   // bne: translated -> no
		e_imm(0, (uint32_t)(uintptr_t)s_sj_host);
		E(0xe7900103u);                          // ldr r0, [r0, r3, lsl #2] (its memory)
		if (size == 4) {
			E(ubfx(2, 11, 2, 10));
			E(0xe7801102u);                      // str r1, [r0, r2, lsl #2]
		} else if (size == 2) {
			E(ubfx(2, 11, 1, 11));
			E(0xe2222001u);                      // eor r2, r2, #1
			E(0xe0800082u);                      // add r0, r0, r2, lsl #1
			E(0xe1c010b0u);                      // strh r1, [r0]
		} else {
			E(ubfx(2, 11, 0, 12));
			E(0xe2222003u);                      // eor r2, r2, #3
			E(0xe7c01002u);                      // strb r1, [r0, r2]
		}
		e_r4ofs(0, COFS(nslow));
		E(0xe5902000u);                          // ldr r2, [r0]
		E(0xe2822001u);                          // add r2, r2, #1
		E(0xe5802000u);                          // str r2, [r0]
		const int f = SJ_RCF ? 0 : 10;
		e_ldr(f, COFS(test_irq));
		if (SJ_RCF) {   // (e_flag_set, e_sentinel with r2 for r12)
			e_imm(2, (uint32_t)(uintptr_t)&s_sj_irqf);
			E(0xe5820000u | (uint32_t)f << 12);   // str f, [r2]
		}
		if (SJ_OPT(OPT_SENT)) {
			E(0xe3500000u | (uint32_t)f << 16);   // cmp f, #0
			e_imm(2, (uint32_t)(uintptr_t)&s_sj_stash);
			E(0x15825000u);                      // strne r5, [r2]
			E(0x13a05103u);                      // movne r5, #0xc0000000
		}
		E(0xe1520002u);                          // cmp r2, r2 (Z: done)
		E(0xe12fff1cu);                          // bx r12
		for (int j = 0; j < 4; j++)
			e_patch(toc[j]);
		E(0xe35c0000u);                          // cmp r12, #0 (Z clear: the C path)
		E(0xe12fff1cu);                          // bx r12
	}
	// SR_WC*: e_store's C path (bl; r1 the value, r3 the pc)
	for (int k = 0; k < 3; k++) {
		const int size = k == 2 ? 4 : k == 1 ? 2 : 1;
		s_sr_at[SR_WC0 + k] = s_n;
		E(0xe92d4008u);   // push {r3, lr}
		e_str(5, COFS(icount));
		e_mov(2, 1);
		e_mov(1, 11);
		e_mov(0, 4);
		e_call(size == 4 ? (const void *)sj_wr32 : size == 2 ? (const void *)sj_wr16 : (const void *)sj_wr8);
		const int f = SJ_RCF ? 0 : 10;
		if (f)
			e_mov(10, 0);
		e_ldr(5, COFS(icount));
		if (SJ_RCF)
			e_flag_set(f);
		e_sentinel(f);
		E(0xe8bd8008u);   // pop {r3, pc}
	}
	// SR_TP*: e_tpen's cold path (r12 the return; r0-r3 clobbered; a hit of the other way: cmp r5, #0)
	// (OPT2_TPX: cache_gen and the costs from r7 = c->rd with a negative offset, the class test in 2)
	const int tpx = SJ_OPT2(OPT2_TPX) && SJ_TPR && SJ_R9;
	// (lw 4-9, OPT2_TPC with OPT2_TPX: SR_TPLR* / SR_TPFR*, the address in r6, r8 or r10)
	for (int lw = 0; lw < (tpx ? 10 : 4); lw++) {   // (lw >> 1: SR_TPL*, the return in lr)
		const int w = lw & 1;
		const uint32_t ret = lw >> 1 ? 0xe12fff1eu : 0xe12fff1cu;   // bx lr / bx r12
		const uint32_t R = lw < 4 ? 11u : lw < 6 ? 6u : lw < 8 ? 8u : 10u;   // (the address's register)
		uint32_t co = 0;
		if (lw >> 1) {   // (SR_TPF*: icount < 0 after the count-off, the tag not tested: back at once, lt and cs)
			s_sr_at[(lw < 4 ? SR_TPF0 : SR_TPFR0 + lw - 4) + w * (lw < 4)] = s_n;
			E(0xe3550000u);                      // cmp r5, #0
			E(0xb12fff1eu);                      // bxlt lr
		} else {   // (SR_TPFX*, OPT2_TPFC: the same with r12)
			s_sr_at[SR_TPFX0 + w] = s_n;
			E(0xe3550000u);                      // cmp r5, #0
			E(0xb12fff1cu);                      // bxlt r12
		}
		s_sr_at[lw >= 4 ? SR_TPLR0 + lw - 4 : (lw >> 1 ? SR_TPL0 : SR_TP0) + w] = s_n;
		if (SJ_TPR)   // (OPT_TPR: r1 = the set, from the check)
			E(0xe0893281u);                      // add r3, r9, r1, lsl #5
		E(0xe1a01220u | R);                      // lsr r1, r11, #4
		if (tpx && SJ_OPT2(OPT2_TPR2)) {   // (OPT2_TPR2: r2 the way used last, as the check loaded it)
			E(0xe5930008u);                      // ldr r0, [r3, #8] (the other way)
			E(0xe1500001u);                      // cmp r0, r1
			const unsigned miss2 = e_bcond(0x1); // bne
			E(0xe5831000u);                      // str r1, [r3]
			E(0xe5832008u);                      // str r2, [r3, #8]
			e_inc_gen7();
			E(0xe3550000u);                      // cmp r5, #0
			E(ret);                              // bx r12 (bx lr)
			e_patch(miss2);
			E(0xe20004a0u | R << 16);            // and r0, r11, #0xa0000000
			E(0xe35004a0u);                      // cmp r0, #0xa0000000
			const unsigned unc2 = e_bcond(0x0);  // beq: not cacheable
			E(0xe5831000u);                      // str r1, [r3]
			E(0xe5832008u);                      // str r2, [r3, #8]
			e_inc_gen7();
			e_patch(unc2);
			if (!w) {   // (OPT2_TPX's cost words below r7)
				E(0xe1e00d20u | R);              // mvn r0, r11, lsr #26
				E(0xe7970100u);                  // ldr r0, [r7, r0, lsl #2]
			} else {
				E(0xe1a00d20u | R);              // lsr r0, r11, #26
				E(0xe2473c02u);                  // sub r3, r7, #512
				E(0xe7930100u);                  // ldr r0, [r3, r0, lsl #2]
			}
			E(0xe0555000u);                      // subs r5, r5, r0
			E(ret);
			continue;
		}
		if (!SJ_TPR) {
			E(ubfx(2, 11, 4, 9));
			if (SJ_R9)
				E(0xe0893282u);                  // add r3, r9, r2, lsl #5
			else {   // (r4 + the offset of cs: the routines are the same for every CPU)
				e_imm(3, COFS(cs));
				E(0xe0833004u);                  // add r3, r3, r4
				E(0xe0833282u);                  // add r3, r3, r2, lsl #5
			}
		}
		E(0xe5930000u | co);                     // ldr r0, [r3, #co]
		E(0xe5932000u | (co + 8));               // ldr r2, [r3, #co + 8] (the other way)
		E(0xe1520001u);                          // cmp r2, r1
		const unsigned miss = e_bcond(0x1);      // bne
		E(0xe5831000u | co);                     // str r1, [r3, #co]
		E(0xe5830000u | (co + 8));               // str r0, [r3, #co + 8]
		if (tpx)
			e_inc_gen7();
		else
			e_inc_r4(COFS(cache_gen));
		E(0xe3550000u);                          // cmp r5, #0
		E(ret);                                  // bx r12 (bx lr)
		e_patch(miss);
		if (tpx) {   // (cacheable: not a >> 29 == 5 or 7, i.e. bits 31 and 29 not both set)
			E(0xe20024a0u | R << 16);            // and r2, r11, #0xa0000000
			E(0xe35204a0u);                      // cmp r2, #0xa0000000
		} else if (SJ_TPR) {   // (r1, the line, kept: the class test in r2)
			E(0xe1a02eabu);                      // lsr r2, r11, #29
			E(0xe3520005u);                      // cmp r2, #5
			E(0x13520007u);                      // cmpne r2, #7
		} else
			e_cacheable(11);
		const unsigned unc = e_bcond(0x0);       // beq: not cacheable
		if (!SJ_TPR)
			E(0xe1a0122bu);                      // lsr r1, r11, #4
		E(0xe5831000u | co);                     // str r1, [r3, #co]
		E(0xe5830000u | (co + 8));               // str r0, [r3, #co + 8]
		if (tpx)
			e_inc_gen7();
		else
			e_inc_r4(COFS(cache_gen));
		e_patch(unc);
		if (tpx && !w) {   // (OPT2_TPX: tcr32[63 - k] at rd - 4 - 4 * k)
			E(0xe1e00d20u | R);                  // mvn r0, r11, lsr #26
			E(0xe7970100u);                      // ldr r0, [r7, r0, lsl #2]
		} else if (tpx) {   // (tcw32 at rd - 512)
			E(0xe1a00d20u | R);                  // lsr r0, r11, #26
			E(0xe2473c02u);                      // sub r3, r7, #512
			E(0xe7930100u);                      // ldr r0, [r3, r0, lsl #2]
		} else if (SJ_TPR) {   // (tcost[w][r11 >> 26] through r4 + an offset in r3)
			e_imm(3, COFS(tcost[w]));
			E(0xe1a00d2bu);                      // lsr r0, r11, #26
			E(0xe0833080u);                      // add r3, r3, r0, lsl #1
			E(0xe19400b3u);                      // ldrh r0, [r4, r3]
		} else {
			e_r4ofs(3, COFS(tcost[w]));
			E(0xe1a00d2bu);                      // lsr r0, r11, #26
			E(0xe0833080u);                      // add r3, r3, r0, lsl #1
			E(0xe1d300b0u);                      // ldrh r0, [r3]
		}
		E(0xe0555000u);                          // subs r5, r5, r0
		E(ret);                                  // bx r12 (bx lr)
	}
	// (OPT2_SHD) SR_TPS*: SR_TP* (OPT2_TPR2's: r1 the set, r2 the way used last as the check loaded them) for the
	// checks on the tag array (OPT_KTAG, OPT_BURST, the master's paths), the shadow's lines away where the way used
	// last changes (ADR-405: shorter than SR_SHT*, which finds the set itself)
	for (int k = 0; tpx && SJ_OPT2(OPT2_TPR2) && k < 4; k++) {
		const int w = k & 1;
		const uint32_t ret = k >> 1 ? 0xe12fff1eu : 0xe12fff1cu;   // bx lr / bx r12
		s_sr_at[SR_TPS0 + k] = s_n;
		E(0xe0893281u);                          // add r3, r9, r1, lsl #5
		E(0xe1a0122bu);                          // lsr r1, r11, #4
		E(0xe5930008u);                          // ldr r0, [r3, #8] (the other way)
		E(0xe1500001u);                          // cmp r0, r1
		const unsigned miss2 = e_bcond(0x1);     // bne
		E(0xe5831000u);                          // str r1, [r3]
		E(0xe5832008u);                          // str r2, [r3, #8]
		E(0xe3e00000u);                          // mvn r0, #0
		E(0xe5830010u);                          // str r0, [r3, #16] (the shadow's lines away)
		E(0xe5830018u);                          // str r0, [r3, #24]
		e_inc_gen7();
		E(0xe3550000u);                          // cmp r5, #0
		E(ret);
		e_patch(miss2);
		E(0xe20b04a0u);                          // and r0, r11, #0xa0000000
		E(0xe35004a0u);                          // cmp r0, #0xa0000000
		const unsigned unc2 = e_bcond(0x0);      // beq: not cacheable
		E(0xe5831000u);                          // str r1, [r3]
		E(0xe5832008u);                          // str r2, [r3, #8]
		E(0xe3e00000u);                          // mvn r0, #0
		E(0xe5830010u);                          // str r0, [r3, #16]
		E(0xe5830018u);                          // str r0, [r3, #24]
		e_inc_gen7();
		e_patch(unc2);
		if (!w) {
			E(0xe1e00d2bu);                      // mvn r0, r11, lsr #26
			E(0xe7970100u);                      // ldr r0, [r7, r0, lsl #2]
		} else {
			E(0xe1a00d2bu);                      // lsr r0, r11, #26
			E(0xe2473c02u);                      // sub r3, r7, #512
			E(0xe7930100u);                      // ldr r0, [r3, r0, lsl #2]
		}
		E(0xe0555000u);                          // subs r5, r5, r0
		E(ret);
	}
	// (OPT2_SHD) SR_SHX* (r11 the address, r0 its set's record in cs as the hot check left it; r0-r3 clobbered, lr /
	// r12 the return): a plain page (a <= 0xdf000000 and an entry for the side): r3 = host - guest of its page, the
	// calibrated model's penalty off r5 (as tpenalty), and the line (now its set's way used last) in the shadow for
	// the side, and for the other side too when its table has the same entry (ADR-405: a read then a write of a line,
	// or the reverse, no second trip); ge / lt as r5 with cs; else cc at once, nothing done. SR_SHT*: the model only
	// (the shadow's lines away when the way used last changed), flags as subs r5; it finds the record itself
	for (int k = 0; k < 8; k++) {
		const int w = (k >> 1) & 1, sht = k >= 4;
		const uint32_t ret = k & 1 ? 0xe12fff1cu : 0xe12fff1eu;   // bx r12 / bx lr
		s_sr_at[(sht ? SR_SHT0 : SR_SHX0) + (k & 3)] = s_n;
		unsigned unc;
		if (!sht) {
			E(ubfx(2, 11, 12, 17));
			if (w)
				E(0xe2822802u);                  // add r2, r2, #0x20000 (the write table)
			E(0xe7973102u);                      // ldr r3, [r7, r2, lsl #2]
			E(0xe27b14dfu);                      // rsbs r1, r11, #0xdf000000
			E(0x23530001u);                      // cmpcs r3, #1
			E(ret ^ 0xd0000000u);                // bxcc (cc: no plain page)
			E(0xe1a0162bu);                      // lsr r1, r11, #12
			E(0xe0433601u);                      // sub r3, r3, r1, lsl #12 (host - guest)
			E(0xe31b0102u);                      // tst r11, #0x80000000
			E(0x131b0202u);                      // tstne r11, #0x20000000 (ne: P2 or above, not cacheable)
			unc = e_bcond(0x1);                  // bne
			E(0xe2222802u);                      // eor r2, r2, #0x20000 (the other side's table)
			E(0xe7972102u);                      // ldr r2, [r7, r2, lsl #2]
			E(0xe0422601u);                      // sub r2, r2, r1, lsl #12 (the other side's: r3 when the same entry)
			E(0xe5901000u);                      // ldr r1, [r0] (the way used last)
			E(0xe151022bu);                      // cmp r1, r11, lsr #4
		} else {
			E(ubfx(0, 11, 4, 9));                // r0 = the set
			E(0xe0890280u);                      // add r0, r9, r0, lsl #5 (its record)
			E(0xe5901000u);                      // ldr r1, [r0] (the way used last)
			E(0xe151022bu);                      // cmp r1, r11, lsr #4
			const unsigned nm = e_bcond(0x1);    // bne
			E(0xe3550000u);                      // cmp r5, #0
			E(ret);
			e_patch(nm);
			E(0xe31b0102u);                      // tst r11, #0x80000000
			E(0x131b0202u);                      // tstne r11, #0x20000000 (ne: P2 or above, not cacheable)
			unc = e_bcond(0x1);                  // bne
		}
		// (!sht: twice, eq the line the way used last already, then after the model's change)
		for (int pass = sht; pass < 2; pass++) {
			if (pass) {   // (the two ways swap, or the line in and the older out: the miss's cost)
				E(0xe5901008u);                  // ldr r1, [r0, #8] (the other way)
				E(0xe151022bu);                  // cmp r1, r11, lsr #4 (ne: a miss)
				E(0xe5901000u);                  // ldr r1, [r0]
				E(0xe5801008u);                  // str r1, [r0, #8]
				E(0xe1a0122bu);                  // lsr r1, r11, #4
				E(0xe5801000u);                  // str r1, [r0]
				if (!w) {   // (OPT2_TPX's cost words below r7)
					E(0x11e01d2bu);              // mvnne r1, r11, lsr #26
					E(0x17971101u);              // ldrne r1, [r7, r1, lsl #2]
				} else {
					E(0x11a01d2bu);              // lsrne r1, r11, #26
					E(0x10871101u);              // addne r1, r7, r1, lsl #2
					E(0x15111200u);              // ldrne r1, [r1, #-512]
				}
				E(0x10455001u);                  // subne r5, r5, r1
				E(0xe5171000u | 516u);           // ldr r1, [r7, #-516] (cache_gen)
				E(0xe2811001u);                  // add r1, r1, #1
				E(0xe5071000u | 516u);           // str r1, [r7, #-516]
				if (sht) {
					E(0xe3e01000u);              // mvn r1, #0
					E(0xe5801010u);              // str r1, [r0, #16] (the shadow's lines away)
					E(0xe5801018u);              // str r1, [r0, #24]
					E(0xe3550000u);              // cmp r5, #0
					E(ret);
					break;
				}
			}
			const unsigned nm = pass ? 0 : e_bcond(0x1);   // (bne)
			E(0xe1520003u);                      // cmp r2, r3
			E(0xe1a0222bu);                      // lsr r2, r11, #4 (the line)
			E(0xe1c021f0u | (uint32_t)w << 3);   // strd r2, r3, [r0, #16 + 8 * w]
			E(0x13e02000u);                      // mvnne r2, #0 (the other side: the line when the same entry, else none)
			E(0xe1c021f0u | (uint32_t)(w ^ 1) << 3);   // strd r2, r3, [r0, #16 + 8 * (w ^ 1)]
			E(0xe3550000u);                      // cmp r5, #0
			E(ret);
			if (!pass)
				e_patch(nm);
		}
		e_patch(unc);
		if (!w) {
			E(0xe1e01d2bu);                      // mvn r1, r11, lsr #26
			E(0xe7971101u);                      // ldr r1, [r7, r1, lsl #2]
		} else {
			E(0xe1a01d2bu);                      // lsr r1, r11, #26
			E(0xe0871101u);                      // add r1, r7, r1, lsl #2
			E(0xe5111200u);                      // ldr r1, [r1, #-512]
		}
		if (sht)
			E(0xe0555001u);                      // subs r5, r5, r1
		else {
			E(0xe0455001u);                      // sub r5, r5, r1
			E(0xe3550000u);                      // cmp r5, #0 (cs)
		}
		E(ret);
	}
	// the update points' exits (bl, [next]; the dirty registers written back): r0 = the flag; X: the slice's end (r6 as
	// it is, code 0) or the interrupt's exit (r6 = 0, code 2); Y: on (r6 = 0, code 1) or the interrupt's
	unsigned toX[4], toY[2], nX = 0, nY = 0;
	for (int g = 0; g < 4; g++) {
		s_sr_at[SR_G2 + 2 * g] = s_n;
		E(0xe59e0000u);                          // ldr r0, [lr] (next)
		e_str(0, COFS(pc));
		s_sr_at[SR_G2 + 2 * g + 1] = s_n;
		if (SJ_RCF) {
			e_imm(12, (uint32_t)(uintptr_t)&s_sj_irqf);
			E(0xe59c0000u);                      // ldr r0, [r12]
		} else
			e_mov(0, 10);
		if (g == 0) {   // (G2: XK_SPLIT2's stub)
			E(0xe3500000u);                      // cmp r0, #0
			toX[nX++] = e_bcond(0x0);            // beq X
			e_imm(12, (uint32_t)(uintptr_t)&s_sj_stash);
			E(0xe59cc000u);                      // ldr r12, [r12]
			E(0xe2455103u);                      // sub r5, r5, #0xc0000000
			E(0xe085500cu);                      // add r5, r5, r12
		}
		if (g <= 1) {   // (G1: XK_SPLIT's)
			E(0xe3550000u);                      // cmp r5, #0
			toX[nX++] = e_bcond(0xb);            // blt X
			toY[nY++] = e_bcond(0xe);            // b Y
		} else if (g == 2)   // (SQ)
			toX[nX++] = e_bcond(0xe);
		else {   // (EQ: r6 as the stub set it)
			E(0xe3100001u);                      // tst r0, #1
			E(0x13a01002u);                      // movne r1, #2
			E(0x03a01001u);                      // moveq r1, #1
			e_btail(tail);
		}
	}
	for (unsigned j = 0; j < nY; j++)
		e_patch(toY[j]);
	E(0xe3100001u);                              // tst r0, #1
	E(0xe3a06000u);                              // mov r6, #0
	E(0x13a01002u);                              // movne r1, #2
	E(0x03a01001u);                              // moveq r1, #1
	e_btail(tail);
	for (unsigned j = 0; j < nX; j++)
		e_patch(toX[j]);
	E(0xe3100001u);                              // tst r0, #1
	E(0x13a06000u);                              // movne r6, #0
	E(0x13a01002u);                              // movne r1, #2
	E(0x03a01000u);                              // moveq r1, #0
	e_btail(tail);
}

/* (ADR-185) the tables given back at the game's end (sh3_release): made at the first run, they sat above the board's
   buffers for the app's life, and the next game's 64 MB VRAM block did not fit in the hole those left (ddpdfk after
   espgal2: out of memory on the Vita). The code memory stays (the frontend's one block); its shared routines are made
   again at the next first run, as they are the first time */
static void sj_release(void)
{
	sj_forget();
	free(s_sj_tab); s_sj_tab = NULL;
	free(s_sj_next); s_sj_next = NULL;
	free(s_sj_buf); s_sj_buf = NULL;
	free(s_sj_bits); s_sj_bits = NULL;
	free(s_sj_dtab); s_sj_dtab = NULL;
	free(s_sj_hot); s_sj_hot = NULL;
	free(s_sj_ds); s_sj_ds = NULL;
	free(s_sj_pslot); s_sj_pslot = NULL;
}

static int sj_code_init(void)
{
	if (s_sj_code && s_sj_tab)
		return 1;
	if (s_sj_nocode)
		return 0;
	for (unsigned sz = 14u << 20; sz >= (2u << 20) && !s_sj_code; sz -= 2u << 20) {   // (14 MB down to 2: the board's only JIT)
		s_sj_code = (uint32_t *)rbx_jit_alloc(sz);
		s_sj_size = sz / 4;
	}
	s_sj_tab = calloc(1u << SJ_TAB_BITS, sizeof(*s_sj_tab));
	s_sj_next = calloc(1u << SJ_TAB_BITS, 1);
	s_sj_buf = calloc(SJ_BUF, 4);
	s_sj_bits = calloc(SJ_MAXP, sizeof(*s_sj_bits));
	s_sj_dtab = calloc(1u << SJ_DT_BITS, sizeof(*s_sj_dtab));
	if (!s_sj_hotb)
		s_sj_hotb = SJ_OPT(OPT_HOT) ? SJ_HOT_BITS2 : SJ_HOT_BITS;
	if (!s_sj_hotn)
		s_sj_hotn = SJ_OPT(OPT_HOT) ? SJ_HOT_N2 : SJ_HOT_N;
	s_sj_hot = calloc(1u << s_sj_hotb, sizeof(*s_sj_hot));
	s_sj_ds = calloc(SJ_DS_N, sizeof(*s_sj_ds));   // (none: OPT_DSITE off)
	if (!s_sj_pslot)
		s_sj_pslot = calloc(SH3_PAGES, sizeof(*s_sj_pslot));
	if (!s_sj_code || !s_sj_tab || !s_sj_next || !s_sj_buf || !s_sj_bits || !s_sj_pslot || !s_sj_dtab || !s_sj_hot) {
		s_sj_nocode = 1;
		s_sj_code = NULL;
		return 0;
	}
	rbx_log("sh3 jit: %u KB of code memory at %p", s_sj_size / 256, (void *)s_sj_code);
	if (s_sj_catf[0] && !s_sj_cat) {   // (RBX_SH3_JITCAT)
		s_sj_cat = calloc(s_sj_size, 1);
		if (s_sj_cat)
			atexit(sj_cat_dump);
	}
	// (ADR-185: made again after a game, the routines start from the translator's state of a fresh start, not from
	// what the last block left: its register cache (s_rc, dirty registers) made SR_EXIT store them, and the next game
	// ran wrong)
	s_rc = 0;
	s_rcl = s_rcd = 0;
	s_kmask = 0;
	memset(s_kv, 0, sizeof(s_kv));
	memset(s_rch, 0, sizeof(s_rch));
	s_tpos = s_tcond = 0;
	s_r0pc = 0;
	s_ta = 11;
	s_tapost = 0;
	s_fuse_ok = s_fused = s_fdyn = 0;
	s_fcost = s_fnext = 0;
	s_pend = 0;
	s_pdyn = s_r10 = s_dyn = 0;
	s_sj_inslot = 0;
	s_litv = s_bpg = 0;
	s_bram = s_lit_done = 0;
	s_nlit = s_nmark = 0;
	s_nx = s_nsite = s_nbl = 0;
	s_full = 0;
	s_cold_base = 0;
	s_sj_entry = 0;
	// SR_EXIT (bl, then the words next, code): c->pc = next; SR_EXITD (bl, then code): c->pc as it is. Both:
	// c->icount = r5, c->jpend = r6, s_sj_xlr = lr (the chain slot before the bl), return code
	e_bufs_reset();
	s_sr_at[SR_EXIT] = s_n;
	E(0xe89e0003u);   // ldm lr, {r0, r1}
	e_str(0, COFS(pc));
	const unsigned b = e_bcond(0xe);
	s_sr_at[SR_EXITD] = s_n;
	E(0xe59e1000u);   // ldr r1, [lr]
	e_patch(b);
	const unsigned tail = s_n;   // (OPT_SHR's routines end here, r1 = the code)
	e_str(5, COFS(icount));
	E(0xe284ca00u | ((COFS(jpend) >> 12) & 0xf));   // add r12, r4, #hi
	E(0xe58c6000u | (COFS(jpend) & 0xfff));         // str r6, [r12, #lo]
	e_imm(2, (uint32_t)(uintptr_t)&s_sj_xlr);
	E(0xe582e000u);   // str lr, [r2]
	E(0xe1a00001u);   // mov r0, r1
	E(SJ_R9 ? 0xe8bd8ff8u : 0xe8bd8df0u);   // pop {r3-r11, pc} / pop {r4-r8, r10, r11, pc}
	// SR_DLOOK (bl, then code; OPT_DYN): the block at c->pc from s_sj_dtab entered where a chained jump enters (what
	// sj_run would do next: no interrupt to test, no slot, the blocks not flushed), else SR_EXITD
	s_sr_at[SR_DLOOK] = s_n;
	e_ldr(0, COFS(pc));
	e_imm2(1, (uint32_t)(uintptr_t)s_sj_dtab);
	E(0xe02026a0u);           // eor r2, r0, r0, lsr #13
	E(ubfx(2, 2, 1, SJ_DT_BITS));
	E(0xe0811182u);           // add r1, r1, r2, lsl #3
	E(0xe891000cu);           // ldm r1, {r2, r3}
	E(0xe1520000u);           // cmp r2, r0
	E(0x012fff13u);           // bxeq r3
	E(0xea000000u | ((s_sr_at[SR_EXITD] - s_n - 2) & 0x00ffffffu));   // b SR_EXITD
	// SR_DLOOK2 (OPT_DSITE: r0 = c->pc, r12 = the exit's slot): as SR_DLOOK, the block found kept in the slot
	s_sr_at[SR_DLOOK2] = s_n;
	e_imm2(1, (uint32_t)(uintptr_t)s_sj_dtab);
	E(0xe02026a0u);           // eor r2, r0, r0, lsr #13
	E(ubfx(2, 2, 1, SJ_DT_BITS));
	E(0xe0811182u);           // add r1, r1, r2, lsl #3
	E(0xe891000cu);           // ldm r1, {r2, r3}
	E(0xe1520000u);           // cmp r2, r0
	E(0x088c000cu);           // stmeq r12, {r2, r3}
	E(0x012fff13u);           // bxeq r3
	E(0xea000000u | ((s_sr_at[SR_EXITD] - s_n - 2) & 0x00ffffffu));   // b SR_EXITD
	// SR_DLOOK2Z (OPT2_DZ, r6 = 0): as SR_DLOOK2, the slot given the block's entry past its sub r5, r5, r6 (a block
	// counting the cycles from before off at its entry has no immediate-operand word (r6 = 0) before the table's entry)
	s_sr_at[SR_DLOOK2Z] = s_n;
	e_imm2(1, (uint32_t)(uintptr_t)s_sj_dtab);
	E(0xe02026a0u);           // eor r2, r0, r0, lsr #13
	E(ubfx(2, 2, 1, SJ_DT_BITS));
	E(0xe0811182u);           // add r1, r1, r2, lsl #3
	E(0xe891000cu);           // ldm r1, {r2, r3}
	E(0xe1520000u);           // cmp r2, r0
	E(0x1a000000u | ((s_sr_at[SR_EXITD] - s_n - 2) & 0x00ffffffu));   // bne SR_EXITD
	E(0xe5131004u);           // ldr r1, [r3, #-4]
	E(0xe3110402u);           // tst r1, #0x02000000 (an immediate operand: the r6 = 0)
	E(0x02833004u);           // addeq r3, r3, #4
	E(0xe88c000cu);           // stm r12, {r2, r3}
	E(0xe12fff13u);           // bx r3
	// SR_DPEN*, SR_UNC*, SR_APEN
	for (int w = 0; w < 2; w++) {
		s_sr_at[SR_DPEN0 + w] = s_n;
		E(0xe92d4008u);   // push {r3, lr}
		e_mov(0, 4);
		e_mov(1, 11);
		E(0xe3a02000u | (uint32_t)w);
		e_call((const void *)sj_dpen);
		E(0xe0455000u);   // sub r5, r5, r0
		E(0xe8bd8008u);   // pop {r3, pc}
		s_sr_at[SR_UNC0 + w] = s_n;
		if (sj_bus_fields_ok()) {
			unsigned toc[3];
			e_uncached(w, toc);
			E(0xe12fff1eu);   // bx lr
			for (int k = 0; k < 3; k++)   // (to SR_DPEN: a tail call)
				s_sj_buf[toc[k]] |= (s_sr_at[SR_DPEN0 + w] - toc[k] - 2) & 0x00ffffffu;
		} else
			E(0xea000000u | ((s_sr_at[SR_DPEN0 + w] - s_n - 2) & 0x00ffffffu));   // b SR_DPEN
	}
	s_sr_at[SR_APEN] = s_n;
	E(0xe92d4008u);
	e_mov(1, 0);
	e_mov(0, 4);
	E(0xe3a02000u);
	e_call((const void *)sj_apen);
	E(0xe0455000u);
	E(0xe8bd8008u);
	s_sr_gen = 1;   // (SR_DP* / SR_IC: the code the blocks have inline, made once to check it can be made)
	for (int w = 0; w < 2; w++) {
		s_sr_at[SR_DP0 + w] = s_n;
		e_dpen_sr(w);
	}
	s_sr_at[SR_IC] = s_n;
	s_sr_ic_ok = 0;
	e_ipen_sr();
	s_sr_gen = 0;
	s_shr = 0;
	if (SJ_OPT(OPT_SHR)) {
		sj_gen_shared(tail);
		s_shr = 1;
	}
	s_sj_srw = s_n;
	if (s_sj_prof)   // (RBX_SH3_JITPROF: where the shared routines are, words from the code memory's start)
		for (int k = 0; k < SR_N; k++)
			rbx_log("sh3 jit: shared routine %d at word %u", k, s_sr_at[k]);
	rbx_jit_write_begin();
	memcpy(s_sj_code, s_sj_buf, s_n * 4);
	rbx_jit_write_end(s_sj_code, s_n * 4);
	s_sj_used = s_sj_srw;
	s_sj_dt_empty = (uint32_t)(uintptr_t)(s_sj_code + s_sr_at[SR_EXITD]);
	sj_tables_clear();
	return 1;
}
static inline void sj_dt_set(uint32_t pc, sj_fn f)
{
	struct sj_dent *const d = &s_sj_dtab[sj_dt_idx(pc)];
	d->pc = pc;
	const uint32_t *t = (const uint32_t *)(void *)f + s_sj_entry;
	d->entry = (uint32_t)(uintptr_t)(t + (SJ_OPT2(OPT2_EPEND) && *t == SJ_W_R6Z));   // (OPT2_EPEND: past the r6 = 0)
}

// (RBX_SH3_JITCAT=file, testing) the code words' kinds (s_sj_cat, by word of the code memory) and the blocks made
// ({word, words, pc, guest instructions}), written at exit: "SJCT", the code's address, its words, the shared
// routines' words, flushes, blocks; the kinds (the shared routines' by routine); the blocks
static uint32_t (*s_sj_catb)[4], s_sj_ncatb, s_sj_catbcap;
static void sj_cat_block(sj_fn f, uint32_t pc, unsigned words, unsigned n)
{
	if (!s_sj_cat)
		return;
	if (s_sj_ncatb == s_sj_catbcap) {
		const uint32_t cap = s_sj_catbcap ? s_sj_catbcap * 2 : 4096;
		void *p = realloc(s_sj_catb, cap * sizeof(*s_sj_catb));
		if (!p)
			return;
		s_sj_catb = p;
		s_sj_catbcap = cap;
	}
	uint32_t *const b = s_sj_catb[s_sj_ncatb++];
	b[0] = (uint32_t)((const uint32_t *)(const void *)f - s_sj_code);
	b[1] = words;
	b[2] = pc;
	b[3] = n;
}
static uint8_t sj_cat_sr(int k)   // (a shared routine's kind)
{
	if (k == SR_EXIT || k == SR_EXITD || k == SR_DLOOK || k == SR_DLOOK2 || k == SR_DLOOK2Z || (k >= SR_G2 && k <= SR_EQD))
		return SC_EXIT;
	if (k >= SR_RD0 && k < SR_TP0)
		return SC_MEM;
	return SC_TAG;
}
static void sj_cat_dump(void)
{
	FILE *f = s_sj_cat ? fopen(s_sj_catf, "wb") : NULL;
	if (!f)
		return;
	for (unsigned w = 0; w < s_sj_srw; w++) {
		int best = -1;
		for (int k = 0; k < SR_N; k++)
			if (s_sr_at[k] <= w && (best < 0 || s_sr_at[k] > s_sr_at[best]))
				best = k;
		s_sj_cat[w] = best < 0 ? SC_NONE : (uint8_t)(sj_cat_sr(best) | 0x80u);
	}
	const uint32_t hd[6] = { 0x54434a53u, (uint32_t)(uintptr_t)s_sj_code, s_sj_size, s_sj_srw, (uint32_t)s_sj_nflush,
	                         s_sj_ncatb };
	fwrite(hd, 4, 6, f);
	fwrite(s_sj_cat, 1, s_sj_size, f);
	if (s_sj_ncatb)
		fwrite(s_sj_catb, sizeof(*s_sj_catb), s_sj_ncatb, f);
	fclose(f);
}

// (OPT_SPLIT) a branch word's offset moved by d words
static inline uint32_t sj_rebranch(uint32_t w, int32_t d)
{
	return (w & 0xff000000u) | ((w + (uint32_t)d) & 0x00ffffffu);
}
static sj_fn sj_install(void)
{
	// (OPT_SPLIT: the hot code and the exits from the code memory's start up, the cold code from its end down; not
	// with RBX_SH3_JITDUMP, whose files have a block in one piece)
	const int split = SJ_OPT(OPT_SPLIT) && !s_sj_dump;
	const unsigned hn = split ? s_cold_base : s_n, cn = s_n - hn;
	// (OPT2_ALIGN: the chained entry at a cache line's start, the words before it not run)
	const unsigned pad = SJ_OPT2(OPT2_ALIGN) ? (unsigned)(-(uintptr_t)(s_sj_code + s_sj_used + s_sj_entry) >> 2 & 7) : 0;
	if (s_sj_used + pad + hn + cn > s_sj_cend) {   // (full: everything again)
		rbx_log("sh3 jit: code memory full, cleared (%u blocks)", (unsigned)s_sj_nb);
		s_sj_nfull++;
		sj_flush(s_sj_cpu);
		return NULL;
	}
	s_sj_used += pad;
	uint32_t *dst = s_sj_code + s_sj_used;
	const unsigned cpos = s_sj_cend - cn;   // (the cold code's first word)
	if (cn) {   // (the branches between the two parts: e_cold_append made them for the cold code right after)
		const int32_t d = (int32_t)cpos - (int32_t)(s_sj_used + hn);
		for (unsigned k = 0; k < s_nhx; k++)
			s_sj_buf[s_hx_at[k]] = sj_rebranch(s_sj_buf[s_hx_at[k]], d);
		for (unsigned k = 0; k < s_ncx; k++)
			s_sj_buf[hn + s_cx_at[k]] = sj_rebranch(s_sj_buf[hn + s_cx_at[k]], -d);
		for (unsigned k = 0; k < s_nsite; k++)
			if (s_site_at[k] >> 31) {
				const unsigned w = hn + (s_site_at[k] & 0x7fffffffu);
				s_sj_buf[w] = sj_rebranch(s_sj_buf[w], -d);
			}
	}
	for (unsigned k = 0; k < s_nbl; k++) {
		const unsigned at = s_bl_at[k] < hn ? s_sj_used + s_bl_at[k] : cpos + (s_bl_at[k] - hn);
		s_sj_buf[s_bl_at[k]] |= (s_sr_at[s_bl_to[k]] - at - 2) & 0x00ffffffu;
	}
	rbx_jit_write_begin();
	memcpy(dst, s_sj_buf, hn * 4);
	rbx_jit_write_end(dst, hn * 4);
	if (cn) {
		memcpy(s_sj_code + cpos, s_sj_buf + hn, cn * 4);
		rbx_jit_write_end(s_sj_code + cpos, cn * 4);
		s_sj_cend = cpos;
	}
	if (s_sj_cat) {   // (RBX_SH3_JITCAT: the words' kinds)
		memcpy(s_sj_cat + s_sj_used, s_hcat, hn);
		if (cn)
			memcpy(s_sj_cat + cpos, s_hcat + hn, cn);
	}
	s_sj_used += hn;
	return (sj_fn)(void *)dst;
}

// (RBX_SH3_JITSTAT: why blocks are made: 0 a pc never made, 1 one made before and dropped from s_sj_tab (its way
// taken by another), 2 one made before a flush, 3 made again after a failed make (NULL), 4 SJ_NONE; the blocks
// dropped from s_sj_tab; the makes by time (2^27 cycles); 5 made after a failed make)
static uint64_t s_sj_bwhy[6], s_sj_bevict, s_sj_btime[64];
// (and by the way there: 0 sj_run's start, 1 the interpreter, 2 a block's exit to a register's address, 3 its
// chainable exit, 4 its other exit, 5 as 2 at SPC: an RTE)
static uint64_t s_sj_bus;   // (the makes' time, us)
static uint64_t s_sj_bvia[6], s_sj_ivia[6];   // (the interpreter's runs for no block by the same; 0 also: not for that)
static unsigned s_sj_via;
static struct sj_seen { uint32_t pc; uint8_t st; } *s_sj_seen;   // (st: 1 made, 2 dropped from the table, 3 flushed, 4 failed)
static struct sj_seen *sj_seen_at(uint32_t pc)
{
	if (!s_sj_seen)
		s_sj_seen = calloc(1u << 18, sizeof(*s_sj_seen));
	if (!s_sj_seen)
		return NULL;
	for (uint32_t h = (pc * 2654435761u) >> 14, k = 0; k < 256; k++, h = (h + 1) & ((1u << 18) - 1))
		if (s_sj_seen[h].pc == pc || !s_sj_seen[h].pc) {
			s_sj_seen[h].pc = pc;
			return &s_sj_seen[h];
		}
	return NULL;
}
static void sj_seen_flush(void)   // (every block made so far: 3)
{
	if (s_sj_seen)
		for (uint32_t h = 0; h < (1u << 18); h++)
			if (s_sj_seen[h].st)
				s_sj_seen[h].st = 3;
}

static inline sj_fn sj_find(sh3_t *c, uint32_t pc)
{
	const unsigned i = ((pc >> 1) ^ (pc >> 15)) & ((1u << SJ_TAB_BITS) - 1);
	for (int w = 0; w < 4; w++)
		if (s_sj_tab[i][w].pc == pc && s_sj_tab[i][w].fn) {
			const sj_fn f = s_sj_tab[i][w].fn;
			if (f == SJ_NONE)
				return NULL;
			if (SJ_OPT(OPT_DYN) && s_sj_dtab[sj_dt_idx(pc)].pc != pc)
				sj_dt_set(pc, f);
			return f;
		}
	// (a block only where the flow came a few times: interrupts return to any pc, one block each would fill the
	// code memory)
	const unsigned hi = ((pc >> 1) * 2654435761u) >> (32 - s_sj_hotb);
	struct sj_hot *hc = &s_sj_hot[hi];
	if (hc->pc != pc) {
		if (SJ_OPT2(OPT2_HDEC)) {   // (two ways: the pc's, else the one with fewer visits, taken at 1 or less)
			struct sj_hot *const h2 = &s_sj_hot[hi ^ 1];
			if (h2->pc == pc)
				hc = h2;
			else {
				if (h2->n < hc->n)
					hc = h2;
				if (hc->n > 1) {
					hc->n--;
					return NULL;
				}
				hc->pc = pc;
				hc->n = 0;
			}
		} else {
			hc->pc = pc;
			hc->n = 0;
		}
	}
	if (++hc->n < ((s_apx & APX_LONG) && !c->exact ? s_sj_hotn * 4 : s_sj_hotn))   // (ADR-413 APX_LONG: more samples)
		return NULL;
	rbx_prof_set(SH3_PA_COMPILE);   // (sj_run's mark again after)
	const uint64_t nf0 = s_sj_nflush, bt0 = s_sj_stat ? sj_now_us() : 0;
	const sj_fn f = sj_build(c, pc);
	if (s_sj_stat)
		s_sj_bus += sj_now_us() - bt0;
	rbx_prof_set(SH3_PA_RUN);
	if (s_sj_stat) {
		struct sj_seen *const sn = sj_seen_at(pc);
		const unsigned why = !f ? 3 : f == SJ_NONE ? 4 : !sn || !sn->st ? 0 : sn->st == 2 ? 1 : sn->st == 3 ? 2 : 5;
		s_sj_bwhy[why]++;
		s_sj_btime[(uint64_t)now_cycles(c) >> 27 & 63]++;
		s_sj_bvia[s_sj_via == 2 && pc == c->spc ? 5 : s_sj_via]++;
		if (sn && s_sj_nflush == nf0)
			sn->st = !f ? 4 : 1;
	}
	if (!f)
		return NULL;
	if (SJ_OPT2(OPT2_HREL) && hc->pc == pc) {   // (OPT2_HREL: the visit slot free for another pc)
		hc->pc = 0;
		hc->n = 0;
	}
	const unsigned w = s_sj_next[i]++ & 3;
	if (s_sj_stat && s_sj_tab[i][w].fn && s_sj_tab[i][w].fn != SJ_NONE && s_sj_tab[i][w].pc != pc) {
		s_sj_bevict++;
		struct sj_seen *const so = sj_seen_at(s_sj_tab[i][w].pc);
		if (so && so->st == 1)
			so->st = 2;
	}
	s_sj_tab[i][w].pc = pc;
	s_sj_tab[i][w].fn = f;
	if (f == SJ_NONE)
		return NULL;
	if (SJ_OPT(OPT_DYN))
		sj_dt_set(pc, f);
	return f;
}

// the slot of the last exit made a jump into f (after its e_begin: the registers are the same in every block)
static void sj_chain(sj_fn f)
{
	uint32_t *slot = s_sj_slot;
	s_sj_slot = NULL;
	if (*slot != 0xe1a00000u)
		return;
	const uint32_t *t = (const uint32_t *)(void *)f + s_sj_entry;
	if (SJ_OPT2(OPT2_EPEND)) {   // (the block's entry word: sub r5, r5, r6 or r6 = 0, sj_eag_end)
		if (slot[-1] == SJ_W_R6Z) {   // (none gathered: past the sub; and the stub's r6 = 0 when the block needs no r6)
			if (*t == SJ_W_SUB56 && t[-1] == SJ_W_NOP)
				slot--;
			t++;
		} else
			t += *t == SJ_W_R6Z;
	}
	rbx_jit_write_begin();
	*slot = 0xea000000u | ((uint32_t)(t - slot - 2) & 0x00ffffffu);
	rbx_jit_write_end(slot, 4);
}

// (RBX_SH3_JITSTAT: where the interpreter runs from, and why)
static struct { uint32_t pc, n, why, op; uint64_t cyc; } s_sj_ipc[1024];
static uint64_t s_sj_iw[5], s_sj_iwc[5];
// (RBX_SH3_JITSTAT: the interpreter's entries by why: no block, delay, test_irq, no blocks, after a block exit 2; the
// pcs it took with no block, the table made with the stats on)
static struct sj_nbh { uint32_t pc, n, none, other, op; } *s_sj_nbh __attribute__((section(".rbx_keep")));   // (RBX_KEEP, ADR-210)
static unsigned sj_stat_pc(sh3_t *c, int from_block)   // (the entry's index, 1024 = none; cyc: the run's cycles)
{
	const uint32_t pc = c->pc, why = from_block ? 3 : c->delay ? 1 : c->test_irq ? 2 : 0;
	const unsigned i = ((pc >> 1) * 2654435761u) >> 22;
	if (s_sj_ipc[i].pc != pc || s_sj_ipc[i].why != why) {
		if (s_sj_ipc[i].n > 16) { s_sj_ipc[i].n--; return 1024; }
		s_sj_ipc[i].pc = pc; s_sj_ipc[i].why = why; s_sj_ipc[i].n = 0; s_sj_ipc[i].cyc = 0;
		const uint32_t pg = PAGE(pc & SH34_AM);
		const uint8_t *p = pc < 0xe0000000u ? c->rd[pg] : NULL;
		if (!p && pc < 0xe0000000u)   // (fetch_wr: the write entry's memory)
			p = s_sj_pslot && s_sj_pslot[pg] ? s_sj_host[s_sj_pslot[pg] - 1] : c->wr[pg];
		s_sj_ipc[i].op = p ? sj_op(p, pc) : 0;
	}
	s_sj_ipc[i].n++;
	return i;
}
static void sj_report(void)
{
	for (int k = 0; k < 16; k++) {
		int best = -1;
		for (int i = 0; i < 1024; i++)
			if (s_sj_ipc[i].n && (best < 0 || s_sj_ipc[i].n > s_sj_ipc[best].n))
				best = i;
		if (best < 0)
			break;
		const uint32_t pc = s_sj_ipc[best].pc;

		rbx_log("sh3 jit: interpreter from %08x (%s) %u times, op %04x, %llu cycles", pc, s_sj_ipc[best].why == 1 ? "slot" :
		        s_sj_ipc[best].why == 2 ? "irq" : s_sj_ipc[best].why == 3 ? "block exit" : "no block", s_sj_ipc[best].n,
		        s_sj_ipc[best].op, (unsigned long long)s_sj_ipc[best].cyc);
		s_sj_ipc[best].n = 0;
	}
	rbx_log("sh3 jit: %u ms in sh3_execute; %llu blocks, %llu instructions made; %llu flushes (%llu by writes); "
	        "%llu blocks run, %llu interpreter runs", (unsigned)(s_sj_us / 1000), (unsigned long long)s_sj_nb,
	        (unsigned long long)s_sj_ni, (unsigned long long)s_sj_nflush, (unsigned long long)s_sj_nwflush,
	        (unsigned long long)s_sj_runs, (unsigned long long)s_sj_interp);
	rbx_log("sh3 jit: interpreter entries (cycles): no block %llu (%llu), delay %llu (%llu), irq set %llu (%llu), off %llu, block exit 2 %llu (%llu)",
	        (unsigned long long)s_sj_iw[0], (unsigned long long)s_sj_iwc[0], (unsigned long long)s_sj_iw[1],
	        (unsigned long long)s_sj_iwc[1], (unsigned long long)s_sj_iw[2], (unsigned long long)s_sj_iwc[2],
	        (unsigned long long)s_sj_iw[3], (unsigned long long)s_sj_iw[4], (unsigned long long)s_sj_iwc[4]);
	for (int k = 0; k < 12 && s_sj_nbh; k++) {
		int best = -1;
		for (int i = 0; i < 65536; i++)
			if (s_sj_nbh[i].n && (best < 0 || s_sj_nbh[i].n > s_sj_nbh[best].n))
				best = i;
		if (best < 0)
			break;
		rbx_log("sh3 jit: no block at %08x %u times (op %04x; no block made there %u, its visit slot taken by another pc %u)",
		        s_sj_nbh[best].pc, s_sj_nbh[best].n, s_sj_nbh[best].op, s_sj_nbh[best].none, s_sj_nbh[best].other);
		s_sj_nbh[best].n = 0;
	}
	rbx_log("sh3 jit: makes: new %llu, dropped from the table %llu, after a flush %llu, failed %llu, none %llu, after a "
	        "failed one %llu; table drops %llu; %u ms, made twice (OPT2_EPEND) %u", (unsigned long long)s_sj_bwhy[0],
	        (unsigned long long)s_sj_bwhy[1], (unsigned long long)s_sj_bwhy[2], (unsigned long long)s_sj_bwhy[3],
	        (unsigned long long)s_sj_bwhy[4], (unsigned long long)s_sj_bwhy[5], (unsigned long long)s_sj_bevict,
	        (unsigned)(s_sj_bus / 1000), s_sj_neag[0]);
	rbx_log("sh3 jit: makes by the way there: start %llu, interpreter %llu, register exit %llu, chained exit %llu, other "
	        "exit %llu, RTE (SPC) %llu", (unsigned long long)s_sj_bvia[0], (unsigned long long)s_sj_bvia[1],
	        (unsigned long long)s_sj_bvia[2], (unsigned long long)s_sj_bvia[3], (unsigned long long)s_sj_bvia[4],
	        (unsigned long long)s_sj_bvia[5]);
	rbx_log("sh3 jit: interpreter runs for no block by the way there: start/other %llu, interpreter %llu, register exit "
	        "%llu, chained exit %llu, other exit %llu, RTE (SPC) %llu", (unsigned long long)s_sj_ivia[0],
	        (unsigned long long)s_sj_ivia[1], (unsigned long long)s_sj_ivia[2], (unsigned long long)s_sj_ivia[3],
	        (unsigned long long)s_sj_ivia[4], (unsigned long long)s_sj_ivia[5]);
	{
		char tl[64 * 24], *q = tl;
		for (int k = 0; k < 64; k++)
			q += sprintf(q, " %llu", (unsigned long long)s_sj_btime[k]);
		rbx_log("sh3 jit: makes by 2^27 cycles:%s", tl);
	}
	rbx_log("sh3 jit: blocks taking the cycles from before at their entry %u, not %u (OPT2_EPEND); ending in their "
	        "exit's stub %llu (OPT2_FALL); exits in the hot code %llu (OPT2_XIN)", s_sj_neag[1], s_sj_neag[0],
	        (unsigned long long)s_sj_nfall, (unsigned long long)s_sj_nxin);
	rbx_log("sh3 jit: runs made with a way without tag checks %llu (OPT2_BTAG)", (unsigned long long)s_sj_nbtag);
	rbx_log("sh3 jit: copy loops: %llu rounds in %llu calls; unpacker: %llu tokens in %llu calls", (unsigned long long)s_sj_clr,
	        (unsigned long long)s_sj_clc, (unsigned long long)s_sj_lzt, (unsigned long long)s_sj_lzc);
	rbx_log("sh3 jit: helper calls with or without rounds: copy loops %llu, pointer copy loops %llu, token loop unpacker %llu",
	        (unsigned long long)s_sj_cl0, (unsigned long long)s_sj_cl20, (unsigned long long)s_sj_unp0);
	rbx_log("sh3 jit: sprite record maker (OPT2_SPR): %llu calls run of %llu, %llu the fast way", (unsigned long long)s_sj_sprn,
	        (unsigned long long)s_sj_spr0, (unsigned long long)s_sj_sprf);
	rbx_log("sh3 jit: pointer copy loops: %llu rounds in %llu calls", (unsigned long long)s_sj_cl2r,
	        (unsigned long long)s_sj_cl2c);
	rbx_log("sh3 jit: token loop unpacker (OPT2_UNP): %llu rounds (%llu with the control lines left out) in %llu calls",
	        (unsigned long long)s_sj_unpt, (unsigned long long)s_sj_unpf, (unsigned long long)s_sj_unpc);
	rbx_log("sh3 jit: words made: %llu hot, %llu exit stubs, %llu cold (per instruction %.1f, %.1f, %.1f); full %llu "
	        "times; %u KB used of %u", (unsigned long long)s_sj_wh, (unsigned long long)s_sj_wx,
	        (unsigned long long)s_sj_wc, s_sj_ni ? (double)s_sj_wh / (double)s_sj_ni : 0.0,
	        s_sj_ni ? (double)s_sj_wx / (double)s_sj_ni : 0.0, s_sj_ni ? (double)s_sj_wc / (double)s_sj_ni : 0.0,
	        (unsigned long long)s_sj_nfull, s_sj_used / 256, s_sj_size / 256);
	rbx_log("sh3 jit: calls: icache %llu, dpen %llu, apen %llu, rd %llu, wr %llu, div1 %llu, exec %llu",
	        (unsigned long long)s_sj_calls[0], (unsigned long long)s_sj_calls[1], (unsigned long long)s_sj_calls[2],
	        (unsigned long long)s_sj_calls[3], (unsigned long long)s_sj_calls[4], (unsigned long long)s_sj_calls[5],
	        (unsigned long long)s_sj_calls[6]);
	rbx_log("sh3 jit: C data penalties: on-chip %llu, not cacheable %llu, other way %llu, miss %llu, MRU %llu",
	        (unsigned long long)s_sj_dcls[0], (unsigned long long)s_sj_dcls[1], (unsigned long long)s_sj_dcls[2],
	        (unsigned long long)s_sj_dcls[3], (unsigned long long)s_sj_dcls[4]);
	for (int i = 0; i < 4096; i++) {
		if (s_sj_rdmb[i] > 100000)
			rbx_log("sh3 jit: slow reads at %03x00000: %u", i, s_sj_rdmb[i]);
		if (s_sj_wrmb[i] > 100000)
			rbx_log("sh3 jit: slow writes at %03x00000: %u", i, s_sj_wrmb[i]);
	}
	for (int i = 0; i < 4096; i++)
		if (s_sj_unc[i] > 100000)
			rbx_log("sh3 jit: not cacheable at %03x00000: %u", i, s_sj_unc[i]);
	rbx_log("sh3 jit: %u ms in the board's write handlers (%llu calls, timed)", (unsigned)(s_sj_cbus / 1000),
	        (unsigned long long)s_sj_cbn);
	for (int k = 0; k < 30; k++) {   // (the operations sj_exec did most)
		int best = -1;
		for (int i = 0; i < H_COUNT; i++)
			if (s_sj_cnt[i] && (best < 0 || s_sj_cnt[i] > s_sj_cnt[best]))
				best = i;
		if (best < 0)
			break;
		rbx_log("sh3 jit: sj_exec h %d: %u", best, s_sj_cnt[best]);
		s_sj_cnt[best] = 0;
	}
}

static int sj_prof_cmp(const void *x, const void *y)
{
	const struct sj_profr *a = x, *b = y;
	if (a->pc != b->pc)
		return a->pc < b->pc ? -1 : 1;
	return 0;
}
static void sj_prof_report(void)
{
	if (s_sj_prof == 3) {   // (RBX_SH3_JITPROF=3: the blocks in the order made with their entries, /tmp/sj_border.txt)
		FILE *bf = fopen("/tmp/sj_border.txt", "w");
		if (bf) {
			for (unsigned i = 0; i < s_sj_nprof; i++)
				fprintf(bf, "%u %08x %u %u %u\n", i, s_sj_profr[i].pc, s_sj_profr[i].n, s_sj_profr[i].ni, s_sj_profr[i].hot);
			fclose(bf);
		}
	}
	// (the same pc made again after a flush: one line)
	qsort(s_sj_profr, s_sj_nprof, sizeof(*s_sj_profr), sj_prof_cmp);
	unsigned m = 0;
	for (unsigned i = 0; i < s_sj_nprof; i++) {
		if (m && s_sj_profr[m - 1].pc == s_sj_profr[i].pc) {
			s_sj_profr[m - 1].n += s_sj_profr[i].n;
			continue;
		}
		s_sj_profr[m++] = s_sj_profr[i];
	}
	uint64_t tn = 0, ti = 0, th = 0;
	if (s_sj_prof == 2) {
		FILE *bf = fopen("/tmp/sj_blocks.txt", "a");
		if (bf) {
			for (unsigned i = 0; i < m; i++)
				fprintf(bf, "E %08x %u %u\n", s_sj_profr[i].pc, s_sj_profr[i].n, s_sj_profr[i].hot);
			fclose(bf);
		}
	}
	for (unsigned i = 0; i < m; i++) {
		tn += s_sj_profr[i].n;
		ti += (uint64_t)s_sj_profr[i].n * s_sj_profr[i].ni;
		th += (uint64_t)s_sj_profr[i].n * s_sj_profr[i].hot;
	}
	static uint64_t hn[H_COUNT];
	for (unsigned i = 0; i < m; i++)
		for (unsigned k = 0; k < sizeof(s_sj_profr[i].h) && s_sj_profr[i].h[k]; k++)
			hn[s_sj_profr[i].h[k] - 1] += s_sj_profr[i].n;
	for (int k = 0; k < 40; k++) {
		int best = -1;
		for (int i = 0; i < H_COUNT; i++)
			if (hn[i] && (best < 0 || hn[i] > hn[best]))
				best = i;
		if (best < 0)
			break;
		rbx_log("sh3 jitprof: h %d: %llu", best, (unsigned long long)hn[best]);
		hn[best] = 0;
	}
	rbx_log("sh3 jitprof: sj_run exits: slice %llu, chainable %llu, dynamic %llu (a block there %llu), other %llu, irq %llu",
	        (unsigned long long)s_sj_xc[0], (unsigned long long)s_sj_xc[1], (unsigned long long)s_sj_xc[2],
	        (unsigned long long)s_sj_xc[5], (unsigned long long)s_sj_xc[3], (unsigned long long)s_sj_xc[4]);
	rbx_log("sh3 jitprof: %u blocks, %llu entries, %llu guest instructions (full blocks), %llu hot host words", m,
	        (unsigned long long)tn, (unsigned long long)ti, (unsigned long long)th);
	for (int k = 0; k < 60; k++) {
		int best = -1;
		for (unsigned i = 0; i < m; i++)
			if (s_sj_profr[i].n && (best < 0 || (uint64_t)s_sj_profr[i].n * s_sj_profr[i].hot >
			                                    (uint64_t)s_sj_profr[best].n * s_sj_profr[best].hot))
				best = (int)i;
		if (best < 0)
			break;
		const struct sj_profr *const r = &s_sj_profr[best];
		rbx_log("sh3 jitprof: %08x entries %u insns %u hot %u words %u (%.2f%% of hot words)", r->pc, r->n, r->ni,
		        r->hot, r->words, 100.0 * (double)r->n * r->hot / (double)(th ? th : 1));
		s_sj_profr[best].n = 0;
	}
}

static int s_sj_noblk;   // (debugging, RBX_SH3_NOBLK=1: no blocks, the interpreter through sj_run's loop)
static long long s_sj_blog0 = 1, s_sj_blog1 = 0;
static void sj_env(void)
{
	if (s_sj_on >= 0)
		return;
	if (getenv("RBX_SH3_JITOPT"))
		s_sj_opt = (unsigned)strtoul(getenv("RBX_SH3_JITOPT"), NULL, 0);
	if (getenv("RBX_SH3_SHR") && !atoi(getenv("RBX_SH3_SHR")))   // (ADR-166 off: the Vita's "sh3coldold")
		s_sj_opt &= ~OPT_SHR;
	if (s_sj_opt != ~0u)
		rbx_log("sh3 jit: code shape options %#x", s_sj_opt);
	if (getenv("RBX_SH3_JITOPT2")) {
		s_sj_opt2 = (unsigned)strtoul(getenv("RBX_SH3_JITOPT2"), NULL, 0);
		rbx_log("sh3 jit: code shape options 2 %#x", s_sj_opt2);
	}
	s_sj_prof = getenv("RBX_SH3_JITPROF") ? atoi(getenv("RBX_SH3_JITPROF")) : 0;
	if (s_sj_prof) {
		s_sj_profr = calloc(SJ_PROF_N, sizeof(*s_sj_profr));
		if (s_sj_profr)
			atexit(sj_prof_report);
		else
			s_sj_prof = 0;
	}
	if (getenv("RBX_SH3_HOTN"))
		s_sj_hotn = (uint32_t)atoi(getenv("RBX_SH3_HOTN"));
	if (getenv("RBX_SH3_HOTB"))
		s_sj_hotb = (uint32_t)atoi(getenv("RBX_SH3_HOTB"));
	s_sj_on = !(getenv("RBX_SH3_NOJIT") && atoi(getenv("RBX_SH3_NOJIT")));
	s_sj_stat = getenv("RBX_SH3_JITSTAT") && atoi(getenv("RBX_SH3_JITSTAT"));
	if (s_sj_stat && !s_sj_nbh)
		s_sj_nbh = (struct sj_nbh *)calloc(65536, sizeof(*s_sj_nbh));
	if (getenv("RBX_SH3_JITDUMP"))
		s_sj_dump = (uint32_t)strtoul(getenv("RBX_SH3_JITDUMP"), NULL, 16);
	if (getenv("RBX_SH3_RCDBG"))
		s_sj_rcdbg = atoi(getenv("RBX_SH3_RCDBG"));
	if (getenv("RBX_SH3_INL"))
		sscanf(getenv("RBX_SH3_INL"), "%d,%d,%d", &s_sj_inln, &s_sj_inli, &s_sj_inlk);
	if (getenv("RBX_SH3_RCMIN"))
		s_sj_rcmin = atoi(getenv("RBX_SH3_RCMIN"));
	if (getenv("RBX_SH3_RCMAX"))
		s_sj_rcmax = atoi(getenv("RBX_SH3_RCMAX"));
	if (getenv("RBX_SH3_JITDBG"))
		s_sj_dbg = atoi(getenv("RBX_SH3_JITDBG"));
	if (s_sj_stat)
		atexit(sj_report);
	if (getenv("RBX_SH3_JITCAT"))
		snprintf(s_sj_catf, sizeof(s_sj_catf), "%s", getenv("RBX_SH3_JITCAT"));
	s_sj_noblk = getenv("RBX_SH3_NOBLK") && atoi(getenv("RBX_SH3_NOBLK"));
	s_sj_unpfull = getenv("RBX_SH3_UNPFULL") && atoi(getenv("RBX_SH3_UNPFULL"));
	s_spr_full = getenv("RBX_SH3_SPRFULL") && atoi(getenv("RBX_SH3_SPRFULL"));
	if (getenv("RBX_SH3_BLOG"))
		sscanf(getenv("RBX_SH3_BLOG"), "%lld,%lld", &s_sj_blog0, &s_sj_blog1);
}

// (debugging, RBX_SH3_BLOG=clock0,clock1: the guest state at every turn of sj_run's loop in that clock range, on stderr)
static void sj_blog(sh3_t *c)
{
	const long long t = (long long)now_cycles(c);
	if (t < s_sj_blog0 || t > s_sj_blog1)
		return;
	fprintf(stderr, "B %08x %lld %u d%u i%u sr%08x pr%08x", c->pc, t, c->jpend, c->delay, c->test_irq, c->sr, c->pr);
	for (int k = 0; k < 16; k++)
		fprintf(stderr, " %08x", c->r[k]);
	fprintf(stderr, "\n");
}

static int sj_enabled(sh3_t *c)
{
	sj_env();
	return s_sj_on && !c->trace && sj_code_init();
}

// the run loop with the blocks: a block where the pc has one, else the interpreter up to its next taken transfer
static void sj_run(sh3_t *c)
{
	if (s_sj_cpu != c) {
		if (s_sj_cpu)
			sj_forget();
		s_sj_cpu = c;
	}
	rbx_prof_set(SH3_PA_RUN);   // (sh3_execute's mark again after)
	if (c->flush_pc != s_sj_flushpc) {
		sj_flush(c);
		s_sj_flushpc = c->flush_pc;
	}
	// (the interpreter's entry: an interrupt raised between slices is taken before the first instruction)
	if (c->test_irq && !c->delay)
		check_pending_irq(c);
	c->jpend = 0;
	s_sj_via = 0;
	s_sj_slot = NULL;
	for (;;) {
		if (s_sj_blog1)
			sj_blog(c);
		if (!c->delay && !c->test_irq && !s_sj_noblk) {
			const sj_fn f = sj_find(c, c->pc);
			if (f) {
				if (s_sj_slot)
					sj_chain(f);
				s_sj_flushed = 0;
				s_sj_runs++;
				rbx_prof_set(SH3_PA_JIT);
				const uint32_t r = f();
				rbx_prof_set(SH3_PA_RUN);
				s_sj_irqf = 0;   // (OPT_RC: the flag a block left)
				if (s_sj_prof) {
					const unsigned k = (r & 0xff) == 0 ? 0 : (r & 0xff) == 2 ? 4 : (r & 0x100) ? 1 : (r & 0x200) ? 2 : 3;
					s_sj_xc[k]++;
					if (k == 2) {
						const unsigned i = ((c->pc >> 1) ^ (c->pc >> 15)) & ((1u << SJ_TAB_BITS) - 1);
						for (int w = 0; w < 4; w++)
							if (s_sj_tab[i][w].pc == c->pc && s_sj_tab[i][w].fn && s_sj_tab[i][w].fn != SJ_NONE)
								s_sj_xc[5]++;
					}
				}
				s_sj_slot = (r & 0x100) ? (uint32_t *)(uintptr_t)s_sj_xlr - 2 : NULL;
				s_sj_via = (r & 0x200) ? 2 : (r & 0x100) ? 3 : 4;
				if ((r & 0xff) == 0)
					return;
				if ((r & 0xff) == 2) {
					s_sj_slot = NULL;
					s_sj_interp++;
					const unsigned si = s_sj_stat ? sj_stat_pc(c, 1) : 1024;
					const int32_t ic0 = c->icount;
					if (s_sj_stat) s_sj_iw[4]++;
					rbx_prof_set(SH3_PA_INTERP);
					const int more = run(c, 2);
					rbx_prof_set(SH3_PA_RUN);
					s_sj_via = 1;
					if (si < 1024)
						s_sj_ipc[si].cyc += (uint32_t)(ic0 - c->icount);
					if (s_sj_stat) s_sj_iwc[4] += (uint32_t)(ic0 - c->icount);
					if (!more)
						return;
				}
				continue;
			}
		}
		s_sj_slot = NULL;
		s_sj_interp++;
		const unsigned si = s_sj_stat ? sj_stat_pc(c, 0) : 1024;
		const int32_t ic0 = c->icount;
		const int iw = c->delay ? 1 : c->test_irq ? 2 : s_sj_noblk ? 3 : 0;   // (RBX_SH3_JITSTAT: why, cycles)
		if (s_sj_stat && s_sj_nbh) {
			s_sj_iw[iw]++;
			s_sj_ivia[iw ? 0 : s_sj_via == 2 && c->pc == c->spc ? 5 : s_sj_via]++;
			for (uint32_t h = (c->pc * 2654435761u) >> 16, k = 0; k < 64; k++, h = (h + 1) & 65535)
				if (s_sj_nbh[h].pc == c->pc || !s_sj_nbh[h].n) {
					const uint32_t pc = c->pc;
					const unsigned ti = ((pc >> 1) ^ (pc >> 15)) & ((1u << SJ_TAB_BITS) - 1);
					s_sj_nbh[h].pc = pc;
					s_sj_nbh[h].n++;
					for (int w = 0; w < 4; w++)   // (why: its table entry SJ_NONE, else the visit slot's other pc)
						if (s_sj_tab[ti][w].pc == pc && s_sj_tab[ti][w].fn == SJ_NONE)
							s_sj_nbh[h].none++;
					if (s_sj_hot[((pc >> 1) * 2654435761u) >> (32 - s_sj_hotb)].n == 1)   // (its count started again)
						s_sj_nbh[h].other++;
					const uint8_t *p = pc < 0xe0000000u ? c->rd[PAGE(pc & SH34_AM)] : NULL;
					s_sj_nbh[h].op = p ? sj_op(p, pc) : 0;
					break;
				}
		}
		rbx_prof_set(SH3_PA_INTERP);
		const int more = run(c, 1);
		s_sj_via = 1;
		rbx_prof_set(SH3_PA_RUN);
		if (si < 1024)
			s_sj_ipc[si].cyc += (uint32_t)(ic0 - c->icount);
		if (s_sj_stat) s_sj_iwc[iw] += (uint32_t)(ic0 - c->icount);
		if (!more)
			return;
	}
}

#endif
