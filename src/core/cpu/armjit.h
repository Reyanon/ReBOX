/*  ARM (A32) code emission shared by the JITs of the simple interpreters (ReBOX): a staging buffer, the few
    instructions a call-threaded block needs (movw/movt, ldr/str with an offset, cmp, sub, conditional branches patched
    later, calls through r12, the block's push/pop), and a code region taken once from rbx_jit_alloc and appended to
    until full (then the owner flushes its blocks and starts it again).
    A call-threaded block (aj_ct_*) runs an interpreter's instructions as calls of its handlers with the opcode as a
    constant argument, in the interpreter's order, leaving when the handler moved the pc elsewhere, when the cycle
    count ran out, or when the owner's "program changed" word moved: the interpreter's work without its fetch,
    lookup and indirect dispatch. A CPU core gives the offsets of its pc, previous pc, loop end and cycle count in its
    state struct (aj_ct_cpu) and compiles blocks of (opcode, handler) pairs.
    ARM hosts only (__arm__): elsewhere the interpreters run as they are.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ARMJIT_H
#define RBX_ARMJIT_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#if defined(__arm__)
#include "rbx.h"

enum { AJ_EQ = 0, AJ_NE = 1, AJ_GE = 10, AJ_LT = 11, AJ_GT = 12, AJ_LE = 13, AJ_AL = 14 };
enum { AJ_R0, AJ_R1, AJ_R2, AJ_R3, AJ_R4, AJ_R5, AJ_R6, AJ_R7, AJ_R8, AJ_R9, AJ_R10, AJ_R11, AJ_R12 };

typedef struct {
	uint32_t *w;
	unsigned n, cap;
	int fail;
	unsigned lbl;   // (the furthest word a branch was patched to: code after it may be entered there)
} aj_buf;

static inline void aj_put(aj_buf *b, uint32_t x)
{
	if (b->n < b->cap)
		b->w[b->n++] = x;
	else
		b->fail = 1;
}
static inline void aj_movw(aj_buf *b, int cond, int rd, uint32_t v)
{
	aj_put(b, (uint32_t)cond << 28 | 0x03000000u | (v >> 12 & 0xf) << 16 | (uint32_t)rd << 12 | (v & 0xfff));
}
static inline void aj_movt(aj_buf *b, int cond, int rd, uint32_t v)
{
	aj_put(b, (uint32_t)cond << 28 | 0x03400000u | (v >> 28 & 0xf) << 16 | (uint32_t)rd << 12 | (v >> 16 & 0xfff));
}
static inline void aj_mov32(aj_buf *b, int rd, uint32_t v)
{
	aj_movw(b, AJ_AL, rd, v);
	if (v >> 16)
		aj_movt(b, AJ_AL, rd, v);
}
// ldr / str rt, [rn, #off] (|off| < 4096)
static inline void aj_mem(aj_buf *b, int load, int rt, int rn, int off)
{
	if (off < -4095 || off > 4095) {
		b->fail = 1;
		return;
	}
	aj_put(b, 0xe5000000u | (off >= 0 ? 1u << 23 : 0) | (uint32_t)load << 20 | (uint32_t)rn << 16 | (uint32_t)rt << 12 |
		(uint32_t)(off >= 0 ? off : -off));
}
#define aj_ldr(b, rt, rn, off) aj_mem(b, 1, rt, rn, off)
#define aj_str(b, rt, rn, off) aj_mem(b, 0, rt, rn, off)
static inline void aj_cmp(aj_buf *b, int rn, int rm) { aj_put(b, 0xe1500000u | (uint32_t)rn << 16 | (uint32_t)rm); }
// data processing with a register (shifted by an immediate: type 0 lsl, 1 lsr, 2 asr), opcode AJ_OP_*
enum { AJ_AND = 0, AJ_EOR = 1, AJ_SUB = 2, AJ_RSB = 3, AJ_ADD = 4, AJ_TST = 8, AJ_CMP = 10, AJ_ORR = 12, AJ_MOV = 13, AJ_BIC = 14 };
static inline void aj_dpr(aj_buf *b, int cond, int opc, int s, int rd, int rn, int rm, int type, int sh)
{
	aj_put(b, (uint32_t)cond << 28 | (uint32_t)opc << 21 | (uint32_t)s << 20 | (uint32_t)rn << 16 | (uint32_t)rd << 12 |
		(uint32_t)(sh & 31) << 7 | (uint32_t)type << 5 | (uint32_t)rm);
}
// an immediate as ARM encodes it (8 bits rotated by an even amount): 0 when it cannot be
static inline int aj_imm_enc(uint32_t v, uint32_t *enc)
{
	for (uint32_t r = 0; r < 16; r++) {
		const uint32_t x = r ? (v << (2 * r)) | (v >> (32 - 2 * r)) : v;
		if (x < 256) {
			*enc = r << 8 | x;
			return 1;
		}
	}
	return 0;
}
static inline void aj_dpi(aj_buf *b, int cond, int opc, int s, int rd, int rn, uint32_t v)
{
	uint32_t enc;
	if (!aj_imm_enc(v, &enc)) {
		b->fail = 1;
		return;
	}
	aj_put(b, (uint32_t)cond << 28 | 0x02000000u | (uint32_t)opc << 21 | (uint32_t)s << 20 | (uint32_t)rn << 16 |
		(uint32_t)rd << 12 | enc);
}
// ldrh / strh / ldrsh rt, [rn, #off] (|off| < 256)
static inline void aj_memh(aj_buf *b, uint32_t base, int rt, int rn, int off)
{
	if (off < -255 || off > 255) {
		b->fail = 1;
		return;
	}
	const uint32_t u = off >= 0 ? (uint32_t)off : (uint32_t)-off;
	aj_put(b, base | (off >= 0 ? 1u << 23 : 0) | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (u >> 4) << 8 | (u & 15));
}
#define aj_ldrh(b, rt, rn, off)  aj_memh(b, 0xe15000b0u, rt, rn, off)
#define aj_strh(b, rt, rn, off)  aj_memh(b, 0xe14000b0u, rt, rn, off)
#define aj_ldrsh(b, rt, rn, off) aj_memh(b, 0xe15000f0u, rt, rn, off)
// ubfx rd, rn, #lsb, #width
static inline void aj_ubfx(aj_buf *b, int rd, int rn, int lsb, int width)
{
	aj_put(b, 0xe7e00050u | (uint32_t)(width - 1) << 16 | (uint32_t)rd << 12 | (uint32_t)lsb << 7 | (uint32_t)rn);
}
// ldr rt, [rn, rm, lsl #sh]
static inline void aj_ldr_rs(aj_buf *b, int rt, int rn, int rm, int sh) { aj_put(b, 0xe7900000u | (uint32_t)rn << 16 | (uint32_t)rt << 12 | (uint32_t)sh << 7 | (uint32_t)rm); }
static inline void aj_ldr_cond(aj_buf *b, int cond, int rt, int rn, int off)
{
	aj_put(b, (uint32_t)cond << 28 | 0x05100000u | (off >= 0 ? 1u << 23 : 0) | (uint32_t)rn << 16 | (uint32_t)rt << 12 |
		(uint32_t)(off >= 0 ? off : -off));
}
// add rd, rn, #imm8
static inline void aj_add_imm8(aj_buf *b, int rd, int rn, unsigned imm) { aj_put(b, 0xe2800000u | (uint32_t)rn << 16 | (uint32_t)rd << 12 | (imm & 0xff)); }
// subs rd, rn, #imm8
static inline void aj_subs_imm8(aj_buf *b, int rd, int rn, unsigned imm) { aj_put(b, 0xe2500000u | (uint32_t)rn << 16 | (uint32_t)rd << 12 | (imm & 0xff)); }
// b<cond> (target patched by aj_patch: word index in the same buffer)
static inline unsigned aj_bcc(aj_buf *b, int cond) { aj_put(b, (uint32_t)cond << 28 | 0x0a000000u); return b->n - 1; }
static inline void aj_patch(aj_buf *b, unsigned at, unsigned to)
{
	if (at < b->n)
		b->w[at] = (b->w[at] & 0xff000000u) | ((uint32_t)((int)to - (int)at - 2) & 0x00ffffffu);
	if (to > b->lbl)
		b->lbl = to;
}
static inline void aj_call(aj_buf *b, const void *f)
{
	aj_mov32(b, AJ_R12, (uint32_t)(uintptr_t)f);
	aj_put(b, 0xe12fff3cu);   // blx r12
}
// (ten registers: the stack stays 8-byte aligned for the calls, AAPCS)
static inline void aj_push_r4_r11_lr(aj_buf *b) { aj_put(b, 0xe92d5ff0u); }   // push {r4-r12, lr}
static inline void aj_pop_r4_r11_pc(aj_buf *b) { aj_put(b, 0xe8bd9ff0u); }    // pop {r4-r12, pc}

// ---- the code region ----
typedef struct {
	uint32_t *base;
	unsigned words, used;
	int none;
} aj_code;
// taken once (the app's life: rbx_jit_alloc gives each piece out once); 0: no executable memory
static inline int aj_code_init(aj_code *c, unsigned bytes)
{
	if (!c->base && !c->none) {
		c->base = (uint32_t *)rbx_jit_alloc(bytes);
		c->none = !c->base;
		c->words = bytes / 4;
	}
	c->used = 0;
	return c->base != NULL;
}
// the staged words appended: their address, or NULL when the region is full (the owner flushes and compiles again)
static inline void *aj_code_put(aj_code *c, const aj_buf *b)
{
	if (!c->base || b->fail || b->n > c->words - c->used)
		return NULL;
	uint32_t *dst = c->base + c->used;
	rbx_jit_write_begin();
	memcpy(dst, b->w, b->n * 4);
	rbx_jit_write_end(dst, b->n * 4);
	c->used += b->n;
	return dst;
}

// ---- call-threaded blocks ----
typedef struct {
	const void *state;          // the CPU's state struct (r4 in the block)
	const volatile uint32_t *changed;   // the owner's program-changed word (r5; its value at the entry in r6)
	int off_pc, off_ppc, off_loop, off_icount;   // offsets in the state (uint32_t / int fields); off_loop < 0: none
} aj_ct_cpu;
typedef void (*aj_ct_fn)(uint32_t op);

// the block's start: a C-callable void (*)(void)
static inline void aj_ct_begin(aj_buf *b, const aj_ct_cpu *cpu)
{
	aj_push_r4_r11_lr(b);
	aj_mov32(b, AJ_R4, (uint32_t)(uintptr_t)cpu->state);
	aj_mov32(b, AJ_R5, (uint32_t)(uintptr_t)cpu->changed);
	aj_ldr(b, AJ_R6, AJ_R5, 0);
}
// one instruction at pc: as the interpreter's step (ppc = pc, pc = pc + 1, the handler, icount - 1), the exits branch
// to the block's end (*exits collects them, n_exits counted, patched by aj_ct_end). The pc in the state is this one
// at its start (the block's entry, or the instruction before went on to it). loop_fn (off_loop >= 0): called with the
// opcode instead when the pc is the loop's end at run time; it does the interpreter's whole step there (ppc, the loop's
// pc, the handler) but the cycle count, and the block goes on only when that left the pc at pc + 1
#define AJ_CT_MAXEXIT 256
static inline void aj_ct_exit(aj_buf *b, int cond, unsigned *exits, unsigned *n_exits)
{
	if (*n_exits < AJ_CT_MAXEXIT)
		exits[(*n_exits)++] = aj_bcc(b, cond);
	else
		b->fail = 1;
}
static inline void aj_ct_insn(aj_buf *b, const aj_ct_cpu *cpu, uint32_t pc, uint32_t op, aj_ct_fn fn, aj_ct_fn loop_fn,
                              unsigned *exits, unsigned *n_exits)
{
	unsigned to_tail = 0, to_normal = 0;
	if (cpu->off_loop >= 0) {
		aj_ldr(b, AJ_R0, AJ_R4, cpu->off_loop);
		aj_mov32(b, AJ_R1, pc);
		aj_cmp(b, AJ_R0, AJ_R1);
		if (loop_fn) {
			to_normal = aj_bcc(b, AJ_NE);
			aj_mov32(b, AJ_R0, op);
			aj_call(b, (const void *)loop_fn);
			to_tail = aj_bcc(b, AJ_AL);
			aj_patch(b, to_normal, b->n);
		} else
			aj_ct_exit(b, AJ_EQ, exits, n_exits);   // (left to the interpreter, which does the loop)
	}
	aj_mov32(b, AJ_R1, pc);
	if (cpu->off_ppc >= 0)
		aj_str(b, AJ_R1, AJ_R4, cpu->off_ppc);
	aj_add_imm8(b, AJ_R1, AJ_R1, 1);
	aj_str(b, AJ_R1, AJ_R4, cpu->off_pc);
	aj_mov32(b, AJ_R0, op);
	aj_call(b, (const void *)fn);
	if (to_tail)
		aj_patch(b, to_tail, b->n);
	aj_ldr(b, AJ_R0, AJ_R4, cpu->off_icount);
	aj_subs_imm8(b, AJ_R0, AJ_R0, 1);
	aj_str(b, AJ_R0, AJ_R4, cpu->off_icount);
	aj_ct_exit(b, AJ_LE, exits, n_exits);   // (cycles out)
	aj_ldr(b, AJ_R1, AJ_R4, cpu->off_pc);
	aj_mov32(b, AJ_R2, pc + 1);
	aj_cmp(b, AJ_R1, AJ_R2);
	aj_ct_exit(b, AJ_NE, exits, n_exits);   // (moved elsewhere)
	aj_ldr(b, AJ_R1, AJ_R5, 0);
	aj_cmp(b, AJ_R1, AJ_R6);
	aj_ct_exit(b, AJ_NE, exits, n_exits);   // (program changed)
}
static inline void aj_ct_end(aj_buf *b, const unsigned *exits, unsigned n_exits)
{
	const unsigned end = b->n;
	aj_pop_r4_r11_pc(b);
	for (unsigned i = 0; i < n_exits; i++)
		aj_patch(b, exits[i], end);
}
#endif
#endif
